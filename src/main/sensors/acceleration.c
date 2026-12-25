/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#ifdef USE_ACC

#include "build/debug.h"

#include "common/axis.h"
#include "common/filter.h"
#include "common/utils.h"

#include "config/feature.h"

#include "sensors/acceleration_init.h"
#include "sensors/boardalignment.h"

#include "acceleration.h"

#if defined(USE_RPM_FILTER) && defined(USE_DSHOT_TELEMETRY)
#include "common/maths.h"
#include "drivers/dshot.h"
#include "flight/mixer.h"

// One fundamental per motor. The accelerometer and gyro run at different rates.
static void applyAccRpmNotches(void)
{
    static biquadFilter_t filters[MAX_SUPPORTED_MOTORS][XYZ_AXIS_COUNT];
    const float minHz = 60.0f;
    const float fadeHz = 50.0f;
    const float maxHz = 0.48f * acc.sampleRateHz;
    if (!useDshotTelemetry || maxHz <= minHz) {
        return;
    }

    const uint32_t periodUs = lrintf(1e6f / acc.sampleRateHz);
    for (int motor = 0; motor < getMotorCount(); ++motor) {
        const float hz = isDshotMotorTelemetryActive(motor) ? getMotorFrequencyHz(motor) : 0.0f;
        biquadFilter_t *notch = filters[motor];
        if (!(hz > minHz && hz < maxHz)) {
            notch[0].weight = 0.0f;
            continue;
        }

        // Share coefficients across axes, keeping independent DF1 histories.
        const bool prime = notch[0].weight == 0.0f;
        const float weight = MIN(1.0f, (hz - minHz) / fadeHz);
        biquadFilterUpdate(notch, hz, periodUs, 5.0f, FILTER_NOTCH, weight);
        for (int axis = 0; axis < XYZ_AXIS_COUNT; ++axis) {
            biquadFilter_t *f = &notch[axis];
            if (axis != 0) {
                f->b0 = notch->b0;
                f->b1 = notch->b1;
                f->b2 = notch->b2;
                f->a1 = notch->a1;
                f->a2 = notch->a2;
                f->weight = weight;
            }
            if (prime) {
                // Avoid a step in the gravity component when RPM becomes available.
                f->x1 = f->x2 = f->y1 = f->y2 = acc.accADC[axis];
            }
            acc.accADC[axis] = biquadFilterApplyDF1Weighted(f, acc.accADC[axis]);
        }
    }
}
#endif

FAST_DATA_ZERO_INIT acc_t acc;                       // acc access functions

static void applyAccelerationTrims(const flightDynamicsTrims_t *accelerationTrims)
{
    acc.accADC[X] -= accelerationTrims->raw[X];
    acc.accADC[Y] -= accelerationTrims->raw[Y];
    acc.accADC[Z] -= accelerationTrims->raw[Z];
}

void accUpdate(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);

    if (!acc.dev.readFn(&acc.dev)) {
        return;
    }
    acc.isAccelUpdatedAtLeastOnce = true;

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        const int16_t val =  acc.dev.ADCRaw[axis];
        acc.accADC[axis] = val;
    }

    if (acc.dev.accAlign == ALIGN_CUSTOM) {
        alignSensorViaMatrix(acc.accADC, &acc.dev.rotationMatrix);
    } else {
        alignSensorViaRotation(acc.accADC, acc.dev.accAlign);
    }

    if (!accIsCalibrationComplete()) {
        performAcclerationCalibration(&accelerometerConfigMutable()->accelerometerTrims);
    }

    if (featureIsEnabled(FEATURE_INFLIGHT_ACC_CAL)) {
        performInflightAccelerationCalibration(&accelerometerConfigMutable()->accelerometerTrims);
    }

    applyAccelerationTrims(accelerationRuntime.accelerationTrims);

#ifdef USE_BLACKBOX
    // Run the original LPF on the same sample without changing the flight path.
    for (int axis = 0; axis < XYZ_AXIS_COUNT; ++axis) {
        const float input = acc.accADC[axis];
        acc.accUnfilt[axis] = input;
        acc.accSmooth[axis] = accelerationRuntime.accLpfCutHz
            ? pt2FilterApply(&accelerationRuntime.lpfOnly[axis], input) : input;
    }
#endif

#if defined(USE_RPM_FILTER) && defined(USE_DSHOT_TELEMETRY)
    applyAccRpmNotches();
#endif

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        const float val = acc.accADC[axis];
        acc.accADC[axis] = accelerationRuntime.accLpfCutHz ? pt2FilterApply(&accelerationRuntime.accFilter[axis], val) : val;
    }
}

#endif
