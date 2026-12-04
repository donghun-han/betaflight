/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

// SITL serial ports over pseudo terminals (enabled with the --pty argument).
//
// Each opened UARTn gets a pty master; its slave device is symlinked at
// /tmp/ttySITLn. A host program opens that path like the serial device of a
// real flight controller (termios, any baud rate; the pty ignores the rate, so
// the link is faster than a real UART).
//
// RX: a thread reads the master and fills the receive ring buffer.
// TX: bytes are written to the master directly (non-blocking). While no
// program holds the slave open (the master reports POLLHUP) TX bytes are
// dropped, so a program that opens the port later reads no stale frames.
//
// The links are removed at exit and on SIGINT/SIGTERM: a stale link would point
// at a /dev/pts number the kernel may hand to another terminal.

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include "platform.h"

#include "common/utils.h"

#include "io/serial.h"
#include "serial_pty.h"

#define PTY_RX_BUFFER_SIZE  1400
#define PTY_TX_FREE         1400    // reported free TX space: the pty buffers several kB
#define PTY_LINK_PATH_SIZE  32
#define PTY_POLL_TIMEOUT_MS 100
#define PTY_IDLE_WAIT_US    10000   // poll() returns POLLHUP at once while the slave is closed

typedef struct {
    serialPort_t port;
    uint8_t rxBuffer[PTY_RX_BUFFER_SIZE];
    pthread_mutex_t rxLock;
    pthread_t rxThread;
    int fd;
    volatile bool slaveOpen;
    uint8_t id;
    char linkPath[PTY_LINK_PATH_SIZE];
} ptyPort_t;

static const struct serialPortVTable ptyVTable; // Forward
static ptyPort_t ptySerialPorts[SERIAL_PORT_COUNT];
static bool ptyPortInitialized[SERIAL_PORT_COUNT];
static bool ptyEnabled = false;

void serPtySetEnabled(bool enabled)
{
    ptyEnabled = enabled;
}

bool serPtyIsEnabled(void)
{
    return ptyEnabled;
}

static void ptyRemoveLinks(void)
{
    for (unsigned i = 0; i < ARRAYLEN(ptySerialPorts); i++) {
        if (ptyPortInitialized[i]) {
            unlink(ptySerialPorts[i].linkPath); // async-signal-safe
        }
    }
}

static void ptyOnTerminate(int sig)
{
    ptyRemoveLinks();
    // terminate as without the handler
    signal(sig, SIG_DFL);
    raise(sig);
}

static void ptyDataIn(ptyPort_t *s, const uint8_t *data, int size)
{
    pthread_mutex_lock(&s->rxLock);
    while (size--) {
        s->port.rxBuffer[s->port.rxBufferHead] = *data++;
        if (s->port.rxBufferHead + 1 >= s->port.rxBufferSize) {
            s->port.rxBufferHead = 0;
        } else {
            s->port.rxBufferHead++;
        }
    }
    pthread_mutex_unlock(&s->rxLock);
}

static void *ptyRxThread(void *data)
{
    ptyPort_t *s = (ptyPort_t *)data;
    uint8_t buf[256];

    while (true) {
        struct pollfd pfd = { .fd = s->fd, .events = POLLIN, .revents = 0 };
        const int ret = poll(&pfd, 1, PTY_POLL_TIMEOUT_MS);
        if (ret < 0) {
            if (errno == EINTR) {
                continue;
            }
            fprintf(stderr, "[PTY] UART%u poll failed: %s\n", s->id + 1U, strerror(errno));
            return NULL;
        }

        const bool slaveOpen = !(pfd.revents & POLLHUP);
        if (slaveOpen != s->slaveOpen) {
            s->slaveOpen = slaveOpen;
            fprintf(stderr, "[PTY] UART%u %s %s\n", s->id + 1U, s->linkPath, slaveOpen ? "opened" : "closed");
        }
        if (!slaveOpen) {
            usleep(PTY_IDLE_WAIT_US);
            continue;
        }

        if (pfd.revents & POLLIN) {
            const ssize_t n = read(s->fd, buf, sizeof(buf));
            if (n > 0) {
                ptyDataIn(s, buf, (int)n);
            }
        }
    }
    return NULL;
}

static ptyPort_t *ptyReconfigure(ptyPort_t *s, int id)
{
    if (ptyPortInitialized[id]) {
        fprintf(stderr, "[PTY] UART%d is already initialized!\n", id + 1);
        return s;
    }

    const int fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) != 0 || unlockpt(fd) != 0) {
        fprintf(stderr, "[PTY] UART%d: cannot create pty: %s\n", id + 1, strerror(errno));
        if (fd >= 0) {
            close(fd);
        }
        return NULL;
    }

    // raw 8N1 byte stream: no echo, no line editing, no CR/LF translation
    struct termios tio;
    if (tcgetattr(fd, &tio) == 0) {
        cfmakeraw(&tio);
        tcsetattr(fd, TCSANOW, &tio);
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);

    const char *slavePath = ptsname(fd);
    if (!slavePath) {
        fprintf(stderr, "[PTY] UART%d: ptsname failed: %s\n", id + 1, strerror(errno));
        close(fd);
        return NULL;
    }

    if (pthread_mutex_init(&s->rxLock, NULL) != 0) {
        fprintf(stderr, "[PTY] UART%d: RX mutex init failed\n", id + 1);
        close(fd);
        return NULL;
    }

    s->fd = fd;
    s->id = id;
    s->slaveOpen = false;
    snprintf(s->linkPath, sizeof(s->linkPath), PTY_LINK_FORMAT, (unsigned)id + 1);

    unlink(s->linkPath); // stale link from an earlier run
    if (symlink(slavePath, s->linkPath) != 0) {
        fprintf(stderr, "[PTY] UART%d: cannot link %s -> %s: %s\n", id + 1, s->linkPath, slavePath, strerror(errno));
    }

    bool firstPort = true;
    for (unsigned i = 0; i < ARRAYLEN(ptyPortInitialized); i++) {
        firstPort = firstPort && !ptyPortInitialized[i];
    }
    if (firstPort) {
        atexit(ptyRemoveLinks);
        signal(SIGINT, ptyOnTerminate);
        signal(SIGTERM, ptyOnTerminate);
    }
    ptyPortInitialized[id] = true;

    if (pthread_create(&s->rxThread, NULL, ptyRxThread, s) != 0) {
        fprintf(stderr, "[PTY] UART%d: RX thread create failed\n", id + 1);
        return NULL;
    }

    fprintf(stderr, "[PTY] UART%d on %s -> %s\n", id + 1, s->linkPath, slavePath);
    return s;
}

serialPort_t *serPtyOpen(serialPortIdentifier_e identifier, serialReceiveCallbackPtr rxCallback, void *rxCallbackData, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    ptyPort_t *s = NULL;

    const int id = findSerialPortIndexByIdentifier(identifier);

    if (id >= 0 && id < (int)ARRAYLEN(ptySerialPorts)) {
        s = ptyReconfigure(&ptySerialPorts[id], id);
    }

    if (!s) {
        return NULL;
    }

    s->port.vTable = &ptyVTable;

    s->port.rxBufferHead = s->port.rxBufferTail = 0;
    s->port.txBufferHead = s->port.txBufferTail = 0;
    s->port.rxBufferSize = PTY_RX_BUFFER_SIZE;
    s->port.txBufferSize = 0;
    s->port.rxBuffer = s->rxBuffer;
    s->port.txBuffer = NULL;

    // as in serial_tcp.c: the callback is for IRQ-based RX only and is not called
    s->port.rxCallback = rxCallback;
    s->port.rxCallbackData = rxCallbackData;
    s->port.mode = mode;
    s->port.baudRate = baudRate;
    s->port.options = options;

    return (serialPort_t *)s;
}

static uint32_t ptyTotalRxBytesWaiting(const serialPort_t *instance)
{
    ptyPort_t *s = (ptyPort_t *)instance;
    uint32_t count;
    pthread_mutex_lock(&s->rxLock);
    if (s->port.rxBufferHead >= s->port.rxBufferTail) {
        count = s->port.rxBufferHead - s->port.rxBufferTail;
    } else {
        count = s->port.rxBufferSize + s->port.rxBufferHead - s->port.rxBufferTail;
    }
    pthread_mutex_unlock(&s->rxLock);

    return count;
}

static uint32_t ptyTotalTxBytesFree(const serialPort_t *instance)
{
    UNUSED(instance);
    return PTY_TX_FREE;
}

static bool isPtyTransmitBufferEmpty(const serialPort_t *instance)
{
    UNUSED(instance);
    return true; // written to the pty at once
}

static uint8_t ptyRead(serialPort_t *instance)
{
    ptyPort_t *s = (ptyPort_t *)instance;
    pthread_mutex_lock(&s->rxLock);

    const uint8_t ch = s->port.rxBuffer[s->port.rxBufferTail];
    if (s->port.rxBufferTail + 1 >= s->port.rxBufferSize) {
        s->port.rxBufferTail = 0;
    } else {
        s->port.rxBufferTail++;
    }
    pthread_mutex_unlock(&s->rxLock);

    return ch;
}

static void ptyWriteBuf(serialPort_t *instance, const void *data, int count)
{
    ptyPort_t *s = (ptyPort_t *)instance;
    if (!s->slaveOpen || count <= 0) {
        return;
    }
    // non-blocking: if the reader stalls and the pty buffer is full, the rest is dropped
    const ssize_t written = write(s->fd, data, count);
    UNUSED(written);
}

static void ptyWrite(serialPort_t *instance, uint8_t ch)
{
    ptyWriteBuf(instance, &ch, 1);
}

static const struct serialPortVTable ptyVTable = {
    .serialWrite = ptyWrite,
    .serialTotalRxWaiting = ptyTotalRxBytesWaiting,
    .serialTotalTxFree = ptyTotalTxBytesFree,
    .serialRead = ptyRead,
    .serialSetBaudRate = NULL,
    .isSerialTransmitBufferEmpty = isPtyTransmitBufferEmpty,
    .setMode = NULL,
    .setCtrlLineStateCb = NULL,
    .setBaudRateCb = NULL,
    .writeBuf = ptyWriteBuf,
    .beginWrite = NULL,
    .endWrite = NULL,
};
