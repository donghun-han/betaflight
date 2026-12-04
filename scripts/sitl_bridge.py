#!/usr/bin/env python3
"""Joystick + sensor feed for Betaflight SITL. No physics.

Stands in for the hardware SITL does not have:
  receiver : joystick (/dev/input/js0) or --synthetic -> UDP 9004 rc_packet
  sensors  : constant "level, at rest" state          -> UDP 9003 fdm_packet
             (gyro 0, acc = 1 g up). SITL sends one motor packet per FDM packet.
  ESC      : UDP 9002 servo_packet (4 float, 0..1, BF order M1 RR, M2 FR, M3 RL, M4 FL)

Channel map (--map): joystick axis for BF channels A, E, T, R, AUX1, ...
Default: axes 0-3 -> AETR, axis 4 -> AUX1 (arm, see sitl.cli). '-' prefix inverts.

Usage:
  sitl_bridge.py --monitor      # raw joystick axes/buttons
  sitl_bridge.py                # joystick -> SITL, print RC + motors
  sitl_bridge.py --synthetic    # scripted sticks, no joystick
"""

import argparse
import array
import fcntl
import os
import select
import socket
import struct
import sys
import threading
import time

RC_PORT, FDM_PORT, PWM_PORT = 9004, 9003, 9002
G = 9.80665
HOME = (8.545594, 47.397742, 488.0)  # lon, lat, alt (virtual GPS)

JSIOCGAXES, JSIOCGBUTTONS = 0x80016a11, 0x80016a12


class Joystick(threading.Thread):
    """Linux joystick API reader (no extra packages)."""

    def __init__(self, dev):
        super().__init__(daemon=True)
        self.fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        b = array.array("B", [0])
        fcntl.ioctl(self.fd, JSIOCGAXES, b)
        self.axes = [0] * b[0]
        fcntl.ioctl(self.fd, JSIOCGBUTTONS, b)
        self.buttons = [0] * b[0]

    def run(self):
        while True:
            select.select([self.fd], [], [], 0.1)
            try:
                while True:
                    _, value, etype, num = struct.unpack("IhBB", os.read(self.fd, 8))
                    if etype & 0x02 and num < len(self.axes):
                        self.axes[num] = value
                    elif etype & 0x01 and num < len(self.buttons):
                        self.buttons[num] = value
            except BlockingIOError:
                pass


def axis_to_us(v, invert=False):
    v = -v if invert else v
    return int(round(1500 + 500 * max(-32767, min(32767, v)) / 32767))


def parse_map(s):
    """'0,1,-2,3,4' -> [(axis, invert), ...]  ('-' prefix = invert)."""
    out = []
    for tok in s.split(","):
        tok = tok.strip()
        out.append((int(tok.lstrip("-")), tok.startswith("-")))
    return out


def monitor(js):
    print(f"{len(js.axes)} axes, {len(js.buttons)} buttons. Move each stick/switch; Ctrl-C to stop.")
    while True:
        ax = " ".join(f"a{i}:{v:+6d}" for i, v in enumerate(js.axes))
        bt = "".join(str(b) for b in js.buttons)
        sys.stdout.write(f"\r{ax}  btn:{bt}")
        sys.stdout.flush()
        time.sleep(0.05)


def synthetic_channels(t):
    """Disarmed 6 s (BF boot grace) -> arm -> throttle 30% -> roll / pitch / yaw +200us steps."""
    ch = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]  # A E T R AUX1..4
    if t > 6.0:
        ch[4] = 2000  # AUX1 arm
    if t > 7.0:
        ch[2] = 1300
    if 9.0 < t < 10.0:
        ch[0] = 1700  # roll right
    if 11.0 < t < 12.0:
        ch[1] = 1700  # pitch forward
    if 13.0 < t < 14.0:
        ch[3] = 1700  # yaw right
    if t > 15.0:
        ch[2], ch[4] = 1000, 1000  # throttle down, disarm
    return ch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dev", default="/dev/input/js0")
    ap.add_argument("--monitor", action="store_true", help="print raw joystick values only")
    ap.add_argument("--synthetic", action="store_true", help="scripted sticks instead of joystick")
    ap.add_argument("--map", default="0,1,2,3,4",
                    help="joystick axis for BF channels A,E,T,R,AUX1,..; prefix '-' to invert")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--fdm-hz", type=float, default=1000.0)
    ap.add_argument("--duration", type=float, default=0.0, help="stop after N s (0 = run forever)")
    args = ap.parse_args()

    js = None
    if not args.synthetic:
        js = Joystick(args.dev)
        js.start()
        time.sleep(0.2)
        if args.monitor:
            try:
                monitor(js)
            except KeyboardInterrupt:
                print()
            return

    chmap = parse_map(args.map)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind((args.host, PWM_PORT))
    rx.setblocking(False)

    motors = [0.0] * 4
    n_motor_pkts = 0
    t0 = time.monotonic()
    next_fdm = next_rc = next_print = t0
    fdm_dt = 1.0 / args.fdm_hz
    ch = [1500] * 4 + [1000] * 12  # unmapped AUX channels stay low

    try:
        while True:
            now = time.monotonic()
            t = now - t0
            if args.duration and t > args.duration:
                break

            if now >= next_rc:  # 100 Hz RC
                next_rc += 0.01
                if args.synthetic:
                    ch[:8] = synthetic_channels(t)
                else:
                    for i, (axis, inv) in enumerate(chmap):
                        ch[i] = axis_to_us(js.axes[axis], inv)
                tx.sendto(struct.pack("<d16H", t, *ch), (args.host, RC_PORT))

            if now >= next_fdm:  # level, at rest, gyro 0
                next_fdm += fdm_dt
                pkt = struct.pack("<d3d3d4d3d3dd", t,
                                  0.0, 0.0, 0.0,       # gyro (FRD) rad/s
                                  0.0, 0.0, -G,        # specific force (FRD): 1 g up
                                  1.0, 0.0, 0.0, 0.0,  # quat (w,x,y,z), level
                                  0.0, 0.0, 0.0,       # vel ENU
                                  *HOME, 101325.0)
                tx.sendto(pkt, (args.host, FDM_PORT))

            try:
                while True:
                    data = rx.recv(64)
                    if len(data) >= 16:
                        motors = struct.unpack_from("<4f", data)
                        n_motor_pkts += 1
            except BlockingIOError:
                pass

            if now >= next_print:  # 10 Hz console line
                next_print += 0.1
                rc = " ".join(f"{c:4d}" for c in ch[:6])
                mo = " ".join(f"{m:5.3f}" for m in motors)
                end = "\n" if args.synthetic else ""
                sys.stdout.write(f"\rt={t:6.2f}  RC[A E T R A1 A2]= {rc}   "
                                 f"M[RR FR RL FL]= {mo}  pkts={n_motor_pkts}{end}")
                sys.stdout.flush()

            sleep = min(next_fdm, next_rc, next_print) - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        pass
    print()


if __name__ == "__main__":
    main()
