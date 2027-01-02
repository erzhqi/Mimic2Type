"""Replay MuJoCo three-column typing poses on the real shortened SO-ARM100 + Amazing Hand.

Examples:
  .venv/bin/python hardware/short_so100/run_typing.py --sequence 5
  .venv/bin/python hardware/short_so100/run_typing.py --sequence 456
  .venv/bin/python hardware/short_so100/run_typing.py --sequence 0123456789
  .venv/bin/python hardware/short_so100/run_typing.py --sequence 5 --hold-press 5
  .venv/bin/python hardware/short_so100/run_typing.py --sequence 456 --lift-offset -1.5
"""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import select
import struct
import termios
import time

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CFG = ROOT / "config" / "hardware_short_so100.json"
DEFAULT_SCREEN = ROOT / "hardware" / "short_so100" / "columns" / "screen.json"

IOSSIOSPEED = 0x80045402
RAD_TO_STEPS = 4096.0 / (2.0 * math.pi)
DEG_TO_STEPS = 4096.0 / 360.0
# On the calibrated real hand, zero = straight, which matches MuJoCo flex = -0.86 rad.
FLEX_OFFSET = 0.86
FINGER_NAMES = ("index", "middle", "ring", "thumb")


class ServoBus:
    def __init__(self, port: str, baud: int = 1_000_000):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        fcntl.ioctl(self.fd, IOSSIOSPEED, struct.pack("I", baud))
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def close(self):
        os.close(self.fd)

    @staticmethod
    def _packet(sid: int, inst: int, params: bytes = b"") -> bytes:
        length = len(params) + 2
        chk = (~(sid + length + inst + sum(params))) & 0xFF
        return bytes([0xFF, 0xFF, sid, length, inst]) + params + bytes([chk])

    def _xfer(self, pkt: bytes, timeout: float = 0.04) -> bytes:
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, pkt)
        buf = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            r, _, _ = select.select([self.fd], [], [], max(0.0, deadline - time.monotonic()))
            if not r:
                break
            chunk = os.read(self.fd, 64)
            if not chunk:
                break
            buf.extend(chunk)
            idx = buf.find(b"\xff\xff")
            if idx != -1 and len(buf) >= idx + 4:
                flen = buf[idx + 3]
                if len(buf) >= idx + 4 + flen:
                    return bytes(buf[idx : idx + 4 + flen])
        return bytes(buf)

    def torque(self, sid: int, on: bool):
        self._xfer(self._packet(sid, 0x03, bytes([40, 1 if on else 0])))

    def move(self, sid: int, pos: float, speed: int = 300, accel: int = 20):
        p = max(0, min(4095, int(round(pos))))
        params = struct.pack("<BBHHH", 41, accel, p, 0, max(50, int(speed)))
        self._xfer(self._packet(sid, 0x03, params))

    def read_reg(self, sid: int, addr: int, n: int) -> bytes | None:
        for _ in range(3):
            resp = self._xfer(self._packet(sid, 0x02, bytes([addr, n])), timeout=0.05)
            if len(resp) >= 6 + n and resp[0] == 0xFF and resp[1] == 0xFF and resp[2] == sid:
                return resp[5 : 5 + n]
            time.sleep(0.005)
        return None


class TypingRig:
    def __init__(self, cfg: dict, screen: dict, args):
        self.cfg = cfg
        self.rows = screen["stock"]
        self.args = args
        self.bus = ServoBus(cfg["port"], cfg["baud"])
        self.all_ids = [v["id"] for v in cfg["arm"].values()] + [
            s["id"] for pair in cfg["hand"].values() for s in pair
        ]
        self.arm_speed = int(args.arm_speed)
        self.finger_speed = int(args.finger_speed)
        self.current_row = None

    def set_finger(self, name: str, flex_sim: float, abd_sim: float = 0.0):
        flex = flex_sim + FLEX_OFFSET
        m1_rad = abd_sim + flex
        m2_rad = abd_sim - flex
        s1, s2 = self.cfg["hand"][name]
        p1 = s1["zero"] + s1["sign"] * (m1_rad * RAD_TO_STEPS)
        p2 = s2["zero"] + s2["sign"] * (m2_rad * RAD_TO_STEPS)
        self.bus.move(s1["id"], p1, speed=self.finger_speed, accel=45)
        self.bus.move(s2["id"], p2, speed=self.finger_speed, accel=45)

    def park_hand(self):
        for name in ("index", "middle", "ring"):
            self.set_finger(name, -0.86, 0.0)
        self.set_finger("thumb", 0.85, 0.0)

    def move_arm(self, pan: float, lift: float, pitch: float, roll: float, wait: float = 1.8):
        off = self.cfg.get("offsets_deg", {})
        targets = {
            "pan": pan + off.get("pan", 0.0) + self.args.pan_offset,
            "lift": lift + off.get("lift", 0.0) + self.args.lift_offset,
            "pitch": pitch + off.get("pitch", 0.0) + self.args.pitch_offset,
            "roll": roll,
        }
        for name, deg in targets.items():
            j = self.cfg["arm"][name]
            steps = j["zero"] + j["sign"] * (deg * DEG_TO_STEPS)
            self.bus.move(j["id"], steps, speed=self.arm_speed, accel=12)
        time.sleep(wait)

    def go_row(self, row: str):
        if row == self.current_row:
            return
        pan, lift, pitch, roll = self.rows[row]["arm_deg"]
        if self.current_row is None:
            print(f"Approaching row {row} from above...")
            self.move_arm(pan, lift + 12.0, pitch, roll, wait=1.8)
        print(f"Moving arm to row {row} ({pan:.1f}°, {lift:.1f}°, {pitch:.1f}°, {roll:.1f}°)...")
        self.move_arm(pan, lift, pitch, roll, wait=1.8)
        self.current_row = row

    def tap(self, key: str):
        row = next((r for r in self.rows if key in r), None)
        if row is None:
            raise ValueError(f"Unsupported key {key!r} (use digits 0-9)")
        pan, lift, pitch, roll = self.rows[row]["arm_deg"]
        t = self.rows[row]["taps"][key]
        finger = FINGER_NAMES[t["finger"]]
        abd = t["abd"] * self.args.abd_sign * self.args.abd_scale
        abd += self.cfg.get("finger_abd_offset", {}).get(finger, 0.0)

        press_extra = self.args.press_extra + self.cfg.get("finger_press_offset", {}).get(finger, 0.0)
        fa = self.cfg.get("finger_arm_offset", {}).get(finger, {})
        ro = self.cfg.get("row_offsets_deg", {}).get(row, {})
        ko = self.cfg.get("key_offsets", {}).get(key, {})
        abd += ko.get("abd", 0.0)
        press_extra += ko.get("press", 0.0)
        pan += ro.get("pan", 0.0) + ko.get("pan", 0.0)
        lift += fa.get("lift", 0.0) + ro.get("lift", 0.0) + ko.get("lift", 0.0)
        pitch += fa.get("pitch", 0.0) + ro.get("pitch", 0.0) + ko.get("pitch", 0.0)

        if self.args.lift_between > 0:
            # Lift arm clear, position finger in the air, lower to tap, then lift back up
            print(f"Tap '{key}' ({finger} finger) [arm lift-and-press]...")
            hover_wait = 1.4 if self.current_row is None else 0.9
            self.move_arm(pan, lift + self.args.lift_between, pitch, roll, wait=hover_wait)
            self.current_row = row
            if self.args.hover_only:
                time.sleep(self.args.hold_press)
                return
            self.set_finger(finger, t["flex_approach"], abd)
            time.sleep(0.25)
            self.move_arm(pan, lift, pitch, roll, wait=0.8)
            self.set_finger(finger, t["flex_press"] + press_extra, abd)
            time.sleep(self.args.hold_press)
            # Snap finger straight up immediately, then lift the arm
            self.set_finger(finger, -0.86, 0.0)
            time.sleep(0.08)
            self.move_arm(pan, lift + self.args.lift_between, pitch, roll, wait=0.8)
            return

        self.go_row(row)
        if self.args.hover_only:
            time.sleep(self.args.hold_press)
            return
        print(f"Tap '{key}' ({finger} finger)...")
        self.set_finger(finger, t["flex_approach"], abd)
        time.sleep(0.35)
        self.set_finger(finger, t["flex_press"] + self.args.press_extra, abd)
        time.sleep(self.args.hold_press)
        self.set_finger(finger, t["flex_approach"], abd)
        time.sleep(0.25)
        self.set_finger(finger, -0.86, 0.0)
        time.sleep(0.35)

    def release_all(self):
        for sid in self.all_ids:
            self.bus.torque(sid, False)
        self.bus.close()
        print("Torque OFF on all 12 servos.")

    def park_and_release(self, keep_hold: bool = False):
        try:
            print("Parking hand & returning arm to safe spring rest...")
            self.park_hand()
            time.sleep(0.6)
            self.move_arm(0.0, 75.0, -65.0, 0.0, wait=1.6)
        finally:
            if keep_hold:
                # Keep arm servos energized to hold upright; relax hand servos.
                for pair in self.cfg["hand"].values():
                    for s in pair:
                        self.bus.torque(s["id"], False)
                self.bus.close()
                print("Holding arm upright (torque ON on arm, OFF on hand). Run --release to relax.")
            else:
                self.release_all()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sequence", default="5", help="Digits to type, e.g. 5, 456, 0123456789 (or '' to just park)")
    p.add_argument("--config", type=Path, default=DEFAULT_CFG)
    p.add_argument("--screen", type=Path, default=DEFAULT_SCREEN)
    p.add_argument("--arm-speed", type=int, default=230, help="Arm servo speed in steps/s (slow = smooth, no bounce)")
    p.add_argument("--finger-speed", type=int, default=1500, help="Finger servo speed in steps/s (snappy taps)")
    p.add_argument("--hold-press", type=float, default=0.14, help="Seconds to hold each key press")
    p.add_argument("--pan-offset", type=float, default=0.0, help="Extra pan offset in deg")
    p.add_argument("--lift-offset", type=float, default=0.0, help="Extra lift offset in deg (negative = lower)")
    p.add_argument("--pitch-offset", type=float, default=0.0, help="Extra pitch offset in deg")
    p.add_argument("--press-extra", type=float, default=0.0, help="Extra finger flexion on press (rad)")
    p.add_argument("--abd-sign", type=float, default=1.0, help="Set to -1 if side-to-side finger motion is flipped")
    p.add_argument("--abd-scale", type=float, default=0.25, help="Scale side-to-side finger swing (0 = straight down)")
    p.add_argument("--lift-between", type=float, default=12.0, help="Lift arm by N deg between every key tap")
    p.add_argument("--hover-only", action="store_true", help="Only hover over rows without pressing")
    p.add_argument("--no-hold", action="store_true", help="Turn arm torque OFF when done (default keeps arm locked upright)")
    p.add_argument("--release", action="store_true", help="Immediately turn torque OFF on all 12 servos and exit")
    args = p.parse_args()

    cfg = json.loads(args.config.read_text())
    screen = json.loads(args.screen.read_text())
    rig = TypingRig(cfg, screen, args)
    if args.release:
        rig.release_all()
        return

    interrupted = False
    try:
        if args.sequence:
            print("Parking hand...")
            rig.park_hand()
            time.sleep(1.0)
            for ch in args.sequence:
                rig.tap(ch)
    except KeyboardInterrupt:
        interrupted = True
        print("\nInterrupted — releasing torque.")
    finally:
        rig.park_and_release(keep_hold=(not args.no_hold) and not interrupted)


if __name__ == "__main__":
    main()
