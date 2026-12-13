"""Measure the finger press-depth response for Stage 3.1.

For each tap the Stage 2 planner commits to (a validated (key, finger, column)
at a held palm pose), sweep the commanded press flexion and record, at each
depth: the peak key travel (mm) and whether the switch closed. This shows
whether a single switch-calibrated depth per tap can replace the fixed
PRESS_MM + extra-flex that currently bottoms keys out, and how finger id /
abduction shift the response -- the evidence for choosing a depth rule vs. RL.

Run from the repository root:

    .venv/bin/python sim/probe_finger_depth.py --sequence 0123456789.
"""

import argparse
import json

import numpy as np

import hand_model as hm
import kinematics as kn
from probe_rotary_arm import GEOMETRIES, KEYS, WRIST
from multifinger_reach import TYPING_FINGERS
from multifinger_plan import MultiFingerArm, candidate_poses


# Commanded press depths (mm, relative to keycap top). 0 = at the top,
# -4 = full bottom-out. We sweep from a shallow touch to just past bottom-out.
DEPTHS_MM = np.round(np.arange(-1.0, -5.1, -0.5), 2)
ACTUATION_MM = None  # filled from params


def tap_at_depth(arm, finger, key, column, kin, joints, palm, depth_mm):
    """Run one approach/press/retract with the press flexion set for `depth_mm`.

    Returns (peak_travel_mm, switch_closed, contacts_ok). Mirrors finger_tap but
    with the press target driven by depth_mm instead of the fixed PRESS_MM, and
    no closed-loop extra-flex, so the depth response is open-loop and clean.
    """
    height = palm[2]
    tap = kin.press_column(finger, column, height, depth_mm=depth_mm)
    if tap is None:
        return None, False, False
    start_row, press_row = tap
    flex_app = float(kn.interp(kin.flex, start_row))
    flex_press = float(kn.interp(kin.flex, press_row))
    abd = float(kin.abd[column])
    dt = arm.model.opt.timestep
    key_qpos = arm.model.joint(f"key_{key}").qposadr[0]

    def ramp(ff, ft, seconds):
        n = max(1, round(seconds / dt))
        for i in range(1, n + 1):
            arm.set_finger(finger, ff + (ft - ff) * i / n, abd)
            arm.hold_arm(joints)

    arm.seed_held(joints, arm.homes)
    ramp(flex_app, flex_app, 0.12)
    ramp(flex_app, flex_press, 0.18)
    arm.set_finger(finger, flex_press, abd)
    for _ in range(round(0.16 / dt)):
        arm.hold_arm(joints)
    result = arm.report(())
    travel = result.get("peak_travel_mm", {}).get(key, 0.0)
    closed = travel >= arm.params.key.actuation_mm
    tip = f"finger{finger + 1}_typing_tip"
    contacts_ok = (not result.get("obstacle_contacts")
                   and set(result.get("key_contact_geoms", [])) <= {tip})
    return travel, closed, contacts_ok


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", default="0123456789.")
    parser.add_argument("--timestep", type=float, default=0.001)
    args = parser.parse_args()
    if not args.sequence or set(args.sequence) - set(KEYS):
        parser.error("sequence must be nonempty digits and periods")

    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    config = json.loads((hm.ROOT / "config" / "sim-provisional.json").read_text())
    homes = {int(f): (h["flex"], h["abd"]) for f, h in config["homes"].items()}
    arm = MultiFingerArm(layout, args.timestep, GEOMETRIES["compact"], homes)
    print(f"switch actuation threshold = {arm.params.key.actuation_mm} mm")

    steps = arm.plan(args.sequence, list(candidate_poses()), validate=True)
    rows = []
    for palm_mm, joints, cover, chunk in steps:
        kin, palm = arm.pose_kin(joints)
        for key in chunk:
            finger, column = cover[key]
            abd = float(kin.abd[column])
            responses = []
            for depth in DEPTHS_MM:
                travel, closed, ok = tap_at_depth(arm, finger, key, column, kin, joints, palm, float(depth))
                responses.append((float(depth), None if travel is None else round(travel, 2), closed, ok))
            # Shallowest depth that closes the switch with a clean contact.
            good = [(d, t) for d, t, c, ok in responses if c and ok and t is not None]
            best = min(good, key=lambda dt: dt[1]) if good else None
            rows.append({"key": key, "finger": hm.FINGER_NAMES[finger], "abd": round(abd, 3),
                         "best_depth_mm": None if best is None else best[0],
                         "best_travel_mm": None if best is None else best[1],
                         "responses": responses})
            r = rows[-1]
            resp = " ".join(f"{d:+.1f}:{'' if t is None else t}{'*' if c else ''}"
                            for d, t, c, ok in responses)
            print(f"{r['key']:>2} {r['finger']:6s} abd={r['abd']:+.2f} "
                  f"best_depth={r['best_depth_mm']} travel={r['best_travel_mm']} | {resp}")

    bottomed = sum(1 for r in rows if r["best_travel_mm"] is not None and r["best_travel_mm"] >= 3.95)
    reachable = sum(1 for r in rows if r["best_depth_mm"] is not None)
    print(f"\n{reachable}/{len(rows)} taps close the switch with a clean contact at some depth; "
          f"{bottomed} of those still bottom out (>=3.95 mm) at their shallowest closing depth.")
    print("'*' marks a closed switch; number is peak travel mm; blank travel = no monotonic stroke.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
