"""Stage 2: plan multi-finger numpad typing with arm moves only when needed.

The compact rotary arm places the palm over a cluster of keys; within that
cluster the middle and ring fingers tap keys by flexing, with no arm motion.
The arm repositions only when the next character is unreachable from the
current palm pose. A greedy run-cover planner picks each palm pose to cover the
longest run of upcoming characters.

This executes the plan in the full arm+hand MuJoCo scene with switch checking
and reports arm moves and simulated time against the one-finger baseline
(`sim/probe_rotary_arm.py --geometry compact --counterbalance`, 27.472 s for
`0123456789.`).

Run from the repository root:

    .venv/bin/python sim/multifinger_plan.py --sequence 0123456789.
"""

import argparse
import json

import mujoco
import numpy as np

import hand_model as hm
import kinematics as kn
from probe_rotary_arm import GEOMETRIES, KEYS, position_ik
from multifinger_reach import FixedArmHand, WRIST, reach_map, TYPING_FINGERS

NUMPAD = set("0123456789.")
PALM_Z_MM = 40.0


def candidate_poses(x_range=range(-55, 16, 5), y_range=range(-200, -128, 5), z_mm=PALM_Z_MM):
    for x in x_range:
        for y in y_range:
            yield x, y, z_mm


class MultiFingerArm(FixedArmHand):
    """Fixed-palm multi-finger typing with planned arm repositioning."""

    def __init__(self, layout, timestep, geometry, homes):
        super().__init__(layout, timestep, 0.49, True, geometry, cad=True, stock_shell=False)
        self.geometry = geometry
        self.homes = homes
        self.grid = hm.load_grid()
        self.hulls = hm.shell_hulls(self.model)
        self.params = hm.SimParams()

    def pose_for(self, palm_mm):
        """Arm joints that place the palm at `palm_mm`, or None if unreachable."""
        try:
            return position_ik(np.array(palm_mm) / 1000, (0, 0, 0), self.geometry)
        except ValueError:
            return None

    def coverage_at(self, joints):
        """{key: (finger, column, margin)} reachable at this held arm pose.

        Reads the live wrist rotation/translation, so yaw-induced hand rotation
        is accounted for.
        """
        self.data.qpos[:] = 0
        self.data.qpos[self.joints] = joints
        mujoco.mj_forward(self.model, self.data)
        rotation = self.data.xmat[self.model.body(WRIST).id].reshape(3, 3).copy()
        palm = self.data.xpos[self.model.body(WRIST).id].copy()
        kin = kn.HandKinematics(self.grid, self.hulls, rotation)
        reach = reach_map(kin, self.params, palm, margin_mm=1.0)
        cover = {}
        for finger in TYPING_FINGERS:
            for key, (margin, column) in reach[finger].items():
                if key in NUMPAD and (key not in cover or margin > cover[key][2]):
                    cover[key] = (finger, column, margin)
        return cover, kin, palm

    def plan(self, sequence, candidates):
        """Greedy run-cover: list of (palm_mm, joints, cover, keys-to-type)."""
        covers = []
        for palm_mm in candidates:
            joints = self.pose_for(palm_mm)
            if joints is None:
                continue
            cover, _kin, _palm = self.coverage_at(joints)
            covers.append((palm_mm, joints, cover))
        steps = []
        i = 0
        while i < len(sequence):
            best, best_len = None, 0
            for palm_mm, joints, cover in covers:
                n = 0
                while i + n < len(sequence) and sequence[i + n] in cover:
                    n += 1
                if n > best_len:
                    best_len, best = n, (palm_mm, joints, cover)
            if best_len == 0:
                raise ValueError(f"key {sequence[i]!r} unreachable from any candidate palm pose")
            palm_mm, joints, cover = best
            steps.append((palm_mm, joints, cover, sequence[i:i + best_len]))
            i += best_len
        return steps

    def move_palm(self, joints, seconds=0.6):
        """Move the arm to a held pose, fingers at home, with a smooth ramp."""
        start = self.data.qpos[self.joints].copy()
        dt = self.model.opt.timestep
        for finger, (flex, abd) in self.homes.items():
            self.set_finger(finger, flex, abd)
        steps = max(1, round(seconds / dt))
        for i in range(1, steps + 1):
            t = i / steps
            target = start + (joints - start) * t * t * (3 - 2 * t)
            self._hold_step(target)
        for _ in range(round(0.15 / dt)):
            self._hold_step(joints)

    def pose_kin(self, joints):
        """Settle the held pose and return (kin, palm) for finger taps."""
        self.seed_held(joints, self.homes)
        rotation = self.data.xmat[self.model.body(WRIST).id].reshape(3, 3).copy()
        palm = self.data.xpos[self.model.body(WRIST).id].copy()
        return kn.HandKinematics(self.grid, self.hulls, rotation), palm

    def type_sequence(self, steps):
        """Execute the plan, tapping each key with its finger. Returns a report."""
        self.seed_held(steps[0][1], self.homes)
        dt = self.model.opt.timestep
        self.step_count = 0
        action_steps = 0  # arm-move and tap steps, excluding per-tap re-seed settles
        events = []
        moves = 0
        per_key = []
        failed = False
        for index, (palm_mm, joints, cover, chunk) in enumerate(steps):
            if index > 0:
                before = self.step_count
                self.move_palm(joints)
                action_steps += self.step_count - before
                moves += 1
            kin, palm = self.pose_kin(joints)
            for key in chunk:
                finger, column, _margin = cover[key]
                # Re-settle the held pose before each tap so a prior tap's
                # finger pose does not carry over (abduction jumps can flip
                # the parallel linkage).
                self.seed_held(joints, self.homes)
                before = self.step_count
                result = self.finger_tap(finger, key, column, kin, joints, palm[2])
                action_steps += self.step_count - before
                tapped = result.get("events", [])
                tip = f"finger{finger + 1}_typing_tip"
                ok = (tapped == [[key, "down"], [key, "up"]]
                      and not result.get("obstacle_contacts")
                      and set(result.get("key_contact_geoms", [])) <= {tip})
                per_key.append({"key": key, "finger": hm.FINGER_NAMES[finger],
                                "events": tapped, "ok": ok,
                                "travel": result.get("peak_travel_mm"),
                                "contacts": result.get("key_contact_geoms")})
                events.extend(tapped)
                if not ok:
                    failed = True
                    break
            if failed:
                break
        expected = [[k, e] for k in "".join(c for *_, c in steps) for e in ("down", "up")]
        passed = not failed and events == expected
        return {"passed": passed, "arm_moves": moves,
                "time_s": round(action_steps * dt, 3),
                "per_key": per_key}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", default="0123456789.")
    parser.add_argument("--geometry", default="compact", choices=["compact"])
    parser.add_argument("--timestep", type=float, default=0.001)
    parser.add_argument("--plan-only", action="store_true", help="Print the plan, do not simulate")
    args = parser.parse_args()
    if not args.sequence or set(args.sequence) - set(KEYS):
        parser.error("sequence must be nonempty digits and periods")

    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    config = json.loads((hm.ROOT / "config" / "sim-provisional.json").read_text())
    homes = {int(f): (h["flex"], h["abd"]) for f, h in config["homes"].items()}
    geometry = GEOMETRIES[args.geometry]
    arm = MultiFingerArm(layout, args.timestep, geometry, homes)

    steps = arm.plan(args.sequence, list(candidate_poses()))
    print(f"Plan for {args.sequence!r}: {len(steps)} palm pose(s)")
    for palm_mm, joints, _cover, chunk in steps:
        print(f"  palm {tuple(palm_mm)} mm (yaw {np.rad2deg(joints[0]):+.1f} deg) -> '{chunk}'")
    if args.plan_only:
        return 0

    report = arm.type_sequence(steps)
    print(json.dumps({"sequence": args.sequence, "passed": report["passed"],
                      "arm_moves": report["arm_moves"], "time_s": report["time_s"],
                      "baseline_one_finger_moves": len(args.sequence),
                      "baseline_one_finger_time_s": 27.472,
                      "per_key": report["per_key"]}, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
