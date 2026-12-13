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

Add --view to watch the typing run in the MuJoCo viewer (needs a display; the
planning happens first, so only the final run plays back in the window).
"""

import argparse
import json
import os

import mujoco
import numpy as np

import hand_model as hm
import kinematics as kn
from probe_rotary_arm import GEOMETRIES, KEYS, position_ik, run_with_viewer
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
        """{key: [(finger, column, margin), ...]} reachable at this held arm pose.

        Reads the live wrist rotation/translation, so yaw-induced hand rotation
        is accounted for. Each key maps to every (finger, column) that the grid
        predicts can reach it, ranked by top margin (best first), so the planner
        can fall back to another finger when the best candidate fails the
        physics switch-closure check below.
        """
        self.data.qpos[:] = 0
        self.data.qpos[self.joints] = joints
        mujoco.mj_forward(self.model, self.data)
        rotation = self.data.xmat[self.model.body(WRIST).id].reshape(3, 3).copy()
        palm = self.data.xpos[self.model.body(WRIST).id].copy()
        kin = kn.HandKinematics(self.grid, self.hulls, rotation)
        reach = reach_map(kin, self.params, palm, margin_mm=1.0)
        candidates = {}
        for finger in TYPING_FINGERS:
            for key, (margin, column) in reach[finger].items():
                if key in NUMPAD:
                    candidates.setdefault(key, []).append((finger, column, margin))
        for key in candidates:
            candidates[key].sort(key=lambda c: -c[2])
        return candidates, kin, palm

    def tap_passes(self, result, finger, key):
        """A tap is accepted only if it cleanly closes exactly this key's switch.

        Checks the physics, not the grid: one key-down/key-up for `key`, only the
        correct finger's typing tip in contact, and no obstacle or stray-key
        contacts. This rejects grid cells where the live parallel linkage settles
        on a different branch than the grid walk recorded (the finger then misses
        the keycap entirely, so the switch never closes).
        """
        tip = f"finger{finger + 1}_typing_tip"
        return (result.get("events") == [[key, "down"], [key, "up"]]
                and not result.get("obstacle_contacts")
                and set(result.get("key_contact_geoms", [])) <= {tip})

    def validate_cover(self, joints, candidates, keys, cache=None, pose_key=None, prefix=False):
        """Physics-validate taps for `keys` at a held pose; return {key: (finger, column)}.

        For each key, tries its grid candidates best-margin first and keeps the
        first one whose tap actually closes the switch. Keys with no passing
        candidate are dropped, so the planner never commits to a tap the hand
        cannot perform. `cache[(pose_key, key)]` memoizes the per-key result
        (a (finger, column) tuple or None) so a key is probed at a pose once.
        With `prefix=True`, stops at the first key that fails (the planner only
        uses the leading contiguous prefix), avoiding wasted taps past the break.
        """
        validated = {}
        kin = palm = None
        for key in keys:
            ck = (pose_key, key)
            if cache is not None and ck in cache:
                found = cache[ck]
            else:
                if kin is None:
                    kin, palm = self.pose_kin(joints)
                found = None
                for finger, column, _margin in candidates.get(key, ()):
                    self.seed_held(joints, self.homes)
                    result = self.finger_tap(finger, key, column, kin, joints, palm[2])
                    if self.tap_passes(result, finger, key):
                        found = (finger, column)
                        break
                if cache is not None:
                    cache[ck] = found
            if found is not None:
                validated[key] = found
            elif prefix:
                break
        return validated

    def plan(self, sequence, candidates, validate=True):
        """Greedy run-cover with physics validation of each chosen pose.

        Builds covers from the grid, then greedily picks the pose covering the
        longest upcoming run. Before committing a pose, it physics-validates the
        taps for that run and keeps only the keys that actually close their
        switch; the run is truncated at the first key the pose cannot type, so
        the planner re-selects (another pose, or the same key on another finger)
        for the remainder. Returns [(palm_mm, joints, cover, keys-to-type)] where
        cover is {key: (finger, column)}.
        """
        covers = []
        for palm_mm in candidates:
            joints = self.pose_for(palm_mm)
            if joints is None:
                continue
            cover, _kin, _palm = self.coverage_at(joints)
            covers.append((palm_mm, joints, cover))
        steps = []
        validation_cache = {}
        i = 0
        while i < len(sequence):
            ranked = []
            for palm_mm, joints, cover in covers:
                n = 0
                while i + n < len(sequence) and sequence[i + n] in cover:
                    n += 1
                if n > 0:
                    ranked.append((n, palm_mm, joints, cover))
            ranked.sort(key=lambda r: -r[0])
            if not ranked:
                raise ValueError(f"key {sequence[i]!r} unreachable from any candidate palm pose")
            committed = None
            if not validate:
                predicted_len, palm_mm, joints, cover = ranked[0]
                run = sequence[i:i + predicted_len]
                committed = (palm_mm, joints,
                             {k: (cover[k][0][0], cover[k][0][1]) for k in run}, run)
            else:
                # Validate poses best-predicted first; commit to the one with the
                # longest validated prefix, stopping early once a pose's validated
                # prefix is at least as long as every remaining pose could predict.
                best = None  # (good_len, palm_mm, joints, taps, run_prefix)
                for predicted_len, palm_mm, joints, cover in ranked:
                    if best is not None and predicted_len <= best[0]:
                        break  # no remaining pose can beat the current best prefix
                    run = sequence[i:i + predicted_len]
                    validated = self.validate_cover(joints, cover, run, cache=validation_cache,
                                                    pose_key=tuple(palm_mm), prefix=True)
                    good = 0
                    while good < len(run) and run[good] in validated:
                        good += 1
                    if good > 0 and (best is None or good > best[0]):
                        taps = {run[j]: validated[run[j]] for j in range(good)}
                        best = (good, palm_mm, joints, taps, run[:good])
                if best is not None:
                    _good, palm_mm, joints, taps, run = best
                    committed = (palm_mm, joints, taps, run)
            if committed is None:
                raise ValueError(f"key {sequence[i]!r} fails the switch-closure check at every "
                                 f"candidate palm pose (grid branch mismatch); no feasible tap")
            palm_mm, joints, taps, run = committed
            steps.append((palm_mm, joints, taps, run))
            i += len(run)
        return steps

    def move_palm(self, joints, seconds=0.5):
        """Move the arm to a held pose, fingers at home, with a smooth ramp.

        The following tap's `pose_kin`/`seed_held` re-settles the pose, so the
        post-ramp hold here only needs to be long enough to catch a collision or
        tracking error during the move, not to fully settle.
        """
        start = self.data.qpos[self.joints].copy()
        dt = self.model.opt.timestep
        for finger, (flex, abd) in self.homes.items():
            self.set_finger(finger, flex, abd)
        steps = max(1, round(seconds / dt))
        for i in range(1, steps + 1):
            t = i / steps
            target = start + (joints - start) * t * t * (3 - 2 * t)
            self._hold_step(target)
        for _ in range(round(0.10 / dt)):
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
                finger, column = cover[key]
                # Re-settle the held pose before each tap so a prior tap's
                # finger pose does not carry over (abduction jumps can flip
                # the parallel linkage).
                self.seed_held(joints, self.homes)
                before = self.step_count
                result = self.finger_tap(finger, key, column, kin, joints, palm[2])
                action_steps += self.step_count - before
                tapped = result.get("events", [])
                ok = self.tap_passes(result, finger, key)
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
    parser.add_argument("--no-validate", action="store_true",
                        help="Skip per-pose physics switch-closure validation (grid-only plan)")
    parser.add_argument("--view", action="store_true",
                        help="Show the typing run in the MuJoCo viewer (needs a display)")
    args = parser.parse_args()
    if not args.sequence or set(args.sequence) - set(KEYS):
        parser.error("sequence must be nonempty digits and periods")
    if args.view and args.plan_only:
        parser.error("--view has nothing to show with --plan-only")
    if args.view and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("--view needs a display (DISPLAY/WAYLAND_DISPLAY is unset); "
                     "run on a machine with a GUI, or drop --view for a headless run")

    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    config = json.loads((hm.ROOT / "config" / "sim-provisional.json").read_text())
    homes = {int(f): (h["flex"], h["abd"]) for f, h in config["homes"].items()}
    geometry = GEOMETRIES[args.geometry]
    arm = MultiFingerArm(layout, args.timestep, geometry, homes)

    # Plan before opening the viewer so its physics validation (many trial taps)
    # does not play back in the window; the viewer shows only the final run.
    steps = arm.plan(args.sequence, list(candidate_poses()), validate=not args.no_validate)
    print(f"Plan for {args.sequence!r}: {len(steps)} palm pose(s)")
    for palm_mm, joints, cover, chunk in steps:
        fingers = "".join(hm.FINGER_NAMES[cover[k][0]][0] for k in chunk)  # per-key finger initial
        print(f"  palm {tuple(palm_mm)} mm (yaw {np.rad2deg(joints[0]):+.1f} deg) -> '{chunk}' [{fingers}]")
    if args.plan_only:
        return 0

    report = run_with_viewer(arm, lambda: arm.type_sequence(steps)) if args.view \
        else arm.type_sequence(steps)
    print(json.dumps({"sequence": args.sequence, "passed": report["passed"],
                      "arm_moves": report["arm_moves"], "time_s": report["time_s"],
                      "baseline_one_finger_moves": len(args.sequence),
                      "baseline_one_finger_time_s": 27.472,
                      "per_key": report["per_key"]}, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
