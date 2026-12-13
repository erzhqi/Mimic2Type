"""Stage 1: per-finger reachability of numpad keys from a fixed arm/palm pose.

The compact rotary arm places the Amazing Hand palm; from a held arm pose each
finger reaches nearby keys by flexing its two servos. This module reports, for a
given arm palm pose, which typing finger can tap which key and with what top
margin, reusing the physics-free finger pose grid in `kinematics.py`.

Key fact (measured, not assumed): the arm's fixed wrist wedge makes the palm
orientation equal `Mount.rotation()` only when the shoulder+elbow pitch equals
the nominal angle the wedge was built from. At that pitch the fixed-palm mount
search's assignment holds. Away from it the palm tilts, so reachability is
recomputed from the live wrist rotation.

Run from the repository root:

    .venv/bin/python sim/multifinger_reach.py
    .venv/bin/python sim/multifinger_reach.py --palm-y-mm -171 -165 -159
"""

import argparse
import json
import time

import mujoco
import numpy as np

import hand_model as hm
import kinematics as kn
from probe_rotary_arm import GEOMETRIES, RotaryTypingArm, WRIST

TYPING_FINGERS = hm.TYPING_FINGERS  # (1, 2) = middle, ring
REACH_MARGIN_MM = 1.0


def nominal_wrist_rotation(mount):
    """Palm world rotation when the arm's shoulder+elbow pitch equals the wedge angle.

    `build_scene` sets the wrist wedge so that at the nominal shoulder+elbow the
    forearm rotation cancels and the palm lands at `mount.rotation()`. That is
    the pose the fixed-palm assignment was searched at, so reachability there
    matches the mount search.
    """
    return mount.rotation()


def reach_map(kin, params, palm_xyz, fingers=TYPING_FINGERS, margin_mm=REACH_MARGIN_MM):
    """Per finger: {key: (top_margin_mm, column)} for keys reachable from this palm pose.

    palm_xyz is the palm (wrist-body) world position in metres. `kin` must already
    carry the palm rotation for this pose.
    """
    offsets = np.asarray(palm_xyz[:2])[None]
    height = float(palm_xyz[2])
    out = {}
    for f in fingers:
        paths = kn.column_paths(kin, f, height)
        margins, columns = kn.top_margins(paths, offsets, params.key)
        reached = {}
        for i, key in enumerate(kn.KEYS):
            m = float(margins[0, i])
            if m >= margin_mm:
                reached[key] = (round(m, 2), int(columns[0, i]))
        out[f] = reached
    return out


def coverage(reach, fingers=TYPING_FINGERS):
    """Best (finger, margin) per key reachable by any finger, and the key set."""
    best = {}
    for f in fingers:
        for key, (m, _col) in reach[f].items():
            if key not in best or m > best[key][1]:
                best[key] = (f, m)
    return best


def build_kinematics(params, rotation):
    model = hm.build_spec(params, numpad=False, typing_shell=True).compile()
    hulls = hm.shell_hulls(model)
    grid = hm.load_grid()
    return kn.HandKinematics(grid, hulls, rotation), model


# --------------------------------------------------------------------------
# Stage 1 press primitive: hold the arm fixed, tap one key by flexing one
# finger. Validates reachability against the actual arm+hand MuJoCo physics.


class FixedArmHand(RotaryTypingArm):
    """Rotary arm held at one joint pose while a single finger taps a key."""

    def finger_motor_ids(self, finger):
        return [self.model.actuator(f"finger{finger + 1}_motor{m}").id for m in (1, 2)]

    def set_finger(self, finger, flex, abd):
        """Command one finger's two servos to a (flex, abd) pose, holding others."""
        m1, m2 = hm.motors_from(flex, abd)
        ids = self.finger_motor_ids(finger)
        self.data.ctrl[ids[0]] = m1
        self.data.ctrl[ids[1]] = m2

    def hold_arm(self, joints):
        """Advance one step holding the arm rigidly at `joints`.

        The arm acts as a fixture: step with gravity-compensating actuator
        control, then hard-pin the arm joint qpos/qvel *after* the step so it
        does not sag. Pinning after (not before) the step leaves the finger's
        parallel-linkage constraints intact.
        """
        self._hold_step(joints)

    def _hold_step(self, joints):
        spring = self.spring_torque()
        self.data.ctrl[self.motor_ids] = joints + (self.data.qfrc_bias[self.dofs] - spring) / 55.0
        mujoco.mj_step(self.model, self.data)
        if not np.isfinite(self.data.qpos).all():
            raise RuntimeError("Non-finite MuJoCo state")
        self.step_count = getattr(self, "step_count", 0) + 1
        self.data.qpos[self.joints] = joints
        self.data.qvel[self.dofs] = 0.0
        self.events.observe(self.data)
        for contact in self.data.contact:
            left, right = contact.geom
            for first, second in ((left, right), (right, left)):
                if first in self.obstacles:
                    self.collision_names.add(self.model.geom(first).name)
                if first in self.key_caps:
                    self.key_contact_geoms.add(self.model.geom(second).name)
        if self.viewer is not None and self.step_count % 16 == 0:
            self.viewer.sync()
            time.sleep(16 * self.model.opt.timestep)

    def seed_held(self, joints, homes):
        """Zero the scene, place the arm at `joints`, settle all fingers at home.

        `homes` maps finger index -> (flex, abd). Idle fingers sit at their
        mount-search home pose, which clears the keycaps. Fingers are settled
        dynamically from the keyframe so the parallel linkage stays on the
        correct branch (jumping qpos can flip it).
        """
        from probe_typing_shell import KeyEvents
        hm.zero_state(self.model, self.data)
        self.events = KeyEvents(self.model, self.params)
        self.data.qpos[self.joints] = joints
        self.data.qvel[:] = 0.0
        for finger, (flex, abd) in homes.items():
            self.set_finger(finger, flex, abd)
        self.data.ctrl[self.motor_ids] = joints
        mujoco.mj_forward(self.model, self.data)
        for _ in range(round(0.25 / self.model.opt.timestep)):
            self._hold_step(joints)
        self.events = KeyEvents(self.model, self.params)
        self.collision_names.clear()
        self.key_contact_geoms.clear()

    def finger_tap(self, finger, key, column, kin, joints, height, depth_mm=-5.0,
                   max_extra_flex=0.6):
        """Approach/press/retract one finger over `key` while the arm holds `joints`.

        Descends to the grid flexion that reaches `depth_mm` below the keycap top
        and settles there. A depth of about -5.0 mm closes the 2.0 mm switch with
        a light ~2.0-2.3 mm key travel across fingers and abduction (see
        sim/probe_finger_depth.py), so the key is not bottomed out. If the
        open-loop press still falls short of closing the switch -- the grid
        undershoots tip depth at off-nominal poses -- it then flexes further, up
        to `max_extra_flex`, stopping as soon as the switch closes.

        The press phases (settle-at-hover, descend, settle-at-depth, dwell) keep
        their gentle values because they set how cleanly the key lands; shorter
        values there reintroduce bottom-outs and switch bounce. Only the retract
        and return-to-hover settles were shortened, since lift-off needs no
        contact precision. See the Speed section of the plan.
        """
        tap = kin.press_column(finger, column, height, depth_mm=depth_mm)
        if tap is None:
            return {"passed": False, "error": "no monotonic press stroke"}
        start_row, press_row = tap
        flex_app = float(kn.interp(kin.flex, start_row))
        flex_press = float(kn.interp(kin.flex, press_row))
        abd = float(kin.abd[column])
        direction = np.sign(flex_press - flex_app) or 1.0
        dt = self.model.opt.timestep
        key_qpos = self.model.joint(f"key_{key}").qposadr[0]

        def ramp(flex_from, flex_to, seconds):
            steps = max(1, round(seconds / dt))
            for i in range(1, steps + 1):
                self.set_finger(finger, flex_from + (flex_to - flex_from) * i / steps, abd)
                self.hold_arm(joints)

        def switch_closed():
            return -1000 * self.data.qpos[key_qpos] >= self.params.key.actuation_mm

        ramp(flex_app, flex_app, 0.12)             # settle at hover before descending
        ramp(flex_app, flex_press, 0.18)           # descend to the commanded depth
        self.set_finger(finger, flex_press, abd)
        for _ in range(round(0.10 / dt)):          # settle at depth
            self.hold_arm(joints)
        # Only if the commanded depth did not close the switch (grid undershoot),
        # flex a little further, stopping the instant the switch closes. Settle a
        # few steps per increment so the switch reading does not lag the command
        # and overshoot the closing point.
        flex_now = flex_press
        increments = round(0.30 / dt)
        settle_per = 3
        for _ in range(increments):
            if switch_closed():
                break
            flex_now += direction * max_extra_flex / increments
            self.set_finger(finger, flex_now, abd)
            for _ in range(settle_per):
                self.hold_arm(joints)
                if switch_closed():
                    break
        for _ in range(round(0.06 / dt)):          # brief dwell pressed
            self.hold_arm(joints)
        ramp(flex_now, flex_app, 0.10)             # retract (lift-off, no contact precision)
        ramp(flex_app, flex_app, 0.03)             # back to hover
        return self.report(())


def palm_pose_at(geometry, mount, palm_xyz):
    """Arm joints that place the hand palm (wrist) at `palm_xyz` (metres).

    The wrist wedge is fixed, so the palm orientation stays `mount.rotation()`
    for any reachable target; only the arm joints change to move the palm. The
    yaw turns the palm in x about the base; shoulder+elbow set its y/z reach.
    """
    from probe_rotary_arm import pitch_joints
    base = np.array(geometry.base)
    dx, dy, dz = np.asarray(palm_xyz) - base
    # Yaw turns the base; the palm sits on a circle of radius hypot(dx, dy).
    yaw = np.arctan2(dx, dy) if dy else 0.0
    radial = np.hypot(dx, dy)
    shoulder, elbow = pitch_joints(radial, dz, *geometry.links)
    return np.array([yaw, shoulder, elbow])


def _run_pose(arm, joints, homes, kin_rotation, params, margin_mm):
    """Seed the held pose, build reach, tap each reachable numpad key. Returns (passed, failed, palm)."""
    arm.seed_held(joints, homes)
    rotation = arm.data.xmat[arm.model.body(WRIST).id].reshape(3, 3).copy()
    palm = arm.data.xpos[arm.model.body(WRIST).id].copy()
    kin = kn.HandKinematics(hm.load_grid(), hm.shell_hulls(arm.model), rotation)
    reach = reach_map(kin, params, palm, margin_mm=margin_mm)
    print(f"Arm held at palm {np.round(palm * 1000, 1)} mm.")
    passed = failed = 0
    done = set()
    for finger in TYPING_FINGERS:
        for key, (_margin, column) in sorted(reach[finger].items(),
                                             key=lambda kv: kn.KEYS.index(kv[0])):
            if key not in set("0123456789.") or key in done:
                continue
            done.add(key)
            arm.seed_held(joints, homes)
            result = arm.finger_tap(finger, key, column, kin, joints, palm[2])
            tip = f"finger{finger + 1}_typing_tip"
            ok = (result.get("events") == [[key, "down"], [key, "up"]]
                  and not result.get("obstacle_contacts")
                  and not result.get("saturated_steps")
                  and set(result.get("key_contact_geoms", [])) <= {tip})
            print(f"  {hm.FINGER_NAMES[finger]:6s} key {key}: events={result.get('events')} "
                  f"travel={result.get('peak_travel_mm', {})} "
                  f"contacts={result.get('key_contact_geoms')} {'OK' if ok else 'FAIL'}")
            passed += ok
            failed += not ok
    return passed, failed, palm


# Coverage plan: three palm poses that reach all 11 numpad keys (from the reach sweep).
COVER_POSES = [(-40, -171), (-20, -151), (-45, -195)]


def validate_press(args):
    """Hold the arm over each covering palm pose and tap every reachable numpad key."""
    params = hm.SimParams()
    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    config = json.loads((hm.ROOT / "config" / "sim-provisional.json").read_text())
    homes = {int(f): (h["flex"], h["abd"]) for f, h in config["homes"].items()}
    mount = hm.Mount(**layout["mount"])
    geometry = GEOMETRIES[args.geometry]
    arm = FixedArmHand(layout, args.timestep, 0.49, True, geometry, cad=True, stock_shell=False)

    if args.palm_x_mm is not None or args.palm_y_mm is not None:
        nominal = mount.position() * 1000
        x = args.palm_x_mm[0] if args.palm_x_mm else nominal[0]
        y = args.palm_y_mm[0] if args.palm_y_mm else nominal[1]
        poses = [(x, y)]
    elif args.all_poses:
        poses = COVER_POSES
    else:
        poses = [tuple((mount.position() * 1000)[:2])]

    total_pass = total_fail = 0
    for x, y in poses:
        z = args.palm_z_mm if args.palm_z_mm is not None else mount.position()[2] * 1000
        joints = palm_pose_at(geometry, mount, np.array([x, y, z]) / 1000)
        p, f, _ = _run_pose(arm, joints, homes, mount.rotation(), params, args.margin_mm)
        total_pass += p
        total_fail += f
    print(f"\nStage 1 press validation: {total_pass} passed, {total_fail} failed "
          f"across {len(poses)} palm pose(s).")
    return total_fail == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--geometry", default="compact", choices=["compact", "inverted"])
    parser.add_argument("--palm-x-mm", type=float, nargs="+", default=None,
                        help="Palm x positions to sample (default: nominal mount x)")
    parser.add_argument("--palm-y-mm", type=float, nargs="+", default=None,
                        help="Palm y positions to sample (default: nominal mount y)")
    parser.add_argument("--palm-z-mm", type=float, default=None,
                        help="Palm height above keycap tops (default: nominal mount z)")
    parser.add_argument("--margin-mm", type=float, default=REACH_MARGIN_MM)
    parser.add_argument("--timestep", type=float, default=0.001)
    parser.add_argument("--validate-press", action="store_true",
                        help="Tap reachable keys with the held arm in MuJoCo physics")
    parser.add_argument("--all-poses", action="store_true",
                        help="Experimental: test the 3 covering poses (needs Stage 2 palm IK; "
                             "the approximate yaw solve here mis-places off-nominal palms)")
    args = parser.parse_args()
    if args.validate_press:
        return validate_press(args)

    params = hm.SimParams()
    layout = json.loads((hm.TYPING_SHELL / "sim-layout.json").read_text())
    mount = hm.Mount(**layout["mount"])
    rotation = nominal_wrist_rotation(mount)
    kin, _model = build_kinematics(params, rotation)

    nominal = mount.position() * 1000
    xs = args.palm_x_mm if args.palm_x_mm is not None else [nominal[0]]
    ys = args.palm_y_mm if args.palm_y_mm is not None else [nominal[1]]
    z = args.palm_z_mm if args.palm_z_mm is not None else nominal[2]

    print(f"Palm rotation = nominal mount wedge. Height {z:.1f} mm. "
          f"Fingers: {[hm.FINGER_NAMES[f] for f in TYPING_FINGERS]}\n")
    results = []
    for x in xs:
        for y in ys:
            palm_xyz = np.array([x, y, z]) / 1000
            reach = reach_map(kin, params, palm_xyz, margin_mm=args.margin_mm)
            cov = coverage(reach)
            keys_sorted = sorted(cov, key=lambda k: kn.KEYS.index(k))
            per_finger = {hm.FINGER_NAMES[f]: sorted(reach[f], key=lambda k: kn.KEYS.index(k))
                          for f in TYPING_FINGERS}
            print(f"palm ({x:+.0f}, {y:+.0f}, {z:.0f}) mm -> {len(cov)} keys {keys_sorted}")
            for name, keys in per_finger.items():
                print(f"    {name:6s}: {keys}")
            results.append({"palm_mm": [x, y, z], "keys": keys_sorted,
                            "per_finger": per_finger,
                            "coverage": {k: [hm.FINGER_NAMES[v[0]], v[1]] for k, v in cov.items()}})
    return results


if __name__ == "__main__":
    main()
