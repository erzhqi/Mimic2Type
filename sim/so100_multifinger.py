"""All-fingers numpad typing on the shortened SO-ARM100 with the stock hand.

The reach gate (`so100_stock_reach.py`) showed the stock finger shells cannot
reach the keys when the hand is mounted flat along the forearm: the SO-ARM100
wrist hovers ~135-150 mm above the keytops and the fingers hang only ~130 mm,
so they fall short, and the near-flat palm sweeps only the near keys.

The compact rotary arm solves the same problem with a wrist wedge that holds the
palm ~40 mm above the keys in a near-vertical orientation; at that pose the stock
shells reach 5 keys per palm pose and all 11 across a few poses (measured).

This module adds a **mounting adapter** to the SO-ARM100 that reproduces that
working palm pose: a longer bracket that drops the hand toward the keys and a
fixed rotation that holds the palm near-vertical, so the four stock fingers can
tap by flexing while the arm only re-centres the palm between clusters.

It is built as a subclass of `probe_short_so100.ShortArm` so the arm links,
spring, masses, and stock-hand build are inherited unchanged; only the hand
mount transform and a palm-placement helper are added here. The one-finger
`ShortArm` probe is left untouched.

Run the reach gate for this adapted geometry:

    .venv/bin/python sim/so100_multifinger.py --reach-gate
"""

import argparse
import json
from types import SimpleNamespace

import mujoco
import numpy as np

import hand_model as hm
import kinematics as kn
from probe_rotary_arm import WRIST
from probe_short_so100 import ShortArm, ADAPTER, ROLL_FACE, LENGTH, OFFSET, LIMITS
from multifinger_reach import reach_map

NUMPAD = set("0123456789.")
ALL_FINGERS = tuple(range(hm.FINGERS))

# Target palm pose, copied from the compact arm's measured working pose
# (sim/multifinger_reach at the nominal mount): palm ~40 mm above the keytops,
# near-vertical, fingers splayed across the key grid.
COMPACT_PALM_ROTATION = np.array([[0.0, -0.996, 0.087],
                                  [0.0, 0.087, 0.996],
                                  [-1.0, 0.0, 0.0]])
TARGET_PALM_Z_MM = 40.0


def short_args(spring=0.38, distance_mm=295, timestep=0.001):
    return SimpleNamespace(speed_mm_s=60, distance_mm=distance_mm, aim_mm=-5, press_mm=-3,
                           lift_mm=24, roll_deg=0, spring=spring, extensions=False,
                           timestep=timestep, sequence=None, pairs=False, view=False)


class MultiFingerShortArm(ShortArm):
    """SO-ARM100 short arm with a hand adapter that holds a near-vertical palm.

    The adapter is a fixed bracket between the roll face and the hand wrist: a
    `drop_mm` extension along the forearm and a fixed `adapter_quat` rotation so
    the palm hangs near-vertical over the keys. These are the two physical knobs
    the reach gate tunes; the goal is to put the palm at the compact arm's proven
    working pose.
    """

    def __init__(self, args=None, drop_mm=0.0, adapter_quat=None):
        self._adapter_drop = drop_mm / 1000.0
        self._adapter_quat = (np.array([1.0, 0.0, 0.0, 0.0]) if adapter_quat is None
                              else np.asarray(adapter_quat, float))
        super().__init__(args or short_args())

    def set_adapter(self, drop_mm, adapter_quat):
        """Re-apply the adapter transform on the compiled model in place.

        Avoids recompiling the whole scene per search candidate: restore the
        wrist body's stock mount transform, then apply the new drop and rotation.
        """
        self._adapter_drop = drop_mm / 1000.0
        self._adapter_quat = np.asarray(adapter_quat, float)
        wid = self.model.body(WRIST).id
        self.model.body_pos[wid] = self._stock_wrist_pos + np.array([0.0, self._adapter_drop, 0.0])
        q = np.zeros(4)
        mujoco.mju_mulQuat(q, self._stock_wrist_quat, self._adapter_quat)
        self.model.body_quat[wid] = q
        mujoco.mj_setConst(self.model, self.data)

    # ShortArm.__init__ sets hand.body(WRIST).pos before attach; override the
    # hand mount by post-editing the compiled model's wrist body transform.
    def setup(self, torque, inverted=False):
        super().setup(torque, inverted)
        wid = self.model.body(WRIST).id
        # Remember the stock mount transform so the adapter can be re-applied.
        self._stock_wrist_pos = self.model.body_pos[wid].copy()
        self._stock_wrist_quat = self.model.body_quat[wid].copy()
        self.set_adapter(self._adapter_drop * 1000.0, self._adapter_quat)

    def palm_pose(self, joints):
        """Live wrist (palm) world position and rotation at an arm joint pose."""
        hm.zero_state(self.model, self.data)
        self.data.qpos[self.joints] = joints
        mujoco.mj_forward(self.model, self.data)
        wid = self.model.body(WRIST).id
        rotation = self.data.xmat[wid].reshape(3, 3).copy()
        palm = self.data.xpos[wid].copy()
        return palm, rotation


def reach_gate(arm, fingers=ALL_FINGERS, margin_mm=1.0, verbose=True, hulls=None, grid=None):
    """Sweep arm joint poses; report stock-finger reach of the 11 numpad keys.

    Uses the live wrist pose at each joint sample and the stock-shell hulls.
    Returns (best_single_pose, union_set). `hulls`/`grid` may be passed in to
    avoid rebuilding them across many candidates.
    """
    if hulls is None:
        stock = hm.build_spec(arm.params, numpad=False, typing_shell=False).compile()
        hulls = hm.shell_hulls(stock)
    if grid is None:
        grid = hm.load_grid()
    # Sweep the four joints coarsely within limits, keeping roll modest.
    best, best_pose = 0, None
    union = set()
    pans = np.deg2rad(np.arange(-20, 21, 20))
    lifts = np.deg2rad(np.arange(20, 81, 15))
    pitches = np.deg2rad(np.arange(-110, -49, 15))
    for pan in pans:
        for lift in lifts:
            for pitch in pitches:
                joints = np.array([pan, lift, pitch, 0.0])
                if np.any(joints < LIMITS[:, 0]) or np.any(joints > LIMITS[:, 1]):
                    continue
                palm, rot = arm.palm_pose(joints)
                if palm[2] < 0.015 or palm[2] > 0.090:  # keep palm in a plausible hover band
                    continue
                kin = kn.HandKinematics(grid, hulls, rot)
                reach = reach_map(kin, arm.params, palm, fingers=fingers, margin_mm=margin_mm)
                keys = {k for f in fingers for k in reach[f] if k in NUMPAD}
                union |= keys
                if len(keys) > best:
                    best = len(keys)
                    best_pose = (np.rad2deg(joints).round(1).tolist(),
                                 np.round(palm * 1000, 1).tolist(), sorted(keys))
    if verbose:
        print(f"best single-pose reach: {best} keys")
        if best_pose:
            print(f"  joints(deg)={best_pose[0]} palm(mm)={best_pose[1]} keys={best_pose[2]}")
        print(f"union over sweep: {sorted(union, key=lambda k: kn.KEYS.index(k))} ({len(union)}/11)")
    return best, union


def search_adapter(margin_mm=0.5, verbose=True):
    """Search adapter (drop, pitch about hand x) for best stock-finger reach.

    The adapter bracket extends the hand along the forearm by `drop` and pitches
    it about the hand x axis by `pitch` so the palm hangs near-vertical over the
    keys like the compact arm. Scores each candidate by the reach gate and
    returns the best (drop_mm, pitch_deg, best_single, union_size).
    """
    best = None
    stock = hm.build_spec(hm.SimParams(), numpad=False, typing_shell=False).compile()
    hulls = hm.shell_hulls(stock)
    grid = hm.load_grid()
    arm = MultiFingerShortArm()  # one scene, re-apply adapter per candidate
    for drop_mm in range(15, 46, 10):
        for pitch_deg in range(-75, -39, 10):
            half = np.deg2rad(pitch_deg) / 2
            quat = [np.cos(half), np.sin(half), 0.0, 0.0]  # rotation about hand x
            arm.set_adapter(drop_mm, quat)
            b, union = reach_gate(arm, margin_mm=margin_mm, verbose=False, hulls=hulls, grid=grid)
            score = (len(union), b)
            if best is None or score > best[0]:
                best = (score, drop_mm, pitch_deg, sorted(union, key=lambda k: kn.KEYS.index(k)))
            if verbose:
                print(f"  drop={drop_mm:3d}mm pitch={pitch_deg:+4d}deg -> "
                      f"best/pose={b} union={len(union)}/11", flush=True)
    (ulen, b), drop_mm, pitch_deg, union = best
    if verbose:
        print(f"\nBEST adapter: drop={drop_mm}mm pitch={pitch_deg}deg -> "
              f"union {ulen}/11, best single-pose {b}: {union}")
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reach-gate", action="store_true", help="Run the stock-finger reach gate")
    parser.add_argument("--search", action="store_true", help="Search adapter drop/pitch for best reach")
    parser.add_argument("--drop-mm", type=float, default=0.0, help="Adapter bracket extension (mm)")
    parser.add_argument("--adapter-quat", type=float, nargs=4, default=None,
                        help="Adapter rotation quaternion w x y z")
    parser.add_argument("--margin-mm", type=float, default=1.0)
    args = parser.parse_args()
    if args.search:
        search_adapter(margin_mm=args.margin_mm)
        return 0
    arm = MultiFingerShortArm(drop_mm=args.drop_mm, adapter_quat=args.adapter_quat)
    palm, rot = arm.palm_pose(np.array([0.0, np.deg2rad(45), np.deg2rad(-90), 0.0]))
    print(f"adapter drop={args.drop_mm} mm, quat={arm._adapter_quat.round(3).tolist()}")
    print(f"sample palm at mid pose: pos(mm)={np.round(palm*1000,1).tolist()}")
    if args.reach_gate:
        reach_gate(arm, margin_mm=args.margin_mm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
