"""Reach gate: can the stock finger shells reach the numpad from the SO-ARM100?

Before building an all-fingers planner or RL on the shortened SO-ARM100 arm, this
answers the Stage-1-style feasibility question the project plan insists on
("reach, not press depth, is the hard limit"): held at a fixed arm pose, how many
of the 11 numpad keys can the four Pollen *stock* finger shells tap by flexing,
and how few palm poses cover all 11?

It reuses the physics-free finger pose grid (`hand_model.load_grid`, which stores
shell *body* poses, independent of the shell mesh) and the reach map from
`multifinger_reach`, but with:
  - the stock-shell contact hulls (`shell_hulls` of a typing_shell=False model),
    not the narrow typing tip;
  - all four fingers, not just the two typing fingers;
  - the live wrist pose/rotation read from the actual SO-ARM100 scene
    (`probe_short_so100.ShortArm`) at each held arm pose.

No physics press is run here; this is a kinematic reach sweep to decide whether
the combination is viable. Run from the repository root:

    .venv/bin/python sim/so100_stock_reach.py
"""

import argparse
import json
from types import SimpleNamespace

import mujoco
import numpy as np

import hand_model as hm
import kinematics as kn
from probe_rotary_arm import WRIST
from probe_short_so100 import ShortArm
from multifinger_reach import reach_map

NUMPAD = set("0123456789.")
ALL_FINGERS = tuple(range(hm.FINGERS))  # 0..3 = index, middle, ring, thumb


def short_args(spring=0.38, distance_mm=295, timestep=0.001):
    """Spring-assisted 295 mm short-arm config (the arm-with-spring target)."""
    return SimpleNamespace(speed_mm_s=60, distance_mm=distance_mm, aim_mm=-5, press_mm=-3,
                           lift_mm=24, roll_deg=0, spring=spring, extensions=False,
                           timestep=timestep, sequence=None, pairs=False, view=False)


def greedy_cover(pose_reach):
    """Fewest palm poses whose union covers all reachable numpad keys.

    pose_reach: list of (label, set_of_keys). Returns (chosen_labels, covered).
    """
    universe = set().union(*(keys for _, keys in pose_reach)) if pose_reach else set()
    remaining = set(universe)
    chosen = []
    pool = list(pose_reach)
    while remaining:
        best = max(pool, key=lambda lk: len(lk[1] & remaining))
        gain = best[1] & remaining
        if not gain:
            break
        chosen.append(best[0])
        remaining -= gain
    return chosen, universe


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--margin-mm", type=float, default=1.0,
                        help="Minimum top margin to count a key as reachable")
    parser.add_argument("--spring", type=float, default=0.38)
    parser.add_argument("--timestep", type=float, default=0.001)
    parser.add_argument("--fingers", default="all", choices=["all", "typing"],
                        help="Which fingers may tap (all four stock, or the two typing fingers)")
    args = parser.parse_args()

    fingers = ALL_FINGERS if args.fingers == "all" else hm.TYPING_FINGERS
    arm = ShortArm(short_args(spring=args.spring, timestep=args.timestep))
    params = arm.params

    # Stock-shell contact hulls from a typing_shell=False hand (the stock shell is
    # the finger's own distal_shell; no narrow typing tip is added).
    stock_model = hm.build_spec(params, numpad=False, typing_shell=False).compile()
    hulls = hm.shell_hulls(stock_model)
    grid = hm.load_grid()

    wrist_id = arm.model.body(WRIST).id

    # Sweep the arm over a grid of hover palm positions. The stock fingers hang
    # ~130 mm below the wrist, and the SO-ARM100 wrist naturally hovers ~135 mm
    # above the keytops, so the fingers only reach the keys in a narrow low band
    # (wrist ~110-117 mm). Command hover z near the keytop plane to sit there.
    xs_mm = range(-30, 31, 10)
    ys_mm = range(-150, -95, 10)
    hover_zs_mm = (5.0, 0.0, -5.0, -10.0)  # commanded contact heights to probe the reachable band

    print(f"SO-ARM100 short arm (spring={args.spring}), stock shells, "
          f"fingers={[hm.FINGER_NAMES[f] for f in fingers]}, margin>={args.margin_mm} mm\n")

    pose_reach = []
    all_reached = set()
    for x in xs_mm:
        for y in ys_mm:
            for hover_z_mm in hover_zs_mm:
                target = np.array([x, y, hover_z_mm]) / 1000
                # Place the palm by solving the arm IK for this hover target, then
                # read the live wrist pose/rotation (accounts for roll/pitch).
                try:
                    joints = arm.ik(target)
                except ValueError:
                    continue
                hm.zero_state(arm.model, arm.data)
                arm.data.qpos[arm.joints] = joints
                mujoco.mj_forward(arm.model, arm.data)
                rotation = arm.data.xmat[wrist_id].reshape(3, 3).copy()
                palm = arm.data.xpos[wrist_id].copy()
                kin = kn.HandKinematics(grid, hulls, rotation)
                reach = reach_map(kin, params, palm, fingers=fingers, margin_mm=args.margin_mm)
                keys = {k for f in fingers for k in reach[f] if k in NUMPAD}
                if keys:
                    label = f"({x:+d},{y:+d},z{hover_z_mm:+.0f})"
                    per_finger = {hm.FINGER_NAMES[f]: sorted((k for k in reach[f] if k in NUMPAD),
                                                             key=lambda k: kn.KEYS.index(k))
                                  for f in fingers}
                    pose_reach.append((label, keys))
                    all_reached |= keys
                    shown = {n: v for n, v in per_finger.items() if v}
                    print(f"palm {label} mm (wrist {np.round(palm*1000,1)}): "
                          f"{len(keys)} keys {sorted(keys, key=lambda k: kn.KEYS.index(k))}")
                    for n, v in shown.items():
                        print(f"    {n:6s}: {v}")

    print("\n=== reach gate summary ===")
    print(f"poses sampled with any reach: {len(pose_reach)}")
    print(f"union of reachable numpad keys: {sorted(all_reached, key=lambda k: kn.KEYS.index(k))} "
          f"({len(all_reached)}/11)")
    chosen, universe = greedy_cover(pose_reach)
    if len(universe) >= 11:
        print(f"GATE PASS: all 11 keys reachable; greedy cover uses {len(chosen)} palm pose(s): {chosen}")
    else:
        missing = NUMPAD - universe
        print(f"GATE CONCERN: only {len(universe)}/11 keys reachable from any sampled pose; "
              f"missing {sorted(missing, key=lambda k: kn.KEYS.index(k))}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
