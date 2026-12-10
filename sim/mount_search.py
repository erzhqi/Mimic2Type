"""Choose the provisional palm mount and key set for the fixed palm (M4a).

Each finger taps by flexing at a fixed abduction, and each key may use its own
abduction. A finger's two joints move its tip over a surface, and that surface
meets the keycap plane along a curve, so one finger can press only the keys
that lie along that curve. With the palm fixed, no mount reaches all of the
digit keys and `.` (see the plan, section 8.1). The search therefore varies the
palm position (x, y, z), yaw, and pitch, assigns each key to the finger with the
largest margin, and ranks mounts by how many keys they reach, then by the
smallest margin between a press path and the edge of a keycap top. The best
mounts are checked for clearance from neighboring keycaps, the desk, the palm,
and the idle fingers at their home poses.

Writes config/sim-provisional.json and results/m4a/mount_search.json.
"""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import hand_model as hm
import kinematics as kn

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "sim-provisional.json"
RESULTS = ROOT / "results" / "m4a"

CANDIDATE_KEYS = list("0123456789.")
REACH_MARGIN_MM = 1.0       # a key counts as reachable at this margin from the top edge
NEIGHBOR_MIN_MM = 1.0
FINGER_GAP_MIN_MM = 2.0
PALM_MIN_MM = 5.0
HOME_CLEARANCE_MM = 8.0     # idle fingers and thumb stay this far above the keycap tops
LIFT_MM = 12.0              # transit height of a finger above its key


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yaw", type=float, nargs="+", default=list(range(-90, 91, 15)))
    parser.add_argument("--pitch", type=float, nargs="+", default=list(range(-40, 41, 10)))
    parser.add_argument("--height-mm", type=float, nargs=3, default=[20, 140, 10], metavar=("MIN", "MAX", "STEP"))
    parser.add_argument("--xy-step-mm", type=float, default=5.0)
    parser.add_argument("--keys", nargs="+", default=CANDIDATE_KEYS)
    parser.add_argument("--min-keys", type=int, default=4)
    parser.add_argument("--refine", type=int, default=12, help="Coarse mounts to refine")
    parser.add_argument("--finalists", type=int, default=60)
    parser.add_argument("--choose-only", action="store_true",
                        help="Skip the search; re-pick from results/m4a/mount_search.json with new limits")
    parser.add_argument("--neighbor-min", type=float, default=NEIGHBOR_MIN_MM, help="mm to the nearest other keycap")
    parser.add_argument("--gap-min", type=float, default=FINGER_GAP_MIN_MM, help="mm between fingers")
    return parser.parse_args()


def palm_offsets(kin, step, around=None, span=None):
    contact = kin.contact[..., :2]
    lo = np.nanmin(contact, axis=(0, 1, 2)); hi = np.nanmax(contact, axis=(0, 1, 2))
    if around is None:
        x_lo, x_hi = -0.040 - hi[0], 0.060 - lo[0]
        y_lo, y_hi = -0.050 - hi[1], 0.050 - lo[1]
    else:
        x_lo, x_hi = around[0] - span, around[0] + span
        y_lo, y_hi = around[1] - span, around[1] + span
    xs = np.arange(np.ceil(x_lo / step) * step, x_hi + 1e-9, step)
    ys = np.arange(np.ceil(y_lo / step) * step, y_hi + 1e-9, step)
    return np.array([(x, y) for x in xs for y in ys])


def score_mount(kin, height, offsets, params, keys):
    """Per offset: key count, score, and the best finger and column for every key."""
    margins, columns = [], []
    for f in range(hm.FINGERS):
        m, c = kn.top_margins(kn.column_paths(kin, f, height), offsets, params.key, keys=keys)
        margins.append(m); columns.append(c)
    margins = np.stack(margins); columns = np.stack(columns)             # (F, T, K)
    finger = margins.argmax(axis=0)                                      # (T, K)
    best = margins.max(axis=0)
    reach = best >= REACH_MARGIN_MM
    count = reach.sum(axis=1)
    smallest = np.where(reach, best, np.inf).min(axis=1)
    score = np.where(count > 0, count * 10 + np.minimum(smallest, 9.0), -np.inf)
    column = np.take_along_axis(columns, finger[None], 0)[0]
    return count, score, finger, column, reach


def coarse(args, grid, hulls, params):
    heights = np.arange(args.height_mm[0], args.height_mm[1] + 1e-9, args.height_mm[2]) / 1000
    found = []
    for yaw in args.yaw:
        for pitch in args.pitch:
            kin = kn.HandKinematics(grid, hulls, hm.Mount(yaw_deg=yaw, pitch_deg=pitch).rotation())
            for height in heights:
                offsets = palm_offsets(kin, args.xy_step_mm / 1000)
                count, score, *_ = score_mount(kin, height, offsets, params, args.keys)
                for t in np.argsort(-score)[:3]:
                    if count[t] >= args.min_keys:
                        found.append((float(score[t]), yaw, pitch, float(height), offsets[t]))
        best = max((f[0] for f in found), default=float("nan"))
        print(f"yaw {yaw:+.0f}: best score so far {best:.2f} (keys*10 + smallest margin)", flush=True)
    found.sort(key=lambda f: -f[0])
    return found


def refine(seeds, grid, hulls, params, keys):
    found = []
    for _, yaw, pitch, height, offset in seeds:
        for d_yaw in (-5, -2.5, 0, 2.5, 5):
            for d_pitch in (-5, -2.5, 0, 2.5, 5):
                kin = kn.HandKinematics(grid, hulls, hm.Mount(yaw_deg=yaw + d_yaw, pitch_deg=pitch + d_pitch).rotation())
                for d_height in (-0.005, -0.0025, 0, 0.0025, 0.005):
                    offsets = palm_offsets(kin, 0.001, around=offset, span=0.006)
                    count, score, finger, column, reach = score_mount(kin, height + d_height, offsets, params, keys)
                    for t in np.argsort(-score)[:2]:
                        if not np.isfinite(score[t]):
                            continue
                        assignment = {}
                        for i, key in enumerate(keys):
                            if reach[t, i]:
                                assignment.setdefault(int(finger[t, i]), []).append(key)
                        found.append({"score": float(score[t]), "keys": int(count[t]), "assignment": assignment,
                                      "mount": {"x_mm": float(offsets[t, 0] * 1000), "y_mm": float(offsets[t, 1] * 1000),
                                                "z_mm": float((height + d_height) * 1000),
                                                "yaw_deg": yaw + d_yaw, "pitch_deg": pitch + d_pitch}})
    found.sort(key=lambda f: -f["score"])
    return found


def best_columns(kin, translation, params, assignment):
    """Best column for each assigned key at the actual palm position."""
    offset = translation[None, :2]
    columns = {}
    for f, keys in assignment.items():
        paths = kn.column_paths(kin, f, translation[2])
        margin, column = kn.top_margins(paths, offset, params.key, keys=keys)
        columns[f] = {k: (int(column[0, i]), float(margin[0, i])) for i, k in enumerate(keys)}
    return columns


def home_pose(kin, f, translation, params):
    """Grid (row, column) where finger f is parked: lowest flexion that clears the keys."""
    j0 = int(np.argmin(np.abs(kin.abd)))
    best = None
    for i in range(len(kin.flex)):
        if not kin.valid[i, j0, f]:
            continue
        verts = kin.finger_vertices(i, j0, f, translation)
        height = verts[:, 2].min() * 1000
        clearance = kn.clearance_to_keys(verts[::3], kn.KEYS, params.key)
        score = min(height, clearance)
        if best is None or score > best[0] + 1e-9:
            best = (score, i, j0)
        if height >= HOME_CLEARANCE_MM and clearance >= HOME_CLEARANCE_MM:
            return i, j0, min(height, clearance)
    return best[1], best[2], best[0]


def thumb_home(kin, translation, params):
    best = None
    for i in range(0, len(kin.flex), 3):
        for j in range(0, len(kin.abd), 3):
            if not kin.valid[i, j, 3]:
                continue
            verts = kin.finger_vertices(i, j, 3, translation)
            clearance = kn.clearance_to_keys(verts[::4], kn.KEYS, params.key)
            desk = verts[:, 2].min() * 1000 + kn.DESK_BELOW_TOP_MM
            score = min(clearance, desk)
            if best is None or score > best[0]:
                best = (score, i, j)
    return best[1], best[2], best[0]


def check(finalist, grid, hulls, params, model):
    mount = hm.Mount(**finalist["mount"])
    kin = kn.HandKinematics(grid, hulls, mount.rotation())
    translation = mount.position()
    palm = kn.palm_vertices(model, mount.rotation(), translation)
    palm_clearance = kn.clearance_to_keys(palm, kn.KEYS, params.key)
    palm_desk = palm[:, 2].min() * 1000 + kn.DESK_BELOW_TOP_MM
    homes = {f: home_pose(kin, f, translation, params) for f in range(3)}
    homes[3] = thumb_home(kin, translation, params)
    idle = {f: cKDTree(kin.finger_vertices(i, j, f, translation)) for f, (i, j, _) in homes.items()}
    assignment = {int(f): keys for f, keys in finalist["assignment"].items()}
    columns = best_columns(kin, translation, params, assignment)
    taps, worst_neighbor, worst_gap, worst_prox, worst_desk, worst_top = [], np.inf, np.inf, np.inf, np.inf, np.inf
    for f, keys in assignment.items():
        others = [(g, idle[g]) for g in idle if g != f]
        for key in keys:
            column, _ = columns[f][key]
            if column < 0:
                return {**finalist, "passed": False, "reason": f"no tap for {key}"}
            tap, gap = kn.evaluate_tap(kin, f, key, column, translation, params.key, others)
            lift = kin.press_column(f, column, translation[2], approach_mm=LIFT_MM)
            flex_lift = float(kn.interp(kin.flex, lift[0])) if lift else tap.flex_approach
            taps.append({**tap.__dict__, "flex_lift": flex_lift, "lift_ok": lift is not None})
            worst_neighbor = min(worst_neighbor, tap.neighbor_clearance_mm)
            worst_gap = min(worst_gap, gap)
            worst_prox = min(worst_prox, tap.proximal_margin_mm)
            worst_desk = min(worst_desk, tap.desk_clearance_mm)
            worst_top = min(worst_top, tap.top_margin_mm)
    worst_desk = min(worst_desk, palm_desk)
    checks = {"top_margin_mm": worst_top, "neighbor_clearance_mm": worst_neighbor,
              "finger_gap_mm": worst_gap, "proximal_margin_mm": worst_prox, "desk_clearance_mm": worst_desk,
              "palm_clearance_mm": palm_clearance, "home_clearance_mm": min(h[2] for h in homes.values())}
    passed = (worst_neighbor >= NEIGHBOR_MIN_MM and worst_gap >= FINGER_GAP_MIN_MM
              and worst_prox >= kn.PROXIMAL_MARGIN_MM and worst_desk >= kn.DESK_MARGIN_MM
              and palm_clearance >= PALM_MIN_MM and checks["home_clearance_mm"] >= 3.0)
    return {**finalist, **{k: float(v) for k, v in checks.items()}, "passed": bool(passed),
            "score_mm": float(min(worst_top, worst_neighbor)),
            "homes": {str(f): {"row": int(i), "column": int(j), "flex": float(kin.flex[i]), "abd": float(kin.abd[j])}
                      for f, (i, j, _) in homes.items()}, "taps": taps}


def choose(args):
    saved = json.loads((RESULTS / "mount_search.json").read_text())
    ranking = saved["ranking"]
    for c in ranking:
        c["passed"] = bool(c.get("neighbor_clearance_mm", -9) >= args.neighbor_min
                           and c.get("finger_gap_mm", -9) >= args.gap_min
                           and c.get("proximal_margin_mm", -9) >= kn.PROXIMAL_MARGIN_MM
                           and c.get("desk_clearance_mm", -9) >= kn.DESK_MARGIN_MM
                           and c.get("palm_clearance_mm", -9) >= PALM_MIN_MM
                           and c.get("home_clearance_mm", -9) >= 3.0)
    ranking = [c for c in ranking if c["passed"] and len(c["taps"]) >= args.min_keys]
    if not ranking:
        raise SystemExit("No mount passes these limits.")
    ranking.sort(key=lambda c: (-c["keys"], -c["score_mm"]))
    best = ranking[0]
    config = json.loads(CONFIG.read_text()) if CONFIG.exists() else {}
    config.update({
        "calibration_id": "sim-provisional", "provisional": True, "layout_id": "sim-" + "".join(sorted(t["key"] for t in best["taps"])),
        "mount": best["mount"],
        "assignment": {hm.FINGER_NAMES[int(f)]: k for f, k in best["assignment"].items()},
        "homes": best["homes"], "taps": best["taps"],
        "mount_search": {"created": saved["created"], "score_mm": best["score_mm"], "top_margin_mm": best["top_margin_mm"],
                         "neighbor_clearance_mm": best["neighbor_clearance_mm"], "finger_gap_mm": best["finger_gap_mm"],
                         "limits": {"neighbor_min_mm": args.neighbor_min, "gap_min_mm": args.gap_min}},
    })
    CONFIG.parent.mkdir(exist_ok=True)
    CONFIG.write_text(json.dumps(config, indent=2) + "\n")
    print(f"Chose {best['keys']} keys {config['assignment']} at {best['mount']}; top margin {best['top_margin_mm']:.2f} mm, "
          f"neighbors {best['neighbor_clearance_mm']:.2f} mm, fingers {best['finger_gap_mm']:.2f} mm.")


def main():
    args = parse_args()
    if args.choose_only:
        return choose(args)
    params = hm.SimParams()
    grid = hm.load_grid()
    model = hm.build_spec(params, numpad=False).compile()
    hulls = hm.shell_hulls(model)
    seeds = coarse(args, grid, hulls, params)
    print(f"{len(seeds)} coarse mounts; best score {seeds[0][0]:.2f}" if seeds else "no reachable mounts")
    if not seeds:
        raise SystemExit(f"No mount reaches {args.min_keys} keys.")
    distinct, taken = [], set()
    for seed in seeds:
        tag = (seed[1], seed[2], round(seed[3] * 100))
        if tag not in taken:
            taken.add(tag); distinct.append(seed)
        if len(distinct) >= args.refine:
            break
    refined = refine(distinct, grid, hulls, params, args.keys)
    # Check the best few mounts of each key set, most keys first.
    per_set, queue = {}, []
    for finalist in refined:
        tag = tuple(sorted(k for ks in finalist["assignment"].values() for k in ks))
        if per_set.get(tag, 0) < 4:
            per_set[tag] = per_set.get(tag, 0) + 1
            queue.append(finalist)
    queue = queue[:args.finalists]
    checked = []
    for n, finalist in enumerate(queue):
        result = check(finalist, grid, hulls, params, model)
        if "score_mm" in result:
            checked.append(result)
        if n % 20 == 19:
            print(f"  checked {n + 1}/{len(queue)}, passed {sum(c['passed'] for c in checked)}", flush=True)
    checked.sort(key=lambda c: (not c["passed"], -c["keys"], -c["score_mm"]))
    print("\nBest mounts (top margin = closest the press path comes to a keycap-top edge):")
    for c in checked[:12]:
        m = c["mount"]
        keys = " ".join(f"{hm.FINGER_NAMES[f][0]}:{''.join(k)}" for f, k in sorted(c["assignment"].items()))
        print(f"  {c['keys']} keys [{keys}] top {c['top_margin_mm']:.2f} mm, neighbors {c['neighbor_clearance_mm']:.2f}, fingers {c['finger_gap_mm']:.1f}, "
              f"proximal {c['proximal_margin_mm']:.1f}, desk {c['desk_clearance_mm']:.0f}, palm {c['palm_clearance_mm']:.0f}, "
              f"home {c['home_clearance_mm']:.0f} {'ok' if c['passed'] else 'FAIL'} | palm ({m['x_mm']:.0f}, {m['y_mm']:.0f}, "
              f"{m['z_mm']:.0f}) mm yaw {m['yaw_deg']:+.1f} pitch {m['pitch_deg']:+.1f}")
    RESULTS.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).isoformat(timespec="seconds")
    (RESULTS / "mount_search.json").write_text(json.dumps({
        "created": stamp, "candidate_keys": args.keys, "reach_margin_mm": REACH_MARGIN_MM,
        "criteria": {"approach_mm": kn.APPROACH_MM, "press_mm": kn.PRESS_MM, "bottom_mm": kn.BOTTOM_MM,
                     "neighbor_min_mm": NEIGHBOR_MIN_MM, "finger_gap_min_mm": FINGER_GAP_MIN_MM,
                     "proximal_margin_mm": kn.PROXIMAL_MARGIN_MM, "palm_min_mm": PALM_MIN_MM,
                     "desk_below_top_mm": kn.DESK_BELOW_TOP_MM, "desk_margin_mm": kn.DESK_MARGIN_MM},
        "ranking": checked}, indent=1) + "\n")
    if not checked:
        raise SystemExit("Nothing to check.")
    best = checked[0]
    if not best["passed"]:
        raise SystemExit("No mount passed every clearance check. See results/m4a/mount_search.json.")
    config = json.loads(CONFIG.read_text()) if CONFIG.exists() else {}
    config.update({
        "calibration_id": "sim-provisional", "provisional": True, "layout_id": "sim-digits-period",
        "mount": best["mount"],
        "assignment": {hm.FINGER_NAMES[int(f)]: k for f, k in best["assignment"].items()},
        "homes": best["homes"], "taps": best["taps"], "mount_search": {"created": stamp, "score_mm": best["score_mm"]},
    })
    CONFIG.parent.mkdir(exist_ok=True)
    CONFIG.write_text(json.dumps(config, indent=2) + "\n")
    print(f"\nChose mount {best['mount']}. Wrote {CONFIG.relative_to(ROOT)}.")


if __name__ == "__main__":
    main()
