"""Choose a provisional mount pose and four-key layout from simulated reach (M4a).

For every mount pose on a grid (palm position, yaw, pitch), each finger taps by
flexing at a fixed abduction. A tap is usable on a key if the fingertip contact
stays on the keycap top from first touch to the commanded depth. The top
margin is the closest that path comes to the edge of the top. Layouts give each
finger its own key. Index, middle, and ring keys keep the fingers' order and are
at least FINGER_SPACING_MIN_MM apart across the hand, because the finger shells
are wider than the key pitch. The best layouts by smallest top margin are then
checked for clearance from neighboring keycaps, the desk, the palm, and the
other hovering fingers.

Writes the chosen mount, layout, and taps to config/sim-provisional.json
(merging into an existing file) and the ranking to results/m4a/layout_sweep.json.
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
NEIGHBOR_MIN_MM = 1.0
# The finger shells are about 21.5 mm wide, more than the 19.05 mm key pitch.
# Keys of neighboring fingers must be this far apart across the fingers.
FINGER_SPACING_MIN_MM = 24.0
FINGER_GAP_MIN_MM = 2.0
PALM_MIN_MM = 5.0


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--yaw", type=float, nargs="+", default=[-60, -45, -30, -15, 0, 15, 30, 45, 60])
    parser.add_argument("--pitch", type=float, nargs="+", default=[-35, -30, -25, -20, -15])
    parser.add_argument("--height-mm", type=float, nargs=3, default=[60, 130, 5], metavar=("MIN", "MAX", "STEP"))
    parser.add_argument("--xy-step-mm", type=float, default=3.0)
    parser.add_argument("--finalists", type=int, default=40)
    parser.add_argument("--require-thumb-key", help="Only layouts with the thumb on this key")
    return parser.parse_args()


def palm_offsets(kin, height, step):
    """Palm x, y grid (m) that puts some fingertip over the numpad."""
    contact = kin.contact[..., :2]
    lo = np.nanmin(contact, axis=(0, 1, 2)); hi = np.nanmax(contact, axis=(0, 1, 2))
    x_lo, x_hi = -0.040 - hi[0], 0.060 - lo[0]
    y_lo, y_hi = -0.050 - hi[1], 0.050 - lo[1]
    xs = np.arange(np.ceil(x_lo / step) * step, x_hi, step)
    ys = np.arange(np.ceil(y_lo / step) * step, y_hi, step)
    return np.array([(x, y) for x in xs for y in ys])


def search(args, grid, hulls, params):
    heights = np.arange(args.height_mm[0], args.height_mm[1] + 1e-9, args.height_mm[2]) / 1000
    step = args.xy_step_mm / 1000
    finalists = []
    for yaw in args.yaw:
        for pitch in args.pitch:
            mount = hm.Mount(yaw_deg=yaw, pitch_deg=pitch)
            kin = kn.HandKinematics(grid, hulls, mount.rotation())
            for height in heights:
                offsets = palm_offsets(kin, height, step)
                margins, columns = [], []
                for f in range(hm.FINGERS):
                    paths = kn.column_paths(kin, f, height)
                    m, c = kn.top_margins(paths, offsets, params.key)
                    margins.append(m); columns.append(c)
                margins = np.stack(margins, 1)                   # (T, F, K)
                columns = np.stack(columns, 1)
                across = mount.rotation()[:2, 1]
                across /= np.linalg.norm(across)
                finalists += rank(margins, columns, offsets, height, yaw, pitch, args, across)
            print(f"yaw {yaw:+.0f} pitch {pitch:+.0f}: best so far "
                  f"{max((f['top_margin_mm'] for f in finalists), default=float('nan')):.2f} mm", flush=True)
            finalists = sorted(finalists, key=lambda f: -f["top_margin_mm"])[:args.finalists * 40]
    return finalists


def rank(margins, columns, offsets, height, yaw, pitch, args, across, top=6):
    T, F, K = margins.shape
    order = np.argsort(-margins, axis=2)[:, :, :top]              # (T, F, top)
    best = []
    combos = np.array(np.meshgrid(*[np.arange(top)] * F, indexing="ij")).reshape(F, -1).T
    keys = np.take_along_axis(order, combos.T[None].repeat(T, 0), axis=2)   # (T, F, C)
    score = np.min(np.take_along_axis(margins, keys, axis=2), axis=1)        # (T, C)
    distinct = np.ones(score.shape, dtype=bool)
    for a in range(F):
        for b in range(a + 1, F):
            distinct &= keys[:, a] != keys[:, b]
    # Index, middle, ring: neighbors must be far enough apart across the fingers,
    # in the same order as the fingers (finger1 has the largest hand-frame y).
    lateral = (kn.CENTERS[keys[:, :3]] @ across) * 1000                     # (T, 3, C)
    spaced = (lateral[:, 0] - lateral[:, 1] >= FINGER_SPACING_MIN_MM) & \
             (lateral[:, 1] - lateral[:, 2] >= FINGER_SPACING_MIN_MM)
    ok = distinct & spaced & (score > 0)
    if args.require_thumb_key:
        ok &= keys[:, 3] == kn.KEYS.index(args.require_thumb_key)
    score = np.where(ok, score, -np.inf)
    flat = np.argsort(-score, axis=None)[:args.finalists * 4]
    for t, c in zip(*np.unravel_index(flat, score.shape)):
        if not np.isfinite(score[t, c]):
            break
        layout = [int(keys[t, f, c]) for f in range(F)]
        best.append({"top_margin_mm": float(score[t, c]), "keys": [kn.KEYS[k] for k in layout],
                     "columns": [int(columns[t, f, k]) for f, k in enumerate(layout)],
                     "mount": {"x_mm": float(offsets[t, 0] * 1000), "y_mm": float(offsets[t, 1] * 1000),
                               "z_mm": float(height * 1000), "yaw_deg": float(yaw), "pitch_deg": float(pitch)}})
    return best


def check(finalist, grid, hulls, params, model):
    mount = hm.Mount(**finalist["mount"])
    kin = kn.HandKinematics(grid, hulls, mount.rotation())
    translation = mount.position()
    palm = kn.palm_vertices(model, mount.rotation(), translation)
    palm_keys = kn.clearance_to_keys(palm, kn.KEYS, params.key)
    palm_desk = palm[:, 2].min() * 1000 + kn.DESK_BELOW_TOP_MM
    taps = [kn.evaluate_tap(kin, f, key, column, translation, params.key)[0]
            for f, (key, column) in enumerate(zip(finalist["keys"], finalist["columns"]))]
    gaps = []
    for f, tap in enumerate(taps):
        others = [(g, cKDTree(kn.hover_vertices(kin, taps[g], translation))) for g in range(hm.FINGERS) if g != f]
        gaps.append(kn.evaluate_tap(kin, f, tap.key, tap.column, translation, params.key, others)[1])
    top = min(t.top_margin_mm for t in taps)
    neighbor = min(t.neighbor_clearance_mm for t in taps)
    proximal = min(t.proximal_margin_mm for t in taps)
    desk = min(min(t.desk_clearance_mm for t in taps), palm_desk)
    finger_gap = float(min(gaps))
    passed = (neighbor >= NEIGHBOR_MIN_MM and finger_gap >= FINGER_GAP_MIN_MM
              and proximal >= kn.PROXIMAL_MARGIN_MM and desk >= kn.DESK_MARGIN_MM and palm_keys >= PALM_MIN_MM)
    score = min(top, neighbor - NEIGHBOR_MIN_MM + top, finger_gap - FINGER_GAP_MIN_MM + top)
    return {**finalist, "taps": [tap.__dict__ for tap in taps], "neighbor_clearance_mm": float(neighbor),
            "finger_gap_mm": finger_gap, "proximal_margin_mm": float(proximal), "desk_clearance_mm": float(desk),
            "palm_clearance_mm": float(palm_keys), "passed": bool(passed), "score_mm": float(score)}


def main():
    args = parse_args()
    params = hm.SimParams()
    grid = hm.load_grid()
    model = hm.build_spec(params, numpad=False).compile()
    hulls = hm.shell_hulls(model)
    finalists = search(args, grid, hulls, params)
    # Keep the best few mounts per key set, so near-duplicates don't crowd out other layouts.
    per_layout, unique = {}, []
    for f in sorted(finalists, key=lambda f: -f["top_margin_mm"]):
        count = per_layout.get(tuple(f["keys"]), 0)
        if count < 3:
            per_layout[tuple(f["keys"])] = count + 1
            unique.append(f)
    checked = []
    for n, f in enumerate(unique[:args.finalists]):
        checked.append(check(f, grid, hulls, params, model))
        if n % 25 == 24:
            print(f"  checked {n + 1}, passed {sum(c['passed'] for c in checked)}", flush=True)
    checked.sort(key=lambda c: (not c["passed"], -c["score_mm"]))
    best = checked[0]
    print("\nBest layouts (keys for index, middle, ring, thumb):")
    for c in checked[:10]:
        m = c["mount"]
        print(f"  {' '.join(c['keys']):<14} top {c['top_margin_mm']:.2f} mm, neighbors {c['neighbor_clearance_mm']:.2f} mm, "
              f"fingers {c['finger_gap_mm']:.1f} mm, desk {c['desk_clearance_mm']:.0f} mm, "
              f"palm {c['palm_clearance_mm']:.0f} mm, {'ok' if c['passed'] else 'FAIL'} | palm "
              f"({m['x_mm']:.0f}, {m['y_mm']:.0f}, {m['z_mm']:.0f}) mm yaw {m['yaw_deg']:+.0f} pitch {m['pitch_deg']:+.0f}")
    if not best["passed"]:
        raise SystemExit("No layout passed the clearance checks; widen the search.")

    RESULTS.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).isoformat(timespec="seconds")
    (RESULTS / "layout_sweep.json").write_text(json.dumps({
        "created": stamp, "search": vars(args), "criteria": {
            "approach_mm": kn.APPROACH_MM, "press_mm": kn.PRESS_MM, "neighbor_min_mm": NEIGHBOR_MIN_MM,
            "finger_gap_min_mm": FINGER_GAP_MIN_MM, "proximal_margin_mm": kn.PROXIMAL_MARGIN_MM,
            "palm_min_mm": PALM_MIN_MM, "desk_below_top_mm": kn.DESK_BELOW_TOP_MM,
            "desk_margin_mm": kn.DESK_MARGIN_MM},
        "ranking": checked}, indent=1) + "\n")
    config = json.loads(CONFIG.read_text()) if CONFIG.exists() else {}
    config.update({
        "calibration_id": "sim-provisional", "provisional": True,
        "layout_id": "sim-" + "".join(k[0] if len(k) > 1 else k for k in best["keys"]),
        "mount": best["mount"],
        "layout": [{"key": key, "finger": hm.FINGER_NAMES[f], "finger_index": f}
                   for f, key in enumerate(best["keys"])],
        "taps": [{"key": t["key"], "finger": hm.FINGER_NAMES[t["finger"]], "abd_rad": t["abd"],
                  "flex_approach_rad": t["flex_approach"], "flex_press_rad": t["flex_press"],
                  "top_margin_mm": t["top_margin_mm"], "neighbor_clearance_mm": t["neighbor_clearance_mm"]}
                 for t in best["taps"]],
        "layout_sweep": {"created": stamp, "score_mm": best["score_mm"]},
    })
    CONFIG.parent.mkdir(exist_ok=True)
    CONFIG.write_text(json.dumps(config, indent=2) + "\n")
    print(f"\nChose {' '.join(best['keys'])}. Wrote {CONFIG.relative_to(ROOT)} and "
          f"{(RESULTS / 'layout_sweep.json').relative_to(ROOT)}.")


if __name__ == "__main__":
    main()
