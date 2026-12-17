"""Screen the shortened arm for index 0147, middle 258, ring 369. Units mm, degrees."""

import argparse
import json
from pathlib import Path

import hand_model as hm
import kinematics as kn
import numpy as np
from probe_short_so100 import ADAPTER, LENGTH, LIMITS, OFFSET, ROLL_FACE
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

OUT = Path(__file__).resolve().parents[1] / "hardware/short_so100/columns"
ROWS = ("789", "456", "123", "0")


def rot(axis, degrees):
    return Rotation.from_euler(
        axis, np.asarray(degrees)[..., None] if np.ndim(degrees) else degrees, degrees=True
    ).as_matrix()


def wrist(q, extension, pitch):
    yaw, lift, bend, roll = np.asarray(q).T
    pan = rot("z", yaw)
    forearm = pan @ rot("x", lift + bend)
    face = forearm @ rot("y", roll)
    p = [-22, -295, 89] + 1000 * (
        OFFSET * pan[..., 1]
        + LENGTH * (pan @ rot("x", lift))[..., 1]
        + (ROLL_FACE + ADAPTER + extension / 1000) * face[..., 1]
    )
    return p, face @ rot("x", pitch) @ hm.Mount().rotation()


def candidates(kin, p, params, row):
    result = []
    for f, key in enumerate(row):
        paths = kn.column_paths(kin, f, p[2])
        cols = []
        for j, path in paths.items():
            m = kn.top_margins({j: path}, p[None, :2], params.key, [key])[0].item()
            if m >= 1:
                cols.append((m, j))
        if not cols:
            return []
        result.append(sorted(cols, reverse=True))
    return result


def screen(grid, hulls, model, params, row, p, r, thumb):
    import mount_search as ms

    kin = kn.HandKinematics(grid, hulls, r)
    cols = candidates(kin, p, params, row)
    if not cols:
        return
    palm = kn.palm_vertices(model, r, p)
    palm_gap = kn.clearance_to_keys(palm, kn.KEYS, params.key)
    homes = [ms.home_pose(kin, f, p, params)[:2] for f in range(3)] + [thumb]
    idle = [kin.finger_vertices(i, j, f, p) for f, (i, j) in enumerate(homes)]
    rest = min(kn.clearance_to_keys(v, kn.KEYS, params.key) for v in idle)
    if palm_gap < ms.PALM_MIN_MM or rest < 3 or min(v[:, 2].min() for v in idle + [palm]) < -0.027:
        return
    trees = [cKDTree(v) for v in idle]
    taps = {}
    for f, key in enumerate(row):
        others = [(i, tree) for i, tree in enumerate(trees) if i != f]
        best = None
        for margin, j in cols[f]:
            if best and margin < best["score"]:
                break
            tap, gap = kn.evaluate_tap(kin, f, key, j, p, params.key, others)
            score = min(margin, tap.neighbor_clearance_mm, gap - 1)
            if (
                score >= 1
                and tap.desk_clearance_mm >= 3
                and tap.proximal_margin_mm >= 3
                and (not best or score > best["score"])
            ):
                best = dict(vars(tap), finger_gap_mm=float(gap), score=float(score))
        if not best:
            return
        taps[key] = best
    return {
        "taps": taps,
        "homes": homes,
        "palm_gap_mm": palm_gap if np.isfinite(palm_gap) else None,
        "idle_gap_mm": rest,
    }


def local_search(grid, hulls, row, q, ext, pitch, count=12000):
    """Rank nearby poses by centre error at bottom travel, using local pad spheres."""
    rng = np.random.default_rng(285)
    poses = q + rng.normal(size=(count, 4)) * [1.6, 2.4, 3, 5]
    poses = poses[(poses >= np.rad2deg(LIMITS[:, 0])).all(1) & (poses <= np.rad2deg(LIMITS[:, 1])).all(1)]
    p, r = wrist(poses, ext, pitch)
    score = np.zeros(len(poses))
    up = wrist(q, ext, pitch)[1][2]
    for f, key in enumerate(row):
        valid = grid["valid"][:, :, f]
        mats = kn.quat_to_mat(np.nan_to_num(grid["quat"][:, :, f, 0]))
        pos = grid["pos"][:, :, f, 0] * 1000
        v = hulls[f, "distal"][::3] * 1000
        pad = v[((up @ mats) @ v.T).argmin(-1)]
        centres = pos + np.einsum("...ij,...j->...i", mats, pad) + up * 8
        # Closest local flex segments, intersected with the bottom-out plane.
        ok = valid[1:] & valid[:-1]
        z = centres @ up
        ok[:12] = False
        ok[12:] &= (z[:-13] - z[13:] >= 10) & valid[:-13]
        ok[:-2] &= valid[3:] & (z[1:-2] - z[3:] > 0.6)
        ok[-2:] = False
        a = centres[:-1][ok]
        b = centres[1:][ok]
        target = np.array([*hm.geo.key_center(key), 4])
        local = np.einsum("ni,nij->nj", target - p, r)
        idx = cKDTree((a + b) / 2).query(local, k=16)[1]
        start = a[idx] - local[:, None]
        delta = b[idx] - a[idx]
        dz = np.einsum("nki,ni->nk", delta, r[:, 2])
        t = -np.einsum("nki,ni->nk", start, r[:, 2]) / (dz + 1e-12)
        e = np.linalg.norm(start + t[..., None] * delta, axis=2)
        e[(t < 0) | (t > 1) | (abs(dz) < 0.3)] = 1000
        score = np.maximum(score, e.min(axis=1))
    return poses[score.argsort()[:20]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--poses", type=Path, default=OUT / "poses.json")
    parser.add_argument("--search", action="store_true", help="Check additional poses around each seed")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    design = json.loads(args.poses.read_text())
    ext, pitch = design["extension_mm"], design["pitch_deg"]
    params = hm.SimParams()
    grid = hm.load_grid()
    model = hm.build_spec(params, numpad=False).compile()
    stock = hm.shell_hulls(model)
    spec = hm.build_spec(params, numpad=False)
    mesh = next(v for v in spec.meshes if v.file == "distal_shell.stl")
    mesh.name = "distal_shell"
    mesh.file = str(OUT / "slim_shell.stl")
    mesh.scale = [0.001] * 3
    slim = hm.shell_hulls(spec.compile())
    slim[3, "distal"] = stock[3, "distal"]
    results = {"extension_mm": ext, "pitch_deg": pitch}
    for label, hulls in [("stock", stock), ("slim", slim)]:
        results[label] = {}
        for row in ROWS:
            seed = np.array(design["arm_deg"][row])
            qs = [seed]
            if args.search:
                qs.extend(local_search(grid, hulls, row, seed, ext, pitch))
            best = None
            for q in qs:
                if not np.all((np.rad2deg(LIMITS[:, 0]) <= q) & (q <= np.rad2deg(LIMITS[:, 1]))):
                    raise ValueError("arm joint limit")
                p, r = wrist(q, ext, pitch)
                ans = screen(grid, hulls, model, params, row, p / 1000, r, (60, 60))
                if ans:
                    score = min(t["score"] for t in ans["taps"].values())
                    if not best or score > best["score"]:
                        best = dict(ans, score=score, arm_deg=q.tolist(), wrist_mm=p.tolist())
            results[label][row] = best
            print(
                label,
                row,
                best and [round(t["neighbor_clearance_mm"], 3) for t in best["taps"].values()],
                flush=True,
            )
    if args.output:
        args.output.write_text(json.dumps(results, indent=2, allow_nan=False, default=int) + "\n")
    if not all(results["stock"].values()):
        raise SystemExit("Incomplete stock coverage")


if __name__ == "__main__":
    main()
