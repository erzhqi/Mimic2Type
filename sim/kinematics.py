"""Press paths and clearances from the finger pose grid (no physics).

A tap moves one finger's flexion at fixed abduction: both motors change by the
same amount in opposite directions, which matches equal servo speed limits.
Fingers press down by flexing; the thumb's contact rises as it flexes, so it
presses by extending. The contact point is the lowest vertex of the distal
shell hull.
"""

from dataclasses import dataclass
import itertools

import numpy as np

import hand_model as hm
import m2_geometry as geo

APPROACH_MM = 5.0       # contact height above the keycap top while hovering
PRESS_MM = -4.5         # commanded contact depth: 0.5 mm past the 4 mm bottom-out
BOTTOM_MM = -4.0        # the keycap stops the finger here, so clearances are checked to this depth
PROXIMAL_MARGIN_MM = 3.0
# Assumption: keycap tops 30 mm above the desk. Nothing of the hand may go lower
# than DESK_MARGIN_MM above the desk.
DESK_BELOW_TOP_MM = 30.0
DESK_MARGIN_MM = 3.0


def quat_to_mat(q):
    w, x, y, z = np.moveaxis(q, -1, 0)
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


class HandKinematics:
    """Finger shell geometry on the grid, for one mount orientation (translation applied later)."""

    def __init__(self, grid, hulls, rotation):
        self.grid = grid
        self.flex, self.abd = grid["flex"], grid["abd"]
        self.rotation = rotation
        self.hulls = hulls
        self.valid = grid["valid"]
        pos, quat = grid["pos"], grid["quat"]
        mats = quat_to_mat(np.nan_to_num(quat))                 # (I, J, F, P, 3, 3)
        self.body_rot = np.einsum("ab,ijfpbc->ijfpac", rotation, mats)
        self.body_pos = np.einsum("ab,ijfpb->ijfpa", rotation, np.nan_to_num(pos))
        # Lowest distal vertex (contact) and lowest proximal z, mount-rotated hand frame (m).
        shape = self.valid.shape
        self.contact = np.full(shape + (3,), np.nan)
        self.proximal_z = np.full(shape, np.nan)
        for f in range(hm.FINGERS):
            for p, part in enumerate(("distal", "proximal")):
                verts = hulls[(f, part)]
                z = self.body_pos[:, :, f, p, 2, None] + np.einsum("ijc,nc->ijn", self.body_rot[:, :, f, p, 2], verts)
                if part == "distal":
                    k = np.argmin(z, axis=-1)
                    v = verts[k]                                  # (I, J, 3)
                    world = self.body_pos[:, :, f, p] + np.einsum("ijab,ijb->ija", self.body_rot[:, :, f, p], v)
                    self.contact[:, :, f] = world
                else:
                    self.proximal_z[:, :, f] = z.min(axis=-1)
            self.contact[~self.valid[:, :, f], f] = np.nan
            self.proximal_z[~self.valid[:, :, f], f] = np.nan

    def finger_vertices(self, i, j, f, translation):
        """World vertices of both shells (N, 3) at grid point (i, j) of finger f."""
        out = []
        for p, part in enumerate(("distal", "proximal")):
            out.append(self.body_pos[i, j, f, p] + self.hulls[(f, part)] @ self.body_rot[i, j, f, p].T)
        return np.concatenate(out) + translation

    def press_column(self, f, j, height, depth_mm=PRESS_MM, approach_mm=APPROACH_MM):
        """Fractional flex rows (approach, press) of a tap at abduction column j.

        `height` is the palm height (m) above the keycap tops. The contact must
        descend monotonically from APPROACH_MM to PRESS_MM. Returns None if the
        column has no such tap.
        """
        z = self.contact[:, j, f, 2] + height
        target_app, target_press = approach_mm / 1000, depth_mm / 1000
        for order in (range(len(z)), range(len(z) - 1, -1, -1)):
            rows = list(order)
            start = None
            for a, b in zip(rows, rows[1:]):
                if not (np.isfinite(z[a]) and np.isfinite(z[b])) or z[b] > z[a] + 1e-6:
                    start = None
                    continue
                if start is None and z[a] >= target_app > z[b]:
                    start = a + (b - a) * (z[a] - target_app) / (z[a] - z[b])
                if start is not None and z[a] >= target_press > z[b]:
                    return start, a + (b - a) * (z[a] - target_press) / (z[a] - z[b])
        return None


@dataclass
class Tap:
    finger: int
    key: str
    column: int
    flex_approach: float
    flex_press: float
    abd: float
    top_margin_mm: float
    neighbor_clearance_mm: float = np.nan
    proximal_margin_mm: float = np.nan
    desk_clearance_mm: float = np.nan

    @property
    def score(self):
        return np.nanmin([self.top_margin_mm, self.neighbor_clearance_mm])

    def motors(self, phase):
        flex = self.flex_approach if phase == "approach" else self.flex_press
        return hm.motors_from(flex, self.abd)


def top_half(key, key_params):
    x_min, x_max, y_min, y_max = geo.key_cell(key)
    inset = key_params.gap_mm / 2 + key_params.top_inset_mm
    return (x_max - x_min) / 2 - inset, (y_max - y_min) / 2 - inset


KEYS = list(geo.LAYOUT)
CENTERS = np.array([geo.key_center(k) for k in KEYS]) / 1000


def interp(values, x):
    """Linear interpolation of rows of `values` at fractional index x."""
    i = int(np.floor(x)); t = x - i
    return values[i] if t < 1e-12 else (1 - t) * values[i] + t * values[i + 1]


def path_rows(start, press):
    """Fractional rows from start to press, including every grid row between."""
    step = 1 if press >= start else -1
    inner = range(int(np.ceil(start)) if step > 0 else int(np.floor(start)),
                  (int(np.floor(press)) if step > 0 else int(np.ceil(press))) + step, step)
    return [start, *[r for r in inner if (r - start) * step > 0 and (press - r) * step > 0], press]


def column_paths(kin, f, height):
    """Per abduction column with a tap: (start, press, xy box below the top (2, 2) m, proximal margin m)."""
    paths = {}
    for j in range(len(kin.abd)):
        tap = kin.press_column(f, j, height)
        if tap is None:
            continue
        start, press = tap
        bottom = kin.press_column(f, j, height, BOTTOM_MM)[1]
        pts = np.array([interp(kin.contact[:, j, f], r) for r in path_rows(start, bottom)])
        below = pts[pts[:, 2] + height < 0, :2]
        if len(below) == 0:
            continue
        proximal = interp(kin.proximal_z[:, j, f], press) - interp(kin.contact[:, j, f, 2], press)
        paths[j] = (start, press, np.array([below.min(0), below.max(0)]), proximal)
    return paths


def top_margins(paths, offsets_xy, key_params, keys=None):
    """Best top margin (mm) per (offset, key) and its column, for one finger.

    offsets_xy: (T, 2) palm x, y (m). `keys` limits the result to those key names.
    Returns margins (T, K) and columns (T, K). The margin uses the bounding box
    of the contact path below the top.
    """
    keys = list(KEYS if keys is None else keys)
    centers = np.array([geo.key_center(k) for k in keys]) / 1000
    halves = np.array([top_half(k, key_params) for k in keys]) / 1000      # (K, 2)
    usable = [j for j, path in paths.items() if path[3] * 1000 >= PROXIMAL_MARGIN_MM]
    if not usable:
        return (np.full((len(offsets_xy), len(keys)), -np.inf), np.full((len(offsets_xy), len(keys)), -1))
    boxes = np.array([paths[j][2] for j in usable])                          # (J, 2, 2)
    rel_lo = boxes[:, None, None, 0] + offsets_xy[None, :, None] - centers[None, None]   # (J, T, K, 2)
    rel_hi = boxes[:, None, None, 1] + offsets_xy[None, :, None] - centers[None, None]
    margin = np.min(np.minimum(halves + rel_lo, halves - rel_hi), axis=-1) * 1000      # (J, T, K)
    best = margin.argmax(axis=0)
    return np.take_along_axis(margin, best[None], 0)[0], np.array(usable)[best]


def keycap_planes(key, key_params):
    """Outward half-spaces (n, d) with n.x <= d inside, for the keycap frustum at rest (m)."""
    verts, (cx, cy) = hm.keycap_vertices(key, key_params)
    top = verts[:4]; base = verts[4:]
    hx_t, hy_t = top[:, 0].max(), top[:, 1].max()
    hx_b, hy_b = base[:, 0].max(), base[:, 1].max()
    h = -base[0, 2]
    planes = [(np.array([0, 0, 1.0]), 0.0)]
    for axis, (ht, hb) in ((0, (hx_t, hx_b)), (1, (hy_t, hy_b))):
        for sign in (1, -1):
            n = np.zeros(3); n[axis] = sign * h; n[2] = (hb - ht)
            n /= np.linalg.norm(n)
            d = n @ np.array([sign * ht if axis == 0 else 0, sign * ht if axis == 1 else 0, 0])
            planes.append((n, d))
    normals = np.array([p[0] for p in planes]); offsets = np.array([p[1] for p in planes])
    return normals, offsets, np.array([cx, cy, 0.0])


def clearance_to_keys(points, keys, key_params):
    """Smallest conservative distance (mm) from points to the keycaps in `keys` (negative = inside)."""
    best = np.inf
    for key in keys:
        normals, offsets, center = keycap_planes(key, key_params)
        local = points - center
        near = np.abs(local[:, :2]).max(axis=1) < 0.03
        if not near.any():
            continue
        signed = (local[near] @ normals.T - offsets).max(axis=1)
        best = min(best, signed.min())
    return best * 1000


def evaluate_tap(kin, f, key, column, translation, key_params, others=()):
    """Full clearances for one tap. `others` are (finger, cKDTree of vertices) of hovering fingers."""
    start, press = kin.press_column(f, column, translation[2])
    bottom = kin.press_column(f, column, translation[2], BOTTOM_MM)[1]
    lo, hi = sorted((start, bottom))
    rows = sorted(set([int(np.floor(lo)), *range(int(np.ceil(lo)), int(np.floor(hi)) + 1),
                       min(int(np.ceil(hi)), len(kin.flex) - 1)]))
    neighbors = [k for k in KEYS if k != key]
    clearance = np.inf
    finger_gap = np.inf
    desk = np.inf
    for i in rows:
        verts = kin.finger_vertices(i, column, f, translation)
        clearance = min(clearance, clearance_to_keys(verts, neighbors, key_params))
        desk = min(desk, verts[:, 2].min() * 1000 + DESK_BELOW_TOP_MM)
        for _, tree in others:
            finger_gap = min(finger_gap, tree.query(verts[::2])[0].min() * 1000)
    pts = []
    for r in path_rows(start, bottom):
        p = interp(kin.contact[:, column, f], r) + translation
        if p[2] < 0:
            pts.append(p[:2])
    half = np.array(top_half(key, key_params)) / 1000
    center = np.array(geo.key_center(key)) / 1000
    margin = (np.min(half - np.abs(np.array(pts) - center), axis=1).min() * 1000) if pts else -np.inf
    proximal = (interp(kin.proximal_z[:, column, f], press) - interp(kin.contact[:, column, f, 2], press)) * 1000
    tap = Tap(f, key, column, float(interp(kin.flex, start)), float(interp(kin.flex, press)),
              float(kin.abd[column]), float(margin), float(clearance), float(proximal), float(desk))
    return tap, finger_gap


def palm_vertices(model, rotation, translation):
    """World vertices of the hand's fixed base (palm, servos, frame), (N, 3)."""
    import mujoco
    from scipy.spatial import ConvexHull
    root = model.body("r_wrist_interface").id
    out = []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] != root or model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = model.geom_dataid[g]
        verts = model.mesh_vert[model.mesh_vertadr[mid]:model.mesh_vertadr[mid] + model.mesh_vertnum[mid]]
        verts = verts[ConvexHull(verts).vertices]
        mat = np.zeros(9)
        mujoco.mju_quat2Mat(mat, model.geom_quat[g])
        out.append(verts @ mat.reshape(3, 3).T + model.geom_pos[g])
    return np.concatenate(out) @ rotation.T + translation


def hover_vertices(kin, tap, translation):
    """Vertices of a finger hovering at its approach pose (nearest grid row)."""
    i = int(round((tap.flex_approach - kin.flex[0]) / hm.GRID_STEP))
    return kin.finger_vertices(i, tap.column, tap.finger, translation)


def best_layouts(margins, top=5, ordered=True):
    """Bottleneck assignment of one distinct key per finger from (F, K) margins.

    With `ordered`, index, middle, and ring keys must not decrease in x, so
    fingers don't cross. Returns [(score, keys)] best first.
    """
    candidates = [np.argsort(-margins[f])[:top] for f in range(len(margins))]
    results = []
    for combo in itertools.product(*candidates):
        if len(set(combo)) < len(combo):
            continue
        if ordered:
            xs = [CENTERS[k, 0] for k in combo[:3]]
            if not (xs[0] <= xs[1] + 1e-9 and xs[1] <= xs[2] + 1e-9):
                continue
        score = min(margins[f, k] for f, k in enumerate(combo))
        results.append((float(score), [KEYS[k] for k in combo]))
    results.sort(key=lambda r: -r[0])
    return results
