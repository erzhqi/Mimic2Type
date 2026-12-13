"""Two integrated spring mounts for the pinned SO100 follower. Dimensions in mm."""

import argparse
import hashlib
import math
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
SHA256 = "6dda8ce9858b2a460082eb192678ba4dcfc062d8bbacc160111bf2019b8c6658"
O, X, Y, Z = (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)
LIFT_ZERO = math.degrees(math.atan2(7.04, -115.79))
PITCH_ZERO = math.degrees(math.atan2(-0.9262554, 0.37689644)) - LIFT_ZERO + 360
REAR, FRONT = (-50, 35), (60, 15)
NAMES = ("rotation_pitch_spring", "upper_arm_spring")


def shoulder_frame(s):
    # J2 origin. X right, Y toward keypad, Z up. STEP is Y-up.
    return s.translate((0, -119, -75.8)).rotate(O, (0, 1, 1), 180)


def rx(s, degrees):
    return s.rotate(O, X, degrees)


def slab(x0, x1, outline):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(outline).close().extrude(x1 - x0).val()


def pair(s):
    return s, s.mirror("YZ")


def pin(yz, start, end, r):
    return cq.Solid.makeCylinder(r, end - start, (start, *yz), X)


def mounts():
    # Leave the shoulder motor clip and vertical horn screws accessible.
    root = slab(
        8.8,
        42,
        [(-31, -50), (-27, -51), (-6, -51), (0, -51), (0, -46), (-18.5, -46), (-18.5, -35), (-31, -35)],
    )
    tower = slab(30, 42, [(-31, -50), (-18.5, -46), (-18.5, -30), (-42, 35), (-58, 35), (-47, -16)])
    brace = slab(19, 33, [(-31, -50), (-19, -46), (-19, -36), (-31, -17), (-36, -17)])
    rear = root.fuse(tower, brace, pin(REAR, 29, 42, 8)).clean()
    # Blend both moving pads into the solid middle section, clear of the fork.
    front = slab(25, 34, [(48, 6), (70, 10), (70, 21), (52, 23)]).fuse(pin(FRONT, 27, 42, 8)).clean()
    return rear, front


def build(solids):
    stock = (shoulder_frame(solids[4]), rx(shoulder_frame(solids[9]), -LIFT_ZERO))
    parts = []
    for s, extra, eye in zip(stock, mounts(), (REAR, FRONT)):
        body = s.fuse(*pair(extra)).cut(*pair(pin(eye, 31.5, 44, 2.85))).clean()
        print(
            "solid",
            body.isValid(),
            len(body.Solids()),
            "added cm3",
            (body.Volume() - s.Volume()) / 1000,
            flush=True,
        )
        if not body.isValid() or len(body.Solids()) != 1:
            raise ValueError("Expected one valid solid")
        parts.append(body)
    return parts


def mesh(s):
    v, f = s.tessellate(0.04, 0.16)
    return trimesh.Trimesh([p.toTuple() for p in v], f)


def close_seam(m):
    """Stitch CAD tessellation T junctions without capping any through-holes."""
    m.update_faces(m.nondegenerate_faces() & m.unique_faces())
    m.remove_unreferenced_vertices()
    for _ in range(100):
        if m.is_watertight:
            return
        _, indices, counts = np.unique(m.edges_sorted, axis=0, return_counts=True, return_index=True)
        boundary = indices[counts == 1]
        edges = m.edges[boundary]
        # A boundary vertex lies almost on the opposing triangle edge.
        # Split the edge and share the existing vertex. Never move a vertex.
        candidates = []
        for index, (a, b) in zip(boundary, edges):
            face = index // 3
            c = next(i for i in m.faces[face] if i != a and i != b)
            start = m.vertices[a]
            d = m.vertices[b] - start
            for v in np.unique(edges):
                if v in (a, b, c):
                    continue
                t = (m.vertices[v] - start) @ d / (d @ d)
                error = np.linalg.norm(m.vertices[v] - start - t * d)
                if 0 < t < 1 and error < 0.015:
                    candidates.append((error, face, a, b, c, v))
        if not candidates:
            break
        _, face, a, b, c, v = min(candidates)
        faces = m.faces.copy()
        faces[face] = [a, v, c]
        m.faces = np.vstack((faces, [v, b, c]))
    raise ValueError("Non-manifold STEP tessellation")


def printable(solid):
    # Outer faces of braces / eyes down. Keep insert bores vertical.
    m = mesh(solid.rotate(O, Y, 90))
    m.merge_vertices(digits_vertex=5)
    close_seam(m)
    m.apply_translation(-m.bounds[0])
    if not m.is_volume or max(m.extents) > 165 or abs(m.volume / solid.Volume() - 1) > 0.005:
        raise ValueError("Invalid volume or print bounds")
    return m


def spring(angle):
    start = np.array([48, *REAR])
    end = np.array(rx(cq.Vertex.makeVertex(48, *FRONT), angle).Center().toTuple())
    length = np.linalg.norm(end - start)
    direction = (end - start) / length
    # OD 10 envelope excludes the two pivot stacks at the ends.
    return cq.Solid.makeCylinder(5, length - 20, tuple(start + 10 * direction), tuple(direction))


def verify(solids, parts):
    stock = [shoulder_frame(s) for s in solids]
    rear, front = (cq.Compound.makeCompound(pair(s)) for s in mounts())
    gaps = {}

    def check(label, a, b):
        gap = a.distance(b)
        if gap < 0.1 or a.intersect(b).Volume() > 0.01:
            raise ValueError(f"Interference at {label}")
        gaps[label] = min(gaps.get(label, math.inf), gap)

    for i in (5, 6, 8):
        check(f"rear to part {i}", rear, stock[i])
    check("moving boss to distal servo", front, rx(stock[15], -LIFT_ZERO))
    # Sweep the J1 housing past the fixed base and controller plate.
    axis = (0, -30.6, 0)
    for pan in range(-6, 7, 2):
        rotated = rear.rotate(axis, (0, -30.6, 1), pan)
        for i in (1, 2, 3, 7):
            check("rear to fixed base", rotated, stock[i])
    for lift in range(26, 63, 2):
        arm = rx(parts[1], lift)
        check("rear to upper arm", rear, arm)
        check("front to shoulder", rx(front, lift), parts[0])
        for coil in pair(spring(lift)):
            check("spring to rear", coil, parts[0])
            check("spring to arm", coil, arm)
    for pitch in range(-100, -54, 3):
        for i in (12, 18):
            # Relocate the original wrist pivot to the upper arm's distal axis.
            wrist = stock[i].translate((0, -39.99 - 92.41, 126.04 - 152.43))
            wrist = wrist.rotate((0, -115.79, 7.04), (1, -115.79, 7.04), pitch - PITCH_ZERO)
            check("front to wrist", front, rx(wrist, -LIFT_ZERO))
    print("Sampled minimum gaps (mm)", {k: round(v, 2) for k, v in gaps.items()}, flush=True)


def assembly(parts):
    model = cq.Assembly(name="Short_SO100_shoulder")
    for name, part, color in zip(NAMES, (parts[0], rx(parts[1], 45)), ((0.2, 0.43, 0.6), (0.22, 0.61, 0.55))):
        model.add(part, name=name, color=cq.Color(*color))
    for side, coil in enumerate(pair(spring(45))):
        model.add(coil, name=f"spring_body_envelope_{side}", color=cq.Color(0.97, 0.6, 0.1))
    for label, eye, q in (("rear", REAR, 0), ("front", FRONT, 45)):
        # Simplified stepped spacer, loop bearing, washer and screw head.
        stack = (
            pin(eye, 42, 47, 5).fuse(pin(eye, 47, 49, 3), pin(eye, 49, 50, 5), pin(eye, 50, 54, 3.5)).clean()
        )
        for side, stud in enumerate(pair(rx(stack, q))):
            model.add(stud, name=f"{label}_pivot_{side}", color=cq.Color(0.5, 0.52, 0.56))
    path = HERE / "shoulder_mounts.step"
    model.export(str(path))
    path.write_bytes(b"".join(line.rstrip(b" \t") + b"\n" for line in path.read_bytes().splitlines()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("assembly", type=Path)
    args = ap.parse_args()
    if hashlib.sha256(args.assembly.read_bytes()).hexdigest() != SHA256:
        ap.error("Expected follower STEP from doc/short_so100.md")
    solids = cq.importers.importStep(str(args.assembly)).val().Solids()
    parts = build(solids)
    assembly(parts)
    for name, part in zip(NAMES, parts):
        m = printable(part)
        print(name, m.extents, m.volume / 1000, flush=True)
        folder = HERE / "print"
        folder.mkdir(exist_ok=True)
        path = folder / (name + ".stl")
        m.export(path)
        if not trimesh.load(path).is_volume:
            raise ValueError(f"Invalid STL: {path}")

    verify(solids, parts)


if __name__ == "__main__":
    main()
