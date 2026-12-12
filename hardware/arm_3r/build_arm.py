"""Generate the compact three-rotary-joint arm in millimetres."""

import argparse
from itertools import combinations
import json
import math
from pathlib import Path
import sys

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "arm_yz"))
from build_arm import (  # noqa: E402
    CRADLE_HOLES, ORIGIN, X, Y, Z, box, cradle, cylinder, drill, mesh, wrist_adapter,
)

# Coordinates relative to the shoulder. Both pitch joints point along +X.
UPPER, FOREARM = 100, 50
BASE = (-36.5, -215, 110)
YAW_FACE, SHOULDER_FACE, ELBOW_FACE = (0, 0, 44), (-9, 0, 0), (-2, UPPER, 0)
DECK_Z = -140
WRIST_WEDGE = -36.75865255
HORN_HOLES = ((-7, 0), (7, 0), (0, -7), (0, 7))
SPRING_FIXED = (-64, 32, 6)
SPRING_MOVING = (-64, 48, 0)
COLORS = {
    "fixed": (0.27, 0.33, 0.39), "yaw": (0.18, 0.47, 0.60),
    "upper": (0.22, 0.52, 0.38), "forearm": (0.80, 0.42, 0.20),
    "servo": (0.16, 0.17, 0.19), "metal": (0.69, 0.73, 0.78),
    "wrist": (0.38, 0.40, 0.42),
}


def at_servo(shape, name):
    """Seat native cradle coordinates on the output-face datum at each joint."""
    if name == "yaw":
        return shape.rotate(ORIGIN, Y, 180).rotate(ORIGIN, Z, -90).translate(YAW_FACE)
    if name == "shoulder":
        return shape.rotate(ORIGIN, (1, 1, 1), 120).translate(SHOULDER_FACE)
    return (shape.rotate(ORIGIN, (1, 1, 1), 120).rotate(ORIGIN, Z, 180)
            .rotate(ORIGIN, X, -90).translate(ELBOW_FACE))


def cradle_frame():
    """Through opening for the connector face and the stock cradle's M3 pattern."""
    return box((60, 45, 6), (-12.5, 0, -28.5))


def open_cradle_frame(part, name):
    sleeve = box((53, 32, 26), (-12.5, 0, -17.7))
    connector = box((47, 27, 19), (-12.5, 0, -35))
    holes = [cylinder(1.7, 20, (u, v, -41)) for u, v in CRADLE_HOLES]
    return part.cut(*(at_servo(tool, name) for tool in (sleeve, connector, *holes))).clean()


def horn_plate():
    """Six-millimetre coupler screwed to the stock metal face horn."""
    plate = cylinder(13.5, 6, (0, 0, 4.5))
    return horn_holes(plate)


def horn_holes(part):
    part = drill(part, [(u, v, 4.4) for u, v in HORN_HOLES], 3.25, 6.3)
    return drill(part, [(0, 0, 4.4)], 5.8, 6.3)


def wrist_pose(shape):
    return shape.rotate(ORIGIN, X, WRIST_WEDGE).translate((0, FOREARM, 0))


def build(pollen):
    foot_holes = [(x, y) for x in (-24, 24) for y in (-105, -71)]
    base = box((132, 108, 8), (0, -87, DECK_Z + 4))
    base = drill(base, [(x, y, DECK_Z - 1) for x, y in foot_holes], 4.4, 10)
    base = drill(base, [(x, y, DECK_Z - 1) for x in (-53, 53) for y in (-128, -44)], 6.6, 10)
    base = drill(base, [(x, y, DECK_Z - 0.1) for x, y in foot_holes], 8.5, 4.1)

    foot = drill(box((66, 54, 8), (0, -88, -128)),
                 [(x, y, -133) for x, y in foot_holes], 4.4, 10)
    stand = foot.fuse(box((35, 20, 204), (0, -88, -26.5)),
                      box((29, 58, 6), (0, -59, 72.5)),
                      box((24, 36, 17), (0, -66, 63)),
                      at_servo(cradle_frame(), "yaw")).clean()
    stand = open_cradle_frame(stand, "yaw")

    yaw_hub = at_servo(horn_plate(), "yaw")
    hanger = yaw_hub.fuse(box((43, 14, 6), (-20, 0, 36.5)),
                          box((9, 19, 42), (-43, 0, 16)),
                          box((13, 19, 8), (-44, 0, 22)),
                          box((8, 16, 20), (-50, 5, 15)),
                          box((12, 36, 7), (-48, 16, 6)),
                          at_servo(cradle_frame(), "shoulder")).clean()
    # The fixed spring lug extends forward outboard of the shoulder motor.
    hanger = hanger.fuse(box((10, 14, 14), (-52, 29, 6))).clean()
    hanger = drill(hanger, [(-59, SPRING_FIXED[1], SPRING_FIXED[2])], 4.3, 13, X)
    # The hub brace crosses the horn channel. Restore screw access.
    hanger = drill(hanger, [(x, y, 32.5) for x, y in HORN_HOLES], 3.25, 8)
    hanger = drill(hanger, [(0, 0, 32.5)], 5.8, 8)
    hanger = open_cradle_frame(hanger, "shoulder")

    upper = at_servo(horn_plate(), "shoulder").fuse(
        box((6, 64, 19), (-1.5, 33, 0)),
        box((32, 12, 20), (12, 53, 0)),
        box((7, 39, 20), (27, 64, 0)),
        at_servo(cradle_frame(), "elbow"),
        box((54, 13, 14), (-28.5, SPRING_MOVING[1], 0)),
    ).clean()
    upper = drill(upper, [(-55.6, SPRING_MOVING[1], SPRING_MOVING[2])], 5.2, 7.1, X)
    upper = drill(upper, [(-4.6, u, v) for u, v in HORN_HOLES], 3.25, 6.3, X)
    upper = drill(upper, [(-4.6, 0, 0)], 5.8, 6.3, X)
    upper = open_cradle_frame(upper, "elbow")

    # The SO-ARM wrist interface already includes the nominal -5 degree yaw.
    adapter, wrist = wrist_adapter(pollen)
    adapter = wrist_pose(adapter).translate((0, UPPER, 0))
    forearm = at_servo(horn_plate(), "elbow").fuse(
        box((6, 36, 13), (-9.5, UPPER + 17, 0)),
        box((19, 15, 13), (-5, UPPER + 36, 1)),
        adapter,
    ).clean()
    forearm = drill(forearm, [(-12.6, UPPER + u, v) for u, v in HORN_HOLES], 3.25, 6.3, X)
    forearm = drill(forearm, [(-12.6, UPPER, 0)], 5.8, 6.3, X)

    parts = {
        "base_plate": ("fixed", base), "overhead_stand": ("fixed", stand),
        "yaw_carriage": ("yaw", hanger), "upper_link": ("upper", upper),
        "forearm_with_wrist_mount": ("forearm", forearm),
    }
    reference = {
        "right_wrist": ("forearm", wrist_pose(wrist).translate((0, UPPER, 0)), "wrist"),
    }
    case = box((45.23, 24.73, 33), (-12.5, 0, -16.5))
    horn = cylinder(9.975, 2.5, (0, 0, 2))
    for name, carrier, driven in (
        ("yaw", "fixed", "yaw"), ("shoulder", "yaw", "upper"), ("elbow", "upper", "forearm"),
    ):
        reference[f"{name}_cradle"] = (carrier, at_servo(cradle(), name), carrier)
        reference[f"{name}_servo"] = (carrier, at_servo(case, name), "servo")
        reference[f"{name}_horn"] = (driven, at_servo(horn, name), "metal")
    return parts, reference


def pose(shape, group, angles):
    yaw, shoulder, elbow = angles
    if group == "forearm":
        shape = shape.rotate((0, UPPER, 0), (1, UPPER, 0), elbow)
    if group in ("forearm", "upper"):
        shape = shape.rotate(ORIGIN, X, shoulder)
    if group != "fixed":
        shape = shape.rotate(ORIGIN, Z, yaw)
    return shape


def spring(angles):
    moved = cq.Vertex.makeVertex(*SPRING_MOVING).rotate(ORIGIN, X, angles[1]).rotate(ORIGIN, Z, angles[0])
    fixed = cq.Vertex.makeVertex(*SPRING_FIXED).rotate(ORIGIN, Z, angles[0])
    start, end = np.array(moved.Center().toTuple()), np.array(fixed.Center().toTuple())
    span = np.linalg.norm(end - start)
    axis = (end - start) / span
    return cylinder(4.5, span - 12, start + 6 * axis, axis)


def bounds_overlap(a, b):
    return all(min(getattr(a, n + "max"), getattr(b, n + "max")) -
               max(getattr(a, n + "min"), getattr(b, n + "min")) > 0.01 for n in "xyz")


def verify(components, poses, fixtures=None):
    """Check rigid assemblies, including adjacent groups and the spring body."""
    if fixtures is None:
        fixtures = {"bench": box((750, 750, 12), (0, 0, DECK_Z - 6))}
    fixtures = {**fixtures, "numpad_case": box((90, 114, 10), (9.5 - BASE[0], -BASE[1], -16 - BASE[2]))}
    worst = {}
    for angles in poses:
        shapes = {name: pose(shape, group, angles) for name, (group, shape, _) in components.items()}
        shapes["spring"] = spring(angles)
        shapes.update(fixtures)
        bounds = {name: shape.BoundingBox() for name, shape in shapes.items()}
        for left, right in combinations(shapes, 2):
            if not bounds_overlap(bounds[left], bounds[right]):
                continue
            overlap = shapes[left].intersect(shapes[right]).Volume()
            if overlap > 0.75 and overlap > worst.get((left, right), (0, None))[0]:
                worst[left, right] = overlap, angles
    if worst:
        for (left, right), (overlap, angles) in worst.items():
            print(f"{left} / {right}: {overlap:.2f} mm³ at {angles}", flush=True)
        raise ValueError("Rigid CAD overlaps detected")
    print(f"Checked {len(poses)} rigid CAD poses", flush=True)


def print_shape(name, shape):
    if name == "overhead_stand":
        return shape.rotate(ORIGIN, X, -90)
    if name in ("yaw_carriage", "upper_link", "forearm_with_wrist_mount"):
        return shape.rotate(ORIGIN, Y, -90)
    return shape


def export(output, parts, components, angles, preview, *,
           orient=print_shape, assembly_name="Mimic2Type_3R_compact"):
    print_dir = output / "print"
    print_dir.mkdir(parents=True, exist_ok=True)
    for name, (_, shape) in parts.items():
        printable = mesh(orient(name, shape))
        if not shape.isValid() or len(shape.Solids()) != 1 or not printable.is_volume:
            raise ValueError(f"{name}: expected one valid, watertight solid, got {len(shape.Solids())}")
        printable.apply_translation(-printable.bounds[0])
        printable.export(print_dir / f"{name}.stl")
        print(f"{name}: {printable.extents.round(1)} mm, {shape.Volume()/1000:.1f} cm³", flush=True)

    assembly = cq.Assembly(name=assembly_name)
    preview_scene = trimesh.Scene()
    preview_transform = trimesh.transformations.rotation_matrix(-math.pi / 2, X)
    posed = {name: (pose(shape, group, angles).translate(BASE), color)
             for name, (group, shape, color) in components.items()}
    posed["shoulder_spring_envelope"] = spring(angles).translate(BASE), "metal"
    for name, (shape, color) in posed.items():
        assembly.add(shape, name=name, color=cq.Color(*COLORS[color]))
        if preview and name != "right_wrist":
            display = mesh(shape)
            display.apply_scale(0.001)
            display.apply_transform(preview_transform)
            display.visual.vertex_colors = [round(255 * v) for v in COLORS[color]] + [255]
            preview_scene.add_geometry(display, geom_name=name)
    step = output / "arm_assembly.step"
    assembly.export(str(step))
    step.write_bytes(b"".join(line.rstrip(b" \t") + b"\n" for line in step.read_bytes().splitlines()))
    if preview:
        preview_scene.export(preview)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pollen", type=Path, default=HERE.parents[2] / "AmazingHand-enhanced-demo")
    parser.add_argument("--output", type=Path, default=HERE)
    parser.add_argument("--poses", type=Path, default=HERE / "typing_poses.json")
    parser.add_argument("--arm-preview", type=Path, help="Export arm geometry for the combined GLB")
    parser.add_argument("--verify-travel", action="store_true")
    args = parser.parse_args()
    data = json.loads(args.poses.read_text())
    parts, reference = build(args.pollen)
    components = {name: (group, shape, group) for name, (group, shape) in parts.items()} | reference
    if args.verify_travel:
        verify(components, data["cad_check_deg"])
    export(args.output, parts, components, data["raised_deg"]["5"], args.arm_preview)


if __name__ == "__main__":
    main()
