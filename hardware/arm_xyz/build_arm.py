"""Generate the short-travel XYZ upgrade for the printable typing arm (mm)."""

import argparse
import itertools
import json
import math
from pathlib import Path
import sys

import cadquery as cq
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "arm_yz"))
from build_arm import (  # noqa: E402
    BLOCK_HOLES, CRADLE_HOLES, ORIGIN, RADIUS, Y, Y_DRIVE, Z, Z_DRIVE,
    box, build, cradle, drill, mesh, pinion, print_mesh, rack,
)

X_DRIVE = (35, -132, -34.5)
STACK = 24.0
X_RAIL_CENTER_Y = -84
TOWER_HOLES = [(x, y) for x in (-11, 15) for y in (-116, -78)]
RACK_HOLES = [(x, -113.5) for x in (22, 50)]
X_STROKE = (-5, 0, 5)
COLORS = {"fixed": (0.25, 0.31, 0.38), "y": (0.16, 0.48, 0.61), "x": (0.20, 0.57, 0.38),
          "z": (0.79, 0.39, 0.17), "pad": (0.31, 0.34, 0.39)}


def neutral_palm():
    m = json.loads((HERE.parent / "typing_finger" / "sim-layout.json").read_text())["mount"]
    return tuple(m[k] for k in ("x_mm", "y_mm", "z_mm"))


def keypad_riser():
    """Open platform under the modeled keypad case, with a cable opening."""
    frame = box((95, 118, STACK), (46, 171, -61 - STACK / 2))
    frame = frame.cut(box((70, 93, STACK + 2), (46, 171, -61 - STACK / 2)),
                      box((28, 14, 12), (46, 224, -66)))
    return frame.fuse(box((95, 10, STACK), (46, 171, -61 - STACK / 2))).clean()


def x_components():
    shaft_x, shaft_y, shaft_z = X_DRIVE
    servo_face = (shaft_x, shaft_y, shaft_z - 5.5)
    # The X rail seat rests on the original Y deck's four tower locations.
    seat = box((91, 25, 6), (0, X_RAIL_CENTER_Y, -50)).fuse(
        box((11, 42, 6), (-9, -100, -50)), box((12, 42, 6), (15, -100, -50)))
    # An offset shelf lets the X servo hang beside the existing Y drive.
    shelf = box((61, 48, 6), (47, -132, -68.5))
    upright = box((12, 27, 22), (43, -100, -58))
    seat = seat.fuse(shelf, upright)
    seat = seat.cut(box((53, 32, 10), (47.5, -132, -68.5)))
    seat = seat.cut(box((58, 7, 4.3), (47.5, -112, -63.5)))
    seat = drill(seat, [(x, y, -54) for x, y in TOWER_HOLES], 4.4, 8)
    seat = drill(seat, [(x, X_RAIL_CENTER_Y, -54) for x in (-25, 0, 25)], 3.4, 8)
    seat = drill(seat, [(shaft_x - x, shaft_y - y, -72) for x, y in CRADLE_HOLES], 3.4, 8)
    seat = drill(seat, [(x, X_RAIL_CENTER_Y + y, -54) for x in (-34, 34) for y in (-9.5, 9.5)], 3.4, 8)
    # Install the stops after sliding the block aside to reach the rail's centre screw.
    stop = box((9, 25, 10), (0, X_RAIL_CENTER_Y, -42)).cut(
        box((10, 12.4, 8.5), (0, X_RAIL_CENTER_Y, -43)))
    stop = drill(stop, [(0.25, X_RAIL_CENTER_Y + y, -48) for y in (-9.5, 9.5)], 3.3, 12)
    # This adapter restores the original Z-tower height.
    table = box((67, 47, 5), (6, -92.5, -31.5)).fuse(
        box((11, 11, 5), (-11, -115, -31.5)), box((11, 11, 5), (15, -115, -31.5)),
        box((25, 14, 5), (43, -110, -31.5)))
    table = table.cut(box((43, 13, 3.1), (39.5, -116, -32.5)))
    table = drill(table, [(x, X_RAIL_CENTER_Y + y, -35) for x, y in BLOCK_HOLES], 3.3, 7)
    table = drill(table, [(x, y, -35) for x, y in TOWER_HOLES], 4.4, 7)
    table = drill(table, [(x, y, -35) for x, y in RACK_HOLES], 3.3, 7)
    rail_rack = rack(12).rotate(ORIGIN, Z, 90).translate((shaft_x, shaft_y + RADIUS, shaft_z - 3.5))
    rail_rack = rail_rack.cut(box((10.4, 15, 9), (13, -116, -34.5)))
    rail_rack = drill(rail_rack, [(x, y, -39) for x, y in RACK_HOLES], 3.3, 10)
    rail_rack = drill(rail_rack, [(x, y, -39) for x, y in RACK_HOLES], 5.8, 3.5)
    new = {
        "x_rail_bed": ("y", seat.clean()), "x_carriage": ("x", table.clean()),
        "x_rack": ("x", rail_rack), "x_stop": ("y", stop.translate((33.75, 0, 0))),
        "keypad_riser": ("pad", keypad_riser()),
    }
    servo = box((45.23, 24.73, 35), (-12.5, 0, -17.5))
    reference = {
        "x_linear_rail": ("y", box((80, 12, 8), (0, X_RAIL_CENTER_Y, -43))),
        "x_linear_block": ("x", box((45.4, 27, 10), (0, X_RAIL_CENTER_Y, -39))),
        "x_sts3215": ("y", servo.rotate(ORIGIN, Z, 180).translate(servo_face)),
        "x_servo_cradle": ("y", cradle().rotate(ORIGIN, Z, 180).translate(servo_face)),
        "x_pinion": ("y", pinion().translate((shaft_x, shaft_y, shaft_z - 3.5))),
        "x_stop_left": ("y", stop.rotate((0, X_RAIL_CENTER_Y, 0), (0, X_RAIL_CENTER_Y, 1), 180)
                        .translate((-33.75, 0, 0))),
    }
    return new, reference


def build_xyz(pollen):
    parts, reference, wrist = build(pollen)
    for source in (parts, reference):
        for name, (group, solid) in source.items():
            if name.startswith("z_") and group == "y":
                source[name] = "x", solid
            elif group in ("fixed", "y"):
                source[name] = group, solid.translate((0, 0, -STACK))
    upgrade, extra = x_components()
    base = parts["base"][1].cut(box((28, 90, 3.2), (35, -123, -74.5)))
    deck = parts["y_carriage"][1].cut(
        box((15, 43, 10), (-19, -82, -48)),  # clearance above the front of the Y rack seat
        box((1.5, 20, 8), (-14.4, -112.5, -49)),  # clearance under the left rail-bed ear
        box((13, 22, 20), (26.5, -117, -52)),  # X motor sleeve
    )
    parts.update({"xyz_base": ("fixed", base.clean()), "xyz_y_carriage": ("y", deck.clean())})
    del parts["base"], parts["y_carriage"]
    return parts | upgrade, reference | extra, wrist, [*upgrade, "xyz_base", "xyz_y_carriage"]


def posed_assembly(shapes, x, y, z):
    shift = {"fixed": (0, 0, 0), "pad": (0, 0, 0), "y": (0, y, 0),
             "x": (x, y, 0), "z": (x, y, z)}
    drives = {
        "x_pinion": (X_DRIVE, Z, -x),
        "y_pinion": (tuple(d - (STACK if i == 2 else 0) for i, d in enumerate(Y_DRIVE)), Z, y),
        "z_pinion": (Z_DRIVE, Y, -z),
    }
    posed = {}
    for name, (group, shape) in shapes.items():
        if name in drives:
            center, axis, travel = drives[name]
            end = tuple(a + b for a, b in zip(center, axis))
            shape = shape.rotate(center, end, math.degrees(travel / RADIUS))
        posed[name] = shape.translate(shift[group])
    return posed


def verify_travel(parts, reference, wrist):
    shapes = parts | reference | {"wrist_reference": ("z", wrist)}
    guides = {frozenset((f"{axis}_linear_rail", f"{axis}_linear_block")) for axis in "xyz"}
    for x, y, z in itertools.product(X_STROKE, (-19.05, 0, 19.05, 38.10), (0, 24)):
        posed = posed_assembly(shapes, x, y, z)
        bounds = {name: s.BoundingBox() for name, s in posed.items()}
        for left, right in itertools.combinations(posed, 2):
            if frozenset((left, right)) in guides:
                continue
            a, b = bounds[left], bounds[right]
            intersects = (min(a.xmax, b.xmax) - max(a.xmin, b.xmin) > 0.01
                          and min(a.ymax, b.ymax) - max(a.ymin, b.ymin) > 0.01
                          and min(a.zmax, b.zmax) - max(a.zmin, b.zmin) > 0.01)
            if intersects:
                overlap = posed[left].intersect(posed[right]).Volume()
                if overlap > 0.5:
                    raise ValueError(f"{left} overlaps {right} by {overlap:.2f} mm³ at {(x, y, z)}")
    print("Checked all 24 CAD positions across X, row, and lift settings", flush=True)
    gear_pair = {name: shapes[name] for name in ("x_pinion", "x_rack")}
    for half_mm in range(-10, 11):
        x = half_mm / 2
        posed = posed_assembly(gear_pair, x, 0, 0)
        if posed["x_pinion"].intersect(posed["x_rack"]).Volume() > 0.5:
            raise ValueError(f"X rack and pinion overlap at {x:.1f} mm")
    print("Checked X rack engagement every 0.5 mm across working travel", flush=True)


def export_models(output, parts, reference, wrist, upgrade):
    files = output / "print"
    visuals = output / "meshes"
    files.mkdir(parents=True, exist_ok=True)
    visuals.mkdir(parents=True, exist_ok=True)
    assembly = cq.Assembly(name="Mimic2Type_XYZ_arm")
    groups = {name: [] for name in COLORS}
    for name, (group, shape) in (parts | reference).items():
        assembly.add(shape, name=name, color=cq.Color(*COLORS[group]))
        display = mesh(shape)
        if group == "pad":
            display.apply_translation(neutral_palm())
        groups[group].append(display)
        if name in upgrade:
            printable = print_mesh(name, shape)
            if len(shape.Solids()) != 1 or not shape.isValid() or not printable.is_volume:
                raise ValueError(f"{name} is not one watertight solid")
            printable.export(files / f"{name}.stl")
    assembly.add(wrist, name="stock_right_wrist_reference", color=cq.Color(0.42, 0.43, 0.44))
    step = output / "arm_assembly.step"
    assembly.export(str(step))
    step.write_bytes(b"".join(line.rstrip(b" \t") + b"\n" for line in step.read_bytes().splitlines()))
    for group, meshes in groups.items():
        trimesh.util.concatenate(meshes).export(visuals / f"{group}.stl")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pollen", type=Path, default=HERE.parents[2] / "AmazingHand-enhanced-demo")
    parser.add_argument("--output", type=Path, default=HERE)
    parser.add_argument("--verify-travel", action="store_true")
    args = parser.parse_args()
    parts, reference, wrist, upgrade = build_xyz(args.pollen)
    if args.verify_travel:
        verify_travel(parts, reference, wrist)
    export_models(args.output, parts, reference, wrist, upgrade)


if __name__ == "__main__":
    main()
