"""Generate the printable Y/Z arm and its neutral-position assembly in millimetres."""

import argparse
import math
from pathlib import Path

import cadquery as cq
import trimesh

HERE = Path(__file__).resolve().parent
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
ORIGIN = (0, 0, 0)
MODULE = 1.25
TEETH = 20
RADIUS = MODULE * TEETH / 2
PITCH = math.pi * MODULE
PRESSURE = math.radians(20)
Y_DRIVE = (-36, -173, -18)
Z_DRIVE = (-34.5, -63, 23)
RAIL_HOLES_Y = tuple(-154.5 + 25 * i for i in range(6))
RAIL_HOLES_Z = (-14.5, 10.5, 35.5, 60.5)
BLOCK_HOLES = [(a, b) for a in (-10, 10) for b in (-10, 10)]
CRADLE_HOLES = [(a, b) for a in (-29, 6) for b in (-18, 18)]


def box(size, center):
    return cq.Workplane().box(*size).val().translate(center)


def cylinder(radius, length, origin, axis=Z):
    return cq.Solid.makeCylinder(radius, length, cq.Vector(*origin), cq.Vector(*axis))


def drill(part, points, diameter, length, axis=Z):
    return part.cut(*(cylinder(diameter / 2, length, point, axis) for point in points)).clean()


def shape_from_outline(points, thickness):
    return cq.Workplane().polyline(points).close().extrude(thickness).val()


def pinion():
    """20° involute flanks with printable clearance at the dedendum."""
    base = RADIUS * math.cos(PRESSURE)
    outer = RADIUS + MODULE
    root = RADIUS - 1.25 * MODULE
    half_angle = (PITCH / 2 - 0.16) / (2 * RADIUS)
    involute = lambda angle: math.tan(angle) - angle
    sections = [base + (outer - base) * i / 6 for i in range(7)]
    flank = [(r, half_angle + involute(PRESSURE) - involute(math.acos(base / r)))
             for r in sections]
    outline = []
    for tooth in range(TEETH):
        center = tooth * 2 * math.pi / TEETH
        cross = [(root, -flank[0][1]), *[(r, -a) for r, a in flank],
                 *reversed(flank), (root, flank[0][1])]
        outline.extend((r * math.cos(center + a), r * math.sin(center + a)) for r, a in cross)
    gear = shape_from_outline(outline, 7)
    horn = [(7, 0), (-7, 0), (0, 7), (0, -7)]
    gear = drill(gear, [(x, y, -0.1) for x, y in horn], 3.25, 7.2)
    gear = drill(gear, [(x, y, 3.8) for x, y in horn], 5.5, 4)
    # Relief for the metal horn boss and access to the servo's centre screw.
    gear = drill(gear, [(0, 0, -0.1)], 9.3, 2.2)
    return drill(gear, [(0, 0, -0.1)], 6.1, 7.2)


def rack(teeth):
    """Rack in XY, teeth pointing along -X and pitch line at X=0."""
    length = teeth * PITCH
    root = 1.25 * MODULE
    tip = -MODULE
    half = PITCH / 4 - 0.08
    points = [(root, -length / 2)]
    for i in range(teeth):
        y = (i + 0.5) * PITCH - length / 2
        points.extend([(root, y - half - root * math.tan(PRESSURE)),
                       (tip, y - half - tip * math.tan(PRESSURE)),
                       (tip, y + half + tip * math.tan(PRESSURE)),
                       (root, y + half + root * math.tan(PRESSURE))])
    points.extend([(root, length / 2), (8.5, length / 2), (8.5, -length / 2)])
    return shape_from_outline(points, 7)


def cradle():
    """Open servo sleeve for the C001 envelope, supported by a bolted flange."""
    shell = box((52, 31, 25), (-12.5, 0, -17.5))
    foot = box((57, 43, 4), (-12.5, 0, -23.5))
    # Through pocket leaves the output horn and the connectors exposed.
    cavity = box((46.25, 25.65, 42), (-12.5, 0, -18))
    shoe = shell.fuse(foot).cut(cavity)
    # Two rear-window openings for strap ends. Hook-and-loop straps retain the case axially.
    for x in (-24, 1):
        shoe = shoe.cut(box((5.5, 44, 2), (x, 0, -16)))
    # The flange holds the two halves across the windows.
    shoe = shoe.fuse(box((3, 31, 25), (-37, 0, -17.5)),
                     box((3, 31, 25), (12, 0, -17.5)))
    return drill(shoe, [(x, y, -26) for x, y in CRADLE_HOLES], 3.4, 6)


def placements():
    shoe = cradle()
    y_shoe_origin = (Y_DRIVE[0], Y_DRIVE[1], Y_DRIVE[2] - 5.5)
    z_shoe_origin = (Z_DRIVE[0], Z_DRIVE[1] - 5.5, Z_DRIVE[2])
    y_shoe = shoe.rotate(ORIGIN, Z, 90).translate(y_shoe_origin)
    z_shoe = shoe.rotate(ORIGIN, X, -90).translate(z_shoe_origin)
    return y_shoe, z_shoe, y_shoe_origin, z_shoe_origin


def wrist_adapter(pollen):
    stock = pollen / "cad" / "step" / "SO-ARM_Interface.step"
    wrist_file = pollen / "AmazingHand_Enhanced" / "cad" / "Step" / "Amazing Hand Enhanced Parts - R-Wrist_Interface.step"
    original = cq.importers.importStep(str(stock)).val()
    mate = original.translate((-24.5, 11.5, -102.2)).rotate(ORIGIN, X, 90)
    # Compare in the wrist's original CAD frame, before applying typing yaw.
    wrist = cq.importers.importStep(str(wrist_file)).val()
    overlap = mate.translate((24.5, -106, -11.5)).intersect(wrist).Volume()
    print(f"Wrist mating solid overlap: {overlap:.3f} mm³", flush=True)
    if overlap > 2:
        raise ValueError("Pollen mating geometry overlaps the Enhanced wrist")
    adapter = mate.translate((0, -3.8, 0)).rotate(ORIGIN, Z, -5)
    wrist = wrist.translate((-24.5, 102.2, 11.5)).rotate(ORIGIN, Z, -5)
    return adapter, wrist


def build(pollen):
    y_shoe, z_shoe, y_origin, z_origin = placements()
    # Fixed bed, with M3 rail fasteners, M4 fixture holes and the Y motor opening.
    bed = box((110, 216, 12), (-12, -108, -55))
    bed = drill(bed, [(0, v, -62) for v in RAIL_HOLES_Y], 3.4, 14)
    for x in (-58, 34):
        bed = drill(bed, [(x, y, -62) for y in (-203, -21)], 4.5, 14)
    bed = bed.cut(box((32, 53, 15), (y_origin[0], y_origin[1] - 12.5, -55)))
    bed = drill(bed, [(y_origin[0] - y, y_origin[1] + x, -62) for x, y in CRADLE_HOLES], 3.4, 14)
    # A deck for the Y rail block, with a left ledge under the Y rack.
    deck = box((64, 58, 7), (-7, -94, -32.5)).fuse(box((9, 38, 9), (-18.5, -106, -26)))
    deck = drill(deck, [(x, -94 + y, -37) for x, y in BLOCK_HOLES], 3.3, 19)
    tower_screws = [(x, y) for x in (-11, 15) for y in (-116, -78)]
    deck = drill(deck, [(x, y, -37) for x, y in tower_screws], 4.4, 19)
    deck = drill(deck, [(-17.25, y, -37) for y in (-119, -108)], 3.3, 22)
    y_rack = rack(30).translate((Y_DRIVE[0] + RADIUS, Y_DRIVE[1] + 3 * PITCH, Y_DRIVE[2] - 3.5))
    y_rack = drill(y_rack, [(-17.25, y, -22) for y in (-119, -108)], 3.3, 9)
    y_rack = drill(y_rack, [(-17.25, y, -16.7) for y in (-119, -108)], 5.8, 3)
    # Z tower bolts to the Y deck. Its vertical guide mounts on the front face.
    tower = box((54, 16, 100), (0, -86, 21)).fuse(box((54, 42, 7), (0, -97, -25.5)))
    tower = tower.fuse(box((58, 8, 48), (-44, -98, 23)))
    tower = drill(tower, [(0, -102, z) for z in RAIL_HOLES_Z], 3.4, 25, Y)
    tower = drill(tower, [(x, y, -30) for x, y in tower_screws], 4.4, 10)
    tower = tower.cut(
        box((15, 50, 16), (-21, -99, -21)),  # Y rack and ledge
        box((12.6, 12, 9), (0, -72, -26)),   # lower end of the Z rail
        box((53, 32, 31.6), (z_origin[0] - 12.5, -88, z_origin[2])),
        box((15, 4.4, 44), (-24, -92, z_origin[2])),
    )
    tower = drill(tower, [(z_origin[0] + x, -101, z_origin[2] - y) for x, y in CRADLE_HOLES],
                  3.4, 11, Y)
    tower = tower.fuse(box((13, 14, 16), (30, -85, 63)))
    tower = drill(tower, [(31, -94, 65)], 4.4, 19, Y)
    # Forearm block and open beam. Keep an access channel to the four block screws.
    arm = box((48, 8, 45), (0, -61, 0)).fuse(
        box((34, 46, 8), (0, -35, 18)), box((34, 46, 8), (0, -35, -18)),
        box((52, 6, 45), (0, -13.8, 0)), box((13, 12, 26), (-23, -57, 0)),
        box((13, 12, 16), (25, -57, 16)))
    arm = drill(arm, [(x, -66, z) for x, z in BLOCK_HOLES], 3.3, 10, Y)
    arm = drill(arm, [(26, -65, 18)], 4.4, 16, Y)
    arm = drill(arm, [(-17.4, -64, z) for z in (-8, 7)], 3.3, 16, Y)
    # Angled centre pattern matches the stock SO-ARM adapter in its -5° alignment.
    for x in (-4.95, 4.95):
        for z in (-4.95, 4.95):
            a = math.radians(-5)
            start = (x * math.cos(a) + 18 * math.sin(a), x * math.sin(a) - 18 * math.cos(a), z)
            arm = drill(arm, [start], 3.4, 8.5, (-math.sin(a), math.cos(a), 0))
    z_rack = rack(15).rotate(ORIGIN, X, 90).translate(
        (Z_DRIVE[0] + RADIUS, Z_DRIVE[1] + 3.5, Z_DRIVE[2] - 4.5 * PITCH))
    z_rack = drill(z_rack, [(-17.4, -67, z) for z in (-8, 7)], 3.3, 9, Y)
    # The steel block and rack sit on opposite sides of an open shelf in the forearm.
    arm = arm.cut(box((17, 6, 48), (-22, -62.5, 0))).clean()
    adapter, wrist = wrist_adapter(pollen)
    gear = pinion()
    y_pinion = gear.translate((Y_DRIVE[0], Y_DRIVE[1], Y_DRIVE[2] - 3.5))
    z_pinion = gear.rotate(ORIGIN, X, -90).translate((Z_DRIVE[0], Z_DRIVE[1] - 3.5, Z_DRIVE[2]))
    # Purchased components are represented by envelopes in the assembly only.
    servo = box((45.23, 24.73, 35), (-12.5, 0, -17.5))
    parts = {
        "base": ("fixed", bed), "y_carriage": ("y", deck), "z_tower": ("y", tower),
        "forearm": ("z", arm), "y_rack": ("y", y_rack), "z_rack": ("z", z_rack),
        "y_servo_cradle": ("fixed", y_shoe), "z_servo_cradle": ("y", z_shoe),
        "wrist_adapter": ("z", adapter), "y_pinion": ("fixed", y_pinion), "z_pinion": ("y", z_pinion),
    }
    reference = {
        "y_linear_rail": ("fixed", box((12, 150, 8), (0, -92, -45))),
        "y_linear_block": ("y", box((27, 45.4, 10), (0, -94, -41))),
        "z_linear_rail": ("y", box((12, 8, 100), (0, -74, 23))),
        "z_linear_block": ("z", box((27, 10, 45.4), (0, -70, 0))),
        "y_sts3215": ("fixed", servo.rotate(ORIGIN, Z, 90).translate(y_origin)),
        "z_sts3215": ("y", servo.rotate(ORIGIN, X, -90).translate(z_origin)),
    }
    return parts, reference, wrist


def verify_travel(parts, reference, wrist):
    """Check rigid-component overlap at the row and lift extremes."""
    shapes = parts | reference | {"wrist_reference": ("z", wrist)}
    guide_envelopes = {frozenset((f"{a}_linear_rail", f"{a}_linear_block")) for a in ("y", "z")}
    for y in (-19.05, 0, 19.05, 38.10):
        for z in (0, 24):
            posed = {}
            for name, (group, solid) in shapes.items():
                if name == "y_pinion":
                    solid = solid.rotate(Y_DRIVE, (Y_DRIVE[0], Y_DRIVE[1], Y_DRIVE[2] + 1),
                                         math.degrees(y / RADIUS))
                if name == "z_pinion":
                    solid = solid.rotate(Z_DRIVE, (Z_DRIVE[0], Z_DRIVE[1] + 1, Z_DRIVE[2]),
                                         math.degrees(-z / RADIUS))
                posed[name] = solid.translate((0, 0 if group == "fixed" else y, z if group == "z" else 0))
            names = list(posed)
            bounds = {name: solid.BoundingBox() for name, solid in posed.items()}
            for i, left in enumerate(names):
                a = bounds[left]
                for right in names[i + 1:]:
                    if frozenset((left, right)) in guide_envelopes:
                        continue
                    b = bounds[right]
                    intersects = (min(a.xmax, b.xmax) - max(a.xmin, b.xmin) > 0.01
                                  and min(a.ymax, b.ymax) - max(a.ymin, b.ymin) > 0.01
                                  and min(a.zmax, b.zmax) - max(a.zmin, b.zmin) > 0.01)
                    if intersects and posed[left].intersect(posed[right]).Volume() > 0.5:
                        raise ValueError(f"{left} overlaps {right} at Y={y}, Z={z}")
    print("Checked rack engagement and chassis overlap at all eight Y/Z poses", flush=True)


def mesh(shape):
    vertices, triangles = shape.tessellate(0.08, 0.2)
    return trimesh.Trimesh([v.toTuple() for v in vertices], triangles)


def print_mesh(name, shape):
    if name in ("z_rack", "forearm"):
        shape = shape.rotate(ORIGIN, X, -90)
    if name == "wrist_adapter":
        shape = shape.rotate(ORIGIN, Z, 5).rotate(ORIGIN, X, -90)
    printed = mesh(shape)
    printed.apply_translation(-printed.bounds[0])
    return printed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pollen", type=Path, default=HERE.parents[2] / "AmazingHand-enhanced-demo")
    parser.add_argument("--output", type=Path, default=HERE)
    parser.add_argument("--verify-travel", action="store_true", help="Check CAD overlaps at the eight working poses")
    args = parser.parse_args()
    print_dir, mesh_dir = (args.output / sub for sub in ("print", "meshes"))
    for path in (print_dir, mesh_dir):
        path.mkdir(exist_ok=True, parents=True)
    parts, reference, wrist = build(args.pollen)
    if args.verify_travel:
        verify_travel(parts, reference, wrist)
    assembly = cq.Assembly(name="Mimic2Type_YZ_arm")
    groups = {"fixed": [], "y": [], "z": []}
    colors = {"fixed": (0.25, 0.31, 0.38), "y": (0.16, 0.48, 0.61), "z": (0.79, 0.39, 0.17)}
    for name, (group, shape) in (parts | reference).items():
        assembly.add(shape, name=name, color=cq.Color(*colors[group]))
        triangles = mesh(shape)
        groups[group].append(triangles)
        if name in parts:
            if not shape.isValid() or len(shape.Solids()) != 1 or not triangles.is_volume:
                raise ValueError(f"{name} is not one printable solid "
                                 f"(solids={len(shape.Solids())}, valid={shape.isValid()}, mesh={triangles.is_volume})")
            if name in ("z_pinion", "z_servo_cradle"):
                continue  # Shared printable designs.
            label = {"y_pinion": "pinion", "y_servo_cradle": "servo_cradle"}.get(name, name)
            print_mesh(name, shape).export(print_dir / f"{label}.stl")
    assembly.add(wrist, name="stock_right_wrist_reference", color=cq.Color(0.42, 0.43, 0.44))
    step = args.output / "arm_assembly.step"
    assembly.export(str(step))
    step.write_bytes(b"".join(line.rstrip(b" \t") + b"\n" for line in step.read_bytes().splitlines()))
    for group, meshes in groups.items():
        trimesh.util.concatenate(meshes).export(mesh_dir / f"{group}.stl")


if __name__ == "__main__":
    main()
