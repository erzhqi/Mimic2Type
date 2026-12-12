"""Build the inverted-yaw rotary arm for a 20 mm table edge."""

import argparse
from importlib.util import module_from_spec, spec_from_file_location
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
COMPACT = HERE.parent / "arm_3r"
spec = spec_from_file_location("compact_arm_cad", COMPACT / "build_arm.py")
arm = module_from_spec(spec)
spec.loader.exec_module(arm)

# Shoulder-relative CAD coordinates. The table extends in +Y from its edge.
EDGE = 72
TOP = arm.DECK_Z
TABLE_THICKNESS = 20
# Raise the entire yaw stack 10 mm, leaving the shoulder and keypad fixed.
YAW_FACE_Z = TOP - 19
BEARING_BOTTOM = YAW_FACE_Z + 8
BEARING_STACK = 8
ROTOR_BOTTOM = BEARING_BOTTOM + BEARING_STACK
BEARING_PITCH = 2.563 * 25.4
BEARING_HOLES = [(i * BEARING_PITCH / 2, j * BEARING_PITCH / 2) for i in (-1, 1) for j in (-1, 1)]
ASSEMBLY_YAW = 22.5
CLAMP_CENTERS = (-56, 56)
CLAMP_Y = EDGE + 16
box, cylinder, drill = arm.box, arm.cylinder, arm.drill


def yaw_up(shape):
    return shape.translate((0, 0, YAW_FACE_Z))


def sleeve(carrier, location):
    """Bond the open sleeve to its frame, filling the obsolete M3 holes."""
    place = yaw_up if location == "yaw" else lambda shape: arm.at_servo(shape, location)
    plugs = [cylinder(1.9, 10, (u, v, -31.5)) for u, v in arm.CRADLE_HOLES]
    return carrier.fuse(place(arm.cradle()), *(place(plug) for plug in plugs)).clean()


def clamp_base():
    # The table ties two short clamp lands together. Leave the sides of
    # the tray clear for the backs of the C-clamps.
    lands = []
    for side in (-1, 1):
        lands.extend([
            box((44, 38, 10), (side * 46, 80, TOP + 5)),
            box((22, 14, 16), (side * 36, 62, TOP - 5)),
            box((22, 34, 8), (side * 36, 52, BEARING_BOTTOM - 4)),
        ])
    deck = box((84, 84, 6), (0, 0, BEARING_BOTTOM - 3)).fuse(
        *lands,
        yaw_up(arm.cradle_frame()),
        *(box((16, 5, 32), (-12, y, YAW_FACE_Z - 12)) for y in (-24, 24)),
    )
    deck = drill(deck, [(0, 0, BEARING_BOTTOM - 7)], 29, 8)
    deck = drill(deck, [(x, y, BEARING_BOTTOM - 7) for x, y in BEARING_HOLES], 3.6, 8)
    pocket = box((53, 32, 26), (-12.5, 0, -17.7))
    connector = box((47, 27, 19), (-12.5, 0, -35))
    return sleeve(deck.cut(yaw_up(pocket), yaw_up(connector)), "yaw")


def yaw_rotor():
    # Clip the four outer corners while preserving the bearing hole lands.
    plate = (arm.cq.Workplane().box(77, 77, 8).edges("|Z").chamfer(4)
             .val().translate((0, 0, ROTOR_BOTTOM + 4)))
    outrigger = box((58, 38, 8), (-61, 0, ROTOR_BOTTOM + 4))
    horn_face = YAW_FACE_Z + 4.5
    spigot = cylinder(12.5, ROTOR_BOTTOM + 2 - horn_face, (0, 0, horn_face))
    rotor = plate.fuse(outrigger, spigot).clean()
    rotor = drill(rotor, [(x, y, horn_face - 1) for x, y in arm.HORN_HOLES], 3.25, 23)
    rotor = drill(rotor, [(x, y, ROTOR_BOTTOM + 5) for x, y in arm.HORN_HOLES], 5.7, 4)
    rotor = drill(rotor, [(0, 0, horn_face - 1)], 6.1, 23)
    rotor = drill(rotor, [(x, y, ROTOR_BOTTOM - 1) for x, y in BEARING_HOLES], 3.6, 10)
    # At assembly yaw three screw paths clear the narrower rotor.
    # Only the outrigger crosses the fourth path.
    a = math.radians(-ASSEMBLY_YAW)
    access = [(x*math.cos(a) - y*math.sin(a), x*math.sin(a) + y*math.cos(a), ROTOR_BOTTOM - 1)
              for x, y in BEARING_HOLES if x < 0 and y < 0]
    return drill(rotor, access, 8, 10)


def yaw_carriage():
    z = ROTOR_BOTTOM + 8
    foot = box((32, 40, 9), (-74, 0, z + 4.5))
    mast = box((20, 25, 142), (-80, 0, -61))
    cheek = box((49.7, 18, 12), (-59.5, -10, -20))
    riser = yaw_rotor().fuse(foot, mast, cheek, arm.at_servo(arm.cradle_frame(), "shoulder"),
                      box((38, 14, 12), (-65, 11, 3)),
                      box((13, 35, 9), (-52, 16, 6)),
                      box((10, 14, 14), (-52, 29, 6))).clean()
    riser = arm.open_cradle_frame(riser, "shoulder")
    riser = drill(riser, [(-59, arm.SPRING_FIXED[1], arm.SPRING_FIXED[2])], 4.3, 13, arm.X)
    # Bevel only the outside corners that set the diagonal print footprint.
    # Leave the servo cavity, strap windows and spring eye in place.
    riser = sleeve(riser, "shoulder")

    def bevel(y, z, run):
        return (arm.cq.Workplane("YZ", origin=(-65, 0, 0))
                .polyline([(y, z), (y + run, z), (y, z - abs(run))])
                .close().extrude(60).val())

    return riser.cut(bevel(-42.5, 22.5, 8), bevel(36, 13, -2.5)).clean()


def bearing_plate(z):
    side = 76.2
    plate = box((side, side, BEARING_STACK / 2), (0, 0, z + BEARING_STACK / 4))
    plate = drill(plate, [(0, 0, z - 1)], 31.75, 6)
    return drill(plate, [(x, y, z - 1) for x, y in BEARING_HOLES], 3.6, 6)


def clamp_envelope(x):
    # A dimensional envelope for a metal clamp, with its pads touching the work.
    depth = 40
    back = CLAMP_Y - depth
    arch = box((12, 10, 57), (x, back, -147.5))
    upper = box((12, depth, 8), (x, (back + CLAMP_Y) / 2, -134))
    lower = box((12, depth, 8), (x, (back + CLAMP_Y) / 2, -176))
    jaw = cylinder(10, 4, (x, CLAMP_Y, TOP + 10))
    screw = cylinder(4, 20, (x, CLAMP_Y, -182))
    pad = cylinder(10, 2, (x, CLAMP_Y, TOP - TABLE_THICKNESS - 2))
    # Top bar sits above its pad to leave the printed plate unobstructed.
    return arch.fuse(upper.translate((0, 0, 12)), lower, jaw, screw, pad).clean()


def build(pollen):
    stock, references = arm.build(pollen)
    parts = {
        "clamp_base": ("fixed", clamp_base()),
        "yaw_carriage": ("yaw", yaw_carriage()),
        "upper_link": ("upper", sleeve(stock["upper_link"][1], "elbow")),
        "forearm_with_wrist_mount": stock["forearm_with_wrist_mount"],
    }
    reference = {name: value for name, value in references.items()
                 if not name.startswith("yaw_") and not name.endswith("_cradle")}
    reference.update({
        "yaw_servo": ("fixed", yaw_up(box((45.23, 24.73, 33), (-12.5, 0, -16.5))), "servo"),
        "yaw_horn": ("yaw", yaw_up(cylinder(9.975, 2.5, (0, 0, 2))), "metal"),
        "yaw_bearing_lower": ("fixed", bearing_plate(BEARING_BOTTOM), "metal"),
        "yaw_bearing_upper": ("yaw", bearing_plate(BEARING_BOTTOM + BEARING_STACK / 2), "metal"),
        "tabletop_20mm": ("fixed", box((330, 290, TABLE_THICKNESS), (0, EDGE + 145, TOP - 10)), "wrist"),
        "left_c_clamp": ("fixed", clamp_envelope(CLAMP_CENTERS[0]), "metal"),
        "right_c_clamp": ("fixed", clamp_envelope(CLAMP_CENTERS[1]), "metal"),
    })
    return parts, reference


def verify_assembly(parts, reference):
    """Check nominal insertion paths before fitting the driven links."""
    def clear(label, tool, target):
        volume = tool.intersect(target).Volume()
        if volume > 0.01:
            raise ValueError(f"{label} obstructed by {volume:.2f} mm³")

    base, carriage, upper = (parts[n][1] for n in ("clamp_base", "yaw_carriage", "upper_link"))
    for joint, carrier in (("yaw", base), ("shoulder", carriage), ("elbow", upper)):
        # Yaw slides up from below with its horn. Pitch servos enter output-side.
        place = yaw_up if joint == "yaw" else lambda shape: arm.at_servo(shape, joint)
        case = box((45.23, 24.73, 93), (-12.5, 0, -46.5 if joint == "yaw" else 13.5))
        clear(joint, place(case), carrier)
        for u in (-24, 1):
            clear(joint + " strap", place(box((5, 44, 1.6), (u, 0, -16))), carrier)
    clear("yaw horn", yaw_up(cylinder(9.975, 62.5, (0, 0, -58))), base)
    lower = reference["yaw_bearing_lower"][1]
    top = reference["yaw_bearing_upper"][1]
    for angle in range(0, 23, 2):
        clear("assembly swing", arm.pose(carriage, "yaw", (angle, 0, 0)), base)
    turned = (ASSEMBLY_YAW, 0, 0)
    clear("assembly angle", arm.pose(carriage, "yaw", turned), base)
    for x, y in BEARING_HOLES:
        # Upper plate fastened before bringing the two prints together.
        clear("upper screw", cylinder(3.5, 30, (x, y, BEARING_BOTTOM - 26)),
              arm.pose(lower, "yaw", (-ASSEMBLY_YAW, 0, 0)))
        driver = cylinder(3.5, 80, (x, y, BEARING_BOTTOM + 4))
        for part in (top, carriage):
            clear("lower screw", driver, arm.pose(part, "yaw", turned))
    print("Checked servo insertion, strap slots and bearing tool paths", flush=True)


def verify_fold_clearance(parts, poses):
    """Check the folding elbow against the raised rotor and nominal screw heads."""
    rotor = yaw_rotor()
    heads = arm.cq.Compound.makeCompound([
        cylinder(3.5, 3.5, (x, y, ROTOR_BOTTOM + 8)) for x, y in BEARING_HOLES
    ])
    # Both parts share yaw. Only shoulder pitch changes their relative position.
    upper = parts["upper_link"][1]
    links = [arm.pose(upper, "upper", (0, angle, 0)) for angle in {q[1] for q in poses}]
    for label, obstacle in (("rotor", rotor), ("bearing screw heads", heads)):
        gap = min(obstacle.distance(link) for link in links)
        print(f"Minimum upper-link gap to {label}: {gap:.2f} mm", flush=True)
        if gap < 5:
            raise ValueError(f"Less than 5 mm folded clearance at {label}")


def print_orientation(name, shape):
    if name == "clamp_base":
        return shape.rotate(arm.ORIGIN, arm.X, -90)
    oriented = arm.print_shape(name, shape)
    if name == "yaw_carriage":
        # Keep the outside of the mast flat against the bed.
        return oriented.rotate(arm.ORIGIN, arm.Z, 41.26)
    return oriented


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pollen", type=Path, default=HERE.parents[2] / "AmazingHand-enhanced-demo")
    parser.add_argument("--output", type=Path, default=HERE)
    parser.add_argument("--arm-preview", type=Path)
    parser.add_argument("--verify-travel", action="store_true")
    args = parser.parse_args()
    data = json.loads((HERE / "typing_poses.json").read_text())
    parts, reference = build(args.pollen)
    for name, (_, shape) in parts.items():
        bounds = print_orientation(name, shape).BoundingBox()
        if max(bounds.xlen, bounds.ylen) > 165.0001 or bounds.zlen > 180.0001:
            raise ValueError(f"{name} exceeds the 165 mm footprint or 180 mm height limit")
    components = {name: (group, shape, group) for name, (group, shape) in parts.items()} | reference
    if args.verify_travel:
        verify_assembly(parts, reference)
        adapted = json.loads((COMPACT / "typing_poses.json").read_text())
        poses = sorted({tuple(q) for p in (data, adapted) for q in p["cad_check_deg"]})
        verify_fold_clearance(parts, poses)
        arm.verify(components, poses, fixtures={})
    # Reuse the existing forearm STL.
    new_prints = {n: p for n, p in parts.items() if n != "forearm_with_wrist_mount"}
    arm.export(args.output, new_prints, components, data["raised_deg"]["5"], args.arm_preview,
               orient=print_orientation, assembly_name="Mimic2Type_3R_inverted")


if __name__ == "__main__":
    main()
