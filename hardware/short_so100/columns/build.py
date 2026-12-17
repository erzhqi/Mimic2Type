"""Build the column typing wrist and optional tapered shell from Pollen CAD, mm."""

import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

OUT = Path(__file__).resolve().parent
O = (0, 0, 0)
X = (1, 0, 0)


def export(body, name):
    if len(body.Solids()) != 1 or not body.isValid():
        raise ValueError(name)
    step = OUT / (name + ".step")
    cq.exporters.export(body, str(step))
    step.write_bytes(b"\n".join(s.rstrip() for s in step.read_bytes().splitlines()) + b"\n")
    stl = OUT / (name + ".stl")
    body.exportStl(str(stl), tolerance=0.04, angularTolerance=0.15)
    mesh = trimesh.load_mesh(stl)
    mesh.update_faces(mesh.nondegenerate_faces() & mesh.unique_faces())
    mesh.remove_unreferenced_vertices()
    if not mesh.is_volume or len(mesh.split()) != 1:
        raise ValueError(f"{name} is not a closed mesh")
    mesh.export(stl)
    print(name, body.Volume(), mesh.bounds)


def adapter(stock, wrist, length, pitch):
    # Z points toward the servo, Y is hand up. Datum on the servo seating plane.
    stock = stock.translate((-24.5, 11.5, -102.2))
    wrist = wrist.translate((-24.5, 102.2, 11.5)).rotate(O, X, -90)

    def place(s):
        return s.rotate(O, X, pitch).translate((0, 0, -length))

    # Retain the original three lobes, their mating face and all six wrist holes.
    flange = stock.intersect(cq.Solid.makeBox(70, 70, 3, (-35, -35, 0)))
    # Trim a cylindrical hub flush with the tilted mating face.
    hub = cq.Solid.makeCylinder(12, 45, (0, 0, -45))
    hub = hub.intersect(place(cq.Solid.makeBox(80, 80, 60, (-40, -40, 0))))
    # Fill the old horn pattern before drilling from the new horn face.
    flange = flange.fuse(cq.Solid.makeCylinder(10.5, 3)).clean()
    part = place(flange).fuse(hub)
    # Provide a straight tool path to each wrist screw through the hub envelope.
    holes = []
    for face in flange.Faces():
        if face.geomType() != "CYLINDER":
            continue
        box = face.BoundingBox()
        if abs(box.xlen - 3.2) < 0.01 and abs(box.ylen - 3.2) < 0.01:
            x, y, _ = box.center.toTuple()
            holes.append((x, y))
            part = part.cut(place(cq.Solid.makeCylinder(2, 45, (x, y, 3))))
    if len(holes) != 6:
        raise ValueError(f"Expected six wrist holes, found {len(holes)}")
    for x, y in holes:
        head = place(cq.Solid.makeCylinder(3, 3, (x, y, 3)))
        if part.intersect(head).Volume() > 1e-4:
            raise ValueError("wrist screw head interference")
    # Horn screws installed before wrist. Keep the original 4 mm grip length.
    for x in [-4.95, 4.95]:
        for y in [-4.95, 4.95]:
            part = part.cut(cq.Solid.makeCylinder(1.6, 40, (x, y, -35)))
            part = part.cut(cq.Solid.makeCylinder(2.7, 31, (x, y, -35)))
    part = part.cut(cq.Solid.makeCylinder(2.7, 40, (0, 0, -35))).clean()
    overlap = part.intersect(place(wrist)).Volume()
    print("wrist overlap mm3", overlap)
    if overlap > 0.001:
        raise ValueError("wrist interference")
    print("centre", part.Center().toTuple())
    export(part, "wrist_adapter")


def taper(source, link):
    # Smooth lateral reduction beyond the screw bosses. Lock the central
    # strip over the 10 mm link and translate the side walls together.
    # Keep the simulator's original sampling so the vertex-based contact
    # estimate does not change just because STEP was remeshed.
    mesh = trimesh.load_mesh(source)
    mesh.apply_scale(1000)
    if not mesh.is_volume:
        raise ValueError("stock mesh")

    def smooth(t):
        u = np.clip(t, 0, 1)
        return u * u * (3 - 2 * u)

    x, y, _z = mesh.vertices.T.copy()
    if max(abs(link.BoundingBox().xmin), abs(link.BoundingBox().xmax)) > 5.01:
        raise ValueError("unexpected linkage")
    for name, reduction in [("reference", 0), ("slim_shell", 1.2)]:
        mesh.vertices[:, 0] = x - np.sign(x) * reduction * smooth((y - 78) / 6) * smooth((abs(x) - 5.3) / 4)
        if not mesh.is_volume or len(mesh.split()) != 1:
            raise ValueError("shell mesh")
        print(name, mesh.volume, "width near y=85", np.ptp(mesh.vertices[abs(y - 85) < 0.3, 0]))
        if reduction:
            mesh.export(OUT / "slim_shell.stl")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step_dir", type=Path)
    args = parser.parse_args()

    def read(name):
        return cq.importers.importStep(str(args.step_dir / (name + ".step"))).val()

    source = (
        args.step_dir.resolve().parents[1]
        / "Demo/AHSimulation/AHSimulation/AH_Right/mjcf/assets/distal_shell.stl"
    )
    taper(source, read("Amazing Hand Parts - Distal"))
    design = json.loads((OUT / "poses.json").read_text())
    adapter(
        read("SO-ARM_Interface"),
        read("Amazing Hand Parts - R-Wrist_Interface"),
        9.8 + design["extension_mm"],
        design["pitch_deg"],
    )
