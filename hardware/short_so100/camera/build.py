"""Fixed 45-degree camera shelf on a 20 mm T-slot post. Coordinates in mm from desk below 5."""

from pathlib import Path

import cadquery as cq
import trimesh

OUT = Path(__file__).resolve().parent
# Post front face, shelf centre and optical axis are all on X = 0.
BACK = 410
WIDTH = 48
THICK = 8
ROOT = BACK - THICK
DROP = THICK * 2**0.5


def slab(x, width, yz):
    return cq.Workplane("YZ", origin=(x, 0, 0)).polyline(yz).close().extrude(width).val()


def build():
    # Upper plane z = y - 10. Keep the central underside free for a tripod screw.
    shelf = slab(-WIDTH / 2, WIDTH, [(310, 300), (BACK, 400), (BACK, 400 - DROP), (310, 300 - DROP)])
    wall = slab(-WIDTH / 2, WIDTH, [(ROOT, 240), (BACK, 240), (BACK, 400), (ROOT, 392)])
    web = slab(-24, 6, [(310, 292), (ROOT + 2, 386), (ROOT + 2, 248), (310, 282)])
    part = shelf.fuse(wall, web, web.mirror("YZ")).clean()
    # Two tool-accessible M5 clearance holes on one post slot.
    for z in (254, 278):
        part = part.cut(cq.Solid.makeCylinder(2.75, 20, (0, 398, z), (0, 1, 0)))
    plane = cq.Plane(origin=(0, 330, 320), xDir=(1, 0, 0), normal=(0, -1, 1))
    slot = cq.Workplane(plane).slot2D(27, 7, 90).extrude(14, both=True).val()
    part = part.cut(slot).clean()
    if not part.isValid() or len(part.Solids()) != 1:
        raise ValueError("Invalid bracket")
    for z in (254, 278):
        if part.intersect(cq.Solid.makeCylinder(6, 105, (0, 297, z), (0, 1, 0))).Volume() > 1e-4:
            raise ValueError("Blocked hex driver")
    for s in (-10, 0, 10):
        c = cq.Workplane(plane).center(0, s).workplane(offset=-8.01).circle(9).extrude(-35).val()
        if part.intersect(c).Volume() > 1e-4:
            raise ValueError("Tripod screw head interference")
    return part


if __name__ == "__main__":
    body = build()
    step = OUT / "camera_shelf.step"
    cq.exporters.export(body, str(step))
    step.write_bytes(b"\n".join(line.rstrip() for line in step.read_bytes().splitlines()) + b"\n")
    # Put the flat side of one web on the build plate.
    stl = OUT / "camera_shelf.stl"
    body.rotate((0, 0, 0), (0, 1, 0), 90).exportStl(str(stl), tolerance=0.05, angularTolerance=0.15)
    mesh = trimesh.load_mesh(stl)
    mesh.apply_translation(-mesh.bounds[0])
    if not mesh.is_volume or len(mesh.split()) != 1:
        raise ValueError("Mesh is not a single closed volume")
    mesh.export(stl)
    print(mesh.extents, mesh.volume)
