"""Build the typing shell from Pollen's distal-shell STEP. CAD dimensions are mm."""

import argparse
from pathlib import Path

import cadquery as cq
import trimesh


def export_mesh(solid, path, tolerance, angular_tolerance):
    solid.exportStl(str(path), tolerance=tolerance, angularTolerance=angular_tolerance)
    mesh = trimesh.load_mesh(path)
    mesh.update_faces(mesh.nondegenerate_faces() & mesh.unique_faces())
    mesh.remove_unreferenced_vertices()
    if not mesh.is_volume or len(mesh.split()) != 1:
        raise RuntimeError(f"{path} must contain one watertight, outward-facing mesh")
    mesh.export(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stock_cad", type=Path, help="Pollen's AmazingHand/cad/step directory")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--extension", type=float, default=10.0, help="Projection along the tip axis in mm")
    args = parser.parse_args()
    if args.extension < 5.6:
        parser.error("--extension must be at least 5.6 mm for the 7 mm rounded tip")

    stock = cq.importers.importStep(str(args.stock_cad / "Amazing Hand Parts - Distal_Shell.step")).val()
    link = cq.importers.importStep(str(args.stock_cad / "Amazing Hand Parts - Distal.step")).val()
    root = cq.Vector(0, 89, -7.8)
    axis = cq.Vector(0, 0.6, -0.8)
    embed = 0.8
    radius = 3.5
    cap_center = args.extension - radius
    # A flared root spreads the load across the stock shell wall.
    base = cq.Solid.makeCone(4.75, radius, 2 + embed, root - axis * embed, axis)
    stem = cq.Solid.makeCylinder(radius, cap_center - 1.9 + 0.02, root + axis * 1.9, axis)
    cap = cq.Solid.makeSphere(radius, root + axis * cap_center, axis, -90, 90)
    tip = base.fuse(stem, cap).clean()
    shell = stock.fuse(tip).clean()

    if not tip.isValid() or not shell.isValid() or len(shell.Solids()) != 1:
        raise RuntimeError("The shell and tip must fuse into one valid solid")
    if tip.intersect(link).Volume() > 1e-5:
        raise RuntimeError("The tip intrudes into the stock distal linkage")

    args.output.mkdir(parents=True, exist_ok=True)
    step_path = args.output / "typing_shell.step"
    cq.exporters.export(shell, str(step_path))
    step_path.write_bytes(b"".join(line.rstrip(b" \t") + b"\n" for line in step_path.read_bytes().splitlines()))
    export_mesh(shell, args.output / "typing_shell.stl", 0.08, 0.22)
    export_mesh(tip, args.output / "typing_tip.stl", 0.05, 0.18)
    print(f"Added CAD volume: {shell.Volume() - stock.Volume():.1f} mm³")


if __name__ == "__main__":
    main()
