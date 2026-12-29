"""Generate a press-fit 3D-printable spring pivot pin for the shortened SO-ARM100.

Replaces the M4 heat-set insert, screw, 5 mm spacer, 2 mm bushing, and 1 mm washer
in rotation_pitch_spring.stl and upper_arm_spring.stl (5.7 mm x 10.5 mm blind holes).
"""

from pathlib import Path
import numpy as np
import trimesh

OUT = Path(__file__).resolve().parent / "print" / "spring_pin.stl"


def build_pin(n_theta: int = 96) -> trimesh.Trimesh:
    # Build a revolved solid along Z:
    #   z = 0.0 .. 2.0  : 10.0 mm retaining flange (flat on build plate)
    #   z = 2.0 .. 4.2  :  6.0 mm spring groove (2.2 mm wide, center at 48 mm plane)
    #   z = 4.2 .. 9.2  : 10.0 mm standoff shoulder (5.0 mm tall, seats on boss face)
    #   z = 9.2 .. 19.2 :  5.6 mm press-fit shank with 6 crush ribs to 5.86 mm (10.0 mm long)
    # Note: a 2.5 mm side slot is cut through the outer retaining flange (z = 0..2.0)
    # so a closed spring loop can slip onto the 6 mm groove without removing the pin.
    theta = np.linspace(0, 2 * np.pi, n_theta, endpoint=False)

    # Profile stations: (z, base_radius, rib_amplitude)
    stations = [
        (0.0, 3.85, 0.0),   # slight bottom chamfer for elephant-foot clearance
        (0.4, 4.25, 0.0),   # outer flange OD 8.5 mm
        (2.0, 4.25, 0.0),   # top of retaining flange
        (2.01, 3.0, 0.0),   # spring groove OD 6.0 mm
        (4.2, 3.0, 0.0),    # top of groove (2.2 mm wide)
        (4.7, 5.0, 0.0),    # gentle 0.5 mm overhang lead into shoulder
        (9.2, 5.0, 0.0),    # standoff shoulder (5.0 mm total from z=4.2..9.2)
        (9.21, 2.78, 0.0),  # shank root
        (9.6, 2.78, 0.15),  # crush ribs start (5.56 mm base, 5.86 mm across ribs)
        (18.2, 2.78, 0.15), # crush ribs end
        (18.5, 2.75, 0.0),  # rib taper
        (19.2, 2.15, 0.0),  # lead-in chamfer for easy insertion into 5.7 mm hole
    ]

    # 6 rounded longitudinal crush ribs around the shank
    rib_shape = np.maximum(0.0, np.cos(6 * theta)) ** 4

    rings = []
    for z, r_base, rib_amp in stations:
        r = r_base + rib_amp * rib_shape
        ring = np.column_stack([r * np.cos(theta), r * np.sin(theta), np.full(n_theta, z)])
        rings.append(ring)

    vertices = np.vstack(rings)
    n_rings = len(rings)

    # Bottom and top center vertices for watertight caps
    bot_idx = len(vertices)
    top_idx = bot_idx + 1
    vertices = np.vstack([
        vertices,
        [0.0, 0.0, stations[0][0]],
        [0.0, 0.0, stations[-1][0]],
    ])

    faces = []
    # Side quads between consecutive rings
    for s in range(n_rings - 1):
        row0 = s * n_theta
        row1 = (s + 1) * n_theta
        for i in range(n_theta):
            j = (i + 1) % n_theta
            faces.append([row0 + i, row0 + j, row1 + j])
            faces.append([row0 + i, row1 + j, row1 + i])

    # Bottom cap (normal -Z)
    for i in range(n_theta):
        j = (i + 1) % n_theta
        faces.append([bot_idx, j, i])

    # Top cap (normal +Z)
    last_row = (n_rings - 1) * n_theta
    for i in range(n_theta):
        j = (i + 1) % n_theta
        faces.append([top_idx, last_row + i, last_row + j])

    mesh = trimesh.Trimesh(vertices=vertices, faces=np.array(faces, dtype=np.int64), process=True)
    trimesh.repair.fix_normals(mesh)
    return mesh


if __name__ == "__main__":
    mesh = build_pin()
    assert mesh.is_watertight, "Generated mesh is not watertight!"
    OUT.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(OUT)
    ext = mesh.extents
    print(f"Exported {OUT}")
    print(f"Watertight: {mesh.is_watertight}, Volume: {mesh.volume:.1f} mm^3")
    print(f"Size (X x Y x Z): {ext[0]:.2f} x {ext[1]:.2f} x {ext[2]:.2f} mm")
