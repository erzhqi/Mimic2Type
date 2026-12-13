"""Convert the pinned SO100 follower STEP into joint-local MuJoCo mesh arrays."""

import argparse
import hashlib
from pathlib import Path

import cadquery as cq
import numpy as np

SHA256 = "6dda8ce9858b2a460082eb192678ba4dcfc062d8bbacc160111bf2019b8c6658"
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("assembly", type=Path)
parser.add_argument("--pollen", type=Path, default=Path("../AmazingHand-enhanced-demo"))
args = parser.parse_args()
if hashlib.sha256(args.assembly.read_bytes()).hexdigest() != SHA256:
    parser.error("Expected the SO100 follower STEP pinned in doc/short_so100.md")
solids = cq.importers.importStep(str(args.assembly)).val().Solids()
adapter = cq.importers.importStep(str(args.pollen / "cad/step/SO-ARM_Interface.step")).val()
# STEP is Y-up. Point the shoulder outboard (+Z in STEP) towards the pad.
axes = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]])
arrays = {}


def export(name, solid, center, frame):
    vertices, faces = solid.tessellate(0.08, 0.25)
    arrays[name] = (np.array([p.toTuple() for p in vertices]) - center) @ frame.T / 1000
    arrays[name + "_faces"] = np.array(faces, dtype=np.int32)


def level(y, z):
    c, s = np.array([y, z]) / np.hypot(y, z)
    return np.array([[1, 0, 0], [0, c, s], [0, -s, c]]) @ axes


for i in (0, 1, 2, 3, 7):
    export(f"base{i}", solids[i], [0, 0, 45.2], axes)
for i in (4, 5, 6, 8):
    export(f"pan{i}", solids[i], [0, 0, 45.2], axes)
for i in (9, 15):
    export(f"lift{i}", solids[i], [0, 119, 75.8], level(-115.79, 7.04))
for i in (12, 18):
    export(f"pitch{i}", solids[i], [0, 152.43, 92.41], level(0.37689644, -0.9262554))
export("roll_adapter", adapter, [24.5, -11.5, 108.2], np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]))
np.savez_compressed(Path(__file__).with_name("meshes.npz"), **arrays)
