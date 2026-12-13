"""Check adjacent printed pieces at the endpoints from a short-arm probe."""

import argparse
import json
import math
from pathlib import Path

import cadquery as cq

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("assembly", type=Path)
parser.add_argument("trials", type=Path, nargs="+")
args = parser.parse_args()
solids = cq.importers.importStep(str(args.assembly)).val().Solids()
# +X in the STEP becomes -X in the probe. Re-index the original upper arm
# and wrist separately, keeping the pitch fork on the former elbow axis.
upper_zero = math.degrees(math.atan2(7.04, -115.79))
pitch_zero = math.degrees(math.atan2(-0.9262554, 0.37689644)) - upper_zero + 360
shoulder = (0, 119, 75.8)
distal = (0, 126.04, -39.99)
fork = [solids[i].translate((0, 126.04 - 152.43, -39.99 - 92.41)) for i in (12, 18)]
poses = {
    tuple(trial[phase]["deg"][1:3])
    for path in args.trials
    for trial in json.loads(path.read_text())["trials"].values()
    for phase in ("raised", "press")
}
for lift, pitch in sorted(poses):
    upper = solids[9].rotate(shoulder, (1, *shoulder[1:]), upper_zero - lift)
    checks = [(upper, solids[i]) for i in (4, 5)]
    checks.extend((s.rotate(distal, (1, *distal[1:]), pitch_zero - pitch), solids[9]) for s in fork)
    for part, housing in checks:
        overlap = part.intersect(housing).Volume()
        if overlap > 0.01:
            raise ValueError(f"Overlap {overlap:.3f} mm³ at lift {lift}, pitch {pitch}")
print(f"Checked {len(poses)} shoulder and wrist endpoint poses against adjacent housings")
