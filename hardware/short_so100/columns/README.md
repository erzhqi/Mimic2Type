# Three-column wrist adapter for the shortened SO-ARM100

**Prototype for fit checks.** The index types `0147`, middle `258` and ring
`369`. The thumb stays parked. With stock shells the four saved arm positions
pass the geometric stroke screen. The [continuous validation](../../../doc/multifinger_typing_plan.md#continuous-column-validation)
passed all 100 digit transitions at nominal placement in MuJoCo. Height
and wrist offset errors caused failures. Confirm both dimensions before use.

![Horn side at left and wrist side at right](adapter.png)

[Editable STEP](wrist_adapter.step) · [Adapter STL in mm](wrist_adapter.stl) ·
[CAD generator](build.py) · [Experimental slim shell in mm](slim_shell.stl)

## Mounting dimensions

The adapter replaces the Pollen SO-ARM interface. The CAD origin is at the
centre of the horn seating surface. CAD +Z points toward the servo and +Y
points up. The wrist face centre is 24.8 mm along −Z, tilted +25° around X.
The rotation acts before the stock hand orientation in the roll frame.
There is no built-in lateral shift or roll. The servo can adjust roll per row.

- The 24 mm hub has four 3.2 mm through holes on a 9.9 mm square, 5.4 mm
  counterbores leaving 4 mm under the heads, and a central 5.4 mm bore.
- The wrist flange retains the three original lobes and six 3.2 mm holes.
  The generator checks a 6 mm diameter by 3 mm head envelope and cuts
  4 mm driver paths through the adapter. It found zero overlap with the
  Pollen right wrist STEP. Both STL exports are closed single volumes.
- **Check the mounting datum first.** The simulator uses 9.8 mm between
  roll face and wrist origin. The stock interface STEP is 6 mm thick.
  This prototype uses the full simulated 9.8 + 15 = 24.8 mm between
  mating planes. Measure the installed horn, seating recess and any spacer
  stack before committing to that length. If other parts already supply
  3.8 mm, shorten the CAD body accordingly and recheck the assembly.

Fit the adapter to the horn before attaching the wrist. Check seating,
thread engagement, access to the upper screw past the actual servo,
cable bend and fork clearance throughout travel with power off. The
generator checks the loose interface parts only. It does not establish
assembled tool access, strength or fatigue life.

## Shell comparison

Keep the stock shells. The optional rounded shell moves both side walls
inward by up to 1.2 mm each beyond the screw bosses, reducing width near
CAD Y = 85 mm from about 18.8 to 16.4 mm. It preserves the central 10.6 mm
strip over the linkage and all mounting features. Check minimum wall thickness,
linkage travel, appearance and print strength before using it.

Using the same source mesh and arm poses, the smallest adjacent-key gap
was 1.263 mm stock and 1.259 mm slim, both on `5`. This difference is too
small to guide fabrication. In a separate sensitivity check, retessellating
even the stock STEP changed the estimated top margin for `4` to 0.956 mm,
below the 1 mm gate. The lowest-vertex contact estimate is sensitive to
sampling. Confirm contact patches in physics and on the bench.

## Reproduce the checks

Run from the repository root. To regenerate CAD, use a separate Python
environment with CadQuery 2.6.1 and Trimesh 5.2.5 and the Pollen checkout
listed below. The simulation uses the project environment.

```sh
python hardware/short_so100/columns/build.py ../AmazingHand/cad/step
.venv/bin/python sim/column_reach.py --output /tmp/column-screen.json
.venv/bin/python sim/check_column_mount.py
```

[Poses](poses.json) gives pan, lift, pitch and roll in degrees at the
295 mm placement. [Screen results](screen.json) records independent taps,
grid indices for home poses, finger angles in radians and clearances in mm.
Use `--search` to explore nearby joint configurations. For a different
mount, pass a copy of the pose file with `--poses`, change the extension
and pitch and supply suitable starting angles. The local search is heuristic.
A missing row means the sampled poses failed. It cannot prove infeasibility.

The screen checks 1 mm keytop and adjacent-key margins, 2 mm idle-finger
gap, 3 mm proximal, desk and idle-key clearance and 5 mm palm-to-key
clearance. The per-tap score is the minimum of top margin, neighbor gap
and finger gap minus 1 mm. A null palm distance means no key was within
the proximity filter. The full-row score is the worst tap score.

The static check independently compares the four transforms against
MuJoCo and estimates gravity loads with the modeled twin extension springs
and a fixed reference finger posture. The 10.59 cm³ adapter weighs an
estimated 13.1 g as solid PLA at 1.24 g/cm³. The largest predicted load
is 0.335 N·m on wrist pitch at `789`, leaving 0.155 N·m under the assumed
0.49 N·m limit. This check excludes acceleration and key forces. It updates
mass and centre of mass only. The dynamic probe below
uses the adapter mesh, centre of mass and full inertia.

## Continuous simulation

The [dynamic probe](../../../sim/validate_columns.py) uses stock shells,
a solid PLA mass estimate, the 295 mm placement and two extension springs.
Run these from the repository root. The default sequence visits every
ordered pair once. Every trial starts at the raised pose with neutral fingers.

```sh
.venv/bin/python sim/validate_columns.py --sequence 0123456789
.venv/bin/python sim/validate_columns.py --output /tmp/columns_pairs.json
.venv/bin/python sim/validate_columns.py --timestep 0.0005 --output /tmp/columns_pairs_fine.json
.venv/bin/python sim/column_sensitivity.py /tmp/columns_offsets.json
.venv/bin/python sim/probe_short_so100.py --extensions --distance-mm 295 --sequence 0123456789
```

The sensitivity sweep records failures as data. It tests each offset
independently with the original commands. Measure the installed offset
along the roll axis and calibrate keytop height before testing strokes.

## Source and attribution

Derived from Pollen Robotics’ [Amazing Hand at 3e82410](https://github.com/pollen-robotics/AmazingHand/tree/3e8241074df3436a3044ced4881e3bb2133aa725)
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
The bracket retains the SO-ARM interface flange and changes its angle, hub
and fastener passages. The optional shell tapers the right-hand simulation
mesh. See the [typing plan](../../../doc/multifinger_typing_plan.md)
for the comparison and outstanding validation.
