# Short SO-ARM100 follower for numpad typing

## Current status

**Ready for prototype fit checks.** At 295 mm, the [two replacement prints](#integrated-spring-mounts) and modeled extension springs passed all 11 single taps and 121 ordered transitions in MuJoCo. The shoulder peaked at 0.155 N·m. The same placement failed without assistance.

The next step is a bench fit of the horn, clip, insert and pivot assemblies. Confirm the spring force at both working lengths before loading the arm. No specific spring SKU or physical assembly has been validated. The tests use scripted motion with stock fingertips. The learned policy has yet to be evaluated on this arm.

## Proposed assembly

Use the [SO-ARM100 follower](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO100) with the existing right Amazing Hand. Retain J1 base yaw and J2 shoulder lift. Keep the upper arm and its distal servo, use it for J4 wrist pitch, and attach the wrist fork there. Omit the lower arm and its motor. This eliminates the independent J3 elbow. Keep J5 wrist roll and replace both gripper jaws and J6 with the [Pollen SO-ARM adapter](https://github.com/pollen-robotics/AmazingHand/tree/eb78a9d/cad) and stock hand.

This proposal uses four arm servos. The stock inverted prototype has three. The pitch pivot and adapter hole patterns appear compatible in the follower STEP. The fork and horn solids overlap slightly even in the original assembly. Check the active and passive horns, retention, screw depth, wrist clearance and cable paths on the bench before loading the hand. The relocated wrist must use new joint zeros and limits.

## Verification scope

Check all eleven key approaches and releases against the simulated switches, report contact with the table or keypad housing, and compare loaded torque with the project's STS3215-C001 budget. Keep the stock fingertips and test the direct mount without a spring first. Wrist roll can tilt the hand but cannot independently set its reach and pitch. The inverted arm's calibration, policy and previous results do not transfer automatically.

## MuJoCo results

**The direct mount works in simulation at close range with very little shoulder margin.** At longer reach the same arm needed assistance. The distance below is the forward separation from the yaw axis to key `5`. Place its center 22 mm to the right of the yaw axis, with key tops 30 mm above the table. The shoulder is 119 mm above the table and 30.6 mm forward of the yaw axis at zero pan.

| Configuration | Individual taps | `0123456789.` simulated time | Peak shoulder torque on string |
| --- | ---: | ---: | ---: |
| [295 mm, no spring](../results/short_so100/unsupported.json) | 0/11 | Failed raised holds | Motor capped at 0.49 N·m |
| [192 mm, no spring](../results/short_so100/near.json) | 11/11 | [40.904 s](../results/short_so100/near_string.json) | 0.483 N·m |
| [295 mm, ideal shoulder spring](../results/short_so100/assisted.json) | 11/11 | [25.536 s](../results/short_so100/assisted_string.json) | 0.128 N·m |
| [295 mm, twin extension springs](../results/short_so100/extensions.json) | 11/11 | [25.536 s](../results/short_so100/extensions_string.json) | 0.155 N·m |

At 295 mm the raised poses alone require 0.541–0.715 N·m of modeled shoulder gravity torque. The unassisted shoulder saturated during settling. All three successful configurations repeated the string at 0.5 ms ([near](../results/short_so100/near_fine.json), [ideal spring](../results/short_so100/assisted_fine.json), [extension springs](../results/short_so100/extensions_fine.json)). The main trials used a 1 ms step in MuJoCo 3.3.2. Timing excludes the 0.30 s initial settle.

Both the [near run](../results/short_so100/near_pairs.json) and [spring-assisted run](../results/short_so100/assisted_pairs.json) passed all 121 ordered transitions in a continuous 122-press test. The peak shoulder torques were 0.483 and 0.128 N·m respectively. Only the stock ring fingertip contacted the keys.

The same ring finger presses every key. The script solves pan, lift and pitch for the fingertip and holds the fourth actuator at zero roll. The finger servos maintain the existing raised typing pose. This test uses known aligned key positions and gravity compensation through torque-limited actuators. It does not exercise the learned controller or placement calibration.

### Placement and tuning

- For both setups, aim the reference point 5 mm toward the base from each key center. The original centered 6.5 mm stroke also actuated the next row on several keys in exploratory testing. The tilted shell's contact point changes with pitch.
- At 192 mm, use 10 mm transit height, −1 mm reference height at press and a 22 mm/s tip speed cap. The near position folds the arm tightly. The tightest planned pitch was −142.09° against an assumed −143° lower bound. The worst individual tap used 0.484 N·m at the shoulder, only 0.006 N·m below the cap.
- At 295 mm, use 24 mm transit height, −3 mm at press and 60 mm/s. The ideal torsion spring supplies 0.38 × (2.3 − shoulder angle in radians) N·m. The timing difference includes changes in speed, stroke and placement. The ideal joint spring is a comparison case. The extension pair below is the proposed hardware approach.

## Integrated spring mounts

**Prototype status.** Two replacement prints incorporate all four spring anchors. Reuse the SO100 base, servo holders, horns and wrist assembly. No separate printed collar or rear bracket is needed. These are modified parts from the pinned SO100 follower, not interchangeable SO101 parts. The [assembly STEP](../hardware/short_so100/shoulder_mounts.step) shows both replacements at 45° lift with simplified metal pivots and orange 10 mm diameter spring body envelopes. It omits the rest of the arm. Print the individual STLs only.

| One PETG print each | Replaces | Supplied X × Y × Z, mm |
| --- | --- | ---: |
| [Rotation pitch with spring uprights](../hardware/short_so100/print/rotation_pitch_spring.stl) | Rotation_Pitch_08i, the rotating shoulder housing | 145.1 × 75.2 × 84 |
| [Upper arm with spring bosses](../hardware/short_so100/print/upper_arm_spring.stl) | SO_ARM100_08k_116_Square, the 116 mm upper link | 54.65 × 140.92 × 84 |

Both STLs are single watertight solids. Keep 100% scale. The parts lie on their sides with the insert holes vertical. Start with five perimeters, 0.2 mm layers, local solid infill at bosses and brace roots, and a brim. Check the slicer for support under the elevated fork, opposite bosses and housing. Keep supports removable from the servo pockets, horn bores and blind insert holes. The upper arm starts on a small circular face and needs support. Confirm layer adhesion and fit on the bench before loading. These are starting settings, not strength ratings.

### Spring order specification

Request **two matched, preloaded helical extension springs in music wire, with closed full loops in the same plane**. Each spring runs outside one side of the arm. The pair rotates with J1. Anchoring to the table would change spring length during yaw.

| Per spring | Prototype target |
| --- | --- |
| Force at installed pin centers | 4.6 N at 72 mm and 8.7 N at 96 mm |
| Rate | 0.17 N/mm over the 24 mm working stroke |
| Example unloaded length and initial tension | 60 mm between 6 mm gauge-pin centers and 2.55 N initial tension |
| Coil outside diameter | Prefer 8–9 mm, maximum modeled envelope 10 mm |
| Ends | Parallel loop axes, 6.4–7.5 mm clear opening over 6 mm bush, fit within 2 mm axial gap |
| End clearance | Keep full coil body at least 10 mm from either pin center. Check the loop transition around the retaining washers. |

These are **procurement targets**, with no verified off-the-shelf part number. Specify the forces using the installed pin geometry because catalog length conventions vary. The 45 mm zero-force intercept in the mathematical model is not the unloaded spring length. Confirm rated extension, force, cycle life and overtravel with the supplier before ordering. [Lee Spring load and initial tension reference](https://www.leespring.com/sites/default/files/2021-02/extension-springs-lee-spring-us.pdf)

### Hardware for all four pivots

| Qty | Hardware | Purpose |
| ---: | --- | --- |
| 4 | M4 × 8.1 mm heat-set inserts, 6.3 mm outer diameter | For 5.7 mm diameter, 10.5 mm deep blind pilots. [CNC Kitchen dimensional guide](https://cnckitchen.com/s/CNCKitchen_Heat-Set-Insert-Dimensions-and-Design-Guidelines.pdf) |
| 4 | M4 × 16 mm socket-head machine screws | Nominal 8 mm thread engagement with the stack below |
| 4 | Metal spacer, 5 mm long, 10 mm OD, M4 clearance bore | Spaces the loop away from the plastic |
| 4 | Smooth metal bushing, 2 mm long, 6 mm OD, M4 clearance bore | Bearing for spring eye |
| 4 | Retaining washer, 10 mm OD, 1 mm thick, M4 clearance | Retains loop without clamping it |

From each outside boss face, fit the **5 mm spacer → 2 mm bushing inside the spring loop → 1 mm washer → screw head**. The screw should clamp the metal stack. The loop must pivot freely on the bushing. Measure actual hardware, check thread engagement and rule out bottoming. The boss face is 42 mm from the arm center plane, so the bushing midpoint is 48 mm out. Use a secure retention method compatible with the inserts and plastic.

![Shoulder spring side and top views](short_so100_springs.svg)

### Eye locations

Measure from the J2 shaft center. Use the same lateral coordinate for both ends of each spring, 48 mm left or right of the arm center plane.

| Eye | Coordinate frame | Center location |
| --- | --- | --- |
| Rear, fixed relative to J2 | Rotating J1 housing, level with the table as reference | 50 mm back toward the base and 35 mm above J2 |
| Moving | Upper arm, measured along the J2 to wrist-pitch axis line | 60 mm along that line and 15 mm perpendicular above it when horizontal |

The moving offsets rotate with the arm. At 45° shoulder lift, the moving eye is 31.8 mm forward and 53.0 mm above J2. Check for 83.8 mm between the eyes on each side. The new bosses locate the pins at these coordinates.

### Spring targets and assembly sequence

1. With servos removed, check all four pilot bores and fit the heat-set inserts flush and square. Let the plastic cool. Transfer the original motors and hardware, keeping the original active and passive horn arrangement. Check each pin stack without load.
2. Dry-fit without springs. Support the arm, disconnect power and check pan, pitch, wrist and wiring through the intended motion with two strings standing in for spring centerlines. Allow for the actual coil diameter and end fittings. The 295 mm typing poses span roughly 28–60° of J2 lift.
3. Measure both springs with a force gauge at the two installed spans. Check that the two sides match before applying preload.
4. Restrain the loaded arm near 60° where the span is shortest. Fit both springs with captive ends and appropriate spring installation tools. Both are already under tension here. Keep the arm supported while checking retention, equal preload and motion. Remove both springs before removing the hand. Recheck the span before any homing, parking or wider sweep outside the tested range.
5. Compare loaded servo current, temperature, bracket movement and spring clearance during slow single taps before longer tests. Stop if a mount moves, either spring goes slack or the arm rises or drops unexpectedly.

### CAD clearance checks

The [CAD generator](../hardware/short_so100/spring_mounts.py) checked separate joint sweeps around the default extension-spring typing poses. Pan covered −6° to +6° in 2° steps, lift 26° to 62° in 2° steps and pitch −100° to −55° in 3° steps. Minimum sampled gaps were 1.8 mm to the shoulder clip, 3.2 mm to the fixed base assembly and 15.6 mm between the rear supports and upper arm. The straight 10 mm diameter spring body envelopes cleared the rear housing by 2.01 mm and upper arm by 2.24 mm. This excludes the end loops, washer and screw access, wire routing and actual spring bow. Check them manually. The sweep does not certify the full mechanical travel or the 192 mm setup.

### Simulation of the two springs

The `--extensions` mode loads both replacement STLs in place of the stock meshes and applies two straight tension-only MuJoCo tendons between the eye coordinates. Each follows F = max(0, 0.17 × (L − 45)) N for L in mm. Their changing moment arms provide approximately 0.45–0.67 N·m total lift torque across the typing range. The model includes 50 g on the pan carrier and 30 g on the upper link as estimated allowances for the added hardware. It omits bracket flex, spring and hook collision geometry, fatigue and attachment strength. The orange lines show the force paths.

At 295 mm the [11 single taps](../results/short_so100/extensions.json) and [121 ordered transitions](../results/short_so100/extensions_pairs.json) passed without saturation. The measured simulated spans were 71.82–95.93 mm, with 4.56–8.66 N per spring. Peak shoulder torque was 0.155 N·m. The [0.5 ms repeat](../results/short_so100/extensions_fine.json) also passed the full string. These results use the 295 mm motion settings only. Do not combine the extension pair with the ideal joint spring.

## Run from the repository root

Use the existing MuJoCo environment and pinned Amazing Hand worktree. The processed arm meshes are included. With no sequence flag the probe tests each key independently. The first command intentionally demonstrates a failure and exits with status 1.

```sh
.venv/bin/python sim/probe_short_so100.py
.venv/bin/python sim/probe_short_so100.py --distance-mm 192 --lift-mm 10 --press-mm -1 --speed-mm-s 22
.venv/bin/python sim/probe_short_so100.py --extensions --pairs
.venv/bin/mjpython sim/probe_short_so100.py --extensions --sequence '0123456789.' --view
.venv/bin/python sim/probe_short_so100.py --spring 0.38 --pairs
.venv/bin/mjpython sim/probe_short_so100.py --distance-mm 192 --lift-mm 10 --press-mm -1 --speed-mm-s 22 --sequence '0123456789.' --view
.venv/bin/mjpython sim/probe_short_so100.py --spring 0.38 --sequence '0123456789.' --view
```

Use `--timestep 0.0005` to repeat at finer resolution. Replace `--sequence` and its argument with `--pairs` for a continuous 122-press string covering every ordered pair including repeats. A pass requires the exact switch down/up sequence, all keys released, no reported obstacles, no other key-contact geometry and no saturated actuator steps during settling or typing.

## Model and validation limits

The [probe](../sim/probe_short_so100.py) uses the [SO100 follower STEP](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO100/Follower_Specific/SO_5DOF_ARM100_Assembly.step) for mesh geometry, with 116.00 mm from shoulder to wrist pitch, 61.10 mm from pitch to roll face and a 9.8 mm wrist datum offset. The [SO100 URDF](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO100/so100.urdf) supplies approximate retained link masses and inertia estimates. The simulated hand weighs 249 g and the adapter is estimated at 6 g. The four actuators use the project's 0.49 N·m C001 limit. The simulation limits for pan, lift, pitch and roll are respectively ±45°, −10° to 115°, −143° to 20° and ±90° in the new frames. These are provisional.

MuJoCo checks shell and moving-link contact with the desk and keypad, plus selected nonadjacent arm and hand contacts using convex hulls. The base is fixed. Adjacent joint meshes are excluded because their hulls span the servo pockets. A separate STEP intersection check passed 44 raised and pressed endpoint poses across the 192 mm and 295 mm placements using stock housings. It checks upper arm against shoulder housings and the relocated wrist fork and roll motor against upper arm plastic. It excludes the known horn fit issue, wires, fasteners and continuous swept volume.

Before powered testing, dry-fit the fork and Pollen adapter, check both pivot sides and manually sweep the extreme poses. Weigh the assembled hand and measure the actual joint limits and loaded torque. The unassisted setup has little allowance for cables, friction, print tolerances or mass errors. Test the far row and the tightly folded `0` position first with support. The integrated mounts still require physical inspection, load testing and spring force measurements.

### Regenerate the meshes and check adjacent parts

With CadQuery 2.6.1, Trimesh 5.2.4 and NumPy installed, run the following from the repository root. The exporter checks the STEP checksum because it uses the pinned solid order.

```sh
curl -fL https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/141aea7bcac2744d92998e30268c413202a56f96/STEP/SO100/Follower_Specific/SO_5DOF_ARM100_Assembly.step -o /tmp/so100.step
python hardware/short_so100/export.py /tmp/so100.step
python hardware/short_so100/spring_mounts.py /tmp/so100.step
python hardware/short_so100/check_joints.py /tmp/so100.step results/short_so100/near.json results/short_so100/assisted.json
```

The [mesh archive](../hardware/short_so100/meshes.npz) contains triangulated and repositioned parts from TheRobotStudio SO-ARM100 ([Apache 2.0](../hardware/short_so100/LICENSE-SO100)) and the Pollen Robotics Amazing Hand SO-ARM interface ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)). The lower link and gripper are omitted. The archive is for simulation only. The two printable replacements and the shoulder STEP adapt TheRobotStudio’s follower geometry under the same Apache 2.0 license. The STL exporter stitches small tessellation seams and checks the reloaded volumes.
