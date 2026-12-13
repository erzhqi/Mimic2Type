# Mimic2Type

A hobby project to make the Amazing Hand type short sequences using all ten digits and the period key on a physical numpad.

See the [project plan](doc/mimic2type_plan.md) for hardware milestones, the MuJoCo model, and the motion replay experiment.

See the [typing-shell prototype](hardware/typing_finger/README.md) for the printable distal shell, the installation sequence, and the MuJoCo results.

The [Y/Z arm build guide](hardware/arm_yz/README.md) links the individual print STLs, the [editable STEP assembly](hardware/arm_yz/arm_assembly.step), and the [combined arm, hand, and keypad GLB](hardware/arm_yz/combined_arm_and_hand.glb). The [MuJoCo model](sim/arm_yz.py) loads the arm's [CAD display meshes](hardware/arm_yz/meshes/) with the articulated hand and its typing shells.

The [XYZ upgrade](hardware/arm_xyz/README.md) adds a short sideways slide to correct mounting offsets. Its print files, combined CAD, and MuJoCo commands are listed in the build guide.

The [compact rotary arm prototype](hardware/arm_3r/README.md) includes printable parts, an assembly STEP, and an arm-and-hand preview. Its [MuJoCo trials](doc/rotary_arm_simulation.md) cover the full numpad and compare the torque needed with and without shoulder counterbalance.

The [inverted rotary arm prototype](hardware/arm_3r_inverted/README.md) puts the yaw drive below a 20 mm tabletop and mounts with two C-clamps. The largest of its four PETG prints occupies 164.76 × 164.76 mm on a 180 mm bed in the supplied orientation. The clamps grip the servo base directly.

The [shortened SO-ARM100 follower](doc/short_so100.md) reuses the upper-arm servo for wrist pitch and mounts the stock hand on wrist roll. MuJoCo passed all 121 key transitions at close range and at 295 mm with [two integrated spring mounts](doc/short_so100.md#integrated-spring-mounts).

The [rotary arm RL experiment](results/m6/rotary-arm/README.md) trains press depth from switch feedback in the CAD-backed MuJoCo scene.

The [hardware validation plan](doc/xyz_hardware_validation.md) covers mechanical fit, safe homing, the 11-key baseline, and blind remount tests for switch-only calibration.

The [trained 11-key MuJoCo policy](results/m5/arm-yz/README.md) includes the checkpoint, run commands, and comparison with scripted typing.

See the [capture guide](capture/README.md) to record labeled human taps with a webcam and USB numpad.
