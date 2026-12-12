# Compact STS3215-C001 rotary arm

The prototype mounts the existing Pollen Amazing Hand on a three-axis arm with base yaw, shoulder pitch, and elbow pitch. The shoulder-to-elbow spacing is **100 mm**, and the elbow-to-wrist spacing is **50 mm**. A fixed wedge and the existing SO-ARM wrist mating geometry are integrated into the forearm. The adjusted ring-finger shell and the existing hand servos carry over.

[Assembly STEP](arm_assembly.step) · [Arm, hand, and numpad preview](combined_arm_and_hand.glb) · [CAD source](build_arm.py) · [Working joint poses](typing_poses.json) · [MuJoCo results](../../doc/rotary_arm_simulation.md)

For a removable table-edge mount with the yaw servo below the tabletop, use the [inverted rotary arm variant](../arm_3r_inverted/README.md).

## Status

The five new STLs are watertight. The rigid assembly cleared 62 sampled CAD poses, and the simplified MuJoCo arm with shoulder counterbalance passed 134 trials on the aligned keypad. The physical build is awaiting fit, spring-force, and loaded motion checks. The joint table provides relative CAD and simulation targets. Bench zeroing, motion limits, and hardware control still need to be implemented for this arm.

## Print list

| Material | File | Copies |
| --- | --- | ---: |
| TPU | [Adjusted ring-finger typing shell](../typing_finger/typing_shell.stl), optional for the rotary arm | 1 if used |
| PETG | [Base plate](print/base_plate.stl) | 1 |
| PETG | [Overhead stand](print/overhead_stand.stl) | 1 |
| PETG | [Yaw carriage](print/yaw_carriage.stl) | 1 |
| PETG | [Upper link](print/upper_link.stl) | 1 |
| PETG | [Forearm with integrated wrist mount](print/forearm_with_wrist_mount.stl) | 1 |
| PETG | [Existing C001 servo cradle](../arm_yz/print/servo_cradle.stl) | 3 |

Start with one cradle and the forearm to check the two vendor interfaces. Preview supports under the stand's overhead shelf, the yaw carriage, and the offset arms of the upper link and forearm. Preserve the horn seating faces when removing supports. The largest part spans about 208 mm in its supplied STL orientation, before brim allowance.

## Hardware and assembly

1. Bolt the stand to the base plate with four M4 through-bolts, washers, and locknuts. Secure the base plate to a rigid board with the four outer 6.6 mm holes. The stand reaches over the shoulder so the arm can fold downward toward the near keys.
2. Fit three **7.4 V STS3215-C001** servos in the stock cradles. Fasten each cradle with four M3 through-bolts and secure the servo bodies with thin retaining straps through the cradle slots. Check axial retention and plug access with the installed servos. The yaw output faces down. The shoulder and elbow outputs face opposite sides. Each printed link bolts to the stock metal 25T face horn on its four-hole Ø14 mm pattern. Install the horn center screw first and check that the four link screws engage the horn without protruding into the case. The pitch joints are single-sided and use the servo's output support. [Feetech case and horn drawings](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf#page=6)
3. Fit the shoulder extension spring on the outside of the carriage. Use an M4 eye or small clevis on the fixed lug, and an M4 eye with a heat-set insert in the moving lug's Ø5.2 mm pilot. Match the insert maker's pilot size before installation. The design eye centers are in the same plane, 64 mm to the side of the shoulder axis. Select an extension spring about **9 mm OD or smaller** that gives roughly **7 N at 50 mm eye-to-eye** and **15 N at 67 mm**. That corresponds to about 0.46 N/mm across the working span. Measure the spring force at both lengths before connecting the hand. Support the arm while installing or removing the preloaded spring.
4. Mount the existing right hand with its stock wrist fasteners and adjust the cable loops through the complete working motion by hand. Keep the 7.4 V arm rail and 6 V hand rail as specified for the existing setup. The STEP sits in the raised-over-`5` pose. Use [the joint table](typing_poses.json) as relative joint angles and establish the actual servo zero offsets from the assembled arm.
5. Place the center of the `5` keycap **36.5 mm right, 215 mm forward, and 110 mm below** the shoulder axis. The design has the keycap top 30 mm above the bench, so shim the real keypad to this datum if needed. Verify the raised position with the keypad removed before a powered clearance sweep. Check each key approach at low speed before commanding a full string.

The extension spring approximates the ideal shoulder torsion spring used in MuJoCo. Confirm that the assembled hand stays clear when drive torque is removed, and measure loaded motion and temperature before repeated typing. Cradle fit, installed fastener and wiring clearances, printed stiffness, and spring life require a bench check.

The integrated forearm adapts Pollen Robotics' SO-ARM interface. The combined preview uses the pinned Amazing Hand mechanical meshes at commit `eb78a9d` with the project's typing-shell modification. [Amazing Hand source](https://github.com/pollen-robotics/AmazingHand/tree/eb78a9d), [mechanical design license, CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)

## Run in MuJoCo

From the repository root, with the pinned Amazing Hand worktree and MuJoCo environment ready:

```sh
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --counterbalance --sequence '0123456789.'
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --counterbalance --pairs
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --cad --counterbalance --pairs
.venv/bin/mjpython sim/probe_rotary_arm.py --geometry compact --counterbalance --view --sequence '90.12'
```

Use `--sequence` for a custom string of digits and periods. With the default sequences, `--pairs` adds all 121 ordered pairs. The viewer command above is for macOS. The probe reports startup and per-sequence switch events, peak joint torque, and contacts as JSON. A failed startup or typing trial produces a nonzero exit status.

The `--cad` option imports the prototype meshes and requires Trimesh 5.2.4. In this scene, the neural policy chooses arm press depth, scripted inverse kinematics drives the arm joints, and the hand servos hold a preset finger pose. [RL checkpoint, evaluation, and usage](../../results/m6/rotary-arm/README.md)

Add `--stock-shell` to use the original Pollen finger shells with the stock fingertip reference. The arm and wrist mount use the same print files. [Stock-shell simulation checks](../../doc/rotary_arm_simulation.md#original-pollen-fingertip)

## Rebuild the CAD

From the repository root, with the pinned Amazing Hand worktree available, use Python with CadQuery 2.6.1 and Trimesh 5.2.4 for the CAD generator. Use the MuJoCo environment with Trimesh installed for the combined preview.

```sh
.venv/bin/python hardware/arm_3r/export_sim_reference.py
python hardware/arm_3r/build_arm.py --verify-travel --arm-preview /tmp/arm_3r.glb
.venv/bin/python hardware/arm_3r/export_sim_reference.py --arm-preview /tmp/arm_3r.glb
```

The rigid CAD check passed at 62 samples covering key presses, raised transit, and intermediate poses. It uses the printed parts, servo and spring envelopes, stock wrist reference, desk, and modeled keypad case. The MuJoCo probe uses the same joint spacings and wrist orientation with simplified arm geometry. The GLB adds the hand and keypad for visual inspection.
