# STS3215 XYZ typing arm

This variant adds a **±5 mm working X trim** between the existing Y carriage and Z tower. Y indexes the four numpad rows over 57.15 mm, and Z raises the hand by 24 mm before homing and repositioning. The wrist adapter and the open-loop typing poses carry over from the Y/Z arm. These three axes translate the hand while keeping its palm angle fixed.

[Combined arm, hand, and keypad (GLB)](combined_arm_and_hand.glb) · [Editable arm assembly (STEP)](arm_assembly.step) · [CAD generator](build_arm.py) · [MuJoCo model](../../sim/arm_yz.py)

![XYZ arm in MuJoCo with the hand raised](preview.png)

The added slide stack lowers the fixed chassis by 24 mm relative to the hand's typing pose. The matching 24 mm keypad riser keeps the arm base and the supported keypad at their intended height on a common bench. The CAD display meshes use millimetres and the MuJoCo loader scales them to metres. The GLB shows the arm homed and raised.

## Print list

### TPU

| File | Copies | Material |
| --- | ---: | --- |
| [typing_shell.stl](../typing_finger/typing_shell.stl) | 1 for the ring finger first, 1 optional for the middle finger | Filaflex 82A TPU, matching Pollen's flexible shell recommendation |

The tip is part of the shell. The current XYZ typing routine uses the ring finger, so one copy is enough to start. [Pollen assembly guide](https://raw.githubusercontent.com/pollen-robotics/AmazingHand/main/docs/AmazingHand_Assembly.pdf#page=2)

### PETG

Use standard PETG for the rigid parts of the first XYZ arm build, including the prototype racks and pinions. Check gear fit and backlash before printing spares. Reuse any matching parts from an existing Y/Z arm. [Prusa PETG guide](https://help.prusa3d.com/article/petg_2059)

| Files | Copies for a fresh arm |
| --- | ---: |
| [xyz_base.stl](print/xyz_base.stl), [xyz_y_carriage.stl](print/xyz_y_carriage.stl) | 1 each |
| [x_rail_bed.stl](print/x_rail_bed.stl), [x_carriage.stl](print/x_carriage.stl), [x_rack.stl](print/x_rack.stl) | 1 each |
| [x_stop.stl](print/x_stop.stl) | 2, turn the second one 180° during assembly |
| [keypad_riser.stl](print/keypad_riser.stl) | 1 |
| [z_tower.stl](../arm_yz/print/z_tower.stl), [forearm.stl](../arm_yz/print/forearm.stl), [wrist_adapter.stl](../arm_yz/print/wrist_adapter.stl) | 1 each |
| [y_rack.stl](../arm_yz/print/y_rack.stl), [z_rack.stl](../arm_yz/print/z_rack.stl) | 1 each |
| [servo_cradle.stl](../arm_yz/print/servo_cradle.stl), [pinion.stl](../arm_yz/print/pinion.stl) | 3 each |

A fresh arm uses **19 PETG pieces**. For the first fit check with an existing Amazing Hand, print the TPU ring-finger shell, one servo cradle, and the wrist adapter.

## Assembly

1. Fit the replacement base and Y carriage. Install the X rail bed at the four former Y-to-tower mounting locations. Use one 80 mm MGN12H guide and block for X. The rail seat uses three M3 holes at 25 mm pitch, centered across the rail. Check the purchased rail's hole locations before printing the bed. [HIWIN guide dimensions](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=91)
2. Slide the block aside to fasten the rail's center screw. Mount the X carriage to the block, then fit both removable end stops. The printed stops contact the nominal block at about ±6.55 mm. Set the control envelope to ±5 mm and check the actual stop gap by hand.
3. Bolt the existing Z tower to the X carriage. Install the new 7.4 V STS3215-C001 in a stock cradle and put the stock 20-tooth pinion on its metal horn. Align the X rack on the carriage and check mesh at both ends of travel. The gear uses module 1.25 and a 12.5 mm pitch radius, as on Y and Z. [Feetech C001 drawing](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf)
4. Retain the Z counterbalance, provide cable slack across all three axes, and verify the raised reference before homing. Centre X with the hand raised. The servo and rail models in the STEP are fit envelopes. Check printed fit, backlash, button clearance, and bidirectional settling on a bench before using the complete hand.

The base footprint remains 216 × 110 mm. Inspect slicer supports under the X motor shelf. The three arm servos need a 7.4 V supply sized for their concurrent load. The hand remains on its 6 V rail. [Feetech C001 electrical specifications](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf)

## MuJoCo

From the repository root with the pinned Amazing Hand worktree and the MuJoCo environment set up:

```sh
.venv/bin/python sim/arm_yz.py --xyz --pairs
.venv/bin/python sim/arm_yz.py --xyz --mount-x-mm 5 --x-mm -5 --sequence '0123456789.'
.venv/bin/mjpython sim/arm_yz.py --xyz --view --sequence '90.12'  # macOS
```

`--xyz` adds a slide body between Y and Z and loads the XYZ arm meshes. It leaves the original Y/Z scene available. The X-axis command rate is capped at 20 mm/s. X adjustment is allowed only with the hand raised and all keys up. `--mount-x-mm` simulates a lateral assembly error. `--x-mm` supplies a known correction for testing. This prototype does not infer that correction from keystrokes.

The [switch-only lateral calibration](../../results/m5/xyz-calibration/README.md) estimates one X correction from five tap outcomes. The [yaw calibration experiment](../../results/m5/xyz-yaw-calibration/README.md) uses switch outcomes to select key-specific X/Y corrections in the same XYZ scene.

For physical bring-up and blind remount testing, follow the [hardware validation plan](../../doc/xyz_hardware_validation.md).

The arm's printed chassis and gears are visual meshes in MuJoCo. The drive uses the pinion ratio and idealized position actuators. Finger and keycap contacts drive the simulated switch events. The CAD overlap check samples left, center, and right X positions at the four Y detents and both Z heights. The physical drive still needs fit and backlash testing.

### Verified cases

At the nominal mount, MuJoCo passed all 11 singles, all 121 ordered pairs, and the two mixed-row strings. Across the 11 singles and two strings used for the offset comparison:

| Injected X offset | X locked at zero | Known X correction |
| --- | ---: | ---: |
| +5 mm | 7/13 | 13/13 at −5 mm |
| −5 mm | 13/13 | 13/13 at +5 mm |

At +5 mm without correction, the scripted taps missed `3`, `6`, `9`, and `.`. The locked-axis check passed at −5 mm, showing that the nominal tap paths tolerate more error in that direction.

## Rebuild

In the CadQuery 2.6.1 and Trimesh 5.2.4 environment:

```sh
python hardware/arm_xyz/build_arm.py --pollen ../AmazingHand-enhanced-demo --verify-travel
```

This variant reuses the Pollen Robotics Amazing Hand wrist geometry under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). See the [Y/Z build guide](../arm_yz/README.md) for the original arm and wrist attribution.
