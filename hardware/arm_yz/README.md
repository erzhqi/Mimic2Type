# STS3215 Y/Z typing arm

This prototype carries the Amazing Hand Enhanced over a fixed numpad. A horizontal Y axis selects a row and a vertical Z axis raises the hand before homing and row changes. The palm keeps the orientation of the tested typing-shell mount. The ring finger taps the three columns with the same three poses used by the sliding-keypad experiment.

[Combined arm, hand, and numpad preview (GLB)](combined_arm_and_hand.glb) · [Editable arm assembly (STEP)](arm_assembly.step) · [CAD generator](build_arm.py)

![MuJoCo view of the assembled arm and hand in the raised home position](preview.png)

The GLB shows the raised, homed assembly. The STEP contains the arm, reference envelopes for two servos and both guides, and the stock right wrist interface. Use the individual millimetre STL files below for fabrication.

MuJoCo uses [the arm Python model](../../sim/arm_yz.py), the three [CAD display meshes](meshes/), the pinned Pollen hand MJCF, and the [typing-shell assets](../typing_finger/README.md). The GLB can be opened as an assembled reference.

## Print list

| Part | Copies |
| --- | ---: |
| [Base](print/base.stl) | 1 |
| [Y carriage](print/y_carriage.stl) | 1 |
| [Z tower](print/z_tower.stl) | 1 |
| [Forearm](print/forearm.stl) | 1 |
| [Wrist adapter](print/wrist_adapter.stl) | 1 |
| [Y rack](print/y_rack.stl) | 1 |
| [Z rack](print/z_rack.stl) | 1 |
| [Servo cradle](print/servo_cradle.stl) | 2 |
| [Pinion](print/pinion.stl) | 2 |
| [Typing shell](../typing_finger/typing_shell.stl) | 2 for the hand as modeled |

The base is 216 × 110 mm. Check the slicer's usable bed area and brim clearance. Preview supports around the tower reliefs and forearm bridge. Print the wrist adapter and one cradle first to check the two vendor interfaces. Use the assembly STEP to identify the mating faces and the rack/pinion center distances.

## Purchased parts and assembly

- Two **7.4 V Feetech STS3215-C001** servos and their metal 25T round horns. The pinions bolt to the four M3 holes on the 14 mm horn bolt circle. Fit the horn's centre screw before fastening the pinion. Each cradle fits a 45.23 × 24.73 mm case envelope. Use retaining straps across the rear and check the connector exit and axial retention before energizing. [Feetech C001 drawing and horn dimensions](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf)
- One 150 mm and one 100 mm **MGN12H** guide assembly, with one carriage block each. The model uses 25 mm rail-hole pitch and a 20 × 20 mm M3 block pattern. Check the end offsets on the purchased rails. Use M3 fasteners for the rails, blocks, racks, and cradles. Choose lengths that respect the guide block's thread depth. Use M4 hardware for the tower and bench base. [HIWIN guideway drawing](https://hiwin.com/wp-content/uploads/2026/08/HIWIN-Linear-Guideway-Catalog-1.pdf#page=91)
- Fasten the wrist adapter to the forearm using its four-hole M3 pattern. Keep the mounting reliefs on the hand side and use the original wrist fastener pattern. Check screw length in the stock wrist before assembly.
- Fit a Z counterbalance and physical travel stops. The tower and forearm have 4.4 mm anchor holes. Set the spring or counterweight against the measured moving mass, then check that the hand remains clear of the keypad when drive torque is removed. Provide a separate 7.4 V arm supply and keep the hand on its 6 V supply.

The axes use printed racks and pinions, module 1.25 with 20 teeth and a 12.5 mm pitch radius. The Y axis has four targets at −19.05, 0, +19.05, and +38.10 mm. The Z axis uses a 24 mm lift. Set the keypad position and high point on the real assembly before setting the lower stop or enabling a tap.

## MuJoCo

From the project root with the pinned Amazing Hand worktree and MuJoCo environment set up:

```sh
.venv/bin/python sim/arm_yz.py --sequence '0123456789.'
.venv/bin/python sim/arm_yz.py --pairs
.venv/bin/mjpython sim/arm_yz.py --view --sequence '90.12'  # macOS viewer
```

The simulator attaches the existing articulated hand to nested Y and Z slide bodies. The arm loads the fixed, Y-moving, and Z-moving geometry from the CAD exports. The slide actuators use the pinion ratio, a provisional ±0.25 N·m torque cap, and 40 mm/s Y and 25 mm/s Z command limits. The Z model includes ideal counterbalance. Switches are simulated on the fixed keypad. The rack teeth and chassis meshes are visual. The model does not predict gear backlash, printed-part deflection, power loss, or thermal limits.

The prototype starts in the raised position, homes the fingers, and then runs **index row → settle → lower → tap and release → lift**. Raised startup position on hardware needs an independent height check before finger homing. The arm probe uses scripted taps. The [trained 11-key neural retry](../../results/m5/arm-yz/README.md) runs in the same arm scene and corrects nominal taps that produced no switch event.

At a 1.0 ms physics step, raised homing produced zero switch events. All 11 single keys, all 121 ordered pairs, and both mixed-row strings passed with exact down/up events. At 0.5 ms, all 11 singles and both strings passed with clean homing. Typing `0123456789.` took about 71 simulated seconds with the conservative move and settle settings.

## Rebuild

Install CadQuery 2.6.1 and Trimesh 5.2.4 in a CAD environment, then run:

```sh
python hardware/arm_yz/build_arm.py --pollen ../AmazingHand-enhanced-demo --verify-travel
```

`--verify-travel` checks rigid CAD overlap at four row positions and two lift heights. The two overlapping guide/slider reference envelopes are excluded from the check. It also positions the pinions at their corresponding gear angles. Physical fit, wear, stiffness, and bidirectional positioning repeatability still need bench measurements.

The wrist interface and adapter geometry derive from Pollen Robotics' Amazing Hand mechanical design under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The assembly uses the stock SO-ARM mating geometry from [Pollen's pinned worktree](https://github.com/pollen-robotics/AmazingHand/tree/eb78a9dfa67b1cbba288a021eb21d2b939508b18). The companion GLB includes the stock hand with the Mimic2Type typing shells.
