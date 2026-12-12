# Inverted clamp-mounted rotary arm

This prototype puts the yaw servo below the tabletop with its output facing up. A turntable bearing supports the rotating carriage, and an offset riser carries the shoulder beside the folding arm. Two metal C-clamps press directly on the two tabs of the servo base at the edge of a **20 mm tabletop**. The tabletop spans the gap between the tabs. The forearm and palm-down right-hand mount carry over from the compact rotary arm. The joint spacings remain **100 mm shoulder-to-elbow** and **50 mm elbow-to-wrist**.

[STEP assembly](arm_assembly.step) · [Arm, hand, clamps, and keypad preview](combined_arm_and_hand.glb) · [CAD generator](build_arm.py) · [Stock-fingertip working poses](typing_poses.json)

## Print list

**Four PETG pieces from scratch, or three if you already have the compact forearm.** The earlier split design used nine pieces. The fixed base incorporates both clamp tabs, the tray and the yaw sleeve. The shorter tray supports and integrated tabs reduced the base solid volume from 218.5 to 114.8 cm³. The carriage incorporates the rotor, riser and shoulder sleeve. The upper link includes the elbow sleeve. This removes eight M5 and twelve M3 mounting bolt sets. Keep the bearing and horn fasteners, servo retaining straps and spring hardware.

| Print one of each | Supplied orientation, X × Y × Z (mm) |
| --- | --- |
| [Clamp base](print/clamp_base.stl) | 136 × 60.5 × 141 |
| [Yaw carriage](print/yaw_carriage.stl) | 164.76 × 164.76 × 128.5 |
| [Upper link with elbow sleeve](print/upper_link.stl) | 60 × 136 × 86 |
| [Compact forearm with wrist mount](../arm_3r/print/forearm_with_wrist_mount.stl) | 41 × 75.2 × 45.2 |

**Replace the base and carriage together** if upgrading from the 177.54 mm footprint. The bearing and upward-facing servo sit 10 mm higher, the mast is 10 mm shorter, and the rotor plate spans 77 mm. Mixing versions would shift the shoulder height by 10 mm. Reuse the upper link, forearm, servo hardware, bearing, spring and clamps.

Use the stock Pollen fingers. Skip separate cradles. If you already have the compact upper link and its bolt-on cradle, reuse that pair in place of the integrated upper link. Both share the same elbow position.

The four solids total about 356 cm³, down from 527 cm³ including the forearm. Filament consumption and print time depend on supports, walls and infill. Start with the upper link to test servo fit and strap access. The nominal sleeve opening is 46.25 × 25.65 mm. A damaged sleeve now requires reprinting its carrier.

**180 mm printer setup.** Print each part separately at 100% scale. The base stands on the rear edges of its two tabs. The 177 mm long carriage lies on the outside of its mast. Center it and keep the supplied 41.26° rotation. Its footprint leaves 7.62 mm per side on a usable 180 × 180 mm bed. A 5 mm brim around that footprint would leave 2.62 mm per side. Check actual supports, brim, purge line and excluded zones in your slicer. Scaling changes the servo and bearing fits.

Inspect supports under the tray, servo pockets and rotor in the slicer. Check that supports can be removed from the strap slots, bearing seats and horn coupling. Keep the bearing faces flat.

## Setup and assembly

1. Dry-fit the **3-inch Triangle 3C** bearing. The model uses a 65.10 mm square mounting pattern, an 8 mm installed stack and a 25 mm coupler through the center. Measure the actual stack, bore and screw clearances. Adjust the CAD or shim a thinner bearing uniformly before connecting the yaw horn. [Triangle 3C dimensions](https://www.triangleoshkosh.com/lazy-susan-turntable-bearing-3c)
2. Leave the arm, servos and clamps off. Fasten the upper bearing plate to the carriage first. Turn the lower plate 22.5° clockwise relative to the carriage as viewed from above. Seat the lower plate square on the base. The mast should swing away from the table. Three lower fasteners are accessible past the rotor edges. Reach the fourth through the notch beside the mast using a short driver up to 7 mm in diameter. Secure the lower plate and return the carriage to center. Check free movement and fastener clearance. This angle is for assembly only.
3. Install the metal horn and center screw on the yaw STS3215-C001. Slide the servo up through the base from below. Secure the horn to the rotor with four M3 screws and check thread engagement and axial clearance. Insert each pitch servo from the output side before installing its driven link. Secure all three cases with thin retaining straps using the sleeve slots. Check for axial slip and connector access. [Feetech horn and case drawings](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf#page=6)
4. Clamp the base to a clear 20 mm edge with two padded metal C-clamps. Center each 20 mm diameter jaw on a tab, 12 mm from the outside edge and 11 mm from the rear edge. The centers are 112 mm apart and 16 mm inboard of the table edge. The modeled throat is 40 mm and the clamped stack is 30 mm before pads. Check clamp body dimensions against the STEP before reusing a deeper clamp. A longer throat can put its frame closer to the rotor. The yaw axis sits 72 mm outside the edge. Verify underside and clamp-body clearance. Fit the links, spring and hand. Index the horns using the raised-over-`5` pose and verify command directions. [Spring and pitch-joint setup](../arm_3r/README.md#hardware-and-assembly)
5. Set the center of the `5` keycap **143 mm inboard of the table edge**, **36.5 mm to the right of the yaw axis**, and **30 mm above the tabletop**. The shoulder sits 140 mm above the tabletop. With the keypad removed, check the working angles and the cable loop before a powered sweep. Keep the yaw drive inside the tested working range and set the actual servo zero offsets on the bench.

The STEP includes envelopes for the table, clamps, bearing plates, servos, and shoulder spring. Real clamp fit, tab and riser stiffness, bearing play, cable clearance, and loaded servo behavior still need bench checks. The wrist geometry and hand meshes reuse Pollen Robotics' mechanical design. [Amazing Hand source](https://github.com/pollen-robotics/AmazingHand/tree/eb78a9d) · [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)

All four STLs are single watertight solids. The generator checks idealized servo insertion, strap windows and bearing driver clearance. The rigid assembly passed clearance checks at 124 sampled typing and transit poses with the stock and adapted fingertip trajectories. The minimum sampled gap between the yaw carriage and the modeled clamps was 14.25 mm on the left. The upper link cleared the rotor by at least 5.33 mm and the nominal bearing screw heads (7 mm diameter, 3.5 mm projection) by 5.24 mm. Measure the installed hardware including washers and check full elbow travel by hand. The smaller clamp spacing still needs a loaded slip and twisting check.

With the stock fingertip, the CAD-backed MuJoCo scene passed all **134 trials at 1 ms**, including all 121 ordered key pairs, and all 13 default trials at 0.5 ms. Only the stock ring-finger shell contacted keycaps. There were no table, clamp, or keypad-case contacts and no servo torque saturation. The adapted fingertip also passed the full `0123456789.` sequence at 1 ms. The model uses an estimated 0.32 kg rotating yaw assembly and the original ideal shoulder spring. Bearing friction, clamp deflection, and actual servo performance remain unmeasured.

## MuJoCo and rebuild

From the repository root, use the pinned Amazing Hand worktree and install Trimesh in the MuJoCo environment. The inverted scene loads the CAD automatically. The tabletop replaces the infinite desk plane, and the modeled clamps participate in collision checks.

```sh
.venv/bin/python sim/probe_rotary_arm.py --geometry inverted --counterbalance --stock-shell --pairs
.venv/bin/mjpython sim/probe_rotary_arm.py --geometry inverted --counterbalance --stock-shell --sequence '0123456789.' --view
```

Rebuild with CadQuery 2.6.1 and Trimesh 5.2.4 in the CAD environment. The generator enforces a 165 × 165 mm footprint and 180 mm height limit. The CAD travel check samples both fingertip trajectories and checks for at least 5 mm clearance under the folding upper link at the rotor and screw heads.

```sh
.venv/bin/python hardware/arm_3r/export_sim_reference.py --stock-shell --poses hardware/arm_3r_inverted/typing_poses.json
python hardware/arm_3r_inverted/build_arm.py --verify-travel --arm-preview /tmp/inverted-arm.glb
.venv/bin/python hardware/arm_3r/export_sim_reference.py --stock-shell --poses hardware/arm_3r_inverted/typing_poses.json --arm-preview /tmp/inverted-arm.glb --preview hardware/arm_3r_inverted/combined_arm_and_hand.glb
```
