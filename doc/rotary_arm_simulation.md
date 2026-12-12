# Three-rotary-joint MuJoCo typing trial

The [MuJoCo probe](../sim/probe_rotary_arm.py) models base yaw, shoulder pitch, and elbow pitch. A fixed wedge bolts the Amazing Hand wrist to the forearm. The controller holds the ring finger in a preset pose and uses the arm to lower and lift the fingertip over each key. It uses inverse kinematics and the nominal keypad coordinates.

## Compact arm sized for the STS3215-C001

Use **100 mm shoulder-to-elbow** and **50 mm elbow-to-wrist** axis spacing for the next prototype. The shoulder pivot sits 36.5 mm left of, 215 mm behind, and 110 mm above the center of the `5` keycap top. This moves the pivot 105 mm toward the keypad and 20 mm down from the original trial. The palm and all three axes retain the same arrangement, with a fixed wedge set to the compact geometry.

Feetech specifies **5 kgf·cm (0.49 N·m) rated torque** and **19.5 kgf·cm (1.91 N·m) stall torque** at 7.4 V. The simulation uses rated torque as the design cap. It includes the 55 g elbow servo housing at the end of the upper link, a roughly 249 g hand from the existing MuJoCo model, and assumed upper and forearm link masses of 80 g and 65 g. The yaw assembly carries the shoulder servo at the shoulder axis. [Feetech C001 datasheet](https://files.seeedstudio.com/products/Feetech/108090023_STS3215-C001_Datasheet.pdf#page=3)

A single shoulder torsion spring at 0.18 N·m/rad with a 0.10 rad free angle (relative to a horizontal upper link) unloaded the shoulder in the tested poses. The compact arm without the spring typed `0123456789.` at the rated cap but saturated the shoulder for 602 simulation steps. Raising the simulation caps for a diagnostic run gave a peak shoulder demand of 0.521 N·m for the compact geometry and 0.875 N·m for the original geometry with the same 55 g elbow servo mass, a 40% drop from shortening the links and moving the base.

With the shoulder spring, the compact arm passed **134/134 trials** at the 0.49 N·m cap, including all singles and ordered pairs. Peak torque was 0.029 N·m at yaw, 0.305 N·m at the shoulder, and 0.321 N·m at the elbow. The elbow had the smallest remaining torque margin at 0.169 N·m, or about 34% of the cap. Only the ring fingertip contacted the keycaps. There were no case or desk contacts and no torque saturation. All 13 default trials also passed at a 0.5 ms timestep.

The [compact hardware prototype](../hardware/arm_3r/README.md) uses these dimensions and replaces the ideal torsion spring with an extension spring between two shoulder lugs. Its CAD checks use rigid envelopes at the sampled typing poses. Measured mass, center of mass, backlash, and loaded response are needed for hardware validation.

Loading the compact CAD meshes with `--cad` also passed the 134 scripted trials. The [rotary arm RL experiment](../results/m6/rotary-arm/README.md) uses this scene for switch-calibrated press depth.

### Original Pollen fingertip

The compact arm can also use the stock Amazing Hand finger shells. The `--stock-shell` probe targets the lowest point on the stock ring-finger shell in the nominal hand pose. It uses the same printed arm, fixed wrist, preset ring-finger pose, and counterbalance. A shell swap changes the fingertip reference used by inverse kinematics.

With the aligned keypad and compact CAD loaded, the stock shell passed all **134 scripted trials** at 1 ms, including all 121 ordered pairs, and all 13 default trials at 0.5 ms. Only the ring-finger distal shell contacted the keycaps. Key travel stayed between 3.45 and 3.56 mm, with no case or desk contacts and no torque saturation.

The [saved RL checkpoint](../results/m6/rotary-arm/README.md) also typed the nominal sequence with the stock shell after fresh calibration. With the stock shell it completed 15 of the 16 original held-out placements at 1 ms. In the remaining placement, `9` pressed and released correctly, but the proximal thumb shell contacted the keypad case. The same contact recurred at 0.5 ms. A diagnostic replay at 1 ms cleared the case and completed the string by changing the commanded press height for `9` from −4.5 to −3.0 mm. This was a manual override for that placement.

```sh
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --cad --counterbalance --stock-shell --pairs
.venv/bin/mjpython sim/probe_rotary_arm.py --geometry compact --cad --counterbalance --stock-shell --view --sequence '0123456789.'
```

```sh
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --counterbalance --pairs
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --counterbalance --timestep 0.0005
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --sequence '0123456789.'
.venv/bin/python sim/probe_rotary_arm.py --geometry compact --sequence '0123456789.' --torque-nm 0.65
```

## Original arm results

The original arm used 120 mm and 125 mm links. Across the 11 commanded press poses, its wrist turned through a 7.5° yaw span and a 4.4° pitch span about the rotating shoulder axis.

Each trial required exactly one key-down and one key-up per requested character, in order. The probe also checked for contacts with the modeled keypad case and desk.

| Arm configuration | Startup and typing | Peak shoulder / elbow torque during typing |
| --- | --- | --- |
| Shoulder and elbow springs, 0.49 N·m cap per joint | Clean raised startup. 134/134 trials passed, including 11 single keys, all 121 ordered pairs, and two longer strings. | 0.402 / 0.282 N·m |
| No springs, 0.49 N·m cap per joint | The shoulder sagged by 7.46° during settling and triggered `2` and `5`. Typing was skipped. | — |
| No springs, 0.90 N·m cap per joint | Clean raised startup. All 13 default trials passed. | 0.800 / 0.563 N·m |

Only the ring-finger typing tip contacted keycaps across the 134 trials. The run recorded no case or desk contacts and no motor saturation. The separate `0123456789.` run took **27.472 seconds of simulated time** from the raised startup pose over `5`, excluding the 0.30 s startup settle. Each key traveled about 2.9–3.0 mm. In the full suite the same string took 27.205 s because the preceding trial ended over `.`. At a 0.5 ms timestep all 13 default trials passed again.

The springs act on the existing shoulder and elbow joints. The model uses ideal torsion springs of 0.37 N·m/rad at the shoulder and 0.25 N·m/rad at the elbow, simplified arm masses and collision geometry, and model-based gravity compensation. The timing applies to this trajectory, with a 60 mm/s fingertip speed target and a preset finger pose. The XYZ routine uses separate finger motion phases.

Scope is the nominal aligned keypad and a pre-positioned, raised hand. Servo fit, printed link stiffness, spring hardware, cold-start homing, and switch-feedback adaptation to shifted or rotated keypads remain unverified for this arm.

## Reproduce

```sh
.venv/bin/python sim/probe_rotary_arm.py --counterbalance --pairs
.venv/bin/python sim/probe_rotary_arm.py --counterbalance --sequence '0123456789.'
.venv/bin/python sim/probe_rotary_arm.py --counterbalance --timestep 0.0005
.venv/bin/python sim/probe_rotary_arm.py
.venv/bin/python sim/probe_rotary_arm.py --torque-nm 0.9
```

The probe writes its results as JSON and returns a nonzero status on failed startup or typing. On macOS, use `mjpython` for the interactive viewer.

```sh
.venv/bin/mjpython sim/probe_rotary_arm.py --counterbalance --view --sequence '0123456789.'
```
