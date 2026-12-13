# Mimic2Type: Amazing Hand types on a numpad with a learned controller

**Status (update when it changes)**

- **M1 — Recorder and replay built.** The launcher records every IK solve, and the offline replay reproduced a synthetic-input recording exactly (0 rad error over 1,887 solves). The exit check still needs a webcam recording on the camera machine (section 5, step 5).
- **M2 — Pilot recorded, calibration tools built.** The dataset contains 100 validated taps, ten per digit. Tools for camera intrinsics, keypad registration with fiducials, the visual timing check, and fingertip projection are tested on synthetic images. Running them on the capture rig is pending. The five-key ordered-pairs capture can use the existing layout. Capture for the full layout also needs the period key. [Pilot dataset](../datasets/README.md) · [Calibration guide](../capture/README.md#6-calibrate-the-camera-and-keypad)
- **M3 — Deferred.** The hardware action plan covers print fit, safe motion, measured arm and key behavior, the scripted baseline, and blind remount comparisons. Follow the milestone order for fitting MuJoCo and enabling learned control. [Hardware validation plan](xyz_hardware_validation.md)
- **M4a — Full numpad tested with a moving keypad and a moving hand.** The typing-shell baseline covered five keys. The keypad carriage and the printable Y/Z hand arm both passed the 11 singles and 121 ordered pairs in MuJoCo. The Y/Z arm homed cleanly in its raised position and leaves the keypad fixed. The full sequencer and hardware checks are pending. [Typing shells](../hardware/typing_finger/README.md) · [Keypad carriage](#86-full-numpad-coverage-with-a-one-axis-carriage) · [Y/Z arm](../hardware/arm_yz/README.md)
- **Neural press retry — Trained and evaluated on all 11 keys in the Y/Z arm scene.** The network learned from 136 simulated examples across 36 placements. On 12 held-out placements, the scripted controller passed 60/156 trials, a fixed +0.0325 rad retry passed 115/156, and the neural retry passed 156/156. The earlier five-key fixed-keypad experiment remains available. The M1 and M2 captures were unused in both runs. [Full-numpad checkpoint](../results/m5/arm-yz/README.md) · [Five-key checkpoint](../results/m5/typing-shell/README.md)
- **XYZ arm — Printable X trim and switch-only calibration tested in MuJoCo.** The third axis moves the palm sideways through ±5 mm. Lateral calibration improved held-out exact strings from 24/32 to 32/32. With the true keypad pose hidden, yaw calibration selected per-key X/Y corrections and improved the ordinary rotated set from 30/32 to 32/32 and the stress set from 14/24 to 24/24. Bench validation is pending. [XYZ arm](../hardware/arm_xyz/README.md) · [Lateral calibration](../results/m5/xyz-calibration/README.md) · [Yaw calibration](../results/m5/xyz-yaw-calibration/README.md)
- **Compact rotary arm — Printable prototype and scripted MuJoCo baseline.** The rigid-wrist arm uses three STS3215-C001 servos and 100 mm and 50 mm link spacings. With shoulder counterbalance, it passed all 134 simulated trials, including every ordered pair. The prototype CAD passed 62 rigid clearance checks. Fit, spring force, servo zeroing, and loaded motion are pending on the bench. [Build and usage guide](../hardware/arm_3r/README.md) · [Simulation results](rotary_arm_simulation.md)
- **Inverted rotary arm — Table-edge prototype.** The upward-facing yaw servo mounts below a 20 mm tabletop. Two C-clamps grip integral tabs on the base. All four STLs fit within a 165 × 165 mm footprint in their supplied orientations. Use the shortened mast with its matching raised base. The four-piece print set integrates all three servo sleeves and reuses the compact forearm. The assembly passed rigid CAD clearance checks at 124 sampled poses with both fingertip designs. The stock fingertip passed all 134 scripted MuJoCo trials. [Print files, assembly, and simulation](../hardware/arm_3r_inverted/README.md)
- **Short SO-ARM100 follower.** The four-axis direct mount passed all 121 ordered transitions at 192 mm without assistance and at 295 mm with either an ideal joint spring or two modeled extension springs. The extension pair reduced peak shoulder demand to 0.155 N·m. [Two replacement STLs, spring targets and pivot hardware](short_so100.md#integrated-spring-mounts) are available. The mount designs passed sampled CAD clearance checks and the STL-backed simulation. Physical fit, preload and stiffness still need validation. The unassisted 295 mm setup failed raised holds. Verify horn fit, wrist travel and loaded shoulder torque before building. [Model, tests and viewer](short_so100.md)
- **M6 rotary arm RL — Switch-calibrated press depth tested in MuJoCo.** The policy trained on 2,400 taps in the CAD-backed scene. After one to three probes of `5`, it typed all 176 requested keys across 16 held-out placements with zero bottom-outs. The calibrated switch rule matched that result, and the fixed-depth baseline completed 13 of 16 strings. Lateral correction and hardware validation remain pending. [Checkpoint, results, and usage](../results/m6/rotary-arm/README.md)
- **M7 multi-finger typing — Stage 1 done, Stage 2 done, Stage 3.1 done.** The rotary-arm policy types with one finger and moves the arm for every key. The plan combines the existing fixed-palm multi-finger kinematics with arm repositioning: type with several fingers from a fixed palm pose and move the arm only when no finger can reach the next key. Stage 1 proved all 11 keys reach from 3 palm poses with 2 fingers and validated the scripted press in MuJoCo; Stage 2's greedy planner, with per-pose physics switch-closure validation that drops grid cells where the parallel linkage flips branch, types `0123456789.` end-to-end in 4 palm poses / 3 arm moves and ~10.4 s (vs the 27.472 s one-finger baseline). A depth sweep showed per-finger press depth needs no RL: a switch-calibrated depth plus a gentle switch-stop fallback (Stage 3.1) gives clean ~2 mm key travel with 0/11 taps bottoming out. Remaining RL stages are gated and not active. [Staged plan and status](multifinger_typing_plan.md)

| Item | Value |
| --- | --- |
| Hand | Amazing Hand Enhanced, 4 fingers, 8 × Feetech STS3032 servos (IDs 1–8) |
| Y/Z arm prototype | 2 × Feetech STS3215-C001 servos, 57.15 mm of row travel, 24 mm lift, fixed palm orientation |
| Servo path | Host → PySerial → ESP32 Freenove WROVER → FE-URT-2 → servo bus at 1 Mbaud, 6 V / 2 A supply |
| Keys | USB mechanical numpad, read on the host |
| Upstream mimic code | [erzhqi/AmazingHand-Mimic](https://github.com/erzhqi/AmazingHand-Mimic) @ `dd7f4ebfb89a8334131c317cdb627b5cfcbd1a09` |
| Upstream model and tracking demo | [pollen-robotics/AmazingHand](https://github.com/pollen-robotics/AmazingHand), branch `AH-Enhanced-Demo` @ `eb78a9dfa67b1cbba288a021eb21d2b939508b18` |
| Next step | Integrate row selection, settling, and event logging into the shared sequencer. Complete the full 11-key baseline suite, including repeated taps and remount checks. Finish the M1 and M2 capture-rig checks and retarget calibrated demonstrations. |

## 1. Goal and scope

Build a learning pipeline that makes the Amazing Hand type short strings using all ten numpad digits and the period key, and finish with a reliable physical demo driven by a neural network controller. The pipeline goes from webcam capture of a human hand, through MuJoCo imitation learning and reinforcement learning, to deployment and limited fine-tuning on the real hand.

The initial stationary hand and keypad baseline uses keys `1`–`5`. The stock-shell mount search found at most six candidate keys within its sampled bounds, with neighbor overlap for the candidate that reached `1`–`6`. The narrow shells improved clearance, and the selected revised mount covered five keys. Both full-numpad prototypes keep the palm orientation fixed. The keypad carriage moves the keypad by row, and the Y/Z arm moves the hand over a fixed keypad. [Carriage prototype](#86-full-numpad-coverage-with-a-one-axis-carriage) · [Arm prototype](#87-fixed-keypad-with-a-yz-hand-arm)

Motion is limited to the row travel, clearance lift, and short lateral trim needed for numpad typing. Full QWERTY and general manipulation are out of scope.

Reliability is measured only on the real numpad, by the switch-verified test suite in section 4.4. A learned controller replaces the previous one only if it beats it on that suite. Results in the provisional simulator (M4a) check the pipeline; they say nothing about the real hand.

## 2. System overview

```
requested digits ─► sequencer ─► nominal controller (scripted IK primitive per key and phase)
                        │                 │
                        │                 ▼
                        │     policy network: bounded residual
                        │                 │
                        ▼                 ▼
               key state (evdev) ─► target = limit(nominal + residual) ─► safety layer ─► ESP32 ─► servos
```

- **Sequencer (not learned).** It picks the target key and phase and advances only after that key goes down and comes back up. A wrong key, an extra press, a missing release, or a timeout fails the trial. Digit order stays exact regardless of the network.
- **Nominal controller.** Scripted approach, press, and retract targets per key, computed with IK. It is first tuned in the provisional simulator (M4a) and later calibrated on the bench (M3). It is the reliability baseline.
- **Policy network.** It outputs a bounded correction in servo units. Imitation learning (M5) trains it first, and reinforcement learning (M6) refines it. A bounded correction keeps behavior close to the nominal controller, so the network can't do much worse than the baseline. An end-to-end network is an optional comparison, not the main path.
- **Safety layer.** The host clamps targets to per-servo limits and caps the change per command. The firmware enforces the same limits and runs a watchdog.
- **Key state.** The host reads the numpad through `python-evdev`. Servo commands and key events share the host's monotonic clock.

The same sequencer, nominal controller, policy, limits, event format, and scoring run in MuJoCo and on hardware.

## 3. Milestones

| Milestone | Deliverable | Exit check |
| --- | --- | --- |
| M1: Simulation mimic | Pollen's webcam → MediaPipe → MuJoCo demo running, with a recorder | Logged fingertip targets reproduce the recorded motor-joint angles in an offline IK replay. |
| M2: Labeled capture rig | Webcam landmarks plus numpad logging on one clock, camera calibration | A pilot session of taps with key events aligned to timestamped landmarks. |
| M3: Hardware calibration and scripted baseline (deferred) | Safe firmware, mounted hand, fixed numpad, scripted controller, test suite | The scripted controller's results on the full test suite are recorded. This is the hardware baseline. |
| M4: MuJoCo keypad | **M4a (provisional):** numpad model and actuators from datasheet values, provisional servo map, layout chosen in simulation, scripted baseline in simulation. **M4b (calibrated):** actuator and key parameters fitted to M3 data | **M4a:** The scripted baseline's simulated test suite results are recorded, and press and release timing stay stable at a smaller physics step. **M4b:** Held-out M3 commands give matching press outcomes and timing in simulation and on hardware. |
| M5: Imitation learning | Retargeted, key-guided demonstrations and a residual policy trained on them | The policy is compared with the scripted baseline in simulation. After M4b, it is retrained or re-evaluated in the calibrated simulator and compared on the hardware suite. |
| M6: Imitation plus RL | RL-refined residual trained in the simulator (M4a first, M4b before any hardware run) | The refined policy beats the M5 policy and the baseline in simulation on held-out sequences and placements. |
| M7: Physical deployment | Policy running on the hand inside the sequencer and safety layer, with optional bounded fine-tuning | The policy matches or beats the baseline on the full hardware suite, including after remounting. |

The work runs simulation first:

1. Finish the remaining M1 and M2 tasks. None of them need servos.
2. Build M4a, then run M5 and M6 against it. This exercises the sequencer, event log, retargeting, training, and scoring before any hardware time is spent.
3. Do M3 on the hardware.
4. Fit M4b to the M3 data. Retrain or at least re-evaluate the M5 and M6 policies in the calibrated simulator. No policy trained only in M4a runs on hardware.
5. Deploy in M7.

Policies, baselines, and layouts from M4a are provisional. Log them under a provisional calibration ID so their results never mix with calibrated ones. Record bench timings before estimating the hardware milestones.

## 4. Shared contracts

These are fixed before the first logged run, because every milestone reuses them.

### 4.1 Event log

One JSONL file per run. The first line is a header with the git commit, calibration ID, layout ID, controller ID, and policy checkpoint if any. Each later line is one event with `t_ns` (host `CLOCK_MONOTONIC`) and `src`:

| `src` | Fields |
| --- | --- |
| `key` | `key` (layout key ID), `scancode`, `state` (`down` or `up`), `t_evdev_ns` |
| `cmd` | `seq`, `targets` (8 servo units), `nominal`, `residual` |
| `fb` | `seq`, `positions` (only once readback rate is validated) |
| `cam` | `frame`, `t_capture_ns`, landmarks file offset |
| `seq` | `requested`, `phase`, `outcome` (`ok`, `wrong`, `extra`, `miss`, `no_release`, `timeout`) |

Simulation writes the same file with `src: key` events from the simulated keys.

### 4.2 Configuration

One file per calibration holds servo IDs, directions, neutral offsets, position limits, maximum change per command, the layout (key IDs, scancodes, assigned fingers), and per-key approach, press, and retract targets. The firmware's hard-coded constants from upstream move here.

### 4.3 Sequencer rules

Advance to the next digit only after the target key goes down and returns up. A repeated digit requires a fresh down after release. Any extra down, wrong key, or missing release fails the trial. On timeout or an unexpected key, retract to the approach pose, log the failure, and stop the trial. Start and end every trial with all keys up.

### 4.4 Test suite

- 30 press-and-release cycles on one key (quick check, pass at 29/30 or better).
- 20 isolated presses per key.
- All ordered key pairs, including same-key repeats such as `1 1` and `. .` (25 pairs for the five-key baseline and 121 for the full numpad).
- A fixed set of short strings that include repeated digits.
- The fixed strings again after removing and remounting the numpad.

Report exact string accuracy, wrong or extra presses (including neighbor keys), misses, missing releases, and time per key. Target at least 95% clean isolated cycles. Report the fixed-string results separately. Keep every failure and timeout in the log. Thirty trials is a small sample: passing the quick check permits the next step, but it doesn't establish a 95% rate.

In simulation, the same suite runs on simulated key events. Remounting means resampling the numpad pose within the placement range: assumed in M4a, measured in M3 for M4b.

## 5. M1: Simulation mimic

Pollen's demo already connects webcam tracking to the MuJoCo hand. Use the `AH-Enhanced-Demo` branch at `eb78a9d`, under `AmazingHand_Enhanced/Demo/`. It has a separate Enhanced model that includes the STS3032 custom servo horn. The `main` branch models the original SCS0009 hand.

### How the upstream demo works

- Mimic2Type reuses Pollen's MediaPipe tracking and calibrates only the right hand. Press Space to collect 30 consecutive complete right-hand frames, or press `q` at the calibration screen to use default offsets. The tracker publishes four processed wrist-relative right fingertips. Save the calibrated offsets along with the stream because Pollen's tracker also applies fixed per-finger offsets.
- `AHSimulation/` holds the MJCF exported from CAD with onshape-to-robot. Its closed finger linkages use MuJoCo `connect` equality constraints. Mink solves IK for four fingertip targets and outputs the angles of `finger1_motor1` through `finger4_motor2` in radians. The conversion to servo units is provisional in M4a and calibrated in M3.
- The simulation node only solves IK for poses. It never runs MuJoCo's physics step, so it shows nothing about forces or contact.
- The upstream dataflow starts both hands and declares `mj_joints_pos`. The right simulation node emits `mj_r_joints_pos`. Mimic2Type's launcher uses the right-hand node, declares the emitted port and `end`, and runs the passive viewer through `mjpython` on macOS. [MuJoCo passive viewer documentation](https://mujoco.readthedocs.io/en/3.3.2/python.html#passive-viewer)

### Steps

1. **Use the camera machine for the live run.** Start in a desktop session with a webcam and display. Use the existing sibling AmazingHand clone to create a detached worktree once. This keeps its `main` checkout available.

   ```bash
   git -C ../AmazingHand worktree add --detach \
     ../AmazingHand-enhanced-demo eb78a9dfa67b1cbba288a021eb21d2b939508b18
   ```

2. **Set up the environment from the Mimic2Type root.** On the Apple Silicon development machine, use Homebrew’s framework build of Python 3.12 with MuJoCo 3.3.2. The uv-managed Python build tested here failed to load its Python library through `mjpython`. On Linux, use an available Python 3.12 interpreter.

   ```bash
   uv venv --python /opt/homebrew/bin/python3.12 .venv
   uv pip install --python .venv/bin/python -r sim/requirements-m1.txt
   ```

3. **Run the simulation-only launcher.**

   ```bash
   .venv/bin/python sim/run_m1.py
   ```

   Use `--pollen /path/to/worktree` for another checkout at the pinned commit. Dora runs locally and puts logs under `.m1/`. On macOS, run from a desktop terminal and allow camera access when prompted. If OpenCV reports that capture is unauthorized, stop with Ctrl+C, allow Camera access for the launching app in System Settings, and rerun. Open your right palm facing the camera and press Space in the tracking window. Hold it steady until the progress reaches 30 frames. Press `q` at the calibration screen to skip for a quick smoke test. Check that moving the right hand moves all four simulated fingers. Stop with Ctrl+C in the launching terminal.

4. **Recording.** Every `run_m1.py` run records to `captures/m1/<UTC timestamp>/` (gitignored). Use `--output DIR` to choose the folder. The upstream target, IK, and output events run at different rates, and nearest-timestamp pairing can't reproduce the IK state. So recording happens inside the nodes, not in a downstream subscriber. `sim/simulate_right_hand.py` runs the same loop as Pollen's `mj_mink_right.py` and adds logging. The recording has two JSONL files, each with a header line and host `CLOCK_MONOTONIC` timestamps in `t_ns`:

   | File | `src` | Contents |
   | --- | --- | --- |
   | `tracker.jsonl` | `tracker_calibration` | Right-hand X offsets, or `skipped: true` for the defaults |
   | | `cam` | `frame`, `t_capture_ns`, and the calibrated fingertips sent to the simulation |
   | `simulation.jsonl` | `header` | Mimic2Type and Pollen commits, model, keyframe, IK solver, step size, damping, joint names, package versions |
   | | `tips` | Fingertips as received, with the tracker's `frame` and `t_capture_ns` |
   | | `target` | All four mocap positions and orientations, written whenever they change before a solve (including drags in the viewer) |
   | | `ik` | Solve index, the target it used, and the eight motor-joint angles in radians |
   | | `out` | The angles emitted on `mj_r_joints_pos` |
   | | `end` | Stop reason and counts |

   The angles are model joint angles in radians. The section 4.1 `cmd` record stays reserved for servo units. To keep raw video or all 21 landmarks, instrument the tracker further at frame capture.

5. **Replay offline.** This is the M1 exit check.

   ```bash
   .venv/bin/python sim/replay_m1.py captures/m1/<timestamp>
   ```

   The replay starts from the `zero` keyframe and applies each `target` record. It runs the solves in the recorded order with the recorded step size, then compares all eight angles of every solve. It exits nonzero if the largest error exceeds `--tolerance` (default 1e-6 rad) or if an emitted output differs from its solve. `--report FILE` writes per-joint errors. Replaying on the recording machine should give exactly zero. A different machine or BLAS build can add small floating-point differences. MP4 rendering is optional and not built.

   On a Linux machine without a display, `simulate_right_hand.py --no-viewer` runs the simulation node headless, for example with a synthetic tracker for testing.

This produces free-air motion only. It exercises tracking, retargeting, and logging, but it can't teach typing, because no key is pressed.

## 6. M2: Labeled capture rig

Typing demonstrations need key labels, and MediaPipe can't detect a press from video because its depth estimate is weakest at contact. The numpad supplies the labels.

1. Use the same numpad and layout that the robot will use. Prefer a standalone USB mechanical numpad with linear switches (for example, Cherry MX Red: about 45 gf actuation force, 2.0 mm to actuation, 4.0 mm total travel).
2. For human demonstrations, run the [focused-window capture tool](../capture/README.md) with the webcam and numpad on the same machine. It logs keypad down/up events and frame timestamps on the host monotonic clock. The Linux hardware evaluator can read raw events with `python-evdev` and `CLOCK_MONOTONIC`.
3. Mount an overhead or oblique webcam, calibrate its intrinsics with a ChArUco board, and place ArUco fiducials around the numpad. Register the keypad pose by clicking keycap centers. The fiducials let later sessions re-register without clicking. Add a palm rest for fixed-hand demonstrations. [Calibration guide](../capture/README.md#6-calibrate-the-camera-and-keypad)
4. Check camera-to-key alignment on visible taps. Camera frames and key events share the host clock, but the camera's exposure delay, USB polling (often 8 ms), and keyboard debounce still add offsets. `capture/check_timing.py` measures the combined offset by marking frames by eye. Each mark is only accurate to one frame, so the median over at least 15 edges is the usable value. [Timing check](../capture/README.md#7-check-camera-to-key-timing)
5. Record about 20 usable slow taps per key across two short sessions. The collector shuffles prompts in balanced blocks, logs the assigned finger, and repeats rejected trials. It keeps landmark clips around accepted taps. Use the [cleaned trial exporter](../capture/README.md#5-export-clean-trials) to validate the clips and write one record per trial. Enable video for short calibration or troubleshooting runs. After isolated capture, use pairs mode for ordered transitions and same-key repeats. Keep an entire session for evaluation.
6. Undistort and project fingertips into the numpad plane, following PianoMime's preprocessing. `capture/project_trials.py` writes keypad-frame fingertip tracks with per-frame weights next to each export. The projection is reliable near contact. During approach and release, height is ambiguous and the projection shifts sideways, so those frames get lower weight and frames without landmarks get zero. Its check of where the assigned fingertip was at each key-down validates the calibration. If one view can't show which finger moved or when it lifted, record a short validation clip from a second view before collecting more. [PianoMime, Appendix A](https://arxiv.org/html/2407.18178#A1) · [Projection](../capture/README.md#8-project-fingertips-onto-the-keypad)

   On synthetic images from a known camera, the intrinsics came within 0.3% of the true focal length. With 1.5 px click noise and clicks spread over the pad, key positions mapped within 0.5–1.2 mm, both directly and after re-registering from the fiducials. Projection recovered a deliberate 3 × 2 mm press offset to within 0.2 mm. The pilot session has no calibration and no video. Project it only if the camera and numpad haven't moved since it was recorded, and trust it only if the key-down check passes.

## 7. M3: Hardware calibration and scripted baseline

Deferred until M4a, M5, and M6 run end to end in simulation (section 3). When M3 starts, compare the hardware measurements with the M4a assumptions and check the layout against measured reach and clearance. Use the [XYZ hardware validation plan](xyz_hardware_validation.md) for the ordered bench actions and evidence to record.

### 7.1 Firmware changes

The upstream `src/main.cpp` maps one bend value per finger to its two servos, with hard-coded offsets. It parses input with `toDouble()`, which turns malformed values into 0, and it doesn't clamp targets. It has no watchdog and no torque-off command, and it echoes every received line. Before powering the hand for calibration:

- Add a raw command, for example `T,<seq>,p1,…,p8`. Reject any line that doesn't contain exactly eight numbers.
- Clamp each target to that servo's limits and cap the change per command.
- Add `X` (torque off) and `N` (go to neutral).
- Add a watchdog: if no valid command arrives within about 200 ms, retract to neutral. Retracting lifts the finger off a held key, while torque off could leave it resting there. Test this by unplugging USB.
- Remove the echo or tag it. Optionally emit `F,<seq>,…` position readback for the test finger, to measure its update rate.
- Keep a physical power cut within reach.

The host also retracts the finger when a key stays down past its timeout, since the ESP32 can't see the numpad.

### 7.2 Bench calibration

1. Bring up the hand with the numpad removed. Move one servo at a time in small steps to confirm IDs and directions. Record neutral offsets and safe limits in the configuration file.
2. Fix the palm to a rigid mount. Clamp the numpad in an indexed fixture so it remounts in the same place. Measure how much placement varies across remounts. M4 and M6 use that measured range.
3. Measure the fingertip force the hand can apply through the linkage at reachable press poses. Confirm it exceeds the switch's actuation force with margin.
4. Sweep both servos of each finger in the mounted frame. For each candidate key, check approach clearance, usable downward travel under load, clearance from neighboring keycaps (about 1 mm apart, with concave tops), and lift-off on release. Choose the layout from these margins.
5. Measure the delay from command to key event and fit a simple step response for the servos. Use fingertip video if position readback is too slow.

### 7.3 Scripted baseline

Write per-key approach, press, and retract targets into the configuration file. Run the full test suite (section 4.4) with the sequencer. These results are the baseline every learned controller must beat. If the baseline is unreliable, fix placement, force, or release motion and rerun before modeling.

## 8. M4: MuJoCo keypad

M4 has two stages. M4a builds a provisional simulator from datasheet values so M5 and M6 can start without hardware. M4b fits that simulator to M3 data. Both stages use the same model structure, so M4b changes parameters, not code.

### 8.1 M4a: Provisional keypad (no hardware)

- **Hand.** Start from Pollen's MJCF. Map model joint angles to servo units with a provisional linear map: the STS3032 encoder resolution, with directions and neutral offsets taken from the upstream firmware constants. Use rate-limited position actuators with speed and force limits from the STS3032 datasheet. Add a configurable command delay with a placeholder value.
- **Numpad.** Build it as described in section 8.3, with the switch datasheet values (section 6) for actuation force, actuation point, and travel, and with zero debounce and USB delay as placeholders. Choose a nominal mount pose relative to the fixed palm.
- **Layout.** Search palm position, yaw, and pitch for the mount that reaches the most keys, then check approach clearance, downward travel, neighbor-keycap clearance, and lift-off, as in section 7.2 step 4. M2's ordered pairs use the chosen keys.
- **Scripted baseline.** Write per-key approach, press, and retract targets into a configuration file with a provisional calibration ID. Run the full test suite (section 4.4) in simulation with the sequencer. This is the baseline M5 and M6 must beat in simulation.
- **Checks.** Confirm that a smaller physics step leaves press and release timing stable. Sweep key force, actuation point, command delay, and mount offset over wide ranges, and record where the baseline starts to fail. These sensitivities show which M3 measurements matter most.

#### M4a progress notes

Code in `sim/`:

- `hand_model.py` builds the scene. Pollen's right hand is mounted palm-down over a 17-key numpad in the keypad frame of `capture/m2_geometry.py`. It adds collision meshes for each finger's distal and proximal shells, and the keycaps are spring-loaded frustums on slide joints with stiff stops. A key rests at the top and bottoms out at 4.00 mm. All parameters are provisional. The motors use STS3032 stall torque (4.5 kg·cm at 6 V), and the servo speed comes from the upstream firmware. The keys use Cherry MX Red values (45 cN at 2.0 mm, 4.0 mm travel). The preload, servo gain and damping, delays, and keycap shape (flat 13 mm top, 8 mm tall) are assumptions. The 4 g key weight adds about 9% to the force needed for actuation. The passive linkage joints keep Pollen's CAD defaults of 0.1 N·m friction, which dominate the small parts. The scene replaces them with near-zero friction. The scene compiles and steps at about 50 µs per physics step.
- `hand_model.py` caches a finger pose grid in `.m4a/` (flexion −1.2…1.4 rad, abduction ±1.2 rad, 0.02 rad steps, about 40 s to build). A tap is a flexion move at fixed abduction, with motor 1 = abduction + flexion and motor 2 = abduction − flexion. The closed linkage has more than one assembly branch, so the grid is walked continuously from the `zero` keyframe.
- `kinematics.py` evaluates taps from the grid without physics. The contact is the lowest point of the distal shell. A tap descends from 5 mm above the keycap top to 4.5 mm below it, and its path down to the 4 mm bottom-out must stay on the keycap top. The checks cover neighbor-keycap clearance, the proximal phalanx, the desk (assumed 30 mm below the keycap tops), the palm, and the gaps to the idle fingers.
- `mount_search.py` searches palm position, yaw, and pitch. It assigns each key to the finger with the largest margin, ranks mounts by key count and then by margin, and checks the best ones. It writes `config/sim-provisional.json` (mount, key assignment, home poses, per-key lift, approach, and press flexion) and `results/m4a/mount_search.json`. `--choose-only` re-picks from the saved results with new limits. A full search takes 10–15 minutes.

Findings:

- With a fixed palm, no mount reaches more than six of the 11 keys `0`–`9` and `.` at once (searched over yaw ±90°, pitch ±40°, palm height 20–140 mm). The fingers' reach is a curve on the keycap plane, not an area.
- Keys `1`–`6` are all reachable at once with a 1.8 mm margin from the keycap-top edge, but those mounts overlap a neighboring keycap by about 2 mm and have fingers within 1.5 mm of each other.
- The chosen mount reaches `1 2 3 4 5`: the ring finger takes `1 2 3` by sweeping sideways, and the middle finger takes `4 5` by flexing. Palm at (−45, −165, 25) mm, yaw −10°, pitch +5°. The press path stays at least 3.5 mm inside each keycap-top edge. The tightest neighbor-keycap clearance is 0.4 mm (key `1`), and the closest fingers are 2.5 mm apart. This relaxes the 1.0 mm neighbor limit to 0.0 mm. Key `1` uses 1.20 rad of abduction, near the 1.4 rad motor limit, and has no 12 mm lift pose, so its approach pose is its lift pose.
- The thumb hangs about 40 mm below the other fingertips with the palm level, and its contact rises as it flexes. It is parked and unused.
- The finger shells are about 21.5 mm wide, more than the 19.05 mm pitch.
- Keycap shape and desk height strongly affect the margins. Measure them on the real numpad before the M3 bench work. Redesign options that address the reach and clearance limits are in section 8.5.

Remaining M4a steps:

1. Servo-unit map and scripted controller (approach, press, and retract targets with a safety clamp and rate limit).
2. Environment with the sequencer rules (section 4.3), key events with placeholder delays, and the event log (section 4.1).
3. Physics validation of the taps (keys actuate, release, and don't press neighbors), then the simulated test suite for the baseline.
4. Physics-step and sensitivity checks.

### 8.2 M4b: Calibrate the hand to M3 data

- Fit the map from the two servo commands of each finger to its model joints using the M3 sweeps. Start with a linear map. Add a nonlinear one only if held-out sweeps show systematic error.
- Use rate-limited position actuators fitted to the measured step response. Include the measured command delay and force limits. Set the control interval from the hardware loop and use smaller physics substeps. Check that a smaller physics step leaves press and release timing stable.

### 8.3 Numpad

- Place keycaps on the 19.05 mm grid with measured gaps and concave tops. Use the measured mount pose (M4a: the nominal pose).
- Give each key a slide joint with a spring and damper. Start from the switch datasheet. In M4b, fit actuation force, actuation point, and travel to M3 measurements. Use separate down and up thresholds if the switch shows hysteresis.
- Detect edges at physics resolution, then apply the measured keyboard debounce and USB delay before emitting `src: key` events. Follow RoboPianist's activation and event handling while keeping digit order and release explicit. [RoboPianist task code](https://github.com/google-research/robopianist/blob/main/robopianist/suite/tasks/piano_with_shadow_hands.py)

### 8.4 M4b validation

Fit on part of the M3 data and hold out other sweeps and press trials. Replay held-out M3 commands and compare press outcomes, down and up timing, fingertip error near each key, and neighbor-key contacts. Judge position error against each key's measured clearance and travel. Fix actuator, mount, or key parameters when a failure type (for example missed presses or slow releases) appears on hardware but not in simulation. Don't run any M5 or M6 policy on hardware until this matches and the policy has been retrained or re-evaluated in the calibrated simulator.

### 8.5 Hand and mount redesign options

M4a found limits that come from the hand's geometry. The [typing-shell prototype](../hardware/typing_finger/README.md) tests the narrow-tip option in MuJoCo. Physical checks are pending. Test changes in simulation before printing. Ranked by expected benefit for the effort:

1. **Narrow typing tips on the ring and middle fingers.** The replacement distal shell has a 7 mm rounded tip with a 10 mm projection and uses the original two screws. The revised virtual palm mount is (−36.5, −171, 40) mm at −5° yaw and 0° pitch. In MuJoCo, modeled key `1` neighbor clearance increased from 0.41 mm to 5.22 mm, and all five keys gained or retained a 12 mm lift pose. The combined shell and mount change has passed post-homing single-key and ordered-pair checks. The startup path and physical fit still need validation.
2. **A third small actuator per finger that does the pressing.** With two joints, a fingertip moves over a surface, and that surface meets the keycap plane along a curve. This is why no fixed-palm mount reaches more than 6 of the 11 keys, and why one finger reaches a line of keys, not a grid. Over about 40 mm the tip surface is nearly flat (about 2 mm of height change). A short-stroke press axis (a micro servo or solenoid, about 6 mm of travel) would let the two joints position over any key in a region while the third presses. This is the largest change. It adds wiring and firmware and departs from the stock Amazing Hand.
3. **Finger spacing that matches the key pitch.** The fingertips sit about 39 mm apart, roughly two key pitches. Matching that spacing, or giving the fingers different lengths, would allow adjacent columns without fingers colliding. Re-center each finger's abduction so its keys sit mid-range. Key `1` needs 1.20 rad of the 1.4 rad limit.
4. **Drop or relocate the thumb.** It hangs about 40 mm below the other fingertips and is parked. Removing it saves weight and clearance checks. A fourth finger in line with the others would add a column.
5. **Adjustable, indexed mount.** Give the palm bracket adjustable height, pitch, and yaw, with indexing pins to a numpad fixture so remounting is repeatable. The search chose 25 mm height, +5° pitch, and −10° yaw. These will move once measured keycap geometry replaces the assumed one.

Measure the real numpad before relying on any margin: keycap-top width, keycap height, and desk height. All three were assumed (13 mm flat top, 8 mm tall, desk 30 mm below the tops) and strongly affect the margins.

### 8.6 Full numpad coverage with a one-axis carriage

The MuJoCo prototype adds a position-controlled slide joint to the keypad base along its Y axis, perpendicular to the rows. The keys retain their individual vertical switch joints. The controller selects one of four carriage offsets, retracts the hand before any move, waits for the carriage to settle, and uses one of the existing ring-finger taps for the three columns.

| Requested keys | Keypad offset from the five-key mount | Reference taps |
| --- | ---: | --- |
| `7 8 9` | −38.10 mm | `1 2 3` |
| `4 5 6` | −19.05 mm | `1 2 3` |
| `1 2 3` | 0 mm | `1 2 3` |
| `0 .` | +19.05 mm | `1 3` |

The range between typing positions is 57.15 mm. The wide `0` key includes the first column, so the first-column tap reaches it with the same carriage offset as the period. The probe uses a provisional 60 mm/s command limit and waits for stage position error below 0.10 mm and speed below 0.5 mm/s. Reuse the ring finger for the first full-numpad baseline. A later comparison can use other fingers to reduce motion and typing time.

At both 1.0 ms and 0.5 ms physics steps, the probe passed all 11 singles, all 121 ordered pairs, and the strings `0123456789.` and `9.090` without extra, missing, or out-of-order switch events. The probe homes at the 0 mm detent. Its check at each detent found extra key events during homing at −19.05 mm and +19.05 mm. The real carriage will need a way to find or verify its startup position before moving the fingers.

```sh
.venv/bin/python sim/probe_keypad_stage.py --sequence '0123456789.'
.venv/bin/python sim/probe_keypad_stage.py --pairs
.venv/bin/python sim/probe_keypad_stage.py --pairs --timestep 0.0005
```

Before hardware work, check measured carriage position error, backlash, movement time, case clearance, and switch timing. Extend the shared event log with commanded and measured carriage position and settle time. The full test suite should also cover remounting and longer mixed-row strings.

### 8.7 Fixed keypad with a Y/Z hand arm

The [printable STS3215 arm](../hardware/arm_yz/README.md) uses a guided Y axis for the same 57.15 mm of row travel and a Z axis for a 24 mm lift. The palm angle stays fixed relative to the numpad. CAD overlap checks passed at the eight combinations of row and lift positions. The arm passed all 11 singles, 121 ordered pairs, and two mixed-row strings at a 1 ms step with zero startup key events. The same ring-finger tap library serves both prototypes. The arm uses idealized transmissions in MuJoCo. Printed fit, backlash, thermal behavior, and safe raised startup require hardware validation.

For fabrication, use the [individual arm STLs](../hardware/arm_yz/print/) and the [typing-shell STL](../hardware/typing_finger/typing_shell.stl). The [STEP assembly](../hardware/arm_yz/arm_assembly.step) shows the wrist, drive, and guide interfaces. The [combined GLB](../hardware/arm_yz/combined_arm_and_hand.glb) provides an assembled preview. For simulation, run [the Y/Z arm model](../sim/arm_yz.py), which loads the [arm meshes](../hardware/arm_yz/meshes/) and the pinned Amazing Hand MJCF.

### 8.8 XYZ hand arm for lateral trim

The [XYZ upgrade](../hardware/arm_xyz/README.md) places a short, third STS3215-driven slide between the Y carriage and Z tower. The original palm angle and tap poses carry over. The upgrade includes [seven printable designs](../hardware/arm_xyz/print/), a [STEP assembly](../hardware/arm_xyz/arm_assembly.step), and a [combined GLB](../hardware/arm_xyz/combined_arm_and_hand.glb). The MuJoCo probe selects the variant with `--xyz` and keeps X motion above the keypad.

The nominal XYZ probe passed all 11 singles and all 121 ordered pairs. In the two ±5 mm mounting-error checks, opposite X commands restored the nominal placement. The +5 mm mount passed 7/13 trials with X locked and 13/13 with correction. The −5 mm mount passed 13/13 either way. The [switch-only calibration script](../sim/train_keypad_calibration.py) tests the same arm with the true offset hidden from the controller. The earlier learned press retry still uses the Y/Z scene and simulated key travel.

### 8.9 Compact three-rotary-joint hand arm

The [compact rotary arm](../hardware/arm_3r/README.md) uses base yaw, shoulder pitch, and elbow pitch. Its rigid wrist lets the palm turn as the arm moves. The scripted controller holds the ring finger in one pose, then brings the fingertip down to press and back up to clear the keys. It uses the nominal keypad coordinates. The switch-only calibration experiments described above apply to the XYZ arm.

At the simulated 0.49 N·m cap with shoulder counterbalance, all 11 single keys, all 121 ordered pairs, and two longer strings passed. Peak shoulder and elbow torques were 0.305 and 0.321 N·m. The physical prototype uses an extension spring to approximate the simulated shoulder spring. Start bench work with the forearm and one servo cradle, then check spring force, joint offsets, and the raised workspace before testing switch events. [Reproduction commands and torque comparison](rotary_arm_simulation.md)

## 9. M5: Imitation learning

The [full-numpad Y/Z arm checkpoint](../results/m5/arm-yz/README.md) learns a bounded retry for all 11 keys from simulator rollouts. Row selection, homing, and the nominal taps stay scripted. The checkpoint passed all 135 nominal trials and 156 perturbed trials. It uses simulated key travel, finger tracking error, and arm height tracking error. Retargeting and training on human demonstrations are still pending.

1. **Retarget with key guidance.** Map each M2 tap to the robot's assigned finger. Pull the fingertip toward its target key during the tap, as PianoMime does. Around the recorded down and up times, require enough travel to actuate and enough withdrawal to release. Use timing windows that cover the measured alignment error. Solve for rate-limited servo targets with the hand kinematics (the provisional map in M4a, the fitted one after M4b) and enforce servo and neighbor-key limits.
2. **Check the demonstrations.** Replay the retargeted trajectories in M4's simulator. Keep only those that press the correct key cleanly, and report how many were dropped.
3. **Train the residual policy.** The target is the retargeted servo command minus the nominal command at the same key and phase. Inputs are the target key, phase, nominal target, recent applied commands, and debounced key state (with the measured delay). Clip outputs to the residual bound.
4. **Evaluate.** Run the policy inside the sequencer in simulation on held-out sequences and compare with the simulated scripted baseline. After M3 and M4b, retarget again with the fitted kinematics, retrain or re-evaluate in the calibrated simulator, and run the hardware test suite with M3's limits. An end-to-end network trained on the same data can be added as a comparison.

## 10. M6: Imitation plus RL

A first [rotary arm RL experiment](../results/m6/rotary-arm/README.md) uses one-step Q-learning to select arm press depth after a short switch calibration. In the CAD-backed compact-arm scene, it matched the calibrated rule on 16/16 exact held-out strings and exceeded the fixed-depth baseline's 13/16. Scripted inverse kinematics drives the three arm joints, and the hand servos hold a preset ring-finger pose.

Refine the M5 policy with PPO in the M4 simulator, following PianoMime's IK-plus-residual setup. Begin with one key on CPU MuJoCo and add keys once it works. [PianoMime, Appendices C and D](https://arxiv.org/html/2407.18178#A3)

- Initialize from the M5 policy and keep `target = limit(nominal + bounded_residual)` in servo units.
- Reward each correct down-and-up cycle. Penalize wrong, extra, or neighbor presses, missing releases, and timeouts. Add small shaping terms for progress toward the active press or release threshold and for a smooth residual. Optionally keep a small term for staying close to the M5 output, so RL doesn't drift from the demonstrations.
- Randomize servo delay, key force and actuation point, keyboard delay, and mount offset. In M4a, use wide assumed ranges informed by the section 8.1 sensitivity sweeps. After M4b, narrow them to the measured ranges, including the M3 remount measurements.
- Hold out complete sequences and mount placements. Compare against the M5 policy and the zero-residual baseline.

## 11. M7: Physical deployment and fine-tuning

1. Dry-run the policy with the numpad removed and check that targets stay within limits.
2. Run one key under M3 limits and watch key events. Then run the full test suite, including the remount test.
3. If failures repeat the same way, re-measure and recalibrate the simulator (M4), retrain (M6), and redeploy. Prefer this to training on the hardware.
4. If a small consistent gap remains, fine-tune the residual on the hardware for a bounded number of trials, with reduced residual limits and the sequencer and safety layer active. Watch servo temperature and linkage wear, and stop when the test suite stops improving.

Reliability comes mostly from calibration, the nominal IK controller, and the key-gated sequencer. The network corrects what remains. The demo is ready when the policy matches or beats the baseline on the full suite after a remount.

## 12. Related work and what to reuse

| Reference | Use in Mimic2Type |
| --- | --- |
| Pollen AmazingHand Enhanced `Demo/` | Enhanced MJCF hand model with closed linkages, Mink IK, and the webcam tracking dataflow used in M1 (branch `AH-Enhanced-Demo`). [Repository](https://github.com/pollen-robotics/AmazingHand) |
| AmazingHand-Mimic | ESP32 firmware and serial path to the STS3032 servos. Starting point for the M3 firmware changes. [Repository](https://github.com/erzhqi/AmazingHand-Mimic) |
| PianoMime | Plane calibration and fingertip projection (M2), key-guided retargeting (M5), and IK plus residual PPO (M6). Uses MIDI where this build uses numpad events. [Paper](https://arxiv.org/html/2407.18178) · [Code](https://github.com/sNiper-Qian/pianomime) · [Preprocessing notebook](https://github.com/sNiper-Qian/pianomime/blob/master/tutorial/data_preprocessing.ipynb) |
| RoboPianist | Independently moving keys, activation thresholds, transition events, and goal-conditioned evaluation (M4). [Paper](https://arxiv.org/abs/2304.04150) · [Piano model](https://github.com/google-research/robopianist/blob/main/robopianist/models/piano/piano.py) · [Transition handling](https://github.com/google-research/robopianist/blob/main/robopianist/models/piano/midi_module.py) |
| Baltes et al. | Typing evaluated in simulation and on physical hardware under different keyboard conditions. Precedent for scoring by actual key output. [Paper](https://doi.org/10.1017/S0269888924000080) |
| Learning to Play Piano in the Real World (Zeulner et al., 2025) | Learned piano playing on a real dexterous robot. Alternates training in simulation, running on hardware, and updating simulator parameters from the real data. Closest precedent for M4 and the recalibration loop in M7. [Paper](https://arxiv.org/abs/2503.15481) |
| HandelBot (2026) | Bimanual real-world piano playing from a simulation-trained policy. Corrects sideways finger joints from real trials, then adds residual RL, using about 30 minutes of real interaction. Reports that direct transfer from simulation hits wrong keys. Closest precedent for M6 and the fine-tuning in M7. [Paper](https://arxiv.org/abs/2603.12243) |

The pipeline itself follows these works. What may be new here is the low-cost hardware, and imitation from human video labeled by key events on the same numpad the robot uses. The questions in section 13 would turn that into a measured result.

## 13. Open research questions

These questions are not answered yet. They are recorded so they can be explored once the pipeline runs. Each needs a controlled comparison on the hardware test suite (section 4.4), with everything else held fixed.

1. **Key-event-guided retargeting.** Does retargeting guided by recorded key down and up times give better physical results than vision-only retargeting? Compare two M5 policies trained from the same M2 captures, one using key-event constraints and one using only the projected fingertip track.
2. **Value of bench calibration.** How much does the M3 and M4 calibration improve transfer without fine-tuning, compared with Pollen's uncalibrated model? Deploy policies trained in each simulator on the hardware and compare before any M7 fine-tuning. Policies trained in M4a can serve as the uncalibrated arm.
3. **Amount of human data.** How many human taps does imitation need before it beats the scripted IK baseline? Train M5 policies on increasing subsets of the M2 captures and plot hardware results against the number of taps.

Before claiming any of these as novel, review the literature more thoroughly than this plan has.

## 14. First work sessions

M1 and M2 (no servos):

- [x] Run the right-hand simulation using Pollen's tracker and model at the pinned commit.
- [x] Set up the M1 environment and right-hand launcher on the development Mac.
- [x] Add the fingertip and joint-angle recorder and the offline replay. Tested headless with synthetic fingertips.
- [ ] Record one webcam run on the camera machine and pass `sim/replay_m1.py` on it.
- [x] Record and export 100 isolated USB numpad taps with synchronized landmark and key-event logs.
- [x] Build camera calibration, keypad registration, timing check, and projection tools. Tested on synthetic images.
- [ ] On the capture rig: calibrate the camera, place fiducials, and register the keypad.
- [ ] Record a short session with video, mark at least 15 edges with `check_timing.py`, and project its export with `project_trials.py`. Check that the assigned fingertip lands on the pressed key.
- [ ] Record a second calibrated session. Include the period key, collect ordered pairs for `1`–`5` to preserve the initial comparison, and extend capture to the remaining keys for the full layout.

Simulation (M4a, M5, M6):

- [ ] Complete the provisional servo-unit map and integrate it with the shared controller.
- [x] Choose the provisional mount and keys from simulated reach and clearance: keys `1 2 3 4 5` (see the M4a progress notes).
- [x] Verify physics-driven taps on the five-key mount and all 11 keys with both moving prototypes. Verify nominal ordered pairs for the Y/Z arm and run held-out placement checks with the simulator-trained retry.
- [x] Verify lateral and yaw calibration on unseen MuJoCo placements using switch events. The controller keeps one session X correction or one per-key X/Y profile for subsequent typing.
- [ ] Run the full scripted baseline suite with the shared sequencer, then complete the physics-step and sensitivity checks.
- [ ] Retarget the M2 taps, train the residual policy, and compare it with the simulated baseline (M5).
- [ ] Refine the policy with PPO in the provisional simulator (M6).

M3 (servos, deferred until the simulation work runs end to end):

- [ ] Import upstream firmware at the pinned commit and apply the section 7.1 changes.
- [ ] Confirm servo IDs and directions with the numpad removed, and test the watchdog.
- [ ] Mount the hand and the indexed numpad. Measure fingertip force, key clearance, and command-to-key delay.
- [ ] Run the quick 30-cycle check on one reachable key, then verify all 11 positions and run the full hardware suite. Save raw logs with the calibration and layout IDs.
- [ ] After M4b, compare scripted and switch-only typing on paired blind remounts. Record both yaw directions, calibration failures, and exact held-out strings. [Hardware validation plan](xyz_hardware_validation.md#blind-comparison-and-release-decision)
