# Mimic2Type: Amazing Hand types on a numpad with a learned controller

**Status (update when it changes)**

- **M1 — Demo verified.** The right-hand webcam-to-MuJoCo demo runs. Recording the fingertip targets and joint angles and verifying offline replay are still pending.
- **M2 — Pilot recorded.** The dataset contains 100 validated taps, ten per digit. Camera and keypad calibration, a visual timing check, and a follow-up session with ordered pairs are still pending. [Pilot dataset](../datasets/README.md)
- **M3 — Ready to start setup.** Firmware bring-up and the one-key physical test are pending. This work can proceed alongside the remaining M1 and M2 tasks.

| Item | Value |
| --- | --- |
| Hand | Amazing Hand Enhanced, 4 fingers, 8 × Feetech STS3032 servos (IDs 1–8) |
| Servo path | Host → PySerial → ESP32 Freenove WROVER → FE-URT-2 → servo bus at 1 Mbaud, 6 V / 2 A supply |
| Keys | USB mechanical numpad, read on the host |
| Upstream mimic code | [erzhqi/AmazingHand-Mimic](https://github.com/erzhqi/AmazingHand-Mimic) @ `dd7f4ebfb89a8334131c317cdb627b5cfcbd1a09` |
| Upstream model and tracking demo | [pollen-robotics/AmazingHand](https://github.com/pollen-robotics/AmazingHand), branch `AH-Enhanced-Demo` @ `eb78a9dfa67b1cbba288a021eb21d2b939508b18` |
| Next step | Begin M3 firmware bring-up, finish M1 recording and replay, and run the M2 calibration and timing check |

## 1. Goal and scope

Build a learning pipeline that makes a fixed-palm Amazing Hand type short digit strings on a numpad, and finish with a reliable physical demo driven by a neural network controller. The pipeline goes from webcam capture of a human hand, through MuJoCo imitation learning and reinforcement learning, to deployment and limited fine-tuning on the real hand.

Start with four keys, one finger per key. Choose the keys after measuring the mounted hand's fingertip spacing against the numpad's 19.05 mm pitch. Candidates are `4 5 6 +`, `1 2 3 Enter`, or three keys in a row plus the thumb on `0`. Add more keys only if the hand can reach, press, and release them without touching neighbors.

Full QWERTY, wrist or arm motion, and general manipulation are out of scope. A fixed palm, slow sequential taps, and a small key set keep the task within reach of a hobby setup.

Reliability is measured only on the real numpad, by the switch-verified test suite in section 4.4. A learned controller replaces the previous one only if it beats it on that suite.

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
- **Nominal controller.** Scripted approach, press, and retract targets per key, computed with IK and calibrated on the bench in M3. It is the reliability baseline.
- **Policy network.** It outputs a bounded correction in servo units. Imitation learning (M5) trains it first, and reinforcement learning (M6) refines it. A bounded correction keeps behavior close to the nominal controller, so the network can't do much worse than the baseline. An end-to-end network is an optional comparison, not the main path.
- **Safety layer.** The host clamps targets to per-servo limits and caps the change per command. The firmware enforces the same limits and runs a watchdog.
- **Key state.** The host reads the numpad through `python-evdev`. Servo commands and key events share the host's monotonic clock.

The same sequencer, nominal controller, policy, limits, event format, and scoring run in MuJoCo and on hardware.

## 3. Milestones

| Milestone | Deliverable | Exit check |
| --- | --- | --- |
| M1: Simulation mimic | Pollen's webcam → MediaPipe → MuJoCo demo running, with a recorder | Logged fingertip targets reproduce the recorded motor-joint angles in an offline IK replay. |
| M2: Labeled capture rig | Webcam landmarks plus numpad logging on one clock, camera calibration | A pilot session of taps with key events aligned to timestamped landmarks. |
| M3: Hardware calibration and scripted baseline | Safe firmware, mounted hand, fixed numpad, scripted controller, test suite | The scripted controller's results on the full test suite are recorded. This is the baseline. |
| M4: Calibrated MuJoCo keypad | Numpad model, actuator and key parameters fitted to M3 data | Held-out M3 commands give matching press outcomes and timing in simulation and on hardware. |
| M5: Imitation learning | Retargeted, key-guided demonstrations and a residual policy trained on them | The policy is compared with the scripted baseline in simulation and on the hardware suite. |
| M6: Imitation plus RL | RL-refined residual trained in the calibrated simulator | The refined policy beats the M5 policy and the baseline in simulation on held-out sequences and placements. |
| M7: Physical deployment | Policy running on the hand inside the sequencer and safety layer, with optional bounded fine-tuning | The policy matches or beats the baseline on the full hardware suite, including after remounting. |

M1 and M2 need no servo work and can start immediately. M3 must finish before any training in M4–M6, because the simulator's actuator and key parameters come from M3 measurements. Record bench timings before estimating later milestones.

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
- All 16 ordered key pairs, including same-key repeats such as `1 1`.
- A fixed set of short strings that include repeated digits.
- The fixed strings again after removing and remounting the numpad.

Report exact string accuracy, wrong or extra presses (including neighbor keys), misses, missing releases, and time per key. Target at least 95% clean isolated cycles. Report the fixed-string results separately. Keep every failure and timeout in the log. Thirty trials is a small sample: passing the quick check permits the next step, but it doesn't establish a 95% rate.

## 5. M1: Simulation mimic

Pollen's demo already connects webcam tracking to the MuJoCo hand. Use the `AH-Enhanced-Demo` branch at `eb78a9d`, under `AmazingHand_Enhanced/Demo/`. It has a separate Enhanced model that includes the STS3032 custom servo horn. The `main` branch models the original SCS0009 hand.

### How the upstream demo works

- Mimic2Type reuses Pollen's MediaPipe tracking and calibrates only the right hand. Press Space to collect 30 consecutive complete right-hand frames, or press `q` at the calibration screen to use default offsets. The tracker publishes four processed wrist-relative right fingertips. Save the calibrated offsets along with the stream because Pollen's tracker also applies fixed per-finger offsets.
- `AHSimulation/` holds the MJCF exported from CAD with onshape-to-robot. Its closed finger linkages use MuJoCo `connect` equality constraints. Mink solves IK for four fingertip targets and outputs the angles of `finger1_motor1` through `finger4_motor2` in radians. The conversion to physical servo units comes in M3.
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

4. **Add a recorder.** Subscribe to `hand_tracker/r_hand_pos` and `r_hand_simulation/mj_r_joints_pos`. Define M1 JSONL records for processed fingertip targets and eight model joint angles in radians, with monotonic timestamps. Keep the section 4.1 `cmd` record for calibrated servo units. To preserve raw video or all 21 landmarks, instrument the tracker at frame capture. A downstream subscriber only sees the processed tips.

5. **Add offline replay.** Start from the same `zero` keyframe. Record the target used at each IK solve and the corresponding output so replay has the same ordered inputs, offsets, and solver step size. The upstream target, IK, and output events run at different rates. Pairing them by nearest timestamp alone can change the result. Verify numerical agreement in radians before adding optional MP4 rendering.

This produces free-air motion only. It exercises tracking, retargeting, and logging, but it can't teach typing, because no key is pressed.

## 6. M2: Labeled capture rig

Typing demonstrations need key labels, and MediaPipe can't detect a press from video because its depth estimate is weakest at contact. The numpad supplies the labels.

1. Use the same numpad and layout that the robot will use. Prefer a standalone USB mechanical numpad with linear switches (for example, Cherry MX Red: about 45 gf actuation force, 2.0 mm to actuation, 4.0 mm total travel).
2. For human demonstrations, run the [focused-window capture tool](../capture/README.md) with the webcam and numpad on the same machine. It logs keypad down/up events and frame timestamps on the host monotonic clock. The Linux hardware evaluator can read raw events with `python-evdev` and `CLOCK_MONOTONIC`.
3. Mount an overhead or oblique webcam, calibrate its intrinsics, and place fiducials around the numpad. Add a palm rest for fixed-hand demonstrations.
4. Check camera-to-key alignment on a visible tap. Camera frames and key events share the host clock, but the camera's exposure delay, USB polling (often 8 ms), and keyboard debounce still add offsets. Measure them.
5. Record about 20 usable slow taps per key across two short sessions. The collector shuffles prompts in balanced blocks, logs the assigned finger, and repeats rejected trials. It keeps landmark clips around accepted taps. Use the [cleaned trial exporter](../capture/README.md#5-export-clean-trials) to validate the clips and write one record per trial. Enable video for short calibration or troubleshooting runs. After isolated capture, use pairs mode for ordered transitions and same-key repeats. Keep an entire session for evaluation.
6. Undistort and project fingertips into the numpad plane, following PianoMime's preprocessing. The projection is reliable near contact. During approach and release, height is ambiguous and the projection shifts sideways, so lower the weight of those frames and of occluded frames. If one view can't show which finger moved or when it lifted, record a short validation clip from a second view before collecting more. [PianoMime, Appendix A](https://arxiv.org/html/2407.18178#A1)

## 7. M3: Hardware calibration and scripted baseline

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

## 8. M4: Calibrated MuJoCo keypad

### Hand

- Start from Pollen's MJCF. Fit the map from the two servo commands of each finger to its model joints using the M3 sweeps. Start with a linear map. Add a nonlinear one only if held-out sweeps show systematic error.
- Use rate-limited position actuators fitted to the measured step response. Include the measured command delay and force limits. Set the control interval from the hardware loop and use smaller physics substeps. Check that a smaller physics step leaves press and release timing stable.

### Numpad

- Place keycaps on the 19.05 mm grid with measured gaps and concave tops. Use the measured mount pose.
- Give each key a slide joint with a spring and damper. Start from the switch datasheet, then fit actuation force, actuation point, and travel to M3 measurements. Use separate down and up thresholds if the switch shows hysteresis.
- Detect edges at physics resolution, then apply the measured keyboard debounce and USB delay before emitting `src: key` events. Follow RoboPianist's activation and event handling while keeping digit order and release explicit. [RoboPianist task code](https://github.com/google-research/robopianist/blob/main/robopianist/suite/tasks/piano_with_shadow_hands.py)

### Validation

Fit on part of the M3 data and hold out other sweeps and press trials. Replay held-out M3 commands and compare press outcomes, down and up timing, fingertip error near each key, and neighbor-key contacts. Judge position error against each key's measured clearance and travel. Fix actuator, mount, or key parameters when a failure type (for example missed presses or slow releases) appears on hardware but not in simulation. Don't train in M5 or M6 until this matches.

## 9. M5: Imitation learning

1. **Retarget with key guidance.** Map each M2 tap to the robot's assigned finger. Pull the fingertip toward its target key during the tap, as PianoMime does. Around the recorded down and up times, require enough travel to actuate and enough withdrawal to release. Use timing windows that cover the measured alignment error. Solve for rate-limited servo targets with the fitted kinematics and enforce servo and neighbor-key limits.
2. **Check the demonstrations.** Replay the retargeted trajectories in M4's simulator. Keep only those that press the correct key cleanly, and report how many were dropped.
3. **Train the residual policy.** The target is the retargeted servo command minus the nominal command at the same key and phase. Inputs are the target key, phase, nominal target, recent applied commands, and debounced key state (with the measured delay). Clip outputs to the residual bound.
4. **Evaluate.** Run the policy inside the sequencer in simulation on held-out sequences, then on the hardware test suite with M3's limits. Compare with the scripted baseline. An end-to-end network trained on the same data can be added as a comparison.

## 10. M6: Imitation plus RL

Refine the M5 policy with PPO in the M4 simulator, following PianoMime's IK-plus-residual setup. Begin with one key on CPU MuJoCo and add keys once it works. [PianoMime, Appendices C and D](https://arxiv.org/html/2407.18178#A3)

- Initialize from the M5 policy and keep `target = limit(nominal + bounded_residual)` in servo units.
- Reward each correct down-and-up cycle. Penalize wrong, extra, or neighbor presses, missing releases, and timeouts. Add small shaping terms for progress toward the active press or release threshold and for a smooth residual. Optionally keep a small term for staying close to the M5 output, so RL doesn't drift from the demonstrations.
- Randomize only measured quantities within their measured ranges: servo delay, key force and actuation point, keyboard delay, and mount offset from the M3 remount measurements.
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
2. **Value of bench calibration.** How much does the M3 and M4 calibration improve transfer without fine-tuning, compared with Pollen's uncalibrated model? Deploy policies trained in each simulator on the hardware and compare before any M7 fine-tuning.
3. **Amount of human data.** How many human taps does imitation need before it beats the scripted IK baseline? Train M5 policies on increasing subsets of the M2 captures and plot hardware results against the number of taps.

Before claiming any of these as novel, review the literature more thoroughly than this plan has.

## 14. First work sessions

M1 and M2 (no servos):

- [x] Run the right-hand simulation using Pollen's tracker and model at the pinned commit.
- [x] Set up the M1 environment and right-hand launcher on the development Mac.
- [ ] Add the fingertip and joint-angle recorder, and replay a recording.
- [x] Record and export 100 isolated USB numpad taps with synchronized landmark and key-event logs.
- [ ] Calibrate the camera and keypad geometry, then verify camera-to-key timing on a few video-recorded taps.
- [ ] Record a second session and ordered pairs once M3 identifies the four-key layout.

M3 (servos):

- [ ] Import upstream firmware at the pinned commit and apply the section 7.1 changes.
- [ ] Confirm servo IDs and directions with the numpad removed, and test the watchdog.
- [ ] Mount the hand and the indexed numpad. Measure fingertip force, key clearance, and command-to-key delay.
- [ ] Run the quick 30-cycle check on one reachable key. Use measured reach and clearance to choose four keys, then run the full test suite. Save raw logs with the calibration and layout IDs.
