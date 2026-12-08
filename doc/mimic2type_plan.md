# Mimic2Type — Physical keypad typing with Amazing Hand

**Status** — Hobby project plan. **Owner** — Kevin.

## 1. Goal and scope

Build a fixed-palm Amazing Hand that accepts a short digit string and types it on a physical keypad. Start with one real switch, then aim for four digits with one finger assigned to each key. Choose the layout after measuring the hand. Consider eight or twelve keys only if the mounted hand can reach, press, and release them with clearance.

A reliable scripted demo is the first deliverable. The follow-up experiment asks whether webcam-derived motion can transfer to the real hand more reliably when retargeting uses synchronized key-down and key-up events. MuJoCo lets us compare controllers against the same keypad model before trying them on hardware. The physical switch log determines whether typing succeeded.

Full QWERTY, wrist or arm motion, and general manipulation are outside the scope of this build. A fixed palm, slow sequential taps, and a custom keypad keep the task within reach of a hobby setup.

The starting point is the upstream webcam-to-ESP32 mimic controller. It reports per-finger bend commands and uses `SyncWritePos`. Bring its camera and firmware code into this checkout at a recorded revision when implementation starts. Use Pollen’s geometry and control code as references, and verify the actual servo IDs, directions, offsets, and feedback on this build. Pollen’s Amazing Hand has four fingers driven by eight servos. [AmazingHand-Mimic](https://github.com/erzhqi/AmazingHand-Mimic) · [Pollen Robotics AmazingHand](https://github.com/pollen-robotics/AmazingHand)

## 2. Milestones

| Milestone | Deliverable | Exit check |
| --- | --- | --- |
| M0 — One physical key | Mounted hand, one switch, debounced serial events, safe servo commands | One finger reliably presses and releases the switch across repeated trials. |
| M1 — Four physical keys | Workspace-based keypad, calibrated scripted controller, fixed test suite | The real hand types short digit strings, including repeated digits, with switch-verified results. |
| M2 — MuJoCo replay | Small MJCF model, calibrated keypad, replay tool | Held-out scripted commands give comparable fingertip motion and press outcomes in simulation and on hardware. |
| M3 — Human motion replay | Small synchronized capture set and two retargeting variants | Compare both variants on the physical hand using the M1 test harness. |
| M4 — Optional learning | Bounded residual controller for a measured failure | A held-out physical test shows whether the learned correction improves on the best existing controller. |

Finish M0 and M1 before committing to data collection or training. Record timings from the bench before estimating the later milestones.

## 3. M0 and M1 — Build the physical typing loop

### Bench setup and calibration

1. Fix the palm to a rigid mount and use one low-force switch on an adjustable fixture. Measure its travel, force near actuation, and release behavior. Start with a simple input circuit. For four keys, use individual GPIO inputs if available. A matrix is an option when scaling.
2. Record servo IDs, neutral offsets, position limits, maximum command deltas, and the available readback. Measure the update rate and latency with switch logging enabled. Fit a simple step response from commanded targets and measured motion. Use observations of the fingertip if position readback is too slow.
3. Implement firmware-side command limits and a watchdog. Test the timeout behavior on the bench and choose a safe response for a stalled connection, including when a switch is held down. Keep a physical power cut accessible.
4. Sweep safe combinations of both servos per finger in the mounted hand frame. For each potential key, check approach clearance, usable downward travel under load, and the ability to clear the switch on release. Position four keys using those measured margins. Index the keypad fixture so it can be remounted repeatably.

### Scripted controller and event contract

- Store layout, servo limits, and per-key approach, press, and retract targets in a configuration file. Begin with a neutral pose, move to the calibrated approach target, press within a bounded command range, then retract. On timeout or an unexpected edge, retract safely, log the failure, and stop the trial.
- Use the same key-event format on hardware and in simulation. Each event carries a key ID, a down or up state, and a timestamp. Keep raw ESP32 device timestamps and host receipt times. Log servo commands and their send times, optional feedback, requested digits, and the calibration and layout IDs.
- Advance to the next digit only after the target key goes down and returns up. Any extra down edge, wrong key, or missing release fails the trial. A repeated digit requires a fresh down edge after release. Reset between trials with all keys up.

### First test suite

For M0, try 30 press-and-release cycles on the same switch. For M1, try 20 isolated presses per key, all 16 ordered key pairs, and a fixed set of short strings containing repeated digits. Run those strings after remounting the keypad as well. Report exact string accuracy, wrong or extra presses, misses, time per key, and whether each trial released the final key. Keep failures and timeouts in the log.

Use 95% clean isolated press-and-release cycles as an initial target. Record the fixed-string result separately. If the four-key fixture is unreliable, fix the placement, force, or release motion and rerun the same tests before modeling the hand.

## 4. Related work and what to reuse

| Reference | Use in Mimic2Type |
| --- | --- |
| PianoMime | Its experiments use simulated Shadow Hands in MuJoCo. Borrow the keyboard-plane calibration, key-state-guided fingertip references, IK nominal controller, and optional residual PPO around that controller. Use local video and switch edge logs in place of internet performances and MIDI. [Paper and appendices](https://arxiv.org/html/2407.18178) · [Code](https://github.com/sNiper-Qian/pianomime) · [Preprocessing notebook](https://github.com/sNiper-Qian/pianomime/blob/master/tutorial/data_preprocessing.ipynb) |
| RoboPianist | Use its MuJoCo piano as a reference for independently moving keys, activation thresholds, key transition events, and goal-conditioned evaluation. Model four linear keys and one fixed hand for this build. [Paper](https://arxiv.org/abs/2304.04150) · [Piano model](https://github.com/google-research/robopianist/blob/main/robopianist/models/piano/piano.py) · [Transition handling](https://github.com/google-research/robopianist/blob/main/robopianist/models/piano/midi_module.py) |
| Baltes et al. | Their dual-arm system evaluates typing in simulation and on physical hardware. It is a useful precedent for testing actual keyed output under different keyboard conditions. [Paper](https://doi.org/10.1017/S0269888924000080) |

PianoMime already uses target notes to correct projected fingertip tracks and combines IK with a learned residual. For this build, the interesting comparison is whether timed switch edges and measured travel produce better **physical replay** than a key-aligned vision reference alone. Treat this as an experiment on the Amazing Hand. Start with a small standalone MJCF model and Python runner. Consult the source files above when implementing each borrowed component.

## 5. M2 — MuJoCo model and replay

### Hand and keypad

- Start with a fixed palm and two effective joints per finger, flexion and abduction. Use Pollen’s geometry where it fits the assembled hand. Fit a local map from the two servo commands to each finger’s effective joint targets using the measured **two-servo** sweep. Start with a linear map and add a fitted nonlinear map if held-out measurements expose systematic errors. Consider MuJoCo equality constraints for a closed linkage if the simpler model cannot reproduce the relevant motion or contact.
- Use rate-limited position targets and fit actuator response to the bench data. Include measured command delay and force limits where identifiable. Set the control interval from the hardware loop and use smaller physics substeps. Check that reducing the physics step leaves press and release timing reasonably stable.
- Give each key a passive slide joint, measured travel limits, and a spring and damper. Fit the spring and threshold to measured force and travel. Add a preload or nonlinear response only if the measurements warrant it. Use separate down and up thresholds when the switch shows hysteresis. Detect edges at physics resolution and pass every edge to the runner, including a down and up within the same control step. Follow the RoboPianist activation-and-event pattern while keeping digit order and switch release explicit. [RoboPianist task code](https://github.com/google-research/robopianist/blob/main/robopianist/suite/tasks/piano_with_shadow_hands.py)
- Use fingertip sites and collision geometry. Show the target digit and highlight simulated activation in the viewer. Key depth and contacts can be used for debugging and training rewards.

### Shared runner and validation

Run the same eight absolute servo targets, bounds, target sequence logic, and event scoring in simulation and on hardware. Use the commanded target and action history as the common minimum. Include servo readback in a controller only after measuring a usable update rate, and mirror that rate and delay in simulation.

Fit on part of the bench data and reserve distinct servo sweeps and press trials for validation. Replay the M1 commands and compare lateral error near the target, approach and release clearance, switch outcomes, and down/up timing. Judge spatial error against each key’s measured clearance and travel. Record which types of failures reproduce in sim, especially missed presses and slow releases. Investigate the corresponding actuator, fixture, or key parameters before training around the mismatch. A calibrated one-finger model is useful for developing the runner while the four-key hand model is being built.

## 6. M3 — Capture and retarget human taps

### Collect a small pilot

1. Mount one overhead or oblique camera, calibrate its intrinsics, and place fiducials around the keypad. Position a palm rest for a fixed-hand demonstration. Use the same key layout or a measured human-sized copy with known correspondence.
2. Start with about 20 slow taps per key and a few two-key sequences from the project owner, across two short sessions. Record frame timestamps, raw MediaPipe landmarks, tracking validity, layout, and device-timestamped key events. Estimate camera-to-ESP32 time alignment and check it on a visible tap or an LED driven by a switch event. Keep raw logs and record which finger was used.
3. Undistort and project fingertips into the keypad frame using the plane calibration, following PianoMime’s preprocessing. The projection gives a useful planar reference near contact. During approach and release, height is ambiguous and the projection can shift laterally. A switch edge supplies key identity and an actuation timestamp. Use measured switch geometry for travel constraints and lower the weight of occluded frames. If the camera cannot resolve which finger approached or when it retracted, use a second view for a short validation clip before expanding the dataset. [PianoMime, Appendix A](https://arxiv.org/html/2407.18178#A1)

### Compare two retargeting variants

- **Key-aligned IK baseline.** Follow PianoMime’s approach with a projected fingertip track, a fixed finger-to-key assignment, and a heuristic that pulls the intended fingertip toward its target key during the tap. Use a simple approach, press, and release height profile. Solve for rate-limited servo targets using the fitted kinematics.
- **Retargeting with measured switch edges.** Start from the same reference and solve across a short window around each tap. Preserve the visible approach where possible. Around the recorded down and up times, require sufficient travel for actuation and enough withdrawal for release. Use timing windows that reflect synchronization error and the hand’s measured speed. Enforce servo range and rate limits and check neighboring-key clearance. Begin with a piecewise trajectory around the two edges. Use a more involved optimizer if those trajectories repeatedly fail during replay.

Try both in MuJoCo and then on the physical hand with paired trials using the same clips, command limits, and evaluator. During the comparison, use live switch edges for scoring and safety stops. Apply the same rules to both variants so the comparison isolates how the reference trajectory was built. Keep the scripted controller as the reliability reference. Compare exact string accuracy, key errors, and press/release timing on a held-out capture session. Record calibration time for each method. The initial replay experiment can use precomputed per-key clips selected by the target digit, so the runtime can execute sequences independently of a live human demonstrator.

## 7. M4 — Optional residual learning and transfer

Add learning if replay reveals a recurring failure worth correcting, such as missed presses after a small mount shift or inconsistent release timing. Use the best existing controller as the nominal policy. This follows PianoMime’s setup, in which IK supplies the main action and PPO learns a correction. Begin with one key in CPU MuJoCo and add the remaining keys after it works. [PianoMime, Appendices C and D](https://arxiv.org/html/2407.18178#A3)

- Apply `target = limit(nominal_target + bounded_residual)` in servo units. Compute the nominal target from a scripted primitive or a saved retargeted reference selected by the requested key and current phase. Both options are available at deployment.
- Observe the target key, nominal target and phase, recent applied actions, and debounced key state. Use servo readings if validated in M0. Use simulated key travel and fingertip positions for diagnostics or reward shaping.
- Give the main reward once per correct down/up cycle. Penalize wrong or extra edges and timeouts. Start with small shaping terms for advancement toward the active press or release threshold and a smooth residual. For a human-derived nominal trajectory, try PianoMime’s soft fingertip tracking reward on visible approach and retract frames. Check whether it improves motion tracking while preserving press accuracy. Reset the phase when advancing to a new key.
- Randomize only calibrated quantities such as servo delay, key force, or mounting offset within measured ranges. Hold out complete command sequences and fixture placements. Compare with the identical nominal controller and zero residual.
- Dry-run with the keypad removed, then try a single key under the M0 limits and watch physical switch events. Recalibrate the model when transfer fails systematically. Expand to four keys if the learned residual improves the physical test results. Behavior cloning, diffusion models, and direct hardware fine-tuning are optional follow-up work.

## 8. First work session

- [ ] Bring in and record the upstream firmware and camera revision. Verify the serial command path and servo directions.
- [ ] Mount one switch under a finger and log debounced down/up edges with timestamps.
- [ ] Record safe approach, press, and retract targets. Run the 30-cycle test and save the raw log.
- [ ] Use the workspace and force measurements to place the other keys. Keep the documented calibration, layout, and replay logs with the project so the same test can be rerun after assembly changes.
