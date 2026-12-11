# Switch-only lateral calibration

This experiment estimates an X correction for the [XYZ typing arm](../../../hardware/arm_xyz/README.md) from five calibration taps. The calibration function requests a tap at a bounded X command and receives the actual key-down/up events. It gets the requested key, its own X commands, and the returned key identities and edges. It never receives the injected mounting error, motor or key travel, a camera image, or coordinates of the keypad. An empty event list represents a missed tap. The geometry and scripted typing poses are part of the existing arm.

During training, MuJoCo varies the true mount and keeps the offset inside the test harness. For mounts where a nominal probe fails, the teacher tries five correction commands and scores the actual switch events. The network learns which commands to prefer from the probe outcomes. At runtime clean nominal probes retain the current alignment. Otherwise the network selects one correction, which the arm retains while typing later strings. Network weights remain fixed during a session.

The experiment learns lateral corrections on a five-command grid from −5 to +5 mm. Hidden X errors reach up to ±7 mm, and independent Y and Z disturbances reach up to ±0.5 mm. The controller estimates X only. Larger height or row errors, rotation, and physical repeatability are outside the verified range.

## Reproduce

From the project root with the pinned Amazing Hand worktree and the MuJoCo environment:

```sh
.venv/bin/python sim/train_keypad_calibration.py --output /tmp/mimic2type-xyz-calibration
.venv/bin/python sim/train_keypad_calibration.py --checkpoint results/m5/xyz-calibration/policy.json --mount-x-mm 5
```

The second command injects a +5 mm error inside the simulator. The controller still chooses its own correction from the observed five taps. The strings `0123456789.` and `9.0327` are typed after calibration, while retaining the live arm state. The comparison performs the same strings with the X command at zero.

## Results

Seven of 32 training placements produced a nominal probe failure and supplied correction examples. On 16 separately sampled held-out placements, the arm typed **32/32** exact strings after calibration, up from **24/32** with X fixed at zero. In the separate +5 mm demonstration, the controller chose **−2.5 mm** and typed both strings exactly. All 16 held-out corrections were reproduced by replaying the recorded switch events into the calibration function.

[Checkpoint](policy.json) · [Held-out placements, probe traces, and results](evaluation.json) · [Training and replay script](../../../sim/train_keypad_calibration.py)
