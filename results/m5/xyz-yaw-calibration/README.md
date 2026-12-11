# Switch-only calibration for rotated numpads

This experiment extends the [XYZ arm's lateral calibration](../xyz-calibration/README.md) to choose a different X/Y correction at each key. A neutral mount and eight alternatives form a bounded command library. The library uses the nominal tap positions to define shifts. It contains no measurements of the mounted keypad. Each command stays within the XYZ arm's travel.

The profiles combine nominal angle patterns of 0° or ±8° with X shifts of 0 or ±2.5 mm. They change the commanded X/Y coordinates for each key while keeping the wrist angle fixed. The profile selected by the network is a motion command. It can restore typing even when its nominal angle differs from the actual pad rotation.

MuJoCo applies a hidden rotation and translation to the entire keypad. The controller receives the requested calibration keys, the XY commands it issues, and the actual key-down/up events. It has no access to the injected pose, camera frames, encoder feedback, or key travel. Six nominal taps check the corners, center, and period. If a nominal tap fails, two nudges at the period provide extra evidence. The neural network ranks the correction profiles. At most two more taps check the highest ranked profiles on a previously missed key. The selected profile stays fixed for both later strings.

Training labels come from trying the command profiles in MuJoCo and comparing actual switch events. Extraneous presses, misses, and missing releases fail the event check. The teacher starts each tap at the commanded stage position and tests ±1 mm of extra X error to distinguish profiles tied on exact key events. The hidden keypad pose stays in the simulation harness. The learned weights remain fixed during calibration. The session changes its selected motion profile.

## Reproduce

From the project root with the MuJoCo environment and pinned hand model:

```sh
.venv/bin/python sim/train_yaw_calibration.py --output /tmp/mimic2type-yaw-calibration
.venv/bin/python sim/train_yaw_calibration.py --checkpoint results/m5/xyz-yaw-calibration/policy.json --yaw-deg 8 --x-mm 1
```

The held-out test samples up to ±10° of in-plane rotation with simultaneous X translation up to ±2 mm and Y translation up to ±0.8 mm. A separate stress set extends yaw to ±11.5° and X translation to ±3.5 mm. Both sets score `0123456789.` and `9.13750` after calibration and compare each placement with the uncorrected scripted arm. The simulator uses provisional switch forces and idealized arm transmissions. Physical use still needs switch acquisition, placement limits, and bench validation.

The teacher evaluated corrective profiles for 17 of 32 training placements. A separate demonstration with −9° rotation, −1.5 mm X translation, and +0.5 mm Y translation used nine taps and selected the −8° profile. Both follow-up strings typed exactly after calibration.

| Unseen MuJoCo placements | Scripted typing | After calibration |
| --- | ---: | ---: |
| 16 held-out placements | 30/32 | 32/32 |
| 12 stress placements | 14/24 | 24/24 |

Each placement used six to nine calibration taps. The network selected a varying X/Y profile on five placements and a uniform X shift on one. Both rotation directions were sampled. The corrections that used a yaw profile in this benchmark were for negative rotations. Replaying the saved probe and confirmation events reproduced all 28 choices.

[Trained checkpoint](policy.json) · [Per-placement event report](evaluation.json)
