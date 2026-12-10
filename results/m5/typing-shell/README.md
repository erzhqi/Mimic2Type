# Typing-shell neural press correction

This checkpoint is for the provisional MuJoCo layout with digits `1`–`5`. The scripted controller still supplies the lift, approach, press, and release poses. After a nominal tap that produced no switch edges, a neural network with eight hidden units predicts a correction to the active finger's flexion. The input is the requested digit, simulated switch state and key travel, and the motor tracking error. The correction is capped at ±0.065 rad and the command stays inside the modeled actuator ranges.

The training labels come from trying five bounded corrections in MuJoCo and ranking them by exact switch events, travel near 2.9 mm, and size of the correction. Training does not use webcam demonstrations. Key travel is a simulator measurement. The physical numpad supplies switch events, so deploying this policy would require a comparable travel measurement or retraining with hardware-observable inputs.

## Reproduce

Run from the project root with the MuJoCo environment and pinned Amazing Hand worktree set up. Use a separate output directory to retain the checked-in checkpoint and report.

```sh
.venv/bin/python sim/train_typing_policy.py --output /tmp/mimic2type-typing-train
.venv/bin/python sim/train_typing_policy.py --checkpoint results/m5/typing-shell/policy.json --sequence 12235
```

The benchmark compares the original scripted press, a fixed +0.0325 rad correction, and the learned correction. Both corrective controllers use the same switch-edge gate. It uses all five singles and all 25 pairs at the nominal mount. On each held-out simulated placement it tests five singles and three strings of lengths 3, 4, and 5. Training and evaluation use different random seeds. Each placement samples ±1.25 mm horizontally, ±3.5 mm vertically, 75–130% of nominal key stiffness, a 1.8–2.25 mm actuation threshold, and 80–120% of nominal servo gain. These perturbations are simulator assumptions.

The checkpoint was fitted to 138 examples from 30 training placements. All controllers passed 30/30 nominal trials.

| Controller | Exact trials across 16 held-out placements | Missed presses | Trials reaching at least 3.9 mm |
| --- | ---: | ---: | ---: |
| Scripted | 93/128 | 71 | 26 |
| Fixed retry | 128/128 | 0 | 26 |
| Neural retry | 128/128 | 0 | 26 |

Both retry methods eliminated the misses on this benchmark. The learned correction matched the fixed retry. See the [checkpoint](policy.json) and [per-trial results](evaluation.json).

Each typing trial starts after the simulated homing motion. The report records homing events separately. The network acts during the press phase and the homing path still needs work.
