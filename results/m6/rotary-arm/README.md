# Rotary arm reinforcement learning

This experiment trains a neural press-depth controller for the [compact rotary arm](../../../hardware/arm_3r/README.md). MuJoCo loads 14 meshes from the assembled CAD preview and uses moving-part convex hulls for additional desk, keypad case, and keycap contacts. The arm inertia, servo torque limits, shoulder spring, and fingertip dynamics use the existing simulation parameters. The imported CAD meshes follow the three articulated hinge frames.

## What the policy learns

The neural policy selects one of eight bounded **arm press depths** for each key. Scripted inverse kinematics drives base yaw, shoulder pitch, and elbow pitch to position, lower, and retract the ring fingertip. The hand servos hold the same preset finger pose throughout calibration and typing. Independent finger motion and finger selection remain outside the learned policy.

The neural network has one hidden layer of 32 units. One-step Q-learning fits the expected reward of each depth from exploratory MuJoCo taps. The reward favors the exact requested key-down and key-up, penalizes wrong switches and obstacle contact, and discourages deep motion and excessive simulated switch travel.

After raised startup, the calibration routine probes `5` at increasing depth until it reads one exact press and release, with up to four probes. The policy observes which probe succeeded, the commanded height when that switch first closed, and the requested key's nominal coordinates. The simulator withholds the true keypad pose and raw key travel from the policy. Raw travel is used for the training reward and evaluation. Calibration events are excluded from typing scores.

## Results

The 1 ms training run used 2,400 exploratory taps across 200 placements and covered all 11 keys. The 16 held-out placements were independently sampled from the same ranges of ±1 mm horizontal offset per axis, −3.5 to +2.5 mm height error, and ±2° in-plane rotation. Each test string included all 11 keys in a shuffled order.

| Method | Exact strings | Exact keys before abort | Typing taps at or above 3.95 mm of travel |
| --- | ---: | ---: | ---: |
| Fixed depth | 13/16 | 143/176 | 69 |
| Calibrated switch rule | 16/16 | 176/176 | 0 |
| Neural RL | 16/16 | 176/176 | 0 |

The calibrated rule selects the shallowest available depth at least 0.9 mm below the commanded height at first switch closure. Both calibrated methods used one to three probes per placement. Each passed the nominal string and all four repeated placements at the finer 0.5 ms step with zero bottom-outs. The learned policy matched the calibrated rule on these measures. Its peak shoulder and elbow torques across the 1 ms held-out typing trials were 0.311 and 0.327 N·m, with zero saturated steps.

The learned action changes press depth. Larger horizontal or rotated remounts that require lateral correction, and any hardware use, still need validation.

## Reproduce

Use the project's MuJoCo environment and pinned Amazing Hand worktree, with Trimesh 5.2.4 installed for the CAD import.

```sh
.venv/bin/python sim/train_rotary_policy.py
.venv/bin/python sim/train_rotary_policy.py --checkpoint results/m6/rotary-arm/policy.json --sequence '0123456789.' --height-mm -2 --yaw-deg 1.5
.venv/bin/mjpython sim/train_rotary_policy.py --checkpoint results/m6/rotary-arm/policy.json --sequence '90.12' --height-mm -2 --view
```

The first command trains and evaluates the policy. The second types a full string after probing a keypad mounted 2 mm low and rotated 1.5°. The third opens the passive viewer on macOS. [Checkpoint](policy.json) · [Evaluation data](evaluation.json) · [Training and evaluation source](../../../sim/train_rotary_policy.py)

Add `--stock-shell` to a checkpoint replay to use the original Pollen finger shells. The replay uses the stock fingertip reference and runs a fresh switch calibration. With the stock shell this checkpoint passed the nominal string and 15 of the 16 original held-out placements at 1 ms. [Stock-shell checks and the remaining case contact](../../../doc/rotary_arm_simulation.md#original-pollen-fingertip)

To reproduce the saved evaluation from the checkpoint, write the new report to a separate directory:

```sh
.venv/bin/python sim/train_rotary_policy.py --checkpoint results/m6/rotary-arm/policy.json --output /tmp/rotary-arm-evaluation
```
