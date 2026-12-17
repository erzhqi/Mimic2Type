# Unified three-finger controller

## Interactive replay

Open [demo.html](demo.html) locally in a browser. The [preview](preview.png)
shows the ring finger pressing 9. This is one continuous, validated run of
9071826354 with the saved PPO actor, nominal placement and switch feedback.
All ten taps passed in 17.436 s after startup. Select any digit to replay
that stroke alone. Peak press jumps to maximum travel. The blue finger and
amber target are render highlights. Green indicates an observed switch closure.

The [generator](../../sim/demo_unified.py) records joint positions every
millisecond and renders two views at 25 fps plus exact switch edges, peak
travel and stroke endpoints. The HTML contains the frames and telemetry
and works offline. Running a different sequence requires regenerating the
replay. Use a separate output path to preserve the reference demo.

```sh
.venv/bin/python sim/demo_unified.py
.venv/bin/python sim/demo_unified.py --sequence 112358 --output /tmp/typing.html
```

## Results

| Evaluation | Clean taps | Seconds per digit | Peak arm torque | Extra descents |
| --- | ---: | ---: | ---: | ---: |
| [PPO, randomized](ppo_holdout.json) | 1000/1000 | 1.739 | 0.41557 N·m | 8 |
| [Zero residual, matched](zero_holdout.json) | 1000/1000 | 1.789 | 0.40692 N·m | 12 |
| [PPO, both pair tours](ppo_pairs.json) | 202/202 | 1.732 | 0.41419 N·m | 0 |
| [PPO, finer timestep](ppo_fine.json) | 100/100 | 1.739 | 0.39431 N·m | 0 |

All groups had zero unexpected contacts and zero saturation. PPO shortened
typing time in all 50 matched setups, saving 2.82% overall at the cost of
0.00865 N·m higher peak torque. Both controllers had perfect observed
reliability. Most of the speed gain over the earlier 3.194 s/key pair study
comes from the shared trajectory changes. Randomized PPO key travel ranged
from 2.0026 to 3.0864 mm. The low end warrants further testing with larger
pose errors and measured switch thresholds.

During training, 1,008 of 1,010 exploratory taps passed. Index and middle
proximal shells touched once on 4 and once on 1. Keep exploration disabled
for inference. These results cover one training seed and 50 randomized
setups with correlated taps within a setup. Hardware reliability remains open.

## Reproduce in MuJoCo

Run from the project root with the existing simulation environment. The first
command uses the [saved actor](policy.json). Training replaces that file.

```sh
.venv/bin/python sim/evaluate_unified.py --sequence 9071826354
.venv/bin/python sim/test_unified.py
.venv/bin/python sim/train_unified.py
.venv/bin/python sim/evaluate_unified.py
.venv/bin/python sim/evaluate_unified.py --zero --groups holdout
```

Training and evaluation take a `--workers` count (default 5). Each worker
copies a fresh scene for each sequence. There are no resets between digits.
The benchmark returns a nonzero exit code if a group fails. Reports include
the actor file hash, the world parameters, estimated pose, sequence, worst
torque, travel range and any failed taps. Times exclude startup.

## Motion and feedback

The [controller](../../sim/unified_columns.py) retains the short arm, 25°
adapter, springs and stock shells. Index covers 0147, middle 258 and ring
369. The thumb stays parked. The initial park angles bias each finger toward
its own column. The arm begins moving before the active finger approaches,
then both finish the move together. Cubic trajectories retain the existing
arm and motor command speed limits.

For each digit, a local fingertip Jacobian maps the estimated translation
and keypad yaw into four arm corrections. The pose estimate is fixed for
one sequence. In the final stage and randomized evaluation we add independent
Gaussian errors with standard deviations of 0.12 mm per axis and 0.12° of yaw.
These are assumptions about calibration accuracy. No camera images are used.

One 47–32–10 tanh network acts once per digit. It receives current and next
digit indicators, estimated pose, ten quantized joint measurements and
their tracking errors, and the previous switch result. Its bounded outputs
adjust four arm angles, active abduction, press span, shared park flexion
and abduction, motion duration and arm lead. The existing
[switch routine](../../sim/randomized_columns.py) handles the final descent
and stops advancement on a detected edge. It retains the 118% cap.
The actor gets no key travel, collision flags or true dynamics parameters.
Joint observations at the digit boundary include noise and quantization.
The randomized packet delay applies to the inherited in-stroke samples,
which the unified actor ignores. Switch polling uses the inherited fixed
10 ms interval.

## Training and evaluation

[NumPy PPO](../../sim/train_unified.py) uses seed 741, separate actor and
critic networks, Gaussian exploration (standard deviation 0.32 before tanh),
a 0.2 ratio clip, discount 0.9 and GAE parameter 0.8. Each batch receives
five optimization passes. The reward penalizes time, deviation from 2.75 mm
travel, large actions, failed taps and episode peak torque above 0.45 N·m.
The fixed curriculum carries the same weights and Adam state through all stages.

| Stage | Updates | Digits per sequence | Training taps |
| --- | ---: | ---: | ---: |
| Nominal single digits | 2 | 1 | 40 |
| Nominal pairs and repeats | 3 | 2 | 90 |
| Random placement and dynamics | 4 | 4 | 160 |
| Full speed | 4 | 6 | 240 |
| Noisy pose | 6 | 8 | 480 |

The [evaluation](../../sim/evaluate_unified.py) uses deterministic actions.
Two continuous 101-digit tours each cover every ordered digit pair, including
repeats. The second tour raises the base 1 mm. Both use exact pose estimates.
The randomized comparison uses 50 new setups (seed 71102) from the
[previous study's ranges](../column_randomized/README.md) and 20 digits
per setup (seed 89251), with each digit appearing twice. The zero-action
control retains identical kinematics, pose estimates, parking, overlap and
switch feedback. Five setups are replayed at 0.5 ms to check sensitivity to
the standard 1 ms integration step. They count separately from the holdout.

A clean tap requires exactly one intended down/up pair, expected contact
only, no bottoming and no saturation. Each pair tour and the fine-step
recheck require all taps clean. The randomized threshold is 99.5%.
Every group also requires zero unexpected contacts, no saturation, valid
startup and joint margins, no solver warnings or obstacle collisions,
peak arm torque below 0.45 N·m and mean time below 2 seconds per digit.
