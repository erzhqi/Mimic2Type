# Three-finger typing with randomized dynamics

[Controller and training code](../../sim/randomized_columns.py) · [Training data](train.json) · [Weights](model.json)

## Reproduction

Run from the project root in the simulation environment. Each command uses
the existing column adapter, stock fingers, twin springs and continuous
actuator control. Use the saved weights directly with the first command.

```sh
.venv/bin/python sim/randomized_columns.py run --mode tuned-switch --z 1 --sequence 9071826354
.venv/bin/python sim/randomized_columns.py train
.venv/bin/python sim/randomized_columns.py baseline
.venv/bin/python sim/randomized_columns.py test
.venv/bin/python sim/randomized_columns.py switch
.venv/bin/python sim/randomized_columns.py holdout
.venv/bin/python sim/randomized_columns.py verify --mode neural
.venv/bin/python sim/randomized_columns.py verify --mode neural-switch
```

Use `fit` to refit both regressors from the saved training data. The
comparison sweeps record failed taps as data. The run and verify commands
exit nonzero on failed trials. The first neural baseline reads the
[previous model](../column_policy/model.json). The original scripted
controller remains available through [validate_columns.py](../../sim/validate_columns.py).

## What was trained

Seed 32151 generates 24 setups, each with a continuous `0123456789`
sequence. Half use 1 ms steps and half use 0.5 ms. The training set
contains 240 attempted taps including misses and bottom-outs. The following
ranges are simulation assumptions. Each setup draws one value per parameter
and keeps it fixed for the run.

| Parameter | Training and randomized test range |
| --- | --- |
| Arm translation relative to key 5 | ±0.7 mm X and Y independently, stratified ±1.5 mm Z |
| Keypad yaw | ±1° |
| Finger proportional gain, damping and force limit | Independent multipliers from 0.9 to 1.1 |
| Key spring stiffness and associated preload | Common multiplier from 0.85 to 1.15 |
| Sliding friction coefficient at finger and key | 0.45 to 0.75 |
| Motor feedback | 0–8 ms timestamped delay, 0.25 mrad Gaussian noise, 4096 counts per turn |

The new stroke reaches 82% of nominal flexion in 190 ms and holds for
70 ms. Five observations use the latest available timestamped setpoint
and encoder values at 150, 190, 220, 240 and 260 ms. Each contains two
finger motor errors and wrist pitch error. The 25 inputs comprise those
15 errors centred per digit and scaled per channel, plus the ten-way digit
indicator. The hidden layer has 12 tanh units. A linear regressor uses
the same inputs.

L-BFGS fits the network to the difference between 2.75 mm and observed
peak travel. A 6.5 mm per full stroke approximation converts predicted
travel error into a flexion correction limited to ±18% of the nominal
stroke. No true offsets, key travel or randomized dynamics enter the
policy. The new stroke adds 70 ms per tap before any extra motion.
The original scripted and first neural controllers keep their prior timing.

The optional switch loop polls at 10 ms intervals with one interval of
feedback delay. It stops advancing on any switch edge. If no edge arrives
after the commanded press and hold, it adds up to thirteen 1.5% increments
without exceeding 118% total stroke. It never releases and retries.
A stray contact, extra edge, saturation or bottom-out still fails validation.
The fixed-switch control uses the same new stroke and switch logic with
zero learned correction.

## Tuning and scoring

The initial penalty of 0.55 gave poor generalization. The [second fit](tuned.json)
selects an L2 penalty from 0.55, 2, 5, 10 and 20. Six folds each exclude
four complete training setups. The normalization is fitted again in each
fold. A penalty of 10 reduced mean absolute prediction error from 0.419
to 0.375 mm on the held-out training folds. This prediction error measures
the supervised targets. The table below measures actual simulated travel.

```sh
.venv/bin/python sim/randomized_columns.py tune
.venv/bin/python sim/randomized_columns.py retest
.venv/bin/python sim/randomized_columns.py tuned-holdout
.venv/bin/python sim/randomized_columns.py verify --mode tuned-switch
.venv/bin/python sim/randomized_columns.py verify --mode fixed-switch
.venv/bin/python sim/score_randomized_columns.py > results/column_randomized/summary.json
```

## Evaluation design

- **Comparison.** Seed 15321, five new worlds, each at 1 and 0.5 ms.
  Run `9071826354` in each, for 100 taps per controller. These worlds were
  used to diagnose failures and develop the switch loop. The first model
  was trained on height changes only. The two new fits use identical data.
- **Holdout.** Seed 47531, six additional worlds and a new order
  `3841059267`, three runs at each timestep. All use switch feedback.
  The fixed variant uses the same 82% approach with no learned residual.
- **Long sequences.** Two 101-tap runs cover all 100 digit transitions
  including repeats at nominal height and with the arm raised 1 mm.
  Both use nominal dynamics, 1 ms steps, 5 ms motor feedback delay and
  noisy, quantized encoders. These runs compare the initial randomized
  fit before and after adding switch feedback, plus fixed and tuned strokes
  with switch feedback.

The simulator checks every stroke and transition. Clean taps require the
right switch edges and fingertip with no unintended contacts, bottom-outs
or saturation. Complete runs additionally check startup, joint margin and
simulator warnings. The [score script](../../sim/score_randomized_columns.py)
checks matched settings, ordered pairs and the saved per-tap events.

## Results

The [summary](summary.json) counts actual contacts as well as switch events.
The comparison includes the [scripted and earlier neural baselines](baseline.json),
[initial randomized fits](benchmark.json), [switch-assisted runs](switch.json)
and [retuned runs](retest.json). Depth error is mean absolute deviation
from 2.75 mm across all attempts.

| Controller | Clean taps / 100 | Clean sequences / 10 | Depth error (mm) |
| --- | ---: | ---: | ---: |
| Scripted | 92 | 8 | 0.476 |
| Earlier neural | 91 | 5 | 0.448 |
| New linear | 98 | 8 | 0.304 |
| New neural | 91 | 4 | 0.413 |
| Tuned neural | 98 | 8 | 0.284 |
| Linear with switch feedback | 100 | 10 | 0.298 |
| Neural with switch feedback | 100 | 10 | 0.328 |
| Tuned neural with switch feedback | 100 | 10 | 0.287 |

### Six additional setups

[Original feedback comparison](holdout.json) and [tuned feedback comparison](tuned_holdout.json)
with the same motion timing, noise seeds and switch logic.

| Stroke with switch feedback | Clean taps / 60 | Clean sequences / 6 | Extra advances needed (taps) |
| --- | ---: | ---: | ---: |
| Fixed | 60 | 6 | 10 |
| Linear | 59 | 5 | 0 |
| Neural | 58 | 4 | 0 |
| Tuned neural | 59 | 5 | 0 |

The tuned policy closed all switches correctly but brushed the decimal
key while typing 3 at the 0.5 ms timestep. The arm offset was approximately
(+0.19, +0.14, +0.59) mm with −0.15° keypad yaw. The linear policy
also brushed the decimal key there. This additional set is small, so it
does not establish a reliable ranking between the controllers.

### Ordered pairs

| Controller | Clean taps / 202 | Taps needing extra descent | Seconds per tap |
| --- | ---: | ---: | ---: |
| [Initial randomized neural fit](neural_pairs.json) | 190 | — | 3.138 |
| [Fixed with switch feedback](fixed-switch_pairs.json) | 202 | 91 | 3.194 |
| [Initial fit with feedback](neural-switch_pairs.json) | 202 | 17 | 3.147 |
| [Tuned fit with feedback](tuned-switch_pairs.json) | 202 | 2 | 3.139 |

The tuned controller passed without unexpected contacts, bottom-outs
or saturated steps. Peak arm torque was 0.414 N·m. Both the fixed and
tuned switch controllers passed all ordered pairs. The learned correction
reduced extra descents and saved about 1.7% of typing time across the two
runs. It did not improve holdout reliability. Keep the fixed switch loop
as the reliability reference and target the ring finger's clearance at
3 before expanding the learned controller to more axes.
