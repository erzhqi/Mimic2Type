# Neural press correction for the three-column arm

The first simulation target is reliable switch closure when vertical placement
changes. The [policy](../../sim/train_column_policy.py) leaves the arm poses,
finger assignments, parking, and release timing in the existing controller.
There is no camera input, calibration keystroke or reset between taps.

## Reproduce

Run in the project environment from the repository root. The saved model
is ready for inference. Offsets move the arm base relative to the keypad in mm.

```sh
.venv/bin/python sim/train_column_policy.py run --offset 0 0 1 --sequence 9071826354
.venv/bin/python sim/train_column_policy.py train
.venv/bin/python sim/train_column_policy.py benchmark
.venv/bin/python sim/train_column_policy.py controls
.venv/bin/python sim/train_column_policy.py verify
```

Use `refit` to train on the saved samples without regenerating rollouts.
The benchmark and controls record failures as data. Verification fails on
any unsuccessful sequence. The fixed controller remains the default in
`sim/validate_columns.py`.

## Controller

[Training](samples.json) runs the fixed controller on `0123456789` at nine
Z offsets from −1.5 to +1.5 mm. For each of the 90 taps the teaching target
is (2.75 mm − peak travel) / 6.5 mm. The denominator approximates travel
per unit of commanded stroke. This is supervised regression with an approximate
target. No reinforcement learning or direct optimization of collision risk
was used.

The [model](model.json) takes ten one-hot digit inputs and six tracking
errors from the active finger's two motors at 150, 170 and 190 ms of descent.
Errors are command minus position in milliradians, centred on the nominal
training trace for that digit and divided by five. Eight tanh units predict
a scalar adjustment limited to ±18% of the nominal flex stroke. The command
ramps for another 100 ms and holds for 70 ms. Total press time stays at
360 ms. The policy sees neither the true offset nor key travel at inference.

## Results

[Five continuous runs per controller](benchmark.json) used `9071826354`.
Four placements were held out from training. The nominal placement was
seen in training with a different sequence. Counts include the same contact,
event and saturation gates as the scripted controller.

| Arm offset X, Y, Z in mm | Fixed | Linear | Neural |
| --- | ---: | ---: | ---: |
| 0, 0, 0 | 10 | 10 | 10 |
| 0, 0, +1 | 5 | 10 | 10 |
| 0, 0, −1 | 10 | 10 | 10 |
| +0.5, −0.5, +1.35 | 0 | 9 | 9 |
| −0.5, +0.5, −1.35 | 9 | 10 | 10 |
| Total clean taps | 34/50 | 49/50 | 49/50 |
| Mean absolute error from 2.75 mm | 0.745 mm | 0.209 mm | 0.189 mm |

Both feedback controllers brushed the decimal key while pressing 3 in
the higher combined offset case. The network has a small depth advantage.
It has yet to demonstrate a reliability advantage over the linear model.

At 1 ms the network passed all 100 ordered pairs in one 101-tap sequence
both [at nominal placement](pairs.json) and [raised by 1 mm](raised_pairs.json).
Each took 309.882 simulated seconds excluding startup. Peak arm torque was
0.414 N·m with no saturation. [Rounding motor positions](controls.json) to
4096 counts per turn passed 30/30 taps across nominal and ±1 mm Z.
Keeping the new timing and forcing the correction to zero passed only
1/10 at +1 mm.

The [0.5 ms check](raised_fine.json) passed ten digits at +1 mm but the
shallowest press fell from 2.61 to 2.10 mm, close to the 2 mm switch
threshold. Next, randomize feedback delay, motor gains, timestep and
switch force. Test on new placements and longer sequences before using
a learned lateral adjustment to address adjacent-key contact. Compare
again against the linear controller. Speed optimization is separate.
