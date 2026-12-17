# Camera-free typing with an action-conditioned JEPA

## Decision

**Go directly from the existing motion planner + PPO to one JEPA-based controller in MuJoCo.** Keep the saved policy frozen as the reference. Skip separate training runs for camera-free PPO, a recurrent policy, and a direct dynamics model in the first comparison. The first question is whether predictive control makes the physical strokes cleaner or reduces corrective presses at an acceptable cost.

Use an action-conditioned joint-embedding predictive architecture (JEPA) to predict what will happen under several possible movements. Use a small model predictive controller (MPC) to choose one. **JEPA-MPC can take over the decision currently made by PPO.** The motion planner still supplies feasible trajectories and the switch routine still terminates a press. The existing PPO actor can supply training examples offline. The new controller need not call it during typing.

A standalone JEPA predicts future representations given actions. It needs a way to select actions. If “direct” means a single network evaluation that returns servo commands, that would require a policy head trained with an action objective or a policy distilled from an effective planner. Defer both. The proposed shortcut saves whole experiments, but training a predictor, collecting varied actions and scoring candidates still cost time. No typing JEPA has yet been trained or benchmarked.

## What the current controller knows

The [three-finger plan](multifinger_typing_plan.md) uses a shortened SO-ARM100, a 25° adapter, twin springs and stock shells. The arm may assist every stroke. Index types `0147`, middle types `258`, ring types `369`, and the thumb stays parked. The [interactive replay](../results/column_unified/demo.html) shows the saved controller typing `9071826354` in 17.436 simulated seconds after startup.

The [current controller](../sim/unified_columns.py) uses no images. A 47–32–10 actor makes one bounded decision per digit using current and next digits, estimated alignment, ten quantized joint positions, tracking errors and the preceding switch result. Its outputs adjust four arm angles, active finger abduction, press span, parked finger flexion and abduction, duration and arm lead. The planner also uses the alignment estimate to correct the fingertip position through a local Jacobian. The [switch routine](../sim/randomized_columns.py) polls at 10 ms intervals during the final descent, stops advancing on a detected edge and caps requested travel at 118% of the nominal span.

There are two distinct camera-free operating conditions.

- **Calibrated alignment.** A jig or one-time measurement can provide a fixed transform. The published randomized benchmark simulated an estimate using the true setup plus Gaussian errors of 0.12 mm per axis and 0.12° yaw. It does not establish that the hardware can achieve this accuracy.
- **Nominal alignment only.** The controller assumes the fixture is at its design position even when the simulated setup differs. It gets no per-setup translation or yaw correction. It still knows the nominal geometry and receives motor and keypad feedback. This is the harder test below.

## Evidence from MuJoCo

The [original PPO study](../results/column_unified/README.md) used 1,010 training taps. The saved actor passed all 100 ordered digit pairs at nominal height and again at +1 mm with known placement. It passed 100/100 taps in a 0.5 ms replay of five randomized setups. Those checks used pose estimates. The matched zero-residual controller also passed 1,000/1,000 randomized taps with estimates at 1.789 s/key. PPO shortened mean time by 2.82%. The shared motion planner and feedback already do much of the work.

### Removing the setup estimate

The additional test reused the [same actor](../results/column_unified/policy.json) and the [same 50 setups and digit strings](../results/column_unified/ppo_holdout.json) at commit `e5f3617`. After configuring each physical world, we set the estimated X, Y, Z and yaw to zero before startup. That removes the estimate from both the network and the geometric correction. No retraining occurred. This measures sensitivity of the existing policy to missing calibration.

| Metric | Noisy estimate | Nominal alignment only |
| --- | ---: | ---: |
| Correct switch sequences | 1,000/1,000 | 1,000/1,000 |
| Physically clean taps | 1,000/1,000 | 996/1,000 |
| Fully clean 20-digit runs | 50/50 | 48/50 |
| Taps with unintended contact | 0 | 4 |
| Taps requiring extra descent | 8 | 220 |
| Mean simulated seconds per key | 1.738753 | 1.766260 |
| Peak arm torque | 0.41557 N·m | 0.41430 N·m |
| Saturation steps | 0 | 0 |

A follow-up counts a tap needing one or more additional descent increments. All four failures involved the ring fingertip brushing the decimal key while pressing `3`. Only `3` registered a down/up pair. **The 99.6% clean rate clears the 99.5% numerical threshold but fails the separate zero-unintended-contact requirement.** The failures cluster in two setups. The 1,000 taps are not independent placement trials.

| Setup, one-based | Sequence | Affected strokes, one-based | Actual arm XYZ offset, mm | Keypad yaw |
| --- | --- | --- | --- | ---: |
| 30 | `13947255423606078189` | 2, 11 | −0.498, −0.509, +1.354 | −0.682° |
| 34 | `91105887534622604793` | 10, 20 | −0.145, −0.308, +1.074 | +0.751° |

The test used a 1 ms timestep and 20 continuous taps per setup, with each digit appearing twice. World seed 71102 and sequence seed 89251 reproduce the [evaluation cases](../sim/evaluate_unified.py). Translation varies by ±0.7 mm in X and Y and ±1.5 mm in Z, and yaw by ±1°. Finger gain, damping and force limits vary independently by ±10%, key stiffness by ±15%, and friction from 0.45 to 0.75. Encoders use 4,096 counts per turn and 0.25 mrad noise. The randomized 0–8 ms packet delay affects the inherited in-stroke samples. The current actor only uses digit-boundary measurements. These are simulation assumptions.

### Reproduce the nominal-alignment test

Run from the repository root. This temporarily overrides the pose at the start of each run in this Python process only. It leaves the saved evaluations untouched. For a quick diagnostic, restrict the loop to setups 30 and 34 and inspect their failures individually. The aggregate acceptance thresholds apply to the full benchmark.

```sh
PYTHONPATH=sim .venv/bin/python - <<'PY'
import hashlib
import json
import numpy as np
from evaluate_unified import OUT, cases, evaluate, summarize
from unified_columns import Unified

saved = json.loads((OUT / "ppo_holdout.json").read_text())
data = (OUT / "policy.json").read_bytes()
assert hashlib.sha256(data).hexdigest() == saved["sha256"]
net = list(map(np.array, json.loads(data)["actor"]))
original_run = Unified.run

def nominal_only(self, sequence):
    self.pose[:] = 0
    return original_run(self, sequence)

Unified.run = nominal_only
runs = []
for i, case in enumerate(cases("holdout"), 1):
    run = evaluate((net, *case))
    ref = saved["runs"][i - 1]
    assert run["world"] == ref["world"] and run["sequence"] == ref["sequence"]
    assert not any(run["pose"])
    runs.append(run)
    for failure in run["failures"]:
        print(i, failure["index"] + 1, failure["events"], failure["errors"])
print(summarize(runs))
PY
```

## What transfers from truck docking

The sibling project’s [action-conditioned JEPA study](../../truck_backer_upper/neural-jepa-results.md) compares steering controllers on 2,000 common starts. Its observation is simulator pose. It uses no camera input. JEPA forecasts the effect of candidate steering maneuvers, and MPC ranks them, executes a short segment and replans from the observed pose. Its search could look ahead 192 steps and execute up to 24 before replanning. Some candidates use the existing PPO policy for continuation.

| Truck controller | Docked | Success |
| --- | ---: | ---: |
| Docking-first PPO | 1,837 | 91.85% |
| JEPA-MPC | 1,959 | 97.95% |
| Learned pose-model MPC | 1,964 | 98.20% |
| Exact-model MPC | 1,985 | 99.25% |

JEPA-MPC gained 122 successful starts over PPO. The same search using directly predicted pose gained five more than JEPA, and known dynamics gained 26 more. This supports testing predictive search. It does not demonstrate a unique advantage for latent prediction. In the same study the distilled JEPA-MPC actor reached 90.65%, another reason to check the planner before investing in distillation.

Typing has different uncertainties. Backlash, compliance, preload, key resistance and alignment can be partly hidden. A history of commands and responses might distinguish some of them. Forecasting a short press and release also presents a narrower problem than steering a truck over a long horizon. Copy the action-conditioned comparison, then choose a horizon and action set appropriate to typing.

## What the robot could learn without vision

| Human capability | Robot counterpart |
| --- | --- |
| Spatial memory | Nominal keypad geometry, rigid registration and inverse kinematics |
| Proprioception | Timestamped arm and finger encoder positions and tracking errors |
| Resistance | Changes in tracking error and motor load or current if available |
| Confirmation of a keystroke | Key identity and down/up events from the keypad |
| Anticipation | Action-conditioned predictions of the next stroke |
| Coordination | Shared motion planner with PPO or JEPA-MPC selecting adjustments |

Potential predictions include switch closure, extra flexion, neighboring contact risk, the earliest feasible next arm movement and changes since calibration. Test whether the measurements actually carry this information. Two alignments that yield identical available histories cannot be distinguished by the encoder. A correct key event cannot certify clearance, as the four decimal brushes show. Use geometry, repeatable mounting and conservative motion bounds even with a learned model.

| Application | Expected value of JEPA | Priority |
| --- | --- | --- |
| Fixed calibrated MuJoCo setup | Low given current results | Low |
| Randomized camera-free operation | Moderate | High |
| Faster continuous typing and overlap | Moderate to high | Medium |
| Backlash and finger compliance | Potentially high | High |
| Physical keypad variation | Potentially high | High |
| Arbitrary displacement without informative sensing | Limited | Low |

These are hypotheses for evaluation. Only the PPO comparisons above have been run for typing.

## Shortest useful experiment

Compare two controllers with nominal alignment only. Keep the existing full-motion PPO controller unchanged. Give JEPA-MPC the same mechanical model, stroke generator, finger assignments, limits, switch stop and target digits. Let it use a history of signals obtainable on the prototype. Count the cost of collecting and processing those signals. This comparison measures the benefit of the whole replacement controller. It cannot isolate the effect of the embedding from the effects of history and search.

```mermaid
flowchart TD
    A[Current and next digit] --> B[Generate bounded movement candidates]
    C[Encoder, command and switch history] --> D[Encode current state]
    D --> E[JEPA predicts a future state for each candidate]
    B --> E
    E --> F[Estimate switch, clearance and timing outcomes]
    F --> G[MPC selects a feasible movement]
    G --> H[Motion planner and independent switch stop]
    H --> I[MuJoCo or physical prototype]
    I --> C
```

1. **Collect one reusable dataset.** Use the frozen PPO actor and scripted trajectories with bounded perturbations in MuJoCo. Keep the physical placement hidden from both controllers. Include repeats, long row changes, near misses, extra descents and the `3` to decimal clearance problem. Log timestamped commands, encoder readings, tracking errors, key identity and switch edges. The saved weights and aggregate evaluation JSON files lack the complete histories and alternative actions needed for this training. Generate new rollouts on training worlds. Branch from selected simulated states to compare alternative strokes under identical conditions.
2. **Train one model offline.** Encode a short causal history, digit goals and stroke phase. Condition the predictor on each candidate trajectory. Train it to match an embedding of the observed future sensor window using a stop-gradient target encoder with moving-average updates. Check for collapsed representations and verify that changing the candidate changes predictions. Train small output heads alongside it for correct closure and release, extra descent, unexpected contact and elapsed time. MuJoCo can label hidden contacts and bottoming during training and scoring. Exclude true offsets, contact flags, exact key travel and future observations from runtime inputs.
3. **Keep the first search small.** Start with one stroke of lookahead and a handful of predefined variants around the nominal planner. Vary lateral clearance, press span and approach timing first. Include the unmodified stroke. Reject infeasible commands, prioritize correct, clean operation, then prefer fewer corrections and shorter time. Execute the selected trajectory under the existing switch routine and replan at the next digit. This is a short-horizon controller with one learned decision per key. Within-stroke adaptation initially comes from the switch routine. Add another decision before final descent only if timing and forecast quality support it.
4. **Check forecasts before expensive closed-loop runs.** On reserved branches, measure whether the model ranks a clean stroke ahead of a brush, miss or bottom-out. Check errors on rare events separately. If a brush is indistinguishable from a clean press, first improve geometric clearance or sensing. Increasing network size cannot supply missing observations.
5. **Compare matched runs.** Replay the two diagnostic setups, then both 101-digit pair tours, the 1,000-tap comparison and the finer timestep check. The known failures are regression cases. Reserve fresh, untouched worlds and sequences for the final decision because the existing holdout informed the design. Split by physical setup, keep branched trajectories together and report setup-level results. Compare first strokes separately from later ones to reveal any cost of building history.

### Acceptance and cost

Require all 100 ordered pairs at nominal placement, at least 99.5% clean taps across at least 1,000 randomized taps, zero unintended contacts, zero saturation, mean typing time below 2 s/key and peak arm torque below 0.45 N·m. Track actual switch accuracy separately. Also report bottoming, key release, obstacles, joint limits, solver warnings, travel margins, extra descents, repeated-key behavior and the number of fully clean sequences.

Compare with the nominal-only PPO reference of four brushes and 220 extra-descent taps. A useful result eliminates the brushes and reduces corrective presses without sacrificing reliability or timing. Check multiple training seeds before claiming a general improvement. Report MuJoCo steps, training wall time and planning latency, including the 95th percentile and worst case on the intended host. Simulated trajectory time excludes planning overhead. A one-stroke predictive search must fit the available command schedule.

After the first pass, stress-test backlash, servo latency, finger compliance, spring preload, switch thresholds, mounting errors and slow drift. Use measured ranges as the prototype becomes available. Keep the old randomized distribution as a separate comparison.

### Experiments deferred to save effort

The original broader study remains useful if the two-controller test leaves a specific question open.

| Controller | When to use it |
| --- | --- |
| Motion planner + PPO | Frozen baseline now |
| Camera-free retrained PPO | If the missing pose inputs appear to cause a training distribution mismatch |
| PPO + GRU history | If history seems useful but candidate search costs too much |
| Direct dynamics or outcome predictor | If we need to isolate the value of JEPA under identical search |
| PPO + JEPA | If the actor is still useful for proposing actions or a learned risk check is sufficient |
| JEPA-MPC | First new controller, with the shared motion planner and no runtime PPO dependency |

A cheaper practical fix may be a small adjustment to the ring finger path for `3`. Check it against the same two setups before attributing a clearance improvement to learning. If mechanical registration and that adjustment already meet the prototype goals, there is little reason to deploy extra inference solely for this failure.

## Hardware prototype

Proceed with a rigid shared base, repeatable keypad locating features and an initial calibration of keytop height and wrist geometry. Retain the camera mount as an option. The controller should function with the camera disconnected. The [earlier placement sweep](multifinger_typing_plan.md#placement-sensitivity) illustrates the sensitivity to height and wrist dimensions on the earlier controller.

Log commanded and measured motor positions, timestamps, tracking errors and actual keypad down/up events. Verify whether load or current telemetry is available at a useful rate. Measure switch reporting latency, debounce and release behavior before relying on simulated stop timing. Check physical clearance independently during commissioning, especially ring on `3` and index–middle separation on `1` and `4`. The latter shells touched during exploratory PPO training.

Start with the existing bounded motion and feedback routine. Run the predictor in observation mode on real logs before allowing it to choose movements. Compare predicted outcomes with measured ones, retain independent limits and stop handling, and decline uncertain moves for inspection or recalibration. A model that has only seen simulated contacts cannot establish hardware clearance or real servo capacity. Keep training exploration in simulation.
