# Neural press retry for the full numpad

This checkpoint uses the [combined Y/Z arm and Amazing Hand model](../../../hardware/arm_yz/README.md) to type `0123456789.`. The arm controller handles raised homing, row selection, settling, and lift and release. The network acts after a nominal tap that produces no switch edge. It makes one bounded flexion correction to the active ring finger before the scripted release. A tap that already produced an event cannot trigger a retry.

The eight-hidden-unit network uses 14 inputs: the requested key, measured simulated key travel, finger flexion tracking error, and Z-axis tracking error. It can add up to 0.065 rad of flexion (about 3.7°), within the simulated joint limits. Each training example comes from replaying five corrective commands in MuJoCo from the same saved state. Successful candidates are ranked by key travel near 2.85 mm and correction size. The fitted checkpoint uses 136 examples across 36 sampled training placements, with at least 12 examples for each key. The M1 and M2 captures were unused.

## Run

From the repository root with the pinned hand worktree and the MuJoCo environment:

```sh
.venv/bin/python sim/train_arm_policy.py --checkpoint results/m5/arm-yz/policy.json --sequence '0123456789.'
.venv/bin/python sim/train_arm_policy.py --checkpoint results/m5/arm-yz/policy.json --sequence '0123456789.' --height-mm 3
.venv/bin/mjpython sim/train_arm_policy.py --checkpoint results/m5/arm-yz/policy.json --sequence '90.12' --view  # macOS
.venv/bin/python sim/train_arm_policy.py --output /tmp/mimic2type-arm-training
```

The [checkpoint](policy.json) and evaluator use the [arm model](../../../sim/arm_yz.py), the [CAD display meshes](../../../hardware/arm_yz/meshes/), and the existing hand and key collision models. The [training script](../../../sim/train_arm_policy.py) reproduces the rollouts and evaluation.

## Evaluation

The nominal checkpoint suite tests all 11 singles, all 121 ordered pairs, and three mixed-row strings. The held-out suite compares the original script, a fixed +0.0325 rad retry, and the neural retry. Each of 12 held-out scenes tests all 11 singles and two sampled mixed strings. Both corrective controllers use the same switch-event gate. Training and evaluation have distinct random seeds. Placement variation is ±1.0 mm in X/Y and −2.2 to +4.2 mm in Z, with 80–120% key stiffness, 1.8–2.25 mm actuation threshold, and 85–115% finger servo gain.

The neural controller passed **135/135** nominal trials and **156/156** held-out trials. All evaluated placements homed without switch events.

| Controller | Exact held-out trials | Missed key presses | Trials reaching at least 3.9 mm |
| --- | ---: | ---: | ---: |
| Scripted | 60/156 | 139 | 5 |
| Fixed +0.0325 rad retry | 115/156 | 60 | 5 |
| Neural retry | 156/156 | 0 | 5 |

The +3 mm demo produced one exact down/up pair per key using 11 neural retries. The measured correction range on that demo was 0.0314–0.0445 rad. See the [per-trial report](evaluation.json).

The arm transmission is idealized in MuJoCo. The policy uses analogue key travel available in simulation. Physical deployment needs hardware-observable feedback and bench validation.
