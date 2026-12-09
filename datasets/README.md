# Numpad datasets

Store cleaned sessions under `datasets/sessions/<session-id>/trials.cleaned.jsonl`. The matching raw events, capture summary, and any optional video live under `captures/<session-id>/`. Both data directories are local and ignored by Git.

The first ten-digit pilot has 100 validated taps, 10 per digit. Its export includes the session ID, layout ID, intended finger per key, and calibration ID. The calibration ID for this session is null. The pilot can be used to develop the data loader and test retargeting. Use the [capture guide](../capture/README.md#5-export-clean-trials) to add more sessions.

Use the cleaned human trials as input to retargeting. The planned imitation model learns from robot servo targets produced by retargeting and simulation replay. Once you have multiple sessions, hold out whole sessions for evaluation so taps from the same recording stay in one split. [Imitation learning plan](../doc/mimic2type_plan.md#9-m5-imitation-learning)
