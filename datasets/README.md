# Numpad datasets

Store and commit cleaned sessions under `datasets/sessions/<session-id>/trials.cleaned.jsonl`. The matching raw events, capture summary, and any optional video live under the Git-ignored `captures/<session-id>/` directory.

The first ten-digit pilot has 100 validated taps, 10 per digit. Its export includes the session ID, layout ID, intended finger per key, and calibration ID. The calibration ID for this session is null. Use the pilot to develop the data loader and test retargeting, and follow the capture guide to add more sessions. [Ten-digit pilot](sessions/20261209T070023360655Z/trials.cleaned.jsonl) · [Capture guide](../capture/README.md#5-export-clean-trials)

Camera and keypad calibrations go in `calibrations/<calibration-id>/` (`camera.json`, `keypad.json`, `keypad_overlay.jpg`, and `timing.json`). Projected fingertip tracks go next to their export as `trials.keypad.jsonl`. [Calibration guide](../capture/README.md#6-calibrate-the-camera-and-keypad)

Use the cleaned human trials as input to retargeting. The planned imitation model learns from robot servo targets produced by retargeting and simulation replay. Once you have multiple sessions, hold out whole sessions for evaluation so taps from the same recording stay in one split. [Imitation learning plan](../doc/mimic2type_plan.md#9-m5-imitation-learning)
