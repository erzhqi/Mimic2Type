# Record numpad demonstrations

The collector records a human hand and prompts individual keys or ordered pairs. Use the webcam and USB numpad on the same computer. Bring the real keypad and a stable palm rest so the hand geometry is repeatable.

## 1. Install

Run these commands from the Mimic2Type repository root. If the M1 environment already exists, skip the first command.

```bash
uv venv --python /opt/homebrew/bin/python3.12 .venv
uv pip install --python .venv/bin/python -r capture/requirements.txt
```

On Linux, use `uv venv --python 3.12 .venv` for the first command. Start from a desktop terminal. On macOS, allow the launching app to use the Camera if prompted.

## 2. Check one key

Mount the webcam above or at an oblique angle. Include the fingertips, palm, and the full keypad in frame. Put fiducials around the keypad if you plan to project the tracks into its plane. Connect the numpad and enable Num Lock if it has one.

```bash
.venv/bin/python capture/collect_numpad.py --keys 5 --fingers middle --quota 3
```

1. Keep the capture window focused. Before starting, tap and release **5 on the USB numpad**. Check that the status shows `Detected keypad 5 up`. The top number row does not count. If the numpad is silent, check Num Lock and the device's mode. Use `--camera 1` if the wrong webcam opens.
2. Check that the landmark overlay follows the intended hand as it approaches the key. Use `--hand left` for a left-handed demonstration.
3. Release all keys and press **Space**. Rest the palm, wait for the prompt, then approach, press once, release, and return to rest. The next prompt appears automatically.
4. **Space** pauses and **Esc** saves and exits. Returning to the desktop or another window pauses the session. Check the live landmark overlay during the three taps, then confirm the accepted count in `summary.json`.

## 3. Run a balanced session

List the physical keys from your layout followed by the intended finger for each key in the same order. This is an example mapping. Match the mapping and palm position to the planned robot geometry.

```bash
.venv/bin/python capture/collect_numpad.py \
  --keys 4 5 6 0 --fingers index middle ring thumb \
  --quota 10 --layout-id four-key-pilot
```

Run this twice with a short break and set the palm back on the fixture at the start of each session. That gives 20 accepted taps per key if both sessions finish. For a first larger dataset, aim for four sessions of 15 accepted taps per key. Reserve an entire session for evaluation.

For the ten-digit pilot, use the index finger for `0`, `1`, `4`, and `7`. The middle finger covers `2`, `5`, and `8`, and the ring finger covers `3`, `6`, and `9`.

```bash
.venv/bin/python capture/collect_numpad.py \
  --keys 0 1 2 3 4 5 6 7 8 9 \
  --fingers index index middle ring index middle ring index middle ring \
  --quota 3 --layout-id ten-digit-pilot
```

Once the isolated taps look good, switch to ordered pairs. This example collects three accepted takes for each of the 16 transitions, including repeats such as `5 5`.

```bash
.venv/bin/python capture/collect_numpad.py \
  --keys 4 5 6 0 --fingers index middle ring thumb \
  --mode pairs --quota 3 --layout-id four-key-pilot
```

In pairs mode, follow the same palm position throughout a pair. Release the first key before moving to the second. The collector shuffles each round, keeps raw rejected attempts, and prompts for unfinished quotas in later rounds. If you stop early, the partial session is saved and the next invocation starts a new session.

## 4. Check the files

Each run creates a timestamped folder under `captures/`. Use `--output /path/to/folder` to choose another location. Pass `--calibration-id ID` to associate a saved calibration with the run.

| File | What it contains |
| --- | --- |
| `events.jsonl` | Session and camera metadata, trial prompts, keypad down/up events, and trial outcomes. Landmark records are saved only for accepted trials, from 0.5 seconds before the first key-down to 0.5 seconds after the last key-up. Each record includes a trial number, timestamp, source frame index, and all 21 image and estimated world landmarks when tracked. |
| `summary.json` | Counts per key or pair, rejected outcomes, and whether the quota was met. |
| `video.avi` | Optional continuous webcam video. Add `--save-video` for a short calibration or troubleshooting session. |

A trial counts when all prompted keys go down and up in order with no extra press, camera frames cover the clip, and the selected hand is tracked near the switch edges. The check uses whole-hand detection. Inspect the live preview to confirm that the assigned fingertip is visible and the intended finger was used. Key events identify the actual switch, and the finger listed in the prompt is an assignment.

Join records by trial number and align them by their JSONL timestamps. The collector writes accepted landmark clips after it evaluates each trial. It timestamps key events when the focused UI dequeues them and camera frames when OpenCV returns them. Save a short video if you need to re-run landmark detection, locate fiducials, or check camera-to-key timing by eye. The optional AVI uses a nominal frame rate. [Pygame key events](https://www.pygame.org/docs/ref/event.html) · [MediaPipe Hands](https://mediapipe.readthedocs.io/en/latest/solutions/hands.html)

## 5. Export clean trials

Pass the session's `events.jsonl` to the exporter from the repository root. Use the matching [dataset session directory](../datasets/README.md) for the cleaned export.

```bash
session_id=20261209T070023360655Z
mkdir -p "datasets/sessions/$session_id"
.venv/bin/python capture/clean_session.py "captures/$session_id/events.jsonl" \
  --output "datasets/sessions/$session_id/trials.cleaned.jsonl"
```

Set `session_id` to the folder name printed by the collector. This example uses the first ten-digit pilot, whose cleaned export is already in place. Use a new output filename to regenerate the same session. Without `--output`, the exporter writes alongside the capture.

The first line records session metadata and counts. Each following line contains one verified trial with its keys, intended fingers, key edges, and camera landmarks. The first key-down in each trial is time zero, and timestamps stay in nanoseconds. Rejected or inconsistent trials are excluded, with counts and validation failures recorded in the header. Missing landmarks stay `null` so a retargeting step can distinguish a tracking dropout from a measured position.

Commit the cleaned export under `datasets/sessions/` so collaborators can use the same data for retargeting. Keep the source recordings under `captures/`. Camera-to-keypad projection requires a corresponding camera calibration. An export with a null calibration ID contains the original landmark coordinates.
