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

## 6. Calibrate the camera and keypad

Calibration files live in `datasets/calibrations/<calibration-id>/` and are committed with the dataset. Use a new ID whenever the camera, its resolution, or its focus changes, or after the numpad is moved. Pass the ID to the collector with `--calibration-id` so the export records it.

1. **Print the board.** Print the image at 100% scale on A4 and glue it to something flat and stiff. Measure one square with a ruler. It should be about 36 mm.

   ```bash
   .venv/bin/python capture/calibrate_camera.py --print-board board.png
   ```

2. **Calibrate the intrinsics.** Use the capture camera at its capture position and focus. Hold the board in view and move it slowly across the whole image: center, edges, corners, near, far, and tilted up to about 45°. The tool adds a view whenever the board is somewhere new and stops at 30 views. Aim for an RMS below 1 px and full coverage; the tool warns otherwise.

   ```bash
   .venv/bin/python capture/calibrate_camera.py --calibration-id desk-20261210 --square-mm 36.0
   ```

3. **Place fiducials.** Print four ArUco markers and cut them out with a white border. Tape them flat on the desk around the numpad, near its corners and outside where the hand moves. Measure the height of the keycap tops above the desk.

   ```bash
   .venv/bin/python capture/calibrate_camera.py --print-markers markers.png
   ```

4. **Register the keypad.** With the camera and numpad in their capture positions, click the center of each prompted keycap top. The default keys are spread over the whole pad. A tight cluster leaves the camera tilt poorly constrained. The tool solves the keypad pose and maps the visible markers onto the desk plane.

   ```bash
   .venv/bin/python capture/register_keypad.py --calibration-id desk-20261210 --camera 0 \
     --marker-height-mm -12
   ```

   Replace `-12` with minus the measured keycap height. Use `--image` or `--video FILE --frame N` to register from a saved frame instead. Open `keypad_overlay.jpg` and check that every outline sits on its keycap. The reprojection RMS should be a few pixels at most.

   The keypad frame is in millimetres, with its origin at the center of the `5` keycap top, x toward `6`, y toward `8`, and z up. The layout in `capture/m2_geometry.py` is a standard 17-key numpad on the 19.05 mm grid. Edit `LAYOUT` if your numpad differs.

5. **Re-register after a move.** If the camera or numpad moved but the markers stayed put relative to the numpad, re-solve the pose from the markers alone. This copies `camera.json` from the source calibration.

   ```bash
   .venv/bin/python capture/register_keypad.py --calibration-id desk-20261211 --camera 0 \
     --from-markers desk-20261210
   ```

## 7. Check camera-to-key timing

Record a short session with video, export it, and step through the frames around each key edge:

```bash
.venv/bin/python capture/collect_numpad.py --keys 4 5 6 --fingers index middle ring \
  --quota 5 --save-video --calibration-id desk-20261210 --layout-id timing-check
.venv/bin/python capture/check_timing.py captures/<session-id>
```

For a down edge, press Space on the first frame where the keycap is visibly pressed. For an up edge, mark the first frame where it is visibly back at rest. Use Left and Right (or A and D) to step, S to skip an edge you can't see, and Esc to save. Light the keycaps well and use a view where the pressed keycap stays visible next to the finger.

The tool writes `timing.json` with `offset_ns = key event time - capture time of the marked frame`, and the median per edge type. The offset combines exposure delay, USB polling, debounce, and event handling. One mark is only accurate to one frame (33 ms at 30 fps), so mark at least 15 edges. The median then has a few milliseconds of uncertainty.

## 8. Project fingertips onto the keypad

```bash
.venv/bin/python capture/project_trials.py \
  datasets/sessions/<session-id>/trials.cleaned.jsonl
```

The tool uses the export's calibration ID, or `--calibration-id`. It writes `trials.keypad.jsonl` next to the export. For every frame, the file has the five fingertips in keypad millimetres and a weight. The weight is 1 from key-down to key-up, shifted by the `timing.json` offsets and padded by `--margin-ms`. Outside that window it decays with `--decay-ms`, and frames without landmarks get 0. The projection assumes the fingertip landmark is on the keycap plane, which only holds near contact. If the landmark sits above the contact point, set `--tip-height-mm`.

The header reports how often the assigned fingertip projected onto the pressed key at key-down, and the median offset from each key center. A low rate or offsets of half a key or more point to a calibration problem, a moved camera, or a different finger than the one assigned. A small consistent offset per finger is expected, because MediaPipe's fingertip landmark is at the tip, not at the pad that presses.
