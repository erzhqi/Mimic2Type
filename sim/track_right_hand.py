"""Run the pinned Pollen tracker with right-hand-only calibration and output.

With `--output`, it writes `tracker.jsonl` with the calibration offsets and the
capture time of every frame whose fingertips it sends. Each sent message
carries `frame` and `t_capture_ns` metadata so the simulation log can join it.
"""

import argparse
from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
import sys
import time

import cv2
from dora import Node
import numpy as np
import pyarrow as pa


WINDOW = "Mimic2Type right-hand tracking"
RIGHT_TIPS = [f"r_tip{i}" for i in range(1, 5)]


class TrackerLog:
    def __init__(self, directory):
        self.file = None
        if directory is not None:
            directory.mkdir(parents=True, exist_ok=True)
            self.file = open(directory / "tracker.jsonl", "w", encoding="utf-8")
            self.write({"src": "header", "schema": "mimic2type.m1.v1", "t_ns": time.monotonic_ns(),
                        "t_wall_ns": time.time_ns(), "hand": "right", "camera_flip": "horizontal",
                        "tips": RIGHT_TIPS})

    def write(self, record):
        if self.file is not None:
            self.file.write(json.dumps(record, separators=(",", ":")) + "\n")

    def calibration(self, calibration, skipped):
        self.write({"src": "tracker_calibration", "t_ns": time.monotonic_ns(),
                    "x_offsets": [float(x) for x in calibration.x_offsets], "skipped": skipped})
        if self.file is not None:
            self.file.flush()

    def sent(self, frame, t_capture_ns, hand):
        self.write({"src": "cam", "t_ns": time.monotonic_ns(), "frame": frame,
                    "t_capture_ns": t_capture_ns,
                    "tips": {tip: [float(v) for v in hand[tip]] for tip in RIGHT_TIPS if tip in hand}})

    def close(self):
        if self.file is not None:
            self.file.close()


def run(tracker, node, camera, hands, log):
    calibration = None
    frame_index = -1
    unused_left_calibration = tracker.CalibResult()
    collecting = False
    history = []
    print("Show your open right palm to the camera. Press Space to calibrate or Q to skip.")
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] == "ERROR":
            raise RuntimeError(event["error"])
        if event["type"] != "INPUT" or event["id"] != "tick":
            continue

        ok, frame = camera.read()
        t_capture_ns = time.monotonic_ns()
        frame_index += 1
        if not ok:
            raise RuntimeError("Camera did not return a frame. Check the connection and camera access.")
        corrections = {"r": calibration, "l": unused_left_calibration} if calibration is not None else None
        frame, right, _ = tracker.process_img(hands, cv2.flip(frame, 1), corrections)
        tracking = calibration is not None

        if tracking:
            if right is not None:
                corrected = tracker.apply_calibration(right, calibration, "r")
                node.send_output("r_hand_pos", pa.array(corrected),
                                 {"frame": frame_index, "t_capture_ns": t_capture_ns})
                log.sent(frame_index, t_capture_ns, corrected[0])
            message = "Right-hand tracking | Q: quit"
        elif collecting:
            if right is not None and all(tip in right[0] for tip in RIGHT_TIPS):
                history.append([right[0][tip][0] for tip in RIGHT_TIPS[:3]])
            else:
                history.clear()
            message = f"Hold your right palm open | {len(history)}/{tracker.CALIB_FRAMES}"
            if len(history) == tracker.CALIB_FRAMES:
                calibration = tracker.CalibResult(x_offsets=np.mean(history, axis=0).tolist())
                print(f"Right-hand calibration complete. X offsets {calibration.x_offsets}")
                log.calibration(calibration, skipped=False)
        else:
            message = "Open your right palm | Space: calibrate | Q: skip"

        tracker._draw_text_bg(frame, message, (16, 32), font_scale=0.6)
        cv2.imshow(WINDOW, frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            if tracking:
                break
            if calibration is None:
                calibration = tracker.CalibResult()
                print("Right-hand calibration skipped. Using default offsets.")
                log.calibration(calibration, skipped=True)
        elif key == ord(" ") and calibration is None:
            collecting = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tracker", type=Path, help="Pollen HandTracking/main.py")
    parser.add_argument("--output", type=Path, help="Recording directory")
    args = parser.parse_args()
    spec = spec_from_file_location("pollen_hand_tracking", args.tracker)
    tracker = module_from_spec(spec)
    sys.modules[spec.name] = tracker
    spec.loader.exec_module(tracker)

    node = Node()
    log = TrackerLog(args.output)
    camera = cv2.VideoCapture(0)
    try:
        if not camera.isOpened():
            raise RuntimeError("Could not open the webcam. Check camera access for the launching app.")
        with tracker.mp_hands.Hands(
            model_complexity=0, max_num_hands=1,
            min_detection_confidence=0.5, min_tracking_confidence=0.5,
        ) as hands:
            run(tracker, node, camera, hands, log)
    finally:
        log.close()
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
