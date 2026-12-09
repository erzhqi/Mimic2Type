"""Run the pinned Pollen tracker with right-hand-only calibration and output."""

from importlib.util import module_from_spec, spec_from_file_location
import sys

import cv2
from dora import Node
import numpy as np
import pyarrow as pa


WINDOW = "Mimic2Type right-hand tracking"
RIGHT_TIPS = [f"r_tip{i}" for i in range(1, 5)]


def run(tracker, node, camera, hands):
    calibration = None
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
        if not ok:
            raise RuntimeError("Camera did not return a frame. Check the connection and camera access.")
        corrections = {"r": calibration, "l": unused_left_calibration} if calibration is not None else None
        frame, right, _ = tracker.process_img(hands, cv2.flip(frame, 1), corrections)
        tracking = calibration is not None

        if tracking:
            if right is not None:
                corrected = tracker.apply_calibration(right, calibration, "r")
                node.send_output("r_hand_pos", pa.array(corrected))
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
        elif key == ord(" ") and calibration is None:
            collecting = True


def main():
    spec = spec_from_file_location("pollen_hand_tracking", sys.argv[1])
    tracker = module_from_spec(spec)
    sys.modules[spec.name] = tracker
    spec.loader.exec_module(tracker)

    node = Node()
    camera = cv2.VideoCapture(0)
    try:
        if not camera.isOpened():
            raise RuntimeError("Could not open the webcam. Check camera access for the launching app.")
        with tracker.mp_hands.Hands(
            model_complexity=0, max_num_hands=1,
            min_detection_confidence=0.5, min_tracking_confidence=0.5,
        ) as hands:
            run(tracker, node, camera, hands)
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
