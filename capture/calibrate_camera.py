"""Calibrate webcam intrinsics with a printed ChArUco board.

Print the board with --print-board, measure one printed square with a ruler,
then run with --square-mm. The tool keeps views that add a new board position,
size, or tilt, and calibrates once it has enough. It writes camera.json into
datasets/calibrations/<calibration-id>/.
"""

import argparse
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

import m2_geometry as geo


CAPTURE_SIZE = (1280, 720)  # Same request as collect_numpad.py.
MIN_CORNERS = 12
TARGET_VIEWS = 30
MIN_VIEWS = 12
NOVELTY = 0.06
GRID = 4


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--print-board", type=Path, metavar="PNG",
                        help="Write a printable board image (A4 landscape at 300 dpi) and exit")
    parser.add_argument("--print-markers", type=Path, metavar="PNG",
                        help="Write four 30 mm keypad fiducials (ArUco DICT_4X4_50, IDs 0-3) and exit")
    parser.add_argument("--calibration-id", help="Folder name under datasets/calibrations/")
    parser.add_argument("--square-mm", type=float, help="Measured side of one printed square")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--camera", type=int, default=0)
    source.add_argument("--video", type=Path, help="Use a recorded video instead of the webcam")
    parser.add_argument("--views", type=int, default=TARGET_VIEWS)
    parser.add_argument("--headless", action="store_true", help="No preview window")
    parser.add_argument("--force", action="store_true", help="Overwrite an existing camera.json")
    args = parser.parse_args()
    printing = args.print_board or args.print_markers
    if not printing and (args.calibration_id is None or args.square_mm is None):
        parser.error("give --print-board or --print-markers, or --calibration-id with --square-mm")
    if args.square_mm is not None and not 5 <= args.square_mm <= 100:
        parser.error("--square-mm should be between 5 and 100")
    if args.views < MIN_VIEWS:
        parser.error(f"--views must be at least {MIN_VIEWS}")
    return args


def print_board(path):
    # 7 x 5 squares of 36 mm fit A4 landscape (297 x 210 mm) with margins.
    board = geo.charuco_board(36.0)
    dpmm = 300 / 25.4
    size = (int(round(297 * dpmm)), int(round(210 * dpmm)))
    margin = int(round((size[1] - 5 * 36 * dpmm) / 2))
    image = board.generateImage(size, marginSize=margin)
    cv2.imwrite(str(path), image)
    print(f"Wrote {path}. Print at 100% scale on A4, glue it flat, and measure one square.")


def print_markers(path):
    dpmm = 300 / 25.4
    marker = int(round(30 * dpmm))
    gap = int(round(20 * dpmm))
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    sheet = np.full((2 * marker + 3 * gap, 2 * marker + 3 * gap), 255, np.uint8)
    for marker_id in range(4):
        row, column = divmod(marker_id, 2)
        y, x = gap + row * (marker + gap), gap + column * (marker + gap)
        sheet[y:y + marker, x:x + marker] = cv2.aruco.generateImageMarker(dictionary, marker_id, marker)
        cv2.putText(sheet, f"ID {marker_id}", (x, y + marker + gap // 2), cv2.FONT_HERSHEY_SIMPLEX,
                    2, 0, 4)
    cv2.imwrite(str(path), sheet)
    print(f"Wrote {path}. Print at 100% scale (300 dpi), cut out the markers, and keep the white border.")


def descriptor(corners, size):
    points = corners.reshape(-1, 2)
    width, height = size
    hull = cv2.convexHull(points.astype(np.float32))
    (_, _), (w, h), angle = cv2.minAreaRect(hull)
    return np.array([
        points[:, 0].mean() / width, points[:, 1].mean() / height,
        np.sqrt(cv2.contourArea(hull)) / width, min(w, h) / max(w, h, 1e-6),
        np.sin(np.radians(2 * angle)) * 0.5,
    ])


def coverage(views, size):
    cells = np.zeros((GRID, GRID), dtype=bool)
    for _, image_points in views:
        for x, y in image_points.reshape(-1, 2):
            cells[min(int(y / size[1] * GRID), GRID - 1), min(int(x / size[0] * GRID), GRID - 1)] = True
    return float(cells.mean())


def collect(args, board):
    detector = cv2.aruco.CharucoDetector(board)
    if args.video:
        source = cv2.VideoCapture(str(args.video))
    else:
        source = cv2.VideoCapture(args.camera)
        source.set(cv2.CAP_PROP_FRAME_WIDTH, CAPTURE_SIZE[0])
        source.set(cv2.CAP_PROP_FRAME_HEIGHT, CAPTURE_SIZE[1])
    if not source.isOpened():
        raise SystemExit("Could not open the camera or video.")
    views, descriptors = [], []
    size = None
    try:
        while len(views) < args.views:
            ok, image = source.read()
            if not ok:
                break
            if size is None:
                size = (image.shape[1], image.shape[0])
            elif size != (image.shape[1], image.shape[0]):
                raise SystemExit("Frame size changed during calibration.")
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            corners, ids, _, _ = detector.detectBoard(gray)
            status = "Move the board: vary position, distance, and tilt"
            if ids is not None and len(ids) >= MIN_CORNERS:
                current = descriptor(corners, size)
                if not descriptors or min(np.abs(d - current).max() for d in descriptors) > NOVELTY:
                    object_points, image_points = board.matchImagePoints(corners, ids)
                    views.append((object_points, image_points))
                    descriptors.append(current)
                    status = "View added"
            if not args.headless:
                preview = image.copy()
                if ids is not None:
                    cv2.aruco.drawDetectedCornersCharuco(preview, corners, ids)
                text = f"{status} | views {len(views)}/{args.views} | Esc: finish early"
                cv2.putText(preview, text, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.imshow("Mimic2Type camera calibration", preview)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
    finally:
        source.release()
        if not args.headless:
            cv2.destroyAllWindows()
    return views, size


def calibrate(views, size):
    object_points = [view[0].astype(np.float32) for view in views]
    image_points = [view[1].astype(np.float32) for view in views]
    rms, matrix, dist, rvecs, tvecs = cv2.calibrateCamera(object_points, image_points, size, None, None)
    errors = []
    for objects, pixels, rvec, tvec in zip(object_points, image_points, rvecs, tvecs):
        projected, _ = cv2.projectPoints(objects, rvec, tvec, matrix, dist)
        errors.append(float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=2)))))
    return float(rms), matrix, dist.reshape(-1), errors


def main():
    args = parse_args()
    if args.print_board or args.print_markers:
        if args.print_board:
            print_board(args.print_board)
        if args.print_markers:
            print_markers(args.print_markers)
        return
    directory = geo.calibration_dir(args.calibration_id)
    path = directory / geo.CAMERA_FILE
    if path.exists() and not args.force:
        raise SystemExit(f"{path} exists. Use --force to replace it.")
    board = geo.charuco_board(args.square_mm)
    views, size = collect(args, board)
    if len(views) < MIN_VIEWS:
        raise SystemExit(f"Only {len(views)} usable views. Need at least {MIN_VIEWS}.")
    rms, matrix, dist, errors = calibrate(views, size)
    covered = coverage(views, size)
    geo.write_json(path, {
        "schema": "mimic2type.camera.v1", "calibration_id": args.calibration_id,
        "created": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "source": str(args.video) if args.video else f"camera {args.camera}",
        "image_size": list(size), "camera_matrix": matrix.tolist(), "dist_coeffs": dist.tolist(),
        "rms_px": rms, "views": len(views), "per_view_rms_px": errors, "coverage": covered,
        "board": {"squares": list(geo.BOARD_SQUARES), "square_mm": args.square_mm,
                  "marker_mm": args.square_mm * geo.BOARD_MARKER_RATIO, "dictionary": "DICT_5X5_100"},
    })
    print(f"Saved {path}: {len(views)} views at {size[0]}x{size[1]}, RMS {rms:.3f} px, "
          f"coverage {covered:.0%}, fx {matrix[0, 0]:.1f} fy {matrix[1, 1]:.1f}")
    if rms > 1.0:
        print("Warning: RMS above 1 px. Check that the board is flat and the square size is right.")
    if covered < 0.75:
        print("Warning: the board missed parts of the image. Recalibrate with views near the edges and corners.")


if __name__ == "__main__":
    main()
