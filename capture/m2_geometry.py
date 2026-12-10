"""Numpad layout, calibration files, and image-to-keypad projection for M2.

Keypad frame: millimetres, origin at the center of the `5` keycap top, x toward
`6`, y toward `8` (away from the user), z up out of the keycap tops.
"""

import json
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
CALIBRATIONS = ROOT / "datasets" / "calibrations"
CAMERA_FILE = "camera.json"
KEYPAD_FILE = "keypad.json"
TIMING_FILE = "timing.json"

PITCH_MM = 19.05
# Standard 17-key numpad: (column, row, width, height) in key units, row 0 at the top.
LAYOUT = {
    "NumLock": (0, 0, 1, 1), "/": (1, 0, 1, 1), "*": (2, 0, 1, 1), "-": (3, 0, 1, 1),
    "7": (0, 1, 1, 1), "8": (1, 1, 1, 1), "9": (2, 1, 1, 1), "+": (3, 1, 1, 2),
    "4": (0, 2, 1, 1), "5": (1, 2, 1, 1), "6": (2, 2, 1, 1),
    "1": (0, 3, 1, 1), "2": (1, 3, 1, 1), "3": (2, 3, 1, 1), "Enter": (3, 3, 1, 2),
    "0": (0, 4, 2, 1), ".": (2, 4, 1, 1),
}
# MediaPipe hand landmark indices of the fingertips.
FINGERTIPS = {"thumb": 4, "index": 8, "middle": 12, "ring": 16, "little": 20}

# ChArUco board for intrinsics, sized to fit A4 landscape.
BOARD_SQUARES = (7, 5)
BOARD_MARKER_RATIO = 22 / 30
BOARD_DICTIONARY = cv2.aruco.DICT_5X5_100


def key_cell(key):
    """Return the key's cell as (x_min, x_max, y_min, y_max) in mm."""
    column, row, width, height = LAYOUT[key]
    left = (column - 1.5) * PITCH_MM
    top = (2.5 - row) * PITCH_MM
    return left, left + width * PITCH_MM, top - height * PITCH_MM, top


def key_center(key):
    x_min, x_max, y_min, y_max = key_cell(key)
    return (x_min + x_max) / 2, (y_min + y_max) / 2


def key_at(point):
    """Return the key whose cell contains the (x, y) point in mm, or None."""
    x, y = point
    for key in LAYOUT:
        x_min, x_max, y_min, y_max = key_cell(key)
        if x_min <= x < x_max and y_min <= y < y_max:
            return key
    return None


def charuco_board(square_mm):
    dictionary = cv2.aruco.getPredefinedDictionary(BOARD_DICTIONARY)
    return cv2.aruco.CharucoBoard(
        BOARD_SQUARES, square_mm, square_mm * BOARD_MARKER_RATIO, dictionary
    )


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2) + "\n")


def read_json(path):
    return json.loads(Path(path).read_text())


def calibration_dir(calibration_id):
    if not calibration_id or "/" in calibration_id or calibration_id.startswith("."):
        raise ValueError(f"invalid calibration ID {calibration_id!r}")
    return CALIBRATIONS / calibration_id


def load_camera(directory):
    data = read_json(Path(directory) / CAMERA_FILE)
    matrix = np.array(data["camera_matrix"], dtype=np.float64)
    dist = np.array(data["dist_coeffs"], dtype=np.float64)
    return data, matrix, dist


def load_keypad(directory):
    data = read_json(Path(directory) / KEYPAD_FILE)
    rotation = np.array(data["rotation_keypad_to_camera"], dtype=np.float64)
    translation = np.array(data["translation_mm"], dtype=np.float64)
    return data, rotation, translation


def project_to_image(points_mm, rotation, translation, matrix, dist):
    """Project keypad-frame points (N, 3) to pixels (N, 2)."""
    rvec, _ = cv2.Rodrigues(rotation)
    pixels, _ = cv2.projectPoints(
        np.asarray(points_mm, dtype=np.float64).reshape(-1, 1, 3), rvec, translation, matrix, dist
    )
    return pixels.reshape(-1, 2)


def image_to_keypad(pixels, rotation, translation, matrix, dist, height_mm=0.0):
    """Intersect pixel rays with the keypad plane z = height_mm.

    Returns (N, 2) keypad-frame x, y in mm. Rays that miss the plane or hit it
    behind the camera give NaN.
    """
    pixels = np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2)
    normalized = cv2.undistortPoints(pixels, matrix, dist).reshape(-1, 2)
    rays = np.column_stack([normalized, np.ones(len(normalized))])
    normal = rotation[:, 2]
    plane_point = translation + normal * height_mm
    denominator = rays @ normal
    with np.errstate(divide="ignore", invalid="ignore"):
        scale = (plane_point @ normal) / denominator
    scale[(np.abs(denominator) < 1e-12) | (scale <= 0)] = np.nan
    points = rays * scale[:, None]
    return ((points - translation) @ rotation)[:, :2]


def draw_layout(image, rotation, translation, matrix, dist, highlight=(), color=(0, 220, 255)):
    """Draw every key cell and center on an image, in place."""
    for key in LAYOUT:
        x_min, x_max, y_min, y_max = key_cell(key)
        inset = 0.5
        corners = [(x_min + inset, y_min + inset, 0), (x_max - inset, y_min + inset, 0),
                   (x_max - inset, y_max - inset, 0), (x_min + inset, y_max - inset, 0)]
        outline = project_to_image(corners, rotation, translation, matrix, dist)
        center = project_to_image([(*key_center(key), 0)], rotation, translation, matrix, dist)[0]
        shade = (0, 255, 0) if key in highlight else color
        cv2.polylines(image, [np.round(outline).astype(np.int32)], True, shade, 1, cv2.LINE_AA)
        cv2.circle(image, tuple(np.round(center).astype(int)), 2, shade, -1, cv2.LINE_AA)
        cv2.putText(image, key, tuple(np.round(center + (4, -4)).astype(int)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, shade, 1, cv2.LINE_AA)
    return image
