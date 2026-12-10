"""Register the numpad pose in the camera image.

Click mode (first setup): click the centers of a few keycap tops in one camera
frame. The tool solves the keypad pose from those points and the 19.05 mm
grid, and maps any ArUco fiducials (DICT_4X4_50) visible in the same frame into
the keypad frame.

Marker mode (later sessions): --from-markers CALIBRATION_ID re-solves the pose
from those mapped fiducials alone, after the camera or numpad moved.

Both write keypad.json and keypad_overlay.jpg into
datasets/calibrations/<calibration-id>/. camera.json must exist there already
(from calibrate_camera.py), except in marker mode, which copies it from the
source calibration.
"""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import shutil

import cv2
import numpy as np

import m2_geometry as geo


# Spread over the whole pad: a tight cluster leaves the tilt poorly constrained.
DEFAULT_KEYS = ["NumLock", "-", "7", "9", "5", "1", "3", "0", ".", "Enter"]
# The shell and argparse treat "-=..." as an option, so allow names for symbol keys.
KEY_ALIASES = {"minus": "-", "plus": "+", "star": "*", "slash": "/", "dot": "."}
MARKER_DICTIONARY = cv2.aruco.DICT_4X4_50
WINDOW = "Mimic2Type keypad registration"


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration-id", required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--image", type=Path, help="Still frame from the capture camera")
    source.add_argument("--video", type=Path, help="Capture video; see --frame")
    source.add_argument("--camera", type=int, help="Grab a frame from this webcam")
    parser.add_argument("--frame", type=int, default=0, help="Frame index in --video")
    parser.add_argument("--keys", nargs="+", default=DEFAULT_KEYS, choices=geo.LAYOUT,
                        help="Keys to click, at least four, not all in one line")
    parser.add_argument("--points", nargs="+", metavar="KEY=X,Y",
                        help="Pixel coordinates of keycap centers instead of clicking. "
                             "Use minus, plus, star, slash, or dot for symbol keys")
    parser.add_argument("--marker-height-mm", type=float,
                        help="Height of the marker surface minus the keycap tops, measured with a "
                             "ruler (negative when the markers lie on the desk below the keycaps)")
    parser.add_argument("--from-markers", metavar="CALIBRATION_ID",
                        help="Solve the pose from fiducials mapped in this calibration")
    parser.add_argument("--force", action="store_true", help="Overwrite an existing keypad.json")
    args = parser.parse_args()
    if args.from_markers and args.points:
        parser.error("--from-markers and --points are exclusive")
    return args


def read_frame(args):
    if args.image:
        image = cv2.imread(str(args.image))
        if image is None:
            raise SystemExit(f"Could not read {args.image}")
        return image, str(args.image)
    if args.video:
        video = cv2.VideoCapture(str(args.video))
        video.set(cv2.CAP_PROP_POS_FRAMES, args.frame)
        ok, image = video.read()
        video.release()
        if not ok:
            raise SystemExit(f"Could not read frame {args.frame} of {args.video}")
        return image, f"{args.video}#{args.frame}"
    camera = cv2.VideoCapture(args.camera)
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    image = None
    for _ in range(30):  # Let exposure settle.
        ok, frame = camera.read()
        if ok:
            image = frame
    camera.release()
    if image is None:
        raise SystemExit(f"Camera {args.camera} returned no frames")
    return image, f"camera {args.camera}"


def parse_points(items):
    points = {}
    for item in items:
        try:
            key, xy = item.split("=", 1)
            x, y = (float(value) for value in xy.split(","))
        except ValueError:
            raise SystemExit(f"Could not parse {item!r}; use KEY=X,Y")
        key = KEY_ALIASES.get(key, key)
        if key not in geo.LAYOUT:
            raise SystemExit(f"Unknown key {key!r}")
        points[key] = (x, y)
    return points


def click_points(image, keys):
    points = {}
    state = {"pending": None}

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            state["pending"] = (float(x), float(y))

    cv2.namedWindow(WINDOW)
    cv2.setMouseCallback(WINDOW, on_mouse)
    index = 0
    while index < len(keys):
        if state["pending"] is not None:
            points[keys[index]] = state["pending"]
            state["pending"] = None
            index += 1
            continue
        preview = image.copy()
        for key, (x, y) in points.items():
            cv2.drawMarker(preview, (int(x), int(y)), (0, 255, 0), cv2.MARKER_CROSS, 16, 1)
            cv2.putText(preview, key, (int(x) + 6, int(y) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        if index < len(keys):
            text = f"Click the center of keycap {keys[index]} | Backspace: undo | Esc: cancel"
            cv2.putText(preview, text, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow(WINDOW, preview)
        key = cv2.waitKey(20) & 0xFF
        if key == 27:
            raise SystemExit("Cancelled")
        if key == 8 and index > 0:
            index -= 1
            points.pop(keys[index], None)
    cv2.destroyWindow(WINDOW)
    return points


def solve_pose(object_points, image_points, matrix, dist):
    object_points = np.asarray(object_points, dtype=np.float64)
    image_points = np.asarray(image_points, dtype=np.float64)
    planar = np.allclose(object_points[:, 2], object_points[0, 2])
    flags = cv2.SOLVEPNP_IPPE if planar else cv2.SOLVEPNP_SQPNP
    ok, rvec, tvec = cv2.solvePnP(object_points, image_points, matrix, dist, flags=flags)
    if not ok:
        raise SystemExit("Could not solve the keypad pose")
    rvec, tvec = cv2.solvePnPRefineLM(object_points, image_points, matrix, dist, rvec, tvec)
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, matrix, dist)
    residuals = np.linalg.norm(projected.reshape(-1, 2) - image_points, axis=1)
    rotation, _ = cv2.Rodrigues(rvec)
    if rotation[2, 2] > 0:
        # The keypad's +z (up) should point toward the camera.
        raise SystemExit("Solved pose faces away from the camera. Check the clicked key order.")
    return rotation, tvec.reshape(3), residuals


def detect_markers(image):
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(MARKER_DICTIONARY))
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2).astype(np.float64) for i, c in zip(ids.reshape(-1), corners)}


def map_markers(markers, height_mm, rotation, translation, matrix, dist):
    """Return each marker's four corners in the keypad frame (mm).

    The corners are intersected with the plane z = height_mm. A single small
    marker's own pose is too uncertain in depth to place it reliably.
    """
    mapped = {}
    for marker_id, pixels in markers.items():
        xy = geo.image_to_keypad(pixels, rotation, translation, matrix, dist, height_mm)
        if not np.isnan(xy).any():
            mapped[str(marker_id)] = np.column_stack([xy, np.full(4, height_mm)]).round(3).tolist()
    return mapped


def main():
    args = parse_args()
    directory = geo.calibration_dir(args.calibration_id)
    output = directory / geo.KEYPAD_FILE
    if output.exists() and not args.force:
        raise SystemExit(f"{output} exists. Use --force to replace it.")
    if args.from_markers:
        source = geo.calibration_dir(args.from_markers)
        if source != directory:
            if (directory / geo.CAMERA_FILE).exists() and not args.force:
                raise SystemExit(f"{directory / geo.CAMERA_FILE} exists. Use --force to replace it.")
            directory.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source / geo.CAMERA_FILE, directory / geo.CAMERA_FILE)
    camera, matrix, dist = geo.load_camera(directory)
    image, source_name = read_frame(args)
    size = [image.shape[1], image.shape[0]]
    if size != camera["image_size"]:
        raise SystemExit(f"Frame is {size[0]}x{size[1]} but the camera was calibrated at "
                         f"{camera['image_size'][0]}x{camera['image_size'][1]}")
    markers = detect_markers(image)

    record = {"schema": "mimic2type.keypad.v1", "calibration_id": args.calibration_id,
              "created": datetime.now(timezone.utc).isoformat(timespec="seconds"),
              "source": source_name, "image_size": size,
              "frame": "origin at the 5 keycap top center, x toward 6, y toward 8, z up, mm",
              "pitch_mm": geo.PITCH_MM}
    if args.from_markers:
        reference, _, _ = geo.load_keypad(geo.calibration_dir(args.from_markers))
        known = {int(k): np.array(v) for k, v in reference.get("markers", {}).items()}
        common = sorted(set(known) & set(markers))
        if len(common) < 2:
            raise SystemExit(f"Found markers {sorted(markers)}; need two or more of {sorted(known)}")
        objects = np.concatenate([known[i] for i in common])
        pixels = np.concatenate([markers[i] for i in common])
        rotation, translation, residuals = solve_pose(objects, pixels, matrix, dist)
        record.update(method="markers", reference_calibration=args.from_markers, markers_used=common,
                      markers=reference["markers"], marker_height_mm=reference.get("marker_height_mm"))
    else:
        if args.points:
            points = parse_points(args.points)
        else:
            points = click_points(image, args.keys)
        if len(points) < 4:
            raise SystemExit("Give at least four keycap centers")
        keys = list(points)
        objects = [(*geo.key_center(key), 0.0) for key in keys]
        rotation, translation, residuals = solve_pose(objects, [points[k] for k in keys], matrix, dist)
        record.update(method="clicked_key_centers",
                      clicked={key: list(points[key]) for key in keys})
        if markers and args.marker_height_mm is not None:
            record.update(marker_height_mm=args.marker_height_mm, markers=map_markers(
                markers, args.marker_height_mm, rotation, translation, matrix, dist))
        elif markers:
            print(f"Found markers {sorted(markers)} but no --marker-height-mm, so they are not mapped.")

    distance = float(np.linalg.norm(translation))
    pixel_mm = distance / camera["camera_matrix"][0][0]
    record.update(
        rotation_keypad_to_camera=rotation.tolist(), translation_mm=translation.tolist(),
        reprojection_px={"rms": float(np.sqrt(np.mean(residuals ** 2))), "max": float(residuals.max())},
        camera_distance_mm=distance, approx_mm_per_px=pixel_mm,
        camera_tilt_deg=float(np.degrees(np.arccos(min(1.0, -rotation[2, 2])))),
    )
    geo.write_json(output, record)

    overlay = geo.draw_layout(image.copy(), rotation, translation, matrix, dist)
    for pixels in markers.values():
        cv2.polylines(overlay, [np.round(pixels).astype(np.int32)], True, (255, 0, 255), 2)
    cv2.imwrite(str(directory / "keypad_overlay.jpg"), overlay, [cv2.IMWRITE_JPEG_QUALITY, 85])
    print(f"Saved {output}. Reprojection RMS {record['reprojection_px']['rms']:.2f} px "
          f"(about {record['reprojection_px']['rms'] * pixel_mm:.1f} mm), camera {distance:.0f} mm away, "
          f"tilted {record['camera_tilt_deg']:.0f} deg from vertical.")
    if "markers" in record and record["method"] != "markers":
        print(f"Mapped markers {sorted(record['markers'], key=int)} for --from-markers.")
    print(f"Check {directory / 'keypad_overlay.jpg'}: every outline should sit on its keycap.")


if __name__ == "__main__":
    main()
