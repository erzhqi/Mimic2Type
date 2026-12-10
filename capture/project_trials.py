"""Project fingertips from cleaned trials into the numpad plane.

Reads a trials.cleaned.jsonl export and a calibration (camera.json and
keypad.json, plus timing.json if present). For each frame it undistorts the
five MediaPipe fingertips and intersects their camera rays with the keycap-top
plane. It writes keypad-frame x, y in mm, a per-frame weight, and a check of
where the assigned fingertip was at each key-down.

The projection assumes the fingertip is on the plane. That holds near contact,
so the weight is 1 from key-down to key-up (shifted to camera time with the
measured offsets) and decays outside it. Frames without landmarks get weight 0.
"""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

import m2_geometry as geo


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, help="trials.cleaned.jsonl")
    parser.add_argument("--calibration-id", help="Default: the export's calibration ID")
    parser.add_argument("--output", type=Path, help="Default: trials.keypad.jsonl beside the input")
    parser.add_argument("--tip-height-mm", type=float, default=0.0,
                        help="Height of the fingertip landmark above the keycap tops at contact")
    parser.add_argument("--margin-ms", type=float, default=33.0,
                        help="Full weight this long before key-down and after key-up")
    parser.add_argument("--decay-ms", type=float, default=100.0,
                        help="Gaussian width of the weight outside the contact window")
    parser.add_argument("--force", action="store_true")
    return parser.parse_args()


def load_trials(path):
    with open(path, encoding="utf-8") as stream:
        manifest = json.loads(next(stream))
        if manifest.get("schema") != "mimic2type.trials.v1":
            raise SystemExit(f"{path} is not a mimic2type.trials.v1 export")
        return manifest, [json.loads(line) for line in stream if line.strip()]


def contact_windows(trial, offsets):
    """Return (down, up) camera-time pairs for each press, relative to the trial origin."""
    downs = [e["t_ns"] - offsets["down"] for e in trial["key_events"] if e["state"] == "down"]
    ups = [e["t_ns"] - offsets["up"] for e in trial["key_events"] if e["state"] == "up"]
    return list(zip(downs, ups))


def weight(t_ns, windows, margin_ns, decay_ns):
    distance = min(max(down - margin_ns - t_ns, t_ns - up - margin_ns, 0.0) for down, up in windows)
    return float(np.exp(-0.5 * (distance / decay_ns) ** 2))


def interpolate(times, points, t_ns):
    """Linearly interpolate (N, 2) points at t_ns, using only tracked neighbors."""
    valid = [i for i, p in enumerate(points) if p is not None]
    before = [i for i in valid if times[i] <= t_ns]
    after = [i for i in valid if times[i] >= t_ns]
    if not before or not after:
        return None, None
    a, b = before[-1], after[0]
    gap = times[b] - times[a]
    if a == b:
        return points[a], 0.0
    fraction = (t_ns - times[a]) / gap
    point = (1 - fraction) * np.asarray(points[a]) + fraction * np.asarray(points[b])
    return point.tolist(), float(gap)


def main():
    args = parse_args()
    manifest, trials = load_trials(args.trials)
    calibration_id = args.calibration_id or manifest.get("calibration_id")
    if not calibration_id:
        raise SystemExit("The export has no calibration ID; pass --calibration-id")
    directory = geo.calibration_dir(calibration_id)
    camera, matrix, dist = geo.load_camera(directory)
    keypad, rotation, translation = geo.load_keypad(directory)
    size = [manifest["camera"]["width"], manifest["camera"]["height"]]
    if size != camera["image_size"] or size != keypad["image_size"]:
        raise SystemExit(f"Capture is {size}, calibration is camera {camera['image_size']} "
                         f"and keypad {keypad['image_size']}")
    offsets = {"down": 0.0, "up": 0.0}
    timing = None
    if (directory / geo.TIMING_FILE).exists():
        timing = geo.read_json(directory / geo.TIMING_FILE)
        for state in offsets:
            if timing.get(state):
                offsets[state] = timing[state]["median_ns"]
    else:
        print("No timing.json; key edges are used without a camera offset.")

    output = args.output or args.trials.with_name("trials.keypad.jsonl")
    if output.exists() and not args.force:
        raise SystemExit(f"{output} exists. Use --force to replace it.")
    margin_ns, decay_ns = args.margin_ms * 1e6, args.decay_ms * 1e6
    width, height = size
    fingers = list(geo.FINGERTIPS)
    indices = [geo.FINGERTIPS[f] for f in fingers]

    records, checks = [], []
    for trial in trials:
        windows = contact_windows(trial, offsets)
        times, tips, frames = [], [], []
        for frame in trial["frames"]:
            times.append(frame["t_ns"])
            landmarks = frame["image_landmarks"]
            if landmarks is None:
                tips.append(None)
                frames.append({"frame": frame["frame"], "t_ns": frame["t_ns"], "tips_mm": None, "weight": 0.0})
                continue
            pixels = [(landmarks[i][0] * width - 0.5, landmarks[i][1] * height - 0.5) for i in indices]
            points = geo.image_to_keypad(pixels, rotation, translation, matrix, dist, args.tip_height_mm)
            projected = {f: (None if np.isnan(p).any() else [round(float(v), 3) for v in p])
                         for f, p in zip(fingers, points)}
            tips.append(projected)
            frames.append({"frame": frame["frame"], "t_ns": frame["t_ns"], "tips_mm": projected,
                           "weight": round(weight(frame["t_ns"], windows, margin_ns, decay_ns), 4)})

        presses = []
        for (key, finger), (down, _) in zip(zip(trial["keys"], trial["fingers"]), windows):
            track = [None if t is None else t[finger] for t in tips]
            point, gap = interpolate(times, track, down)
            hit = geo.key_at(point) if point is not None else None
            center = geo.key_center(key)
            error = None if point is None else float(np.hypot(point[0] - center[0], point[1] - center[1]))
            press = {"key": key, "finger": finger, "camera_t_ns": down, "tip_mm": point,
                     "interpolation_gap_ns": gap, "key_under_tip": hit, "distance_to_center_mm": error}
            presses.append(press)
            checks.append(press)
        records.append({"trial": trial["trial"], "keys": trial["keys"], "fingers": trial["fingers"],
                        "presses": presses, "frames": frames})

    located = [c for c in checks if c["tip_mm"] is not None]
    by_key = defaultdict(list)
    for check in located:
        by_key[check["key"]].append(check)
    distances = [c["distance_to_center_mm"] for c in located]
    summary = {
        "schema": "mimic2type.keypad_tracks.v1", "session_id": manifest["session_id"],
        "source": args.trials.name, "calibration_id": calibration_id,
        "frame": keypad["frame"], "fingertip_landmarks": geo.FINGERTIPS,
        "keypad_reprojection_px": keypad["reprojection_px"], "camera_rms_px": camera["rms_px"],
        "timing_offsets_ns": offsets, "timing_session": timing and timing["session_id"],
        "tip_height_mm": args.tip_height_mm, "weight": {"margin_ms": args.margin_ms, "decay_ms": args.decay_ms},
        "presses": len(checks), "presses_located": len(located),
        "assigned_tip_on_pressed_key": sum(c["key_under_tip"] == c["key"] for c in located),
        "median_distance_to_center_mm": float(np.median(distances)) if distances else None,
        "per_key": {
            key: {"presses": len(items),
                  "on_key": sum(c["key_under_tip"] == key for c in items),
                  "median_offset_mm": np.round(np.median(
                      [np.subtract(c["tip_mm"], geo.key_center(key)) for c in items], axis=0), 2).tolist()}
            for key, items in sorted(by_key.items())
        },
    }
    with output.open("w", encoding="utf-8") as stream:
        for record in (summary, *records):
            stream.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")
    on_key = summary["assigned_tip_on_pressed_key"]
    print(f"Saved {output}. At key-down, the assigned fingertip projected onto the pressed key in "
          f"{on_key}/{len(located)} presses; median distance to key center "
          f"{summary['median_distance_to_center_mm'] or float('nan'):.1f} mm.")
    for key, item in summary["per_key"].items():
        print(f"  {key}: {item['on_key']}/{item['presses']} on key, median offset {item['median_offset_mm']} mm")


if __name__ == "__main__":
    main()
