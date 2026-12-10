"""Measure the offset between camera frames and keypad events by eye.

Record a short session with --save-video, then step through the frames around
each key edge of the accepted trials. For a down edge, mark the first frame
where the keycap is visibly pressed. For an up edge, mark the first frame where
it is visibly back at rest. The offset for an edge is

    offset_ns = key event t_ns - marked frame t_capture_ns

so a key edge maps to camera time t_ns - offset_ns. The tool writes the marks
and the median offsets to timing.json in the calibration directory.

Keys: Left/Right or A/D step one frame, Space marks, S skips the edge,
Backspace returns to the previous edge, Esc saves and quits.
"""

import argparse
from collections import defaultdict
from datetime import datetime, timezone
import json
from pathlib import Path

import numpy as np

import m2_geometry as geo


WINDOW_NS = 300_000_000
LEFT_KEYS = {81, 2424832, 65361, ord("a")}
RIGHT_KEYS = {83, 2555904, 65363, ord("d")}


def load_edges(events_path):
    """Return the session header, frame times by index, and accepted key edges."""
    with open(events_path, encoding="utf-8") as stream:
        header = json.loads(next(stream))
        frames, keys, results = {}, defaultdict(list), {}
        for line in stream:
            record = json.loads(line)
            if record.get("src") == "cam":
                frames[record["frame"]] = record["t_capture_ns"]
            elif record.get("src") == "key" and record.get("trial") is not None:
                keys[record["trial"]].append(record)
            elif record.get("phase") == "result":
                results[record["trial"]] = record
    edges = []
    for trial, result in sorted(results.items()):
        if result["outcome"] != "accepted":
            continue
        for key in sorted(keys[trial], key=lambda r: r["t_ns"]):
            edges.append({"trial": trial, "key": key["key"], "state": key["state"], "t_ns": key["t_ns"]})
    return header, frames, edges


def window_frames(frames, t_ns):
    return [index for index in sorted(frames) if abs(frames[index] - t_ns) <= WINDOW_NS]


def summarize(marks, frame_period_ns):
    stats = {}
    for state in ("down", "up"):
        offsets = np.array([m["offset_ns"] for m in marks if m["state"] == state], dtype=np.float64)
        if len(offsets) == 0:
            stats[state] = None
            continue
        median = float(np.median(offsets))
        stats[state] = {
            "n": int(len(offsets)), "median_ns": median, "mean_ns": float(offsets.mean()),
            "mad_ns": float(np.median(np.abs(offsets - median))),
            "min_ns": float(offsets.min()), "max_ns": float(offsets.max()),
            # Marks are quantized to one frame, so a single mark is uncertain by about one period.
            "standard_error_ns": float(max(offsets.std(ddof=1) if len(offsets) > 1 else frame_period_ns,
                                           frame_period_ns / np.sqrt(12)) / np.sqrt(len(offsets))),
        }
    return stats


def review(video_path, frames, edges, previous):
    import cv2

    video = cv2.VideoCapture(str(video_path))
    if not video.isOpened():
        raise SystemExit(f"Could not open {video_path}")
    marks = {(m["trial"], m["state"], m["t_ns"]): m for m in previous}
    index = 0
    cache = {}

    def frame_image(number):
        if number not in cache:
            video.set(cv2.CAP_PROP_POS_FRAMES, number)
            ok, image = video.read()
            cache[number] = image if ok else None
            if len(cache) > 64:
                cache.pop(next(iter(cache)))
        return cache[number]

    try:
        while 0 <= index < len(edges):
            edge = edges[index]
            candidates = window_frames(frames, edge["t_ns"])
            if not candidates:
                index += 1
                continue
            position = min(range(len(candidates)), key=lambda i: abs(frames[candidates[i]] - edge["t_ns"]))
            while True:
                number = candidates[position]
                image = frame_image(number)
                if image is None:
                    raise SystemExit(f"Frame {number} is missing from {video_path}")
                preview = image.copy()
                relative = (frames[number] - edge["t_ns"]) / 1e6
                target = "first frame visibly pressed" if edge["state"] == "down" else "first frame back at rest"
                lines = [
                    f"Edge {index + 1}/{len(edges)}  trial {edge['trial']}  key {edge['key']} {edge['state']}",
                    f"frame {number}  {relative:+.1f} ms from key event  |  mark the {target}",
                    "Left/Right step  Space mark  S skip  Backspace back  Esc save",
                ]
                existing = marks.get((edge["trial"], edge["state"], edge["t_ns"]))
                if existing:
                    lines.append(f"marked frame {existing['frame']} ({-existing['offset_ns'] / 1e6:+.1f} ms)")
                for row, text in enumerate(lines):
                    cv2.putText(preview, text, (16, 32 + 28 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                                (0, 255, 255), 2, cv2.LINE_AA)
                cv2.imshow("Mimic2Type timing check", preview)
                key = cv2.waitKeyEx(0)
                if key in LEFT_KEYS:
                    position = max(0, position - 1)
                elif key in RIGHT_KEYS:
                    position = min(len(candidates) - 1, position + 1)
                elif key == ord(" "):
                    marks[(edge["trial"], edge["state"], edge["t_ns"])] = {
                        **edge, "frame": number, "t_capture_ns": frames[number],
                        "offset_ns": edge["t_ns"] - frames[number],
                    }
                    index += 1
                    break
                elif key in (ord("s"), ord("S")):
                    index += 1
                    break
                elif key == 8:
                    index = max(0, index - 1)
                    break
                elif key == 27:
                    return list(marks.values())
    finally:
        video.release()
        cv2.destroyAllWindows()
    return list(marks.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("session", type=Path, help="Capture folder with events.jsonl and video.avi")
    parser.add_argument("--calibration-id", help="Default: the session's calibration ID")
    parser.add_argument("--max-trials", type=int, help="Review only the first N accepted trials")
    args = parser.parse_args()

    header, frames, edges = load_edges(args.session / "events.jsonl")
    calibration_id = args.calibration_id or header.get("calibration_id")
    if not calibration_id:
        parser.error("the session has no calibration ID; pass --calibration-id")
    if args.max_trials:
        keep = sorted({edge["trial"] for edge in edges})[:args.max_trials]
        edges = [edge for edge in edges if edge["trial"] in keep]
    if not edges:
        parser.error("no accepted trials with key edges")
    output = geo.calibration_dir(calibration_id) / geo.TIMING_FILE
    previous = []
    if output.exists():
        existing = geo.read_json(output)
        if existing.get("session_id") == header["session_id"]:
            previous = existing["marks"]

    times = np.array(sorted(frames.values()), dtype=np.float64)
    gaps = np.diff(times)
    period = float(np.median(gaps[gaps < 1e8])) if len(gaps) else 1e9 / 30
    marks = review(args.session / "video.avi", frames, edges, previous)
    marks.sort(key=lambda m: m["t_ns"])
    stats = summarize(marks, period)
    geo.write_json(output, {
        "schema": "mimic2type.timing.v1", "calibration_id": calibration_id,
        "created": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "session_id": header["session_id"], "frame_period_ns": period,
        "definition": "offset_ns = key event t_ns - t_capture_ns of the first frame showing the edge",
        "down": stats["down"], "up": stats["up"], "marks": marks,
    })
    print(f"Saved {len(marks)} marks to {output}.")
    for state in ("down", "up"):
        if stats[state]:
            s = stats[state]
            print(f"{state:>4}: median offset {s['median_ns'] / 1e6:+.1f} ms over {s['n']} edges "
                  f"(MAD {s['mad_ns'] / 1e6:.1f} ms, frame period {period / 1e6:.1f} ms)")


if __name__ == "__main__":
    main()
