"""Validate a numpad capture and export one record per usable trial."""

import argparse
from collections import Counter, defaultdict
import json
from math import isfinite
from pathlib import Path


def finite_landmarks(points):
    return isinstance(points, list) and len(points) == 21 and all(
        isinstance(point, list) and len(point) == 3
        and all(type(value) in (float, int) and isfinite(value) for value in point)
        for point in points
    )


def only_record(records, predicate, name):
    matches = [record for record in records if predicate(record)]
    if len(matches) != 1:
        raise ValueError(f"expected one {name}")
    return matches[0]


def clean_trial(number, records, result, assignments):
    prompt = only_record(records, lambda record: record.get("phase") == "prompt", "prompt")
    requested = result["requested"]
    if not requested or prompt["requested"] != requested:
        raise ValueError("prompt and result disagree")
    fingers = [assignments[key] for key in requested]
    if prompt["fingers"] != fingers:
        raise ValueError("finger assignments disagree")

    edges = sorted(
        (record for record in records if record["src"] == "key"), key=lambda row: row["t_ns"]
    )
    expected = [(key, state) for key in requested for state in ("down", "up")]
    if [(edge["key"], edge["state"]) for edge in edges] != expected:
        raise ValueError("key sequence does not match the prompt")
    edge_times = [edge["t_ns"] for edge in edges]
    if edge_times[0] < prompt["t_ns"] or any(a >= b for a, b in zip(edge_times, edge_times[1:])):
        raise ValueError("key times are out of order")
    if result["down_ns"] != edge_times[::2] or result["up_ns"] != edge_times[1::2]:
        raise ValueError("key times do not match the trial result")

    frames = sorted(
        (record for record in records if record["src"] == "cam"), key=lambda row: row["frame"]
    )
    if not frames:
        raise ValueError("no camera frames")
    indices = [frame["frame"] for frame in frames]
    times = [frame["t_capture_ns"] for frame in frames]
    if (result["camera_frames_inclusive"] != [indices[0], indices[-1]]
            or any(b != a + 1 for a, b in zip(indices, indices[1:]))):
        raise ValueError("camera frame indices disagree or are incomplete")
    if any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError("camera timestamps are out of order")
    start, end = result["clip_ns"]
    if not start <= times[0] < edge_times[0] < edge_times[-1] < times[-1] <= end:
        raise ValueError("camera clip does not cover the key edges")

    origin = edge_times[0]
    clean_frames = []
    for frame, timestamp in zip(frames, times):
        image = frame["image_landmarks"]
        world = frame["world_landmarks"]
        if (image is not None or world is not None) and not (
            finite_landmarks(image) and finite_landmarks(world)
        ):
            raise ValueError("invalid image or world landmarks")
        clean_frames.append({
            "frame": frame["frame"], "t_ns": timestamp - origin,
            "image_landmarks": image, "world_landmarks": world,
        })
    if all(frame["image_landmarks"] is None for frame in clean_frames):
        raise ValueError("no tracked landmarks")

    return {
        "trial": number, "keys": requested, "fingers": fingers,
        "key_events": [
            {"key": edge["key"], "state": edge["state"], "t_ns": edge["t_ns"] - origin}
            for edge in edges
        ],
        "frames": clean_frames,
    }


def load_session(source):
    with source.open() as stream:
        header = json.loads(next(stream, "{}"))
        if header.get("schema") != "mimic2type.capture.v2":
            raise ValueError("expected a v2 capture events.jsonl file")
        grouped = defaultdict(list)
        camera = None
        for line in stream:
            record = json.loads(line)
            if record.get("src") == "camera_setup":
                if camera is not None:
                    raise ValueError("multiple camera setup records")
                camera = record
            elif record.get("trial") is not None:
                grouped[record["trial"]].append(record)
    if camera is None:
        raise ValueError("camera setup record is missing")
    return header, camera, grouped


def clean_session(source, output):
    header, camera, grouped = load_session(source)
    trials = []
    rejected = Counter()
    invalid = {}
    for number, records in sorted(grouped.items()):
        try:
            result = only_record(
                records, lambda record: record.get("phase") == "result", "result"
            )
            if result["outcome"] != "accepted":
                rejected[result["outcome"]] += 1
                continue
            trials.append(clean_trial(number, records, result, header["fingers"]))
        except (KeyError, TypeError, ValueError) as error:
            invalid[str(number)] = str(error)
    if not trials:
        raise ValueError(f"no valid accepted trials (rejected: {dict(rejected)}, invalid: {invalid})")

    counts = Counter(" ".join(trial["keys"]) for trial in trials)
    manifest = {
        "schema": "mimic2type.trials.v1",
        "session_id": header["session_id"], "source": source.name,
        "git_commit": header["git_commit"], "layout_id": header["layout_id"],
        "calibration_id": header["calibration_id"], "hand": header["hand"],
        "camera": {key: camera[key] for key in ("width", "height", "nominal_fps")},
        "time_origin": "first key-down in each trial",
        "key_counts": dict(sorted(counts.items())),
        "rejected_outcomes": dict(sorted(rejected.items())), "invalid_trials": invalid,
        "frames": sum(len(trial["frames"]) for trial in trials),
        "missing_landmark_frames": sum(
            frame["image_landmarks"] is None for trial in trials for frame in trial["frames"]
        ),
    }
    with output.open("x") as stream:
        for record in (manifest, *trials):
            stream.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Capture session's events.jsonl")
    parser.add_argument("--output", type=Path, help="Output file (default: trials.cleaned.jsonl beside input)")
    args = parser.parse_args()
    output = args.output or args.source.with_name("trials.cleaned.jsonl")
    try:
        manifest = clean_session(args.source, output)
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"Could not export: {error}\n")
    kept = sum(manifest["key_counts"].values())
    rejected = sum(manifest["rejected_outcomes"].values())
    print(f"Saved {kept} trials to {output}. Excluded {rejected} rejected and "
          f"{len(manifest['invalid_trials'])} invalid trials.")
    print(json.dumps(manifest["key_counts"], sort_keys=True))


if __name__ == "__main__":
    main()
