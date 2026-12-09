"""Record webcam hand motion with prompted physical keypad presses."""

import argparse
from collections import Counter, deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from itertools import product
import json
import os
from pathlib import Path
from queue import Empty, Queue
import random
import subprocess
import threading
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import cv2
import mediapipe as mp
import pygame


ROOT = Path(__file__).resolve().parents[1]
SECOND = 1_000_000_000
PRE_ROLL = POST_ROLL = SECOND // 2
START_TIMEOUT = 5 * SECOND
RELEASE_TIMEOUT = 2 * SECOND
FRAME_GAP = SECOND // 5

KEYPAD = {getattr(pygame, f"K_KP{digit}"): str(digit) for digit in range(10)}
KEYPAD.update({
    pygame.K_KP_PLUS: "+",
    pygame.K_KP_MINUS: "-",
    pygame.K_KP_MULTIPLY: "*",
    pygame.K_KP_DIVIDE: "/",
    pygame.K_KP_PERIOD: ".",
    pygame.K_KP_ENTER: "Enter",
    pygame.K_KP_EQUALS: "=",
})
FINGERS = ("thumb", "index", "middle", "ring", "little")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--keys", nargs="+", required=True, choices=KEYPAD.values(),
                        help="Physical keypad labels, in the same order as --fingers")
    parser.add_argument("--fingers", nargs="+", required=True, choices=FINGERS)
    parser.add_argument("--mode", choices=("single", "pairs"), default="single",
                        help="Pairs mode includes every ordered pair, including repeats")
    parser.add_argument("--quota", type=int, default=10,
                        help="Usable trials per key or ordered pair in this session")
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--fps", type=int, default=30, help="Requested webcam frame rate")
    parser.add_argument("--save-video", action="store_true",
                        help="Save session video for calibration or troubleshooting")
    parser.add_argument("--layout-id", default="pilot")
    parser.add_argument("--calibration-id", help="ID of an existing camera calibration, if available")
    parser.add_argument("--output", type=Path, default=ROOT / "captures")
    parser.add_argument("--seed", type=int, help="Optional reproducible prompt order")
    args = parser.parse_args()
    if len(args.keys) != len(args.fingers) or len(set(args.keys)) != len(args.keys):
        parser.error("give each distinct key exactly one finger assignment")
    if args.quota < 1 or args.fps < 1 or args.camera < 0:
        parser.error("quota and fps must be positive, and camera must be nonnegative")
    return args


def landmarks(points):
    return [[point.x, point.y, point.z] for point in points.landmark]


def capture_frames(args, video_path, inbox, stop):
    camera = cv2.VideoCapture(args.camera)
    writer = None
    try:
        if not camera.isOpened():
            raise RuntimeError("Camera did not open. Check camera access or try --camera 1.")
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        camera.set(cv2.CAP_PROP_FPS, args.fps)
        video_fps = camera.get(cv2.CAP_PROP_FPS)
        if video_fps <= 0:
            video_fps = args.fps

        hands_api = mp.solutions.hands
        with hands_api.Hands(max_num_hands=2, model_complexity=0) as hands:
            frame_index = 0
            while not stop.is_set():
                ok, image = camera.read()
                t_capture = time.monotonic_ns()
                if not ok:
                    raise RuntimeError("Camera stopped delivering frames. Check the connection.")
                if frame_index == 0:
                    height, width = image.shape[:2]
                    if args.save_video:
                        writer = cv2.VideoWriter(
                            str(video_path), cv2.VideoWriter_fourcc(*"MJPG"),
                            video_fps, (width, height),
                        )
                        if not writer.isOpened():
                            raise RuntimeError(f"Could not open video for writing at {video_path}")
                    inbox.put(({
                        "src": "camera_setup", "t_ns": t_capture, "width": width,
                        "height": height, "nominal_fps": video_fps,
                        "video_file": video_path.name if writer is not None else None,
                    }, None))

                rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                result = hands.process(rgb)
                image_points = world_points = None
                score = None
                for index, handedness in enumerate(result.multi_handedness or []):
                    classification = handedness.classification[0]
                    # Legacy Hands assumes a mirrored selfie image. Keep video and
                    # coordinates unmirrored and swap the predicted label instead.
                    if classification.label.lower() == args.hand:
                        continue
                    if score is not None and classification.score <= score:
                        continue
                    image_points = result.multi_hand_landmarks[index]
                    world_points = result.multi_hand_world_landmarks[index]
                    score = classification.score

                if writer is not None:
                    writer.write(image)
                preview = cv2.resize(rgb, (640, 360))
                if image_points is not None:
                    mp.solutions.drawing_utils.draw_landmarks(
                        preview, image_points, hands_api.HAND_CONNECTIONS
                    )
                inbox.put(({
                    "src": "cam", "t_ns": t_capture, "t_capture_ns": t_capture,
                    "frame": frame_index, "hand": args.hand, "handedness_score": score,
                    "image_landmarks": landmarks(image_points) if image_points else None,
                    "world_landmarks": landmarks(world_points) if world_points else None,
                }, preview))
                frame_index += 1
    except Exception as exc:
        inbox.put((exc, None))
    finally:
        camera.release()
        if writer is not None:
            writer.release()


@dataclass
class Trial:
    number: int
    prompt: tuple
    shown_ns: int
    downs: list = field(default_factory=list)
    ups: list = field(default_factory=list)

    @property
    def complete(self):
        return len(self.ups) == len(self.prompt)

    def edge(self, key, state, t_ns):
        if state == "down":
            if self.complete or len(self.downs) != len(self.ups):
                return "extra_key"
            if key != self.prompt[len(self.downs)]:
                return "wrong_key"
            self.downs.append(t_ns)
        elif len(self.ups) < len(self.downs) and key == self.prompt[len(self.ups)]:
            self.ups.append(t_ns)
        return None

    def timeout(self, now):
        if self.complete:
            return None
        if len(self.downs) > len(self.ups):
            if now - self.downs[-1] >= RELEASE_TIMEOUT:
                return "missing_release"
        elif now - (self.ups[-1] if self.ups else self.shown_ns) >= START_TIMEOUT:
            return "missed_key"
        return None

    def clip_bounds(self):
        return self.downs[0] - PRE_ROLL, self.ups[-1] + POST_ROLL


def tracking_check(trial, clip):
    start, end = trial.clip_bounds()
    if not clip:
        return "no_frames"
    times = [record["t_capture_ns"] for record in clip]
    if times[0] - start > FRAME_GAP or end - times[-1] > FRAME_GAP:
        return "incomplete_clip"
    if any(b - a > FRAME_GAP for a, b in zip(times, times[1:])):
        return "frame_gap"
    valid = [record["t_capture_ns"] for record in clip if record["image_landmarks"] is not None]
    if len(valid) / len(clip) < 0.8 or any(
        not any(abs(timestamp - edge) <= FRAME_GAP // 2 for timestamp in valid)
        for edge in trial.downs + trial.ups
    ):
        return "tracking_loss"
    return "accepted"


class CaptureSession:
    def __init__(self, args, log, inbox):
        self.args = args
        self.log = log
        self.inbox = inbox
        self.fingers = dict(zip(args.keys, args.fingers))
        length = 1 if args.mode == "single" else 2
        self.prompts = list(product(args.keys, repeat=length))
        self.rng = random.Random(args.seed)
        self.queue = deque()
        self.counts = Counter()
        self.outcomes = Counter()
        self.frames = deque()
        self.preview = None
        self.trial = None
        self.trial_number = 0
        self.pressed = {}
        self.running = False
        self.focused = True
        self.last_device_event = "Tap a keypad key to check its label."
        self.feedback = "Position your hand in view. Press Space to start."
        self.ready_ns = 0

    def write(self, record):
        self.log.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")

    def drain_frames(self, now):
        while True:
            try:
                record, preview = self.inbox.get_nowait()
            except Empty:
                break
            if isinstance(record, Exception):
                raise record
            if preview is None:
                self.write(record)
                continue
            self.preview = preview
            self.frames.append(record)
        earliest = self.trial.shown_ns - PRE_ROLL if self.trial else now - 3 * SECOND
        while self.frames and self.frames[0]["t_capture_ns"] < earliest:
            self.frames.popleft()

    def finish(self, now, outcome, clip=()):
        trial = self.trial
        frame_bounds = None
        if outcome == "accepted":
            for record in clip:
                self.write({**record, "trial": trial.number})
            frame_bounds = [clip[0]["frame"], clip[-1]["frame"]]
            self.counts[trial.prompt] += 1
        self.outcomes[outcome] += 1
        self.write({
            "src": "seq", "phase": "result", "t_ns": now, "trial": trial.number,
            "requested": list(trial.prompt), "outcome": outcome,
            "down_ns": trial.downs, "up_ns": trial.ups,
            "clip_ns": trial.clip_bounds() if trial.complete else None,
            "camera_frames_inclusive": frame_bounds,
        })
        self.trial = None
        self.ready_ns = now + PRE_ROLL
        self.feedback = (
            "Accepted. Return to rest." if outcome == "accepted"
            else f"Retry later — {outcome.replace('_', ' ')}. Return to rest."
        )

    def key_event(self, event, now):
        key = self.pressed.get(event.scancode) or KEYPAD.get(event.key)
        if key is None:
            return
        down = event.type == pygame.KEYDOWN
        if down:
            if event.scancode in self.pressed:
                return
            self.pressed[event.scancode] = key
        elif self.pressed.pop(event.scancode, None) is None:
            return
        state = "down" if down else "up"
        self.last_device_event = f"Detected keypad {key} {state} (scan {event.scancode})."
        if self.trial is not None:
            self.write({
                "src": "key", "t_ns": now, "key": key, "state": state,
                "scancode": event.scancode, "trial": self.trial.number,
            })
            outcome = self.trial.edge(key, state, now)
            if outcome:
                self.finish(now, outcome)

    def pause(self, now, reason):
        if self.trial is not None:
            self.finish(now, reason)
        self.running = False
        self.feedback = "Paused. Release all keys and press Space to resume."

    def advance(self, now):
        if self.trial is not None:
            elapsed = self.trial.timeout(now)
            if elapsed:
                self.finish(now, elapsed)
            elif self.trial.complete:
                clip_start, clip_end = self.trial.clip_bounds()
                if self.frames and self.frames[-1]["t_capture_ns"] >= clip_end:
                    clip = [record for record in self.frames
                            if clip_start <= record["t_capture_ns"] <= clip_end]
                    self.finish(now, tracking_check(self.trial, clip), clip)
                elif now >= clip_end + SECOND:
                    self.finish(now, "incomplete_clip")
            return
        if not self.running or not self.focused or self.pressed or now < self.ready_ns:
            return
        if not self.frames or now - self.frames[-1]["t_capture_ns"] > FRAME_GAP:
            self.feedback = "Waiting for camera frames."
            return
        if not self.queue:
            batch = [prompt for prompt in self.prompts if self.counts[prompt] < self.args.quota]
            if not batch:
                self.running = False
                self.feedback = "Session quota met. Press Esc to save and close."
                return
            self.rng.shuffle(batch)
            self.queue.extend(batch)
        prompt = self.queue.popleft()
        self.trial_number += 1
        self.trial = Trial(self.trial_number, prompt, now)
        self.write({
            "src": "seq", "phase": "prompt", "t_ns": now, "trial": self.trial_number,
            "requested": list(prompt), "fingers": [self.fingers[key] for key in prompt],
        })

    def draw(self, screen, font, title):
        screen.fill((24, 29, 35))
        if self.preview is not None:
            surface = pygame.surfarray.make_surface(self.preview.swapaxes(0, 1))
            screen.blit(surface, (24, 94))
        status = "Ready" if self.preview is not None else "Waiting for camera"
        prompt = ""
        if self.trial is not None:
            index = len(self.trial.ups)
            if self.trial.complete:
                status = "Done. Return to rest."
            else:
                key = self.trial.prompt[index]
                prompt = "   ".join(self.trial.prompt)
                action = "Release" if len(self.trial.downs) > index else "Tap"
                status = f"{action} {key} with your {self.fingers[key]} finger."
        screen.blit(title.render(prompt or "Numpad capture", True, (229, 242, 250)), (24, 12))
        accepted = sum(self.counts.values())
        total = len(self.prompts) * self.args.quota
        progress = f"Accepted {accepted}/{total}    |    Rejected {sum(self.outcomes.values()) - accepted}"
        lines = [status, self.feedback if self.trial is None else progress, self.last_device_event]
        if self.trial is None:
            lines.append(progress)
        if self.args.mode == "single":
            lines.append("   ".join(
                f"{key} {self.counts[(key,)]}/{self.args.quota}" for key in self.args.keys
            ))
        lines.append("Space: start/pause   Esc: save and quit")
        for index, line in enumerate(lines):
            y = 62 if index == 0 else 442 + 23 * index
            screen.blit(font.render(line, True, (208, 224, 234)), (24, y))
        pygame.display.flip()

    def run(self):
        screen = pygame.display.set_mode((760, 580))
        pygame.display.set_caption("Mimic2Type · Numpad capture")
        pygame.key.set_repeat()
        font = pygame.font.Font(None, 23)
        title = pygame.font.Font(None, 52)
        tick = pygame.time.Clock()
        while True:
            now = time.monotonic_ns()
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (
                    event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE
                ):
                    return
                if event.type == pygame.WINDOWFOCUSLOST:
                    self.focused = False
                    self.pressed.clear()
                    self.pause(now, "focus_lost")
                elif event.type == pygame.WINDOWFOCUSGAINED:
                    self.focused = True
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_SPACE:
                    if self.running:
                        self.pause(now, "paused")
                    else:
                        self.running = True
                        self.ready_ns = now + PRE_ROLL
                        self.feedback = "Get ready. Rest your palm."
                elif event.type in (pygame.KEYDOWN, pygame.KEYUP):
                    self.key_event(event, now)
            self.drain_frames(now)
            self.advance(now)
            self.draw(screen, font, title)
            tick.tick(120)

    def summary(self):
        return {
            "mode": self.args.mode, "quota": self.args.quota,
            "accepted": {" ".join(prompt): self.counts[prompt] for prompt in self.prompts},
            "outcomes": dict(self.outcomes),
            "quota_met": all(self.counts[prompt] >= self.args.quota for prompt in self.prompts),
        }


def main():
    args = parse_args()
    if args.seed is None:
        args.seed = random.SystemRandom().randrange(2**63)
    session_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    output = args.output.resolve() / session_id
    output.mkdir(parents=True)
    print(f"Recording into {output}", flush=True)
    commit = subprocess.run(
        ["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True
    ).stdout.strip()
    inbox = Queue()
    stop = threading.Event()
    camera = threading.Thread(
        target=capture_frames, args=(args, output / "video.avi", inbox, stop)
    )
    pygame.display.init()
    pygame.font.init()
    error = None
    with (output / "events.jsonl").open("w", buffering=1) as log:
        session = CaptureSession(args, log, inbox)
        session.write({
            "schema": "mimic2type.capture.v2", "session_id": session_id,
            "git_commit": commit or None, "controller_id": "human", "policy_checkpoint": None,
            "layout_id": args.layout_id, "calibration_id": args.calibration_id,
            "fingers": session.fingers, "mode": args.mode, "quota": args.quota,
            "seed": args.seed, "hand": args.hand, "camera": args.camera, "fps_requested": args.fps,
            "clock": "time.monotonic_ns", "key_source": "pygame_focused_window",
            "key_timestamp": "host event dequeue", "camera_timestamp": "host read return",
        })
        camera.start()
        try:
            session.run()
        except KeyboardInterrupt:
            pass
        except Exception as exc:
            error = str(exc)
        finally:
            stop.set()
            camera.join()
            now = time.monotonic_ns()
            try:
                session.drain_frames(now)
            except Exception as exc:
                error = error or str(exc)
            if session.trial is not None:
                session.finish(now, "stopped")
            pygame.quit()
    summary = session.summary()
    summary["error"] = error
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"Saved {sum(session.counts.values())} accepted trials. See {output / 'summary.json'}.")
    if error:
        raise SystemExit(error)


if __name__ == "__main__":
    main()
