"""Build a self-contained, frame-steppable replay from the saved MuJoCo PPO controller."""

import argparse
import base64
import io
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image
from randomized_columns import reference
from train_unified import OUT, forward
from unified_columns import Unified

FINGERS = ["Index", "Middle", "Ring"]


class Recording(Unified):
    def tap(self, key):
        self.key = key
        self.start = self.steps
        self.index = self.arm.events.keys.index(key)
        self.trajectory = []
        self.previous_row = self.row
        super().tap(key)
        self.traces.append(self.trajectory)

    def step(self, q, u):
        super().step(q, u)
        if not hasattr(self, "key"):
            return
        a = self.arm
        depth = -1000 * a.data.qpos[a.events.qpos[self.index]]
        self.trajectory.append(
            (
                a.data.qpos.copy(),
                bool(a.events.down[self.index]),
                float(depth),
                bool(self.active),
                self.row != self.previous_row,
            )
        )


def views(model, renderer, data, key, f, down):
    bodies = {model.geom(f"finger{f + 1}_{part}_collision").bodyid[0] for part in ("distal", "proximal")}
    cap = model.geom("keycap_" + key).id
    pair = Image.new("RGB", (1280, 384))
    for i, (az, el, distance, y, z) in enumerate(
        [(152, -18, 0.52, -0.15, 0.09), ([-111, -88, -64][f], -19, 0.201, 0, 0.028)]
    ):
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0, y, z]
        cam.azimuth, cam.elevation, cam.distance = az, el, distance
        renderer.update_scene(data, camera=cam)
        for geom in renderer.scene.geoms:
            if geom.objtype != mujoco.mjtObj.mjOBJ_GEOM:
                continue
            if geom.objid == cap:
                geom.rgba[:] = [0.12, 0.95, 0.52, 1] if down else [1, 0.61, 0.06, 1]
            elif model.geom_bodyid[geom.objid] in bodies:
                geom.rgba[:] = [0.05, 0.7, 0.91, 1]
        pair.paste(Image.fromarray(renderer.render()), (640 * i, 0))
    return pair


def capture(seq):
    net = list(map(np.array, json.loads((OUT / "policy.json").read_text())["actor"]))
    trial = Recording(0.001)
    trial.traces = []
    report = trial.play(reference(0), seq, lambda x: np.tanh(forward(net, x)[0]))
    if not report["passed"]:
        raise RuntimeError("Sequence failed validation. See failed tap output.")
    m = trial.arm.model
    m.vis.headlight.ambient[:] = 0.37
    data = mujoco.MjData(m)
    clips = []
    with mujoco.Renderer(m, 384, 640) as renderer:
        for tap, trace in zip(report["trials"], trial.traces, strict=True):
            key = tap["key"]
            f = next(i for i in range(3) if tap["contacts"][0][1] == f"finger{i + 1}_distal_collision")
            start = next(i for i, x in enumerate(trace) if x[3])
            down = next(i for i, x in enumerate(trace) if x[1])
            up = next(i for i, x in enumerate(trace) if i > down and not x[1])
            peak = max(range(len(trace)), key=lambda i: trace[i][2])
            frames = []
            for i in sorted(set(range(0, len(trace), 40)) | {down, peak, up, len(trace) - 1}):
                pos, closed, depth, _, changed = trace[i]
                # Restore snapshots only in a separate render buffer after validation.
                data.qpos[:] = pos
                mujoco.mj_forward(m, data)
                pair = views(m, renderer, data, key, f, closed)
                buf = io.BytesIO()
                pair.save(buf, "JPEG", quality=84)
                phase = (
                    ("Change row" if changed else "Approach")
                    if i < start
                    else "Press"
                    if i < down
                    else "Switch down"
                    if closed
                    else "Release"
                    if trace[i][3]
                    else "Park"
                )
                frames.append(
                    [i + 1, phase, max(0, round(depth, 3)), base64.b64encode(buf.getvalue()).decode()]
                )
            clips.append(
                {
                    "key": key,
                    "finger": FINGERS[f],
                    "down": down + 1,
                    "up": up + 1,
                    "peak": peak + 1,
                    "depth": tap["travel_mm"],
                    "ms": len(trace),
                    "frames": frames,
                }
            )
            print(key, FINGERS[f], len(trace), down + 1, up + 1, flush=True)
    return clips


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", default="9071826354")
    parser.add_argument("--output", type=Path, default=OUT / "demo.html")
    args = parser.parse_args()
    if not args.sequence or set(args.sequence) - set("0123456789"):
        parser.error("Specify digits only")
    clips = capture(args.sequence)
    template = Path(__file__).with_name("typing_replay.html").read_text()
    args.output.write_text(template.replace("__CLIPS__", json.dumps(clips, allow_nan=False)))


if __name__ == "__main__":
    main()
