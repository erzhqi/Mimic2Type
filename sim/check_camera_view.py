"""Sample line of sight from a fixed camera during the three-column digit run."""

import mujoco
import numpy as np
from probe_rotary_arm import hm
from validate_columns import Trial

# Key 5 at the origin. Desk Z = -30 mm. Sample four corners and centre of each tag.
LENS = np.array([0.0, 0.290, 0.290])
TAGS = (
    np.array(
        [
            [x + dx, y + dy, -30]
            for x in (-150, 150)
            for y in (-35, 65)
            for dx, dy in [(0, 0), (-15, -15), (-15, 15), (15, -15), (15, 15)]
        ]
    )
    / 1000
)
KEYS = np.array([[*hm.geo.key_center(k), 0] for k in "0123456789"]) / 1000


class ViewTrial(Trial):
    def __init__(self):
        super().__init__(0.001)
        self.views = []

    def step(self, q, u):
        super().step(q, u)
        if self.steps % 20:
            return
        clear = []
        for target in np.vstack((TAGS, KEYS)):
            delta = target - LENS
            length = np.linalg.norm(delta)
            hit = mujoco.mj_ray(
                self.arm.model, self.arm.data, LENS, delta / length, None, 1, -1, np.empty(1, dtype=np.int32)
            )
            clear.append(hit < 0 or hit >= length - 0.0001)
        self.views.append(clear)


if __name__ == "__main__":
    trial = ViewTrial()
    if not trial.run("0123456789")["passed"]:
        raise SystemExit("Typing trial failed")
    views = np.array(trial.views)
    tags = views[:, :20].reshape(-1, 4, 5).all(axis=2)
    print("Samples", len(views), "fully visible tags per sample (min)", tags.sum(axis=1).min())
    print("Tag visibility fractions", tags.mean(axis=0))
    print("Unobstructed key centres 0-9", views[:, 20:].mean(axis=0).round(3))
