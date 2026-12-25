import time
import mujoco.viewer
from validate_columns import Trial


class Viewed(Trial):
    viewer = None

    def step(self, q, u):
        super().step(q, u)
        if self.viewer and self.viewer.is_running() and self.steps % 16 == 0:
            self.viewer.sync()
            time.sleep(16 * self.dt)


trial = Viewed(0.001)
with mujoco.viewer.launch_passive(trial.arm.model, trial.arm.data) as viewer:
    trial.viewer = viewer
    trial.startup()
    for key in "0123456789":
        if not viewer.is_running():
            break
        trial.tap(key)
    while viewer.is_running():
        time.sleep(0.05)