"""One residual action per digit over a rate-limited switch-feedback controller."""

from copy import deepcopy
from functools import lru_cache

import numpy as np
from column_reach import wrist
from probe_rotary_arm import hm
from randomized_columns import TICK, RandomTrial
from train_column_policy import PolicyTrial

ACTIONS = 10


def compensate(q, key, pose):
    """Linearize fingertip position at contact, in mm and radians."""
    point = np.array([*hm.geo.key_center(key), -3.0])
    p, r = wrist(np.rad2deg(q), 15, 25)
    local = r.T @ (point - p)
    ps, rs = wrist(np.rad2deg(q + np.eye(4) * 1e-5), 15, 25)
    jac = ((ps + rs @ local - point) / 1e-5).T
    shift = np.cross([0, 0, np.deg2rad(pose[3])], point) - pose[:3]
    return q + np.linalg.lstsq(jac, shift, rcond=None)[0]


class Unified(RandomTrial):
    def __init__(self, dt):
        PolicyTrial.__init__(self, [0, 0, 0], None, dt)
        self.home[:6] = [-1.28, -0.12, -1.14, 0.18, -0.8, 0.6]

    def play(self, world, sequence, actor, noise=0, slow=0):
        self.arm.model.body("base").pos[:] += np.array(world["xyz"]) / 1000
        self.configure(world, "fixed-switch")
        self.pose = np.array([*world["xyz"], world["yaw"]]) + self.rng.normal(size=4) * noise
        self.actor = actor
        self.sequence = sequence
        self.slow = slow
        self.prev = 0
        self.decisions = []
        return self.run(sequence)

    def tap(self, key):
        i = len(self.decisions)
        ids = np.eye(11)[[int(key), int(self.sequence[i + 1]) if i + 1 < len(self.sequence) else 10]]
        actual = self.arm.data.qpos[np.r_[self.arm.joints, self.mq[:6]]]
        measured = np.rint((actual + self.rng.normal(0, 0.00025, 10)) / TICK) * TICK
        obs = np.r_[ids.ravel(), self.pose, measured, (np.r_[self.q, self.u[:6]] - measured) * 100, self.prev]
        action = self.actor(obs)
        self.decisions.append((obs, action))
        row = next(k for k in self.rows if key in k)
        changed = row != self.row
        self.moves += int(changed)
        self.row = row
        t = self.rows[row]["taps"][key]
        f = t["finger"]
        joint = slice(2 * f, 2 * f + 2)
        q = compensate(self.angles(row), key, self.pose) + action[:4] * [0.0007, 0.0006, 0.0008, 0.001]
        abd = t["abd"] + 0.006 * action[4]
        park = self.home.copy()
        park[:6] += np.tile([0.012 * action[6] + 0.01 * action[7], -0.012 * action[6] + 0.01 * action[7]], 3)
        hover = park.copy()
        hover[joint] = hm.motors_from(t["flex_approach"], abd)
        pace = 0.06 * action[8] + self.slow
        if changed:
            # A partial arm lead before the shared approach.
            lead = 0.08 + 0.07 * action[9]
            self.move(self.q + lead**2 * (q - self.q), self.u, lead)
        self.move(q, hover, (0.51 if changed else 0.39) + pace, 0.09)
        self.active = (key, f"finger{f + 1}_distal_collision")
        goal = hover.copy()
        goal[joint] = hm.motors_from(t["flex_press"], abd)
        self.policy = lambda *_: 0.045 * action[5]
        before = len(self.arm.events.events)
        self.press(key, f, goal)
        self.move(q, hover, 0.18, 0.06)
        self.prev = float(self.arm.events.events[before:] == [[key, "down"], [key, "up"]])
        self.active = None
        self.move(q, park, 0.39 + pace, 0.035)


@lru_cache(None)
def template(dt):
    return Unified(dt)


def episode(dt=0.001):
    return deepcopy(template(dt))
