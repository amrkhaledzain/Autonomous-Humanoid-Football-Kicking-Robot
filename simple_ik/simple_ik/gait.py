"""Walking motion: velocity command -> foot positions. No ROS here.

EDIT THIS FILE to change how the robot moves.
    GaitParams      all tuning numbers
    foot_offset()   path of one foot during a step
    Walker.update() timing, smoothing, turning, weight shift
"""
from dataclasses import dataclass
import numpy as np


@dataclass
class GaitParams:
    period: float = 1.6        # s, one full cycle (right step + left step)
    swing: float = 0.35        # fraction of the cycle each foot is in the air (< 0.5)
    step_height: float = 0.015  # m
    sway: float = 0.015        # m, body shift over the standing foot
    max_stride_x: float = 0.04  # m
    max_stride_y: float = 0.02  # m
    accel: float = 0.08        # m/s^2
    yaw_accel: float = 0.8     # rad/s^2
    ramp_time: float = 0.8     # s, fade stepping in / out
    stand_x: float = 0.022     # m, feet forward of base_link
    stand_y: float = 0.045     # m, half distance between feet
    stand_z: float = -0.260    # m, lower = straighter legs


def smooth(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * u * (10 - 15 * u + 6 * u * u)


def foot_offset(phase, stride, p):
    """phase 0..1 (swing comes first) -> (offset along stride in x,y ; lift in z).

    Stance: the foot moves back at constant speed. Swing: a cubic that leaves and
    lands with that same speed, so there is no velocity jump.
    """
    if phase < p.swing:
        u = phase / p.swing
        m = -p.swing / (1 - p.swing)  # stance slope in swing-time units
        s = (-0.5 * (2*u**3 - 3*u**2 + 1) + 0.5 * (-2*u**3 + 3*u**2)
             + m * ((u**3 - 2*u**2 + u) + (u**3 - u**2)))
        return s * stride, p.step_height * np.sin(np.pi * u) ** 2
    u = (phase - p.swing) / (1 - p.swing)
    return (0.5 - u) * stride, 0.0


class Walker:
    def __init__(self, params=None):
        self.p = params or GaitParams()
        self.vel = np.zeros(3)  # smoothed vx, vy, wz
        self.phase = 0.0
        self.amount = 0.0       # 0 = standing, 1 = full stepping

    def stand(self):
        p = self.p
        return np.array([[p.stand_x, -p.stand_y, p.stand_z],
                         [p.stand_x,  p.stand_y, p.stand_z]])

    def _strides(self, vel):
        """Step vector (x, y) of the right and left foot.

        There is no hip yaw joint, so turning = different step length per side.
        """
        vx, vy, wz = vel
        stance_time = self.p.period * (1 - self.p.swing)
        return np.array([[vx - wz * y, vy + wz * x] for x, y, _ in self.stand()]) * stance_time

    def update(self, command, dt):
        """command = (vx, vy, wz). Returns 2x3 foot targets [right, left] in base_link."""
        p = self.p
        command = np.nan_to_num(np.asarray(command, dtype=float), posinf=0.0, neginf=0.0)

        # keep direction, but shrink commands that need too long a step
        biggest = np.max(np.abs(self._strides(command)) / [p.max_stride_x, p.max_stride_y])
        command = command / max(1.0, biggest)

        # acceleration limit
        limit = np.array([p.accel, p.accel, p.yaw_accel]) * dt
        self.vel += np.clip(command - self.vel, -limit, limit)

        moving = np.any(np.abs(command) > 1e-3) or np.any(np.abs(self.vel) > 1e-3)
        self.amount = float(np.clip(self.amount + (1 if moving else -1) * dt / p.ramp_time, 0, 1))
        feet = self.stand()
        if self.amount == 0.0:
            self.phase = 0.0
            return feet
        self.phase = (self.phase + dt / p.period) % 1.0

        a = smooth(self.amount)
        strides = self._strides(self.vel)
        # right foot swings in the middle of the first half, left in the second
        start = (0.5 - p.swing) / 2
        for i in range(2):
            xy, z = foot_offset((self.phase - start - 0.5 * i) % 1.0, strides[i], p)
            feet[i, :2] += a * xy
            feet[i, 2] += a * z
        # body moves left while the right foot swings (= feet move right), and back
        feet[:, 1] -= a * p.sway * np.sin(2 * np.pi * self.phase)
        return feet
