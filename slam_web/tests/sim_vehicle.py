"""Tiny kinematic multirotor model used by the tests (first-order velocity, yaw and altitude response)."""

from __future__ import annotations

import math


def norm_deg(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


class SimVehicle:
    def __init__(self, x=0.0, y=0.0, z=-10.0, yaw_deg=0.0, tau_v=0.35, yaw_rate_max=90.0, tau_z=0.8):
        self.x, self.y, self.z, self.yaw = x, y, z, yaw_deg
        self.vx = self.vy = self.vz = 0.0
        self.tau_v, self.yaw_rate_max, self.tau_z = tau_v, yaw_rate_max, tau_z

    def step(self, vx_cmd: float, vy_cmd: float, z_cmd: float, yaw_cmd: float, dt: float) -> None:
        a = min(1.0, dt / self.tau_v)
        self.vx += (vx_cmd - self.vx) * a
        self.vy += (vy_cmd - self.vy) * a
        self.vz = max(-2.0, min(2.0, (z_cmd - self.z) / self.tau_z))
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z += self.vz * dt
        err = norm_deg(yaw_cmd - self.yaw)
        step = self.yaw_rate_max * dt
        self.yaw = norm_deg(self.yaw + max(-step, min(step, err)))
