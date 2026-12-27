"""Closed loop: delayed 10 Hz SLAM -> NavEstimator -> PathFollower -> vehicle, as drone_motion wires them."""

from __future__ import annotations

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "slam_web"))
sys.path.insert(0, os.path.dirname(__file__))

from app.nav_estimator import NavEstimator, SlamSample, VehicleState  # noqa: E402
from app.path_follower import FollowerParams, Path, PathFollower, rounded_square  # noqa: E402
from sim_vehicle import SimVehicle, norm_deg  # noqa: E402


def slam_sample(truth, origin, yaw_off_deg, ts):
    """LIO-SAM-like FLU sample of the vehicle pose, in a frame rotated by yaw_off from the start heading."""
    x, y, z, yaw = truth
    a = -math.radians(origin[3] + yaw_off_deg)
    dx, dy = x - origin[0], y - origin[1]
    fx, fy = math.cos(a) * dx - math.sin(a) * dy, math.sin(a) * dx + math.cos(a) * dy
    h = -math.radians(yaw - origin[3] - yaw_off_deg)
    return SlamSample(fx, -fy, -(z - origin[2]), quat=(0.0, 0.0, math.sin(h / 2), math.cos(h / 2)), frame="flu", ts=ts)


class ClosedLoopTest(unittest.TestCase):
    def test_square_with_delayed_slam_has_smooth_yaw(self):
        dt, latency = 0.05, 0.15
        veh = SimVehicle(0, 0, -10, 20.0)
        est = NavEstimator()
        hist = []
        origin = None
        f = PathFollower(Path(rounded_square(0, 0, -10, 20.0, 15.0, 3.0)), FollowerParams(v_max=1.0), start_yaw_deg=20.0)
        t, yaw_rates, errs = 0.0, [], []
        while t < 120 and not f.done:
            est.update_vehicle(VehicleState(veh.x, veh.y, veh.z, veh.vx, veh.vy, veh.vz, veh.yaw, ts=t))
            hist.append((t, (veh.x, veh.y, veh.z, veh.yaw)))
            if int(round(t / dt)) % 2 == 0:  # 10 Hz SLAM, `latency` old when it arrives
                old = min(hist, key=lambda h: abs(h[0] - (t - latency)))
                if origin is None:
                    origin = old[1]
                est.update_slam(slam_sample(old[1], origin, 37.0, ts=old[0]))
            p = est.nav_pose(now=t)
            cmd = f.step(p.x, p.y, p.z, p.yaw_deg, dt)
            vx, vy, z, yaw = est.nav_to_vehicle(p, cmd.vx, cmd.vy, cmd.z, cmd.yaw_deg)
            y0 = veh.yaw
            veh.step(vx, vy, z, yaw, dt)
            yaw_rates.append(abs(norm_deg(veh.yaw - y0)) / dt)
            errs.append(math.hypot(p.x - veh.x, p.y - veh.y))
            t += dt
        self.assertTrue(f.done)
        self.assertLessEqual(max(yaw_rates), 33.0)
        self.assertLess(max(errs[40:]), 0.3)
        self.assertLess(math.hypot(veh.x, veh.y), 0.6)


if __name__ == "__main__":
    unittest.main()
