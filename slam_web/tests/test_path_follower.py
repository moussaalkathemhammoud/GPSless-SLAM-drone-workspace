from __future__ import annotations

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "slam_web"))
sys.path.insert(0, os.path.dirname(__file__))

from app.mission_planner import generate_lawnmower_grid, smooth_path_turns, to_waypoints_xyz  # noqa: E402
from app.path_follower import FollowerParams, Path, PathFollower, rounded_square  # noqa: E402
from sim_vehicle import SimVehicle, norm_deg  # noqa: E402


def fly(points, *, start=(0.0, 0.0, -10.0), start_yaw=0.0, params=None, dt=0.1, t_max=600.0):
    veh = SimVehicle(*start, yaw_deg=start_yaw)
    path = Path(points)
    f = PathFollower(path, params, start_yaw_deg=start_yaw)
    log = []
    t = 0.0
    while t < t_max:
        cmd = f.step(veh.x, veh.y, veh.z, veh.yaw, dt)
        veh.step(cmd.vx, cmd.vy, cmd.z, cmd.yaw_deg, dt)
        log.append((t, veh.x, veh.y, veh.z, veh.yaw, cmd.vx, cmd.vy, path.heading_at(f.s), cmd.yaw_deg))
        if cmd.done:
            break
        t += dt
    return veh, f, log


def max_backward_speed(log, path_heading_idx=7):
    """Largest velocity component against the local path direction (m/s)."""
    worst = 0.0
    for row in log:
        h = math.radians(row[path_heading_idx])
        along = row[5] * math.cos(h) + row[6] * math.sin(h)
        worst = max(worst, -along)
    return worst


def max_body_backward_speed(log):
    """Largest velocity component towards the tail of the drone (m/s)."""
    return max(-(r[5] * math.cos(math.radians(r[4])) + r[6] * math.sin(math.radians(r[4]))) for r in log)


def total_yaw_travel(log):
    return sum(abs(norm_deg(b[4] - a[4])) for a, b in zip(log, log[1:]))


class PathFollowerTest(unittest.TestCase):
    def test_goto_straight_reaches_target_without_overshoot(self):
        veh, f, log = fly([(0, 0, -10), (20, 5, -10)])
        self.assertTrue(f.done)
        self.assertLess(math.hypot(veh.x - 20, veh.y - 5), 0.5)
        # No point along the flight goes past the goal along the travel direction by more than 0.3 m.
        ux, uy = 20 / math.hypot(20, 5), 5 / math.hypot(20, 5)
        overshoot = max((r[1] * ux + r[2] * uy) - math.hypot(20, 5) for r in log)
        self.assertLess(overshoot, 0.3)
        self.assertLess(max_backward_speed(log), 0.05)

    def test_goto_behind_does_not_reverse(self):
        # Target behind the drone: it must turn smoothly, not fly backwards.
        veh, f, log = fly([(0, 0, -10), (-15, 0, -10)], start_yaw=0.0)
        self.assertTrue(f.done)
        self.assertLess(math.hypot(veh.x + 15, veh.y), 0.5)
        self.assertLess(max_backward_speed(log), 0.05)
        self.assertLess(max_body_backward_speed(log), 0.05)
        # One 180 deg turn, not repeated turning.
        self.assertLess(total_yaw_travel(log), 200.0)

    def test_square_mapping_loop_is_smooth(self):
        pts = rounded_square(0, 0, -10, 0.0, 20.0, 3.0)
        veh, f, log = fly(pts)
        self.assertTrue(f.done)
        self.assertLess(max_backward_speed(log), 0.05)
        # 4 right turns of 90 deg: total yaw travel ~360 deg.
        self.assertLess(total_yaw_travel(log), 400.0)
        yaw_rates = [abs(norm_deg(b[4] - a[4])) / 0.1 for a, b in zip(log, log[1:])]
        self.assertLessEqual(max(yaw_rates), 31.0)
        # Max cross-track error from the polyline.
        path = Path(pts)
        worst = max(math.hypot(r[1] - path.point_at(path.project(r[1], r[2], 0, path.length))[0],
                               r[2] - path.point_at(path.project(r[1], r[2], 0, path.length))[1]) for r in log)
        self.assertLess(worst, 1.0)

    def test_lawnmower_mission_is_continuous(self):
        # Real mission geometry from the planner, with its smoothed turns.
        poly = [(0, 0), (40, 0), (40, 30), (0, 30)]
        grid = generate_lawnmower_grid(poly, spacing_m=6.0)
        smooth = smooth_path_turns(grid.path_xy, poly, turn_radius_m=3.0, arc_segments=8)
        pts = to_waypoints_xyz(smooth, z_ned=-10.0)
        start = (pts[0][0], pts[0][1], -10.0)
        veh, f, log = fly(pts, start=start, start_yaw=0.0, t_max=1200)
        self.assertTrue(f.done)
        self.assertLess(max_backward_speed(log), 0.05)
        # Never stops mid-mission: speed stays above 0.2 m/s except at start/end.
        speeds = [math.hypot(r[5], r[6]) for r in log]
        mid = speeds[30:-30]
        self.assertGreater(min(mid), 0.2)

    def test_altitude_follows_path(self):
        veh, f, log = fly([(0, 0, -10), (10, 0, -10), (20, 0, -15)])
        self.assertTrue(f.done)
        self.assertLess(abs(veh.z + 15), 0.6)

    def test_noisy_slam_pose_stays_smooth(self):
        # Pose feedback at 10 Hz with 5 cm jitter and 0.1 s latency, like a SLAM stream.
        import random

        rnd = random.Random(1)
        pts = rounded_square(0, 0, -10, 0.0, 15.0, 2.5)
        veh = SimVehicle(0, 0, -10, 0.0)
        f = PathFollower(Path(pts), start_yaw_deg=0.0)
        hist = []
        t, backward = 0.0, 0.0
        while t < 300 and not f.done:
            hist.append((veh.x, veh.y, veh.z, veh.yaw))
            mx, my, mz, myaw = hist[max(0, len(hist) - 2)]
            cmd = f.step(mx + rnd.gauss(0, 0.05), my + rnd.gauss(0, 0.05), mz, myaw + rnd.gauss(0, 1.0), 0.1)
            veh.step(cmd.vx, cmd.vy, cmd.z, cmd.yaw_deg, 0.1)
            h = math.radians(f.path.heading_at(f.s))
            backward = max(backward, -(cmd.vx * math.cos(h) + cmd.vy * math.sin(h)))
            t += 0.1
        self.assertTrue(f.done)
        # Only the final settle at the goal may come back, slowly (settle_v_max).
        self.assertLessEqual(backward, 0.3 + 1e-9)

    def test_settles_back_after_overshoot_or_drift(self):
        veh = SimVehicle(0, 0, -10, 0.0)
        f = PathFollower(Path([(0, 0, -10), (10, 0, -10)]), start_yaw_deg=0.0)
        for _ in range(400):
            cmd = f.step(veh.x, veh.y, veh.z, veh.yaw, 0.1)
            veh.step(cmd.vx, cmd.vy, cmd.z, cmd.yaw_deg, 0.1)
            if cmd.done:
                break
        # Something (wind, PX4 velocity-mode drift) pushes the drone 2 m past the goal before it is done.
        f.done = False
        veh.x += 2.0
        for _ in range(200):
            cmd = f.step(veh.x, veh.y, veh.z, veh.yaw, 0.1)
            veh.step(cmd.vx, cmd.vy, cmd.z, cmd.yaw_deg, 0.1)
            self.assertLessEqual(math.hypot(cmd.vx, cmd.vy), 0.3 + 1e-9)
            if cmd.done:
                break
        self.assertTrue(f.done)
        self.assertLess(abs(veh.x - 10.0), 0.4)
        self.assertLess(abs(norm_deg(veh.yaw)), 1.0)  # came back without turning around


if __name__ == "__main__":
    unittest.main()
