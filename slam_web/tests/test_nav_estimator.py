from __future__ import annotations

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "slam_web"))

from app.nav_estimator import _FRAME_TO_FRD, NavEstimator, SlamSample, VehicleState, _matmul, _matvec, _transpose  # noqa: E402


def rz(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def mat_to_quat(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)


class FakeSlam:
    """Produces SLAM samples for a body trajectory, in the given SLAM frame convention."""

    def __init__(self, frame, offset_frd, p0, yaw0):
        self.frame, self.o = frame, offset_frd
        self.m = _FRAME_TO_FRD[frame]
        self.ps0 = None
        self.yaw0 = yaw0
        self.p0 = p0

    def sample(self, p, yaw, ts):
        r_nb = rz(yaw)
        off = _matvec(r_nb, self.o)
        ps = (p[0] + off[0], p[1] + off[1], p[2] + off[2])
        if self.ps0 is None:
            self.ps0 = ps
        d = (ps[0] - self.ps0[0], ps[1] - self.ps0[1], ps[2] - self.ps0[2])
        p_w = _matvec(rz(-self.yaw0), d)
        r_wb = rz(yaw - self.yaw0)
        mt = _transpose(self.m)
        p_slam = _matvec(mt, p_w)
        r_ws = _matmul(_matmul(mt, r_wb), self.m)
        return SlamSample(*p_slam, quat=mat_to_quat(r_ws), frame=self.frame, ts=ts)


def trajectory(t):
    # A curve with heading following the tangent.
    x, y = 3.0 * t, 8.0 * math.sin(t / 3.0)
    yaw = math.degrees(math.atan2((8.0 / 3.0) * math.cos(t / 3.0), 3.0))
    return (10.0 + x, -5.0 + y, -10.0 - 0.1 * t), yaw


class NavEstimatorTest(unittest.TestCase):
    def _run(self, frame, offset):
        p0, yaw0 = trajectory(0.0)
        slam = FakeSlam(frame, offset, p0, yaw0)
        est = NavEstimator(sensor_offset_frd=offset)
        worst = 0.0
        for k in range(200):
            t = k * 0.1
            p, yaw = trajectory(t)
            est.update_vehicle(VehicleState(*p, 0.0, 0.0, 0.0, yaw, ts=t))
            nav = est.update_slam(slam.sample(p, yaw, t))
            self.assertIsNotNone(nav)
            worst = max(worst, math.dist(nav[:3], p), abs((nav[3] - yaw + 180) % 360 - 180) / 10.0)
        return worst

    def test_lio_sam_flu_frame(self):
        self.assertLess(self._run("flu", (0.0, 0.0, -0.15)), 1e-6)

    def test_orb_camera_frame_with_lever_arm(self):
        self.assertLess(self._run("cam_rdf", (0.25, 0.0, -0.30)), 1e-6)

    def test_slam_drives_nav_not_vehicle(self):
        # After anchoring, a drifting vehicle estimate must not move the nav pose.
        p0, yaw0 = trajectory(0.0)
        slam = FakeSlam("flu", (0, 0, 0), p0, yaw0)
        est = NavEstimator(offset_alpha=1.0)  # no smoothing: check the offset itself
        est.update_vehicle(VehicleState(*p0, 0, 0, 0, yaw0, ts=0.0))
        est.update_slam(slam.sample(p0, yaw0, 0.0))
        p1, yaw1 = trajectory(1.0)
        est.update_vehicle(VehicleState(p1[0] + 3.0, p1[1] - 2.0, p1[2], 1.0, 0.0, 0.0, yaw1 + 10.0, ts=1.0))
        nav = est.update_slam(slam.sample(p1, yaw1, 1.0))
        self.assertLess(math.dist(nav[:3], p1), 1e-6)
        pose = est.nav_pose(now=1.0)
        self.assertEqual(pose.source, "slam")
        # Commands are rotated into the drifted vehicle frame.
        vx, vy, z, yaw = est.nav_to_vehicle(pose, 1.0, 0.0, -10.0, pose.yaw_deg)
        self.assertAlmostEqual(math.degrees(math.atan2(vy, vx)), 10.0, places=6)
        self.assertAlmostEqual((yaw - (pose.yaw_deg + 10.0) + 180) % 360 - 180, 0.0, places=6)

    def test_stale_slam_falls_back_to_vehicle(self):
        est = NavEstimator(stale_s=0.5)
        est.update_vehicle(VehicleState(1, 2, -3, 0, 0, 0, 0, ts=0.0))
        est.update_slam(SlamSample(0, 0, 0, quat=(0, 0, 0, 1), frame="flu", ts=0.0))
        self.assertEqual(est.nav_pose(now=0.2).source, "slam")
        self.assertEqual(est.nav_pose(now=2.0).source, "vehicle")

    def test_relocalization_jump_reanchors(self):
        est = NavEstimator(jump_m=4.0)
        est.update_vehicle(VehicleState(0, 0, -10, 0, 0, 0, 0, ts=0.0))
        est.update_slam(SlamSample(0, 0, 0, quat=(0, 0, 0, 1), frame="flu", ts=0.0))
        for k, x in enumerate((2.0, 4.0, 6.0)):
            est.update_slam(SlamSample(x, 0, 0, quat=(0, 0, 0, 1), frame="flu", ts=0.1 * (k + 1)))
        # SLAM resets its origin: position jumps 6 m back to 0 although the drone kept moving.
        nav = est.update_slam(SlamSample(0, 0, 0, quat=(0, 0, 0, 1), frame="flu", ts=0.4))
        self.assertLess(abs(nav[0] - 6.0), 1e-6)  # continues from the last good nav pose
        self.assertEqual(est.resets, 1)
        nav = est.update_slam(SlamSample(0.5, 0, 0, quat=(0, 0, 0, 1), frame="flu", ts=0.5))
        self.assertLess(abs(nav[0] - 6.5), 1e-6)


class DivergenceGuardTest(unittest.TestCase):
    def test_runaway_slam_falls_back_to_vehicle(self):
        est = NavEstimator(max_disagree_m=8.0)
        t = 0.0
        # Normal tracking: SLAM follows the vehicle for 10 s.
        for i in range(100):
            t = i * 0.1
            est.update_vehicle(VehicleState(i * 0.1, 0.0, -10.0, 1.0, 0.0, 0.0, 0.0, ts=t))
            est.update_slam(SlamSample(i * 0.1, 0.0, 10.0, quat=(0.0, 0.0, 0.0, 1.0), frame="flu", ts=t))
        self.assertFalse(est.diverged)
        self.assertEqual(est.nav_pose(now=t).source, "slam")
        # SLAM runs away (0.5 m per sample, the vehicle stays put): guard trips within ~2 s.
        x = 9.9
        for i in range(100, 140):
            t = i * 0.1
            x += 0.5
            est.update_vehicle(VehicleState(9.9, 0.0, -10.0, 0.0, 0.0, 0.0, 0.0, ts=t))
            est.update_slam(SlamSample(x, 0.0, 10.0, quat=(0.0, 0.0, 0.0, 1.0), frame="flu", ts=t))
        self.assertTrue(est.diverged)
        p = est.nav_pose(now=t + 1.0)
        self.assertEqual(p.source, "vehicle")
        self.assertAlmostEqual(p.x, 9.9, places=3)
        est.reset()
        self.assertFalse(est.diverged)

    def test_disabled_by_default(self):
        est = NavEstimator()
        est.update_vehicle(VehicleState(0, 0, 0, 0, 0, 0, 0.0, ts=0.0))
        est.update_slam(SlamSample(0, 0, 0, quat=(0.0, 0.0, 0.0, 1.0), frame="flu", ts=0.0))
        est.update_vehicle(VehicleState(0, 0, 0, 0, 0, 0, 0.0, ts=0.1))
        est.update_slam(SlamSample(3.0, 0, 0, quat=(0.0, 0.0, 0.0, 1.0), frame="flu", ts=0.1))
        self.assertFalse(est.diverged)


if __name__ == "__main__":
    unittest.main()
