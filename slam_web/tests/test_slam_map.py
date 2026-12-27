"""SLAM map -> nav frame: the map must land exactly where the drone's nav pose says it is."""

from __future__ import annotations

import math
import os
import struct
import sys
import unittest
import zlib

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "slam_web"))

from app.nav_estimator import NavEstimator, SlamSample, VehicleState  # noqa: E402
from app.slam_map import display_uv, encode_png, render_height_map, slam_points_to_nav  # noqa: E402


def flu_quat_yaw(deg: float):
    h = math.radians(deg)
    return (0.0, 0.0, math.sin(h / 2), math.cos(h / 2))


class AnchorTransformTest(unittest.TestCase):
    def test_slam_points_match_nav_pose(self):
        est = NavEstimator()
        # Vehicle at (5, -3, -10) heading 70 deg when SLAM starts; SLAM frame starts at its own origin.
        est.update_vehicle(VehicleState(5.0, -3.0, -10.0, 0, 0, 0, 70.0, ts=0.0))
        est.update_slam(SlamSample(0.0, 0.0, 0.0, quat=flu_quat_yaw(0.0), frame="flu", ts=0.0))
        anchor = est.anchor_info()
        # Later the sensor is at (4, 2, 1) FLU in the SLAM frame.
        est.update_vehicle(VehicleState(0, 0, 0, 0, 0, 0, 70.0, ts=1.0))
        nav = est.update_slam(SlamSample(4.0, 2.0, 1.0, quat=flu_quat_yaw(0.0), frame="flu", ts=1.0))
        p = slam_points_to_nav(np.array([[4.0, 2.0, 1.0]]), "flu", anchor)[0]
        self.assertAlmostEqual(p[0], nav[0], places=6)
        self.assertAlmostEqual(p[1], nav[1], places=6)
        self.assertAlmostEqual(p[2], nav[2], places=6)

    def test_forward_in_slam_is_heading_in_nav(self):
        anchor = {"nav_ref": [0, 0, 0], "slam_body_ref": [0, 0, 0], "rotation_deg": 90.0}
        # 10 m forward (FLU x) with a 90 deg anchor rotation -> 10 m east (NED y).
        p = slam_points_to_nav(np.array([[10.0, 0.0, 0.0]]), "flu", anchor)[0]
        self.assertAlmostEqual(p[0], 0.0, places=6)
        self.assertAlmostEqual(p[1], 10.0, places=6)
        # 3 m up in FLU is z = -3 in NED.
        p = slam_points_to_nav(np.array([[0.0, 0.0, 3.0]]), "flu", anchor)[0]
        self.assertAlmostEqual(p[2], -3.0, places=6)


class DisplayAxesTest(unittest.TestCase):
    def test_matches_frontend(self):
        # frontend airsimXYToSlamMapLatLng: en_up -> [lat, lng] = [-x, y]
        x, y = np.array([2.0]), np.array([5.0])
        u, v = display_uv(x, y, "en_up")
        self.assertEqual((v[0], u[0]), (-2.0, 5.0))
        u, v = display_uv(x, y, "ne_up")
        self.assertEqual((v[0], u[0]), (-5.0, 2.0))


class HeightMapTest(unittest.TestCase):
    def test_png_and_cells(self):
        rng = np.random.default_rng(1)
        ground = np.c_[rng.uniform(-20, 20, 4000), rng.uniform(-20, 20, 4000), np.zeros(4000)]
        # A 4 m tall box at x 5..7, y -2..0 (NED z negative is up).
        box = np.c_[rng.uniform(5, 7, 800), rng.uniform(-2, 0, 800), -rng.uniform(0, 4, 800)]
        hm = render_height_map(np.vstack([ground, box]), res=0.5, axes="en_up")
        self.assertIsNotNone(hm)
        png = hm["png"]
        self.assertTrue(png.startswith(b"\x89PNG"))
        w, h = struct.unpack(">II", png[16:24])
        self.assertEqual((w, h), (hm["width"], hm["height"]))
        self.assertAlmostEqual(hm["max_height_m"], 4.0, delta=0.2)
        # Decode and check the box cell is opaque (obstacle) and a far cell is translucent ground.
        idat = png[png.index(b"IDAT") + 4: png.index(b"IEND") - 8]
        raw = np.frombuffer(zlib.decompress(idat), dtype=np.uint8).reshape(h, 1 + w * 4)[:, 1:].reshape(h, w, 4)
        (v0, u0), _ = hm["bounds"]
        v1 = hm["bounds"][1][0]

        def px(x, y):
            u, v = display_uv(np.array([x]), np.array([y]), "en_up")
            return raw[int((v1 - v[0]) / hm["res"]), int((u[0] - u0) / hm["res"])]

        self.assertEqual(px(6.0, -1.0)[3], 255)
        self.assertLess(px(-15.0, 15.0)[3], 255)

    def test_encode_png_size(self):
        png = encode_png(np.zeros((3, 5, 4), dtype=np.uint8))
        self.assertEqual(struct.unpack(">II", png[16:24]), (5, 3))


if __name__ == "__main__":
    unittest.main()
