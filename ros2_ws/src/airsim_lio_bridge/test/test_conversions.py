import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from airsim_lio_bridge.conversions import (  # noqa: E402
    POINT_DTYPE,
    build_points,
    clean_points,
    frd_to_flu_points,
    ned_frd_quat_to_enu_flu,
    snapshot_times,
    ring_index,
    voxel_downsample,
    write_cloud_atomic,
    xyz_from_cloud_bytes,
)


def quat_to_mat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_quat(deg):
    a = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(a), math.cos(a))


class ConversionsTest(unittest.TestCase):
    def test_orientation_ned_to_enu(self):
        # Level drone heading north-east (yaw +45 in NED) -> yaw +45 from east ... i.e. ENU yaw = 90 - 45.
        r = quat_to_mat(ned_frd_quat_to_enu_flu(yaw_quat(45.0)))
        fwd = r @ np.array([1.0, 0.0, 0.0])  # body forward in ENU
        self.assertAlmostEqual(math.degrees(math.atan2(fwd[1], fwd[0])), 45.0, places=6)
        up = r @ np.array([0.0, 0.0, 1.0])
        np.testing.assert_allclose(up, [0, 0, 1], atol=1e-9)
        # Heading east in NED (yaw 90) -> ENU heading 0 (along +x east)
        fwd = quat_to_mat(ned_frd_quat_to_enu_flu(yaw_quat(90.0))) @ np.array([1.0, 0, 0])
        np.testing.assert_allclose(fwd, [1, 0, 0], atol=1e-9)

    def test_gravity_reading_flips(self):
        # Level IMU in FRD reads -g on z (specific force); in FLU it must read +g.
        acc = frd_to_flu_points(np.array([[0.0, 0.0, -9.81]]))
        self.assertAlmostEqual(float(acc[0, 2]), 9.81, places=5)

    def _airsim_like_scan(self, n_scan=16, steps=900, lower=-15.0, upper=15.0, clockwise=True):
        pts = []
        for i in range(steps):
            az = math.radians(i * 360.0 / steps) * (1 if clockwise else -1)
            for ch in range(n_scan):
                el = math.radians(lower + ch * (upper - lower) / (n_scan - 1))
                r = 20.0
                pts.append([r * math.cos(el) * math.cos(az), r * math.cos(el) * math.sin(az), r * math.sin(el)])
        return np.array(pts, dtype=np.float32)

    def test_ring_and_time(self):
        for clockwise in (True, False):
            xyz = self._airsim_like_scan(clockwise=clockwise)
            ring = ring_index(xyz, 16, -15.0, 15.0)
            self.assertEqual(int(ring.min()), 0)
            self.assertEqual(int(ring.max()), 15)
            np.testing.assert_array_equal(ring[:16], np.arange(16))
            # A sweep is an instant snapshot: no per-point time, except the tail that spans IMU samples.
            t = snapshot_times(len(xyz))
            self.assertEqual(len(t), len(xyz))
            self.assertEqual(float(np.abs(t[:-1]).max()), 0.0)
            self.assertGreater(float(t[-1]), 0.02)

    def test_clean_and_pack(self):
        xyz = np.array([[1, 0, 0], [np.nan, 0, 0], [0.1, 0, 0], [200, 0, 0], [0, 5, 0]], dtype=np.float32)
        c = clean_points(xyz, 0.5, 100.0)
        self.assertEqual(c.shape[0], 2)
        pts = build_points(c, ring_index(c, 16, -15, 15), snapshot_times(len(c)))
        self.assertEqual(pts.dtype.itemsize, 24)
        self.assertEqual(POINT_DTYPE.fields["ring"][1], 16)
        back = xyz_from_cloud_bytes(pts.tobytes(), 24, (0, 4, 8))
        np.testing.assert_allclose(back, c)



class VoxelTest(unittest.TestCase):
    def test_one_centroid_per_voxel_and_cap(self):
        pts = np.array([[0.01, 0.01, 0.0], [0.09, 0.09, 0.0], [1.05, 0.0, 0.0], [np.nan, 0, 0]], dtype=np.float32)
        out = voxel_downsample(pts, 0.1)
        self.assertEqual(out.shape, (2, 3))
        self.assertTrue(np.allclose(sorted(out[:, 0].tolist()), [0.05, 1.05], atol=1e-5))
        grid = np.random.default_rng(0).uniform(-10, 10, (5000, 3)).astype(np.float32)
        self.assertLessEqual(voxel_downsample(grid, 0.5, max_points=1000).shape[0], 1000)

    def test_cloud_file_roundtrip(self):
        import tempfile

        pts = np.arange(12, dtype=np.float32).reshape(4, 3)
        with tempfile.TemporaryDirectory() as d:
            f = os.path.join(d, "c.bin")
            write_cloud_atomic(f, pts)
            back = np.fromfile(f, dtype="<f4").reshape(-1, 3)
        self.assertTrue(np.array_equal(back, pts))


if __name__ == "__main__":
    unittest.main()
