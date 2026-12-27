"""WSL's wall clock can step by seconds and back; SLAM timing must not notice."""
import json
import sys
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "slam_web"))

from app.nav_estimator import NavEstimator, VehicleState  # noqa: E402
from app.slam_packet import parse, to_sample  # noqa: E402


def packet(x, wall):
    return json.dumps({"v": 2, "frame": "flu", "p": [x, 0, 0], "q": [0, 0, 0, 1], "ts": wall, "mono": time.monotonic()}).encode()


class ClockJumpTests(unittest.TestCase):
    def test_wall_clock_steps_do_not_reset_slam(self):
        est = NavEstimator()
        real = time.time
        for i in range(20):
            step = 5.0 if i % 4 == 1 else 0.0
            with mock.patch("time.time", lambda: real() + step):
                est.update_vehicle(VehicleState(i * 0.1, 0, -10, 0, 0, 0, 0.0))
                est.update_slam(to_sample(parse(packet(i * 0.1, time.time()))))
                nav = est.nav_pose()
            self.assertEqual(nav.source, "slam")
            self.assertLess(nav.slam_age_s, 0.5)
        self.assertEqual(est.resets, 0)

    def test_epoch_only_sender_is_converted(self):
        raw = json.dumps({"p": [0, 0, 0], "q": [0, 0, 0, 1], "ts": time.time() - 0.2}).encode()
        d = parse(raw)
        self.assertEqual(d["ts_source"], "sender")
        self.assertAlmostEqual(time.monotonic() - d["ts"], 0.2, delta=0.05)


if __name__ == "__main__":
    unittest.main()
