import unittest

import numpy as np

from robot_runtime.contracts import OBSERVATION_SIZE, build_observation, normalize_yolo_offset
from robot_runtime.inference_wrapper import SafetyLimiter


class ContractTests(unittest.TestCase):
    def test_missing_packet(self):
        vector = build_observation({})
        self.assertEqual((OBSERVATION_SIZE,), vector.shape)
        np.testing.assert_array_equal(
            vector,
            np.array([1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0], dtype=np.float32),
        )

    def test_yolo_offset(self):
        self.assertEqual(-1.0, normalize_yolo_offset(0, 640))
        self.assertEqual(0.0, normalize_yolo_offset(320, 640))
        self.assertEqual(1.0, normalize_yolo_offset(640, 640))

    def test_safety_stops_stale_ranges(self):
        safe = SafetyLimiter().filter(
            np.ones(3, dtype=np.float32), {}, 0.1, ranges_fresh=False
        )
        self.assertEqual(0.0, safe.throttle)
        self.assertEqual("stale_obstacle_sensors", safe.stop_reason)


if __name__ == "__main__":
    unittest.main()
