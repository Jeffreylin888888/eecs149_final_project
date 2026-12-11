"""Checks for the RGB mode in the original HITL arena."""

import math
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import hitl_sim as server
from hitl_vision import VisionMission
from eecs149_robot.tag_delivery import observed_zone, zone_corners
import numpy as np


class HITLVisionTests(unittest.TestCase):
    def setUp(self):
        for name, value in {
            "DEMO_MODE": True,
            "REACH_STOP_EVENT": threading.Event(),
            "LATEST_POSE": {"x": 0.0, "y": 0.0, "theta": 90.0},
            "BROADCASTER": Mock(),
            "DEMO_VISION_TWIST": None,
        }.items():
            p = patch.object(server, name, value)
            p.start()
            self.addCleanup(p.stop)
        self.mission = VisionMission(server, 149)
        self.addCleanup(self.mission.temp.cleanup)

    def test_original_arena_and_pickup_centers(self):
        self.assertEqual(
            [(c.x * 100, round(c.y * 100)) for c in self.mission.cubes],
            [(-40, 35), (0, 55), (40, 35)],
        )
        self.assertEqual(
            self.mission.task()["regions"][0]["bounds"],
            dict(x_min=-100, x_max=100, y_min=-100, y_max=100),
        )
        self.assertEqual([s.tag_id for s in self.mission.stations], [0, 1, 2, 3])

    def test_random_stations_fit_arena_and_are_reproducible(self):
        for seed in (149, 23, 8, 310):
            m = VisionMission(server, seed)
            self.addCleanup(m.temp.cleanup)
            for i, s in enumerate(m.stations):
                self.assertTrue(np.all(np.abs(zone_corners(s)) < 0.9))
                for other in m.stations[:i]:
                    self.assertGreater(math.hypot(s.x - other.x, s.y - other.y), 0.45)
            if seed == 149:
                self.assertEqual(m.stations, self.mission.stations)
            else:
                self.assertNotEqual(m.stations, self.mission.stations)

    def test_all_four_tags_decode_in_original_arena(self):
        for s in self.mission.stations:
            n = np.array([math.cos(s.yaw), math.sin(s.yaw)])
            p = s.zone_center() + 0.3 * n
            server.LATEST_POSE.update(
                x=p[0] * 100, y=p[1] * 100, theta=math.degrees(s.yaw + math.pi)
            )
            pose, now, _, tags = self.mission.observe()
            self.assertIn(s.tag_id, [tag_id for tag_id, _ in tags])
            estimate = observed_zone(tags, s, self.mission.camera, pose, now)
            self.assertIsNotNone(estimate)
            self.assertLess(
                np.linalg.norm(
                    [estimate.x - s.zone_center()[0], estimate.y - s.zone_center()[1]]
                ),
                0.015,
            )

    def test_no_cube_observation_blocks_original_arm_command(self):
        c = self.mission.cubes[0]
        server.LATEST_POSE.update(x=(c.x - 0.3) * 100, y=c.y * 100, theta=0)
        sleeps = 0

        def stop_after_frame(_):
            nonlocal sleeps
            sleeps += 1
            if sleeps > 1:
                server.REACH_STOP_EVENT.set()
            return True

        with (
            patch.object(self.mission, "navigate"),
            patch.object(
                self.mission,
                "observe",
                side_effect=lambda: (self.mission.pose(), time.monotonic(), [], []),
            ),
            patch.object(server, "send_robot_cmd"),
            patch.object(server, "_execute_arm_action") as arm,
            patch.object(server, "_sleep_interruptible", side_effect=stop_after_frame),
        ):
            # Stop after the first WAITING update without waiting 45 seconds.
            with self.assertRaisesRegex(RuntimeError, "Stopped"):
                self.mission.run()
            arm.assert_not_called()
            self.assertEqual(server.DEMO_VISION_TWIST[:2], (0, 0))

    def test_physical_mode_is_rejected(self):
        server.DEMO_MODE = False
        with patch.object(server, "send_robot_cmd") as cmd:
            with self.assertRaisesRegex(RuntimeError, "--demo"):
                self.mission.run()
            cmd.assert_not_called()


if __name__ == "__main__":
    unittest.main()
