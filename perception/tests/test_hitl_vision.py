"""Camera discovery checks in the original HITL scene, independent of truth plans."""

from dataclasses import replace
import math
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import hitl_sim as server
from hitl_vision import VisionMission
from eecs149_robot.tag_delivery import zone_corners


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
        self.mission.map_path = Path(self.mission.temp.name) / "memory.json"
        self.mission.memory.path = None

    def cover_camera_views(self, positions=None):
        clock = [1.0]

        def tick():
            clock[0] += 0.1
            return clock[0]

        with patch("hitl_vision.time.monotonic", tick):
            for x, y in positions or [(0, 0), (0, 0.18), (0, -0.14)]:
                if any(
                    t and math.hypot(x - t.x, y - t.y) < 0.22
                    for t in (self.mission.memory.get("tag", str(i)) for i in range(4))
                ):
                    continue
                for angle in range(0, 360, 3):
                    server.LATEST_POSE.update(x=x * 100, y=y * 100, theta=angle)
                    self.mission.observe()
                if all(
                    len(self.mission.memory.available(c)) == 4
                    for c in ("red", "green", "blue")
                ):
                    break

    def test_additional_random_layouts_are_camera_discoverable(self):
        positions = [
            (0, 0),
            (0, 0.18),
            (0, -0.14),
            (-0.25, -0.25),
            (0.25, -0.25),
            (0, -0.3),
            (-0.14, 0.14),
            (0.14, 0.14),
            (0, 0.28),
            (-0.40, -0.40),
            (0.40, -0.40),
        ]
        for seed in (23, 8, 310, 1001):
            self.mission = VisionMission(server, seed)
            self.addCleanup(self.mission.temp.cleanup)
            self.mission.memory.path = None
            self.cover_camera_views(positions)
            self.assertEqual(self.mission.snapshot()["remembered"], 16)
            self.assertEqual(
                self.mission.snapshot()["stock"], dict(red=4, green=4, blue=4)
            )

    def test_original_arena_four_cubes_per_source_and_empty_map(self):
        self.assertEqual(self.mission.snapshot()["remembered"], 0)
        self.assertEqual(self.mission.snapshot()["cubes"], [])
        self.assertEqual(self.mission.snapshot()["tags"], [])
        for color, x, y in [
            ("red", -0.4, 0.35),
            ("green", 0, 0.55),
            ("blue", 0.4, 0.35),
        ]:
            cubes = [c for c in self.mission.scene.cubes.values() if c.color == color]
            self.assertEqual(len(cubes), 4)
            self.assertAlmostEqual(sum(c.x for c in cubes) / 4, x)
            self.assertAlmostEqual(sum(c.y for c in cubes) / 4, y)
        self.assertEqual(
            self.mission.task()["regions"][0]["bounds"],
            dict(x_min=-100, x_max=100, y_min=-100, y_max=100),
        )
        self.assertEqual(
            len(self.mission.task()["regions"]), 2
        )  # no target pose priors

    def test_person_four_is_confirmed_during_first_home_camera_sweep(self):
        for seed in (149, 23, 8, 310, 1001):
            with self.subTest(seed=seed):
                self.mission = VisionMission(server, seed)
                self.addCleanup(self.mission.temp.cleanup)
                self.mission.memory.path = None
                self.cover_camera_views([(0, 0)])
                observed = self.mission.memory.get("tag", "3")
                self.assertIsNotNone(observed)
                actual = self.mission.scene.stations[3]
                self.assertGreaterEqual(math.hypot(actual.x, actual.y), 0.42)
                self.assertLessEqual(math.hypot(actual.x, actual.y), 0.46)
                self.assertLess(
                    math.hypot(observed.x - actual.x, observed.y - actual.y), 0.01
                )

    def test_random_recipient_squares_fit_arena(self):
        for seed in (149, 23, 8, 310):
            m = VisionMission(server, seed)
            self.addCleanup(m.temp.cleanup)
            for i, s in enumerate(m.scene.stations):
                self.assertTrue(np.all(np.abs(zone_corners(s)) < 0.9))
                for other in m.scene.stations[:i]:
                    self.assertGreater(math.hypot(s.x - other.x, s.y - other.y), 0.45)
            if seed == 149:
                self.assertEqual(m.scene.stations, self.mission.scene.stations)
            else:
                self.assertNotEqual(m.scene.stations, self.mission.scene.stations)

    def test_preview_does_not_populate_robot_memory(self):
        self.mission.observe(update_map=False)
        self.assertEqual(self.mission.snapshot()["remembered"], 0)
        self.assertEqual(self.mission.frames, 0)

    def test_all_objects_are_learned_from_pixels_and_remembered_out_of_view(self):
        self.cover_camera_views()
        snapshot = self.mission.snapshot()
        self.assertEqual(snapshot["remembered"], 16)
        self.assertEqual(snapshot["stock"], {"red": 4, "green": 4, "blue": 4})
        self.assertEqual({t["id"] for t in snapshot["tags"]}, {0, 1, 2, 3})
        self.assertLess(
            max(
                r["error_mm"] for r in self.mission.scene.audit_map(self.mission.memory)
            ),
            10,
        )
        with patch.object(
            self.mission.scene,
            "render",
            return_value=np.full((480, 640, 3), 155, np.uint8),
        ):
            self.mission.observe()
        remembered = self.mission.snapshot()["map"]["landmarks"]
        self.assertEqual(len(remembered), 16)
        self.assertTrue(all(not item["visible"] for item in remembered))
        self.assertEqual(
            self.mission.snapshot()["stock"], {"red": 4, "green": 4, "blue": 4}
        )

    def test_altered_world_is_measured_without_using_original_target_coordinates(self):
        for key, cube in list(self.mission.scene.cubes.items()):
            if cube.color == "red":
                self.mission.scene.cubes[key] = replace(
                    cube, x=cube.x - 0.04, y=cube.y + 0.025
                )
        self.cover_camera_views()
        stock = self.mission.memory.available("red")
        self.assertEqual(len(stock), 4)
        self.assertAlmostEqual(sum(c.x for c in stock) / 4, -0.44, delta=0.008)
        self.assertAlmostEqual(sum(c.y for c in stock) / 4, 0.375, delta=0.008)
        # Selection uses the learned map only; renderer coordinates can be absent.
        self.mission.scene.cubes = {}
        key, stage = self.mission.choose_source("red")
        self.assertTrue(key.startswith("red-"))

    def test_black_camera_cannot_discover_or_authorize_pickup(self):
        with patch.object(
            self.mission.scene,
            "render",
            return_value=np.full((480, 640, 3), 155, np.uint8),
        ):
            for _ in range(5):
                self.mission.observe()
        self.assertEqual(self.mission.memory.snapshot()["landmarks"], [])
        with self.assertRaisesRegex(RuntimeError, "No confirmed"):
            self.mission.choose_source("blue")

    def test_stopped_discovery_sends_no_pick_or_drop(self):
        calls = [0]

        def stop_after_frame(_):
            calls[0] += 1
            if calls[0] > 1:
                server.REACH_STOP_EVENT.set()
            return True

        with (
            patch.object(server, "send_robot_cmd"),
            patch.object(server, "_execute_arm_action") as arm,
            patch.object(server, "_sleep_interruptible", side_effect=stop_after_frame),
        ):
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
