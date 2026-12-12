import math
from pathlib import Path
import tempfile
import unittest
from eecs149_robot.scene_memory import SceneMemory
from eecs149_robot.grasp_alignment import CubeObservation


class CameraMemoryTests(unittest.TestCase):
    def setUp(self):
        self.map = SceneMemory()

    def confirm(self, kind, key, x, y, color=""):
        for now in (1.0, 1.1, 1.2):
            self.map.observe(kind, key, x, y, 0, now, color)

    def tag_zones(self):
        for i, (x, y) in enumerate([(-0.7, -0.6), (-0.7, 0), (0.6, -0.6), (0.6, 0)]):
            self.confirm("tag", str(i), x, y)

    def test_empty_until_actual_measurements_and_repeated_confirmation(self):
        self.assertEqual(self.map.snapshot()["landmarks"], [])
        self.map.observe("tag", "0", 0.4, 0.3, 0, 1)
        self.assertIsNone(self.map.get("tag", "0"))
        self.map.observe("tag", "0", 0.4, 0.3, 0, 1.1)
        self.map.observe("tag", "0", 0.4, 0.3, 0, 1.2)
        self.assertIsNotNone(self.map.get("tag", "0"))

    def test_remembers_out_of_view_and_rejects_single_outlier(self):
        self.confirm("tag", "0", 0.4, 0.3)
        self.map.begin_frame()
        self.assertFalse(self.map.get("tag", "0").visible)
        self.assertAlmostEqual(self.map.get("tag", "0").x, 0.4)
        self.map.observe("tag", "0", -0.6, -0.6, 0, 2)
        self.assertAlmostEqual(self.map.get("tag", "0").x, 0.4)

    def test_consistent_relocation_updates_saved_pose(self):
        self.confirm("tag", "0", 0.4, 0.3)
        for t in (2.0, 2.1, 2.2):
            self.map.observe("tag", "0", 0.1, 0.2, 0, t)
        self.assertAlmostEqual(self.map.get("tag", "0").x, 0.1)
        self.assertEqual(self.map.get("tag", "0").revisions, 1)

    def test_persistence_requires_matching_odometry_frame(self):
        self.confirm("tag", "0", 0.4, 0.3)
        with tempfile.TemporaryDirectory() as d:
            self.map.path = Path(d) / "map.json"
            self.map.save(2, force=True)
            saved = SceneMemory.load(self.map.path, self.map.frame_id)
            self.assertAlmostEqual(saved.get("tag", "0").x, 0.4)
            self.assertFalse(saved.get("tag", "0").visible)
            with self.assertRaises(ValueError):
                SceneMemory.load(self.map.path, "wrong-origin")

    def test_two_blue_requests_take_different_source_cubes(self):
        self.tag_zones()
        for t in (2.0, 2.1, 2.2):
            self.map.observe_cubes(
                [
                    CubeObservation("blue", 0.2, 0.5, 0, 0.045, t),
                    CubeObservation("blue", 0.33, 0.5, 0, 0.045, t),
                ],
                t,
            )
        stock = self.map.available("blue")
        self.assertEqual(len(stock), 2)
        first = stock[0].key
        self.map.action_pose(first, 0.6, -0.5, 0, "carried")
        self.map.action_pose(first, 0.74, -0.6, 0, "delivered")
        for t in (3.0, 3.1, 3.2):
            self.map.observe_cubes(
                [CubeObservation("blue", 0.74, -0.6, 0, 0.045, t)], t
            )
        remaining = self.map.available("blue")
        self.assertEqual(len(remaining), 1)
        self.assertNotEqual(remaining[0].key, first)
        self.assertEqual(self.map.get("cube", first).state, "delivered")

    def test_unknown_cubes_in_recipient_area_never_become_stock(self):
        self.tag_zones()
        for t in (2.0, 2.1, 2.2):
            self.map.observe_cubes(
                [
                    CubeObservation("blue", 0.74, -0.6, 0, 0.045, t),
                    CubeObservation("blue", 0.74, -0.54, 0, 0.045, t),
                ],
                t,
            )
        self.assertEqual(self.map.available("blue"), [])
        self.assertTrue(
            all(
                c.state == "recipient"
                for c in self.map.items.values()
                if c.kind == "cube"
            )
        )

    def test_duplicate_stale_and_invalid_measurements_do_not_confirm(self):
        for _ in range(5):
            self.map.observe("tag", "0", 0.4, 0.3, 0, 1)
        self.assertIsNone(self.map.get("tag", "0"))
        self.assertFalse(self.map.observe("tag", "0", math.nan, 0.3, 0, 2))
        self.assertFalse(self.map.observe("tag", "0", 4, 0.3, 0, 2))


if __name__ == "__main__":
    unittest.main()
