"""Ground truth for rendering/evaluation only; the mission never plans from it."""

from dataclasses import replace
import math
import numpy as np
from eecs149_robot.vision_simulation import render_camera
from eecs149_robot.tag_delivery import (
    RecipientStation,
    render_stations,
    footprint_inside,
    zone_corners,
)
from eecs149_robot.grasp_alignment import CubeObservation
from eecs149_robot.visual_grasp import grasp_errors
from eecs149_robot.motion import wrap


class SceneFixture:
    def __init__(self, seed):
        rng = np.random.default_rng(seed)
        self.cubes = {}
        for color, x, y, yaw in [
            ("red", -0.4, 0.35, 0),
            ("green", 0, 0.55, 15),
            ("blue", 0.4, 0.35, -20),
        ]:
            for j, (dx, dy) in enumerate(
                [(-0.065, -0.065), (0.065, -0.065), (-0.065, 0.065), (0.065, 0.065)]
            ):
                self.cubes[f"{color}-{j}"] = CubeObservation(
                    color, x + dx, y + dy, math.radians(yaw), 0.045, 0
                )
        self.initial = dict(self.cubes)
        self.states = {key: "source" for key in self.cubes}
        # Reserve a nearby, home-facing Person 4 before sampling the others.
        # Its randomized 42–46 cm range keeps the full marker in view during
        # the first rotation at home; target coordinates remain renderer-only.
        near_rng = np.random.default_rng([seed, 3])
        bearing = float(near_rng.uniform(math.radians(-115), math.radians(-105)))
        distance = float(near_rng.uniform(0.42, 0.46))
        nearby = RecipientStation(
            3,
            "Person 4",
            (0, 0),
            distance * math.cos(bearing),
            distance * math.sin(bearing),
            bearing + math.pi + float(near_rng.uniform(-0.05, 0.05)),
        )
        self.stations = []
        for i in range(3):
            for _ in range(5000):
                p = rng.uniform([-0.75, -0.75], [0.75, 0.05])
                if np.linalg.norm(p) < 0.42 or any(
                    np.linalg.norm(p - [s.x, s.y]) < 0.45
                    for s in [*self.stations, nearby]
                ):
                    continue
                yaw = math.atan2(-p[1], -p[0]) + float(rng.uniform(-0.15, 0.15))
                self.stations.append(
                    RecipientStation(
                        i, f"Person {i + 1}", (0, 0), float(p[0]), float(p[1]), yaw
                    )
                )
                break
            else:
                raise RuntimeError("Cannot sample separated recipients")
        self.stations.append(nearby)
        self.held = None

    def reset(self):
        self.cubes = dict(self.initial)
        self.states = {key: "source" for key in self.cubes}
        self.held = None

    def render(self, pose, camera):
        frame = render_stations(pose, self.stations, camera)
        return render_camera(
            pose,
            [c for key, c in self.cubes.items() if self.states[key] != "carried"],
            camera,
            background=frame,
        )

    def pickup(self, color, pose):
        # Simulation contact surrogate: choose the nearest real source cube to
        # the actual gripper. This result is an evaluation, not a navigation input.
        eligible = [
            (grasp_errors(pose, c, 0.2), key, c)
            for key, c in self.cubes.items()
            if c.color == color and self.states[key] == "source"
        ]
        (error, angle), key, cube = min(eligible, key=lambda row: row[0][0])
        success = error < 0.01 and angle < math.radians(3)
        if success:
            self.states[key] = "carried"
            self.held = key
        return dict(
            success=success,
            truth_id=key,
            center_error_mm=error * 1000,
            face_error_deg=math.degrees(angle),
            source=True,
        )

    def drop(self, pose, tag_id):
        if self.held is None:
            raise RuntimeError("Mock arm holds no source cube")
        tip = np.array([pose.x, pose.y]) + 0.2 * np.array(
            [math.cos(pose.theta), math.sin(pose.theta)]
        )
        cube = self.cubes[self.held]
        self.cubes[self.held] = replace(
            cube, x=float(tip[0]), y=float(tip[1]), yaw=pose.theta
        )
        self.states[self.held] = "delivered"
        self.held = None
        s = self.stations[tag_id]
        angle = abs(math.degrees(wrap(pose.theta - s.yaw - math.pi)))
        inside = footprint_inside(tip, pose.theta, cube.side_m, s)
        return dict(
            inside=inside,
            center_error_mm=float(np.linalg.norm(tip - s.zone_center()) * 1000),
            facing_error_deg=angle,
            success=inside and angle < 3,
        )

    def audit_map(self, memory):
        errors = []
        for row in memory.snapshot()["landmarks"]:
            if not row["confirmed"]:
                continue
            if row["kind"] == "tag":
                truth = self.stations[int(row["key"])]
                error = math.hypot(row["x"] - truth.x, row["y"] - truth.y)
            else:
                truth = min(
                    (c for c in self.cubes.values() if c.color == row["color"]),
                    key=lambda c: math.hypot(c.x - row["x"], c.y - row["y"]),
                )
                error = math.hypot(row["x"] - truth.x, row["y"] - truth.y)
            errors.append(dict(kind=row["kind"], key=row["key"], error_mm=error * 1000))
        return errors

    def display(self):
        return dict(
            cubes=[
                dict(
                    color=c.color,
                    x=c.x * 100,
                    y=c.y * 100,
                    yaw=math.degrees(c.yaw),
                    state=self.states[key],
                )
                for key, c in self.cubes.items()
            ],
            tags=[
                dict(
                    id=s.tag_id,
                    x=s.x * 100,
                    y=s.y * 100,
                    yaw=math.degrees(s.yaw),
                    zone=(zone_corners(s) * 100).tolist(),
                )
                for s in self.stations
            ],
        )
