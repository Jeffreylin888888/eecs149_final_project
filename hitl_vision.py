"""Offline RGB/ArUco delivery mode in the existing HITL/SatEX simulator.

Uses hitl_sim's pose, demo physics, waypoint PID, browser and mock UART arm.
No alternate robot state or hardware path. All dimensions remain simulation fixtures.
"""

import json
import math
from pathlib import Path
import secrets
import tempfile
import time
import cv2
import numpy as np
from eecs149_robot.vision_simulation import simulated_camera, render_camera
from eecs149_robot.tag_delivery import (
    RecipientStation,
    render_stations,
    observed_zone,
    footprint_inside,
    zone_corners,
)
from eecs149_robot.grasp_alignment import AlignmentConfig, CubeObservation
from eecs149_robot.visual_grasp import VisualGraspAligner, grasp_errors
from eecs149_robot.model import Pose
from eecs149_robot.motion import wrap
from brick_colors import BrickColorModel
from cube_faces import find_cube_faces, draw_cube_faces
from perception import TagFinder


class VisionMission:
    def __init__(self, server, seed=None):
        self.s = server
        self.seed = secrets.randbits(32) if seed is None else seed
        rng = np.random.default_rng(self.seed)
        self.camera = simulated_camera()
        self.finder = TagFinder()
        self.temp = tempfile.TemporaryDirectory(prefix="hitl-vision-")
        self.colors = BrickColorModel(str(Path(self.temp.name) / "colors.json"))
        self.cubes = [
            CubeObservation(c, x, 0.35 if i != 1 else 0.55, math.radians(a), 0.045, 0)
            for i, (c, x, a) in enumerate(
                [("red", -0.4, 0), ("green", 0, 15), ("blue", 0.4, -20)]
            )
        ]
        self.initial_cubes = list(self.cubes)
        self.cube_states = {c.color: "waiting" for c in self.cubes}
        self.stations = []
        for i in range(4):
            for attempt in range(5000):
                p = rng.uniform([-0.75, -0.75], [0.75, 0.05])
                if np.linalg.norm(p) < 0.42 or any(
                    np.linalg.norm(p - [s.x, s.y]) < 0.45 for s in self.stations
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
                raise RuntimeError("Could not sample separated recipient stations")
        self.jpeg = None
        self.report = []
        self.pickups = []
        self.current = "READY"
        self.last_seen = []

    def pose(self):
        with self.s.POSE_LOCK:
            p = self.s.LATEST_POSE.copy()
        return Pose(p["x"] / 100, p["y"] / 100, math.radians(p["theta"]))

    def snapshot(self):
        return {
            "type": "vision_state",
            "seed": self.seed,
            "status": self.current,
            "seen_ids": self.last_seen,
            "cubes": [
                dict(
                    color=c.color,
                    x=c.x * 100,
                    y=c.y * 100,
                    yaw=math.degrees(c.yaw),
                    state=self.cube_states[c.color],
                )
                for c in self.cubes
            ],
            "tags": [
                dict(
                    id=s.tag_id,
                    x=s.x * 100,
                    y=s.y * 100,
                    yaw=math.degrees(s.yaw),
                    zone=(zone_corners(s) * 100).tolist(),
                )
                for s in self.stations
            ],
            "pickups": self.pickups,
            "results": self.report,
        }

    def task(self):
        regions = [
            {
                "name": "arena",
                "role": "arena",
                "bounds": dict(x_min=-100, x_max=100, y_min=-100, y_max=100),
            },
            {
                "name": "home",
                "role": "start",
                "bounds": dict(x_min=-12, x_max=12, y_min=-12, y_max=12),
            },
        ]
        for c in self.cubes:
            regions.append(
                {
                    "name": c.color,
                    "role": "pickup",
                    "bounds": dict(
                        x_min=c.x * 100 - 8,
                        x_max=c.x * 100 + 8,
                        y_min=c.y * 100 - 8,
                        y_max=c.y * 100 + 8,
                    ),
                }
            )
        for s in self.stations:
            z = s.zone_center() * 100
            regions.append(
                {
                    "name": f"Person {s.tag_id + 1}",
                    "role": "drop",
                    "bounds": dict(
                        x_min=z[0] - 7, x_max=z[0] + 7, y_min=z[1] - 7, y_max=z[1] + 7
                    ),
                }
            )
        return dict(
            task_id="vision-delivery",
            name="RGB cubes + 4 ArUco recipients",
            regions=regions,
            obstacles=[],
            stages=[
                {
                    "action": "pickup",
                    "region": c.color,
                    "label": f"{c.color} -> Person {i + 1}",
                }
                for i, c in enumerate(self.cubes)
            ],
            waypoints=[],
            plan_steps=[],
            ltl_formula="F(pick red & F(drop ID0)) & F(pick green & F(drop ID1)) & F(pick blue & F(drop ID2))",
            vision=self.snapshot(),
        )

    def observe(self):
        pose = self.pose()
        now = time.monotonic()
        frame = render_stations(pose, self.stations, self.camera)
        visible = [c for c in self.cubes if self.cube_states[c.color] != "carried"]
        frame = render_camera(pose, visible, self.camera, background=frame)
        tags = self.finder.detect(
            cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (3, 3), 1)
        )
        faces = find_cube_faces(frame, self.colors)
        show = draw_cube_faces(frame.copy(), faces)
        for i, corners in tags:
            cv2.polylines(show, [corners.astype(np.int32)], True, (0, 255, 255), 2)
            cv2.putText(
                show,
                f"ID {i}",
                tuple(corners[0].astype(int)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 255),
                2,
            )
        self.jpeg = cv2.imencode(".jpg", show)[1].tobytes()
        self.last_seen = [i for i, _ in tags]
        return pose, now, faces, tags

    def twist(self, v, w):
        if not self.s.DEMO_MODE:
            raise RuntimeError("Vision alignment is offline-only until calibrated")
        with self.s.DEMO_LOCK:
            self.s.DEMO_CMD = "S"
            self.s.DEMO_VISION_TWIST = (v, w, time.monotonic())

    def status(self, value):
        self.current = value
        self.s.BROADCASTER.publish(
            {"type": "task_status", "status": value, "tx": "VISION"}
        )
        self.s.BROADCASTER.publish(self.snapshot())

    def navigate(self, goal):
        """Run the repository's SatEX solve + existing waypoint PID, in cm."""
        self.twist(0, 0)
        self.s.send_robot_cmd("S", publish_status=False)
        problem = json.loads(Path(self.s.REACH_TASK).read_text())
        for r in problem["workspace"]["regions"]:
            if r["name"] == "goal":
                r["b"] = [
                    -goal[0] * 100 + 1,
                    -goal[1] * 100 + 1,
                    goal[0] * 100 + 1,
                    goal[1] * 100 + 1,
                ]
        with tempfile.TemporaryDirectory(prefix="hitl-leg-") as d:
            path = Path(d) / "reach.json"
            path.write_text(json.dumps(problem))
            p = self.pose()
            plan = self.s.load_and_solve_task(
                str(path), self.s.SATEX_BIN, (p.x * 100, p.y * 100)
            )
        if self.s.REACH_STOP_EVENT.is_set():
            raise RuntimeError("Stopped")
        self.s.TASK_DATA["waypoints"] = plan["waypoints"]
        self.s.BROADCASTER.publish({"type": "task_update", "task": self.s.TASK_DATA})
        pid = self.s.WaypointPIDController()
        last = time.monotonic()
        deadline = last + 90
        for target in plan["waypoints"][1:]:
            while not self.s.REACH_STOP_EVENT.is_set():
                p = self.pose()
                if math.hypot(p.x * 100 - target[0], p.y * 100 - target[1]) < 1.5:
                    break
                now = time.monotonic()
                if now > deadline:
                    raise RuntimeError("SatEX waypoint tracking timed out")
                cmd, duty, _, _ = pid.compute(
                    p.x * 100, p.y * 100, math.degrees(p.theta), *target, now - last
                )
                last = now
                self.s._apply_pid_pulse(cmd, duty, "SatEX route to visual staging")
            pid.reset()
        self.s.send_robot_cmd("S", publish_status=False)
        if self.s.REACH_STOP_EVENT.is_set():
            raise RuntimeError("Stopped")

    def align(self, cube, station=None):
        target = station.zone_center() if station else np.array([cube.x, cube.y])
        # Coarse acquisition uses the map; precise alignment uses decoded pixels only.
        deadline = time.monotonic() + 45
        while not self.s.REACH_STOP_EVENT.is_set():
            p = self.pose()
            error = wrap(math.atan2(target[1] - p.y, target[0] - p.x) - p.theta)
            if abs(error) < 0.04:
                break
            self.twist(0, max(-0.6, min(0.6, 2 * error)))
            if time.monotonic() > deadline:
                raise RuntimeError("Camera acquisition timed out")
            self.s._sleep_interruptible(0.05)
        self.twist(0, 0)
        cfg = AlignmentConfig(
            0.20,
            0.111,
            position_tolerance_m=0.005,
            heading_tolerance_rad=math.radians(1.5),
            settle_s=0.5,
        )
        ctl = VisualGraspAligner(
            str(station.tag_id) if station else cube.color,
            cfg,
            directed=station is not None,
        )
        while not self.s.REACH_STOP_EVENT.is_set():
            pose, now, faces, tags = self.observe()
            obs = None
            if station:
                obs = observed_zone(tags, station, self.camera, pose, now)
            else:
                matches = [f for f in faces if f["color"] == cube.color]
                if len(matches) == 1:
                    try:
                        obs = self.camera.observation(
                            matches[0], pose, cube.side_m, now
                        )
                    except ValueError:
                        pass
            step = ctl.update(pose, obs, now)
            self.status(
                ("FACE TAG / DROP" if station else "ALIGN RGB CUBE")
                + " | "
                + step.phase
            )
            self.twist(step.command.linear_m_s, step.command.angular_rad_s)
            if step.ready:
                tip = np.array([pose.x, pose.y]) + 0.20 * np.array(
                    [math.cos(pose.theta), math.sin(pose.theta)]
                )
                if station:
                    if not footprint_inside(tip, pose.theta, 0.045, station) or abs(
                        wrap(pose.theta - station.yaw - math.pi)
                    ) > math.radians(3):
                        raise RuntimeError("Drop footprint/facing validation failed")
                else:
                    e, a = grasp_errors(pose, cube, 0.20)
                    if e > 0.008 or a > math.radians(3):
                        raise RuntimeError("Pickup geometry validation failed")
                return pose, tip
            if now > deadline:
                raise RuntimeError("Vision alignment timed out; arm remains blocked")
            self.s._sleep_interruptible(0.08)
        raise RuntimeError("Stopped")

    def run(self):
        if not self.s.DEMO_MODE:
            raise RuntimeError("Use --demo for the uncalibrated vision fixture")
        # Starting a new offline run restores the three physical objects, rather
        # than silently picking them again from their previous drop locations.
        self.cubes = list(self.initial_cubes)
        self.cube_states = {c.color: "waiting" for c in self.cubes}
        self.report = []
        self.pickups = []
        self.s.send_robot_cmd("H", publish_status=False)
        if not self.s._sleep_interruptible(0.15):
            raise RuntimeError("Stopped")
        self.s.reset_arm_state_for_task(self.task())
        try:
            for i, cube in enumerate(list(self.cubes)):
                station = self.stations[i]
                approach = cube.yaw
                stage = np.array([cube.x, cube.y]) - 0.34 * np.array(
                    [math.cos(approach), math.sin(approach)]
                )
                self.status(f"PICK {cube.color}: planning with SatEX")
                self.navigate(stage)
                pose, tip = self.align(cube)
                self.twist(0, 0)
                e, a = grasp_errors(pose, cube, 0.20)
                self.pickups.append(
                    dict(
                        color=cube.color,
                        center_error_mm=e * 1000,
                        face_error_deg=math.degrees(a),
                    )
                )
                ok, reason = self.s._execute_arm_action(
                    "P", "PICK DONE", f"PICK {cube.color}: aligned"
                )
                if not ok:
                    raise RuntimeError(reason)
                self.cube_states[cube.color] = "carried"
                with self.s.ARM_STATE_LOCK:
                    self.s.ARM_STATE["items"][cube.color] = "picked"
                    self.s.ARM_STATE["carried_from"] = cube.color
                stage = station.zone_center() + 0.30 * np.array(
                    [math.cos(station.yaw), math.sin(station.yaw)]
                )
                self.status(f"DELIVER to ID {station.tag_id}: planning with SatEX")
                self.navigate(stage)
                pose, tip = self.align(cube, station)
                self.twist(0, 0)
                ok, reason = self.s._execute_arm_action(
                    "D", "PLACE DONE", f"DROP ID {station.tag_id}: inside square"
                )
                if not ok:
                    raise RuntimeError(reason)
                self.cubes[i] = CubeObservation(
                    cube.color, float(tip[0]), float(tip[1]), pose.theta, 0.045, 0
                )
                self.cube_states[cube.color] = "delivered"
                self.report.append(
                    dict(
                        color=cube.color,
                        tag_id=station.tag_id,
                        inside=True,
                        center_error_mm=float(
                            np.linalg.norm(tip - station.zone_center()) * 1000
                        ),
                        facing_error_deg=abs(
                            math.degrees(wrap(pose.theta - station.yaw - math.pi))
                        ),
                    )
                )
                with self.s.ARM_STATE_LOCK:
                    self.s.ARM_STATE["items"][cube.color] = "delivered"
                    self.s.ARM_STATE["carried_from"] = None
                    self.s.ARM_STATE["delivered_count"] += 1
                self.s.BROADCASTER.publish(
                    {"type": "arm_state", **self.s.get_arm_state_snapshot()}
                )
            with self.s.ARM_STATE_LOCK:
                self.s.ARM_STATE["mission_complete"] = True
            self.s.BROADCASTER.publish(
                {"type": "arm_state", **self.s.get_arm_state_snapshot()}
            )
            self.status(
                "MISSION COMPLETE: 3 RGB cubes placed / 4 recipient tags available"
            )
        finally:
            self.twist(0, 0)
            self.s.send_robot_cmd("S", publish_status=False)
