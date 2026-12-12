"""Camera discovery, persistent semantic memory and source-only HITL deliveries.

SceneFixture owns rendering/contact-surrogate truth. Navigation and alignment
receive only camera-derived locations and odometry. This is not visual SLAM:
odometry and camera/size calibration are ideal synthetic fixtures.
"""

import json
import math
from pathlib import Path
import secrets
import tempfile
import threading
import time
import cv2
import numpy as np
from eecs149_robot.vision_simulation import simulated_camera
from eecs149_robot.tag_delivery import (
    RecipientStation,
    observed_zone,
    footprint_inside,
    zone_corners,
)
from eecs149_robot.grasp_alignment import AlignmentConfig, segment_distance
from eecs149_robot.visual_grasp import VisualGraspAligner
from eecs149_robot.model import Pose
from eecs149_robot.motion import wrap
from eecs149_robot.scene_memory import SceneMemory
from hitl_scene import SceneFixture
from brick_colors import BrickColorModel
from cube_faces import find_cube_faces, draw_cube_faces
from perception import TagFinder

COLORS = ("red", "green", "blue")
ORDERS = (("red", 0), ("blue", 1), ("blue", 2), ("green", 3))


def marker_from_zone(obs):
    yaw = wrap(obs.yaw + math.pi)
    return RecipientStation(
        int(obs.color),
        f"Person {int(obs.color) + 1}",
        (0, 0),
        obs.x - 0.14 * math.cos(yaw),
        obs.y - 0.14 * math.sin(yaw),
        yaw,
    )


class VisionMission:
    def __init__(self, server, seed=None, map_path=None):
        self.s = server
        self.seed = secrets.randbits(32) if seed is None else seed
        self.camera = simulated_camera()
        self.finder = TagFinder()
        self.scene = SceneFixture(self.seed)
        self.capture_lock = threading.RLock()
        self.temp = tempfile.TemporaryDirectory(prefix="hitl-vision-")
        self.colors = BrickColorModel(str(Path(self.temp.name) / "colors.json"))
        self.map_path = (
            Path(map_path)
            if map_path
            else Path(__file__).parent
            / "work"
            / "hitl-vision"
            / f"map-{self.seed}.json"
        )
        self.memory = SceneMemory(f"hitl-odometry-{self.seed}", self.map_path)
        self.jpeg = None
        self.current = "READY: map empty; start camera discovery"
        self.last_seen = []
        self.frames = 0
        self.report = []
        self.pickups = []
        self.discovery_report = []
        self.carried = None
        self.search_stops = 0
        self.map_at_start = []

    def pose(self):
        with self.s.POSE_LOCK:
            p = self.s.LATEST_POSE.copy()
        return Pose(p["x"] / 100, p["y"] / 100, math.radians(p["theta"]))

    def station(self, tag_id):
        item = self.memory.get("tag", str(tag_id))
        if item is None:
            raise RuntimeError(f"Tag {tag_id} has no confirmed camera location")
        return RecipientStation(
            tag_id, f"Person {tag_id + 1}", (0, 0), item.x, item.y, item.yaw
        )

    def snapshot(self):
        data = self.memory.snapshot()
        cubes = []
        tags = []
        for item in data["landmarks"]:
            common = dict(
                x=item["x"] * 100,
                y=item["y"] * 100,
                yaw=math.degrees(item["yaw"]),
                confirmed=item["confirmed"],
                visible=item["visible"],
                samples=item["samples"],
            )
            if item["kind"] == "cube":
                cubes.append(
                    dict(
                        id=item["key"],
                        color=item["color"],
                        state=item["state"],
                        **common,
                    )
                )
            elif item["confirmed"]:
                station = self.station(int(item["key"]))
                tags.append(
                    dict(
                        id=station.tag_id,
                        zone=(zone_corners(station) * 100).tolist(),
                        **common,
                    )
                )
        stock = {c: len(self.memory.available(c)) for c in COLORS}
        return dict(
            type="vision_state",
            seed=self.seed,
            status=self.current,
            seen_ids=self.last_seen,
            cubes=cubes,
            tags=tags,
            stock=stock,
            frames=self.frames,
            search_stops=self.search_stops,
            remembered=sum(x["confirmed"] for x in data["landmarks"]),
            map=data,
            map_at_start=self.map_at_start,
            map_file=str(self.map_path),
            discovery_errors=self.discovery_report,
            pickups=self.pickups,
            results=self.report,
            truth=self.scene.display(),
        )

    def task(self):
        return dict(
            task_id="vision-delivery",
            name="Discover / remember / deliver from stock",
            regions=[
                dict(
                    name="arena",
                    role="arena",
                    bounds=dict(x_min=-100, x_max=100, y_min=-100, y_max=100),
                ),
                dict(
                    name="home",
                    role="start",
                    bounds=dict(x_min=-12, x_max=12, y_min=-12, y_max=12),
                ),
            ],
            obstacles=[],
            stages=[
                dict(
                    action="pickup",
                    region=f"request{i + 1}",
                    label=f"{c.upper()} → PERSON {tag + 1} / ID {tag}",
                )
                for i, (c, tag) in enumerate(ORDERS)
            ],
            waypoints=[],
            plan_steps=[],
            ltl_formula="DISCOVER → R:ID0 → B:ID1 → B:ID2 → G:ID3; SOURCE STOCK ONLY",
            vision=self.snapshot(),
        )

    def observe(self, update_map=True):
        with self.capture_lock:
            pose = self.pose()
            now = time.monotonic()
            frame = self.scene.render(pose, self.camera)
            tags = self.finder.detect(
                cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (3, 3), 1)
            )
            faces = find_cube_faces(frame, self.colors)
            if update_map:
                self.frames += 1
                self.memory.begin_frame()
                observations = []
                for face in faces:
                    try:
                        observations.append(
                            self.camera.observation(face, pose, 0.045, now)
                        )
                    except ValueError:
                        pass
                for tag_id, _ in tags:
                    if tag_id not in range(4):
                        continue
                    # Only marker dimensions/ID are known here; no world pose.
                    geometry = RecipientStation(tag_id, "", (0, 0), 0, 0, 0)
                    obs = observed_zone(tags, geometry, self.camera, pose, now)
                    if obs is not None:
                        marker = marker_from_zone(obs)
                        self.memory.observe(
                            "tag", str(tag_id), marker.x, marker.y, marker.yaw, now
                        )
                self.memory.observe_cubes(observations, now)
                if self.carried:
                    self.memory.action_pose(
                        self.carried,
                        pose.x + 0.2 * math.cos(pose.theta),
                        pose.y + 0.2 * math.sin(pose.theta),
                        pose.theta,
                        "carried",
                    )
                self.memory.save(now)
            show = draw_cube_faces(frame.copy(), faces)
            for tag_id, corners in tags:
                cv2.polylines(show, [corners.astype(np.int32)], True, (0, 255, 255), 2)
                cv2.putText(
                    show,
                    f"ID {tag_id}",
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
            raise RuntimeError("Vision mode is offline-only until calibrated")
        with self.s.DEMO_LOCK:
            self.s.DEMO_CMD = "S"
            self.s.DEMO_VISION_TWIST = (v, w, time.monotonic())

    def status(self, value):
        self.current = value
        self.s.BROADCASTER.publish(dict(type="task_status", status=value, tx="VISION"))
        self.s.BROADCASTER.publish(self.snapshot())

    def scan(self):
        previous = self.pose().theta
        turned = 0
        deadline = time.monotonic() + 25
        while turned < 2 * math.pi + 0.08 and not self.s.REACH_STOP_EVENT.is_set():
            self.observe()
            p = self.pose()
            turned += abs(wrap(p.theta - previous))
            previous = p.theta
            state = self.snapshot()
            self.status(
                f"DISCOVER: {state['remembered']}/16 confirmed | camera sweep {self.search_stops}"
            )
            self.twist(0, 0.55)
            if time.monotonic() > deadline:
                raise RuntimeError("Camera sweep timed out")
            self.s._sleep_interruptible(0.08)
        self.twist(0, 0)
        if self.s.REACH_STOP_EVENT.is_set():
            raise RuntimeError("Stopped")

    def discover(self):
        # Search poses depend only on the known search lanes/arena, never
        # on hidden cube or tag coordinates. Observe while translating too.
        for target in (
            None,
            (0, 0.18),
            (0, -0.14),
            (-0.25, -0.25),
            (0.25, -0.25),
            (0, -0.30),
            (-0.14, 0.14),
            (0.14, 0.14),
            (0, 0.28),
            # Side views cover far tags if a known station blocks an earlier stop.
            (-0.40, -0.40),
            (0.40, -0.40),
        ):
            if target is not None:
                if any(
                    t and math.hypot(target[0] - t.x, target[1] - t.y) < 0.22
                    for t in (self.memory.get("tag", str(i)) for i in range(4))
                ):
                    continue
                self.navigate(target)
            self.search_stops += 1
            self.scan()
            if (
                self.search_stops >= 2
                and all(len(self.memory.available(c)) == 4 for c in COLORS)
                and all(self.memory.get("tag", str(i)) for i in range(4))
            ):
                self.discovery_report = self.scene.audit_map(self.memory)
                self.memory.save(time.monotonic(), force=True)
                self.status(
                    "MAP READY: 12 source cubes + 4 tags remembered from camera"
                )
                return
        raise RuntimeError("Discovery incomplete; no pickup authorized")

    def choose_source(self, color):
        pose = self.pose()
        choices = []
        stock = self.memory.available(color)
        obstacles = [
            x
            for x in self.memory.snapshot()["landmarks"]
            if x["kind"] == "cube" and x["confirmed"] and x["state"] != "carried"
        ]
        for item in stock:
            for k in range(4):
                heading = item.yaw + k * math.pi / 2
                n = np.array([math.cos(heading), math.sin(heading)])
                stage = np.array([item.x, item.y]) - 0.34 * n
                grasp = np.array([item.x, item.y]) - 0.20 * n
                if max(abs(stage)) > 0.84:
                    continue
                if any(
                    o["key"] != item.key
                    and segment_distance((o["x"], o["y"]), stage, grasp) < 0.16
                    for o in obstacles
                ):
                    continue
                cost = float(np.linalg.norm(stage - [pose.x, pose.y]))
                choices.append((cost, item.key, stage))
        if not choices:
            raise RuntimeError(
                f"No confirmed {color} source cube has a clear local approach"
            )
        _, key, stage = min(choices, key=lambda x: x[0])
        return key, stage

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
                self.observe()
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
        deadline = time.monotonic() + 50
        while not self.s.REACH_STOP_EVENT.is_set():
            self.observe()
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
                matches = []
                for face in faces:
                    if face["color"] != cube.color:
                        continue
                    try:
                        candidate = self.camera.observation(face, pose, 0.045, now)
                    except ValueError:
                        continue
                    if math.hypot(candidate.x - cube.x, candidate.y - cube.y) < 0.035:
                        matches.append(candidate)
                if len(matches) == 1:
                    obs = matches[0]
            step = ctl.update(pose, obs, now)
            self.status(
                (
                    "FACE TAG / DROP"
                    if station
                    else f"ALIGN {cube.color.upper()} SOURCE CUBE"
                )
                + " | "
                + step.phase
            )
            self.twist(step.command.linear_m_s, step.command.angular_rad_s)
            if step.ready:
                tip = np.array([pose.x, pose.y]) + 0.20 * np.array(
                    [math.cos(pose.theta), math.sin(pose.theta)]
                )
                if station and not footprint_inside(
                    tip, pose.theta, 0.045, marker_from_zone(obs)
                ):
                    raise RuntimeError(
                        "Camera-estimated drop footprint outside allowed square"
                    )
                return pose, tip
            if now > deadline:
                raise RuntimeError("Fresh target alignment failed; arm remains blocked")
            self.s._sleep_interruptible(0.08)
        raise RuntimeError("Stopped")

    def run(self):
        if not self.s.DEMO_MODE:
            raise RuntimeError("Use --demo for this synthetic camera fixture")
        self.scene.reset()
        self.memory = SceneMemory(f"hitl-odometry-{self.seed}", self.map_path)
        self.map_at_start = self.memory.snapshot()["landmarks"]
        self.frames = self.search_stops = 0
        self.report = []
        self.pickups = []
        self.discovery_report = []
        self.carried = None
        self.memory.save(time.monotonic(), force=True)
        self.s.send_robot_cmd("H", publish_status=False)
        if not self.s._sleep_interruptible(0.15):
            raise RuntimeError("Stopped")
        self.s.reset_arm_state_for_task(self.task())
        try:
            self.discover()
            for i, (color, tag_id) in enumerate(ORDERS):
                key, stage = self.choose_source(color)
                self.status(f"PICK {key}: route from remembered source inventory")
                self.navigate(stage)
                cube = self.memory.cube(key)
                pose, tip = self.align(cube)
                self.twist(0, 0)
                # Re-check provenance at the final command gate.
                if not any(x.key == key for x in self.memory.available(color)):
                    raise RuntimeError("Pickup target is not source inventory")
                ok, reason = self.s._execute_arm_action(
                    "P", "PICK DONE", f"PICK {key}: aligned source"
                )
                if not ok:
                    raise RuntimeError(reason)
                measured = self.scene.pickup(color, pose)
                self.pickups.append(dict(cube_id=key, color=color, **measured))
                if not measured["success"]:
                    raise RuntimeError("Simulation pickup evaluation failed")
                self.carried = key
                self.memory.action_pose(key, *tip, pose.theta, "carried")
                with self.s.ARM_STATE_LOCK:
                    self.s.ARM_STATE["items"][f"request{i + 1}"] = "picked"
                    self.s.ARM_STATE["carried_from"] = key
                self.s.BROADCASTER.publish(
                    {"type": "arm_state", **self.s.get_arm_state_snapshot()}
                )
                station = self.station(tag_id)
                stage = station.zone_center() + 0.30 * np.array(
                    [math.cos(station.yaw), math.sin(station.yaw)]
                )
                self.status(f"DELIVER {key} to ID {tag_id}: route from camera memory")
                self.navigate(stage)
                station = self.station(tag_id)
                pose, tip = self.align(cube, station)
                self.twist(0, 0)
                ok, reason = self.s._execute_arm_action(
                    "D", "PLACE DONE", f"DROP ID {tag_id}: inside recipient square"
                )
                if not ok:
                    raise RuntimeError(reason)
                measured = self.scene.drop(pose, tag_id)
                self.report.append(
                    dict(cube_id=key, color=color, tag_id=tag_id, **measured)
                )
                self.memory.action_pose(key, *tip, pose.theta, "delivered")
                self.carried = None
                if not measured["success"]:
                    raise RuntimeError("Simulation drop evaluation failed")
                self.observe()
                self.memory.save(time.monotonic(), force=True)
                with self.s.ARM_STATE_LOCK:
                    self.s.ARM_STATE["items"][f"request{i + 1}"] = "delivered"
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
                "MISSION COMPLETE: 4 deliveries from source stock; both blue requests fulfilled"
            )
        finally:
            self.twist(0, 0)
            self.s.send_robot_cmd("S", publish_status=False)
            self.memory.save(time.monotonic(), force=True)
