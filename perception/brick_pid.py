"""Mapped brick approach. Geometry in cm, positive steering left. No device ownership."""

import json
import math
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor, TimeoutError
from statistics import median
from simple_pid import PID

import cv2
import numpy as np

if __package__:
    from . import close_pickup as close, pink_face, brick_insert, scan_bricks
    from . import recipient_nav as nav
    from . import rect_blocks as blocks
    from .recipient_pid import predict_gap
else:
    import close_pickup as close, pink_face, brick_insert, scan_bricks
    import recipient_nav as nav
    import rect_blocks as blocks
    from recipient_pid import predict_gap

W, L, H = blocks.WIDTH_CM, blocks.LENGTH_CM, blocks.HEIGHT_CM
# Invert the measured width-to-travel curve for the axle-frame handoff.
# The closing decision itself always uses the original calibrated curve.
_reference = blocks.CARPET["final_approach"]
_lift = _reference["confirmed_lift"]["width_px"]
_goal_inverse_width = (
    1 / _lift
    - _reference["deeper_cm"]
    * (1 / _reference["miss_width_px"] - 1 / _reference["second_width_px"])
    / _reference["advance_cm"]
)
GRIP = nav.FORWARD + L / 2 + nav.FOCAL * W * _goal_inverse_width
LOW_GRIP = nav.FORWARD + L / 2 + nav.FOCAL * W / pink_face.LOCK_WIDTH
COLORS = ("yellow", "cyan", "pink")


def local(p, target):
    return nav.rotation(-p["theta"]) @ (target - nav.point(p))


def cruise(height, offset, width):
    z = nav.FOCAL * (H + 0.12) / height
    return dict(distance=z + nav.FORWARD + W/2 - LOW_GRIP, grip=LOW_GRIP,
                side=offset*z/nav.FOCAL, width=width, close=False, cruising=True)


class LostFace(RuntimeError):
    """Temporary loss of the close-range face, never a valid grip sample."""


class Vision:
    def __init__(self, color):
        if color not in COLORS:
            raise ValueError("Unknown brick")
        self.color = color
        self.face = None
        self.low_face = None
        self.previous = None
        self.last_angle = None
        self.neighbors = {}
        self.tracked_box = None
        self.target_visible = False
        self.offsets = deque(maxlen=3)

    def sample(self, camera):
        raw = camera.frame()
        if raw == self.previous:
            raise RuntimeError("Repeated C270 frame")
        self.previous = raw
        return self.measure(cv2.imdecode(np.frombuffer(raw, np.uint8), 1))

    def measure(self, im):
        if im is None or im.shape != (720, 1280, 3):
            raise RuntimeError("Invalid C270 frame")
        objects = blocks.find_blocks(im, distant_pink=True)
        if any(
            o["color"] == self.color and o["bbox_px"][1] + o["bbox_px"][3] / 2 > 300
            for o in objects
        ):
            # Ignore background color patches wholly above the carpet.
            objects = [o for o in objects if sum(o["bbox_px"][1::2]) > 300]
        target = scan_bricks.select_target(objects, self.color, self.tracked_box)
        self.target_visible = target is not None
        if target is not None:
            self.tracked_box = target["bbox_px"]
        else:
            self.offsets.clear()
        self.neighbors = {}
        for o in objects:
            x, y, w, h = o["bbox_px"]
            # Horizontal clipping still preserves the height for range.
            if (o["color"] != self.color and 300 < y and y+h < 600
                    and 65 <= h <= 150 and w >= 30 and abs(x+w/2-640) > 350):
                z = nav.FOCAL * (H + 0.12) / h
                self.neighbors[o["color"]] = np.array(
                    [nav.FORWARD + z + W/2, (640-x-w/2)*z/nav.FOCAL]
                )
            if (
                o["color"] != self.color
                and x < 890
                and x + w > 330
                and y + h
                > (510 if y > 300 and h < 120 else 260)
            ):
                raise RuntimeError("Another brick near the jaws")
        if target:
            x, y, w, h = target["bbox_px"]
            # Never interpret a partial width as range. Turn only until both
            # sides are visible, including when resuming next to the jaws.
            clipped = x <= 1 or x + w >= im.shape[1] - 1
            offset = x + w / 2 - im.shape[1] / 2
            if clipped:
                # The next complete silhouette may be far from the old center.
                self.face = self.low_face = None
            on_floor = y + h / 2 > 300
            # Reject single-frame steering spikes while cruising, but respond
            # immediately to clipping and use fresh measurements at the jaws.
            if on_floor and h < 155 and not clipped:
                low, high, sat = blocks.BANDS[self.color]
                crop = cv2.cvtColor(im[y:y+h, x:x+w], cv2.COLOR_BGR2HSV)
                mask = cv2.inRange(crop, (low, sat, 34), (high, 255, 255))
                offset = x + pink_face.color_center(mask, (0, 0, w, h)) - im.shape[1] / 2
                self.offsets.append(offset)
                if len(self.offsets) == 3:
                    offset = median(self.offsets)
            else:
                self.offsets.clear()
            if clipped or (not self.low_face and on_floor and h < 155 and abs(offset) > 64):
                return dict(center_only=True, offset_px=offset, close=False,
                            near=h >= 120, clipped=clipped)
            if on_floor and 30 <= h < 85 and target["complete"]:
                return cruise(h, offset, w)
        if self.low_face or target:
            # The current mount clips the floor much earlier than the
            # original setup. Never switch calibration inside a locked track.
            face = pink_face.measure(im, self.low_face, objects, color=self.color, box=self.tracked_box)
            if face and (self.low_face or face["width_px"] >= 64):
                self.face = self.low_face = face
                distance, side = pink_face.errors(face, nav.FOCAL)
                # Height is reliable at range. Blend into the calibrated
                # jaw measurement as the image grows, independent of top row.
                if target and not target["clipped"] and h < 155:
                    far = cruise(h, offset, w)
                    weight = max(0., (h - 85) / 70)
                    distance = far["distance"] + weight * (distance - far["distance"])
                    side = far["side"] + weight * (side - far["side"])
                return dict(
                    distance=distance,
                    side=side,
                    width=face["width_px"],
                    close=True,
                    alone=not any(o is not target and sum(o["bbox_px"][1::2]) > 510 for o in objects),
                    grip=LOW_GRIP,
                    profile=f"{self.color}-low",
                )
            if self.low_face:
                # A turn can move the target across hundreds of pixels. Stop
                # for this sample and reacquire from the next complete view
                # instead of comparing every new frame to a stale center.
                if target and not target["clipped"]:
                    self.low_face = self.face = None
                    self.offsets.clear()
                raise LostFace(f"Lost {self.color} center")
        if not target:
            self.face = None
            return None
        obj = target
        x, y, w, h = obj["bbox_px"]
        face = close.close_face(im, obj, previous=self.face)
        self.face = face
        if face:
            if face["slope_deg"] is not None:
                self.last_angle = face["slope_deg"]
            width = face["width_px"]
            return {
                "distance": close.remaining_cm(width),
                "side": close.lateral_cm(face["center_px"], width),
                "yaw": 0.0,
                "width": width,
                "angle": self.last_angle,
                "close": True,
                "alone": len(objects) == 1,
            }
        # Distant colored patches can guide centering before the calibrated
        # width becomes available. No orientation estimate or side waypoint.
        if abs(offset) > 64:
            return dict(center_only=True, offset_px=offset, close=False)
        if obj["clipped"] or h < 30 or y + h / 2 < 300 or h >= 155:
            raise LostFace(f"Cannot measure {self.color} depth")
        return cruise(h, offset, w)


def side_limit(m):
    return 0.19 if m.get("profile", "").endswith("-low") else 0.10


def verify(samples):
    if len(samples) < 3 or any(
        not m
        or not m["close"]
        or not m["alone"]
        or (not m.get("profile") and m.get("angle") is None)
        or abs(m["distance"]) > 0.25
        or abs(m["side"]) > side_limit(m)
        for m in samples
    ):
        raise RuntimeError("Final centering or depth check failed")
    if np.ptp([m["width"] for m in samples]) > 7:
        raise RuntimeError("Unstable final width")


def clear(a, b, obstacles, radius=15):
    d = b - a
    for point in obstacles:
        u = np.clip((point - a) @ d / max(0.001, d @ d), 0, 1)
        if np.linalg.norm(point - (a + u * d)) < radius:
            return False
    return True


def approach_clear(start, goal, obstacles):
    # The axle stops behind the jaws. Only the gripper enters the final span.
    delta = goal - start
    span = np.linalg.norm(delta)
    reach = nav.FORWARD + L/2 + nav.FOCAL*W/pink_face.LOCK_WIDTH - brick_insert.DEPTH_CM
    axle = start + delta * max(0, 1 - reach/max(span, 0.001))
    return clear(start, axle, obstacles) and clear(axle, goal, obstacles, radius=6)


class Drive:
    def __init__(self):
        # simple-pid takes a measurement relative to a zero setpoint.
        self.heading = PID(6.0, 0.32, 0.05, sample_time=None, output_limits=(-46, 46))
        self.last_angle = None
        self.range = PID(3.0, 0.28, 0.05, sample_time=None, output_limits=(0, 12))
        self.min_turn = 0.026
        self.reversals = 0

    def step(self, err, angle, dt, tolerance):
        if abs(angle) > tolerance:
            self.range.reset()
            if self.last_angle is not None and angle * self.last_angle < 0:
                self.heading.reset()
                self.min_turn = max(0.009, self.min_turn * 0.5)
                self.reversals += 1
                if self.reversals > 5:
                    raise RuntimeError("Steering oscillation • check camera alignment")
            self.last_angle = angle
            speed = self.heading(-angle, dt=dt)
            if speed * angle <= 0:
                return "S", 0
            return ("L" if angle > 0 else "R"), max(
                self.min_turn,
                min(0.16, 0.15 * abs(speed) / 46, max(self.min_turn, abs(angle) / 46)),
            )
        self.heading.reset()
        self.last_angle = None
        if err <= 0:
            return "S", 0
        speed = self.range(-err, dt=dt)
        if speed <= 0:
            return "S", 0
        return "F", (
            0.2 if speed >= 11.9 else max(0.034, min(0.145, 0.15 * speed / 12))
        )


def approach(
    color,
    data,
    camera,
    pose,
    send,
    report,
    folder,
    clock=time.monotonic,
    sleep=time.sleep,
):
    """Return a stationary verification callback. No gripper command here."""
    tracker = Vision(color)
    goal = nav.point(data["bricks"][color])
    tags = [nav.point(t) for t in data["tags"].values()]
    neighbors = {k: nav.point(t) for k, t in data["bricks"].items() if k != color}
    observations = {k: [] for k in neighbors}
    obstacles = tags + list(neighbors.values())
    pid = Drive()
    start = last = progress = clock()
    anchor = pose()
    moving = "S"
    deadline = 0
    locked = misses = 0
    fix = None
    mode = "face"
    pool = ThreadPoolExecutor(1)

    def stop():
        nonlocal moving
        send("S")
        moving = "S"

    def record(m, p, phase):
        with (folder / "pickup.jsonl").open("a") as log:
            print(
                json.dumps(
                    {
                        "color": color,
                        "phase": phase,
                        "pose": p,
                        "frame": camera.seq,
                        "measurement": m,
                        "time": time.time(),
                    }
                ),
                file=log,
            )

    try:
        while clock() - start < 65:
            job = pool.submit(tracker.sample, camera)
            while True:
                now = clock()
                if moving != "S" and now >= deadline:
                    stop()
                if now - last > 0.3:
                    raise RuntimeError("Camera feedback expired")
                p = pose()
                try:
                    m = job.result(timeout=0.009)
                    break
                except LostFace:
                    # Keep the previous face for reacquisition but never
                    # advance on a prediction once we are near the jaws.
                    stop()
                    m = None
                    break
                except TimeoutError:
                    if job.done():
                        raise
            now = clock()
            if now - last > 0.3:
                raise RuntimeError("Late camera frame")
            dt = max(0.02, now - last)
            last = now
            p = pose()
            record(m, p, mode)
            for key, history in observations.items():
                if key not in tracker.neighbors:
                    history.clear()
                    continue
                history.append(nav.project(p, tracker.neighbors[key]))
                del history[:-3]
                if len(history) == 3 and np.ptp(history, axis=0).max() < 2:
                    refined = np.median(history, axis=0)
                    if math.dist(refined, nav.point(data["bricks"][key])) < 10:
                        neighbors[key] = refined
            obstacles = tags + list(neighbors.values())
            if (
                math.dist(nav.point(p), nav.point(anchor)) > 0.25
                or abs(nav.wrap(p["theta"] - anchor["theta"])) > 1
            ):
                anchor, progress = p, now
            if now - progress > 2.2:
                raise RuntimeError("No wheel progress")
            target = local(p, goal)
            if m and m.get("center_only"):
                # A stale mapped bearing must never steer against a visible
                # brick, even when the two disagree by more than 12 degrees.
                mode = "track"
                locked = misses = 0
                fix = None
                angle = math.degrees(math.atan2(-m["offset_px"], nav.FOCAL))
                cmd, duration = pid.step(0, angle, dt, 2.5)
                if m.get("near"):
                    duration = min(duration, 0.035)
                report("Centering " + color)
            elif (
                mode == "face"
                and abs(nav.bearing(target)) > 5
                and not m
            ):
                cmd, duration = pid.step(0, nav.bearing(target), dt, 4)
                report("Turning toward mapped " + color)
            elif m is None:
                prediction = (
                    predict_gap(fix[0], p, now - fix[1], moving)
                    if fix and not tracker.low_face
                    else None
                )
                if prediction is not None:
                    deadline = min(deadline, fix[1] + 0.23)
                    report("Tracking briefly by odometry")
                    continue
                stop()
                locked = 0
                misses += 1
                if misses > 7:
                    if tracker.target_visible:
                        raise RuntimeError(f"{color.title()} visible • cannot measure depth")
                    raise RuntimeError(f"{color.title()} out of view • stopped")
                continue
            else:
                # Once acquired, steer from live color. The scan and previous
                # range are estimates, not independent evidence of movement.
                xy = np.array([m.get("grip", GRIP) + m["distance"], -m["side"]])
                fix = ((p, xy), now)
                locked += 1
                misses = 0
                if locked < 3:
                    stop()
                    continue
                goal = nav.project(p, xy)
                mode = "track"
                err = m["distance"]
                if err < -0.25:
                    raise RuntimeError("Past pickup depth")
                if m.get("cruising"):
                    # Check the next section while approaching, then refine
                    # the full jaw path once the center and depth are measurable.
                    if not clear(nav.point(p), nav.project(p, xy * (8 / np.linalg.norm(xy))), obstacles):
                        raise RuntimeError("Object in driving path")
                elif not approach_clear(nav.point(p), goal, obstacles):
                    raise RuntimeError("Approach obstructed")
                tol = min(0.8, 0.1 + 0.045 * max(0, err - 0.2))
                if m.get("cruising"):
                    # Hold forward through small pixel jitter on the long run.
                    tol = max(tol, 45 * (xy[0] - nav.FORWARD - W/2) / nav.FOCAL)
                elif m.get("profile", "").endswith("-low"):
                    tol = min(1.45, 0.17 + 0.085 * max(0, err))
                # Leave room for pixel jitter between the last steering
                # sample and the independent stationary grip verification.
                if err <= 0.18:
                    tol = min(tol, 0.12, side_limit(m))
                if err <= 0.18 and abs(m["side"]) <= tol:
                    stop()
                    if not m["close"] or not m["alone"]:
                        raise RuntimeError("Waiting for a clear grip at pickup depth")
                    report("Checking grip depth")
                    break
                angle = nav.bearing(xy)
                cmd, duration = pid.step(
                    err, angle, dt, math.degrees(math.atan2(tol, xy[0]))
                )
                if m.get("profile", "").endswith("-low"):
                    if cmd == "F":
                        duration = min(0.18, max(0.034, err / 14))
                    elif cmd in ("L", "R"):
                        duration = min(0.055, max(0.012, abs(angle) / 85))
                elif cmd == "F" and err > 4:
                    duration = 0.2
                report("Fine alignment" if err < 6 else "Approaching " + color)
            if moving != cmd and moving != "S":
                stop()
            if cmd != "S":
                send(cmd)
                moving = cmd
                deadline = now + duration
            # Continuous forward refresh in open space. Allow coast to
            # settle before measuring the last few millimetres.
            period = 0.065 if duration >= 0.16 else 0.14
            if m and (m.get("near") or (m.get("profile", "").endswith("-low")
                                       and (cmd in ("L", "R") or m["distance"] < 2))):
                period = 0.21
            while clock() < now + period:
                if moving != "S" and clock() >= deadline:
                    stop()
                pose()
                sleep(0.005)
        else:
            raise RuntimeError("Pickup timed out")
    finally:
        stop()
        pool.shutdown(wait=False, cancel_futures=True)

    def confirm():
        camera.frame()
        samples = []
        began = clock()
        for _ in range(3):
            pose()
            m = tracker.sample(camera)
            record(m, pose(), "verify")
            samples.append(m)
            (folder / f"{color}-final-{camera.seq}.jpg").write_bytes(tracker.previous)
        if clock() - began > 0.7:
            raise RuntimeError("Slow final camera check")
        verify(samples)

    if tracker.low_face is None:
        return confirm

    # Only this mount uses the extra travel, measured from a stationary
    # visual lock. Never append a second correction to the old lift curve.
    sleep(0.25)
    confirm()

    def pulse(duration):
        try:
            send("F")
            until = clock() + duration
            while clock() < until:
                pose()
                sleep(0.005)
        finally:
            stop()
        sleep(0.32)
        record(None, pose(), "insertion")

    return brick_insert.insert(camera, pose, pulse, report, clock=clock, color=color)
