"""Image feedback for the fixed-speed Lab16 base. Angles in degrees, range in cm."""

import math
import time
from concurrent.futures import ThreadPoolExecutor
from concurrent.futures import TimeoutError as FutureTimeout
from dataclasses import dataclass

import cv2
import numpy as np

if __package__:
    from . import recipient_nav as nav
else:
    import recipient_nav as nav

GOAL = 20.6  # previous measured stop 32.6 cm from axle, minus 12 cm
PERIOD = 0.15
MAX_AGE = 0.24


@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    limit: float
    tau: float = 0.25
    integral: float = 0.0
    rate: float = 0.0
    prev: float | None = None

    def reset(self):
        self.integral = self.rate = 0.0
        self.prev = None

    def update(self, error, dt):
        if not (0 < dt <= 0.5 and math.isfinite(error)):
            raise RuntimeError("Invalid PID sample")
        if self.prev is not None:
            self.rate += dt / (self.tau + dt) * ((error - self.prev) / dt - self.rate)
            if self.prev * error < 0:
                self.integral = 0.0
        self.prev = error
        # Conditional integration prevents windup while driving at full speed.
        base = self.kp * error + self.kd * self.rate
        if abs(base + self.integral) < self.limit or error * self.integral < 0:
            cap = 0.18 * self.limit
            self.integral = max(-cap, min(cap, self.integral + self.ki * error * dt))
        return max(-self.limit, min(self.limit, base + self.integral))


class Controller:
    def __init__(self, drive=12.0, turn=46.0):
        self.range = PID(1.65, 0.28, 0.14, drive)
        self.heading = PID(3.6, 0.32, 0.19, turn)
        self.turning = False
        self.stable = 0

    def step(self, xy, dt):
        dist = math.hypot(*xy)
        angle = nav.bearing(xy)
        if dist < GOAL - 1.5 or not math.isfinite(dist):
            raise RuntimeError("Too close or invalid range")
        if dist <= GOAL + 1 and abs(angle) <= 4:
            self.stable += 1
            return ("arrived" if self.stable >= 3 else "S"), 0.0
        self.stable = 0
        self.turning = abs(angle) > (2 if self.turning else 4)
        if self.turning:
            if dist < GOAL + 2:
                raise RuntimeError("Too close to pivot")
            self.range.reset()
            speed = self.heading.update(angle, dt)
            if speed * angle <= 0:
                return "S", 0.0
            return ("L" if speed > 0 else "R"), min(
                1.0, abs(speed) / self.heading.limit
            )
        self.heading.reset()
        speed = self.range.update(dist - GOAL, dt)
        return ("F", speed / self.range.limit) if speed > 0 else ("S", 0.0)


def predict_gap(anchor, pose, elapsed, moving):
    """Project the last real fix into the current robot frame. Never chain guesses."""
    if anchor is None or elapsed > 0.23 or moving != "F":
        return None
    previous, xy = anchor
    if (
        math.dist(nav.point(previous), nav.point(pose)) > 3
        or abs(nav.wrap(pose["theta"] - previous["theta"])) > 4
    ):
        return None
    estimate = nav.rotation(-pose["theta"]) @ (
        nav.project(previous, xy) - nav.point(pose)
    )
    if estimate[0] < 31 or abs(nav.bearing(estimate)) > 4:
        return None
    return estimate


class MissingTag(RuntimeError):
    pass


class Tracker:
    """Acquire a full ID twice. Track its lower edge only during top clipping."""

    def __init__(self, target):
        self.target = target
        self.last = None
        self.count = 0
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.template = cv2.aruco.generateImageMarker(d, target, 96)

    def measure(self, gray):
        seen = nav.observe(gray)
        if self.target in seen:
            hit = seen[self.target]
            xy = np.array(hit["local"])
            corners = np.array(hit["corners"])
            bottom = corners[2:].mean(axis=0)
            span = np.linalg.norm(corners[2] - corners[3])
            self.count += 1
        elif self.count >= 2 and self.last[0][0] < 36 and not seen:
            xy, bottom, span = self.partial(gray)
        else:
            raise MissingTag("No confirmed target")
        if self.last is not None and math.dist(xy, self.last[0]) > 6:
            raise RuntimeError("Target jumped")
        self.last = xy, bottom, span
        return xy

    def partial(self, gray):

        _, center, width = self.last
        expected = getattr(self, "expected", None)
        if expected is not None and expected[0] > nav.FORWARD:
            width = nav.SIZE * nav.FOCAL / (expected[0] - nav.FORWARD)
        # A clipped marker must touch the upper edge and still show both
        # bottom corners. Check its visible bits against the locked ID.
        _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        candidates = []
        for contour in cv2.findContours(bw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[
            0
        ]:
            x, y, w, h = cv2.boundingRect(contour)
            if y or x < 3 or x + w >= 1277 or h < 0.29 * w:
                continue
            poly = cv2.approxPolyDP(
                cv2.convexHull(contour), 0.022 * cv2.arcLength(contour, True), True
            ).reshape(-1, 2)
            if len(poly) != 4:
                continue
            left, right = sorted(
                sorted(poly, key=lambda p: p[1])[-2:], key=lambda p: p[0]
            )
            v = right - left
            span = np.linalg.norm(v)
            mid = (left + right) / 2
            if (
                not 0.88 * width < span < 1.26 * width
                or v[0] < 0.965 * (w - abs(v[1]))
                or abs(v[1]) > 0.16 * span
                or math.dist(mid, center) > 0.46 * width
            ):
                continue
            # Extrapolate the upright square using the bottom edge and camera roll.
            down = np.array([-v[1], v[0]])
            pts = np.float32([left - down, right - down, right, left])
            H = cv2.getPerspectiveTransform(
                pts, np.float32([[0, 0], [95, 0], [95, 95], [0, 95]])
            )
            patch = cv2.warpPerspective(gray, H, (96, 96), borderValue=0)
            valid = cv2.warpPerspective(np.ones_like(gray), H, (96, 96)) > 0
            white = (self.template > 0) & valid
            dark = (self.template == 0) & valid
            if white.sum() < 120 or dark.sum() < 700:
                continue
            hi, lo = np.median(patch[white]), np.median(patch[dark])
            if hi - lo < 60:
                continue
            light = patch > (hi + lo) / 2
            if light[white].mean() < 0.85 or light[dark].mean() > 0.10:
                continue
            xy = np.array(
                [
                    nav.FORWARD + nav.SIZE * nav.FOCAL / span,
                    (640 - mid[0] + down[0] / 2) * nav.SIZE / span,
                ]
            )
            candidates.append((xy, mid, span))
        if len(candidates) != 1:
            raise MissingTag("Clipped tag uncertain")
        return candidates[0]


def track(target, m, camera, pose, command, clock=time.monotonic, sleep=time.sleep):
    """Run after map acquisition. Sensor reads never block the motor deadline."""
    pid = Controller()
    tracker = Tracker(target)
    pool = ThreadPoolExecutor(1)
    start = last = clock()
    odom = pose()
    anchor = odom
    moving = "S"
    deadline = last
    stalled = last
    previous = None
    landmark = None
    fix = None
    fix_time = start
    predicting = False
    misses = 0
    matches = 0

    def sample():
        raw = camera.frame()
        if previous == raw:
            raise RuntimeError("Repeated camera frame")
        try:
            return raw, tracker.measure(cv2.imdecode(np.frombuffer(raw, np.uint8), 0))
        except MissingTag:
            return raw, None

    try:
        camera.frame()  # discard the buffered frame while stationary
        last = clock()
        while clock() - start < 22:
            if landmark is not None:
                p = pose()
                tracker.expected = nav.rotation(-p["theta"]) @ (landmark - nav.point(p))
            job = pool.submit(sample)
            while True:
                now = clock()
                if now >= deadline and moving != "S":
                    command("S")
                    moving = "S"
                if now - last > MAX_AGE:
                    raise RuntimeError("Lost camera feedback")
                odom = pose()
                if (
                    moving == "F"
                    and predicting
                    and predict_gap(fix, odom, now - fix_time, moving) is None
                ):
                    command("S")
                    moving = "S"
                if moving == "F" and fix is not None and now > fix_time + 0.23:
                    command("S")
                    moving = "S"
                try:
                    previous, xy = job.result(timeout=0.01)
                    break
                except FutureTimeout:
                    if job.done():
                        raise
            now = clock()
            dt = now - last
            if dt > MAX_AGE:
                raise RuntimeError("Stale sample")
            last = now
            odom = pose()
            estimated = xy is None
            predicting = estimated
            if estimated:
                xy = predict_gap(fix, odom, now - fix_time, moving)
            else:
                measured = nav.project(odom, xy)
                if landmark is None:
                    landmark = measured
                innovation = measured - landmark
                if np.linalg.norm(innovation) > 10:
                    raise RuntimeError("Delayed frame or shifted tag")
                # Propagate position with wheels. Let consistent camera fixes
                # remove drift without integrating lagged frames as motion.
                if np.linalg.norm(innovation) < 2.5:
                    landmark += 0.22 * innovation
                predicted_local = nav.rotation(-odom["theta"]) @ (
                    landmark - nav.point(odom)
                )
                if np.linalg.norm(xy) < 25 and np.linalg.norm(innovation) > 2.5:
                    raise RuntimeError("Check final range at rest")
                if (
                    np.linalg.norm(predicted_local) < 22
                    and np.linalg.norm(innovation) > 1.5
                ):
                    raise RuntimeError("Check final range at rest")
                xy = predicted_local
                fix = (odom, xy)
                fix_time = now
            if xy is None and landmark is None and m.get("all_seven"):
                # Use the scan for the initial bearing only. Never translate
                # until OpenCV has decoded the requested marker.
                delta = nav.point(m["tags"][str(target)]) - nav.point(odom)
                error = nav.wrap(nav.bearing(delta) - odom["theta"])
                if abs(error) > 5:
                    if now - stalled > 2.2:
                        raise RuntimeError("No turn progress")
                    if abs(nav.wrap(odom["theta"] - anchor["theta"])) > 1:
                        anchor, stalled = odom, now
                    moving = "L" if error > 0 else "R"
                    command(moving)
                    deadline = now + min(0.15, abs(error)/90)
                    continue
            if xy is None:
                command("S")
                moving = "S"
                pid = Controller()
                matches = 0
                misses += 1
                if misses >= 6:
                    raise MissingTag("No reliable match while stopped")
                continue
            matches += 1
            if matches == 1 and moving in ("L", "R"):
                command("S")
                moving = "S"
            if matches < 2:
                continue
            misses = 0
            if tracker.count < 2:
                continue
            predicted = nav.project(odom, xy)
            if math.dist(predicted, nav.point(m["tags"][str(target)])) > 18:
                raise RuntimeError("Tag disagrees with map")
            act, duty = pid.step(xy, max(0.02, dt))
            print(
                f"ID {target} t={now - start:.2f} xy={xy.round(2)} {act} {duty:.2f}",
                flush=True,
            )
            if estimated and act != "F":
                raise RuntimeError("Visual fix needed to turn or finish")
            if act == "F":
                for key, tag in {**m["tags"], **m.get("bricks", {})}.items():
                    if str(key) != str(target):
                        x, y = nav.rotation(-odom["theta"]) @ (
                            nav.point(tag) - nav.point(odom)
                        )
                        if -3 < x < xy[0] - 10 and abs(y) < 15:
                            raise RuntimeError("Mapped object in path")
            if act == "arrived":
                command("S")
                return {
                    "id": target,
                    "axle_cm": round(math.hypot(*xy), 1),
                    "pose": odom,
                }
            if moving != act and moving != "S":
                command("S")
                moving = "S"
            if (
                math.dist(nav.point(anchor), nav.point(odom)) > 0.3
                or abs(nav.wrap(anchor["theta"] - odom["theta"])) > 1
            ):
                anchor, stalled = odom, now
            elif now - stalled > 1.4:
                raise RuntimeError("No wheel progress")
            if act != "S":
                command(act)
                moving = act
                deadline = now + (
                    MAX_AGE if duty >= 0.99 else max(0.025, PERIOD * duty)
                )
            if estimated:
                deadline = min(deadline, fix_time + 0.23)
                print("Odometry prediction", xy, flush=True)
            # Full demand refreshes without a stop. Shorten the on-time near goal.
            while clock() < now + (0.065 if duty >= 0.99 else PERIOD):
                if moving != "S" and clock() >= deadline:
                    command("S")
                    moving = "S"
                current = pose()
                if (
                    estimated
                    and moving == "F"
                    and predict_gap(fix, current, clock() - fix_time, moving) is None
                ):
                    command("S")
                    moving = "S"
                sleep(0.005)
    finally:
        command("S")
        pool.shutdown(wait=False, cancel_futures=True)
    raise RuntimeError("Approach timed out")
