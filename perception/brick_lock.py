"""Reacquire a scanned brick during a pivot, before visual PID tracking."""

from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import math
import time

import cv2
import numpy as np

if __package__:
    from . import recipient_nav as nav, scan_bricks, scan_yaw
else:
    import recipient_nav as nav, scan_bricks, scan_yaw


def reframe(data, pose, angle):
    corrected = deepcopy(data)
    origin = nav.point(data["origin"])
    axle = nav.point(pose)
    for item in [
        corrected["origin"],
        *corrected["tags"].values(),
        *corrected["bricks"].values(),
    ]:
        x, y = axle + nav.rotation(angle) @ (nav.point(item) - origin)
        item.update(x=float(x), y=float(y))
    corrected["origin"]["theta"] = nav.wrap(data["origin"]["theta"] + angle)
    corrected["last_pose"] = pose
    return corrected


def lock_target(data, color, pose, hit):
    """Use the visible target to initialize PID in the current axle frame."""
    old = nav.point(data["bricks"][color]) - nav.point(data["origin"])
    angle = nav.wrap(pose["theta"] + nav.bearing(hit["local"]) - nav.bearing(old))
    updated = reframe(data, pose, angle)
    x, y = nav.project(pose, hit["local"])
    updated["bricks"][color].update(x=float(x), y=float(y))
    updated["localization"] = dict(rotation=angle, anchors=[color])
    return updated


def register(data, color, pose, frames):
    """Fit a rigid transform to independent, stationary landmark bearings."""
    origin = nav.point(data["origin"])
    offsets = []
    measured = {}
    for key, item in data["bricks"].items():
        hits = []
        for frame in frames:
            one = [b for b in frame if b["color"] == key]
            if len(one) > 1:
                raise RuntimeError("Ambiguous " + key)
            if one:
                hits.append(one[0]["local"])
        if len(hits) < 3:
            continue
        mid = np.median(hits, axis=0)
        if max(math.dist(q, mid) for q in hits) > 5:
            raise RuntimeError("Unstable brick position")
        old = nav.point(item) - origin
        if abs(np.linalg.norm(mid) - np.linalg.norm(old)) > 12:
            raise RuntimeError("Brick range changed since scan")
        angle = nav.wrap(pose["theta"] + nav.bearing(mid) - nav.bearing(old))
        offsets.append(angle)
        measured[key] = nav.project(pose, mid)
    if color not in measured:
        raise RuntimeError("Target lost after turn")
    if np.ptp(offsets) > 6 or max(map(abs, offsets)) > (
        40 if len(offsets) > 1 else 8
    ):
        raise RuntimeError("Need another consistent landmark to correct heading")
    angle = float(np.mean(offsets))
    corrected = reframe(data, pose, angle)
    for key, (x, y) in measured.items():
        corrected["bricks"][key].update(x=float(x), y=float(y))
    corrected.update(
        last_pose=pose, localization=dict(rotation=angle, anchors=list(measured))
    )
    return corrected


def acquire(data, color, camera, pose, send, settle, report):
    start = pose()
    # Follow the initial sweep (firmware R) even if the map's shortest
    # rotation points the other way. The angle only informs the display.
    expected = (start["theta"] - nav.bearing(
        nav.point(data["bricks"][color]) - nav.point(start)
    )) % 360
    report(f"Looking for {color} • scan bearing {expected:.0f}°")
    previous = before = None

    def read():
        nonlocal previous
        raw = camera.frame()
        if previous == raw:
            raise RuntimeError("Frozen camera during turn")
        previous = raw
        im = cv2.imdecode(np.frombuffer(raw, np.uint8), 1)
        if im is None or im.shape != (720, 1280, 3) or im.std() < 8:
            raise RuntimeError("Invalid camera frame during turn")
        return im, scan_bricks.detect(im)

    then = time.monotonic()
    anchor = start["theta"]
    visual = 0.0
    active = then
    turning = False
    with ThreadPoolExecutor(1) as pool:
        try:
            while True:
                job = pool.submit(read)
                limit = time.monotonic() + 0.32
                while not job.done():
                    pose()
                    if time.monotonic() > limit:
                        raise RuntimeError("Camera timeout during pivot")
                    time.sleep(0.006)
                im, seen = job.result()
                p = pose()
                hit = scan_bricks.select_target(seen, color)
                # Already visible at rest? PID can center it from either side.
                if hit and not turning:
                    return lock_target(data, color, p, hit)
                now = time.monotonic()
                gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
                small = cv2.resize(gray, (640, 360))
                if before is not None:
                    flow = scan_yaw.background_turn(before, small, nav.FOCAL / 2)
                    if flow is not None and abs(flow) < 7:
                        visual += flow
                before = small
                if abs(visual) > 1 or abs(nav.wrap(p["theta"] - anchor)) > 1:
                    active, anchor, visual = now, p["theta"], 0.0

                if hit and abs(nav.bearing(hit["local"])) < 6:
                    send("S")
                    settle()
                    read()  # discard a buffered frame after stopping
                    # Use the latest pose with the fresh image. Encoder updates
                    # during settling do not invalidate a visible target.
                    for _ in range(4):
                        hit = scan_bricks.select_target(read()[1], color)
                        if hit:
                            return lock_target(data, color, pose(), hit)
                    # A fleeting match is not a reason to abandon the sweep.
                    before = None
                    active = time.monotonic()
                    report("Continuing search for " + color)
                if now - active > 2.2:
                    raise RuntimeError("No wheel or camera motion for 2.2 s")
                if time.monotonic() - then > 90:
                    raise RuntimeError(f"No confirmed {color} in 90 seconds")
                send("R")
                turning = True
                time.sleep(0.035)
        finally:
            send("S")
