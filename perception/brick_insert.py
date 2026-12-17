"""Encoder PID for insertion after centering the selected color at grip depth.

The camera sees only the top of the brick during insertion. Keep checking
that patch, but never interpret its clipped bounding box as a new range.
"""

import time
from simple_pid import PID
import cv2
import numpy as np

if __package__:
    from . import recipient_nav as nav, rect_blocks as blocks
else:
    import recipient_nav as nav, rect_blocks as blocks

# The initial 3 cm produced a shallow lift. The user confirmed a good
# grip at the 4.8 cm setpoint (4.73 cm measured from a 243 px lock).
LIFT_CM = 3.0
EXTRA_CM = 1.8
DEPTH_CM = LIFT_CM + EXTRA_CM


def patch(raw, prior, color="pink"):
    im = cv2.imdecode(np.frombuffer(raw, np.uint8), 1)
    if im is None or im.shape != (720, 1280, 3):
        raise RuntimeError("Invalid insertion frame")
    hsv = cv2.cvtColor(im[400:], cv2.COLOR_BGR2HSV)
    low, high, sat = blocks.BANDS[color]
    if color == "pink":
        high, sat = 175, 70
    mask = cv2.inRange(hsv, (low, sat, 34), (high, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    choices = [
        c
        for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        if cv2.contourArea(c) > 2500
    ]
    if not choices:
        raise RuntimeError(f"Lost {color} during insertion")
    def cost(contour):
        x, y, w, h = cv2.boundingRect(contour)
        return abs(x+w/2-prior) + 2*(320-y-h)
    c = min(choices, key=cost)
    x, y, w, h = cv2.boundingRect(c)
    center = x + w / 2
    if (
        not 0 < x
        or x + w >= 1278
        or y + h < 155
        or h < 36
        or not 155 < w < 700
        or cv2.contourArea(c) < 0.38 * w * h
        or abs(center - prior) > 100
    ):
        raise RuntimeError(f"{color} shifted during insertion")
    return center


def insert(camera, pose, pulse, report, *, clock=time.monotonic, color="pink"):
    """Only called after confirming center and depth with the chassis stopped."""
    start = pose()
    heading = nav.rotation(-start["theta"])
    began = clock()
    controller = PID(3.6, 0.3, 0.17, sample_time=None, output_limits=(0, 9))
    last = began
    center = 395.0
    previous = None

    def sample():
        nonlocal previous, center
        stamp = clock()
        raw = camera.frame()
        if raw == previous or clock() - stamp > 0.30:
            raise RuntimeError("Stale insertion frame")
        previous = raw
        center = patch(raw, center, color)
        p = pose()
        forward, lateral = heading @ (nav.point(p) - nav.point(start))
        if (
            abs(nav.wrap(p["theta"] - start["theta"])) > 4
            or abs(lateral) > 0.35
            or forward < -0.15
            or forward > DEPTH_CM + 0.35
            or clock() - began > 10
        ):
            raise RuntimeError("Insertion left the verified line")
        return DEPTH_CM - forward

    def verify():
        for _ in range(3):
            remaining = sample()
            if abs(remaining) > 0.35:
                raise RuntimeError("Incomplete grip depth")

    report(f"Seating {color} between the jaws")
    remaining_history = []
    for _ in range(12):
        camera.frame()  # discard any motion blur
        remaining = sample()
        if remaining <= 0.25:
            verify()
            return verify
        remaining_history.append(remaining)
        if len(remaining_history) >= 4 and remaining_history[-4] - remaining < 0.1:
            raise RuntimeError("No insertion progress")
        speed = controller(-remaining, dt=min(0.5, max(0.02, clock() - last)))
        last = clock()
        pulse(min(0.145, max(0.038, 0.015 * speed), max(0.038, remaining / 14)))
    raise RuntimeError("Insertion stalled")
