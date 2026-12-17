"""Display-only front-plane depth and lateral offset for the fixed C270 mount.

Positive lateral = camera right. The gripper line is fitted from two centered
observations. The result is not a pose or an indication that the arm is within reach.
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Reference:
    width_px: float
    center_px: float
    depth_cm: float
    far: tuple = (175, 512.5, 20.0)  # span, center, lens-to-face cm
    image_width: int = 1280
    side_cm: float = 2.54


# Medians from two nine-frame bursts with blue on the gripper line, Dec 15.
MOUNT = Reference(238, 483, 14.0)


def face_span(frame, obj):
    """Measure the saturated face across its middle, avoiding top and shadows."""
    if not obj["complete"] or obj.get("clipped") or obj.get("occluded_by"):
        return None
    x, y, w, h = obj["bbox_px"]
    height, width = frame.shape[:2]
    if (min(x, y, width-x-w, height-y-h) < 4 or min(w, h) < 36
            or not .67 <= w/h <= 1.38):
        return None
    hsv = cv2.cvtColor(frame[y:y+h, x:x+w], cv2.COLOR_BGR2HSV)
    hue, sat, v = cv2.split(hsv)
    colors = {"red": (hue <= 10) | (hue >= 170), "blue": (hue >= 96) & (hue <= 124),
              "green": (hue >= 40) & (hue <= 92)}
    # Saturation separates the blue face from the blue tabletop and reflections.
    core = sat[h//3:2*h//3, w//3:2*w//3]
    limit = np.clip(np.median(core) * .76, 85 if obj["color"] == "green" else 110, 160)
    inside = colors[obj["color"]] & (sat >= limit) & (v >= 12)
    rows = inside[round(h*.3):round(h*.7)]
    left, right = rows.argmax(axis=1), w-rows[:, ::-1].argmax(axis=1)
    l, r = float(np.median(left)), float(np.median(right))
    span = r-l
    if span < .77*w or rows.sum(axis=1).mean() < .91*span:
        return None
    if np.percentile(abs((right-left)-span), 90) > .09*span:
        return None
    cols = inside[:, round(l+.3*span):round(l+.7*span)]
    vertical = np.median(cols.sum(axis=0))
    if not .83*span <= vertical <= 1.2*span or vertical < .72*h:
        return None
    return span, x + (l+r)/2


def measure(frame, obj, ref=MOUNT):
    shape = frame.shape[:2]
    if shape[1]*9 != shape[0]*16:
        return None
    face = face_span(frame, obj)
    if face is None:
        return None
    span, center = face
    return project_span(shape[1], span, center, ref.side_cm, ref)


def project_span(image_width, span, center, width_cm, ref=MOUNT):
    """Convert measured width to the equivalent calibration cube span."""
    scale = image_width/ref.image_width
    equivalent = span * ref.side_cm / width_cm
    # Fit a single pinhole scale. Each reference independently estimates
    # focal length times cube side. Avoid a spurious constant depth bias.
    far_width, far_center, far_depth = ref.far
    k = (ref.depth_cm*ref.width_px + far_depth*far_width) / 2
    depth = k * scale/equivalent
    # The gripper's projected line is affine in inverse depth (image span).
    ratio = (equivalent/scale - far_width) / (ref.width_px - far_width)
    axis = scale * (far_center + ratio*(ref.center_px-far_center))
    lateral = (center-axis)*width_cm/span
    return dict(front_cm=round(depth, 1), lateral_cm=round(lateral, 1),
                axis_px=round(axis, 1), front_width_px=round(span, 1),
                face_center_px=round(center, 1), estimated=True)


def range_text(value):
    offset = value["lateral_cm"]
    side = "centered" if abs(offset) < .2 else f"{abs(offset):.1f} cm " + ("right" if offset > 0 else "left")
    return f'~{value["front_cm"]:.1f} cm  /  {side}'
