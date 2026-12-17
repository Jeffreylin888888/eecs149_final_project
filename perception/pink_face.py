"""Track the saturated end of a selected brick below the C270 horizon."""

import cv2
import numpy as np

if __package__:
    from . import rect_blocks as blocks
else:
    import rect_blocks as blocks


def color_center(mask, box):
    """OpenCV CamShift on the selected color probability mask.

    Use the project's HSV bands instead of a manually sampled histogram.
    Limit the search to the selected blob so it cannot follow a second patch.
    """
    x, y, w, h = box
    roi = mask[y:y+h, x:x+w]
    ellipse, _ = cv2.CamShift(roi, (0, 0, w, h),
                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 1))
    if min(ellipse[1]) <= 0:
        return x + w / 2
    return float(x + ellipse[0][0])


def measure(im, previous=None, objects=None, *, color="pink", box=None):
    if im is None or im.shape != (720, 1280, 3):
        return None
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    low, high, saturation = blocks.BANDS[color]
    if color == "pink":
        high = 175
        saturation = 145 if previous and previous["floor_px"] >= 645 else 165
    elif color == "cyan":
        # The translucent side and its reflection merge at low saturation.
        # Include the blue rim of the end face in the tighter mask.
        low, high, saturation = 86, 110, 105
    mask = cv2.inRange(hsv, (low, saturation, 34), (high, 255, 255))
    clean = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    cs = [
        c
        for c in cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        if cv2.contourArea(c) > 1700 and max(c[:, 0, 1]) > 320
    ]
    if not cs:
        return None
    if box is None and previous is None and len(cs) != 1:
        return None
    def offset(contour):
        x, y, w, h = cv2.boundingRect(contour)
        if box is not None:
            return abs(x+w/2-box[0]-box[2]/2) + abs(y+h-box[1]-box[3])
        return abs(x+w/2-previous["center_px"])
    c = min(cs, key=offset) if len(cs) > 1 else cs[0]
    if box is not None and offset(c) > max(40, box[2]*0.5):
        return None
    x, y, w, h = cv2.boundingRect(c)
    if not (
        1 < x
        and x + w < 1279
        # The top of a nearby brick rises above the horizon as it grows.
        # Use its midpoint to separate the brick from background patches.
        and y > 0 and y + h / 2 > 300
        and 52 < w < 410
        and h > 62
        and cv2.contourArea(c) > (0.45 if previous and y + h >= 715 else 0.60) * w * h
    ):
        return None
    if objects is None:
        objects = blocks.find_blocks(im, distant_pink=True)
    if any(
        o["color"] != color and o["bbox_px"][1] + o["bbox_px"][3] > 510
        for o in objects
    ):
        return None
    clipped = y + h >= 715
    if clipped and (not previous or previous["floor_px"] < 645):
        return None
    # Median horizontal spans suppress isolated studs and reflections. A
    # pre-oriented brick needs only a color center and a width for depth.
    lo, hi = (0.66, 0.94) if clipped else (0.22, 0.76)
    rows = clean[y + int(h * lo):y + int(h * hi), x:x + w] > 0
    rows = rows[rows.any(axis=1)]
    if len(rows) < 10:
        return None
    left = rows.argmax(1)
    right = w - rows[:, ::-1].argmax(1)
    width = float(np.median(right - left))
    if width < 52 or (previous is None and y <= 300 and width > LOCK_WIDTH):
        return None
    face = dict(width_px=width, center_px=color_center(clean, (x, y, w, h)),
                floor_px=y + h, clipped=clipped)
    if previous and (
        abs(face["center_px"] - previous["center_px"]) > 220
        or not 0.85 < face["width_px"] / previous["width_px"] < 1.38
    ):
        return None
    return face


# C270 tilted up, 1280x720. Start the encoder insertion at the measured
# 248 px reference. This is the open-jaw position, before the arm lowers.
LOCK_WIDTH = 248.0


def errors(face, focal):
    width = face["width_px"]
    distance = focal * blocks.WIDTH_CM * (1 / width - 1 / LOCK_WIDTH)
    # Track the image center at range. Blend into the measured jaw axis
    # for insertion. A raw center grip landed 3 cm left of this brick.
    # Stay at image center until roughly 5 cm from the insertion point.
    blend = min(1.0, max(0.0, (width - 155) / 80))
    axis = 640.0 + blend * (488 - 0.615 * width - 640.0)
    side = (face["center_px"] - axis) * blocks.WIDTH_CM / width
    return distance, side
