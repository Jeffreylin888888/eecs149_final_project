"""Short-end calibration for a supervised final approach with the C270.

Use after identifying a single brick facing the arm. The camera pitched during
the physical tests. Its floor row alone is unreliable across arm cycles.
"""

import cv2
import numpy as np
if __package__:
    from .rect_blocks import BANDS, CARPET, WIDTH_CM, _front_edge
else:
    from rect_blocks import BANDS, CARPET, WIDTH_CM, _front_edge


def remaining_cm(width_px, correction_cm=None):
    """Distance to go relative to the first miss, positive toward the brick."""
    reference = CARPET["final_approach"]
    first = reference["miss_width_px"]
    second = reference["second_width_px"]
    scale = reference["advance_cm"] / (1 / first - 1 / second)
    if correction_cm is None:
        # Anchor the extra depth to the measured lift, including stop tolerance.
        first = reference["confirmed_lift"]["width_px"]
        correction_cm = reference["deeper_cm"]
    return scale * (1 / width_px - 1 / first) + correction_cm


def close_face(frame, obj, *, previous=None):
    """Measure only the upright 1.55 cm face, including when the top is visible."""
    if list(frame.shape[1::-1]) != CARPET["size"] or obj["occluded_by"]:
        return None
    if obj["clipped"] not in ([], ["top"], ["bottom"]) or obj["color"] not in BANDS:
        return None
    hue_min, hue_max, saturation = BANDS[obj["color"]]
    if obj["color"] == "pink":
        saturation = 132
    mask = cv2.inRange(
        cv2.cvtColor(frame, cv2.COLOR_BGR2HSV),
        (hue_min, saturation, 34),
        (hue_max, 255, 255),
    )
    face = _front_edge(mask, obj["bbox_px"])
    if not face or face["floor_px"] < 160:
        return None
    width = face["width_px"]
    if not 180 <= width <= 520 or not 0.48 <= width / obj["bbox_px"][3] <= 1.1:
        return None
    face["color"] = obj["color"]
    if obj["clipped"] == ["bottom"] or face["floor_px"] > 707:
        # The frame boundary is not an edge. Only track a short end whose
        # angle was measured just before the base left the exposure.
        if (
            not previous
            or previous["color"] != obj["color"]
            or not (
                320 <= previous["width_px"] <= 520
                and previous["floor_px"] >= 585
                and 340 <= width <= 520
                and -10 <= width - previous["width_px"] <= 48
                and abs(face["center_px"] - previous["center_px"]) <= 65
            )
        ):
            return None
        x, y, w, h = obj["bbox_px"]
        rows = mask[y + round(0.36 * h) : y + round(0.86 * h), x : x + w] != 0
        spans = w - rows.argmax(1) - rows[:, ::-1].argmax(1)
        if (
            np.max(abs(spans - width)) > 0.09 * width
            or np.min(rows.sum(1)) < 0.85 * width
        ):
            return None
        face["slope_deg"] = None
        return face
    if (
        width > 445
        or abs(face["slope_deg"] - CARPET["roll_deg"]) > CARPET["edge_tolerance_deg"]
    ):
        return None
    return face


def lateral_cm(center_px, width_px):
    calibration = CARPET["final_approach"]
    axis = (
        CARPET["near"]["center_px"]
        + max(0, calibration["miss_width_px"] - width_px) * calibration["axis_slope"]
    )
    return (center_px - axis) * WIDTH_CM / width_px
