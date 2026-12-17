"""Detect 3.10 x 1.55 x 1.90 cm blocks. No motion or pose commands."""
import json
from pathlib import Path

import cv2
import numpy as np

if __package__:
    from .cube_range import MOUNT
else:
    from cube_range import MOUNT

PICKUP = json.loads(Path(__file__).with_name("block_pickup.json").read_text())
CARPET = json.loads(Path(__file__).with_name("carpet_pickup.json").read_text())

WIDTH_CM, LENGTH_CM, HEIGHT_CM = 1.55, 3.10, 1.90
# OpenCV hue (0–179), minimum saturation. The carpet shows through two colors.
BANDS = {"cyan": (81, 101, 70), "pink": (140, 173, 88), "yellow": (16, 35, 135)}


def carpet_foreground(frame):
    """Learn the neutral floor in a/b chroma. Ignore brightness and carpet weave."""
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    sample = lab[frame.shape[0]//2::12, ::12, 1:].reshape(-1, 2)
    a, b = np.median(sample, axis=0)
    spread = np.median(np.abs(sample - [a, b]))
    # Keep translucent edges. Empty-floor chroma varies less than the bricks.
    radius = int(np.clip(5*spread, 9, 15))
    return cv2.bitwise_not(cv2.inRange(lab, (0, a-radius, b-radius),
                                       (255, a+radius, b+radius)))


def _front_edge(mask, box):
    """Fit the visible front face when the top is beyond the C270 image.

    Measure across many rows, then fit the base using its central columns.
    Never invent corners outside the exposure, or infer width from one side.
    """
    x, y, w, h = box
    if h < 40 or w < 50:
        return None
    pixels = mask[y:y+h, x:x+w] != 0
    rows = pixels[round(.22*h):round(.76*h)]
    if rows.mean() < .68 or not rows.any(axis=1).all():
        return None
    left, right = rows.argmax(1), w-rows[:, ::-1].argmax(1)
    l, r = float(np.median(left)), float(np.median(right))
    span = r-l
    if span < .81*w or max(np.ptp(np.percentile(edge, [10, 90]))
                            for edge in (left, right)) > .12*span:
        return None
    cols = np.arange(round(l+.18*span), round(r-.18*span))
    base = pixels[::-1, cols]
    if not base.any(axis=0).all():
        return None
    line = h-base.argmax(axis=0)
    slope, intercept = np.polyfit(cols, line, 1)
    residual = np.percentile(abs(line-slope*cols-intercept), 90)
    foot = float(np.median(line))
    if residual > max(3, .036*span) or foot < .88*h:
        return None
    return dict(center_px=x+(l+r)/2, width_px=span, floor_px=y+foot,
                slope_deg=round(float(np.degrees(np.arctan(slope))), 2))


def find_blocks(frame, figures=(), *, distant_pink=False):
    """Return all visible components, including multiple blocks of one color."""
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    k = max(1, round(max(h, w)/400))
    kernel = np.ones((2*k+1, 2*k+1), np.uint8)
    # Estimate the neutral floor on a coarse grid. The translucent pink
    # block casts a dim magenta reflection that merges into the base.
    neutral_floor = np.median(hsv[::16, ::16, 1]) < 70
    foreground = carpet_foreground(frame) if neutral_floor else None
    result = []
    for color, (low, high, saturation) in BANDS.items():
        mask = cv2.inRange(hsv, (low, saturation, 34), (high, 255, 255))
        if foreground is not None:
            mask &= foreground
            if color == "pink":
                # Keep the original close-grip mask. At range the translucent
                # side is paler, so recover it only around a solid pink core.
                core = mask & cv2.inRange(hsv, (low, 132, 34), (high, 255, 255))
                if distant_pink:
                    weak = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
                    for outline in cv2.findContours(weak, cv2.RETR_EXTERNAL,
                                                   cv2.CHAIN_APPROX_SIMPLE)[-2]:
                        x, y, bw, bh = cv2.boundingRect(outline)
                        if not (25 <= bw <= 240 and 30 <= bh <= 160 and 135 < y+bh < 640):
                            continue
                        region = np.s_[y:y+bh, x:x+bw]
                        footprint = cv2.drawContours(np.zeros((bh, bw), np.uint8),
                                                    [outline], -1, 255, cv2.FILLED,
                                                    offset=(-x, -y))
                        if cv2.countNonZero(core[region] & footprint) >= .25*bw*bh:
                            core[region] |= mask[region] & footprint
                mask = core
        clean = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        clean = cv2.morphologyEx(clean, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        for c in cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
            area = cv2.contourArea(c)
            x, y, bw, bh = cv2.boundingRect(c)
            strip = neutral_floor and y <= 2 and bw >= .035*w and bh >= 5
            if not (.00035 if strip else .0015)*w*h <= area <= .50*w*h:
                continue
            # A far block can first appear as a thin sliver along the top.
            # Keep it visible even when there is too little shape to range.
            max_aspect = 26 if strip else 2.85
            if not .42 <= bw/bh <= max_aspect or area < .38*bw*bh:
                continue
            if neutral_floor:
                box_area = np.prod(cv2.minAreaRect(c)[1])
                fill = area / max(1, box_area)
                # A solid circle fills ~79% of its bounding rectangle. Permit
                # notches in translucent studs but require a straight side.
                hull = cv2.convexHull(c)
                corners = cv2.approxPolyDP(hull, .018*cv2.arcLength(hull, True), True)
                segments = np.diff(corners[:, 0, :], axis=0, append=corners[:1, 0, :])
                if fill < .68 or (fill < .83 and
                        np.linalg.norm(segments, axis=1).max() < .50*max(bw, bh)):
                    continue
            # Require substantial actual color even when gap filling joins studs.
            if cv2.countNonZero(mask[y:y+bh, x:x+bw]) < .55*area:
                continue
            if color == "yellow":
                # Auto white balance can turn carpet yellow at stream start.
                # Count stronger yellow inside this contour, not its neighbors.
                local = hsv[y:y+bh, x:x+bw]
                core = cv2.inRange(local, (18, 180, 70), (35, 255, 255))
                footprint = cv2.drawContours(np.zeros_like(core), [c], -1, 255,
                                             cv2.FILLED, offset=(-x, -y))
                if cv2.countNonZero(core & footprint) < .18*area:
                    continue
            if color == "cyan":
                # The workbench is bluer than the block even when both saturate.
                core = cv2.inRange(hsv[y:y+bh, x:x+bw], (81, 105, 34), (99, 255, 255))
                if cv2.countNonZero(core) < .18*area:
                    continue
            poly = cv2.approxPolyDP(c, .012*cv2.arcLength(c, True), True).reshape(-1, 2)
            solidity = area/cv2.contourArea(cv2.convexHull(c))
            if len(poly) < 4 or solidity < .55:
                continue
            clipped = [s for s, gap in zip(("left","top","right","bottom"),
                                           (x, y, w-x-bw, h-y-bh)) if gap <= 2]
            m = cv2.moments(c)
            # Minifigure faces, legs and belts can share these colors.
            cx, cy = m["m10"]/area, m["m01"]/area
            if any(u <= cx < u+a and v <= cy < v+b and area < .45*a*b
                   for u, v, a, b in (f["bbox_px"] for f in figures)):
                continue
            # Clear studs can leave deep notches in the top of a cyan outline.
            min_solidity = .80 if color == "cyan" and .48 <= bw/bh <= .90 else .88
            face = None
            if clipped == ["top"] and min(x, w-x-bw) >= 4 and solidity >= .86:
                face = _front_edge(mask, (x, y, bw, bh))
                # At the 12 cm mark only a narrow strip enters the top of the
                # view. Keep a bearing and coarse range, never a grip pose.
                if (not face and strip and 7 <= bh < 40 and 80 <= bw <= 145
                        and area >= .58*bw*bh):
                    face = dict(center_px=x+bw/2, width_px=bw, floor_px=bh,
                                slope_deg=None)
                if face:
                    # Bridge small gaps in the translucent studs for display.
                    hull = cv2.convexHull(c)
                    quad = cv2.approxPolyDP(hull, .035*cv2.arcLength(hull, True), True)
                    if len(quad) == 4:
                        poly = quad.reshape(-1, 2)
            result.append(dict(color=color, bbox_px=[x, y, bw, bh], area_px=round(area),
                               front_edge=face,
                               contour_px=poly.tolist(), clipped=clipped, occluded_by=[],
                               visible_center_px=[round(cx, 1), round(cy, 1)],
                               complete=bool(not clipped and solidity >= min_solidity),
                               robot_pose_valid=False))
    # A different colored block cutting into the lower edge hides the face.
    for obj in result:
        x, y, bw, bh = obj["bbox_px"]
        for other in result:
            u, v, a, b = other["bbox_px"]
            if v+b > y+bh and v < y+bh and min(x+bw, u+a)-max(x, u) > .15*bw:
                obj["occluded_by"].append(other["color"])
                obj["complete"] = False
    # Keep concave fragments only when a foreground object explains them.
    valid = [o for o in result if o["complete"] or o["clipped"] or o["occluded_by"]]
    return sorted(valid, key=lambda o: o["visible_center_px"][0])


def _carpet_range(face):
    """Project onto the fixed carpet plane from centered front edges.

    For equal-width objects on one plane, projected width and centerline
    vary linearly with base row. Distance varies with inverse image scale.
    The base supplies scale independently of the object's orientation.
    """
    near, far = CARPET["near"], CARPET["far"]
    center, width, floor = (face[k] for k in ("center_px", "width_px", "floor_px"))
    row = float(floor - np.tan(np.radians(CARPET["roll_deg"]))*(center-near["center_px"]))
    approach = CARPET["approach"]
    if not -8 <= row <= near["floor_px"] + 85:
        return None
    # Interpolate inverse scale between the two bracketing measurements.
    # Fit a single straight gripper line anchored at the three-color median.
    points = [dict(near, delta_cm=0), dict(far, delta_cm=CARPET["separation_cm"]), *approach]
    for a, b in zip(points, points[1:]):
        if row >= b["floor_px"]:
            break
    fraction = float((a["floor_px"]-row)/(a["floor_px"]-b["floor_px"]))
    projected = a["width_px"] + fraction*(b["width_px"]-a["width_px"])
    delta = a["delta_cm"] + fraction*b["width_px"]/projected*(b["delta_cm"]-a["delta_cm"])
    rows = [near["floor_px"]-p["floor_px"] for p in points]
    slope = sum(d*(p["center_px"]-near["center_px"]) for d,p in zip(rows,points))/sum(d*d for d in rows)
    axis = near["center_px"] + (near["floor_px"]-row)*slope
    ratio = width/projected
    edge = ("short" if abs(ratio-1) <= .17 else
            "long" if abs(ratio-LENGTH_CM/WIDTH_CM) <= .30 else "unknown")
    glimpse = face["slope_deg"] is None
    square = not glimpse and abs(face["slope_deg"]-CARPET["roll_deg"]) <= CARPET["edge_tolerance_deg"]
    if glimpse and edge == "short":
        edge = "partial"
    lateral = (center-axis)*WIDTH_CM/projected
    at_distance = abs(delta) <= CARPET["depth_tolerance_cm"]
    if at_distance and edge == "short" and abs(ratio-1) > CARPET["width_tolerance"]:
        edge = "unknown"
    centered = abs(lateral) <= CARPET["lateral_tolerance_cm"]
    return dict(mount="carpet", estimated=True, front_width_px=width,
                face_center_px=center, axis_px=round(axis, 1), floor_px=floor,
                edge=edge, square=square, projected_width_cm=round(WIDTH_CM*ratio, 2),
                lateral_cm=round(lateral, 2), pickup_delta_cm=round(delta, 2),
                centered=centered, at_distance=at_distance,
                reference_match=edge == "short" and square and at_distance and centered)


def measure_block(frame, obj, ref=MOUNT):
    """Estimate narrow-end range; near pickup both sides must remain visible."""
    h, w = frame.shape[:2]
    if obj["clipped"] == ["top"]:
        if [w,h] == CARPET["size"] and not obj["occluded_by"] and obj.get("front_edge"):
            return _carpet_range(obj["front_edge"])
        return None
    cropped = obj["clipped"] == ["bottom"]
    if (w*9 != h*16 or obj["occluded_by"] or
            (not cropped and (not obj["complete"] or obj["clipped"]))):
        return None
    x, y, bw, bh = obj["bbox_px"]
    if min(x, y, w-x-bw) < 4 or bw < 36:
        return None
    if cropped:
        if not .16*w <= bw <= .52*w or not .43 <= bw/bh <= 1.35:
            return None
    elif h-y-bh < 4 or not .48 <= bw/bh <= WIDTH_CM/HEIGHT_CM*1.10:
        return None
    low, high, sat = BANDS[obj["color"]]
    if obj["color"] == "cyan" and not cropped:
        # Include the darker blue rim only inside an established cyan outline.
        high = 103
    hsv = cv2.cvtColor(frame[y:y+bh, x:x+bw], cv2.COLOR_BGR2HSV)
    pixels = cv2.inRange(hsv, (low, sat, 34), (high, 255, 255)) != 0
    # Use the same section of the front face used to record the yellow reference.
    rows = pixels[round(.52*bh):round(.82*bh)]
    left, right = rows.argmax(1), bw-rows[:, ::-1].argmax(1)
    span = float(np.median(right-left))
    if span < .84*bw or np.mean(rows) < .56 or np.percentile(abs(right-left-span), 90) > .09*span:
        return None
    if cropped:
        # The near end fills the bottom. Look for the narrower receding top
        # and straight sides rather than guessing depth from the cut-off height.
        top = pixels[round(.10*bh):round(.20*bh)]
        if obj["color"] == "cyan":
            # The translucent studs transmit the background. Within this
            # confirmed footprint accept fainter cyan on the receding top.
            top = cv2.inRange(hsv[round(.10*bh):round(.20*bh)],
                              (81, 42, 34), (99, 255, 255)) != 0
        top_width = np.median(np.where(top.any(1), bw-top[:, ::-1].argmax(1)-top.argmax(1), 0))
        if not .38*span < top_width < .94*span or min(top.mean(), pixels[-5:].mean()) < .25:
            return None
        if max(np.ptp(np.percentile(edge, [5, 95])) for edge in (left, right)) > .12*span:
            return None
    else:
        base = pixels[::-1, round(.1*bw):round(.9*bw)]
        gaps = np.where(base.any(axis=0), base.argmax(axis=0), bh)
        if np.percentile(gaps, 90) > .10*span:
            return None
    center = x+float(np.median(left+right))/2
    scale = w/PICKUP["image_width"]
    target = PICKUP["face_width_px"]*scale
    # Keep the measured close-up center. The old cube's gripper line used
    # a different mount. Away from pickup assume parallel optical/drive axes.
    axis = w/2 + (PICKUP["face_center_px"]-PICKUP["image_width"]/2)*span/PICKUP["face_width_px"]
    lateral = (center-axis)*WIDTH_CM/span
    focal = (ref.depth_cm*ref.width_px + ref.far[0]*ref.far[2])/(2*ref.side_cm)*w/ref.image_width
    front = focal*WIDTH_CM/span
    delta = front - focal*WIDTH_CM/target
    at_distance = abs(span/target-1) <= PICKUP["width_tolerance"]
    centered = abs(lateral) <= PICKUP["lateral_tolerance_cm"]
    if at_distance and (not cropped or abs(y-PICKUP["top_px"]*scale) > .09*h):
        return None
    return dict(front_cm=round(front, 1), lateral_cm=round(lateral, 2),
                axis_px=round(axis, 1), face_center_px=round(center, 1),
                front_width_px=span, estimated=True, pickup_delta_cm=round(delta, 1),
                at_distance=at_distance, centered=centered,
                reference_match=at_distance and centered)


def block_label(r):
    if r.get("mount") == "carpet":
        if r["edge"] == "partial":
            return "Distant strip / track only"
        if r["edge"] == "long":
            return "Wide edge / hold"
        if r["edge"] != "short" or not r["square"]:
            return "Check angle / hold"
        if r["reference_match"]:
            return "Short edge / aligned"
    depth = "Pickup distance" if r["at_distance"] else (
        f'~{abs(r["pickup_delta_cm"]):.1f} cm ' + ("farther" if r["pickup_delta_cm"] > 0 else "closer"))
    side = "centered" if r["centered"] else (
        f'{abs(r["lateral_cm"]):.1f} cm ' + ("right" if r["lateral_cm"] > 0 else "left"))
    return f"{depth} / {side}"


def black_base(frame, figure):
    """Look for a dark rectangular strip under the feet of a matched figure.

    Allow either viewing direction, cropped bases, and black legs touching
    the base. Require two visible sides to avoid accepting a dark floor.
    """
    x, y, w, h = figure["bbox_px"]
    cx, feet = x+w//2, y+h
    left, right = max(0, cx-w), min(frame.shape[1], cx+w)
    top, bottom = max(0, feet-round(.07*h)), min(frame.shape[0], feet+round(.38*h))
    if bottom-top < .15*h:
        return None
    value = frame[top:bottom, left:right].max(axis=2)
    # A local threshold keeps dim blue, yellow and pink out of the base.
    dark = value < min(76, .55*float(np.percentile(value, 90)))
    center = cx-left
    spans = []
    for j, row in enumerate(dark):
        if not row[center]:
            continue
        out_l, out_r = np.flatnonzero(~row[:center]), np.flatnonzero(~row[center:])
        if not out_l.size or not out_r.size:
            continue
        a, b = int(out_l[-1]+1), int(center+out_r[0])
        if .40*w <= b-a <= 1.50*w and abs((a+b)/2-center) <= .23*w:
            spans.append((j, a, b))
    if len(spans) < .12*h:
        return None
    _, u, v = np.median(spans, axis=0)
    rows = [j for j, a, b in spans if max(abs(a-u), abs(b-v)) <= .1*w]
    if (len(rows) < .12*h or rows[-1]-rows[0]+1 > 1.35*len(rows)
            or top+rows[0] > feet+.12*h or top+rows[-1] < feet+.09*h):
        return None
    return [left+round(u), top+rows[0], round(v-u), rows[-1]-rows[0]+1]
