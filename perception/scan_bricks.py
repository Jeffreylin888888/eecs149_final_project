"""C270 sweep observations only. A scan is never a grip authorization."""

import cv2
import numpy as np
if __package__:
    from . import recipient_nav as n
    from .rect_blocks import find_blocks, WIDTH_CM, LENGTH_CM, HEIGHT_CM, CARPET
else:
    import recipient_nav as n
    from rect_blocks import find_blocks, WIDTH_CM, LENGTH_CM, HEIGHT_CM, CARPET

COLORS = ("yellow", "cyan", "pink")
ORDER = ("0", "1", "2", "3", *COLORS)


def select_target(items, color, previous=None):
    """One brick per color, yellow then cyan then pink across the camera."""
    candidates = [o for o in items if o["color"] == color]
    if len(candidates) < 2:
        return next(iter(candidates), None)

    def box(o):
        return o["box"] if "box" in o else o["bbox_px"]

    def center(b):
        x, y, w, h = b
        return x + w / 2, y + h / 2

    def cost(o):
        b = box(o)
        x, y = center(b)
        # Keep following a growing target even as it moves toward the jaw axis.
        if previous is not None:
            u, v = center(previous)
            dist = np.hypot(x-u, y-v) + 1.5 * abs(b[3]-previous[3])
        else:
            dist = abs(x-640)
        for other in items:
            if other["color"] != color:
                dx = center(box(other))[0] - x
                if dx * (COLORS.index(other["color"]) - COLORS.index(color)) < 0:
                    dist += 120
        return dist + max(0, 310-y)*3 + 80*bool(o.get("clipped"))

    return min(candidates, key=cost)


def detect(frame):
    """Range from vertical extent. Do not mistake a side view for a short end."""
    out = []
    for item in find_blocks(frame, distant_pink=True):
        if not item["complete"] or item["occluded_by"]:
            continue
        x, y, w, h = item["bbox_px"]
        u = x + w / 2
        if not (
            30 <= h <= 160
            and 25 <= w <= 240
            and 135 < y + h < 520
            and abs(u - 640) < 515
        ):
            continue
        contour = np.float32(item["contour_px"])
        # Remove camera roll before comparing side lengths.
        upright = (contour - [u, y + h / 2]) @ n.rotation(CARPET["roll_deg"])
        span, height = np.ptp(upright, axis=0)
        if height < 25 or item["area_px"] < 0.60 * span * height:
            continue
        # Small top-face contribution at this low viewing angle.
        z = n.FOCAL * (HEIGHT_CM + 0.12) / height
        width = span * z / n.FOCAL
        if not 1.16 <= width <= 3.96 or not 19 <= z <= 105:
            continue
        edge = (
            "short"
            if abs(width - WIDTH_CM) < 0.34
            else "wide"
            if abs(width - LENGTH_CM) < 0.35
            else "oblique"
        )
        # Check the contour base for a straight edge before marking it.
        line = None
        if edge == "short":
            hull = cv2.convexHull(contour).reshape(-1, 2)
            for a, b in zip(hull, np.roll(hull, -1, axis=0)):
                if (
                    min(a[1], b[1]) > y + 0.82 * h
                    and abs(a[0] - b[0]) > 0.48 * w
                    and abs(a[1] - b[1]) < 0.16 * abs(a[0] - b[0])
                ):
                    line = np.int32([a, b]).tolist()
                    break
            if line is None:
                edge = "uncertain"
        depth = z + (LENGTH_CM if edge == "short" else WIDTH_CM) / 2
        out.append(
            dict(
                color=item["color"],
                box=[x, y, w, h],
                edge=edge,
                line=line,
                local=[float(n.FORWARD + depth), float((640 - u) * depth / n.FOCAL)],
            )
        )
    return out


def draw(im, items):
    for b in items:
        x, y, w, h = b["box"]
        col = {
            "yellow": (20, 230, 255),
            "cyan": (255, 235, 20),
            "pink": (185, 55, 255),
        }[b["color"]]
        cv2.rectangle(im, (x, y), (x + w, y + h), col, 2)
        if b["line"]:
            cv2.line(im, *map(tuple, b["line"]), (30, 255, 90), 5)
        cv2.putText(
            im, b["color"], (x, max(y - 9, 25)), 0, 0.72, col, 2
        )


def estimate(hits):
    if len(hits) < 3:
        return None
    pts = np.array([q for q, e in hits])
    med = np.median(pts, axis=0)
    keep = np.linalg.norm(pts - med, axis=1) < 9
    if keep.sum() < max(3, len(hits) * 0.65):
        return None
    x, y = np.median(pts[keep], axis=0)
    votes = [e for (_, e), ok in zip(hits, keep) if ok]
    label = max(set(votes), key=votes.count)
    if votes.count(label) < max(3, len(votes) * 0.6):
        label = "uncertain"
    return dict(
        x=round(float(x), 2), y=round(float(y), 2), edge=label, observations=len(votes)
    )


def validate(tags, bricks, origin):
    """Check clockwise bearing order at the scan origin, including the 360 seam."""
    objects = {**tags, **bricks}
    present = [i for i in ORDER if i in objects]
    if not present or present[0] != "0":
        return False
    angles = [n.bearing(n.point(objects[i]) - n.point(origin)) for i in present]
    sweep = [(angles[0] - a) % 360 for a in angles]
    return all(b - a > 3 for a, b in zip(sweep, sweep[1:] + [360]))


class StartTagReturn:
    """Ignore the initial view, transient dropouts and duplicate C270 frames."""

    def __init__(self):
        self.last = None
        self.armed = False
        self.hits = []
        self.closed = False

    def observe(self, seq, pose, ids, sweep):
        if self.last is not None and seq <= self.last:
            return False
        self.last = seq
        # SweepMap can confirm pink only after 0, 1, 2, 3, yellow, cyan.
        # Blank frames between pink and ID 0 are expected.
        if "pink" not in sweep.bricks:
            return False
        self.armed = True
        tag = ids.get(0, ids.get("0"))
        if tag is None:
            if not self.closed:
                self.hits.clear()
            return False
        point = n.project(pose, tag["local"])
        if self.hits and np.linalg.norm(point - self.hits[-1][1]) > 7:
            if self.closed:
                return False
            self.hits.clear()
        self.hits.append((seq, point))
        if not self.closed and len(self.hits) >= 2:
            self.closed = True
            return True
        return False

    def align(self, sweep, pose, *, settled=None):
        """Rotate the accumulated map into the wheel frame at the actual stop."""
        if not self.closed:
            raise RuntimeError("ID 0 has not returned")
        pivot = n.point(pose)
        old = n.point(sweep.tags["0"])
        hits = self.hits if settled is None else settled
        observed = np.median([p for _, p in hits[-5:]], axis=0)
        correction = n.wrap(n.bearing(observed - pivot) - n.bearing(old - pivot))
        sweep.rotate_history(pose, correction)
        sweep.tags["0"].update(x=float(observed[0]), y=float(observed[1]),
                               observations=sweep.tags["0"]["observations"] + len(hits))
        return dict(frames=[i for i, _ in self.hits], correction_deg=round(correction, 2))


class SweepMap:
    """Accumulate only a verified prefix of the known order, starting at ID 0."""

    def __init__(self, origin):
        self.origin = dict(origin)
        self.tags = {}
        self.bricks = {}
        self.hits = {key: [] for key in ORDER}

    def rotate_history(self, pose, degrees):
        """Keep stored landmarks in the wheel frame after recovering lost yaw."""
        pivot = n.point(pose)
        rotation = n.rotation(degrees)

        def transform(q):
            return pivot + rotation @ (q - pivot)

        for key, pts in self.hits.items():
            self.hits[key] = [(transform(p), edge) for p, edge in pts]

        def moved(obj):
            x, y = transform(n.point(obj))
            return dict(obj, x=float(x), y=float(y))

        self.origin = moved(self.origin)
        self.origin["theta"] = n.wrap(self.origin["theta"] + degrees)
        self.tags = {k: moved(q) for k, q in self.tags.items()}
        self.bricks = {k: moved(q) for k, q in self.bricks.items()}

    def plausible(self, key, point):
        known = {**self.tags, **self.bricks}
        if not all(k in known for k in ORDER[: ORDER.index(key)]):
            return False
        if key in known and np.linalg.norm(point - n.point(known[key])) >= 9:
            return False
        known[key] = dict(x=point[0], y=point[1])
        return validate(known, {}, self.origin)

    def observe(self, pose, ids, items):
        # Process simultaneous detections by bearing order, not detector order.
        for key in ORDER:
            if key in COLORS:
                candidates = [b for b in items if b["color"] == key]
            else:
                tag = ids.get(int(key), ids.get(key))
                candidates = [tag] if tag else []
            possible = []
            for hit in candidates:
                point = n.project(pose, hit["local"])
                if self.plausible(key, point):
                    possible.append((point, hit.get("edge")))
            if len(possible) != 1:
                continue
            pts = self.hits[key]
            pts.append(possible[0])
            # A few isolated pixels must not poison a later, coherent cluster.
            if key not in self.tags and key not in self.bricks:
                del pts[:-8]
            if key in COLORS:
                obj = estimate(pts)
            else:
                points = np.array([q for q, _ in pts])
                median = np.median(points, axis=0)
                good = points[np.linalg.norm(points - median, axis=1) < 9]
                if len(good) < max(2, 0.6 * len(pts)):
                    continue
                x, y = np.median(good, axis=0)
                obj = dict(
                    x=round(float(x), 2), y=round(float(y), 2), observations=len(good)
                )
            if obj and self.plausible(key, n.point(obj)):
                if key in COLORS:
                    self.bricks = {**self.bricks, key: obj}
                else:
                    self.tags = {**self.tags, key: obj}


def confirmed_items(pose, items, mapped):
    """Keep raw candidates for logging, but label only mapped bricks on the sweep."""
    return [
        b
        for b in items
        if b["color"] in mapped
        and np.linalg.norm(n.project(pose, b["local"]) - n.point(mapped[b["color"]]))
        < 9
    ]
