"""C270 4 cm recipient scan and one-ID approach via the running Relay console."""

import argparse
import itertools
import json
import math
import re
import time
from collections import defaultdict
from pathlib import Path
from urllib.request import Request, urlopen

import cv2
import numpy as np

if __package__:
    from .perception import TagFinder, tag_pose
    from .recipient_map import render
else:
    from recipient_map import render

    if hasattr(__import__('perception'), '__path__'):
        from perception.perception import TagFinder, tag_pose
    else:
        from perception import TagFinder, tag_pose

DICTIONARY = "DICT_4X4_50"
IDS = set(range(4))
SIZE = 4.0
# C270 pinhole estimate from the two previous 1280x720 cube observations.
FOCAL = (238 * 14 + 175 * 20) / (2 * 2.54)
FORWARD = 8.0  # estimated lens position ahead of the axle, cm
K = np.array([[FOCAL, 0, 640], [0, FOCAL, 360], [0, 0, 1.0]])
FINDER = TagFinder(DICTIONARY)
ROOT = Path(__file__).resolve().parents[1] / "work" / "recipients"


def wrap(a):
    return (a + 180) % 360 - 180


def point(p):
    return np.array([p["x"], p["y"]])


def rotation(angle):
    a = math.radians(angle)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def observe(gray):
    if gray.shape != (720, 1280):
        raise ValueError("Expected a 1280x720 C270 frame")
    seen = {}
    for i, c in FINDER.detect(gray):
        if i not in IDS:
            continue
        if i in seen:
            raise ValueError(f"Duplicate ID {i}")
        edges = np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)
        if (
            min(edges) < 20
            or min(edges) < 0.5 * max(edges)
            or (c < 4).any()
            or (c > [1275, 715]).any()
        ):
            continue
        # The cards stand upright. Reject inverted reflections in the floor.
        if c[2:, 1].mean() - c[:2, 1].mean() < 0.65 * max(edges):
            continue
        fit = tag_pose(c, SIZE, K, np.zeros(5))
        if fit is None:
            continue
        _, (x, y, z) = fit
        if not 7 < z < 220 or abs(y) > 0.3 * z:
            continue
        seen[i] = {"local": [float(z) + FORWARD, -float(x)], "corners": c.tolist()}
    return seen


def consensus(samples):
    """Require repeated, spatially consistent detections from different frames."""
    for i in sorted(IDS):
        hits = [s[i] for s in samples if i in s]
        if len(hits) < 2:
            continue
        xy = np.array([v["local"] for v in hits])
        med = np.median(xy, axis=0)
        ok = np.linalg.norm(xy - med, axis=1) <= max(2.0, 0.06 * med[0])
        if ok.sum() >= 2:
            yield i, np.median(xy[ok], axis=0), int(ok.sum())


def bearing(xy):
    return math.degrees(math.atan2(xy[1], xy[0]))


def project(p, local):
    return point(p) + rotation(p["theta"]) @ local


def make_map(folder):
    rows = [json.loads(x) for x in (folder / "scan.jsonl").read_text().splitlines()]
    groups, hits = defaultdict(list), defaultdict(list)
    for row in rows:
        groups[row["img"].split("-")[0]].append(row)
    progress = 0.0
    previous = rows[0]["pose"]
    for group in groups.values():
        pose = group[0]["pose"]
        progress += wrap(previous["theta"] - pose["theta"])
        previous = pose
        obs = [observe(cv2.imread(str(folder / r["img"]), 0)) for r in group]
        for i, local, n in consensus(obs):
            best = next((r, o[i]) for r, o in zip(group, obs) if i in o)
            hits[i].append(
                (project(pose, local), n, best, abs(bearing(local)), progress)
            )
    start, end = rows[0]["pose"], rows[-1]["pose"]
    total = sum(
        wrap(a["pose"]["theta"] - b["pose"]["theta"])
        for a, b in itertools.pairwise(rows)
    )
    # Close the loop with repeats across the seam. Anchor to the final pose.
    errors = []
    for views in hits.values():
        early = [v for v in views if v[4] < 45]
        late = [v for v in views if v[4] > 315]
        for a in early:
            for b in late:
                p, q = a[0] - point(end), b[0] - point(end)
                if abs(np.linalg.norm(p) - np.linalg.norm(q)) < 8:
                    errors.append(wrap(bearing(q) - bearing(p)) * total / (b[4] - a[4]))
    drift = float(np.median(errors)) if errors else 0.0
    if abs(drift) > 25 or (errors and np.ptp(errors) > 14):
        raise RuntimeError("Inconsistent loop closure. Repeat the scan.")
    tags = {}
    for i, views in sorted(hits.items()):
        views = [
            (
                point(end)
                + rotation(drift * (1 - t / total) if total else 0) @ (xy - point(end)),
                n,
                img,
                offset,
            )
            for xy, n, img, offset, t in views
        ]
        pts = np.array([v[0] for v in views])
        med = np.median(pts, axis=0)
        good = [v for v in views if np.linalg.norm(v[0] - med) < 8]
        if not good or len(good) < len(views) * 0.6:
            continue
        xy = np.median([v[0] for v in good], axis=0)
        r, hit = min(good, key=lambda v: v[3])[2]
        tags[str(i)] = {
            "x": round(float(xy[0]), 2),
            "y": round(float(xy[1]), 2),
            "observations": sum(v[1] for v in good),
            "views": len(good),
            "image": r["img"],
            "corners": hit["corners"],
            "range_cm": round(math.dist(xy, point(end)), 1),
            "turn_deg": round(wrap(bearing(xy - point(end)) - end["theta"]), 1),
        }
    return {
        "dictionary": DICTIONARY,
        "size_cm": SIZE,
        "estimated": True,
        "fx_px": FOCAL,
        "lens_forward_cm": FORWARD,
        "started": rows[0]["t"],
        "time": rows[-1]["t"],
        "origin": start,
        "pose": end,
        "clockwise_deg": round(total, 1),
        "stops": len(groups),
        "seam_adjustment_deg": round(drift, 2),
        "tags": tags,
        "complete": bool(355 <= total <= 375 and len(tags) == 4),
    }


def save(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)


def build(folder):
    folder = folder.resolve()
    result = make_map(folder)
    save(folder / "map.json", result)
    if not result["complete"]:
        raise RuntimeError(
            f"Incomplete scan, kept previous map. Found {list(result['tags'])}"
        )
    render(folder, result)
    save(ROOT / "current.json", {"folder": str(folder)})
    return result


def fetch(port, path, headers=None, data=None):
    req = Request(f"http://127.0.0.1:{port}{path}", data=data, headers=headers or {})
    return urlopen(req, timeout=3)


def token(port, pattern):
    return re.search(pattern, fetch(port, "/").read()).group(1).decode()


def check(s):
    if (
        s.get("mode") != "tcp"
        or s["d"]["link"] != "connected"
        or s["age"] > 0.42
        or s["d"]["halted"]
        or s["d"]["resetting"]
        or s["d"]["queue"]
        or any(s[k] for k in ["manualArm", "planning", "active", "paused"])
        or s["arm"]["mode"] != "IDLE"
        or s["arm"]["carrying"]
    ):
        raise RuntimeError("Need a fresh TCP link and a stopped, idle, empty robot")
    return s


class Robot:
    """Single bounded Relay jog at a time. No arm commands or direct UART access."""

    def __init__(self):
        self.key = token(8773, rb'"X-Console": "([\w-]+)"')
        self.cam = {"X-View": token(8788, rb'robot-camera-key" content="([\w-]+)"')}
        self.seq = 0
        self.ticket = self.state()["version"]
        if b"active=False" in fetch(8788, "/health").read():
            fetch(8788, "/start", self.cam, b"").close()

    def state(self):
        return check(json.load(fetch(8773, "/state")))

    def frame(self):
        for _ in range(6):
            with fetch(
                8788, "/frame", {**self.cam, "X-After": str(self.seq)}, b""
            ) as r:
                if r.status == 200 and int(r.headers["X-Frame"]) > self.seq:
                    self.seq = int(r.headers["X-Frame"])
                    return r.read()
        raise RuntimeError("Camera stalled")

    def look(self, folder=None, index=0):
        self.frame()  # discard anything left over from the last movement
        start = self.state()
        group, raw_frames, log = [], set(), []
        for _ in range(3):
            raw = self.frame()
            self.latest_jpeg = raw
            raw_frames.add(raw)
            im = cv2.imdecode(np.frombuffer(raw, np.uint8), 0)
            group.append(observe(im))
            if folder:
                path = folder / f"{index:03}-{self.seq}.jpg"
                path.write_bytes(raw)
                log.append(
                    json.dumps(
                        {"img": path.name, "pose": start["pose"], "t": time.time()}
                    )
                )
        end = self.state()
        p, q = start["pose"], end["pose"]
        if (
            len(raw_frames) < 2
            or abs(wrap(p["theta"] - q["theta"])) > 1.2
            or math.dist(point(p), point(q)) > 0.5
            or start["version"] != self.ticket
            or end["version"] != self.ticket
        ):
            raise RuntimeError("Camera frozen, pose unsettled or console interrupted")
        if folder:
            with (folder / "scan.jsonl").open("a") as f:
                print(*log, sep="\n", file=f)
        self.last = q
        self.frame_time = time.monotonic()
        return q, {i: v for i, v, _ in consensus(group)}

    def approach(self, target, guard=None, scan_time=None):
        from concurrent.futures import ThreadPoolExecutor

        headers = {"X-Console": self.key, "Content-Type": "application/json"}
        body = json.dumps(
            {"action": "recipient", "version": self.ticket, "id": target, "scan_time": scan_time}
        ).encode()

        def run():
            req = Request("http://127.0.0.1:8773/control", data=body, headers=headers)
            with urlopen(req, timeout=150) as r:
                return json.load(r)["message"]

        pool = ThreadPoolExecutor(1)
        try:
            with fetch(8773, "/state", headers) as r:
                state = json.load(r)
                if not state.get("recipientPID") or (scan_time is not None and not state.get("visualPID")):
                    raise RuntimeError(
                        "Restart the updated Relay console before moving."
                    )
            job = pool.submit(run)
            while not job.done():
                time.sleep(0.16)
                if guard:
                    try:
                        guard()
                    except RuntimeError:
                        fetch(8773, "/control", headers, b'{"action":"stop"}').close()
                        raise
                fetch(8773, "/state", headers).close()
            from urllib.error import HTTPError

            try:
                return job.result()
            except HTTPError as e:
                raise RuntimeError(e.read().decode()) from None
        finally:
            pool.shutdown(wait=False, cancel_futures=True)

    def pulse(self, direction):
        from concurrent.futures import ThreadPoolExecutor

        s = self.state()
        if (
            direction not in ("L", "R", "F")
            or s["version"] != self.ticket
            or time.monotonic() - self.frame_time > 0.8
        ):
            raise RuntimeError("Interrupted or stale observation")
        if (
            math.dist(point(self.last), point(s["pose"])) > 0.5
            or abs(wrap(self.last["theta"] - s["pose"]["theta"])) > 1
        ):
            raise RuntimeError("Robot moved since the camera check")
        headers = {"X-Console": self.key, "Content-Type": "application/json"}
        data = json.dumps(
            {"action": "jog", "version": self.ticket, "direction": direction}
        ).encode()
        # Relay rotates its version when it accepts a jog. Remember it before the
        # pulse ends so an intervening Stop or a second operator cancels the loop.
        with ThreadPoolExecutor(1) as pool:
            future = pool.submit(fetch, 8773, "/control", headers, data)
            accepted = None
            while not future.done():
                v = self.state()["version"]
                if v != self.ticket and not future.done():
                    accepted = v
                    break
                time.sleep(0.025)
            json.load(future.result())
        time.sleep(0.68)
        post = self.state()
        if accepted is None or post["version"] != accepted:
            raise RuntimeError("Interrupted during jog")
        self.ticket = accepted
        p, q = s["pose"], post["pose"]
        delta = wrap(q["theta"] - p["theta"])
        travel = rotation(-p["theta"]) @ (point(q) - point(p))
        if direction == "F":
            ok = 0.2 < travel[0] < 6 and abs(travel[1]) < 1.5 and abs(delta) < 7
        else:
            ok = (
                1 < (delta if direction == "L" else -delta) < 19
                and np.linalg.norm(travel) < 1.5
            )
        if not ok:
            raise RuntimeError("Stalled or unexpected wheel motion")
        return q


def scan():
    folder = ROOT / time.strftime("%Y%m%d-%H%M%S")
    folder.mkdir(parents=True)
    robot = Robot()
    done = 0.0
    for n in range(76):
        p, visible = robot.look(folder, n)
        print(f"{done:.1f}°   IDs {sorted(visible)}", flush=True)
        if done >= 360:
            return build(folder)
        q = robot.pulse("R")
        done += wrap(p["theta"] - q["theta"])
    raise RuntimeError("Scan motion limit")


def decide(m, target, pose, seen, locked=False):
    """Choose one pulse. A stored point is only a cue to turn and look."""
    xy = point(m["tags"][str(target)])
    expected = rotation(-pose["theta"]) @ (xy - point(pose))
    if target not in seen:
        error = bearing(expected)
        if locked or abs(error) < 9:
            raise RuntimeError("Target missing. Stopped without driving blind.")
        return "L" if error > 0 else "R"
    local = seen[target]
    if math.dist(local, expected) > 18:
        raise RuntimeError("Target disagrees with map. Rescan from a known pose.")
    distance = np.linalg.norm(local)
    error = bearing(local)
    if distance < 19.1:
        raise RuntimeError("Already close. Check clearance before turning.")
    if abs(error) > 4:
        return "L" if error > 0 else "R"
    if distance <= 21.6:
        return "arrived"
    for other, obj in m["tags"].items():
        if int(other) == target:
            continue
        x, y = rotation(-pose["theta"]) @ (point(obj) - point(pose))
        if -3 < x < distance - 10 and abs(y) < 15:
            raise RuntimeError(f"ID {other} is in the path")
    return "F"


def visit(target, move=False):
    folder = Path(json.loads((ROOT / "current.json").read_text())["folder"])
    m = json.loads((folder / "map.json").read_text())
    if (
        not m["complete"]
        or m["dictionary"] != DICTIONARY
        or m["size_cm"] != SIZE
        or set(m["tags"]) != set(map(str, IDS))
        or target not in IDS
    ):
        raise ValueError("Need a complete four-recipient map and ID 0–3")
    robot = Robot()
    if move and not robot.state().get("recipientPID"):
        raise RuntimeError("Restart the updated Relay console before moving.")
    if move and "bricks" in m:
        if not m.get("all_seven") or not m.get("approach_regions"):
            raise RuntimeError("Need a fresh seven-object scan")
        print(robot.approach(target, scan_time=m["time"]))
        time.sleep(.35)
        m["last_pose"] = robot.state()["pose"]
        save(folder / "map.json", m)
        return "arrived"
    prev = m.get("last_pose", m["pose"])
    locked = False
    travel = turns = 0.0
    for n in range(45):
        for attempt in range(4):
            pose, seen = robot.look()
            if target in seen:
                break
            if (
                not locked
                and abs(
                    wrap(
                        bearing(point(m["tags"][str(target)]) - point(pose))
                        - pose["theta"]
                    )
                )
                > 22
            ):
                break
            time.sleep(0.15)
        if (
            math.dist(point(prev), point(pose)) > 1.5
            or abs(wrap(prev["theta"] - pose["theta"])) > 3
        ):
            raise RuntimeError("Robot moved outside this session. Rescan.")
        action = decide(m, target, pose, seen, locked)
        print(
            "ID",
            target,
            "visible",
            sorted(seen),
            "pose",
            pose,
            "local",
            seen.get(target),
            "next",
            action,
            flush=True,
        )
        if move:
            (folder / f"ID{target}-latest.jpg").write_bytes(robot.latest_jpeg)
        if move and target in seen:
            result = robot.approach(target)
            time.sleep(0.35)
            m["last_pose"] = robot.state()["pose"]
            save(folder / "map.json", m)
            print(result)
            return "arrived"
        if not move or action == "arrived":
            return action
        if travel > 90 or turns > 200:
            raise RuntimeError("Motion limit")
        locked = locked or target in seen
        prev = robot.pulse(action)
        turns += abs(wrap(prev["theta"] - pose["theta"]))
        travel += math.dist(point(prev), point(pose))
        m["last_pose"] = prev
        save(folder / "map.json", m)
    raise RuntimeError("Approach limit")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    actions = cli.add_subparsers(dest="action", required=True)
    actions.add_parser("scan", help="Rotate in place once and store all four IDs")
    actions.add_parser(
        "build", help="Reprocess saved images without motion"
    ).add_argument("folder", type=Path)
    for name in ("goto", "preview"):
        actions.add_parser(name).add_argument("id", type=int, choices=sorted(IDS))
    args = cli.parse_args()
    if args.action in ("goto", "preview"):
        visit(args.id, move=args.action == "goto")
    else:
        data = build(args.folder) if args.action == "build" else scan()
        print(json.dumps(data, indent=2))
