"""Local real robot dashboard. Run with python -m perception.recipient_live."""

import json, time, secrets, threading, math, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import Request, urlopen
from urllib.error import HTTPError
from pathlib import Path
import cv2
import numpy as np
from . import recipient_nav as n, scan_bricks as bricks, brick_pid

from .scan_yaw import ScanYaw


host = "127.0.0.1:8791"
key = secrets.token_urlsafe()
page = (
    Path(__file__).with_suffix(".html").read_text().replace("LIVE_TOKEN", key).encode()
)
lock = threading.Lock()
cancel = threading.Event()
view = dict(
    status="Ready to scan",
    can_pick=False,
    tags={},
    bricks={},
    visible=[],
    busy=False,
    ready=False,
    progress=0,
    ids=[],
    target=None,
)
jpeg = None
watched = fresh = 0
sample = None
folder = None
restart = []
clock = time.monotonic


def console_post(path, body, timeout):
    headers = {"X-Console": console, "Content-Type": "application/json"}
    req = Request(
        "http://127.0.0.1:8773" + path,
        json.dumps(body).encode(),
        headers,
    )
    try:
        with urlopen(req, timeout=timeout) as res:
            return json.load(res)["message"]
    except HTTPError as e:
        text = e.read().decode()[:500]
        try:
            text = json.loads(text)["error"]
        except (ValueError, KeyError, TypeError):
            pass
        raise RuntimeError(text[:180]) from None


def command(action, **kw):
    return console_post("/control", dict(action=action, **kw), 210)


def capture():
    global sample, jpeg, fresh
    overlay = None
    while True:
        if clock() - watched > 2 and not view["busy"]:
            time.sleep(0.15)
            continue
        try:
            raw = robot.frame()
            stamp = clock()
            state = json.load(n.fetch(8773, "/state"))
            if (
                state["mode"] != "tcp"
                or state["age"] > 0.42
                or state["d"]["link"] != "connected"
            ):
                raise RuntimeError("Stale robot link")
            im = cv2.imdecode(np.frombuffer(raw, np.uint8), 1)
            ids = n.observe(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
            items = bricks.detect(im)
            view.update(pose=state["pose"], ids=list(ids), error="")
            sample = (robot.seq, state["pose"], ids, raw, items, stamp)
            fresh = stamp
            target = view["target"] if view["busy"] else view.get("retry_color")
            if target in bricks.COLORS:
                if overlay is None or overlay.color != target:
                    overlay = brick_pid.Vision(target)
                try:
                    m = overlay.measure(im)
                except RuntimeError:
                    m = None
                axis = 640
                cv2.line(im, (640, 0), (640, 720), (170, 170, 170), 1)
                if m and m["close"]:
                    face = overlay.face
                    cx = int(round(face["center_px"]))
                    y = int(min(715, face["floor_px"]))
                    axis = int(round(cx - m["side"] * m["width"] / brick_pid.W))
                    cv2.circle(im, (cx, y), 10, (90, 255, 100), 3)
                    cv2.putText(
                        im,
                        f"Offset {m['side'] * 10:+.1f} mm   Advance {m['distance'] * 10:+.1f} mm",
                        (22, 680),
                        0,
                        1,
                        (100, 255, 130),
                        2,
                    )
                cv2.line(im, (axis, 0), (axis, 720), (255, 240, 50), 2)
            else:
                overlay = None
            if overlay:
                best = bricks.select_target(items, target, overlay.tracked_box)
                # A close face is taller than the scan detector's 160 px limit.
                if m and overlay.tracked_box is not None:
                    best = dict(color=target, box=overlay.tracked_box, edge="center", line=None)
                shown = [best] if best else []
            else:
                shown = bricks.confirmed_items(state["pose"], items, view["bricks"])
            bricks.draw(im, shown)
            view["visible"] = [b["color"] for b in shown]
            for i, hit in ids.items():
                pts = np.int32(hit["corners"])
                cv2.polylines(im, [pts], True, (70, 255, 170), 3)
                cv2.putText(
                    im, f"ID {i}", tuple(pts[0] + [0, -8]), 0, 0.82, (70, 255, 170), 2
                )
            jpeg = cv2.imencode(".jpg", cv2.resize(im, (800, 450)))[1].tobytes()
        except Exception as e:
            view.update(error=str(e))
            time.sleep(0.12)


def guard(*, scanning=False):
    if cancel.is_set():
        raise RuntimeError("Stop requested")
    now = clock()
    # The bounded scan runs on the server, even if the browser throttles polling.
    if not scanning and now - watched > 1.4:
        raise RuntimeError("Stopped • dashboard disconnected")
    if now - fresh > (1.0 if scanning else 0.48):
        detail = view.get("error") or "No fresh camera frame"
        raise RuntimeError(f"Stopped • {detail}")


def turn(direction, degrees, ticket, observe=None):
    from concurrent.futures import ThreadPoolExecutor

    guard(scanning=observe is not None)
    headers = {"X-Console": console}
    n.fetch(8773, "/state", headers).close()
    with ThreadPoolExecutor(1) as pool:
        task = pool.submit(
            command,
            "camera_turn",
            direction=direction,
            degrees=degrees,
            version=ticket,
            scan=observe is not None,
        )
        try:
            while not task.done():
                guard(scanning=observe is not None)
                n.fetch(8773, "/state", headers).close()
                if observe:
                    observe()
                time.sleep(0.02)
            task.result()
        except Exception:
            command("stop")
            raise
    time.sleep(0.35)
    guard(scanning=observe is not None)


def saved_bricks(path):
    saved = path / "bricks.jsonl"
    by_frame = {}
    if saved.exists():
        for row in saved.read_text().splitlines():
            num, _, items = json.loads(row)
            by_frame[num] = items
    return by_frame


def close_sweep(path, sweep, lap, pose, camera_deg, barrier):
    """Recover an in-place sweep when wheel yaw failed along with wheel XY.

    A fixed field obstacle cannot be moved into a camera-relative frame.
    Normal scans retain measured translation. For a drifted pivot, reproject
    the actual observations, retaining their individual corrected yaw, then
    orient them with the independent, stopped ID 0 return.
    """
    drift = float(np.linalg.norm(n.point(sweep.origin) - n.point(pose)))
    if not lap.closed:
        raise RuntimeError("ID 0 has not returned")
    if drift < 5 or barrier or camera_deg < 5:
        return sweep, lap.align(sweep, pose)

    rows = list(map(json.loads, (path / "frames.jsonl").read_text().splitlines()))
    # Require repeatable ID 0 observations at rest, independent of the
    # moving frames used to signal the end of the lap.
    settled = [
        (num, n.project(pose, ids["0"]["local"]))
        for num, p, ids, _ in rows[-5:]
        if "0" in ids and p == pose and num >= lap.hits[0][0]
    ]
    if len({num for num, _ in settled}) < 3:
        raise RuntimeError("Need a steady return view of ID 0 • rescan")
    end = np.median([q for _, q in settled], axis=0)
    if any(math.dist(q, end) > 2 for _, q in settled):
        raise RuntimeError("Unstable ID 0 position at stop • rescan")

    items = saved_bricks(path)

    def pivot_at(total):
        return dict(pose, theta=n.wrap(pose["theta"] + rows[-1][3] - total))

    fixed = bricks.SweepMap(pivot_at(rows[0][3]))
    for num, _, ids, total in rows:
        if num >= lap.hits[0][0]:
            break
        if ids or num in items:
            fixed.observe(pivot_at(total), ids, items.get(num, []))
    if len(fixed.tags) != 4 or len(fixed.bricks) != 3:
        raise RuntimeError("Could not confirm all seven during pivot • rescan")
    start_range = math.dist(n.point(fixed.tags["0"]), n.point(pose))
    end_range = math.dist(end, n.point(pose))
    if abs(start_range - end_range) > 8:
        raise RuntimeError("ID 0 range changed during pivot • rescan")
    closure = lap.align(fixed, pose, settled=settled)
    closure.update(method="camera_pivot", wheel_drift_cm=round(drift, 2),
                   start_range_cm=round(start_range, 2), end_range_cm=round(end_range, 2))
    return fixed, closure


def restore_sweep(path, rows):
    """Replay observations and lost-wheel corrections without moving the base."""
    by_frame = saved_bricks(path)
    prev, prev_total = rows[0][1], 0
    sweep = bricks.SweepMap(prev)
    lap = bricks.StartTagReturn()
    for num, pose, ids, total in rows:
        delta = total - prev_total - n.wrap(prev["theta"] - pose["theta"])
        if abs(delta) > 0.001:
            sweep.rotate_history(pose, delta)
        prev, prev_total = pose, total
        if lap.observe(num, pose, ids, sweep):
            raise RuntimeError("ID 0 already returned • start a fresh scan")
        sweep.observe(pose, ids, by_frame.get(num, []))
    return sweep, lap


def scan():
    global folder
    s = robot.state()
    if not s.get("scanUntilID0"):
        raise RuntimeError("Restart Relay for ID 0 scanning")
    origin = s["pose"]
    resume = restart.pop() if restart else None
    view["resuming"] = False
    if resume:
        rows = [
            json.loads(line)
            for line in (resume / "frames.jsonl").read_text().splitlines()
        ]
        prev = rows[-1][1]
        if (
            math.dist(n.point(prev), n.point(origin)) > 1
            or abs(n.wrap(prev["theta"] - origin["theta"])) > 4
        ):
            raise RuntimeError("Pose changed • start a fresh scan")
        origin = rows[0][1]
    view.update(
        can_pick=False,
        status="Scanning", retry_color=None,
        visible=[],
        ready=False,
        tags={},
        bricks={},
        origin=origin,
        progress=0,
        target=None,
    )
    folder = resume or n.ROOT / (time.strftime("%Y%m%d-%H%M%S") + f"-{time.time_ns() % 1_000_000_000:09d}")
    if not resume:
        folder.mkdir(parents=True)
    (n.ROOT / "current.json").unlink(missing_ok=True)
    yaw = ScanYaw(n.FOCAL)
    seq = total = encoder = 0
    previous = origin
    if resume:
        sweep, lap = restore_sweep(resume, rows)
        previous, total = rows[-1][1], rows[-1][3]
        encoder = sum(n.wrap(a[1]["theta"] - b[1]["theta"]) for a, b in zip(rows, rows[1:]))
        yaw.offset = total - encoder
        if sample[0] <= rows[-1][0]:
            raise RuntimeError("Camera session changed • start a fresh scan")
    else:
        sweep = bricks.SweepMap(origin)
        lap = bricks.StartTagReturn()

    def collect(turning=False):
        nonlocal previous, seq, total, encoder
        num, p, ids, raw, items, stamp = sample
        if seq == num:
            return
        seq = num
        encoder += n.wrap(previous["theta"] - p["theta"])
        previous = p
        # Decode the return before optical flow so the wheels stop promptly.
        returned = lap.observe(num, p, ids, sweep)
        if returned and turning:
            console_post("/scan-feedback", dict(key=s["version"], seq=num, event="id0_return"), 0.35)
            view["status"] = "ID 0 returned • stopping"
        if turning and not lap.closed:
            before = yaw.offset
            offset = yaw.update(num, stamp, raw, ids, encoder)
            if offset > before:
                console_post("/scan-feedback", dict(key=s["version"], seq=num, event="motion"), 0.35)
                sweep.rotate_history(p, offset - before)
        total = encoder + yaw.offset
        # Keep the return observations independent of the starting landmark.
        if not lap.closed:
            sweep.observe(p, {k:v for k,v in ids.items() if not lap.armed or str(k) != "0"}, items)
            if len(sweep.bricks) == 3:
                view["status"] = "Pink mapped • waiting for ID 0"
        view.update(progress=360 if lap.closed else min(359, max(0, round(total, 1))),
                    origin=sweep.origin, tags=sweep.tags, bricks=sweep.bricks)
        if items:
            with (folder / "bricks.jsonl").open("a") as f:
                print(json.dumps([num, p, items]), file=f)
        if ids or items:
            (folder / f"{num}.jpg").write_bytes(raw)
        with (folder / "frames.jsonl").open("a") as f:
            print(json.dumps([num, p, ids, total]), file=f)

    for _ in range(6):
        guard(scanning=True)
        collect()
        time.sleep(0.06)
    if "0" not in view["tags"]:
        raise RuntimeError("Face ID 0 before scanning")
    if not lap.closed:
        turn("R", min(360, max(2, 360 - total)) if resume else 360,
             s["version"], lambda: collect(True))
    if not lap.closed:
        raise RuntimeError("No confirmed return to ID 0")
    for _ in range(5):
        guard(scanning=True)
        collect()
        time.sleep(0.07)
    sweep, closure = close_sweep(folder, sweep, lap, previous, yaw.offset, s["barrier"])
    origin = sweep.origin
    view.update(tags=sweep.tags, bricks=sweep.bricks, origin=origin, progress=360)
    data = dict(
        id0_return=closure,
        encoder_deg=round(encoder, 1),
        camera_correction_deg=round(yaw.offset, 2),
        origin=origin,
        pose=previous,
        tags=view["tags"],
        size_cm=n.SIZE,
        dictionary=n.DICTIONARY,
        estimated=True,
        clockwise_deg=round(total, 1),
        time=time.time(),
        complete=lap.closed and len(view["tags"]) == 4,
    )
    if data["complete"]:
        points = [n.point(data["tags"][str(i)]) for i in range(4)]
        chord = points[3] - points[0]
        along = [float((q - points[0]) @ chord) for q in points]
        data["complete"] = all(b > a for a, b in zip(along, along[1:]))
    data["bricks"] = view["bricks"]
    data["order"] = list(bricks.ORDER)
    data["order_ok"] = bricks.validate(data["tags"], data["bricks"], origin)
    data["all_seven"] = (
        data["complete"] and data["order_ok"] and len(data["bricks"]) == 3
    )
    n.save(folder / "map.json", data)
    print(folder, data, flush=True)
    if not data["complete"]:
        raise RuntimeError("Incomplete scan • check missing tags and rescan")
    if not data["all_seven"]:
        missing = [c for c in bricks.COLORS if c not in data["bricks"]]
        raise RuntimeError("Rescan • missing " + ", ".join(missing) if missing else "Rescan • check order")
    n.save(n.ROOT / "current.json", dict(folder=str(folder)))
    view.update(status="Pink → ID 0 • 7 objects ready", ready=True, can_pick=True)


def recover_pivot(camera, color):
    """Re-enable only the requested pick at the stopped scan pivot."""
    from . import brick_lock

    root = Path(json.loads((n.ROOT / "current.json").read_text())["folder"])
    data = json.loads((root / "map.json").read_text())
    if not data.get("all_seven") or data.get("pickup_attempted"):
        raise RuntimeError("No complete pre-pick scan")
    if data.get("retry_color") not in (None, color):
        raise RuntimeError("Different retry target")
    for _ in range(4):
        raw = camera.frame()
        seen = bricks.detect(cv2.imdecode(np.frombuffer(raw, np.uint8), 1))
        hit = bricks.select_target(seen, color)
        if hit:
            break
    else:
        raise RuntimeError(f"{color} is out of view")
    pose = camera.state()["pose"]
    if math.dist(n.point(data["origin"]), n.point(pose)) >= 6:
        raise RuntimeError("Away from the scan pivot")
    updated = brick_lock.lock_target(data, color, pose, hit)
    updated["retry_color"] = color
    saved = root / f"recovered-{time.time_ns()}"
    n.save(saved / "map.json", updated)
    n.save(n.ROOT / "current.json", dict(folder=str(saved)))
    view.update(status=f"{color.title()} in view • Pick {color}", origin=updated["origin"],
                tags=updated["tags"], bricks=updated["bricks"], progress=360,
                ready=True, can_pick=True, retry_color=color)
    return saved


def recover_approach(camera, color):
    """Allow a user-triggered retry at the same stopped, ungripped target."""
    root = Path(json.loads((n.ROOT / "current.json").read_text())["folder"])
    data = json.loads((root / "map.json").read_text())
    if not data.get("all_seven") or data.get("pickup_attempted"):
        raise RuntimeError("Need a completed scan before pickup")
    rows = [json.loads(row) for row in (root / "pickup.jsonl").read_text().splitlines()]
    # Keep the stopped pose and requested color. Re-estimate range from
    # live images, since a bad range estimate may have caused the stop.
    samples = [row for row in rows if "measurement" in row]
    if not samples or samples[-1].get("color") != color:
        raise RuntimeError("No recent target to resume")
    stopped = samples[-1]["pose"]
    pose = camera.state()["pose"]
    if (math.dist(n.point(pose), n.point(stopped)) > 4
            or abs(n.wrap(pose["theta"]-stopped["theta"])) > 5):
        raise RuntimeError("Robot moved after approach")
    tracker = brick_pid.Vision(color)
    fixes = []
    offsets = []
    for _ in range(6):
        try:
            m = tracker.sample(camera)
        except brick_pid.LostFace:
            continue
        if m and m.get("center_only"):
            offsets.append(m["offset_px"])
        if m and (m.get("cruising") or (m["close"] and m["alone"])):
            fixes.append([m.get("grip", brick_pid.GRIP)+m["distance"], -m["side"]])
    current = camera.state()["pose"]
    if (math.dist(n.point(current), n.point(pose)) > 1
            or abs(n.wrap(current["theta"]-pose["theta"])) > 3):
        raise RuntimeError("Robot moved after approach")
    if len(fixes) >= 3:
        x, y = n.project(pose, np.median(fixes, axis=0))
        data["bricks"][color].update(x=float(x), y=float(y))
    elif len(offsets) < 3:
        raise RuntimeError("No stable view of the stopped target")
    # A bearing alone can resume centering, but cannot set pickup depth.
    data.update(last_pose=pose, retry_color=color)
    saved = root / f"retry-{time.time_ns()}"
    n.save(saved / "map.json", data)
    n.save(n.ROOT / "current.json", dict(folder=str(saved)))
    view.update(status=f"Ready to resume • Pick {color}", origin=data["origin"],
                tags=data["tags"], bricks=data["bricks"], progress=360,
                ready=True, can_pick=True, retry_color=color)
    return saved


def navigate(action):
    """One command owns camera-guided motion. Keep Stop responsive."""
    from concurrent.futures import ThreadPoolExecutor

    if Path(json.loads((n.ROOT / "current.json").read_text())["folder"]) != folder:
        raise RuntimeError("Map changed • rescan")
    data = json.loads((folder / "map.json").read_text())
    if not data.get("all_seven") or action not in {**data["bricks"], **data["tags"]}:
        raise RuntimeError("Scan all seven objects first")
    r = n.Robot()
    pick = action in bricks.COLORS
    view.update(status="OpenCV + PID", target=action if pick else int(action))
    headers = {"X-Console": console}
    guard()
    if not json.load(n.fetch(8773, "/state", headers)).get("visualPID"):
        raise RuntimeError("Restart the Relay console for visual PID")
    with ThreadPoolExecutor(1) as pool:
        task = pool.submit(command, "mapped_pick" if pick else "recipient",
                           version=r.ticket, scan_time=data["time"],
                           **({"color": action} if pick else {"id": int(action)}))
        try:
            while not task.done():
                guard()
                state = json.load(n.fetch(8773, "/state", headers))
                if state.get("manualArm") in ("mapped pickup", "recipient"):
                    view["status"] = state.get("brickStatus") or "OpenCV + PID"
                    if state.get("scanLandmarks"):
                        view.update(state["scanLandmarks"])
                time.sleep(.09)
            message = task.result()
        except Exception:
            if not task.done():
                command("stop")
            raise
    if pick:
        view.update(status=message, ready=False, can_pick=False)
    else:
        time.sleep(.35)
        guard()
        data["last_pose"] = r.state()["pose"]
        n.save(folder / "map.json", data)
        view.update(status=f"Facing ID {action} • stopped")


def run(action):
    try:
        guard(scanning=action == "scan")
        if action == "scan":
            scan()
        else:
            navigate(action)
    except Exception as e:
        print(repr(e), flush=True)
        view.update(status=str(e), ready=False, can_pick=False)
    finally:
        view.update(busy=False)
        lock.release()


def clear_map():
    """Forget the active scan without deleting its evidence or issuing commands."""
    global folder
    if not lock.acquire(False):
        return False
    try:
        cancel.set()
        (n.ROOT / "current.json").unlink(missing_ok=True)
        restart.clear()
        folder = None
        view.update(status="Ready to scan", retry_color=None, resuming=False, tags={}, bricks={}, visible=[], target=None,
                    origin=None, progress=0, ready=False, can_pick=False, busy=False)
        return True
    finally:
        lock.release()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def reply(self, data, mime="application/json"):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.headers.get("Host") != host:
            return self.send_error(403)
        if self.path == "/":
            return self.reply(page, "text/html; charset=utf-8")
        self.send_error(404)

    def do_POST(self):
        global watched
        if (
            self.headers.get("Host") != host
            or self.headers.get("X-Relay") != key
            or self.headers.get("Origin") != "http://" + host
        ):
            return self.send_error(403)
        action = self.path[1:]
        if action == "state":
            watched = clock()
            return self.reply(
                json.dumps(dict(view, live=clock() - fresh < 0.48)).encode()
            )
        if action == "frame" and jpeg:
            return self.reply(jpeg, "image/jpeg")
        if action == "clear":
            if not clear_map():
                return self.send_error(409)
        elif action == "stop":
            cancel.set()
            command("stop")
            view.update(status="Stop requested", ready=False)
        elif action == "scan" or (
            view["ready"] and view.get("retry_color") in (None, action)
            and (
                action in ["0", "1", "2", "3"]
                or (view["can_pick"] and action in bricks.COLORS)
            )
        ):
            if not lock.acquire(False):
                return self.send_error(409)
            if action != "scan" and not view["ready"]:
                lock.release()
                return self.send_error(409)
            cancel.clear()
            view.update(busy=True)
            threading.Thread(target=run, args=(action,), daemon=True).start()
        else:
            return self.send_error(409)
        self.reply(b"{}")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--resume", type=Path, help="Continue an interrupted sweep at its stopped pose"
    )
    parser.add_argument("--recover-approach", choices=bricks.COLORS,
                        help="Check the last stopped brick with the camera before enabling a retry")
    parser.add_argument("--recover-pivot", choices=bricks.COLORS,
                        help="Restore a visible target after an interrupted turn without driving")
    parser.add_argument("--show-last", action="store_true", help="Display the saved map without enabling motion")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument(
        "--scan",
        action="store_true",
        help="Start one physical sweep when the live page connects",
    )
    args = parser.parse_args()
    restart = [args.resume] if args.resume else []
    if args.resume:
        rows = list(map(json.loads, (args.resume / "frames.jsonl").read_text().splitlines()))
        prior, _ = restore_sweep(args.resume, rows)
        view.update(status="Paused • waiting for ID 0", resuming=True,
                    tags=prior.tags, bricks=prior.bricks, origin=prior.origin,
                    progress=round(rows[-1][3], 1))
    if args.show_last and (n.ROOT / "current.json").exists():
        saved = Path(json.loads((n.ROOT / "current.json").read_text())["folder"])
        previous = json.loads((saved / "map.json").read_text())
        view.update(status="Previous scan", origin=previous["origin"], tags=previous["tags"],
                    bricks=previous.get("bricks", {}), progress=360 if previous.get("id0_return") else previous["clockwise_deg"])
    robot = n.Robot()
    console = robot.key
    if args.recover_approach:
        if args.resume or args.scan or args.show_last or args.recover_pivot:
            parser.error("Approach recovery runs alone")
        try:
            folder = recover_approach(robot, args.recover_approach)
        except (OSError, RuntimeError, ValueError) as exc:
            view.update(status=f"Face ID 0 and rescan • {exc}")
    elif args.recover_pivot:
        if args.resume or args.scan or args.show_last:
            parser.error("Pivot recovery runs alone")
        try:
            folder = recover_pivot(robot, args.recover_pivot)
        except (OSError, RuntimeError, ValueError) as exc:
            view.update(status=f"Face ID 0 and rescan • {exc}")
    server = ThreadingHTTPServer(("127.0.0.1", 8791), Handler)
    threading.Thread(target=capture, daemon=True).start()
    if args.scan:

        def startup():
            deadline = clock() + 12
            while clock() < deadline and not cancel.is_set():
                if watched and clock() - fresh < 0.25 and lock.acquire(False):
                    view.update(busy=True)
                    run("scan")
                    break
                time.sleep(0.1)

        threading.Thread(target=startup, daemon=True).start()
    if not args.no_browser:
        webbrowser.open("http://" + host)
    server.serve_forever()
