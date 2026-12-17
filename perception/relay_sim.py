"""Standalone, pixel-in-the-loop Relay simulation. No hardware backend or live map."""

import argparse
import json
import secrets
import tempfile
import threading
import time
import webbrowser
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

from . import brick_lock, recipient_pid
from . import brick_pid as pid
from . import recipient_nav as nav
from . import scan_bricks as scan

# Clockwise angles from ID 0 and axle distances (cm), rounded from three
# December 16 scans. The controller never receives this ground truth.
LAYOUTS = {
    "23:53": [
        (0, 45.6),
        (38.6, 59.2),
        (72.8, 64.3),
        (100.8, 69.7),
        (133, 61.8),
        (186.4, 51.4),
        (241.9, 39.8),
    ],
    "23:42": [
        (0, 47.2),
        (38.1, 60),
        (73.7, 64.6),
        (101.7, 70.1),
        (133.3, 62.6),
        (185.4, 50.3),
        (243.3, 38.3),
    ],
    "23:36": [
        (0, 51.3),
        (35.3, 67),
        (66.3, 70.7),
        (93.5, 74.7),
        (124.4, 63.4),
        (175.5, 47.1),
        (239.1, 33),
    ],
}
BGR = {"yellow": (20, 210, 253), "cyan": (225, 188, 24), "pink": (136, 22, 186)}
TURN_DPS = 33.0
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


class Stopped(Exception):
    pass


class Lab:
    def __init__(self, layout="23:53", noise=0, speed=1):
        self.layout, self.noise, self.speed = layout, noise, speed
        self.cancel = threading.Event()
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(149)
        self.background = np.full((720, 1280, 3), (166, 177, 177), np.uint8)
        self.background[285:] = np.clip(
            self.rng.normal(151, 13, (435, 1280, 1)) + np.array([-29, 5, 15]), 0, 255
        ).astype(np.uint8)
        cv2.line(self.background, (0, 282), (1279, 282), (90, 96, 98), 9)
        self.reset()

    def reset(self, *, busy=False):
        self.world = {
            key: nav.rotation(-a) @ [r, 0.0]
            for key, (a, r) in zip(scan.ORDER, LAYOUTS[self.layout])
        }
        self.p = {"x": 0.0, "y": 0.0, "theta": 0.0}
        self.rng = np.random.default_rng(149)
        self.seq = 0
        self.t = 0.0
        self.motion = "S"
        self.phase = "idle"
        self.holding = None
        self.data = None
        self.view = {
            "status": "Ready to scan",
            "live": True,
            "ready": False,
            "can_pick": False,
            "busy": busy,
            "target": None,
            "origin": None,
            "progress": 0,
            "tags": {},
            "bricks": {},
            "visible": [],
            "ids": [],
            "pose": self.p.copy(),
            "error": "",
            "layout": self.layout,
            "noise": self.noise,
            "layouts": list(LAYOUTS),
            "holding": None,
        }
        self.render()

    def pose(self):
        if self.cancel.is_set():
            raise Stopped()
        return self.p.copy()

    def command(self, cmd):
        if cmd != "S":
            self.pose()
        self.motion = cmd

    def advance(self, dt):
        self.pose()
        self.t += dt
        if self.motion == "F":
            delta = nav.rotation(self.p["theta"]) @ [dt * 11, 0]
            self.p["x"] += float(delta[0])
            self.p["y"] += float(delta[1])
        elif self.motion in ("L", "R"):
            self.p["theta"] = nav.wrap(
                self.p["theta"] + dt * (TURN_DPS if self.motion == "L" else -TURN_DPS)
            )

    def render(self):
        im = self.background.copy()
        for key, pos in self.world.items():
            if key == self.holding:
                continue
            f, left = pid.local(self.p, pos)
            z = f - 8.0
            if z <= 2 or abs(left) > z * 0.55 + 3:
                continue
            center = 640 - nav.FOCAL * left / z
            if key.isdigit():
                size = round(nav.FOCAL * 4 / z)
                x, y = round(center - size / 2), 340 - size // 2
                if x < 0 or x + size > 1280 or y < 0 or y + size > 720:
                    continue
                pad = size // 5
                cv2.rectangle(
                    im,
                    (x - pad, y - pad),
                    (x + size + pad, y + size + pad),
                    (249, 249, 249),
                    -1,
                )
                tag = cv2.aruco.generateImageMarker(DICT, int(key), size)
                im[y : y + size, x : x + size] = cv2.cvtColor(tag, cv2.COLOR_GRAY2BGR)
                continue
            # Approximate the C270 projection with the measured close-up
            # displacement of the gripper axis and a low carpet horizon.
            width = round(nav.FOCAL * 1.55 / max(3.0, z - 1.55))
            height = round(nav.FOCAL * 2.02 / (z - 0.775))
            center += np.interp(f, [13, 18, 20, 23, 28], [-280, -305, -150, -20, 0])
            center += self.rng.normal(0, self.noise)
            x, y = round(center - width / 2), round(297 + 0.00052 * height**2)
            color = BGR[key]
            cv2.ellipse(
                im,
                (round(center), y + height),
                (width, 9),
                0,
                0,
                360,
                (92, 105, 118),
                -1,
            )
            cv2.rectangle(im, (x, y), (x + width - 1, y + height - 1), color, -1)
            cv2.rectangle(
                im,
                (x + 3, y + 3),
                (x + width - 4, y + height - 4),
                tuple(int(c * 0.78) for c in color),
                2,
            )
            cv2.line(
                im,
                (x + 6, y + 6),
                (x + width - 6, y + 6),
                tuple(min(255, c + 30) for c in color),
                3,
            )
        if self.holding:
            cv2.rectangle(im, (535, 470), (745, 713), BGR[self.holding], -1)
            for x in (497, 745):
                cv2.rectangle(im, (x, 415), (x + 38, 719), (29, 34, 40), -1)
        # Keep distinct frame identities even when stationary.
        self.seq += 1
        raw = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 94])[1].tobytes()
        if self.phase != "scan":
            tags = nav.observe(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
            items = scan.detect(im)
            self.preview(im, tags, items)
        self.view.update(
            pose=self.p.copy(), elapsed=round(self.t, 2), holding=self.holding
        )
        return raw + self.seq.to_bytes(8, "big")

    def preview(self, im, tags, items):
        # These overlays never enter the controller's measurement image.
        for i, tag in tags.items():
            points = np.int32(tag["corners"])
            cv2.polylines(im, [points], True, (90, 246, 130), 3)
            cv2.putText(
                im, f"ID {i}", tuple(points[0] - [0, 8]), 0, 0.72, (90, 246, 130), 2
            )
        scan.draw(im, items)
        self.view.update(ids=list(tags), visible=[o["color"] for o in items])
        if self.phase in ("pivot", "approach"):
            cv2.line(im, (640, 0), (640, 720), (225, 222, 204), 1)
        self.jpeg = cv2.imencode(".jpg", cv2.resize(im, (800, 450)))[1].tobytes()

    def frame(self):
        self.advance(1 / 15 if self.phase == "pivot" else 0.002)
        raw = self.render()
        if self.speed:
            time.sleep(0.03 / self.speed)
        return raw

    def report(self, text):
        self.view["status"] = text

    def sweep(self):
        self.phase = "scan"
        self.view.update(
            progress=0, origin=self.pose(), tags={}, bricks={}, target=None
        )
        sweep, lap = scan.SweepMap(self.pose()), scan.StartTagReturn()
        self.command("R")
        for step in range(156):
            self.pose()
            raw = self.render()
            im = cv2.imdecode(np.frombuffer(raw, np.uint8), 1)
            tags = nav.observe(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
            items = scan.detect(im)
            self.preview(im, tags, items)
            done = lap.observe(self.seq, self.p, tags, sweep)
            if not done:
                sweep.observe(self.p, tags, items)
            self.view.update(
                tags=deepcopy(sweep.tags),
                bricks=deepcopy(sweep.bricks),
                ids=list(tags),
                visible=[o["color"] for o in items],
                progress=min(359, step * 2.5),
            )
            self.report(
                "Looking for ID 0 after pink" if lap.armed else "Scanning clockwise"
            )
            if done:
                break
            self.advance(2.5 / TURN_DPS)
            if self.speed:
                time.sleep(0.045 / self.speed)
        self.command("S")
        if not lap.closed or len(sweep.tags) + len(sweep.bricks) != 7:
            raise RuntimeError("Incomplete scan")
        lap.align(sweep, self.pose())
        self.data = {
            "tags": sweep.tags,
            "bricks": sweep.bricks,
            "origin": sweep.origin,
            "all_seven": True,
        }
        self.view.update(**self.data, progress=360, ready=True, can_pick=True)
        self.report("Pink → ID 0 • 7 objects ready")

    def pickup(self, color):
        self.phase = "pivot"
        self.view.update(target=color, ids=[], visible=[])
        data = brick_lock.acquire(
            self.data,
            color,
            self,
            self.pose,
            self.command,
            lambda: self.advance(0.12),
            self.report,
        )
        self.view.update(**deepcopy(data), visible=[color])
        self.phase = "approach"
        with tempfile.TemporaryDirectory() as folder:
            confirm = pid.approach(
                color,
                data,
                self,
                self.pose,
                self.command,
                self.report,
                Path(folder),
                lambda: self.t,
                self.advance,
            )
            confirm()
        self.pose()
        self.command("S")
        # Independent kinematic scoring, not contact or force simulation.
        forward, left = pid.local(self.p, self.world[color])
        self.view.update(
            depth_cm=round(float(forward), 2), side_cm=round(float(left), 2)
        )
        if abs(forward - 13.15) > 0.65 or abs(left) > 0.45:
            raise RuntimeError("Simulated miss • brick outside jaws")
        self.report("Closing and lifting " + color)
        if self.speed:
            time.sleep(0.6 / self.speed)
        self.pose()
        self.holding = color
        self.render()
        self.report(f"Holding {color} • stopped")

    def run(self, action):
        try:
            self.view.update(busy=True, ready=False, can_pick=False)
            if action == "scan":
                self.reset(busy=True)
                self.sweep()
            elif not self.data or self.view["target"] is not None:
                raise RuntimeError("Scan before choosing a target")
            elif action in BGR:
                self.pickup(action)
            elif action in scan.ORDER[:4]:
                self.phase = "tag"
                self.view.update(target=int(action), visible=[], ids=[])
                self.report("Approaching ID " + action)
                recipient_pid.track(
                    int(action),
                    self.data,
                    self,
                    self.pose,
                    self.command,
                    lambda: self.t,
                    self.advance,
                )
                self.report("Facing ID " + action + " • stopped")
            else:
                raise ValueError("Unknown action")
        except Stopped:
            self.report("Stopped")
        except Exception as exc:
            self.report(str(exc))
            raise
        finally:
            self.motion = "S"
            self.phase = "idle"
            self.view.update(busy=False, pose=self.p.copy())

    def submit(self, action):
        if action == "stop":
            self.cancel.set()
            return True
        if not self.lock.acquire(blocking=False):
            return False
        started = False
        try:
            if action == "clear" or action.startswith("setup/"):
                if action != "clear":
                    if action.count("/") != 2:
                        return False
                    _, layout, noise = action.split("/")
                    if layout not in LAYOUTS or noise not in ("0", "3", "5"):
                        return False
                    self.layout, self.noise = layout, int(noise)
                self.cancel.clear()
                self.reset()
                return True
            if action != "scan" and (
                action not in scan.ORDER or not self.view["ready"]
            ):
                return False
            self.cancel.clear()
            self.view["busy"] = True
            worker = threading.Thread(target=self._worker, args=(action,), daemon=True)
            worker.start()
            started = True
            return True
        finally:
            if not started:
                self.lock.release()

    def _worker(self, action):
        try:
            self.run(action)
        finally:
            self.lock.release()


def server(lab, port):
    token = secrets.token_urlsafe()
    page = (
        Path(__file__)
        .with_name("recipient_live.html")
        .read_text()
        .replace("LIVE_TOKEN", token)
        .replace('<html lang="en">', '<html lang="en" data-simulation>')
        .replace("Physical robot", "Offline simulation")
        .replace("Real motion", "Simulation")
        .replace("Stop robot", "Stop")
        .replace("Clear map", "Reset lab")
        .replace("Live camera", "Simulated camera")
        .replace("Logitech C270", "Virtual C270")
        .replace("Relay • Tag & brick navigator", "Relay • Offline lab")
        .replace("four real ArUco", "four simulated ArUco")
        .encode()
    )

    class Handler(BaseHTTPRequestHandler):
        def reply(self, body=b"", mime="text/plain", status=200):
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self.reply(page, "text/html; charset=utf-8")
            self.reply(status=404)

        def do_POST(self):
            if (
                self.headers.get("X-Relay") != token
                or self.headers.get("Origin") != origin
            ):
                return self.reply(status=403)
            if self.path == "/state":
                return self.reply(
                    json.dumps(lab.view, default=lambda x: x.item()).encode(),
                    "application/json",
                )
            if self.path == "/frame":
                return self.reply(lab.jpeg, "image/jpeg")
            if not lab.submit(self.path[1:]):
                return self.reply(status=409)
            self.reply(status=204)

        def log_message(self, *args):
            pass

    http = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    origin = f"http://127.0.0.1:{http.server_port}"
    return http


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=LAYOUTS, default="23:53")
    parser.add_argument("--noise", type=int, choices=(0, 3, 5), default=0)
    parser.add_argument("--port", type=int, default=8792)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument(
        "--check", action="store_true", help="Run each pickup offline and exit"
    )
    opts = parser.parse_args()
    lab = Lab(opts.layout, opts.noise, speed=0 if opts.check else 1)
    if opts.check:
        for color in BGR:
            lab.run("scan")
            lab.run(color)
            print(
                lab.view["status"],
                "depth",
                lab.view["depth_cm"],
                "cm, lateral",
                lab.view["side_cm"],
                "cm",
                flush=True,
            )
        return
    with server(lab, opts.port) as http:
        url = f"http://127.0.0.1:{http.server_port}/"
        print("Relay offline simulation", url, flush=True)
        if not opts.no_browser:
            webbrowser.open(url)
        try:
            http.serve_forever()
        except KeyboardInterrupt:
            lab.cancel.set()


if __name__ == "__main__":
    main()
