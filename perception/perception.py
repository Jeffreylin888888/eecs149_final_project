#!/usr/bin/env python3
"""perception.py - colored LEGO bricks and tagged minifigures for the EECS 149 robot.

Runs on the Raspberry Pi with the HQ Camera (Picamera2), on a laptop webcam, or on saved photos.

  python3 perception.py check              camera test: frame rate, brightness, sharpness; saves check.jpg
  python3 perception.py teach red          hold ONE red brick in the center box; the robot learns "red"
  python3 perception.py colors             list the learned colors (--forget NAME, --reset)
  python3 perception.py run --want red     live: every brick + color, minifigure and landmark tags, the red target
  python3 perception.py calibrate          checkerboard photos -> calib.json (accurate distances)

Live view: a window if a screen is attached, otherwise open http://<pi-address>:8000 in a browser.
Results: one JSON line per frame with --json (for the robot code), or a short summary every second.
Learned colors live in colors.json, minifigure and landmark tags in figures.json, calibration in calib.json
(all next to this file unless --data DIR is given).
"""
import argparse
import json
import math
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
# HQ Camera (IMX477, 4056 px x 1.55 um = 6.287 mm wide) with the 6 mm lens: 2*atan(6.287/2/6) = 55.3 deg.
HQ_6MM_HFOV_DEG = 55.3
CAMERA_HFOV_DEG = {'imx477': HQ_6MM_HFOV_DEG, 'imx219': 62.2, 'imx708': 66.0}


# ----------------------------------------------------------------------------------------- camera
class Camera:
    """BGR frames from the Pi camera, a webcam, one image file or a folder of images."""

    def __init__(self, source='auto', width=640, height=480, lock_exposure=True):
        self.kind, self.model, self.hfov, self.files = None, '', 65.0, []
        self.picam = self.cap = None
        self.index = 0
        if source not in ('auto', 'pi', 'webcam') and not source.isdigit():
            if os.path.isdir(source):
                self.files = sorted(os.path.join(source, f) for f in os.listdir(source)
                                    if f.lower().endswith(('.jpg', '.jpeg', '.png', '.bmp')))
            elif os.path.exists(source):
                self.files = [source]
            if not self.files:
                sys.exit(f'No images found at {source}')
            self.kind, self.model = 'image', os.path.basename(source.rstrip('/'))
            return
        if source in ('auto', 'pi'):
            cams, err = [], ''
            try:
                from picamera2 import Picamera2
                cams = Picamera2.global_camera_info()
            except Exception as e:  # not a Pi, or picamera2 missing
                err = str(e)
            if cams:
                self._open_pi(Picamera2, cams, width, height, lock_exposure)
                return
            if source == 'pi':
                sys.exit('No Pi camera found ' + (f'({err}). ' if err else '. ') +
                         'Check the ribbon (silver contacts toward the HDMI port on a Pi 3B+) and run: '
                         'rpicam-hello --list-cameras')
        idx = int(source) if source.isdigit() else 0
        self.cap = cv2.VideoCapture(idx)
        if not self.cap.isOpened():
            sys.exit(f'Cannot open webcam {idx}')
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.kind, self.model = 'webcam', f'webcam {idx}'

    def _open_pi(self, Picamera2, cams, width, height, lock_exposure):
        self.picam = Picamera2()
        self.model = str(cams[0].get('Model', 'unknown'))
        main = {'size': (width, height), 'format': 'RGB888'}  # RGB888 = [B, G, R] bytes, what OpenCV wants
        full = None
        try:  # use a binned full-sensor mode so the view is not cropped (IMX477: 2028x1520)
            modes = self.picam.sensor_modes
            area = lambda m: m['crop_limits'][2] * m['crop_limits'][3]
            biggest = max(area(m) for m in modes)
            ok = [m for m in modes if area(m) == biggest and m['size'][0] >= width and m['size'][1] >= height]
            if ok:
                full = tuple(min(ok, key=lambda m: m['size'][0] * m['size'][1])['size'])
        except Exception:
            pass
        cfg = None
        if full:
            try:
                cfg = self.picam.create_video_configuration(main=main, sensor={'output_size': full})
            except TypeError:  # older picamera2
                cfg = self.picam.create_video_configuration(main=main, raw={'size': full})
        self.picam.configure(cfg or self.picam.create_video_configuration(main=main))
        self.picam.start()
        self.hfov = CAMERA_HFOV_DEG.get(self.model, 60.0)
        self.kind = 'pi'
        time.sleep(1.5)  # let exposure and white balance settle
        if lock_exposure:  # fixed exposure + color balance -> brick colors stay put
            md = self.picam.capture_metadata()
            ctl = {'AeEnable': False, 'AwbEnable': False}
            for k in ('ExposureTime', 'AnalogueGain', 'ColourGains'):
                if k in md:
                    ctl[k] = md[k]
            self.picam.set_controls(ctl)
            time.sleep(0.3)

    def read(self):
        if self.kind == 'image':
            if self.index >= len(self.files):
                return None
            img = cv2.imread(self.files[self.index])
            self.index += 1
            if img is None:
                sys.exit(f'Cannot read {self.files[self.index - 1]}')
            return img
        if self.kind == 'pi':
            return self.picam.capture_array('main')
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        if self.picam is not None:
            self.picam.stop()
        if self.cap is not None:
            self.cap.release()


def load_intrinsics(path, w, h, hfov):
    """Camera matrix: from calib.json if present, else estimated from the lens field of view."""
    if path and os.path.exists(path):
        c = json.load(open(path))
        K = np.array(c['camera_matrix'], float)
        dist = np.array(c['dist_coeffs'], float).ravel()
        cw, ch = c['image_size']
        if (cw, ch) != (w, h):
            sx, sy = w / cw, h / ch
            K[0, 0] *= sx; K[0, 2] *= sx; K[1, 1] *= sy; K[1, 2] *= sy
        return K, dist, 'calibrated'
    f = (w / 2) / math.tan(math.radians(hfov) / 2)
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], float)
    return K, np.zeros(5), f'estimated from {hfov:.0f} deg view (run calibrate for accuracy)'


# ----------------------------------------------------------------------------------------- colors
class ColorModel:
    """Learns colors from example pixels and labels every pixel with a 64x64x64 lookup table.

    Each color is a Gaussian (mean + covariance of the taught pixels) over three numbers per pixel:
    lightness L, and the Lab color axes a, b divided by lightness. Dimming or brightening the light scales
    a and b together with lightness, so the divided values stay put and only L moves; L gets extra slack.
    A pixel takes the nearest color if it is within THRESHOLD standard deviations, else no color
    (white board, grey shadows, black tag squares fall outside every taught color).
    Colors that differ only in brightness (dark vs light blue, brown vs orange) look the same to it.
    """
    L_SLACK = 35.0
    AB_FLOOR = 3.0
    THRESHOLD = 3.5
    MAX_SAMPLES = 6000
    MIN_L = 20  # darker pixels (8-bit L) get no color

    @staticmethod
    def features(lab):
        """OpenCV 8-bit Lab -> (L, a', b') with a', b' = a, b divided by lightness (1x at mid lightness)."""
        lab = np.asarray(lab, np.float32).reshape(-1, 3)
        k = 58.0 / (lab[:, 0] * (100.0 / 255.0) + 16.0)
        return np.stack([lab[:, 0], (lab[:, 1] - 128.0) * k, (lab[:, 2] - 128.0) * k], 1)

    def __init__(self, path):
        self.path = path
        self.colors = json.load(open(path)).get('colors', {}) if os.path.exists(path) else {}
        self.names, self.lut, self.draw = [], None, {}
        self.build()

    def save(self):
        with open(self.path, 'w') as f:
            json.dump({'version': 1, 'colors': self.colors}, f)

    def add(self, name, lab_pixels, replace=False):
        s = np.asarray(lab_pixels, np.float32).reshape(-1, 3)
        old = np.zeros((0, 3), np.float32)
        if not replace and name in self.colors:
            old = np.array(self.colors[name]['samples'], np.float32).reshape(-1, 3)
        s = np.vstack([old, s])
        if len(s) > self.MAX_SAMPLES:
            s = s[np.random.default_rng(0).choice(len(s), self.MAX_SAMPLES, replace=False)]
        self.colors[name] = {'samples': np.round(s, 1).tolist()}
        self.build()

    def forget(self, name):
        self.colors.pop(name, None)
        self.build()

    def stats(self, name):
        S = np.array(self.colors[name]['samples'], np.float32)
        return len(S), S.mean(0)

    def build(self):
        self.names = sorted(self.colors)
        self.draw = {}
        if not self.names:
            self.lut = None
            return
        q = (np.arange(64) * 4 + 2).astype(np.uint8)  # center of each bin
        b, g, r = np.meshgrid(q, q, q, indexing='ij')
        grid = np.stack([b, g, r], -1).reshape(-1, 1, 3)
        lab = cv2.cvtColor(grid, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float32)
        feat = self.features(lab)
        best = np.full(len(lab), np.inf, np.float32)
        label = np.zeros(len(lab), np.uint8)
        for k, name in enumerate(self.names):
            S = np.array(self.colors[name]['samples'], np.float32).reshape(-1, 3)
            F = self.features(S)
            mu = F.mean(0)
            C = np.cov(F.T) if len(F) > 3 else np.zeros((3, 3))
            C = C + np.diag([self.L_SLACK ** 2, self.AB_FLOOR ** 2, self.AB_FLOOR ** 2])
            d = feat - mu
            m2 = np.einsum('ij,jk,ik->i', d, np.linalg.inv(C).astype(np.float32), d)
            take = (m2 < self.THRESHOLD ** 2) & (m2 < best)
            best[take] = m2[take]
            label[take] = k + 1
            px = cv2.cvtColor(np.uint8([[np.clip(S.mean(0), 0, 255)]]), cv2.COLOR_LAB2BGR)[0, 0]
            self.draw[name] = tuple(int(v) for v in px)
        label[lab[:, 0] < self.MIN_L] = 0
        self.lut = label

    def label_image(self, bgr):
        """uint8 image: 0 = no color, k+1 = self.names[k]."""
        idx = ((bgr[..., 0] >> 2).astype(np.int32) << 12) | ((bgr[..., 1] >> 2).astype(np.int32) << 6) \
            | (bgr[..., 2] >> 2)
        return self.lut[idx]


def colorful_pixels(bgr, min_chroma=12.0):
    """Lab pixels of an image region, without the white/grey background."""
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float32)
    chroma = np.hypot(lab[:, 1] - 128, lab[:, 2] - 128)
    return lab[chroma >= min_chroma]


def find_bricks(bgr, model, min_area, ignore_zones=()):
    """Every brick-shaped blob of a learned color: center, size, long-side angle."""
    if model.lut is None:
        return [], []
    labels = model.label_image(bgr)
    k3, k5 = np.ones((3, 3), np.uint8), np.ones((5, 5), np.uint8)
    bricks, ignored = [], []
    for k, name in enumerate(model.names):
        m = np.where(labels == k + 1, 255, 0).astype(np.uint8)
        if cv2.countNonZero(m) < min_area:
            continue
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k3)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k5)
        for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            rect = cv2.minAreaRect(c)
            (w, h) = rect[1]
            fill = area / max(w * h, 1.0)          # bricks are compact, nearly rectangular blobs
            aspect = max(w, h) / max(min(w, h), 1.0)
            if fill < 0.55 or aspect > 4.5:
                continue
            if getattr(model, 'strict_bricks', False):
                height, width = bgr.shape[:2]
                x, y, bw, bh = cv2.boundingRect(c)
                hull_area = cv2.contourArea(cv2.convexHull(c))
                polygon = cv2.approxPolyDP(c, .025 * cv2.arcLength(c, True), True)
                # Reject background-sized regions, slivers, irregular clothing,
                # clipped objects and non-rectangular color patches.
                if (area < max(min_area, width * height * .0015)
                        or area > width * height * .18 or min(w, h) < 14
                        or fill < .80 or aspect > 2.8
                        or area / max(hull_area, 1) < .94
                        or len(polygon) != 4 or not cv2.isContourConvex(polygon)
                        or x <= 1 or y <= 1 or x + bw >= width - 1 or y + bh >= height - 1):
                    continue
            M = cv2.moments(c)
            u, v = M['m10'] / M['m00'], M['m01'] / M['m00']
            box = cv2.boxPoints(rect)
            e1, e2 = box[1] - box[0], box[2] - box[1]
            long_side = e1 if np.hypot(*e1) >= np.hypot(*e2) else e2
            angle = math.degrees(math.atan2(long_side[1], long_side[0]))
            angle = (angle + 90) % 180 - 90
            item = {'color': name, 'u': round(u, 1), 'v': round(v, 1), 'area_px': int(area),
                    'angle_deg': round(angle, 1), 'box': np.round(box, 1).tolist()}
            if any(z[0] <= u <= z[2] and z[1] <= v <= z[3] for z in ignore_zones):
                ignored.append(item)   # inside a minifigure's area: a shirt or a head, not a brick
            else:
                bricks.append(item)
    bricks.sort(key=lambda b: -b['area_px'])
    return bricks, ignored


# ----------------------------------------------------------------------------------------- tags
class TagFinder:
    """ArUco detection for OpenCV 4.6 (Raspberry Pi OS Bookworm) and 4.7+ (new API)."""

    def __init__(self, dict_name='DICT_4X4_50'):
        a = cv2.aruco
        self.dictionary = a.getPredefinedDictionary(getattr(a, dict_name))
        if hasattr(a, 'ArucoDetector'):
            p = a.DetectorParameters()
            p.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
            self._detect = a.ArucoDetector(self.dictionary, p).detectMarkers
        else:
            p = a.DetectorParameters_create()
            p.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
            self._detect = lambda g: a.detectMarkers(g, self.dictionary, parameters=p)

    def detect(self, gray):
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(np.float32)) for i, c in zip(ids.ravel(), corners)]


def tag_pose(corners, size_cm, K, dist, up_cam=(0.0, -1.0, 0.0)):
    """Tag pose in camera coordinates (cm; x right, y down, z forward): rotation R and center t.

    R's columns are the tag's axes: x right, y up, z out of the printed face (toward the camera).
    A small square has two mirror-image poses that fit almost equally well; tags stand upright,
    so keep the one whose y axis points up (up_cam = the floor's up direction in camera coordinates).
    """
    s = size_cm / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
    try:
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, corners, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error:
        return None
    if not n:
        return None
    errs = np.ravel(errs) if errs is not None and len(errs) else np.zeros(n)
    sols = [(cv2.Rodrigues(r)[0], t.ravel(), float(e)) for r, t, e in zip(rvecs, tvecs, errs)]
    best = min(e for _, _, e in sols)
    fits = [x for x in sols if x[2] <= best + 1.0]
    R, t, _ = max(fits, key=lambda x: float(x[0][:, 1] @ np.asarray(up_cam, float)))
    return R, t


def robot_pose_from_landmark(R_rt, p_r, mark):
    """Robot pose on the map from one landmark tag at a known place.

    R_rt, p_r: the tag's rotation and center in the robot frame. mark: {x_cm, y_cm, facing_deg} on the map,
    facing_deg = the direction the printed face looks. Returns (x_cm, y_cm, heading_deg) of the robot.
    """
    n = R_rt[:, 2]                                   # tag face direction, robot frame
    theta = math.radians(float(mark['facing_deg'])) - math.atan2(n[1], n[0])
    c, s = math.cos(theta), math.sin(theta)
    x = float(mark['x_cm']) - (c * p_r[0] - s * p_r[1])
    y = float(mark['y_cm']) - (s * p_r[0] + c * p_r[1])
    return x, y, (math.degrees(theta) + 180) % 360 - 180


class Mount:
    """Camera fixed on the robot: height above the floor and downward tilt.

    Robot frame: X forward, Y left, Z up, origin on the floor below the robot's turning center
    (forward_cm = how far the camera sits ahead of that center).
    """

    def __init__(self, K, dist, height_cm, pitch_deg, forward_cm=0.0):
        self.K, self.dist, self.h, self.fwd = K, dist, height_cm, forward_cm
        t = math.radians(pitch_deg)
        s, c = math.sin(t), math.cos(t)
        # columns: camera x (right), y (down), z (forward) expressed in the robot frame
        self.R = np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]], float)
        self.Kinv = np.linalg.inv(K)

    def floor_point(self, u, v):
        if np.any(self.dist):
            u, v = cv2.undistortPoints(np.array([[[u, v]]], np.float64), self.K, self.dist, P=self.K)[0, 0]
        d = self.R @ (self.Kinv @ np.array([u, v, 1.0]))
        if d[2] > -1e-6:
            return None  # at or above the horizon
        t = self.h / -d[2]
        return t * d[0] + self.fwd, t * d[1]

    def camera_to_robot(self, p_cam):
        return self.R @ np.asarray(p_cam, float) + np.array([self.fwd, 0.0, self.h])

    def up_in_camera(self):
        return self.R.T @ np.array([0.0, 0.0, 1.0])


def add_place(item, X, Y):
    item['x_cm'], item['y_cm'] = round(float(X), 1), round(float(Y), 1)
    item['dist_cm'] = round(math.hypot(X, Y), 1)
    item['bearing_deg'] = round(math.degrees(math.atan2(Y, X)), 1)  # + = to the left


# ----------------------------------------------------------------------------------------- live view
def has_display():
    return sys.platform in ('darwin', 'win32') or bool(os.environ.get('DISPLAY') or
                                                       os.environ.get('WAYLAND_DISPLAY'))


def my_address():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))  # no packet is sent; picks the outgoing interface
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return socket.gethostname()


class Viewer:
    """Shows annotated frames in a window, or serves them at http://<address>:<port>/ (MJPEG)."""

    def __init__(self, mode='auto', port=8000, title='perception'):
        self.title, self.jpeg, self.cond, self.httpd = title, None, threading.Condition(), None
        if mode == 'auto':
            mode = 'window' if has_display() else 'stream'
        self.mode = mode
        if mode == 'stream':
            self._serve(port)

    def _serve(self, port):
        viewer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path.startswith('/stream'):
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-cache')
                    self.end_headers()
                    last = None
                    try:
                        while True:
                            with viewer.cond:
                                viewer.cond.wait_for(lambda: viewer.jpeg is not last, timeout=2)
                                jpg = viewer.jpeg
                            if jpg is None or jpg is last:
                                continue
                            last = jpg
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n'
                                             % len(jpg) + jpg + b'\r\n')
                    except (BrokenPipeError, ConnectionResetError):
                        return
                elif self.path.startswith('/snapshot'):
                    jpg = viewer.jpeg or b''
                    self.send_response(200 if jpg else 503)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                else:
                    page = (f'<html><head><title>{viewer.title}</title></head><body style="margin:0;background:#111">'
                            '<img src="/stream" style="max-width:100%;height:auto;display:block;margin:auto">'
                            '</body></html>').encode()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html')
                    self.send_header('Content-Length', str(len(page)))
                    self.end_headers()
                    self.wfile.write(page)

        ThreadingHTTPServer.allow_reuse_address = True
        try:
            self.httpd = ThreadingHTTPServer(('0.0.0.0', port), Handler)
        except OSError as e:
            sys.exit(f'Cannot serve the live view on port {port} ({e.strerror}). Pick another: --port 8001')
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        print(f'Live view: http://{my_address()}:{port}/   (snapshot: /snapshot.jpg)', file=sys.stderr)

    def show(self, img):
        """False when the user closed the window or pressed q."""
        if self.mode == 'stream':
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            with self.cond:
                self.jpeg = jpg.tobytes()
                self.cond.notify_all()
            return True
        if self.mode == 'window':
            try:
                cv2.imshow(self.title, img)
                return (cv2.waitKey(1) & 0xFF) not in (ord('q'), 27)
            except cv2.error:
                print('No window support here; switching to the browser view.', file=sys.stderr)
                self.mode = 'stream'
                self._serve(8000)
                return self.show(img)
        return True

    def hold(self):
        """Keep showing the last frame (still images) until Ctrl+C or a key."""
        try:
            if self.mode == 'window':
                cv2.waitKey(0)
            elif self.mode == 'stream':
                while True:
                    time.sleep(1)
        except KeyboardInterrupt:
            pass

    def close(self):
        if self.mode == 'window':
            cv2.destroyAllWindows()
        if self.httpd:
            self.httpd.shutdown()


def put_text(img, text, org, color=(255, 255, 255), scale=0.5):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def sharpness(gray):
    h, w = gray.shape
    return float(cv2.Laplacian(gray[h // 4:3 * h // 4, w // 4:3 * w // 4], cv2.CV_64F).var())


# ----------------------------------------------------------------------------------------- perception
class Perception:
    """One call per frame: bricks with colors, minifigure tags, landmark tags, and the requested brick.

    figures.json: tag ids of the minifigures ("figures"), and landmark tags at known map places
    ("landmarks": {"10": {"x_cm": 0, "y_cm": 50, "facing_deg": -90}, ...}). Any other tag is reported
    as a landmark without a map place.
    """
    POSE_MAX_RANGE = 12.0  # robot pose only from landmark tags closer than this many tag widths (48 cm for 4 cm):
                           # farther away a small tag's mirror-image pose can win and the heading flips

    def __init__(self, data_dir, width, height, hfov, mount=None, min_area=None, figure_zone=True):
        self.colors = ColorModel(os.path.join(data_dir, 'colors.json'))
        fig_path = os.path.join(data_dir, 'figures.json')
        if not os.path.exists(fig_path):
            json.dump({'dictionary': 'DICT_4X4_50', 'tag_size_cm': 4.0,
                       'figures': {str(i): f'minifigure {i}' for i in range(6)},
                       'landmarks': {}}, open(fig_path, 'w'), indent=2)
        self.fig = json.load(open(fig_path))
        self.tags = TagFinder(self.fig.get('dictionary', 'DICT_4X4_50'))
        self.K, self.dist, self.k_note = load_intrinsics(os.path.join(data_dir, 'calib.json'), width, height, hfov)
        self.mount = Mount(self.K, self.dist, *mount) if mount else None
        self.min_area = min_area or max(40, int(150 * (width * height) / (640 * 480)))
        self.figure_zone = figure_zone

    def process(self, frame, want=None, grab=None):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        figures, landmarks, zones, pose = [], [], [], None
        names = self.fig.get('figures', {})
        marks = self.fig.get('landmarks', {})
        size = float(self.fig.get('tag_size_cm', 4.0))
        up = self.mount.up_in_camera() if self.mount else (0.0, -1.0, 0.0)
        for tid, c in self.tags.detect(gray):
            is_fig = str(tid) in names
            item = {'id': tid, 'u': round(float(c[:, 0].mean()), 1), 'v': round(float(c[:, 1].mean()), 1),
                    'corners': np.round(c, 1).tolist()}
            if is_fig:
                item['name'] = names[str(tid)]
            sol = tag_pose(c, size, self.K, self.dist, up)
            if sol is not None:
                R, t = sol
                item['range_cm'] = round(float(np.linalg.norm(t)), 1)
                if self.mount:
                    p_r = self.mount.camera_to_robot(t)
                    add_place(item, p_r[0], p_r[1])
                    if not is_fig and str(tid) in marks and item['range_cm'] <= self.POSE_MAX_RANGE * size:
                        x, y, th = robot_pose_from_landmark(self.mount.R @ R, p_r, marks[str(tid)])
                        item['robot_pose'] = {'x_cm': round(x, 1), 'y_cm': round(y, 1), 'heading_deg': round(th, 1)}
                        if pose is None or item['range_cm'] < pose['from_range_cm']:
                            pose = dict(item['robot_pose'], from_tag=tid, from_range_cm=item['range_cm'])
            (figures if is_fig else landmarks).append(item)
            if self.figure_zone and is_fig:
                # the minifigure stands in front of its card, below the tag: its clothes are not bricks
                x0, y0 = c.min(0)
                x1, y1 = c.max(0)
                w, h = x1 - x0, y1 - y0
                zones.append((x0 - 0.3 * w, y0, x1 + 0.3 * w, y1 + 2.0 * h))
        bricks, ignored = find_bricks(frame, self.colors, self.min_area, zones)
        if self.mount:
            for b in bricks:
                p = self.mount.floor_point(b['u'], b['v'])
                if p:
                    add_place(b, *p)
        target = None
        if want:
            cands = [b for b in bricks if b['color'] == want]
            if cands:
                target = dict(min(cands, key=lambda b: b.get('dist_cm', -b['area_px'])))
                if grab:
                    target['dx_px'] = round(target['u'] - grab[0], 1)
                    target['dy_px'] = round(target['v'] - grab[1], 1)
        return {'bricks': bricks, 'figures': figures, 'landmarks': landmarks, 'pose': pose, 'target': target,
                'ignored': ignored, 'zones': [list(map(float, z)) for z in zones]}

    def draw(self, frame, res, want=None, grab=None, hud=''):
        out = frame.copy()
        for z in res['zones']:
            cv2.rectangle(out, (int(z[0]), int(z[1])), (int(z[2]), int(z[3])), (160, 160, 160), 1)
        for b in res['ignored']:
            cv2.drawContours(out, [np.int32(b['box'])], 0, (160, 160, 160), 1)
        for b in res['bricks']:
            col = self.colors.draw.get(b['color'], (255, 255, 255))
            cv2.drawContours(out, [np.int32(b['box'])], 0, (0, 0, 0), 4)
            cv2.drawContours(out, [np.int32(b['box'])], 0, col, 2)
            label = b['color'] + (f" {b['dist_cm']:.0f}cm" if 'dist_cm' in b else '')
            put_text(out, label, (int(b['u']) - 20, int(b['v']) - 12), col)
        for f in res['figures']:
            cv2.polylines(out, [np.int32(f['corners'])], True, (0, 255, 255), 2)
            label = f['name'] + (f" {f['range_cm']:.0f}cm" if 'range_cm' in f else '')
            put_text(out, label, (int(f['u']) - 30, int(min(np.array(f['corners'])[:, 1])) - 6), (0, 255, 255))
        for m in res['landmarks']:
            cv2.polylines(out, [np.int32(m['corners'])], True, (255, 0, 255), 2)
            label = f"L{m['id']}" + (f" {m['range_cm']:.0f}cm" if 'range_cm' in m else '')
            put_text(out, label, (int(m['u']) - 20, int(min(np.array(m['corners'])[:, 1])) - 6), (255, 0, 255))
        if grab:
            g = (int(grab[0]), int(grab[1]))
            cv2.drawMarker(out, g, (255, 255, 255), cv2.MARKER_CROSS, 18, 2)
            t = res['target']
            if t:
                cv2.line(out, g, (int(t['u']), int(t['v'])), (255, 255, 255), 2)
                cv2.circle(out, (int(t['u']), int(t['v'])), 22, (255, 255, 255), 3)
        lines = [hud, f"bricks {len(res['bricks'])}  figures {len(res['figures'])}  landmarks {len(res['landmarks'])}"
                      + (f"  target {want}: {'FOUND' if res['target'] else 'not seen'}" if want else '')]
        for i, s in enumerate(l for l in lines if l):
            put_text(out, s, (8, 20 + 20 * i))
        return out


def summary(res, want):
    parts = [f"{b['color']}@({b['u']:.0f},{b['v']:.0f})" + (f" {b['dist_cm']:.0f}cm" if 'dist_cm' in b else '')
             for b in res['bricks']]
    figs = [f"{f['name']}" + (f" {f['range_cm']:.0f}cm" if 'range_cm' in f else '') for f in res['figures']]
    s = f"bricks: {', '.join(parts) or 'none'} | figures: {', '.join(figs) or 'none'}"
    if res['landmarks']:
        s += ' | landmarks: ' + ', '.join(str(m['id']) for m in res['landmarks'])
    if res['pose']:
        p = res['pose']
        s += f" | robot at ({p['x_cm']:.0f}, {p['y_cm']:.0f}) cm, heading {p['heading_deg']:.0f} deg"
    if want:
        t = res['target']
        s += f" | target {want}: " + (f"({t['u']:.0f},{t['v']:.0f})" if t else 'not seen')
    return s


# ----------------------------------------------------------------------------------------- commands
def data_dir(a):
    d = a.data or HERE
    os.makedirs(d, exist_ok=True)
    return d


def cmd_check(a):
    print(f'OpenCV {cv2.__version__}, ArUco API: {"new (4.7+)" if hasattr(cv2.aruco, "ArucoDetector") else "old (4.6)"}')
    cam = Camera(a.source, a.width, a.height, lock_exposure=False)
    print(f'Camera: {cam.kind} {cam.model}')
    n, t0, last = 0, time.time(), None
    while time.time() - t0 < a.seconds:
        f = cam.read()
        if f is None:
            break
        n, last = n + 1, f
    dt = time.time() - t0
    cam.close()
    if last is None:
        sys.exit('FAIL: no picture came from the camera')
    gray = cv2.cvtColor(last, cv2.COLOR_BGR2GRAY)
    bright, sharp = float(gray.mean()), sharpness(gray)
    out = os.path.join(data_dir(a), 'check.jpg')
    cv2.imwrite(out, last)
    print(f'Picture: {last.shape[1]}x{last.shape[0]}, {n / dt:.1f} frames/s, brightness {bright:.0f}/255, '
          f'sharpness {sharp:.0f}. Saved {out}')
    if bright < 15:
        print('WARNING: almost black. Lens cap on, or no light?')
    elif bright > 240:
        print('WARNING: almost white. Too much light, or no lens fitted?')
    if sharp < 15:
        print('WARNING: very blurry. No lens, or the focus ring is far off (turn it while watching "run").')
    tags = TagFinder().detect(gray)
    if tags:
        print('Tags seen:', sorted(t[0] for t in tags))
    print('PASS: the camera works' if 15 <= bright <= 240 else 'CHECK the warnings above')


def cmd_teach(a):
    d = data_dir(a)
    model = ColorModel(os.path.join(d, 'colors.json'))
    name = a.name.lower()
    cam = Camera(a.source, a.width, a.height)
    frame = cam.read()
    if frame is None:
        sys.exit('No picture from the camera')
    H, W = frame.shape[:2]
    bw = int(W * a.box)
    x0, y0 = (W - bw) // 2, (H - bw) // 2
    box = (x0, y0, x0 + bw, y0 + bw)
    samples = []
    if cam.kind == 'image':
        samples.append(colorful_pixels(frame[y0:y0 + bw, x0:x0 + bw]))
    else:
        view = Viewer(a.view, a.port, f'teach {name}')
        go = threading.Event()
        if a.after is not None:
            threading.Timer(a.after, go.set).start()
            print(f'Put ONE {name} brick inside the box. Learning in {a.after:.0f} s ...', file=sys.stderr)
        else:
            print(f'Put ONE {name} brick inside the box (it fills most of it), then press Enter.', file=sys.stderr)
            threading.Thread(target=lambda: (sys.stdin.readline(), go.set()), daemon=True).start()
        try:
            while True:
                frame = cam.read()
                show = frame.copy()
                cv2.rectangle(show, box[:2], box[2:], (255, 255, 255), 2)
                put_text(show, f'teach "{name}": brick inside the box', (8, 20))
                if go.is_set():
                    samples.append(colorful_pixels(frame[y0:y0 + bw, x0:x0 + bw]))
                    put_text(show, f'learning {len(samples)}/10', (8, 40), (0, 255, 0))
                view.show(show)
                if len(samples) >= 10:
                    break
        except KeyboardInterrupt:
            sys.exit('Cancelled, nothing learned')
        finally:
            cam.close()
            view.close()
    px = np.vstack(samples) if samples else np.zeros((0, 3))
    if len(px) < 100:
        sys.exit(f'Only {len(px)} colored pixels in the box: put the brick in the middle, closer to the camera.')
    model.add(name, px, replace=a.replace)
    model.save()
    n, mu = model.stats(name)
    print(f'Learned "{name}": {n} sample pixels, average Lab ({mu[0]:.0f}, {mu[1]:.0f}, {mu[2]:.0f}).')
    # does the new color get confused with an old one?
    test = np.clip(px[:: max(1, len(px) // 2000)], 0, 255).astype(np.uint8).reshape(-1, 1, 3)
    bgr = cv2.cvtColor(test, cv2.COLOR_LAB2BGR)
    lab = model.label_image(bgr.reshape(-1, 1, 3)).ravel()
    for k, other in enumerate(model.names):
        share = float(np.mean(lab == k + 1))
        if other != name and share > 0.10:
            print(f'WARNING: {share:.0%} of these pixels look like "{other}". Under this light they are hard to '
                  f'tell apart; use more different colors or re-teach both.')
    print('Learned colors:', ', '.join(model.names))


def cmd_colors(a):
    model = ColorModel(os.path.join(data_dir(a), 'colors.json'))
    if a.reset:
        model.colors = {}
        model.build()
        model.save()
        print('All colors forgotten.')
        return
    if a.forget:
        model.forget(a.forget.lower())
        model.save()
        print(f'Forgot "{a.forget}".')
    if not model.names:
        print('No colors learned yet. Teach one:  python3 perception.py teach red')
    for name in model.names:
        n, mu = model.stats(name)
        print(f'{name:12s} {n:5d} samples   Lab ({mu[0]:.0f}, {mu[1]:.0f}, {mu[2]:.0f})')


def cmd_run(a):
    d = data_dir(a)
    cam = Camera(a.source, a.width, a.height, lock_exposure=not a.auto_exposure)
    frame = cam.read()
    if frame is None:
        sys.exit('No picture from the camera')
    H, W = frame.shape[:2]
    mount = (a.cam_height_cm, a.cam_pitch_deg, a.cam_forward_cm) if a.cam_height_cm else None
    p = Perception(d, W, H, cam.hfov, mount=mount, figure_zone=not a.no_figure_zone)
    if not p.colors.names:
        print('No colors learned yet; only tags will be found. Teach one:  python3 perception.py teach red',
              file=sys.stderr)
    grab = tuple(a.grab_px) if a.grab_px else (W / 2, H * 0.8)
    want = a.want.lower() if a.want else None
    print(f'Distances: {p.k_note}', file=sys.stderr)
    view = Viewer(a.view, a.port, 'perception')
    n, t0, t_print, fps = 0, time.time(), 0.0, 0.0
    try:
        while frame is not None:
            res = p.process(frame, want, grab)
            n += 1
            now = time.time()
            fps = 0.9 * fps + 0.1 * (1.0 / max(now - t0, 1e-3)) if n > 1 else 0.0
            t0 = now
            if a.json:
                out = {k: v for k, v in res.items() if k in ('bricks', 'figures', 'landmarks', 'pose', 'target')}
                print(json.dumps({'t': round(now, 3), 'frame': n, 'fps': round(fps, 1), **out}), flush=True)
            elif now - t_print >= 1.0 or cam.kind == 'image':
                print(summary(res, want), flush=True)
                t_print = now
            hud = f'{fps:4.1f} fps  sharpness {sharpness(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)):.0f}'
            shown = p.draw(frame, res, want, grab, hud)
            if a.save:
                cv2.imwrite(a.save, shown)
            if not view.show(shown):
                break
            frame = cam.read()
        if cam.kind == 'image' and view.mode != 'none':
            view.hold()
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        view.close()


def cmd_calibrate(a):
    cols, rows = a.board
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * a.square_mm
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    obj_pts, img_pts, size = [], [], None
    d = data_dir(a)
    if a.from_dir:
        files = sorted(f for f in os.listdir(a.from_dir) if f.lower().endswith(('.jpg', '.png')))
        for f in files:
            g = cv2.imread(os.path.join(a.from_dir, f), cv2.IMREAD_GRAYSCALE)
            ok, c = cv2.findChessboardCorners(g, (cols, rows), flags)
            if ok:
                obj_pts.append(objp)
                img_pts.append(cv2.cornerSubPix(g, c, (11, 11), (-1, -1), crit))
                size = g.shape[::-1]
        print(f'Checkerboard found in {len(img_pts)} of {len(files)} photos')
    else:
        cam = Camera(a.source, a.width, a.height)
        view = Viewer(a.view, a.port, 'calibrate')
        save_dir = os.path.join(d, 'calib_views')
        os.makedirs(save_dir, exist_ok=True)
        print(f'Hold the printed checkerboard in front of the camera. Move and tilt it between captures. '
              f'Capturing {a.views} views automatically ...', file=sys.stderr)
        last_t, last_c = 0.0, None
        try:
            while len(img_pts) < a.views:
                frame = cam.read()
                g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                ok, c = cv2.findChessboardCorners(g, (cols, rows), flags)
                show = frame.copy()
                if ok:
                    cv2.drawChessboardCorners(show, (cols, rows), c, ok)
                    moved = last_c is None or float(np.mean(np.linalg.norm(c - last_c, axis=2))) > 0.05 * g.shape[1]
                    if moved and time.time() - last_t > 1.0:
                        img_pts.append(cv2.cornerSubPix(g, c, (11, 11), (-1, -1), crit))
                        obj_pts.append(objp)
                        size = g.shape[::-1]
                        last_t, last_c = time.time(), c
                        cv2.imwrite(os.path.join(save_dir, f'view_{len(img_pts):02d}.png'), frame)
                        print(f'  view {len(img_pts)}/{a.views}', file=sys.stderr)
                put_text(show, f'calibration {len(img_pts)}/{a.views}: move/tilt the board', (8, 20))
                view.show(show)
        except KeyboardInterrupt:
            pass
        finally:
            cam.close()
            view.close()
    if len(img_pts) < 8:
        sys.exit(f'Only {len(img_pts)} views with the checkerboard; need at least 8.')
    rms, K, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
    out = os.path.join(d, 'calib.json')
    json.dump({'camera_matrix': K.tolist(), 'dist_coeffs': dist.ravel().tolist(), 'image_size': list(size),
               'rms_px': rms, 'views': len(img_pts)}, open(out, 'w'), indent=2)
    verdict = 'good' if rms < 0.5 else 'ok' if rms < 1.0 else 'poor: retake with the board flat and sharp'
    print(f'Saved {out}: error {rms:.2f} px ({verdict}); fx {K[0, 0]:.0f}, fy {K[1, 1]:.0f}, '
          f'center ({K[0, 2]:.0f}, {K[1, 2]:.0f})')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--source', default='auto', help='auto | pi | webcam | 0,1.. | image file | folder')
    common.add_argument('--width', type=int, default=640)
    common.add_argument('--height', type=int, default=480)
    common.add_argument('--view', default='auto', choices=['auto', 'window', 'stream', 'none'])
    common.add_argument('--port', type=int, default=8000)
    common.add_argument('--data', help='folder for colors.json, figures.json, calib.json (default: next to this file)')
    sub = ap.add_subparsers(dest='cmd', required=True)

    s = sub.add_parser('check', parents=[common], help='camera test')
    s.add_argument('--seconds', type=float, default=3.0)
    s.set_defaults(fn=cmd_check)

    s = sub.add_parser('teach', parents=[common], help='learn a brick color')
    s.add_argument('name', help='color name, e.g. red')
    s.add_argument('--box', type=float, default=0.18, help='center box size, fraction of the width')
    s.add_argument('--after', type=float, help='learn automatically after N seconds (no Enter needed)')
    s.add_argument('--replace', action='store_true', help='forget earlier samples of this color')
    s.set_defaults(fn=cmd_teach)

    s = sub.add_parser('colors', parents=[common], help='list or forget learned colors')
    s.add_argument('--forget')
    s.add_argument('--reset', action='store_true')
    s.set_defaults(fn=cmd_colors)

    s = sub.add_parser('run', parents=[common], help='live detection')
    s.add_argument('--want', help='color of the brick to pick up')
    s.add_argument('--json', action='store_true', help='one JSON line per frame on stdout')
    s.add_argument('--grab-px', type=float, nargs=2, metavar=('U', 'V'),
                   help='pixel where a brick sits when the gripper can grab it (default: center, 80%% down)')
    s.add_argument('--cam-height-cm', type=float, help='camera lens height above the floor (enables floor x/y)')
    s.add_argument('--cam-pitch-deg', type=float, default=20.0,
                   help='camera tilt below horizontal (20: floor visible from ~17 cm at 15 cm height, tags still in view)')
    s.add_argument('--cam-forward-cm', type=float, default=0.0,
                   help="camera distance ahead of the robot's turning center (x, y are measured from that center)")
    s.add_argument('--auto-exposure', action='store_true', help='do not lock exposure/white balance')
    s.add_argument('--no-figure-zone', action='store_true', help='also report bricks right in front of tags')
    s.add_argument('--save', help='also write the annotated picture to this file')
    s.set_defaults(fn=cmd_run)

    s = sub.add_parser('calibrate', parents=[common], help='checkerboard calibration')
    s.add_argument('--board', type=int, nargs=2, default=[9, 6], metavar=('COLS', 'ROWS'),
                   help='inner corners (the printed sheet: 9 6)')
    s.add_argument('--square-mm', type=float, default=25.0)
    s.add_argument('--views', type=int, default=20)
    s.add_argument('--from-dir', help='calibrate from saved photos instead of the live camera')
    s.set_defaults(fn=cmd_calibrate)

    a = ap.parse_args()
    a.fn(a)


if __name__ == '__main__':
    main()
