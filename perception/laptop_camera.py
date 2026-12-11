#!/usr/bin/env python3
"""Local browser camera view for the existing detector; no robot or audio access.

python perception/laptop_camera.py --port 8765 --data work/laptop-live
Open http://127.0.0.1:8765, start the camera, and allow browser camera access.
"""
import argparse
import base64
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np

from perception import Perception
from brick_colors import BrickColorModel, teaching_pixels
from cube_faces import find_cube_faces, draw_cube_faces


class LiveDetector:
    def __init__(self, data):
        self.data = Path(data)
        self.data.mkdir(parents=True, exist_ok=True)
        figures = self.data / 'figures.json'
        if not figures.exists():
            figures.write_text(json.dumps({'dictionary': 'DICT_4X4_50', 'tag_size_cm': 15.,
                'figures': {str(i): f'Person {i+1}' for i in range(4)}, 'landmarks': {}}))
        self.p = Perception(str(self.data), 640, 480, 55.3, figure_zone=False)
        self.shape = (480, 640)
        self.lock = threading.Lock()
        status = self.data / 'color-status.json'
        # Keep old unvalidated samples on disk, but never use them for detection.
        self.p.colors = BrickColorModel(str(self.data / 'validated-brick-colors.json'))
        self.sources = {c: ('validated camera sample' if c in self.p.colors.colors else 'strict RGB preset')
                        for c in ('red', 'green', 'blue')}
        self.frames = 0
        self.last_counts = {'tags': [], 'bricks': []}

    def status(self):
        return {'colors': self.sources, 'frames': self.frames, 'last_counts': self.last_counts,
                'dictionary': 'DICT_4X4_50', 'hardware_commands': False}

    def process(self, frame, action, color):
        with self.lock:
            if action == 'teach':
                if color not in ('red', 'green', 'blue'):
                    raise ValueError('Choose red, green or blue')
                h, w = frame.shape[:2]
                size = int(min(w, h) * .24)
                x, y = (w - size) // 2, (h - size) // 2
                pixels = teaching_pixels(frame[y:y+size, x:x+size], color)
                if len(pixels) < 100:
                    raise ValueError('Fill the center box with the colored face of one brick, then try again.')
                self.p.colors.add(color, pixels, replace=True)
                self.p.colors.save()
                self.sources[color] = 'validated camera sample'
                (self.data / 'color-status.json').write_text(json.dumps(self.sources))
                return {'message': f'Learned {color} from the camera.', **self.status()}
            if frame.shape[:2] != self.shape:
                model = self.p.colors
                self.shape = frame.shape[:2]
                self.p = Perception(str(self.data), frame.shape[1], frame.shape[0], 55.3,
                                    figure_zone=False)
                self.p.colors = model
            result = self.p.process(frame, want=color or None)
            result['bricks'] = find_cube_faces(frame, self.p.colors)
            candidates = [b for b in result['bricks'] if b['color'] == color]
            result['target'] = dict(candidates[0]) if candidates else None
            # Laptop demonstration is pixel-only. Do not display uncalibrated range estimates.
            for item in result['figures'] + result['landmarks']:
                item.pop('range_cm', None)
            shown = self.p.draw(frame, result, want=color or None, hud='LIVE LAPTOP CAMERA | NO ROBOT CONTROL')
            shown = draw_cube_faces(shown, result['bricks'])
            ok, jpeg = cv2.imencode('.jpg', shown, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not ok:
                raise ValueError('Could not encode the camera frame')
            self.frames += 1
            self.last_counts = {'tags': sorted(t['id'] for t in result['figures'] + result['landmarks']),
                                'bricks': [b['color'] for b in result['bricks']]}
            return {'image': base64.b64encode(jpeg).decode(), 'detections': result, **self.status()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--data', default='work/laptop-live')
    args = parser.parse_args()
    detector = LiveDetector(args.data)
    html = Path(__file__).with_suffix('.html').read_bytes()
    allowed = {f'127.0.0.1:{args.port}', f'localhost:{args.port}'}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, status, body, content_type='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Permissions-Policy', 'camera=(self), microphone=()')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def valid_host(self):
            return self.headers.get('Host') in allowed

        def do_GET(self):
            if not self.valid_host():
                return self.send(403, {'error': 'Local connections only'})
            if self.path == '/':
                return self.send(200, html, 'text/html; charset=utf-8')
            if self.path == '/status':
                return self.send(200, detector.status())
            return self.send(404, {'error': 'Not found'})

        def do_POST(self):
            origin = self.headers.get('Origin')
            if not self.valid_host() or origin not in {f'http://{host}' for host in allowed}:
                return self.send(403, {'error': 'Same-origin requests only'})
            parts = urlsplit(self.path)
            if parts.path not in ('/detect', '/teach'):
                return self.send(404, {'error': 'Not found'})
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 2_000_000:
                    raise ValueError('Camera frame is missing or too large')
                encoded = np.frombuffer(self.rfile.read(length), np.uint8)
                frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if frame is None or max(frame.shape[:2]) > 1920:
                    raise ValueError('Invalid camera image')
                color = parse_qs(parts.query).get('color', [''])[0]
                response = detector.process(frame, parts.path[1:], color)
            except (ValueError, cv2.error) as exc:
                return self.send(400, {'error': str(exc)})
            return self.send(200, response)

    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    server.daemon_threads = True
    print(f'Local camera detector ready: http://127.0.0.1:{args.port}', flush=True)
    print('Camera frames stay in memory; only taught color samples are saved locally. No robot commands.', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
