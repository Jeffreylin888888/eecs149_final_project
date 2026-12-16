#!/usr/bin/env python3
"""Raspberry Pi camera client: sends JPEG frames to the laptop over TCP.

The Pi only captures and compresses. Every detector (ArUco, block edges, ...) runs on
the laptop, in `vision/`. Copy this single file to the Pi next to rslk_tcp_client.py:

  python3 rslk_camera_client.py --host LAPTOP_IP

Test the whole path on one computer, no Pi and no camera:

  python tools/rslk_camera_client.py --demo

Other sources: `--source webcam`, `--source 1` (webcam number), `--source picture.jpg`,
`--source folder/` (replayed in a loop). The Pi needs only python3-picamera2 (OpenCV
is not needed there); the webcam and demo sources need OpenCV; replaying .jpg files
needs nothing.

Check the whole link from the laptop in one command: tools/camera_link_test.py.

Wire format (must match vision/protocol.py): a 24-byte big-endian header
`magic "RCAM", version, format, reserved, seq, t_capture, length`, then the JPEG.
"""

import argparse
import math
import os
import signal
import socket
import struct
import threading
import time

MAGIC = b"RCAM"
VERSION = 1
FORMAT_JPEG = 1
HEADER = struct.Struct("!4sBBHIdI")
DEFAULT_PORT = 5002
IMAGE_SUFFIXES = (".jpg", ".jpeg", ".png", ".bmp")


def _cv2():
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError(
            "This source needs OpenCV: sudo apt install python3-opencv (Pi) "
            "or pip install opencv-contrib-python (laptop)"
        ) from exc
    return cv2


class _EncodingSource:
    """Base for sources that produce BGR arrays and compress them here."""

    def __init__(self, quality):
        self.cv2 = _cv2()
        self._params = [self.cv2.IMWRITE_JPEG_QUALITY, int(quality)]

    def encode(self, image):
        ok, encoded = self.cv2.imencode(".jpg", image, self._params)
        return encoded.tobytes() if ok else None

    def close(self):
        pass


def _pi_encoder(quality):
    """encode(BGR array) -> JPEG bytes, without OpenCV when simplejpeg is there.

    simplejpeg (libjpeg-turbo) is installed with picamera2, so the Pi does not need the
    large python3-opencv package just to compress frames.
    """
    try:
        import numpy
        import simplejpeg
    except ImportError:
        return _EncodingSource(quality).encode

    def encode(image):
        return simplejpeg.encode_jpeg(numpy.ascontiguousarray(image), quality=int(quality),
                                      colorspace="BGR", colorsubsampling="420")

    return encode


class PiCameraSource:
    """Raspberry Pi camera through Picamera2. Same setup as perception/perception.py on main."""

    def __init__(self, width, height, quality, lock_exposure=True):
        os.environ.setdefault("LIBCAMERA_LOG_LEVELS", "*:WARN")  # no per-start INFO lines
        try:
            from picamera2 import Picamera2
        except ImportError as exc:
            raise RuntimeError("No picamera2: sudo apt install python3-picamera2") from exc
        if not Picamera2.global_camera_info():
            raise RuntimeError(
                "No Pi camera found: libcamera lists no sensor. Check the ribbon cable at "
                "both ends (power off first) and the boot config (docs/VISION.md).")
        self.encode = _pi_encoder(quality)
        try:
            self.picam = Picamera2()
        except Exception as exc:  # device files not readable, or the camera is in use
            raise RuntimeError(f"Cannot open the Pi camera ({exc}). Is this user in the "
                               "`video` group, and is another program using it?") from exc
        main = {"size": (width, height), "format": "RGB888"}  # RGB888 is B,G,R byte order
        # Half the sensor resolution is the binned full-field mode (2028x1520 on the HQ
        # Camera), so the picture is scaled instead of cropped. Do not read
        # `sensor_modes` to find it: that allocates full-resolution buffers for every
        # mode and ran the Pi 3 out of contiguous memory (2026-12-11). Two buffers keep
        # memory use and delay low; only the newest frame is ever sent.
        try:
            full = self.picam.sensor_resolution
            config = self.picam.create_video_configuration(
                main=main, raw={"size": (full[0] // 2, full[1] // 2)}, buffer_count=2)
            self.picam.configure(config)
        except Exception:
            self.picam.configure(self.picam.create_video_configuration(main=main))
        self.picam.start()
        try:  # a sensor that answers on I2C but sends no data would block forever below
            self.picam.wait(self.picam.capture_array("main", wait=False), timeout=5.0)
        except Exception as exc:  # no stop() here: it can block on a stalled camera
            raise RuntimeError(
                "The Pi camera was found but delivers no pictures "
                f"({type(exc).__name__}). The sensor answers, the image data does not "
                "arrive: reseat the ribbon at both ends (power off first) or try another "
                "cable. Not enough free graphics memory (a running desktop) fails the "
                "same way.") from exc
        time.sleep(1.5)  # let exposure and white balance settle
        if lock_exposure:  # fixed exposure and color balance: colors do not drift while driving
            metadata = self.picam.capture_metadata()
            controls = {"AeEnable": False, "AwbEnable": False}
            for key in ("ExposureTime", "AnalogueGain", "ColourGains"):
                if key in metadata:
                    controls[key] = metadata[key]
            self.picam.set_controls(controls)
            time.sleep(0.3)

    def read_jpeg(self):
        return self.encode(self.picam.capture_array("main"))

    def close(self):
        self.picam.stop()


class WebcamSource(_EncodingSource):
    def __init__(self, index, width, height, quality):
        super().__init__(quality)
        self.capture = self.cv2.VideoCapture(index)
        if not self.capture.isOpened():
            raise RuntimeError(f"Cannot open webcam {index}")
        self.capture.set(self.cv2.CAP_PROP_FRAME_WIDTH, width)
        self.capture.set(self.cv2.CAP_PROP_FRAME_HEIGHT, height)

    def read_jpeg(self):
        ok, image = self.capture.read()
        return self.encode(image) if ok else None

    def close(self):
        self.capture.release()


class FileSource:
    """One picture or a folder of pictures, replayed forever. .jpg files are sent as they are."""

    def __init__(self, path, quality):
        if os.path.isdir(path):
            names = sorted(n for n in os.listdir(path) if n.lower().endswith(IMAGE_SUFFIXES))
            files = [os.path.join(path, name) for name in names]
        else:
            files = [path] if os.path.exists(path) else []
        if not files:
            raise RuntimeError(f"No pictures found at {path}")
        self.frames = []
        for name in files:
            if name.lower().endswith((".jpg", ".jpeg")):
                with open(name, "rb") as handle:
                    self.frames.append(handle.read())
            else:
                cv2 = _cv2()
                ok, encoded = cv2.imencode(".jpg", cv2.imread(name),
                                           [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
                if ok:
                    self.frames.append(encoded.tobytes())
        self.index = 0

    def read_jpeg(self):
        frame = self.frames[self.index % len(self.frames)]
        self.index += 1
        return frame

    def close(self):
        pass


class DemoSource(_EncodingSource):
    """Synthetic scene for testing: a fixed ArUco tag (id 7) and a red block that moves and turns."""

    def __init__(self, width, height, quality):
        super().__init__(quality)
        import numpy as np
        self.np = np
        self.width, self.height = width, height
        cv2 = self.cv2
        rows = np.linspace(95, 150, height, dtype=np.uint8).reshape(height, 1, 1)
        self.background = np.repeat(np.repeat(rows, width, axis=1), 3, axis=2)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        side = max(40, height // 5)
        if hasattr(cv2.aruco, "generateImageMarker"):
            tag = cv2.aruco.generateImageMarker(dictionary, 7, side)
        else:  # OpenCV 4.6
            tag = cv2.aruco.drawMarker(dictionary, 7, side)
        pad = side // 4
        card = np.full((side + 2 * pad, side + 2 * pad), 255, np.uint8)
        card[pad:pad + side, pad:pad + side] = tag
        top, left = height // 10, width - card.shape[1] - width // 10
        self.background[top:top + card.shape[0], left:left + card.shape[1]] = card[:, :, None]
        self.started = time.monotonic()

    def read_jpeg(self):
        cv2, np = self.cv2, self.np
        t = time.monotonic() - self.started
        image = self.background.copy()
        center = (self.width * (0.35 + 0.18 * math.sin(t * 0.8)), self.height * 0.68)
        size = (self.width * 0.16, self.height * 0.10)
        box = cv2.boxPoints((center, size, 25.0 * math.sin(t * 0.5)))
        cv2.fillConvexPoly(image, np.round(box).astype(np.int32), (40, 40, 200))
        return self.encode(image)


def open_source(args):
    source = "demo" if args.demo else args.source
    if source == "demo":
        return DemoSource(args.width, args.height, args.quality)
    if source == "pi":
        return PiCameraSource(args.width, args.height, args.quality, not args.auto_exposure)
    if source == "webcam" or source.isdigit():
        return WebcamSource(int(source) if source.isdigit() else 0,
                            args.width, args.height, args.quality)
    return FileSource(source, args.quality)


class CameraClient:
    """Capture -> compress -> send, one frame at a time, reconnecting forever.

    Nothing is queued: a frame is captured only after the previous one was handed to
    the socket, so a slow link lowers the frame rate instead of adding delay.
    """

    def __init__(self, host, port, source, fps=15.0, verbose=False, give_up_after=0.0):
        self.host = host
        self.port = port
        self.source = source
        self.period = 1.0 / fps if fps > 0 else 0.0
        self.verbose = verbose
        self.give_up_after = give_up_after  # seconds without a laptop; 0 = retry forever
        self.gave_up = False
        self.frames_sent = 0
        self._stop = threading.Event()
        self._socket = None
        self._thread = None

    @staticmethod
    def _report(message):
        print(message, flush=True)

    def start(self):
        self._thread = threading.Thread(target=self.run, daemon=True)
        self._thread.start()
        return self

    def run(self):
        last_link = time.monotonic()
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2.0)
            except OSError:
                if self.give_up_after and time.monotonic() - last_link > self.give_up_after:
                    self._report(f"No laptop at {self.host}:{self.port} for "
                                 f"{self.give_up_after:g} s; stopping.")
                    self.gave_up = True
                    self._stop.set()
                    break
                self._stop.wait(0.5)  # laptop not listening yet; the camera stays idle
                continue
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # A small send buffer keeps at most a few frames in flight on a slow link.
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 128 * 1024)
            sock.settimeout(3.0)
            self._socket = sock
            self._report(f"Connected to {self.host}:{self.port} (camera)")
            try:
                self._stream(sock)
            except OSError as exc:
                if not self._stop.is_set():
                    self._report(f"Camera connection lost: {exc}; reconnecting...")
            finally:
                self._socket = None
                try:
                    sock.close()
                except OSError:
                    pass
            last_link = time.monotonic()
            self._stop.wait(0.5)

    def _stream(self, sock):
        seq = 0
        report_at = time.monotonic() + 5.0
        frames = total_bytes = 0
        next_frame = time.monotonic()
        while not self._stop.is_set():
            jpeg = self.source.read_jpeg()
            if jpeg is None:
                self._stop.wait(0.05)  # camera hiccup; try again
                continue
            header = HEADER.pack(MAGIC, VERSION, FORMAT_JPEG, 0, seq & 0xFFFFFFFF,
                                 time.time(), len(jpeg))
            sock.sendall(header + jpeg)
            seq += 1
            self.frames_sent += 1
            frames += 1
            total_bytes += len(jpeg)
            now = time.monotonic()
            if self.verbose and now >= report_at:
                self._report(f"camera: {frames / 5.0:.1f} frames/s, "
                             f"{total_bytes / max(1, frames) / 1024.0:.1f} kB/frame, "
                             f"{total_bytes * 8 / 5.0 / 1e6:.2f} Mbit/s")
                report_at, frames, total_bytes = now + 5.0, 0, 0
            next_frame = max(next_frame + self.period, now)
            if next_frame > now:
                self._stop.wait(next_frame - now)

    def wait(self):
        while not self._stop.wait(0.5):
            pass

    def request_stop(self):
        self._stop.set()

    def close(self):
        self._stop.set()
        sock = self._socket
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=4.0)
        self.source.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1", help="laptop address (default: 127.0.0.1)")
    parser.add_argument("--camera-port", type=int, default=DEFAULT_PORT,
                        help=f"laptop camera port (default: {DEFAULT_PORT})")
    parser.add_argument("--source", default="pi",
                        help="pi | webcam | webcam number | picture | folder (default: pi)")
    parser.add_argument("--demo", action="store_true", help="synthetic scene; no camera needed")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=15.0, help="upper limit (default: 15)")
    parser.add_argument("--quality", type=int, default=80, help="JPEG quality 1-100 (default: 80)")
    parser.add_argument("--auto-exposure", action="store_true",
                        help="Pi camera: do not lock exposure and white balance")
    parser.add_argument("--verbose", action="store_true", help="print the frame rate every 5 s")
    parser.add_argument("--give-up-after", type=float, default=0.0, metavar="SECONDS",
                        help="exit after this long without a laptop connection "
                             "(default: 0, retry forever)")
    args = parser.parse_args()

    try:
        source = open_source(args)
    except RuntimeError as exc:
        print(exc, flush=True)
        os._exit(1)  # not sys.exit: a stalled camera thread would keep the process alive
    client = CameraClient(args.host, args.camera_port, source, args.fps, args.verbose,
                          args.give_up_after)
    signal.signal(signal.SIGTERM, lambda *_: client.request_stop())
    client.start()
    name = "demo scene" if args.demo else args.source
    print(f"Sending {name} at up to {args.fps:g} frames/s to {args.host}:{args.camera_port}; "
          "Ctrl-C stops.", flush=True)
    try:
        client.wait()
    except KeyboardInterrupt:
        pass
    finally:
        client.close()
    if client.gave_up:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
