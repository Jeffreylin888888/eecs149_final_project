"""Detector plug-ins and the loop that runs them on each camera frame.

To add a feature, put one file in `vision/detectors/`:

    from vision import Detector, register

    @register
    class BlockEdges(Detector):
        name = "block_edges"

        def process(self, frame):
            edges = cv2.Canny(frame.gray, 50, 150)
            return {"edge_px": int((edges > 0).sum())}

It is found and run automatically. See docs/VISION.md for the full contract.
This module needs OpenCV and NumPy; `vision.receiver` and `vision.protocol` do not.
"""

import importlib
import pkgutil
import threading
import time

import cv2
import numpy as np

from . import protocol

REGISTRY = {}


class Frame:
    """One decoded camera picture, shared by every detector for that frame."""

    __slots__ = ("image", "index", "seq", "t_capture", "results", "_gray")

    def __init__(self, image, index=0, seq=0, t_capture=0.0):
        self.image = image          # BGR uint8, H x W x 3. Treat as read-only.
        self.index = index          # laptop-side frame counter
        self.seq = seq              # Pi-side frame counter
        self.t_capture = t_capture  # Pi wall clock, seconds
        self.results = {}           # results of detectors that already ran on this frame
        self._gray = None

    @property
    def gray(self):
        """Grayscale copy, converted once and shared."""
        if self._gray is None:
            self._gray = cv2.cvtColor(self.image, cv2.COLOR_BGR2GRAY)
        return self._gray

    @property
    def width(self):
        return self.image.shape[1]

    @property
    def height(self):
        return self.image.shape[0]


class Detector:
    """Base class for one vision feature. Subclass, set `name`, implement `process`."""

    name = ""     # key of this detector's result; also its name on the command line
    order = 100   # lower runs first; later detectors can read frame.results[earlier.name]

    def setup(self, config):
        """Called once before the first frame with this detector's settings (a dict)."""

    def process(self, frame):
        """Return a JSON-serializable result for this frame, or None for nothing found."""
        raise NotImplementedError

    def annotate(self, image, result):
        """Optional: draw `result` onto `image` (BGR, modified in place) for the live view."""


def register(cls):
    """Class decorator: make a Detector available by its `name`."""
    if not cls.name:
        raise ValueError(f"{cls.__name__} needs a name")
    if REGISTRY.get(cls.name, cls) is not cls and REGISTRY[cls.name].__module__ != cls.__module__:
        raise ValueError(f"two detectors are named {cls.name!r}")
    REGISTRY[cls.name] = cls
    return cls


def discover():
    """Import every module in vision/detectors/ (names starting with '_' are skipped)."""
    from . import detectors as package

    for info in pkgutil.iter_modules(package.__path__):
        if not info.name.startswith("_"):
            importlib.import_module(f"{package.__name__}.{info.name}")
    return sorted(REGISTRY)


def load_detectors(names=None, config=None):
    """Instantiate detectors: all discovered ones, or just `names`, in run order."""
    available = discover()
    wanted = available if names is None else list(names)
    unknown = [name for name in wanted if name not in REGISTRY]
    if unknown:
        raise ValueError(f"unknown detector(s) {unknown}; available: {available}")
    config = config or {}
    instances = []
    for name in wanted:
        detector = REGISTRY[name]()
        detector.setup(dict(config.get(name, {})))
        instances.append(detector)
    return sorted(instances, key=lambda d: (d.order, d.name))


def run_detectors(detectors, frame):
    """Run each detector on `frame`. One failing detector does not stop the others."""
    detections, errors, timing = {}, {}, {}
    for detector in detectors:
        started = time.perf_counter()
        try:
            result = detector.process(frame)
        except Exception as exc:  # a plug-in bug must not take the stream down
            errors[detector.name] = f"{type(exc).__name__}: {exc}"
            result = None
        timing[detector.name] = round((time.perf_counter() - started) * 1000.0, 2)
        detections[detector.name] = result
        frame.results[detector.name] = result
    return detections, errors, timing


class VisionPipeline:
    """Decodes the newest frame from a FrameServer and runs the detectors on it."""

    def __init__(self, server, detectors, on_result=None):
        self.server = server
        self.detectors = list(detectors)
        self._subscribers = [on_result] if on_result else []
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._result = None
        self._image = None
        self._annotated = (0, None)  # (frame index, JPEG bytes)
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        return self

    def subscribe(self, callback):
        """`callback(result_dict)` runs on the pipeline thread after every frame."""
        self._subscribers.append(callback)

    def latest(self):
        """Result of the most recent frame (see docs/VISION.md), or None before the first."""
        with self._lock:
            return self._result

    def annotated_jpeg(self, quality=80):
        """(frame index, JPEG) of the newest frame with detections drawn; encoded on demand."""
        with self._lock:
            result, image = self._result, self._image
            cached_index, cached = self._annotated
        if result is None:
            return 0, None
        if cached_index == result["frame_index"]:
            return cached_index, cached
        canvas = image.copy()
        for detector in self.detectors:
            found = result["detections"].get(detector.name)
            if found is not None:
                try:
                    detector.annotate(canvas, found)
                except Exception:
                    pass  # drawing is cosmetic
        ok, encoded = cv2.imencode(".jpg", canvas, [cv2.IMWRITE_JPEG_QUALITY, quality])
        jpeg = encoded.tobytes() if ok else None
        with self._lock:
            self._annotated = (result["frame_index"], jpeg)
        return result["frame_index"], jpeg

    def _loop(self):
        index = 0
        while not self._stop.is_set():
            encoded = self.server.wait_next(index, timeout=0.5)
            if encoded is None:
                continue
            index = encoded.index
            started = time.perf_counter()
            image = None
            if encoded.fmt == protocol.FORMAT_JPEG:
                image = cv2.imdecode(np.frombuffer(encoded.data, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                continue
            frame = Frame(image, encoded.index, encoded.seq, encoded.t_capture)
            detections, errors, timing = run_detectors(self.detectors, frame)
            result = {
                "type": "vision",
                "frame_index": frame.index,
                "seq": frame.seq,
                "t_capture_s": frame.t_capture,
                "width_px": frame.width,
                "height_px": frame.height,
                "fps": self.server.stats()["fps"],
                "process_ms": round((time.perf_counter() - started) * 1000.0, 2),
                "timing_ms": timing,
                "detections": detections,
                "errors": errors,
            }
            with self._lock:
                self._result, self._image = result, image
            for callback in self._subscribers:
                try:
                    callback(result)
                except Exception:
                    pass  # a consumer bug must not take the stream down

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
