"""Laptop-side vision: receive camera frames from the Raspberry Pi and run detectors.

    Pi camera -> tools/rslk_camera_client.py == TCP :5002 ==> FrameServer
              -> VisionPipeline -> detectors in vision/detectors/ -> results

Typical use (this is what hitl_sim.py and `python -m vision` do):

    service = vision.VisionService(host="0.0.0.0").start()
    result = service.latest()                  # newest result dict, or None
    tags = service.detection("aruco")          # one detector's newest result
    service.subscribe(lambda result: ...)      # called after every frame

Importing this package needs only the standard library. OpenCV and NumPy are loaded
when a pipeline starts; without them frames are still received and can be viewed, but
no detector runs. Full description: docs/VISION.md.
"""

import json
import os

from . import protocol
from .receiver import EncodedFrame, FrameServer

DEFAULT_PORT = protocol.DEFAULT_PORT
DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")

_PIPELINE_NAMES = ("Detector", "Frame", "VisionPipeline", "register", "discover",
                   "load_detectors", "run_detectors", "REGISTRY")

__all__ = ["DEFAULT_PORT", "EncodedFrame", "FrameServer", "VisionService", "load_config",
           *_PIPELINE_NAMES]


def __getattr__(name):
    # Loaded on first use so that `import vision` works without OpenCV.
    if name in _PIPELINE_NAMES:
        from . import pipeline
        return getattr(pipeline, name)
    raise AttributeError(f"module 'vision' has no attribute {name!r}")


def load_config(path=None):
    """Per-detector settings: {"detector_name": {...}}. A missing file means defaults."""
    path = path or DEFAULT_CONFIG
    if not os.path.exists(path):
        return {}
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


class VisionService:
    """The frame server and the detector pipeline behind one object."""

    def __init__(self, host="127.0.0.1", port=DEFAULT_PORT, detectors=None, config=None,
                 on_result=None, on_status=None):
        self.server = FrameServer(host, port, on_status)
        self.pipeline = None
        self.warning = None           # why detectors are not running, if they are not
        self._detector_names = detectors
        self._config = config
        self._on_result = on_result
        self._on_status = on_status or (lambda text: None)

    def start(self):
        self.server.start()
        try:
            from . import pipeline
        except ImportError as exc:
            self.warning = (f"detectors disabled ({exc}); install with "
                            "pip install opencv-contrib-python numpy")
            self._on_status(self.warning)
            return self
        config = load_config() if self._config is None else self._config
        detectors = pipeline.load_detectors(self._detector_names, config)
        self.pipeline = pipeline.VisionPipeline(self.server, detectors, self._on_result).start()
        return self

    @property
    def port(self):
        return self.server.port

    @property
    def detector_names(self):
        return [d.name for d in self.pipeline.detectors] if self.pipeline else []

    def latest(self):
        """Newest result dict, or None (no frame yet, or detectors disabled)."""
        return self.pipeline.latest() if self.pipeline else None

    def detection(self, name):
        """Newest result of one detector, or None."""
        result = self.latest()
        return result["detections"].get(name) if result else None

    def subscribe(self, callback):
        if self.pipeline is None:
            raise RuntimeError(self.warning or "vision pipeline is not running")
        self.pipeline.subscribe(callback)

    def jpeg(self):
        """(frame index, JPEG bytes) for the live view: annotated if detectors run, else raw."""
        if self.pipeline is not None:
            return self.pipeline.annotated_jpeg()
        frame = self.server.latest()
        return (frame.index, frame.data) if frame else (0, None)

    def status(self):
        status = self.server.stats()
        status["detectors"] = self.detector_names
        status["warning"] = self.warning
        return status

    def close(self):
        if self.pipeline is not None:
            self.pipeline.close()
        self.server.close()
