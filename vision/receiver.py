"""Laptop-side TCP server for the Pi camera stream. Standard library only.

Keeps only the newest frame: a reader that falls behind skips frames instead of
queueing them, so detections are always about the most recent picture.
"""

import collections
import socket
import threading
import time
from dataclasses import dataclass

from . import protocol


@dataclass(frozen=True)
class EncodedFrame:
    index: int          # laptop-side counter; never resets while the server runs
    seq: int            # Pi-side counter; restarts when the camera client restarts
    t_capture: float    # Pi wall clock at capture, seconds
    t_received: float   # laptop time.monotonic() when the frame was complete
    fmt: int            # protocol.FORMAT_JPEG
    data: bytes         # the encoded image


class FrameServer:
    """Accepts one camera client at a time and exposes its latest frame."""

    def __init__(self, host="127.0.0.1", port=protocol.DEFAULT_PORT, on_status=None):
        self.host = host
        self.port = port
        self.on_status = on_status or (lambda text: None)
        self._stop = threading.Event()
        self._cond = threading.Condition()
        self._latest = None
        self._index = 0
        self._peer = None
        self._arrivals = collections.deque(maxlen=120)  # (monotonic time, bytes)
        self._listener = None
        self._client = None
        self._thread = None

    def start(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((self.host, self.port))
        listener.listen(1)
        listener.settimeout(0.5)
        self._listener = listener
        self.port = listener.getsockname()[1]
        self._thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._thread.start()
        self._publish_status()
        return self

    # ------------------------------------------------------------------ readers
    @property
    def closed(self):
        return self._stop.is_set()

    def latest(self):
        with self._cond:
            return self._latest

    def wait_next(self, after_index=0, timeout=None):
        """Newest frame with index > after_index, or None on timeout / shutdown."""
        with self._cond:
            self._cond.wait_for(
                lambda: self._stop.is_set()
                or (self._latest is not None and self._latest.index > after_index),
                timeout,
            )
            frame = self._latest
        if frame is None or frame.index <= after_index:
            return None
        return frame

    def stats(self):
        with self._cond:
            arrivals = list(self._arrivals)
            peer = self._peer
            frames = self._index
        now = time.monotonic()
        recent = [(t, n) for t, n in arrivals if now - t <= 2.0]
        fps = kbps = 0.0
        if len(recent) > 1:
            span = max(1e-3, recent[-1][0] - recent[0][0])
            fps = (len(recent) - 1) / span
            kbps = sum(n for _, n in recent[1:]) * 8 / 1000.0 / span
        return {"connected": peer is not None, "peer": peer, "frames": frames,
                "fps": round(fps, 1), "kbit_per_s": round(kbps, 1), "port": self.port}

    # ----------------------------------------------------------------- internals
    def _publish_status(self):
        self.on_status(f"camera TCP {self.host}:{self.port} - {self._peer or 'waiting'}")

    def _recv_exact(self, sock, size):
        buffer = bytearray(size)
        view = memoryview(buffer)
        got = 0
        while got < size:
            if self._stop.is_set():
                return None
            try:
                count = sock.recv_into(view[got:])
            except socket.timeout:
                continue
            if count == 0:
                return None
            got += count
        return bytes(buffer)

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                client, address = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            client.settimeout(0.5)
            with self._cond:
                self._client = client
                self._peer = f"{address[0]}:{address[1]}"
            self._publish_status()
            try:
                self._read_frames(client)
            except (OSError, protocol.ProtocolError) as exc:
                if not self._stop.is_set():
                    self.on_status(f"camera stream dropped: {exc}")
            finally:
                with self._cond:
                    self._client = None
                    self._peer = None
                try:
                    client.close()
                except OSError:
                    pass
                if not self._stop.is_set():
                    self._publish_status()

    def _read_frames(self, client):
        while not self._stop.is_set():
            header = self._recv_exact(client, protocol.HEADER.size)
            if header is None:
                return
            fmt, seq, t_capture, length = protocol.unpack_header(header)
            data = self._recv_exact(client, length)
            if data is None:
                return
            now = time.monotonic()
            with self._cond:
                self._index += 1
                self._latest = EncodedFrame(self._index, seq, t_capture, now, fmt, data)
                self._arrivals.append((now, length))
                self._cond.notify_all()

    def close(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
            client = self._client
        for sock in (self._listener, client):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        if self._thread is not None:
            self._thread.join(timeout=1.5)
