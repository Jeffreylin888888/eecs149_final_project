"""HTTP helpers for showing the camera in a browser. Standard library only.

Shared by hitl_sim.py and `python -m vision`. Each function takes a
http.server.BaseHTTPRequestHandler and a VisionService and returns True if it handled
the request path:

    /camera.mjpg   live view (multipart JPEG stream), detections drawn if detectors run
    /camera.jpg    one picture
    /vision        newest result and link status as JSON
"""

import json
import time

BOUNDARY = "rslkframe"


def handle(handler, service):
    path = handler.path.split("?", 1)[0]
    if path == "/camera.mjpg":
        _mjpeg(handler, service)
    elif path == "/camera.jpg":
        _jpeg(handler, service)
    elif path == "/vision":
        body = json.dumps({"status": service.status(), "result": service.latest()}).encode("utf-8")
        _send(handler, 200, "application/json", body)
    else:
        return False
    return True


def _send(handler, code, content_type, body):
    handler.send_response(code)
    handler.send_header("Content-Type", content_type)
    handler.send_header("Content-Length", str(len(body)))
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    handler.wfile.write(body)


def _jpeg(handler, service):
    _index, jpeg = service.jpeg()
    if jpeg is None:
        _send(handler, 503, "text/plain", b"no camera frame yet")
    else:
        _send(handler, 200, "image/jpeg", jpeg)


def _mjpeg(handler, service):
    handler.send_response(200)
    handler.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    sent = 0
    try:
        while not service.server.closed:
            # Block until the camera delivers a newer frame, then encode it once.
            if service.server.wait_next(sent, timeout=1.0) is None:
                continue
            index, jpeg = service.jpeg()
            if jpeg is None or index <= sent:
                time.sleep(0.01)  # frame received but not processed yet
                continue
            sent = index
            handler.wfile.write(
                f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
                f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii") + jpeg + b"\r\n"
            )
            handler.wfile.flush()
    except (BrokenPipeError, ConnectionError, OSError):
        pass  # the browser closed the view
