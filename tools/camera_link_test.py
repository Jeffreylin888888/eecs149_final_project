#!/usr/bin/env python3
"""Live test of the camera link: Raspberry Pi camera -> laptop, through `vision/`.

Run on the laptop, from the repository root. One command starts the receiver here,
starts the camera client on the Pi over SSH, measures the stream and prints PASS or FAIL:

  python tools/camera_link_test.py --pi USER@PI_ADDRESS

Nothing has to be copied to the Pi: the current tools/rslk_camera_client.py is sent to
its `python3` over the SSH session. Frames come back through an SSH reverse tunnel, so
this works when the Pi cannot reach the laptop directly (campus Wi-Fi, firewall). To
test the direct TCP path that the demo uses, add `--laptop-ip ADDRESS_THE_PI_CAN_REACH`.

  --source PATH      on the Pi, replay a picture instead of the camera (link-only test)
  --view             after the test, keep streaming and open the live view in a browser
  (no --pi)          only listen; start the client yourself on the Pi

The Pi needs python3-picamera2 for the camera; a replayed .jpg needs nothing. SSH asks
for the password in this terminal unless a key is installed. Exit code 0 = PASS.

This is a hardware check, not part of the offline suite; its logic is tested offline in
tests/test_vision_link.py.
"""

import argparse
import http.server
import os
import statistics
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO not in sys.path:
    sys.path.insert(0, REPO)

import vision  # noqa: E402
from vision import web  # noqa: E402

CLIENT_PATH = os.path.join(REPO, "tools", "rslk_camera_client.py")


def measure(service, seconds, connect_timeout=30.0, should_abort=lambda: False):
    """Wait for the first frame, then watch the stream for `seconds`. Returns a report dict."""
    server = service.server
    report = {"frames": 0, "problems": []}
    deadline = time.monotonic() + connect_timeout
    first = None
    while first is None and time.monotonic() < deadline and not should_abort():
        first = server.wait_next(0, timeout=0.25)
    if first is None:
        report["problems"].append("no frame arrived" if not should_abort()
                                  else "the camera client stopped before sending a frame")
        return report

    started = time.monotonic()
    frames = [first]
    while time.monotonic() - started < seconds and not should_abort():
        frame = server.wait_next(frames[-1].index, timeout=0.5)
        if frame is not None:
            frames.append(frame)
    elapsed = max(time.monotonic() - started, 1e-6)

    # The receiver keeps only the newest frame, so count by index, not by what we saw.
    received = frames[-1].index - frames[0].index + 1
    sizes = [len(f.data) for f in frames]
    report.update(
        frames=received,
        seconds=elapsed,
        fps=(received - 1) / elapsed,
        frame_kB=statistics.mean(sizes) / 1024.0,
        mbit_per_s=statistics.mean(sizes) * (received - 1) * 8 / elapsed / 1e6,
        stalled=time.monotonic() - frames[-1].t_received > 2.0,
        last_jpeg=frames[-1].data,
    )
    # Pi clock minus laptop clock is unknown, so this is only meaningful with NTP on both.
    # t_received is on the monotonic clock; shift it to wall time to compare with t_capture.
    wall_offset = time.time() - time.monotonic()
    delays = [f.t_received + wall_offset - f.t_capture for f in frames]
    report["delay_ms"] = statistics.median(delays) * 1000.0
    if any(f.data[:2] != b"\xff\xd8" or f.data[-2:] != b"\xff\xd9" for f in frames):
        report["problems"].append("a frame is not a complete JPEG")
    if report["stalled"]:
        report["problems"].append("the stream stopped during the test")

    result = service.latest()
    if service.pipeline is None:
        report["decoded"] = None  # no OpenCV on this laptop: frames were not decoded
    elif result is None:
        report["decoded"] = False
        report["problems"].append("frames arrived but none could be decoded")
    else:
        report["decoded"] = True
        report["size_px"] = (result["width_px"], result["height_px"])
        report["process_ms"] = result["process_ms"]
        report["detections"] = result["detections"]
        for name, error in result["errors"].items():
            report["problems"].append(f"detector {name} failed: {error}")
    return report


def print_report(report, min_fps):
    if report["frames"]:
        print(f"  frames      {report['frames']} in {report['seconds']:.1f} s "
              f"= {report['fps']:.1f} frames/s")
        print(f"  size        {report['frame_kB']:.1f} kB/frame, {report['mbit_per_s']:.2f} Mbit/s")
        if report.get("decoded"):
            width, height = report["size_px"]
            print(f"  picture     {width} x {height} px, decoded and processed in "
                  f"{report['process_ms']:.1f} ms")
            for name, value in report["detections"].items():
                print(f"  {name:<11} {value if value is not None else 'nothing found'}")
        elif report.get("decoded") is None:
            print("  picture     not decoded (no OpenCV on this computer)")
        if -50.0 <= report["delay_ms"] <= 2000.0:
            print(f"  delay       about {report['delay_ms']:.0f} ms capture to laptop "
                  "(assumes both clocks are synced)")
        else:
            print("  delay       not measured (Pi and laptop clocks differ by "
                  f"{abs(report['delay_ms']) / 1000.0:.1f} s)")
        if report["fps"] < min_fps:
            report["problems"].append(f"{report['fps']:.1f} frames/s is below the "
                                      f"required {min_fps:g}")
    for problem in report["problems"]:
        print(f"  PROBLEM     {problem}")
    passed = not report["problems"]
    print("PASS" if passed else "FAIL")
    return passed


def start_pi_client(args):
    """Run the camera client on the Pi over SSH, fed from this checkout. Returns Popen."""
    host = args.laptop_ip or "127.0.0.1"
    remote = ["python3", "-u", "-", "--host", host, "--camera-port", str(args.camera_port),
              "--source", args.source, "--width", str(args.width), "--height", str(args.height),
              "--fps", f"{args.fps:g}", "--quality", str(args.quality),
              # Stops the client on the Pi when this test (and its tunnel) goes away.
              "--give-up-after", "8", "--verbose"]
    command = ["ssh", "-o", "ConnectTimeout=15", "-o", "ServerAliveInterval=5"]
    if not args.laptop_ip:
        command += ["-o", "ExitOnForwardFailure=yes",
                    "-R", f"{args.camera_port}:127.0.0.1:{args.camera_port}"]
    command += [args.pi, " ".join(remote)]
    with open(CLIENT_PATH, "rb") as script:
        process = subprocess.Popen(command, stdin=script, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT)

    def relay():
        for line in process.stdout:
            print("  pi| " + line.decode("utf-8", "replace").rstrip(), flush=True)

    threading.Thread(target=relay, daemon=True).start()
    return process


def serve_view(service, port):
    from vision.__main__ import PAGE, Server

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            if web.handle(self, service):
                return
            body = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    httpd = Server(("127.0.0.1", port), Handler)
    url = f"http://127.0.0.1:{port}"
    print(f"Live view: {url} (Ctrl+C to quit)")
    threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pi", metavar="USER@HOST",
                        help="start the camera client on this Pi over SSH")
    parser.add_argument("--laptop-ip", metavar="ADDRESS",
                        help="have the Pi connect straight to this address instead of "
                             "through the SSH tunnel")
    parser.add_argument("--camera-port", type=int, default=vision.DEFAULT_PORT)
    parser.add_argument("--source", default="pi",
                        help="what the Pi sends: pi (camera) or a picture/folder path on "
                             "the Pi (default: pi)")
    parser.add_argument("--seconds", type=float, default=10.0, help="how long to measure")
    parser.add_argument("--min-fps", type=float, default=5.0, help="slower than this fails")
    parser.add_argument("--connect-timeout", type=float, default=45.0,
                        help="how long to wait for the first frame")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument("--quality", type=int, default=80)
    parser.add_argument("--detectors", help="comma-separated names (default: all found)")
    parser.add_argument("--snapshot", metavar="FILE",
                        help="where to save the last frame (default: the temp folder)")
    parser.add_argument("--view", action="store_true",
                        help="after the test, keep streaming and open the live view")
    parser.add_argument("--port-http", type=int, default=8766, help="live view port")
    args = parser.parse_args(argv)

    listen_everywhere = bool(args.laptop_ip) or not args.pi
    names = [n.strip() for n in args.detectors.split(",") if n.strip()] if args.detectors else None
    service = vision.VisionService("0.0.0.0" if listen_everywhere else "127.0.0.1",
                                   args.camera_port, names).start()
    print(f"Listening for the camera on port {service.port}; "
          f"detectors: {', '.join(service.detector_names) or 'none'}")
    process = None
    try:
        if args.pi:
            route = f"directly to {args.laptop_ip}" if args.laptop_ip else "through the SSH tunnel"
            print(f"Starting the camera client on {args.pi} ({args.source}), {route}...")
            process = start_pi_client(args)
        else:
            print("Start the client on the Pi: python3 rslk_camera_client.py --host LAPTOP_IP")
        report = measure(service, args.seconds, args.connect_timeout,
                         should_abort=lambda: process is not None and process.poll() is not None)
        if report.get("last_jpeg"):
            path = args.snapshot or os.path.join(tempfile.gettempdir(), "camera_link_test.jpg")
            with open(path, "wb") as handle:
                handle.write(report["last_jpeg"])
            print(f"  snapshot    {path}")
        passed = print_report(report, args.min_fps)
        if args.view and report["frames"]:
            serve_view(service, args.port_http)
        return 0 if passed else 1
    except KeyboardInterrupt:
        return 130
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
        service.close()


if __name__ == "__main__":
    sys.exit(main())
