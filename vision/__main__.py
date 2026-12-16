"""Run the vision side on its own, without the planner or hitl_sim.py.

    python -m vision                       # listen on 127.0.0.1:5002, view on :8766
    python -m vision --tcp-host 0.0.0.0    # accept the Raspberry Pi
    python -m vision --detectors aruco     # run only these
    python -m vision --list                # print the detectors that were found

Feed it with `python tools/rslk_camera_client.py --demo` (or a webcam, a picture, the Pi).
"""

import argparse
import http.server
import json
import socketserver
import threading
import webbrowser

from . import DEFAULT_PORT, VisionService, load_config, web

PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>RSLK vision</title>
<style>body{font-family:system-ui,sans-serif;background:#0f172a;color:#f1f5f9;margin:16px}
img{max-width:100%;border:1px solid #334155;border-radius:8px;background:#000;min-height:120px}
pre{background:#1e293b;padding:10px;border-radius:8px;font-size:12px;overflow:auto}</style></head>
<body><h3>RSLK vision</h3><img src="/camera.mjpg" alt="waiting for the camera client">
<pre id="out">waiting for the camera client...</pre>
<script>setInterval(async()=>{try{const r=await fetch('/vision');
document.getElementById('out').textContent=JSON.stringify(await r.json(),null,1);}catch(e){}},500);
</script></body></html>"""


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser(prog="python -m vision", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tcp-host", default="127.0.0.1",
                        help="camera bind address; 0.0.0.0 for a Raspberry Pi (default: 127.0.0.1)")
    parser.add_argument("--camera-port", type=int, default=DEFAULT_PORT,
                        help=f"camera TCP port (default: {DEFAULT_PORT})")
    parser.add_argument("--port-http", type=int, default=8766, help="viewer port (default: 8766)")
    parser.add_argument("--detectors", help="comma-separated names (default: all found)")
    parser.add_argument("--config", help="per-detector settings JSON (default: vision/config.json)")
    parser.add_argument("--json", action="store_true", help="print one result line per frame")
    parser.add_argument("--list", action="store_true", help="list detectors and exit")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    if args.list:
        from .pipeline import discover
        print("\n".join(discover()))
        return

    names = [n.strip() for n in args.detectors.split(",") if n.strip()] if args.detectors else None
    service = VisionService(
        args.tcp_host, args.camera_port, names, load_config(args.config),
        on_result=(lambda result: print(json.dumps(result), flush=True)) if args.json else None,
        on_status=lambda text: print(text, flush=True),
    ).start()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            if web.handle(self, service):
                return
            if self.path in ("/", "/index.html"):
                body = PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)

    httpd = Server(("127.0.0.1", args.port_http), Handler)
    url = f"http://127.0.0.1:{args.port_http}"
    print(f"Detectors: {', '.join(service.detector_names) or 'none'}")
    print(f"Viewer: {url} (Ctrl+C to quit)")
    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        service.close()
        httpd.server_close()


if __name__ == "__main__":
    main()
