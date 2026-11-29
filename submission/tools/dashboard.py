#!/usr/bin/env python3
"""Live benchmark dashboard, served from this computer.

    python tools/run_suite.py --seeds 1-20   # starts this server and opens the page
    python tools/dashboard.py          # or start it by hand: opens http://127.0.0.1:8000
    python tools/dashboard.py --stop   # stop a dashboard running in the background

The page watches results/live/ (written by run_suite.py after every finished
run) and redraws within about two seconds, so a benchmark run fills the
dashboard in while it is still going, and it keeps showing the last run.
Standard library only; works offline.

Options:
    --port 8000          port to serve on
    --host 127.0.0.1     use 0.0.0.0 to let other devices on the network view it
    --live-dir PATH      folder written by run_suite.py (default: results/live)
    --no-browser         do not open a browser tab
    --stop               stop the dashboard running on --port
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import urllib.request
import webbrowser
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
PAGE = HERE / "dashboard" / "index.html"
DATA_FILES = {
    "/data/runs.csv": ("runs.csv", "text/csv; charset=utf-8"),
    "/data/validation.csv": ("validation.csv", "text/csv; charset=utf-8"),
    "/data/status.json": ("status.json", "application/json; charset=utf-8"),
}


class DashboardHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, live_dir: Path, **kwargs):
        self.live_dir = live_dir
        super().__init__(*args, **kwargs)

    def do_GET(self) -> None:
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            if not PAGE.exists():
                msg = f"Dashboard page not found: {PAGE}\nStop this server with: python tools/dashboard.py --stop"
                return self._send(msg.encode(), "text/plain; charset=utf-8", status=500)
            return self._send(PAGE.read_bytes(), "text/html; charset=utf-8")
        if path == "/api/info":
            # Lets run_suite.py tell whether this server serves the same folders it writes to.
            info = {"page": str(PAGE), "live_dir": str(self.live_dir)}
            return self._send(json.dumps(info).encode(), "application/json; charset=utf-8")
        if path == "/api/version":
            # A cheap fingerprint of the result files: the page refetches only when it changes.
            stamps = {}
            for name, _ in DATA_FILES.values():
                f = self.live_dir / name
                stamps[name] = f.stat().st_mtime_ns if f.exists() else None
            return self._send(json.dumps(stamps).encode(), "application/json; charset=utf-8")
        if path in DATA_FILES:
            name, ctype = DATA_FILES[path]
            f = self.live_dir / name
            if f.exists():
                return self._send(f.read_bytes(), ctype)
            return self._send(b"", ctype, status=404)
        self._send(b"Not found", "text/plain; charset=utf-8", status=404)

    def do_POST(self) -> None:
        # Shutdown is only accepted from this computer (python tools/dashboard.py --stop).
        if self.path == "/api/shutdown" and self.client_address[0] in ("127.0.0.1", "::1"):
            self._send(b"stopping", "text/plain; charset=utf-8")
            threading.Thread(target=self.server.shutdown, daemon=True).start()
            return
        self._send(b"Not found", "text/plain; charset=utf-8", status=404)

    def _send(self, body: bytes, ctype: str, status: int = 200) -> None:
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args) -> None:   # keep the console quiet (the page polls)
        pass


class DashboardServer(ThreadingHTTPServer):
    # On Windows, SO_REUSEADDR lets a second server bind a port another process is
    # already serving, and the old one keeps answering. Fail loudly instead.
    allow_reuse_address = os.name != "nt"
    allow_reuse_port = False


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--live-dir", default=str(HERE.parent / "results" / "live"))
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--stop", action="store_true")
    args = p.parse_args()

    if args.stop:
        try:
            req = urllib.request.Request(f"http://127.0.0.1:{args.port}/api/shutdown", data=b"", method="POST")
            urllib.request.urlopen(req, timeout=2).read()
            print(f"Stopped the dashboard on port {args.port}.")
            return 0
        except Exception:
            print(f"No dashboard is running on port {args.port}.")
            return 1

    live_dir = Path(args.live_dir).resolve()
    handler = partial(DashboardHandler, live_dir=live_dir)
    try:
        server = DashboardServer((args.host, args.port), handler)
    except OSError as exc:
        print(f"error: cannot listen on {args.host}:{args.port} ({exc}); try --port 8001", file=sys.stderr)
        return 2
    url = f"http://{'127.0.0.1' if args.host in ('0.0.0.0', '') else args.host}:{args.port}/"
    print(f"Live dashboard at {url}  (watching {live_dir})")
    print("Run the benchmark in another terminal; press Ctrl+C here to stop.")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
