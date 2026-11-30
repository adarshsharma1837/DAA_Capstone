"""
Web Server Entrypoint for Intelligent Courier Planning & Route Optimization System
Runs locally using Python's built-in http.server (zero external dependencies).

Usage:
    python app.py
Opens automatically at http://127.0.0.1:8000
"""

import json
import os
import webbrowser
import threading
from http.server import HTTPServer, SimpleHTTPRequestHandler
from courier_engine import execute_pipeline, run_multi_scale_benchmarks

PORT = 8000
BASE_DIR = os.path.dirname(os.path.abspath(__file__))


class CapstoneRequestHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=os.path.join(BASE_DIR, "static"), **kwargs)

    def _send_json(self, data, status=200):
        body = json.dumps(data).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/api/datasets":
            datasets = {}
            for name in ("small", "medium", "ncr_grid", "rush_hour", "large"):
                p = os.path.join(BASE_DIR, "datasets", f"{name}_dataset.json")
                if os.path.exists(p):
                    with open(p, "r", encoding="utf-8") as f:
                        datasets[name] = json.load(f)
            return self._send_json(datasets)

        if self.path == "/api/benchmark":
            return self._send_json({"benchmarks": run_multi_scale_benchmarks()})

        return super().do_GET()

    def do_POST(self):
        if self.path == "/api/plan":
            content_len = int(self.headers.get("Content-Length", 0))
            raw = self.rfile.read(content_len).decode("utf-8")
            try:
                payload = json.loads(raw)
                result = execute_pipeline(payload)
                return self._send_json(result)
            except Exception as exc:
                return self._send_json({"error": str(exc)}, status=400)

        self.send_error(404, "Endpoint not found")


if __name__ == "__main__":
    server = HTTPServer(("127.0.0.1", PORT), CapstoneRequestHandler)
    url = f"http://127.0.0.1:{PORT}"
    print("=" * 68)
    print("  VELOROUTE // INTELLIGENT COURIER OPTIMIZATION WEB PLATFORM")
    print(f"  Server running at: {url}")
    print("  Press Ctrl+C to stop.")
    print("=" * 68)
    threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nServer stopped.")
        server.server_close()
