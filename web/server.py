#!/usr/bin/env python3
"""Lightweight static server for Rusted Physics web studio and downloads."""

import http.server
import os
import socketserver
import sys

PORT = int(os.environ.get("PORT", sys.argv[1] if len(sys.argv) > 1 else "8088"))
ROOT = os.path.dirname(os.path.abspath(__file__))


class PhysicsHandler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {
        **http.server.SimpleHTTPRequestHandler.extensions_map,
        ".wasm": "application/wasm",
        ".js": "application/javascript; charset=utf-8",
        ".mjs": "application/javascript; charset=utf-8",
        ".svg": "image/svg+xml",
        ".apk": "application/vnd.android.package-archive",
        ".AppImage": "application/octet-stream",
        ".json": "application/json; charset=utf-8",
    }

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=ROOT, **kwargs)

    def end_headers(self):
        if self.path.startswith("/downloads/") and not self.path.endswith("/"):
            fname = os.path.basename(self.path.split("?", 1)[0])
            self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()


class ReusableThreadingServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


if __name__ == "__main__":
    with ReusableThreadingServer(("0.0.0.0", PORT), PhysicsHandler) as httpd:
        print(f"Serving Rusted Physics from {ROOT} on http://0.0.0.0:{PORT}", flush=True)
        httpd.serve_forever()
