#!/usr/bin/env python3
"""Multi-threaded local HTTP server with no-store headers for rroute live viewer."""
from __future__ import annotations

import functools
import pathlib
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer


class NoCacheHandler(SimpleHTTPRequestHandler):
    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        self.send_header("Pragma", "no-cache")
        self.send_header("Expires", "0")
        super().end_headers()

    def copyfile(self, source, outputfile) -> None:
        try:
            super().copyfile(source, outputfile)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def handle(self) -> None:
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, fmt: str, *args) -> None:
        # Suppress noisy 250ms polling access logs
        pass


def main() -> None:
    root = pathlib.Path(__file__).resolve().parents[3]
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    handler = functools.partial(NoCacheHandler, directory=str(root))
    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer(("127.0.0.1", port), handler)
    print(
        f"Serving rroute viewer on http://127.0.0.1:{port}/hw/tools/rroute/viewer.html (root={root})",
        flush=True,
    )
    server.serve_forever()


if __name__ == "__main__":
    main()
