"""CLI launcher for the offline 3-tab 3D Anti-Drone GUI."""

from __future__ import annotations

import argparse
import threading
import webbrowser

from anti_drone.web.server import run_server


def main() -> None:
    parser = argparse.ArgumentParser(description="Launch CCY4301 Offline 3D Anti-Drone GUI.")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8765, help="Bind port (default: 8765)")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = parser.parse_args()

    if not args.no_browser:
        threading.Timer(0.8, lambda: webbrowser.open(f"http://{args.host}:{args.port}")).start()
    run_server(host=args.host, port=args.port)


if __name__ == "__main__":
    main()
