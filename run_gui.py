"""CLI launcher for the offline 3-tab 3D Anti-Drone GUI."""

from __future__ import annotations

import argparse
import json
import threading
import time
import webbrowser
from urllib.request import ProxyHandler, build_opener

from anti_drone.web.server import create_server, lan_addresses


def announce_ready(url: str, open_browser: bool, stop: threading.Event) -> None:
    """Open the UI only after this server answers a real, proxy-free request."""
    client = build_opener(ProxyHandler({}))
    deadline = time.monotonic() + 10
    while not stop.is_set():
        try:
            with client.open(f"{url}/api/state", timeout=1) as response:
                json.load(response)
            print(f"Simulator ready: {url}", flush=True)
            if open_browser and not webbrowser.open(url):
                print("Open the URL above in your browser.", flush=True)
            return
        except (OSError, ValueError):
            if time.monotonic() >= deadline:
                print("Local connection check failed. Copy the startup output when asking for help.", flush=True)
                return
            stop.wait(0.2)


def main() -> None:
    parser = argparse.ArgumentParser(description="Launch CCY4301 Offline 3D Anti-Drone GUI.")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8765, help="Bind port (default: 8765)")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    parser.add_argument("--lan", action="store_true", help="Allow an explicitly paired lab device on your private network")
    parser.add_argument(
        "--world",
        choices=("ny_i95",),
        default="ny_i95",
        help="Initial 3D geographic environment (default: ny_i95)",
    )
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error(f"--port must be between 0 and 65535 (got {args.port})")

    try:
        bind_host = "0.0.0.0" if args.lan else args.host
        server, controller = create_server(
            host=bind_host,
            port=args.port,
            start_live_pilot=True,
            lan_enabled=args.lan,
            default_world=args.world,
            clear_photos_on_start=True,
        )
    except OSError as error:
        parser.exit(1, f"Could not start the server: {error}\nTry --port 0 to use an available port.\n")
    port = server.server_address[1]
    browser_host = "127.0.0.1" if bind_host in ("0.0.0.0", "") else bind_host
    url = f"http://{browser_host}:{port}"
    stop = threading.Event()
    readiness = threading.Thread(target=announce_ready, args=(url, not args.no_browser, stop), daemon=True)
    print(f"Starting simulator at {url} [SIMULATION ONLY]", flush=True)
    print(f"Black-box session logs: {controller.logs_dir.resolve()}", flush=True)
    if args.lan:
        print("Paired lab mode: use the host screen to create a temporary pairing code.", flush=True)
        for address in lan_addresses():
            print(f"Second-device lab: http://{address}:{port}/lab.html", flush=True)
    readiness.start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        controller.shutdown()
        server.server_close()
        readiness.join(timeout=2)


if __name__ == "__main__":
    main()
