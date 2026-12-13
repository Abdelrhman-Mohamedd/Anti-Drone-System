"""CLI runner for the Phone-as-UAV live showcase (BLE, USB WebSocket, or Emulator).

Examples:
  python3 run_phone_live.py --transport emulator --act replay --seed 1000 --fast
  python3 run_phone_live.py --transport emulator --act unauth_off --seed 1000 --fast
  python3 run_phone_live.py --transport emulator --act unauth_on --seed 1000 --fast
  python3 run_phone_live.py --transport ws --act replay --allow-name SamsungPhone --token demo123
  python3 run_phone_live.py --transport ble --act replay --allow-addr AA:BB:CC:DD:EE:FF --token demo123
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Optional

from anti_drone.phone_bridge.allowlist import DeviceAllowlist
from anti_drone.phone_bridge.demo_scenario import VALID_ACTS
from anti_drone.phone_bridge.runner import PhoneLiveRunner, ViewerLivePublisher
from anti_drone.phone_bridge.showcase import act_to_code
from anti_drone.phone_bridge.transports import (
    AutoPhoneTransport,
    BlePhoneTransport,
    EmulatorPhoneTransport,
    WebSocketPhoneTransport,
)


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="AERIS Phone-as-UAV Live Runner [SIMULATED — Offline Software Effects Only]"
    )
    parser.add_argument(
        "--transport",
        choices=("emulator", "auto", "ws", "ble"),
        default="emulator",
        help="Plain data transport between phone and laptop (default: emulator; auto = USB WS + BLE)",
    )
    parser.add_argument(
        "--act",
        choices=VALID_ACTS,
        default="replay",
        help="Showcase act to run (replay | unauth_off | unauth_on)",
    )
    parser.add_argument("--seed", type=int, default=1000, help="Deterministic simulation seed (default: 1000)")
    parser.add_argument(
        "--allow-name",
        action="append",
        default=[],
        help="Allowlisted phone BLE/WS device name (primary for Android; MAC rotates)",
    )
    parser.add_argument(
        "--allow-addr",
        action="append",
        default=[],
        help="Optional allowlisted BLE MAC address (not recommended on Android due to RPA rotation)",
    )
    parser.add_argument("--token", default="", help="Shared session token verified in HELLO frame")
    parser.add_argument("--ws-port", type=int, default=8766, help="Loopback port for USB adb-reverse WS transport")
    parser.add_argument("--viewer-ws-port", type=int, default=0, help="Optional loopback WS port for 3D viewer live feed")
    parser.add_argument("--log-out", default="", help="Output JSONL log path (default: runs/phone_live_<act>_seed<seed>.jsonl)")
    parser.add_argument("--fast", action="store_true", help="Disable wall-clock pacing (run as fast as possible)")
    args = parser.parse_args(argv)

    allowlist = DeviceAllowlist.from_config(
        addresses=args.allow_addr,
        names=args.allow_name,
        shared_token=args.token,
    )
    act_code = act_to_code(args.act)

    if args.transport == "emulator":
        transport = EmulatorPhoneTransport(act=args.act)
    elif args.transport == "auto":
        transport = AutoPhoneTransport(
            allowlist=allowlist,
            act_code=act_code,
            ws_host="127.0.0.1",
            ws_port=args.ws_port,
        )
    elif args.transport == "ws":
        transport = WebSocketPhoneTransport(
            host="127.0.0.1",
            port=args.ws_port,
            allowlist=allowlist,
            act_code=act_code,
        )
    else:
        transport = BlePhoneTransport(allowlist=allowlist, act_code=act_code)

    log_path = (
        Path(args.log_out)
        if args.log_out
        else Path("runs") / f"phone_live_{args.act}_seed{args.seed}.jsonl"
    )
    viewer_pub = ViewerLivePublisher(host="127.0.0.1", port=args.viewer_ws_port) if args.viewer_ws_port > 0 else None

    runner = PhoneLiveRunner(
        transport=transport,
        act=args.act,
        seed=args.seed,
        realtime=not args.fast,
        log_path=log_path,
        viewer_publisher=viewer_pub,
    )
    print(f"[SIMULATED] Starting AERIS phone-live act={args.act} transport={args.transport} seed={args.seed}", flush=True)
    result = runner.run()
    print(json.dumps(result.to_dict(), indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
