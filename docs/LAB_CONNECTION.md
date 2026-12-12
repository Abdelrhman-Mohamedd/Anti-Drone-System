# Paired classroom lab

AERIS models **three synthetic cyber effects inside the simulator**: GPS spoofing (incorrect GPS position),
communication loss / DoS, and replay of old simulated commands. The second device operates this
software model; it does not attack a drone, radio, GNSS receiver, or another network service.

## Start the host

Run `Start-Anti-Drone.cmd` or `python run_gui.py` for a single computer. To demonstrate an effect
from a second device on the same trusted private Wi-Fi/LAN, launch **Start-Paired-Lab.cmd** or:

```powershell
python run_gui.py --lan --port 8765
```

Or pass `--lan` to `Start-Anti-Drone.cmd`. `--lan` binds this simulator to local interfaces.
The default remains `127.0.0.1` and does not accept a second computer. Do not forward the port
on a router or publish the lab to the Internet. No firewall settings are changed automatically.

Open the host page at `http://127.0.0.1:8765/`, navigate to **05 Lab & Settings**, and click
**Pair another device** to generate a temporary pairing key.
The host displays a lab URL such as `http://192.168.1.20:8765/lab.html` and a temporary key.
Open that URL on the second device and paste the key into its pairing field. A pairing lasts
15 minutes. Creating another key immediately invalidates the previous key. Click
**Disconnect / Revoke** on the host to revoke access and stop any active synthetic effect.

The direct connection uses HTTP on the private LAN, so use only a trusted classroom network.
The temporary key is a session credential: share it only with the demonstration partner.

## Demonstrate an effect

1. In **01 Flight Studio** on the host, pick a validated start location and click **Start Manual Flight**
   (or click **Run guided imagery mission**).
2. On the paired device (`/lab.html`), choose **GPS Spoofing**, **Communication Loss / DoS**, or **Replay Attack**.
3. Pick a preset or configure the duration, core settings, and any expandable Advanced parameters.
   Presets and edits never launch an effect automatically.
4. Click **1. Arm**. The host checks target authorization and physical safety envelope limits,
   rejecting an authorized/friendly target or an active safety breach. The automatic physical safety
   stop is always enabled for paired devices.
5. Click **2. Apply** and watch the host's 3D scene, 3D tracking map, **03 Live Monitor** timeline,
   charts, and event log.
6. Click **Stop** to restore the simulated information path without resetting flight time or position.
   Use **04 Results** or **05 Lab & Settings** on the host for fixed-seed benchmark comparisons.

Changing parameters after arming immediately invalidates arming and requires clicking **1. Arm** again.
Pairing does not grant remote flight controls, start-location changes, host configuration, bulk evaluation,
or exports. Manual controller input expires after 0.6 seconds without a fresh input packet, releasing the
sticks after a lost page or controller connection; autonomous simulation does not depend on that heartbeat.

## Integration contract

All request bodies are JSON objects. A mutation has a 64 KiB maximum and finite numbers only.
An Origin header, when present, must match this server's HTTP origin. Host headers must name
an actual local simulator address. Forwarded client address headers grant no privileges.

Host-only endpoints (actual loopback client, not a forwarded header):

- `GET /api/lab/status`: `{lan_enabled, paired, expires_in_s, port, urls}`. No key is returned.
- `POST /api/lab/pair` with `{}`: enables/rotates a 15-minute session and returns
  `{ok, token, lan_enabled, paired, expires_in_s, port, urls}`. `urls` end in `/lab.html`.
  Returns HTTP 400 with an instruction to restart using `--lan` if LAN mode is disabled.
- `POST /api/lab/disable` with `{}`: revokes the key and stops the current synthetic effect.

Paired endpoints require `X-Aeris-Lab-Token: <key>` or `Authorization: Bearer <key>`.
Tokens in query strings are never accepted. Both endpoints work from the host as well for
local UI verification, but they always require a valid key.

- `GET /api/lab/state`: returns the same simulated state shape as host `GET /api/state`
  (including `session_started`, `start_location_selected`, `start_location`, `armed_attack`,
  geographic coordinates `p_reference_geo` / `p_reported_geo`, and realistic `ekf`, `rf`,
  `tracker`, and 4S LiPo battery telemetry). Paired actions are recorded in the host's
  black-box session logs (`results/logs/`) with pairing tokens automatically redacted.
- `POST /api/lab/attack`: `{action, attack_type, ...parameters}`. Actions are `configure`,
  `authorize_arm`, `launch`, and `stop`. Only `gnss_spoofing`, `comms_dos`, and `replay` are
  supported. A successful response is `{ok, state}`, with `reason` when a decision is blocked.
  Safety/arming rejection is HTTP 200 with `ok:false`; validation errors (including trying to
  configure or arm while an effect is already active) return HTTP 400, and bodies above the
  64 KiB request limit return HTTP 413.

Allowed parameters: duration `0.5–120 s`; GPS east/north biases `-100–100 m`, vertical bias
`-40–40 m`, `spoof_mode` (`step`/`ramp`), `spoof_ramp_s` (`0.5–30 s`); simulated packet drop
`0–1`, latency `0–10 s`, `dos_blackout` boolean; replay history window `1–30 s`;
`auto_safety_abort` must stay `true`.
Read requests are limited to 30 per second and effect mutations to 10 per second per paired
session. HTTP 401 means missing/revoked/expired pairing; HTTP 403 means a host-only operation
or invalid origin/host; HTTP 429 means retry after one second.

## Verification limits

Automated integration tests exercise pairing, expiry, rotation/revocation, role separation,
strict arming and parameter-match gating, `spoof_ramp_s`, live launch/stop without resetting time,
invalid input, rate limits, origin/host checks, and pilot-input expiry on one machine. A physical
second-device demonstration has **not** been tested across two separate laptops here and still
requires both devices to be on the same private LAN and permitted by the host's existing firewall policy.
