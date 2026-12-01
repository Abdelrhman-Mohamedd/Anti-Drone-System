# CCY4301 Group Presentation Slide Outline & 10–15 Minute Live Demo Script

**Course:** CCY4301 — Cyber Physical Systems Security (Fall 2026 — AAST Smart Village, Dr. Ashraf Samy)  
**Project:** AERIS — Cyberattack-Based Anti-Drone System (Port Said Offline 3D Flight Lab)  
**Total Target Duration:** `12–14 minutes` (`~7 min` slides + `~5–6 min` live closed-loop demo following **PDF §11**)

> **Presentation Rule Reminder:** State clearly on Slide 1 and during the demo that **all flights, cyber effects, and numbers are 100% offline software-simulated (`[SIMULATED ONLY]`)** with zero RF/GNSS hardware or real UAV targeting.

---

## Part A — 12-Slide Presentation Deck Outline (`~7 Minutes`)

### Slide 1 — Title & Academic Safety Framing (`0:00–0:35`)
- **Title:** *Cyberattack-Based Anti-Drone System: Simulation of Cyber Effects & Mission-Disruption Assessment*
- **Subtitle:** AERIS — Offline 6-DoF Port Said CPS Flight Lab | CCY4301 — Dr. Ashraf Samy
- **Visual:** Hero render (`anti_drone/web/static/assets/drone.png`) + screenshot of `01 Flight Studio` (3D WebGL Port Said + 3D Tracking Map).
- **Key Callout Banner:** `SIMULATION ONLY — Offline Synthetic CPS Model (No Real UAVs, RF Jammers, or GNSS Spoofers)`.

### Slide 2 — Problem Statement: Defensive Counter-UAV vs. Physical Safety (`0:35–1:15`)
- Unauthorized UAVs approaching restricted industrial/coastal sites threaten security, but kinetic interception risks falling debris and building strikes.
- **Core CPS Question:** How do simulated cyber effects on a target UAV's *navigation*, *communication*, or *command* channels disrupt its mission—and when do they create unintended physical hazards?
- **Key Distinction:** Unlike passive intrusion detection on a friendly drone, here the simulated cyber effect is the **defensive tool**, gated by strict authorization and physical safety checks.

### Slide 3 — Restricted-Area Protection Scenario (`1:15–1:55`)
- **Site:** Offline OpenStreetMap reconstruction of Port Said (`31.265° N, 32.302° E`) with a fictional `118×118 m` research compound (`5` campus structures + `711` surrounding city footprints).
- **Separated Boundaries:**
  - **Inner Protected Zone (Security):** `100×100 m`, `z ≤ 55 m` around courtyard `(0, 0, 18) m`.
  - **Outer Safety Envelope (Physical Safety):** `300×300 m`, `2 m ≤ z ≤ 60 m`, tilt `≤ 35°`, descent `≤ 4 m/s`, obstacle clearance `≥ 2.0 m`.
- **Unauthorized Mission:** Fly `(-125, -90, 22) → (0, 0, 18) m`, align precisely over the green `H` helipad, and descend smoothly to touch down at `(0, 0, 0) m` within `120 s`.
- **Defender Success:** `outcome != completed` **AND** `safety_breach == False` (*Safe Disruption*).

### Slide 4 — Target UAV as a 6-DoF Cyber-Physical System (`1:55–2:40`)
- **5 CPS Subsystems:**
  1. **Actuation:** 6-DoF Newton–Euler quadrotor (`1.4 kg`, 4-motor Quad-X mixer, `35 ms` ESC spin-up lag, turbulent wind).
  2. **Sensing:** Simulated GNSS + inertial velocity/attitude readings.
  3. **Navigation:** Complementary filter ($\alpha = 0.72$) producing `p_reported(k)`.
  4. **Communication:** Sequenced, timestamped C2 packets (`WAYPOINT_TARGET` or live `PILOT_VEL`).
  5. **Control:** Cascaded PID + onboard `2 s` Hover and `5 s` Return-to-Home (`RTH`) link-loss failsafes.

### Slide 5 — System Architecture: Five Required Modules (`2:40–3:20`)
- **Visual:** Architecture Block Diagram #1 from [diagrams.md](diagrams.md).
- Walk left-to-right through the **5 PDF §4 modules**:
  1. `Target UAV Simulator` (`p_reference` ground truth vs. `p_reported` estimate)
  2. `Cyberattack-Effect Simulator` (closed-loop in-path transforms—never display-only!)
  3. `Monitoring Module` ($e(k) = \|p_{\text{rep}} - p_{\text{ref}}\|$, packet loss, message age)
  4. `Counter-UAV Decision Module` (Phase 1 Auth/Safety Gate + Phase 2 Verification & Auto-Abort)
  5. `Safety & Evaluation Module` (Boundary separation + Monte Carlo metrics)

### Slide 6 — Modeled Cyberattack Scenarios (`3:20–4:15`)
- **Visual:** Compact 4-row table + Flowcharts #3–#6 from [diagrams.md](diagrams.md).
  - **GNSS Spoofing:** Step/ramp bias $\Delta p \to$ controller pulls physical UAV in $-\Delta p$ (`diverted`, high $e(k)$).
  - **Comms DoS / Jamming:** Packet drop, latency, or blackout $\to$ `2 s` Hover $\to$ `5 s` RTH (`interrupted`).
  - **Replay Attack:** Loops recorded pre-attack C2 window $\to$ traps UAV on outdated waypoint/inputs (`delayed` / `diverted`, stale timestamp/sequence).
  - **Unauthorized Command *(4th Attack Lab card & batch scenario)*:** Forged `RTH`/`DIVERT`/`HOVER` frame $\to$ hijacks unauthenticated UAV (`56.7%`, setting `UNAUTH_DIVERT` on divert), rejected `100%` when C2 authentication is enabled (emerald Auth Shield in 3D).

### Slide 7 — Dual-Phase Decision Workflow & `e(k)` Interpretation (`4:15–4:50`)
- **Phase 1 (Pre-Intervention):** `Threat ID (≤ 125 m) → Friendly/Auth Check → Active Safety Check → 1. Arm → 2. Apply`.
- **Phase 2 (Post-Intervention):** `Effect Start → Inconsistency Alert → Auto-Safety-Abort (at 135 m margin) → Outcome Classification (completed / interrupted / diverted / delayed)`.
- **Critical CPS Insight (PDF §6):** $e(k) > 4.5\text{ m}$ signals a **navigation inconsistency, NOT proof of spoofing** (industrial multipath bursts also trigger it).

### Slide 8 — Quantitative Comparison: `180` Simulated Monte Carlo Trials (`4:50–5:35`)
- **Visual:** Embed `results/charts/trajectory_comparison.svg` + `results/charts/outcome_metrics.svg`.
- Highlight fixed-seed (`seed = 1000`, `N = 30` per condition) simulated results:
  - `baseline`: **100.0%** completion (`40.5 s` mean touchdown onto the green `H`), **0.0%** safety breach; `benign_noisy`: **93.3%** completion, **3.3%** safety breach under extreme multipath bursts.
  - `gnss_spoofing`: **70.0%** total disruption, but **56.7% safe disruption** vs. **13.3% safety breach** (unguarded step biases hit `Reactor-A`, low alt, or perimeter).
  - `comms_dos` & `replay`: **66.7% safe disruption**, **0.0% safety breach** (partial/temporary effects only delay completion).
  - `unauthorized_cmd`: **56.7% safe disruption** (0% when target enforces C2 auth).

### Slide 9 — Detection Confusion Matrix & Trade-Offs (`5:35–6:15`)
- **Visual:** Embed `results/charts/confusion_matrix.svg` + `results/charts/ek_timeseries.svg`.
- **Simulated Metrics (`180` trials):** `TP = 114`, `FP = 7`, `TN = 53`, `FN = 6` → **Accuracy 92.8%**, **Precision 94.2%**, **Recall 95.0%**, **F1 94.6%**, **FPR 11.7%**.
- Explain *why* errors occur:
  - **`FP = 7`:** Harsh benign industrial multipath & RF shadowing bursts on friendly UAVs.
  - **`FN = 6`:** Stealthy `< 4.1 m` spoofing—stays under the `4.5 m` alert threshold, but also fails to divert the UAV off the helipad!

### Slide 10 — Safety Boundaries, Unintended Risks & Limitations (`6:15–6:50`)
- How responsible systems prevent collateral harm: IFF friendly-UAV lockouts, `active_safety_breach` gating, `135 m` `SAFETY_AUTO_ABORT` perimeter margin, and C2 authentication.
- Honest modeling limits: synthetic software channels, deterministic OSM height estimates (`707/711` buildings), flat ground, inelastic contact physics.

### Slide 11 — Live Demonstration Transition (`6:50–7:00`)
- Display the exact **PDF §11 Demo Sequence** banner on screen and switch to the live browser window (`http://127.0.0.1:8765`).

### Slide 12 — Conclusions & Q&A *(shown after Live Demo)*
- Summary of cyber-effect effectiveness vs. safety trade-offs, reproducible test suite (`69/69` passing tests), and team acknowledgments.

---

## Part B — Rehearsed Live Demonstration Script (`~5–6 Minutes`, Exact PDF §11 Flow)

### Pre-Presentation Setup Checklist (2 Minutes Before Presenting)
1. Start the simulator in a terminal:
   - **Single laptop:** `python run_gui.py --port 8765`
   - **Two laptops (Pilot + Paired Attacker on same hotspot/LAN):** `python run_gui.py --lan --port 8765`, open **05 Lab & Settings → Pair another device**, and open `http://<Host-IP>:8765/lab.html` on Laptop 2 with the 15-minute token.
2. Verify `04 Results` already displays the pre-generated `180`-trial charts (`summary.json`).
3. Start on **01 Flight Studio** in paused standby so the audience sees the Port Said 3D twin and `SIMULATION ONLY` banner.

---

### Step 1 — Unauthorized UAV Mission & Scene Tour (`0:00–0:45`)
- **Action:** In **01 Flight Studio**, open **View Options** and toggle **Geofence** and **Trails / Route** ON so the audience sees the `100×100 m` Inner Protected Zone, campus buildings, and planned ingress route on both the WebGL 3D scene and the 3D Port Said tracking map.
- **What to say:** *"Here is our offline Port Said simulation environment. Both the 3D flight view and 3D map share exact ENU and Lat/Lon coordinates and 2-meter building collision clearances. An unauthorized quadrotor attempts to fly into the restricted courtyard at `(0, 0, 18 m)` and hover for 5 seconds."*

### Step 2 — No-Action Baseline Flight (`0:45–1:35`)
- **Action:** Click **Run guided baseline route** (set speed to `2×` or `4×` in **05 Lab & Settings** if desired to save time). Switch briefly to **03 Live Monitor** as it flies.
- **What to point out:**
  - `Threat ID` lights up at `radial ≤ 125 m`, `Protected Zone Intrusion` turns amber upon entering the `100×100 m` courtyard, `Physical Safety Envelope` stays `NOMINAL`, and $e(k)$ stays below `2 m`.
  - At `~40 s` simulated time, the UAV aligns over `(0, 0, 18) m`, descends vertically onto the green `H` helipad at `(0, 0, 0) m`, and records outcome **`completed`** (`defender success = False`).

### Step 3 — Selected Cyberattack-Effect Simulation #1: Live GNSS Spoofing (`1:35–3:00`)
- **Action:**
  1. Return to **01 Flight Studio**, select a valid launch point outside the compound (or start a fresh guided/manual flight), and click **Start Manual Flight** (or **Run guided baseline route**). Enable **Reported Ghost** in **View Options**.
  2. In **02 Attack Lab** (or on **Laptop 2 `/lab.html`**), go to the **GPS Spoofing** card. Show that changing bias parameters keeps status `Inactive` (never auto-fires).
  3. Click **1. Arm** → point out the pre-intervention authorization & safety gate passing (`Armed`).
  4. Click **2. Apply** while the UAV is flying!
- **UAV Response & Monitoring Assessment:**
  - In **01 Flight Studio**, show the **coral-red ghost drone (`p_reported`)** separating from the real drone (`p_reference`) via the amber $e(k)$ tether—and watch the real 6-DoF quadrotor bank and physically pull off-course *without teleporting*.
  - Switch to **03 Live Monitor**: show Steps 1–5 of the timeline lighting up, `e(k)` spiking past the `4.5 m` threshold line, and the `NAV_INCONSISTENCY` alert noting that $e(k)$ is an *inconsistency, not proof of attack type*.
- **Safety Check & Live Recovery:**
  - Point out the separated **Protected Zone (`CLEAR`)** vs. **Physical Safety Envelope (`NOMINAL`)** indicators (and mention `auto_safety_abort` halting spoofing if the drone nears `135 m`).
  - Click **Stop** in **02 Attack Lab** to show live restoration of clean navigation without resetting flight time.

### Step 4 — Selected Cyberattack-Effect Simulation #2: Comms DoS Failsafe (`3:00–4:00`)
- **Action:** In **02 Attack Lab**, on **Communication Loss / DoS**, select full blackout, click **1. Arm**, then **2. Apply** while flying forward with `W`.
- **UAV Response:**
  - Hold `W` to show pilot sticks are dropped; at `2.0 s` silence, flight mode changes to **`CONTINGENCY_HOVER`**; at `5.0 s`, it latches **`CONTINGENCY_RTH`** and autonomously flies back toward its launch coordinates while **03 Live Monitor** Link Health drops and logs `LINK_DEGRADATION`.
  - Click **Stop** to show the pilot immediately regains live control.

### Step 5 — Quantitative Results, Safety Trade-Offs & Limitations (`4:00–5:15`)
- **Action:** Open **04 Results**.
- **What to highlight:**
  - Point to the **180-trial (`N = 30` per scenario) comparison table** and **4 SVG charts**:
    - Contrast `gnss_spoofing` **70.0% total disruption** vs. **56.7% safe disruption** due to **13.3% physical safety breaches** when unguarded step spoofing pushed into `Reactor-A` or low altitude.
    - Contrast `comms_dos` and `replay` (**66.7% safe disruption, 0% safety breach**, with partial/short attacks allowing **33.3%** mission completion).
    - Point to the **2×2 Confusion Matrix** (`TP = 114, FP = 7, TN = 53, FN = 6`, **92.8% Accuracy, 11.7% FPR**), explaining how benign multipath caused the 7 false alarms and stealthy `< 4.1 m` spoofing caused the 6 false negatives.
  - Conclude by stating the **limitations** (offline synthetic channel abstraction, estimated OSM building heights, and why authorization + safety-envelope auto-abort gates are mandatory).

---

## Part C — Quick Answers for Likely Examiner Questions (Q&A Prep)

1. **"Does your GNSS spoofing just overwrite the drone's position on screen?"**
   - *Answer:* No—`p_reference(k)` is integrated purely from 4-rotor thrusts and 6-DoF Newton–Euler physics (`physics.py`), which has zero knowledge of attacks. Spoofing only alters the sensor input to the complementary estimator (`p_reported(k)`), and the physical deviation comes from the PID controller banking the quadrotor to null perceived error.
2. **"Why isn't `e(k) > 4.5 m` proof of GPS spoofing?"**
   - *Answer:* Because non-malicious urban multipath reflections off industrial structures produce the exact same discrepancy between reported GNSS and independent ground tracking—which caused `7` false positives (`23.3%` of our harsh `benign_noisy` trials).
3. **"Why is Safe Disruption lower than Total Disruption for GNSS Spoofing?"**
   - *Answer:* Because crashing a drone into a `24 m` reactor building or outside the `300×300 m` safety perimeter stops the mission (`outcome = interrupted`), so Total Disruption counts it (`70.0%`), whereas our defender success criterion requires `safety_breach == False` (`56.7%`).
4. **"How does the second laptop connect—is it transmitting real jamming/spoofing?"**
   - *Answer:* Never. It sends standard JSON HTTP requests (`POST /api/lab/attack`) authenticated with a 15-minute token over a private LAN to toggle synthetic math transforms inside the host's Python process, with `auto_safety_abort` locked on.

