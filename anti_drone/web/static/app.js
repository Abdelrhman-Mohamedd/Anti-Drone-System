/* Client Game & Live Counter-UAV Controller for CCY4301 3-Tab Dashboard */
(function () {
  let latestState = null;
  let viewport = null;
  let topoBgCanvas = null;
  const activeKeys = new Set();
  let padButtonOverride = null; // [fwd, right, up, yawRate] while holding on-screen D-pad
  let lastSentPilotStr = "0.0,0.0,0.0,0";
  let pilotInputSentFromWindow = false;
  let pollInFlight = false;
  let lastAlertsKey = "";
  let lastEventsKey = "";
  let lastHistoryKey = "";
  let lastEvalKey = "";
  let loadedInitialEvalCharts = false;

  async function api(url, method = "GET", body = null) {
    const opts = { method, headers: {} };
    if (body !== null) {
      opts.headers["Content-Type"] = "application/json";
      opts.body = JSON.stringify(body);
    }
    const res = await fetch(url, opts);
    return res.json();
  }

  function $(id) { return document.getElementById(id); }
  function clampVal(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

  function activateTab(tabId) {
    document.querySelectorAll(".tab-btn").forEach((b) => b.classList.toggle("active", b.dataset.tab === tabId));
    document.querySelectorAll(".tab-panel").forEach((p) => p.classList.toggle("active", p.id === tabId));
  }

  function setupTabs() {
    document.querySelectorAll(".tab-btn").forEach((btn) => {
      btn.addEventListener("click", () => activateTab(btn.dataset.tab));
    });
    // Support opening Attacker Tab directly via /?tab=tab2 or #tab2 for side-by-side play!
    const params = new URLSearchParams(window.location.search);
    const qTab = params.get("tab") || window.location.hash.replace("#", "");
    if (qTab === "tab2" || qTab === "tab3") {
      activateTab(qTab);
    }
    $("btn-pop-attacker").addEventListener("click", () => {
      window.open("/?tab=tab2", "CCY4301_Attacker_Console", "width=1020,height=840");
    });
  }

  function getTopoProjection(w, h, outerHalf) {
    const span = outerHalf * 1.18;
    const ppm = Math.min(w, h) / (2 * span); // uniform pixels per meter (squares stay square!)
    const cx = w * 0.5, cy = h * 0.5;
    return {
      span,
      ppm,
      sx: (x) => cx + x * ppm,
      sy: (y) => cy - y * ppm,
      ix: (px) => (px - cx) / ppm,
      iy: (py) => (cy - py) / ppm,
    };
  }

  function ensureTopoMapBackground(w, h, outerHalf) {
    if (topoBgCanvas && topoBgCanvas.width === w && topoBgCanvas.height === h) {
      return topoBgCanvas;
    }
    topoBgCanvas = document.createElement("canvas");
    topoBgCanvas.width = w;
    topoBgCanvas.height = h;
    const ctx = topoBgCanvas.getContext("2d");
    const img = ctx.createImageData(w, h);
    const d = img.data;
    const th = window.Viewport3D.terrainHeight;
    const rd = window.Viewport3D.roadDistance;
    const wl = window.Viewport3D.WATER_LEVEL;
    const proj = getTopoProjection(w, h, outerHalf);

    for (let py = 0; py < h; py++) {
      const wy = proj.iy(py);
      for (let px = 0; px < w; px++) {
        const wx = proj.ix(px);
        const z = th(wx, wy);
        let r, g, b;
        if (z < wl) {
          const depth = Math.min(1, (wl - z) / 6.5);
          r = 22 * (1 - depth) + 12 * depth;
          g = 78 * (1 - depth) + 42 * depth;
          b = 112 * (1 - depth) + 74 * depth;
          if (wl - z < 1.1) { r = 185; g = 205; b = 220; }
        } else if (Math.max(Math.abs(wx), Math.abs(wy)) < 53) {
          r = 54; g = 60; b = 70;
        } else if (rd(wx, wy) < 4.5) {
          r = 68; g = 70; b = 76;
        } else if (z > 32) {
          const s = Math.min(1, (z - 32) / 30);
          r = 95 + s * 125; g = 102 + s * 125; b = 110 + s * 130;
        } else {
          const t = Math.min(1, z / 32);
          r = 38 + t * 52; g = 62 + t * 34; b = 38 + t * 48;
        }
        if (z > 1 && Math.abs((z % 12) - 6) < 0.35) {
          r *= 0.85; g *= 0.85; b *= 0.85;
        }
        const idx = (py * w + px) * 4;
        d[idx] = r; d[idx + 1] = g; d[idx + 2] = b; d[idx + 3] = 255;
      }
    }
    ctx.putImageData(img, 0, 0);
    return topoBgCanvas;
  }

  function drawTacticalMap(state) {
    const c = $("tactical-map");
    if (!c || !state) return;
    const ctx = c.getContext("2d");
    const w = c.width, h = c.height;
    const site = state.config.site;
    const half = site.outer_half_size;
    const { ppm, sx, sy } = getTopoProjection(w, h, half);

    ctx.drawImage(ensureTopoMapBackground(w, h, half), 0, 0);

    ctx.save();
    ctx.strokeStyle = "rgba(250, 204, 21, 0.40)";
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.arc(sx(0), sy(0), site.threat_detection_radius * ppm, 0, Math.PI * 2);
    ctx.stroke();

    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 1.4;
    ctx.setLineDash([6, 4]);
    ctx.strokeRect(sx(-half), sy(half), sx(half) - sx(-half), sy(-half) - sy(half));
    ctx.setLineDash([]);

    const ph = site.protected_half_size;
    ctx.fillStyle = "rgba(239, 68, 68, 0.16)";
    ctx.strokeStyle = "#ef4444";
    ctx.lineWidth = 1.8;
    ctx.fillRect(sx(-ph), sy(ph), sx(ph) - sx(-ph), sy(-ph) - sy(ph));
    ctx.strokeRect(sx(-ph), sy(ph), sx(ph) - sx(-ph), sy(-ph) - sy(ph));

    for (const b of site.buildings) {
      ctx.fillStyle = "rgba(148, 163, 184, 0.72)";
      ctx.strokeStyle = "#cbd5e1";
      ctx.lineWidth = 1;
      const bx = sx(b.x_min), by = sy(b.y_max);
      const bw = sx(b.x_max) - bx, bh = sy(b.y_min) - by;
      ctx.fillRect(bx, by, bw, bh);
      ctx.strokeRect(bx, by, bw, bh);
    }

    const s0 = site.default_start;
    const wps = [{ x: s0[0], y: s0[1], z: s0[2] }, ...(state.waypoints || [])];
    ctx.strokeStyle = "rgba(226, 232, 240, 0.55)";
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    wps.forEach((p, i) => (i === 0 ? ctx.moveTo(sx(p.x), sy(p.y)) : ctx.lineTo(sx(p.x), sy(p.y))));
    ctx.stroke();
    ctx.setLineDash([]);
    wps.forEach((p, i) => {
      ctx.fillStyle = i === wps.length - 1 ? "#22c55e" : "#38bdf8";
      ctx.beginPath();
      ctx.arc(sx(p.x), sy(p.y), i === wps.length - 1 ? 4.5 : 3, 0, Math.PI * 2);
      ctx.fill();
    });

    const hist = (state.history && state.history.telemetry) || [];
    if (hist.length > 1) {
      ctx.strokeStyle = "#d946ef";
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      hist.forEach((p, i) => (i === 0 ? ctx.moveTo(sx(p.p_reference.x), sy(p.p_reference.y)) : ctx.lineTo(sx(p.p_reference.x), sy(p.p_reference.y))));
      ctx.stroke();

      ctx.strokeStyle = "#f87171";
      ctx.lineWidth = 1.5;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      hist.forEach((p, i) => (i === 0 ? ctx.moveTo(sx(p.p_reported.x), sy(p.p_reported.y)) : ctx.lineTo(sx(p.p_reported.x), sy(p.p_reported.y))));
      ctx.stroke();
      ctx.setLineDash([]);
    }

    if (state.latest) {
      const pr = state.latest.p_reference;
      const yawR = (state.latest.attitude.yaw_deg * Math.PI) / 180;
      ctx.translate(sx(pr.x), sy(pr.y));
      ctx.rotate(-yawR);
      ctx.fillStyle = "#ffffff";
      ctx.strokeStyle = "#c026d3";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(8, 0);
      ctx.lineTo(-5, -5);
      ctx.lineTo(-2.5, 0);
      ctx.lineTo(-5, 5);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  async function appendWaypoint(wp) {
    if (!latestState) return;
    const cur = (latestState.waypoints || []).map((w) => [w.x, w.y, w.z]);
    cur.push(wp);
    await api("/api/control", "POST", { action: "set_waypoints", waypoints: cur });
    await pollState();
  }

  function numOr(el, fallback) {
    const v = Number(el.value);
    return Number.isFinite(v) && el.value.trim() !== "" ? v : fallback;
  }

  function collectAttackFormPayload(action) {
    return {
      action,
      attack_type: $("t2-scenario").value,
      unauth_command: $("t2-unauth-cmd").value,
      duration_s: numOr($("t2-dur"), 45.0),
      spoof_bias_x: numOr($("t2-bx"), 45.0),
      spoof_bias_y: numOr($("t2-by"), -35.0),
      dos_drop_rate: numOr($("t2-drop"), 0.9),
      dos_blackout: $("t2-dos-blackout").checked,
      replay_window_s: numOr($("t2-repwin"), 10.0),
      target_requires_auth: $("t2-reqauth").checked,
      auto_safety_abort: $("t2-autoabort").checked,
    };
  }

  function highlightCamButton(mode) {
    document.querySelectorAll(".cam-btn").forEach((x) => {
      x.classList.toggle("primary", x.dataset.cam === mode);
    });
    $("hud-cam").textContent = mode.toUpperCase();
  }

  function setupControls() {
    const canvas = $("canvas3d");
    viewport = new window.Viewport3D(canvas, appendWaypoint, highlightCamButton);

    const tmap = $("tactical-map");
    tmap.addEventListener("click", (e) => {
      if (!latestState) return;
      const rect = tmap.getBoundingClientRect();
      const px = ((e.clientX - rect.left) / rect.width) * tmap.width;
      const py = ((e.clientY - rect.top) / rect.height) * tmap.height;
      const proj = getTopoProjection(tmap.width, tmap.height, latestState.config.site.outer_half_size);
      const wx = Math.round(clampVal(proj.ix(px), -142, 142));
      const wy = Math.round(clampVal(proj.iy(py), -142, 142));
      const wz = Math.round(Math.max(18, window.Viewport3D.terrainHeight(wx, wy) + 12));
      appendWaypoint([wx, wy, wz]);
    });

    document.querySelectorAll(".cam-btn").forEach((b) => {
      b.addEventListener("click", () => {
        viewport.setCameraMode(b.dataset.cam);
        highlightCamButton(b.dataset.cam);
      });
    });

    const updateMouseSteerButton = () => {
      const locked = document.pointerLockElement === canvas;
      const label = !viewport.mouseSteerEnabled
        ? "OFF"
        : (locked ? "LOCKED (Esc)" : "ON (Click 3D)");
      $("btn-mouse-steer").textContent = `Mouse-Steer (M): ${label}`;
      $("btn-mouse-steer").classList.toggle("primary", viewport.mouseSteerEnabled);
    };
    const toggleMouseSteer = () => {
      viewport.mouseSteerEnabled = !viewport.mouseSteerEnabled;
      if (!viewport.mouseSteerEnabled && document.pointerLockElement === canvas) {
        document.exitPointerLock();
      }
      updateMouseSteerButton();
    };
    $("btn-mouse-steer").addEventListener("click", toggleMouseSteer);
    document.addEventListener("pointerlockchange", updateMouseSteerButton);

    $("btn-toggle-geo").addEventListener("click", () => {
      viewport.showGeofence = !viewport.showGeofence;
      $("btn-toggle-geo").textContent = `3D Geofence: ${viewport.showGeofence ? "ON" : "OFF"}`;
      $("btn-toggle-geo").classList.toggle("primary", viewport.showGeofence);
    });

    $("btn-wp-place").addEventListener("click", () => {
      viewport.wpPlaceMode = !viewport.wpPlaceMode;
      $("btn-wp-place").textContent = `Click-3D Waypoints: ${viewport.wpPlaceMode ? "ON" : "OFF"}`;
      $("btn-wp-place").classList.toggle("primary", viewport.wpPlaceMode);
    });

    $("btn-wp-clear").addEventListener("click", async () => {
      await api("/api/control", "POST", {
        action: "set_waypoints",
        waypoints: [[-80, -60, 22], [-40, -25, 20], [-10, -10, 18], [0, 0, 18]],
      });
      await pollState();
    });

    $("btn-play").addEventListener("click", () => api("/api/control", "POST", { action: "play" }).then(renderState));
    $("btn-pause").addEventListener("click", () => api("/api/control", "POST", { action: "pause" }).then(renderState));
    $("btn-step").addEventListener("click", () => api("/api/control", "POST", { action: "step" }).then(renderState));
    $("btn-reset").addEventListener("click", () => {
      const pilotMode = $("t1-mode").value === "PILOT";
      api("/api/control", "POST", { action: "reset", pilot_mode: pilotMode }).then(renderState);
    });
    $("btn-takeoff").addEventListener("click", () => api("/api/control", "POST", { action: "takeoff" }).then(renderState));
    $("btn-hold").addEventListener("click", () => api("/api/control", "POST", { action: "hold" }).then(renderState));
    $("btn-land").addEventListener("click", () => api("/api/control", "POST", { action: "land" }).then(renderState));
    $("btn-abort").addEventListener("click", () => api("/api/control", "POST", { action: "abort_mission" }).then(renderState));

    // Tab 1 scripted benchmark preset (explicitly resets into scripted benchmark mode)
    $("t1-scenario").addEventListener("change", (e) => {
      $("t1-mode").value = "SCRIPTED";
      api("/api/control", "POST", { action: "set_scenario", attack_type: e.target.value, keep_pilot: false }).then(renderState);
    });
    $("t1-seed").addEventListener("change", (e) => {
      api("/api/control", "POST", { action: "set_seed", seed: Number(e.target.value) }).then(renderState);
    });
    $("t1-mode").addEventListener("change", (e) => {
      api("/api/control", "POST", { action: "set_mode", mode: e.target.value }).then(renderState);
    });
    $("t1-speed").addEventListener("change", (e) => {
      api("/api/control", "POST", { action: "set_speed", sim_speed: Number(e.target.value) });
    });

    // Holdable on-screen D-pad buttons for Pilot game flight
    document.querySelectorAll("[data-pilot]").forEach((btn) => {
      const vals = btn.dataset.pilot.split(",").map(Number);
      const startHold = (ev) => { ev.preventDefault(); padButtonOverride = vals; tickPilotInputs(); };
      const endHold = () => { padButtonOverride = null; tickPilotInputs(); };
      btn.addEventListener("mousedown", startHold);
      btn.addEventListener("mouseup", endHold);
      btn.addEventListener("mouseleave", endHold);
      btn.addEventListener("touchstart", startHold, { passive: false });
      btn.addEventListener("touchend", endHold);
    });

    // Live Keyboard Game Input Tracking
    const flightKeys = new Set(["w", "a", "s", "d", "q", "e", "r", "f", "c", " ", "shift", "arrowup", "arrowdown", "arrowleft", "arrowright"]);
    window.addEventListener("keydown", (e) => {
      if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) return;
      const k = e.key.toLowerCase();
      if (k === "m" && document.getElementById("tab1").classList.contains("active")) {
        toggleMouseSteer();
        return;
      }
      if (flightKeys.has(k)) {
        // Prevent Space/Arrow page scroll while flying in Tab 1!
        if (document.getElementById("tab1").classList.contains("active")) {
          e.preventDefault();
        }
        activeKeys.add(k);
      }
    });
    window.addEventListener("keyup", (e) => {
      activeKeys.delete(e.key.toLowerCase());
    });
    window.addEventListener("blur", () => { activeKeys.clear(); padButtonOverride = null; });

    // Tab 2 Live Attack Controls (NEVER resets the live game!)
    const syncLiveAttackConfig = () => {
      api("/api/attack", "POST", collectAttackFormPayload("configure")).then((r) => r.state && renderState(r.state));
    };
    ["t2-scenario", "t2-unauth-cmd", "t2-dur", "t2-bx", "t2-by", "t2-drop", "t2-repwin", "t2-dos-blackout", "t2-reqauth", "t2-autoabort"].forEach((id) => {
      $(id).addEventListener("change", syncLiveAttackConfig);
    });

    $("btn-arm").addEventListener("click", async () => {
      const res = await api("/api/attack", "POST", collectAttackFormPayload("authorize_arm"));
      if (res.state) renderState(res.state);
    });
    $("btn-launch").addEventListener("click", async () => {
      const res = await api("/api/attack", "POST", collectAttackFormPayload("launch"));
      if (res.state) renderState(res.state);
    });
    $("btn-stop-eff").addEventListener("click", async () => {
      const res = await api("/api/attack", "POST", { action: "stop" });
      if (res.state) renderState(res.state);
    });

    $("btn-run-eval").addEventListener("click", async () => {
      $("eval-status").textContent = "Running simulated 6-DoF Monte Carlo batch...";
      $("btn-run-eval").disabled = true;
      try {
        const trials = Number($("t3-trials").value) || 20;
        const res = await api("/api/evaluate", "POST", { trials_per_condition: trials });
        renderEvaluation(res.summary);
        $("eval-status").textContent = `Completed ${res.summary.total_trials} simulated trials.`;
      } finally {
        $("btn-run-eval").disabled = false;
      }
    });
  }

  // Stream continuous 20 Hz Game Controls (Keyboard + Mouse-Steer + Gamepad + On-Screen Pad)
  function tickPilotInputs() {
    if (!latestState) return;
    const inTab1 = document.getElementById("tab1").classList.contains("active");
    const isPilot = latestState.pilot_session || ($("t1-mode").value === "PILOT");
    if (!isPilot) return;

    let fwd = 0, right = 0, up = 0, yawRate = 0;

    if (padButtonOverride) {
      [fwd, right, up, yawRate] = padButtonOverride;
    }

    if (inTab1 && viewport.cameraMode !== "free") {
      if (activeKeys.has("w") || activeKeys.has("arrowup")) fwd += 8.2;
      if (activeKeys.has("s") || activeKeys.has("arrowdown")) fwd -= 7.5;
      if (activeKeys.has("d")) right += 7.2;
      if (activeKeys.has("a")) right -= 7.2;
      if (activeKeys.has("q") || activeKeys.has("arrowleft")) yawRate += 72;
      if (activeKeys.has("e") || activeKeys.has("arrowright")) yawRate -= 72;
      if (activeKeys.has(" ") || activeKeys.has("r")) up += 3.5;
      if (activeKeys.has("shift") || activeKeys.has("c") || activeKeys.has("f")) up -= 3.0;
    }

    if (viewport) {
      yawRate += viewport.consumeMouseYawRate();
    }

    // HTML5 Gamepad sticks
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    const gp = pads && pads[0];
    if (gp) {
      const dead = (v) => (Math.abs(v) < 0.14 ? 0 : v);
      right += dead(gp.axes[0] || 0) * 7.5;
      fwd += -dead(gp.axes[1] || 0) * 8.2;
      yawRate += -dead(gp.axes[2] || 0) * 80;
      up += -dead(gp.axes[3] || 0) * 3.5;
    }

    const sig = `${fwd.toFixed(1)},${right.toFixed(1)},${up.toFixed(1)},${yawRate.toFixed(0)}`;
    const isZero = sig === "0.0,0.0,0.0,0";
    // Do not let an idle Tab-2 side window zero out live pilot inputs coming from Tab 1!
    if (!inTab1 && isZero && !pilotInputSentFromWindow) {
      return;
    }
    if (sig !== lastSentPilotStr || !isZero) {
      lastSentPilotStr = sig;
      pilotInputSentFromWindow = !isZero;
      api("/api/control", "POST", { action: "pilot_input", fwd, right, up, yaw_rate: yawRate });
    }
  }

  function drawLineChart(canvasId, seriesList, yMax, thresholdVal, title) {
    const c = $(canvasId);
    const ctx = c.getContext("2d");
    const w = c.width, h = c.height;
    ctx.fillStyle = "#070d1a";
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = "#94a3b8";
    ctx.font = "11px Segoe UI";
    ctx.fillText(title, 8, 14);

    if (thresholdVal !== null) {
      const ty = h - 12 - (Math.min(thresholdVal, yMax) / yMax) * (h - 32);
      ctx.strokeStyle = "#facc15";
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(8, ty);
      ctx.lineTo(w - 8, ty);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    for (const ser of seriesList) {
      if (ser.values.length < 2) continue;
      ctx.strokeStyle = ser.color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ser.values.forEach((v, idx) => {
        const x = 8 + (idx / Math.max(1, ser.values.length - 1)) * (w - 16);
        const y = h - 12 - (Math.min(Math.max(0, v), yMax) / yMax) * (h - 32);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
  }

  function drawRoute2D(state) {
    const c = $("chart-route2d");
    const ctx = c.getContext("2d");
    const w = c.width, h = c.height;
    ctx.fillStyle = "#070d1a";
    ctx.fillRect(0, 0, w, h);
    const half = state.config.site.outer_half_size;
    const size = Math.min(w, h) - 24;
    const ox = (w - size) / 2, oy = (h - size) / 2;
    const sx = (x) => ox + ((x + half) / (2 * half)) * size;
    const sy = (y) => oy + ((half - y) / (2 * half)) * size;

    ctx.strokeStyle = "#38bdf8";
    ctx.strokeRect(ox, oy, size, size);
    const ph = state.config.site.protected_half_size;
    ctx.fillStyle = "rgba(239,68,68,0.12)";
    ctx.strokeStyle = "#ef4444";
    ctx.fillRect(sx(-ph), sy(ph), sx(ph) - sx(-ph), sy(-ph) - sy(ph));
    ctx.strokeRect(sx(-ph), sy(ph), sx(ph) - sx(-ph), sy(-ph) - sy(ph));

    const hist = (state.history && state.history.telemetry) || [];
    if (hist.length > 1) {
      ctx.strokeStyle = "#d946ef";
      ctx.lineWidth = 2;
      ctx.beginPath();
      hist.forEach((p, i) => i === 0 ? ctx.moveTo(sx(p.p_reference.x), sy(p.p_reference.y)) : ctx.lineTo(sx(p.p_reference.x), sy(p.p_reference.y)));
      ctx.stroke();

      ctx.strokeStyle = "#f87171";
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      hist.forEach((p, i) => i === 0 ? ctx.moveTo(sx(p.p_reported.x), sy(p.p_reported.y)) : ctx.lineTo(sx(p.p_reported.x), sy(p.p_reported.y)));
      ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.fillStyle = "#94a3b8";
    ctx.font = "11px Segoe UI";
    ctx.fillText("2D Route Overlay: Purple=True Path, Dashed Red=Reported", 8, 14);
  }

  function updateGameHudBanner(state, l) {
    const banner = $("hud-attack-banner");
    if (!l) { banner.style.display = "none"; return; }

    if (l.attack_active) {
      banner.style.display = "block";
      if (l.attack_type === "gnss_spoofing") {
        banner.textContent = `⚠ GNSS SPOOFING ATTACK ACTIVE — PHANTOM GPS PULLING DRONE (e(k) = ${l.e_k.toFixed(1)} m)`;
      } else if (l.attack_type === "comms_dos") {
        banner.textContent = `🚨 RC LINK JAMMED (${l.flight_mode}) — PLAYER CONTROLS DROPPED / FAILSAFE`;
      } else if (l.attack_type === "replay") {
        banner.textContent = `🔁 C2 REPLAY ATTACK ACTIVE — DRONE HIJACKED BY PAST RECORDED INPUTS`;
      } else if (l.attack_type === "unauthorized_cmd") {
        banner.textContent = state.config.attack.target_requires_auth
          ? `🛡 UNAUTH COMMAND INJECTED — BLOCKED BY COMMAND AUTHENTICATION`
          : `⚡ UNAUTH COMMAND HIJACK ACTIVE — OVERRIDING PILOT (${state.config.attack.unauth_command})`;
      } else {
        banner.textContent = `⚠ CYBER EFFECT ACTIVE: ${l.attack_type.toUpperCase()}`;
      }
    } else if (l.flight_mode === "CONTINGENCY_RTH" || l.flight_mode === "CONTINGENCY_HOVER") {
      banner.style.display = "block";
      banner.textContent = `🚨 CONTINGENCY MODE: ${l.flight_mode}`;
    } else {
      banner.style.display = "none";
    }

    // Target courtyard mission hold bar
    const tgt = state.config.site.target_waypoint;
    const dTarget = Math.hypot(l.p_reference.x - tgt[0], l.p_reference.y - tgt[1], l.p_reference.z - tgt[2]);
    const pct = Math.min(100, Math.round(l.mission_progress * 100));
    $("hud-mission-fill").style.width = `${pct}%`;
    if (pct >= 100) {
      $("hud-mission-label").textContent = `🎯 MISSION COMPLETE! Hovered 5.0s in Target Courtyard`;
    } else {
      $("hud-mission-label").textContent = `Target Helipad Dist: ${dTarget.toFixed(1)} m | Hold Progress: ${pct}%`;
    }
  }

  function renderState(state) {
    if (!state) return;
    latestState = state;
    const l = state.latest;

    $("hdr-sim-state").textContent = state.finished ? `FINISHED (${state.outcome})` : (state.running ? "LIVE" : "PAUSED");
    $("hdr-scenario").textContent = state.scenario_label;
    $("hud-cam").textContent = viewport.cameraMode.toUpperCase();

    if (l) {
      $("hdr-mode").textContent = l.flight_mode;
      $("hdr-time").textContent = `${l.time_s.toFixed(1)} s`;
      $("hdr-sec-status").textContent = l.security_status;
      $("hdr-sec-pill").className = `pill status-${l.security_status}`;

      const avgRpm = l.motor_rpms ? Math.round((l.motor_rpms[0] + l.motor_rpms[1] + l.motor_rpms[2] + l.motor_rpms[3]) / 4) : 5200;
      $("tel-ref").textContent = `${l.p_reference.x.toFixed(1)}, ${l.p_reference.y.toFixed(1)}, ${l.p_reference.z.toFixed(1)}`;
      $("tel-rep").textContent = `${l.p_reported.x.toFixed(1)}, ${l.p_reported.y.toFixed(1)}, ${l.p_reported.z.toFixed(1)}`;
      $("tel-ek").textContent = `${l.e_k.toFixed(2)} m`;
      $("tel-dev").textContent = `${l.path_deviation.toFixed(2)} m`;
      $("tel-spd").textContent = `${l.speed.toFixed(1)} m/s | ${l.p_reference.z.toFixed(1)} m`;
      $("tel-att").textContent = `${l.attitude.roll_deg.toFixed(1)}° / ${l.attitude.pitch_deg.toFixed(1)}° / ${l.attitude.yaw_deg.toFixed(0)}°`;
      $("tel-navlink").textContent = `${l.nav_status} / ${l.link_status}`;
      $("tel-prog").textContent = `${(l.mission_progress * 100).toFixed(0)}% | ${avgRpm} RPM`;

      $("d2-gate").textContent = state.gate_state;
      $("d2-active").textContent = l.attack_active ? `ACTIVE (${l.attack_type})` : "NO";
      $("d2-active").style.color = l.attack_active ? "#f59e0b" : "#94a3b8";
      $("d2-sec").textContent = l.security_status;
      $("d2-nav").textContent = `${l.nav_status} (e=${l.e_k.toFixed(1)}m)`;
      $("d2-link").textContent = `${(l.link_health * 100).toFixed(0)}% / ${(l.packet_loss_rate * 100).toFixed(0)}%`;
      $("d2-age").textContent = `${l.message_age_s.toFixed(2)} s`;
      $("d2-prot").textContent = l.protected_zone_intrusion ? "INTRUSION ACTIVE" : "CLEAR";
      $("d2-prot").style.color = l.protected_zone_intrusion ? "#f59e0b" : "#22c55e";
      $("d2-safe").textContent = l.safety_breach ? "BREACH DETECTED" : "NOMINAL";
      $("d2-safe").style.color = l.safety_breach ? "#ef4444" : "#22c55e";
      $("d2-safe-reasons").textContent = l.safety_reasons.length ? `Breaches: ${l.safety_reasons.join(", ")}` : "";

      updateGameHudBanner(state, l);
    }

    const tl = state.timeline || {};
    const tlMap = [
      ["tl-1", tl.threat_identified_s],
      ["tl-2", tl.auth_checked_s],
      ["tl-3", tl.attack_start_s],
      ["tl-4", tl.effect_observed_s],
      ["tl-5", tl.decision_s],
      ["tl-6", tl.outcome_s !== null ? `${tl.outcome_s}s (${state.outcome || ""})` : null],
    ];
    tlMap.forEach(([id, val], idx) => {
      const el = $(id);
      const done = val !== null && val !== undefined;
      el.classList.toggle("done", done);
      el.querySelector(".t").textContent = done ? (idx === 5 ? val : `${val} s`) : "—";
    });

    if (state.pilot_session && $("t1-mode").value !== "PILOT") {
      $("t1-mode").value = "PILOT";
    }

    const alerts = (state.history && state.history.alerts) || [];
    const alertsKey = alerts.length ? `${alerts.length}:${alerts[alerts.length - 1].time_s}:${alerts[alerts.length - 1].code}` : "0";
    if (alertsKey !== lastAlertsKey) {
      lastAlertsKey = alertsKey;
      $("alerts-list").innerHTML = alerts.slice().reverse().map((a) =>
        `<div class="item-box ${a.severity}"><strong>[${a.time_s}s] ${a.code}</strong> — ${a.message}<br><span style="color:#94a3b8">${a.evidence}</span></div>`
      ).join("") || `<div style="color:var(--muted)">No inconsistencies observed.</div>`;
    }

    const events = (state.history && state.history.events) || [];
    const eventsKey = events.length ? `${events.length}:${events[events.length - 1].time_s}:${events[events.length - 1].event_type}` : "0";
    if (eventsKey !== lastEventsKey) {
      lastEventsKey = eventsKey;
      $("events-list").innerHTML = events.slice().reverse().map((e) =>
        `<div class="item-box"><strong>[${e.time_s}s] ${e.event_type}</strong> (${e.phase})<br><span style="color:#94a3b8">${e.detail}</span></div>`
      ).join("");
    }

    const hist = (state.history && state.history.telemetry) || [];
    drawTacticalMap(state);
    drawRoute2D(state);
    drawLineChart("chart-ek", [{ color: "#f87171", values: hist.map((p) => p.e_k) }], 70, 4.5, "Position Disagreement e(k) [m] (Threshold = 4.5m)");
    drawLineChart("chart-link", [
      { color: "#22c55e", values: hist.map((p) => p.link_health * 100) },
      { color: "#f59e0b", values: hist.map((p) => p.packet_loss_rate * 100) },
    ], 100, null, "Link Health % (Green) vs. Packet Loss % (Amber)");

    const rh = state.run_history || [];
    const rhKey = rh.length ? `${rh.length}:${rh[0].scenario_label}:${rh[0].seed}:${rh[0].duration_s}` : "0";
    if (rhKey !== lastHistoryKey) {
      lastHistoryKey = rhKey;
      $("run-history-list").innerHTML = rh.map((r) =>
        `<div class="item-box"><strong>${r.scenario_label} (seed=${r.seed})</strong> → Outcome: <strong>${r.outcome}</strong> | Safe: ${!r.safety_breach} | Max e(k)=${r.max_ek_m}m | MaxDev=${r.max_path_deviation_m}m [SIMULATED]</div>`
      ).join("") || `<div style="color:var(--muted)">Complete a scripted run or click Evaluate to populate history.</div>`;
    }

    if (state.last_eval_summary) {
      const evKey = JSON.stringify(state.last_eval_summary.confusion_matrix || {}) + ":" + state.last_eval_summary.total_trials;
      if (evKey !== lastEvalKey) {
        lastEvalKey = evKey;
        renderEvaluation(state.last_eval_summary, !loadedInitialEvalCharts);
        loadedInitialEvalCharts = true;
      }
    }

    viewport.render(state);
  }

  function renderEvaluation(summary, refreshImages = true) {
    if (!summary) return;
    const tbody = $("eval-table").querySelector("tbody");
    tbody.innerHTML = Object.entries(summary.scenarios || {}).map(([name, s]) => `
      <tr>
        <td><strong>${name}</strong></td>
        <td>${s.trials}</td>
        <td>${(s.mission_completion_rate * 100).toFixed(1)}%</td>
        <td>${(s.safe_disruption_rate * 100).toFixed(1)}%</td>
        <td>${(s.safety_breach_rate * 100).toFixed(1)}%</td>
        <td>${s.mean_max_ek_m.toFixed(2)} m</td>
        <td>${s.mean_max_path_deviation_m.toFixed(2)} m</td>
        <td>${s.mean_pre_delay_s !== null ? s.mean_pre_delay_s.toFixed(2) + " s" : "—"}</td>
        <td>${s.mean_post_delay_s !== null ? s.mean_post_delay_s.toFixed(2) + " s" : "—"}</td>
      </tr>
    `).join("");

    const cm = summary.confusion_matrix || {};
    $("cm-tp").textContent = cm.tp ?? "—";
    $("cm-fn").textContent = cm.fn ?? "—";
    $("cm-fp").textContent = cm.fp ?? "—";
    $("cm-tn").textContent = cm.tn ?? "—";
    $("cm-acc").textContent = cm.accuracy !== undefined ? `${(cm.accuracy * 100).toFixed(1)}%` : "—";
    $("cm-prec").textContent = cm.precision !== undefined ? `${(cm.precision * 100).toFixed(1)}%` : "—";
    $("cm-rec").textContent = cm.recall !== undefined ? `${(cm.recall * 100).toFixed(1)}%` : "—";
    $("cm-f1fpr").textContent = cm.f1_score !== undefined ? `${(cm.f1_score * 100).toFixed(1)}% / ${(cm.false_positive_rate * 100).toFixed(1)}%` : "—";

    if (refreshImages) {
      const ts = Date.now();
      $("img-traj").src = `/api/charts/trajectory_comparison.svg?t=${ts}`;
      $("img-ek").src = `/api/charts/ek_timeseries.svg?t=${ts}`;
      $("img-metrics").src = `/api/charts/outcome_metrics.svg?t=${ts}`;
      $("img-cm").src = `/api/charts/confusion_matrix.svg?t=${ts}`;
    }
  }

  async function pollState() {
    if (pollInFlight) return;
    pollInFlight = true;
    try {
      const st = await api("/api/state");
      renderState(st);
    } catch (_) {
    } finally {
      pollInFlight = false;
    }
  }

  window.addEventListener("DOMContentLoaded", () => {
    setupTabs();
    setupControls();
    pollState();
    setInterval(pollState, 60);
    setInterval(tickPilotInputs, 55);
  });
})();
