/* AERIS Flight Studio, Attack Lab, Live Monitor, Results & Lab Settings Controller */
(function () {
  "use strict";

  const ORIGIN_LON = -73.9385;
  const ORIGIN_LAT = 40.8472;
  const METERS_PER_DEGREE = 111319.490793;
  const CORE_ATTACKS = ["gnss_spoofing", "comms_dos", "replay", "unauthorized_cmd"];

  const WORLD_UI_PROFILES = {
    ny_i95: {
      brandSub: "NEW YORK I-95 · FLIGHT LAB",
      topTitle: "New York · Interstate 95 Airspace",
      topSub: "40.847° N · 73.939° W · Trans-Manhattan Expressway Corridor",
      badge: "NEW YORK · I-95",
      footer: "AERIS · New York I-95 Flight Lab (CCY4301)",
      maxAlt: 220,
      latPlaceholder: "40.84639",
      lonPlaceholder: "-73.93999",
      attribution: "New York city mesh (CC BY 4.0) · Simutrans refinery (Artistic License)",
      notes: "The offline New York scene includes the refinery and its surrounding streets, workshops and apartment blocks.",
      spots: [
        ["-125,-90,22", "I-95 West Approach"],
        ["155,-10,16", "Overpass Underpass"],
        ["-45,25,58", "Skyline Overlook"],
      ],
    },

  };

  function formatGeoCoord(lat, lon) {
    const ns = lat >= 0 ? "N" : "S";
    const ew = lon >= 0 ? "E" : "W";
    return `${Math.abs(lat).toFixed(5)}° ${ns}, ${Math.abs(lon).toFixed(5)}° ${ew}`;
  }

  const ATTACK_NAMES = {
    baseline: "No-Action Baseline",
    none: "Baseline",
    benign_noisy: "Benign-Noisy Control",
    gnss_spoofing: "GPS Spoofing",
    comms_dos: "Communication Loss / DoS",
    replay: "Replay Attack",
    unauthorized_cmd: "Unauthorized Command",
  };

  const PRESETS = {
    "gnss_spoofing:gentle": { bx: 16, by: -12, bz: 0, dur: 35, mode: "ramp", ramp: 4.0 },
    "gnss_spoofing:standard": { bx: 36, by: -27, bz: 0, dur: 45, mode: "ramp", ramp: 3.0 },
    "gnss_spoofing:strong": { bx: 60, by: -45, bz: 0, dur: 60, mode: "step", ramp: 2.0 },
    "comms_dos:partial": { blackout: false, drop: 75, latency: 0.6, dur: 35 },
    "comms_dos:latency": { blackout: false, drop: 35, latency: 2.0, dur: 40 },
    "comms_dos:blackout": { blackout: true, drop: 100, latency: 0.0, dur: 45 },
    "replay:recent": { win: 4, dur: 30 },
    "replay:standard": { win: 10, dur: 45 },
    "replay:deep": { win: 20, dur: 60 },
    "unauthorized_cmd:rth": { cmd: "RTH", reqAuth: false, dur: 45 },
    "unauthorized_cmd:divert": { cmd: "DIVERT", reqAuth: false, dur: 45 },
    "unauthorized_cmd:hover": { cmd: "HOVER", reqAuth: false, dur: 45 },
    "unauthorized_cmd:auth_on": { cmd: "RTH", reqAuth: true, dur: 45 },
  };

  let latestState = null;
  let viewport = null;
  const geographicView = new window.GeographicMap3D();

  // Overlays are strictly OFF by default
  const overlays = {
    trails: false,
    geofence: false,
    ghost: false,
  };

  // Start-location picker state
  let activeWorldId = "ny_i95";
  let userChoseWorld = false;
  let initialWorldSynced = false;
  let coordInputMode = "enu"; // "enu" | "geo"
  let launchDockForceOpen = false;
  let mapPickActive = false;
  let startSelectionError = false;

  // Input / controller state
  const activeKeys = new Set();
  let padButtonOverride = null;
  let pilotInputSentFromWindow = false;
  let pilotRequestInFlight = false;
  let inputWindowActive = document.hasFocus();
  let controllerEnabled = false;
  let controllerPadIndex = null;
  let previousPadButtons = [];

  // Attack Lab client-side arming & state tracking
  let selectedLabAttack = "gnss_spoofing";
  let armedCard = null;
  let armedSnapshotKey = null;
  let blockedCard = null;
  let attackBusy = false;
  let configureDebounceTimer = null;

  // Polling & memoization keys
  let pollInFlight = false;
  let feedbackTimer = null;
  let lastAlertsKey = "";
  let lastEventsKey = "";
  let lastHistoryKey = "";
  let lastEvalKey = "";
  let loadedInitialEvalCharts = false;

  function $(id) {
    return document.getElementById(id);
  }

  function clampVal(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
  }

  function numOr(el, fallback) {
    const v = Number(el.value);
    return Number.isFinite(v) && el.value.trim() !== "" ? v : fallback;
  }

  function toGeographic(x, y) {
    if (window.Viewport3D && typeof window.Viewport3D.toGeographic === "function") {
      return window.Viewport3D.toGeographic(x, y);
    }
    return {
      lon: ORIGIN_LON + x / (METERS_PER_DEGREE * Math.cos((ORIGIN_LAT * Math.PI) / 180)),
      lat: ORIGIN_LAT + y / METERS_PER_DEGREE,
    };
  }

  function toLocal(lon, lat) {
    if (window.Viewport3D && typeof window.Viewport3D.toLocal === "function") {
      return window.Viewport3D.toLocal(lon, lat);
    }
    return {
      x: (lon - ORIGIN_LON) * METERS_PER_DEGREE * Math.cos((ORIGIN_LAT * Math.PI) / 180),
      y: (lat - ORIGIN_LAT) * METERS_PER_DEGREE,
    };
  }

  function readable(value) {
    const labels = {
      none: "Baseline",
      baseline: "No-Action Baseline",
      benign_noisy: "Benign-Noisy Control",
      gnss_spoofing: "GPS Spoofing",
      comms_dos: "Communication Loss / DoS",
      replay: "Replay Attack",
      unauthorized_cmd: "Unauthorized Command",
      NOMINAL: "Normal",
      SUSPICIOUS: "Suspicious",
      EFFECT_VERIFIED: "Effect Observed",
      SAFETY_ALERT: "Safety Alert",
      PILOT: "Manual Pilot",
      SCRIPTED: "Guided Route",
      WAYPOINT: "Custom Waypoints",
      CONTINGENCY_HOVER: "Failsafe Hover",
      CONTINGENCY_RTH: "Failsafe Return-to-Launch",
      ABORTED: "Aborted",
      COMPLETED: "Completed",
    };
    return labels[value] || String(value || "—").replaceAll("_", " ");
  }

  function showFeedback(message, tone = "info") {
    const feedback = $("action-feedback");
    feedback.textContent = message;
    feedback.dataset.tone = tone;
    feedback.hidden = false;
    clearTimeout(feedbackTimer);
    feedbackTimer = setTimeout(() => {
      feedback.hidden = true;
    }, 6500);
  }

  async function api(url, method = "GET", body = null, { silent = false } = {}) {
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), url === "/api/evaluate" ? 120000 : 7000);
    const opts = { method, headers: {}, signal: controller.signal };
    if (body !== null) {
      opts.headers["Content-Type"] = "application/json";
      opts.body = JSON.stringify(body);
    }
    try {
      const res = await fetch(url, opts);
      const payload = await res.json().catch(() => ({}));
      if (!res.ok || payload.ok === false || payload.error) {
        const msg = payload.error || payload.reason || payload.message || "The simulator could not complete this action.";
        const err = new Error(msg);
        err.payload = payload;
        err.status = res.status;
        throw err;
      }
      return payload;
    } catch (error) {
      if (method !== "GET" && !silent) {
        const msg = error.name === "AbortError"
          ? "The simulator did not respond. Check that the launcher window is open."
          : (error.message || "Connection lost. Keep the launcher window open.");
        showFeedback(msg, "danger");
      }
      throw error;
    } finally {
      clearTimeout(timeout);
    }
  }

  /* ════════════════════════════════════════════════════════════════════════
     WORKSPACE NAVIGATION (5 SINGLE-PURPOSE WORKSPACES)
  ════════════════════════════════════════════════════════════════════════ */
  function activateTab(tabId) {
    releasePilotInput();
    document.querySelectorAll(".tab-btn").forEach((button) => {
      const selected = button.dataset.tab === tabId;
      button.classList.toggle("active", selected);
      button.setAttribute("aria-selected", String(selected));
      button.tabIndex = selected ? 0 : -1;
    });
    document.querySelectorAll(".tab-panel").forEach((panel) => {
      panel.classList.toggle("active", panel.id === tabId);
    });
    if (tabId === "tab1" && geographicView.map) {
      requestAnimationFrame(() => geographicView.map.resize());
    }
    if (tabId === "tab3" && latestState) {
      requestAnimationFrame(() => drawMonitorCharts(latestState));
    }
    if (tabId === "tab5") {
      refreshLabStatus();
    }
  }

  function setupTabs() {
    document.querySelectorAll(".tab-btn").forEach((btn) => {
      btn.addEventListener("click", () => activateTab(btn.dataset.tab));
    });

    const tabList = document.querySelector(".tabs");
    tabList.addEventListener("keydown", (event) => {
      const buttons = [...document.querySelectorAll(".tab-btn")];
      let index = buttons.indexOf(document.activeElement);
      if (index < 0 || !["ArrowDown", "ArrowRight", "ArrowUp", "ArrowLeft", "Home", "End"].includes(event.key)) return;
      event.preventDefault();
      event.stopPropagation();
      if (event.key === "Home") index = 0;
      else if (event.key === "End") index = buttons.length - 1;
      else index = (index + (["ArrowDown", "ArrowRight"].includes(event.key) ? 1 : -1) + buttons.length) % buttons.length;
      activateTab(buttons[index].dataset.tab);
      buttons[index].focus();
    });

    const params = new URLSearchParams(window.location.search);
    const qTab = params.get("tab") || window.location.hash.replace("#", "");
    if (["tab1", "tab2", "tab3", "tab4", "tab5"].includes(qTab)) {
      activateTab(qTab);
    }

    const popAttackLab = () => {
      window.open("/?tab=tab2", "AERIS_Attack_Lab", "width=1140,height=820");
    };
    $("btn-pop-attacker").addEventListener("click", popAttackLab);
    $("btn-pop-attacker-lab").addEventListener("click", popAttackLab);
    $("btn-go-studio").addEventListener("click", () => activateTab("tab1"));
    $("btn-lab-view-3d").addEventListener("click", () => activateTab("tab1"));
    $("btn-lab-open-monitor").addEventListener("click", () => activateTab("tab3"));
    $("btn-lab-quick-fly").addEventListener("click", async () => {
      if (!latestState) return;
      try {
        if (latestState.session_started === false || latestState.finished) {
          const next = await api("/api/control", "POST", { action: "start_session", mode: "SCRIPTED" });
          $("t1-mode").value = "SCRIPTED";
          renderState(next);
          showFeedback("Guided drone launched. You can now Arm and Apply an attack!", "ok");
        } else if (!latestState.running) {
          const next = await api("/api/control", "POST", { action: "play" });
          renderState(next);
          showFeedback("Flight resumed. Ready to apply an armed attack!", "ok");
        }
      } catch (_) { /* displayed by api() */ }
    });
  }

  /* ════════════════════════════════════════════════════════════════════════
     OVERLAYS & VIEWPORT HELPERS
  ════════════════════════════════════════════════════════════════════════ */
  function syncOverlays() {
    if (viewport) {
      if (typeof viewport.setOverlays === "function") {
        viewport.setOverlays({
          trails: overlays.trails,
          geofence: overlays.geofence,
          ghost: overlays.ghost,
        });
      } else {
        viewport.showDiagnostics = overlays.trails;
        viewport.showGeofence = overlays.geofence;
        viewport.showGhost = overlays.ghost;
      }
    }
    if (typeof geographicView.setOverlays === "function") {
      geographicView.setOverlays({
        trails: overlays.trails,
        route: overlays.trails,
        geofence: overlays.geofence,
        reported: overlays.ghost,
      });
    }
    $("btn-toggle-trails").textContent = `Flight trails & route: ${overlays.trails ? "on" : "off"}`;
    $("btn-toggle-trails").classList.toggle("primary", overlays.trails);
    $("btn-toggle-geo").textContent = `Geofence boundaries: ${overlays.geofence ? "on" : "off"}`;
    $("btn-toggle-geo").classList.toggle("primary", overlays.geofence);
    $("btn-toggle-ghost").textContent = `Reported ghost position: ${overlays.ghost ? "on" : "off"}`;
    $("btn-toggle-ghost").classList.toggle("primary", overlays.ghost);
  }

  function updateCrosshairVisibility() {
    const show = Boolean(viewport && (viewport.cameraMode === "fpv" || viewport.mouseSteerEnabled));
    $("hud-crosshair").hidden = !show;
  }

  function highlightCamButton(mode) {
    document.querySelectorAll(".cam-btn").forEach((b) => {
      b.classList.toggle("primary", b.dataset.cam === mode);
    });
    $("hud-cam").textContent = String(mode || "chase").toUpperCase();
    updateCrosshairVisibility();
  }

  /* ════════════════════════════════════════════════════════════════════════
     START-LOCATION PICKER & LAUNCH DOCK
  ════════════════════════════════════════════════════════════════════════ */
  function setCoordMode(mode) {
    coordInputMode = mode;
    const isEnu = mode === "enu";
    $("coord-mode-enu").classList.toggle("active", isEnu);
    $("coord-mode-enu").setAttribute("aria-pressed", String(isEnu));
    $("coord-mode-geo").classList.toggle("active", !isEnu);
    $("coord-mode-geo").setAttribute("aria-pressed", String(!isEnu));
    $("coord-fields-enu").hidden = !isEnu;
    $("coord-fields-geo").hidden = isEnu;
  }

  function applyWorldUiProfile(worldId) {
    const wid = WORLD_UI_PROFILES[worldId] ? worldId : "ny_i95";
    activeWorldId = wid;
    const p = WORLD_UI_PROFILES[wid];
    $("brand-world-sub").textContent = p.brandSub;
    $("topbar-world-title").textContent = p.topTitle;
    $("topbar-world-sub").textContent = p.topSub;
    $("scene-location-badge").textContent = p.badge;
    $("footer-world-label").textContent = p.footer;
    $("start-z").max = String(p.maxAlt);
    $("start-lat").placeholder = p.latPlaceholder;
    $("start-lon").placeholder = p.lonPlaceholder;
    $("map-attribution-text").textContent = p.attribution;
    $("world-notes-text").textContent = p.notes;

    const isNy = wid === "ny_i95";
    $("world-ny-btn").classList.toggle("active", isNy);
    $("world-ny-btn").setAttribute("aria-pressed", String(isNy));

    ["spot-1", "spot-2", "spot-3"].forEach((id, idx) => {
      const chip = $(id);
      chip.dataset.spot = p.spots[idx][0];
      chip.textContent = p.spots[idx][1];
    });

    if (viewport && typeof viewport.setWorld === "function") {
      viewport.setWorld(wid);
    }
    if (typeof geographicView.setWorld === "function") {
      geographicView.setWorld(wid);
    }
  }

  async function switchWorld(worldId) {
    if (!WORLD_UI_PROFILES[worldId]) return;
    userChoseWorld = true;
    releasePilotInput();
    launchDockForceOpen = true;
    startSelectionError = false;
    applyWorldUiProfile(worldId);
    $("start-x").value = "";
    $("start-y").value = "";
    $("start-lat").value = "";
    $("start-lon").value = "";
    setValidationMessage("idle", `Switched to ${WORLD_UI_PROFILES[worldId].topTitle}. Click the 3D map or pick a quick-fill launch point.`);
    try {
      const nextState = await api("/api/control", "POST", { action: "set_world", world_id: worldId }, { silent: true });
      renderState(nextState);
      showFeedback(`Environment switched to ${WORLD_UI_PROFILES[worldId].topTitle}.`, "ok");
    } catch (_) {
      /* Frontend 3D world still switches cleanly even if connected to an older backend session */
    }
  }

  function fillStartInputs(x, y, z) {
    const geo = toGeographic(x, y);
    const maxAlt = WORLD_UI_PROFILES[activeWorldId]?.maxAlt || 160;
    $("start-x").value = Number(x).toFixed(1);
    $("start-y").value = Number(y).toFixed(1);
    $("start-lat").value = geo.lat.toFixed(5);
    $("start-lon").value = geo.lon.toFixed(5);
    if (Number.isFinite(z)) {
      $("start-z").value = String(Math.round(clampVal(z, 2, maxAlt)));
    }
  }

  function setValidationMessage(stateName, text) {
    const box = $("start-validation");
    box.dataset.state = stateName;
    box.textContent = text;
  }

  async function submitStartLocation(payload) {
    try {
      const worldLabel = "New York I-95";
      setValidationMessage("idle", `Validating launch clearance against ${worldLabel} structures…`);
      const nextState = await api("/api/control", "POST", { action: "set_start_location", ...payload }, { silent: true });
      startSelectionError = false;
      const loc = nextState.start_location;
      if (loc) {
        fillStartInputs(loc.x, loc.y, loc.z);
        if (typeof geographicView.setStartMarker === "function") {
          geographicView.setStartMarker(loc);
        }
        if (typeof geographicView.focusLocation === "function") {
          geographicView.focusLocation(loc.x, loc.y, activeWorldId === "ny_i95" ? 16.3 : 16.8);
        }
        if (viewport && typeof viewport.setStartPreview === "function") {
          viewport.setStartPreview(loc);
        }
        const outerHalf = (nextState.config?.site?.outer_half_size || 1200) - 15;
        const outsideEnvelope = loc.within_engagement_envelope !== undefined
          ? !loc.within_engagement_envelope
          : (Math.abs(loc.x) > outerHalf || Math.abs(loc.y) > outerHalf);
        if (outsideEnvelope) {
          setValidationMessage(
            "warn",
            `Clear launch point · Ready (${loc.x.toFixed(0)} m E, ${loc.y.toFixed(0)} m N, ${loc.z.toFixed(0)} m alt). Note: outside ±${Math.round(outerHalf)} m engagement envelope.`
          );
        } else {
          setValidationMessage(
            "valid",
            `Clear launch point · Ready (${loc.x.toFixed(0)} m E, ${loc.y.toFixed(0)} m N, ${loc.z.toFixed(0)} m alt · ${formatGeoCoord(loc.lat, loc.lon)})`
          );
        }
      }
      renderState(nextState);
    } catch (error) {
      startSelectionError = true;
      if (typeof geographicView.setStartMarker === "function") {
        geographicView.setStartMarker(null);
      }
      setValidationMessage("error", error.message || "Invalid launch location.");
      $("btn-start-manual").disabled = true;
      $("launch-state-tag").textContent = "PICK START";
    }
  }

  function validateStartInputsFromForm() {
    const z = numOr($("start-z"), 20);
    if (coordInputMode === "geo") {
      const lat = Number($("start-lat").value);
      const lon = Number($("start-lon").value);
      if (!Number.isFinite(lat) || !Number.isFinite(lon) || $("start-lat").value.trim() === "" || $("start-lon").value.trim() === "") {
        startSelectionError = true;
        if (typeof geographicView.setStartMarker === "function") geographicView.setStartMarker(null);
        setValidationMessage("error", "Enter valid latitude and longitude values, or click the 3D map.");
        $("btn-start-manual").disabled = true;
        return;
      }
      submitStartLocation({ lat, lon, z });
    } else {
      const x = Number($("start-x").value);
      const y = Number($("start-y").value);
      if (!Number.isFinite(x) || !Number.isFinite(y) || $("start-x").value.trim() === "" || $("start-y").value.trim() === "") {
        startSelectionError = true;
        if (typeof geographicView.setStartMarker === "function") geographicView.setStartMarker(null);
        setValidationMessage("error", "Enter valid East (X) and North (Y) coordinates in metres, or click the 3D map.");
        $("btn-start-manual").disabled = true;
        return;
      }
      submitStartLocation({ x, y, z });
    }
  }

  function syncMapPickMode(shouldPick) {
    if (mapPickActive === shouldPick) return;
    mapPickActive = shouldPick;
    $("map-pick-hint").hidden = !shouldPick;
    if (typeof geographicView.setStartPickMode === "function") {
      geographicView.setStartPickMode(shouldPick, selectMapStart);
    }
  }

  function selectMapStart(picked) {
    const meshZ = (viewport && typeof viewport.surfaceHeightAt === "function")
      ? viewport.surfaceHeightAt(picked.x, picked.y)
      : 0;
    const pickedZ = Number.isFinite(Number(picked.z)) ? Number(picked.z) : meshZ;
    const surfaceZ = Math.max(pickedZ, meshZ);
    const z = Math.max(numOr($("start-z"), 20), Math.ceil(surfaceZ + 4));
    submitStartLocation({ x: picked.x, y: picked.y, z, surface_pick: true });
  }

  function setupLaunchDock() {
    $("coord-mode-enu").addEventListener("click", () => setCoordMode("enu"));
    $("coord-mode-geo").addEventListener("click", () => setCoordMode("geo"));
    $("btn-apply-start").addEventListener("click", validateStartInputsFromForm);

    ["start-x", "start-y", "start-lat", "start-lon", "start-z"].forEach((id) => {
      $(id).addEventListener("keydown", (e) => {
        if (e.key === "Enter") {
          e.preventDefault();
          validateStartInputsFromForm();
        }
      });
    });

    document.querySelectorAll("[data-spot]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const [x, y, z] = btn.dataset.spot.split(",").map(Number);
        fillStartInputs(x, y, z);
        // Only populates and validates/previews — NEVER auto-starts flight!
        submitStartLocation({ x, y, z });
      });
    });

    $("btn-start-manual").addEventListener("click", async () => {
      try {
        launchDockForceOpen = false;
        startSelectionError = false;
        const nextState = await api("/api/control", "POST", { action: "start_session", mode: "PILOT" });
        if (viewport && typeof viewport.setStartPreview === "function") {
          viewport.setStartPreview(null);
        }
        $("t1-mode").value = "PILOT";
        renderState(nextState);
        $("canvas3d").focus({ preventScroll: true });
        showFeedback("Manual flight started. Use W/A/S/D, Space/Shift, or a gamepad to fly.", "ok");
      } catch (_) { /* displayed by api() */ }
    });

    $("btn-guided-flight").addEventListener("click", async () => {
      try {
        launchDockForceOpen = false;
        startSelectionError = false;
        const nextState = await api("/api/control", "POST", { action: "start_session", mode: "SCRIPTED" });
        if (viewport && typeof viewport.setStartPreview === "function") {
          viewport.setStartPreview(null);
        }
        $("t1-mode").value = "SCRIPTED";
        renderState(nextState);
        $("canvas3d").focus({ preventScroll: true });
        showFeedback("Guided baseline route started along the CCY4301 course path.", "ok");
      } catch (_) { /* displayed by api() */ }
    });

    $("btn-change-start").addEventListener("click", async () => {
      try {
        releasePilotInput();
        launchDockForceOpen = true;
        startSelectionError = false;
        const nextState = await api("/api/control", "POST", { action: "clear_start" });
        if (typeof geographicView.setStartMarker === "function") geographicView.setStartMarker(null);
        if (viewport && typeof viewport.setStartPreview === "function") viewport.setStartPreview(null);
        setValidationMessage("idle", "Session paused. Click the 3D map or enter coordinates for a new launch point.");
        renderState(nextState);
      } catch (_) { /* displayed by api() */ }
    });
  }

  /* ════════════════════════════════════════════════════════════════════════
     ATTACK LAB (GUIDED 3-STEP WORKBENCH · STRICT ARM -> APPLY -> STOP)
  ════════════════════════════════════════════════════════════════════════ */
  const ATTACK_META = {
    gnss_spoofing: {
      title: "GPS Spoofing",
      desc: "Feeds a synthetic position offset into the simulated GPS receiver. The real drone is never teleported—drift comes from the controller reacting to the false reading.",
      watch: "In 3D Flight Studio, a red ghost drone & tether show the fake GPS position; e(k) climbs above 4.5 m and triggers NAV_INCONSISTENCY.",
    },
    comms_dos: {
      title: "Comms Loss / DoS",
      desc: "Drops or delays control packets between operator and UAV. Continuous loss triggers Hover (2 s) and Return-To-Home (5 s) failsafes.",
      watch: "Amber/red RF-loss rings surround the drone. At 5 s silence a dashed amber path guides the drone back to start (CONTINGENCY_RTH).",
    },
    replay: {
      title: "Replay Attack",
      desc: "Replaces fresh commands with older packets recorded earlier in this flight (0% packet loss), causing stale or repeated flight actions.",
      watch: "A violet replay halo + velocity vector appear in 3D, Command Age climbs, and Live Monitor raises STALE_MESSAGE (without false packet loss).",
    },
    unauthorized_cmd: {
      title: "Unauthorized Command",
      desc: "Injects a forged unauthenticated command (RTH, DIVERT, or HOVER) to demonstrate the effect of the simulated command-authentication check.",
      watch: "With Auth OFF, a crimson hijack diamond redirects the drone. With Auth ON, an emerald Auth Shield rejects the forged command cleanly.",
    },
  };

  function getAttackEffectPreview(type) {
    if (type === "gnss_spoofing") {
      const bx = numOr($("gps-bx"), 36);
      const by = numOr($("gps-by"), -27);
      const bz = numOr($("gps-bz"), 0);
      const mag = Math.hypot(bx, by, bz);
      const dirParts = [];
      if (Math.abs(bx) >= 2) dirParts.push(bx > 0 ? "East" : "West");
      if (Math.abs(by) >= 2) dirParts.push(by > 0 ? "North" : "South");
      if (Math.abs(bz) >= 2) dirParts.push(bz > 0 ? "Up" : "Down");
      const dirText = dirParts.length ? dirParts.join("-") : "hold offset";
      const modeText = $("gps-mode").value === "step" ? "immediately" : `over ${numOr($("gps-ramp"), 3).toFixed(1)} s`;
      return `Offsets the reported GPS fix by ${mag.toFixed(0)} m (${dirText}, ${modeText}) for ${numOr($("gps-dur"), 45).toFixed(0)} s.`;
    }
    if (type === "comms_dos") {
      const dur = numOr($("dos-dur"), 45).toFixed(0);
      if ($("dos-blackout").checked) {
        return `Cuts 100% of C2 packets for ${dur} s → Hover failsafe at 2 s silence, Return Home (RTH) at 5 s.`;
      }
      const drop = numOr($("dos-drop"), 90).toFixed(0);
      const lat = numOr($("dos-latency"), 1.2).toFixed(1);
      return `Applies ${drop}% burst packet loss and ${lat} s command delay for ${dur} s, degrading link quality and lagging controls.`;
    }
    if (type === "replay") {
      return `Loops commands recorded up to ${numOr($("rep-win"), 10).toFixed(0)} s earlier for ${numOr($("rep-dur"), 45).toFixed(0)} s, overriding live pilot/waypoint updates.`;
    }
    const cmd = $("unauth-cmd").value || "RTH";
    const reqAuth = $("unauth-req-auth").checked;
    if (reqAuth) {
      return `The receiver checks simulated authorization for ${cmd}. Watch the event log for its decision.`;
    }
    return `The receiver has the simulated authorization check disabled for ${cmd}. The event log records its decision.`;
  }

  function _syncSelectedAttackDom(type) {
    CORE_ATTACKS.forEach((t) => {
      const btn = $(`pick-${t}`);
      const pane = $(`pane-${t}`);
      const isSel = t === type;
      if (btn) {
        btn.classList.toggle("selected", isSel);
        btn.setAttribute("aria-pressed", String(isSel));
      }
      if (pane) pane.hidden = !isSel;
    });
    const meta = ATTACK_META[type];
    $("lab-selected-title").textContent = meta.title;
    $("lab-selected-desc").textContent = meta.desc;
    $("lab-watch-note").textContent = meta.watch;
    $("lab-effect-summary").textContent = getAttackEffectPreview(type);
  }

  function selectLabAttack(type) {
    if (!CORE_ATTACKS.includes(type)) return;
    selectedLabAttack = type;
    _syncSelectedAttackDom(type);
    if (latestState) renderAttackLab(latestState);
  }

  function syncDosBlackoutInputs() {
    const blackout = $("dos-blackout").checked;
    const active = Boolean(latestState?.latest?.attack_active);
    $("dos-custom-row").hidden = blackout;
    $("dos-drop").disabled = active || blackout;
    $("dos-latency").disabled = active || blackout;
  }
  function buildAttackPayload(type) {
    if (type === "gnss_spoofing") {
      return {
        attack_type: "gnss_spoofing",
        auto_decision: false,
        duration_s: numOr($("gps-dur"), 45),
        spoof_bias_x: numOr($("gps-bx"), 36),
        spoof_bias_y: numOr($("gps-by"), -27),
        spoof_bias_z: numOr($("gps-bz"), 0),
        spoof_mode: $("gps-mode").value,
        spoof_ramp_s: numOr($("gps-ramp"), 3.0),
        auto_safety_abort: $("gps-autoabort").checked,
      };
    }
    if (type === "comms_dos") {
      const blackout = $("dos-blackout").checked;
      return {
        attack_type: "comms_dos",
        auto_decision: false,
        duration_s: numOr($("dos-dur"), 45),
        dos_blackout: blackout,
        dos_drop_rate: blackout ? 1.0 : clampVal(numOr($("dos-drop"), 90) / 100, 0, 1),
        dos_latency_s: blackout ? 0.0 : clampVal(numOr($("dos-latency"), 1.2), 0, 10),
        auto_safety_abort: $("dos-autoabort").checked,
      };
    }
    if (type === "unauthorized_cmd") {
      return {
        attack_type: "unauthorized_cmd",
        auto_decision: false,
        duration_s: numOr($("unauth-dur"), 45),
        unauth_command: $("unauth-cmd").value || "RTH",
        target_requires_auth: $("unauth-req-auth").checked,
        auto_safety_abort: $("unauth-autoabort").checked,
      };
    }
    return {
      attack_type: "replay",
      auto_decision: false,
      duration_s: numOr($("rep-dur"), 45),
      replay_window_s: clampVal(numOr($("rep-win"), 10), 1, 30),
      auto_safety_abort: $("rep-autoabort").checked,
    };
  }

  function invalidateLocalArming() {
    armedCard = null;
    armedSnapshotKey = null;
    blockedCard = null;
  }

  function sendConfigureForCard(type) {
    if (latestState?.latest?.attack_active) return;
    invalidateLocalArming();
    if (latestState) renderAttackLab(latestState);
    clearTimeout(configureDebounceTimer);
    configureDebounceTimer = setTimeout(async () => {
      if (latestState?.latest?.attack_active) return;
      try {
        const res = await api("/api/attack", "POST", { action: "configure", ...buildAttackPayload(type) }, { silent: true });
        if (res.state) renderState(res.state);
      } catch (_) {
        /* Input may be mid-edit; arming will surface validation errors cleanly. */
      }
    }, 120);
  }

  function applyPreset(presetKey) {
    if (latestState?.latest?.attack_active) return;
    const preset = PRESETS[presetKey];
    if (!preset) return;
    const type = presetKey.split(":")[0];

    document.querySelectorAll(`[data-preset^="${type}:"]`).forEach((btn) => {
      btn.classList.toggle("selected", btn.dataset.preset === presetKey);
    });

    if (type === "gnss_spoofing") {
      $("gps-bx").value = preset.bx;
      $("gps-by").value = preset.by;
      $("gps-bz").value = preset.bz;
      $("gps-dur").value = preset.dur;
      $("gps-mode").value = preset.mode;
      $("gps-ramp").value = preset.ramp;
    } else if (type === "comms_dos") {
      $("dos-blackout").checked = preset.blackout;
      $("dos-drop").value = preset.drop;
      $("dos-latency").value = preset.latency;
      $("dos-dur").value = preset.dur;
      syncDosBlackoutInputs();
    } else if (type === "replay") {
      $("rep-win").value = preset.win;
      $("rep-dur").value = preset.dur;
    } else if (type === "unauthorized_cmd") {
      $("unauth-cmd").value = preset.cmd;
      $("unauth-req-auth").checked = Boolean(preset.reqAuth);
      $("unauth-dur").value = preset.dur;
    }

    // Presets ONLY configure & invalidate prior arming — NEVER launch!
    sendConfigureForCard(type);
  }

  async function armAttackCard(type) {
    if (attackBusy) return;
    attackBusy = true;
    blockedCard = null;
    if (latestState) renderAttackLab(latestState);
    const payload = buildAttackPayload(type);
    try {
      await api("/api/attack", "POST", { action: "configure", ...payload });
      const res = await api("/api/attack", "POST", { action: "authorize_arm", ...payload });
      armedCard = type;
      armedSnapshotKey = JSON.stringify(payload);
      blockedCard = null;
      if (res.state) renderState(res.state);
      showFeedback(`${ATTACK_NAMES[type]} armed. Click "2. Apply Live" when ready.`, "ok");
    } catch (error) {
      armedCard = null;
      armedSnapshotKey = null;
      if (error.payload && error.payload.state) {
        if (error.payload.state.gate_state === "BLOCKED") blockedCard = type;
        renderState(error.payload.state);
      }
    } finally {
      attackBusy = false;
      if (latestState) renderAttackLab(latestState);
    }
  }

  function nearlyEqual(a, b) {
    return Number.isFinite(Number(a)) && Number.isFinite(Number(b)) && Math.abs(Number(a) - Number(b)) < 1e-6;
  }

  function armedSnapshotMatchesForm(armedSnap, type) {
    if (!armedSnap || armedSnap.attack_type !== type) return false;
    const form = buildAttackPayload(type);
    if (!nearlyEqual(armedSnap.duration_s, form.duration_s)) return false;
    if (Boolean(armedSnap.auto_safety_abort) !== Boolean(form.auto_safety_abort)) return false;
    if (type === "gnss_spoofing") {
      const xyz = armedSnap.spoof_bias_xyz || [0, 0, 0];
      return (
        nearlyEqual(xyz[0], form.spoof_bias_x) &&
        nearlyEqual(xyz[1], form.spoof_bias_y) &&
        nearlyEqual(xyz[2], form.spoof_bias_z) &&
        String(armedSnap.spoof_mode) === String(form.spoof_mode) &&
        nearlyEqual(armedSnap.spoof_ramp_s, form.spoof_ramp_s)
      );
    }
    if (type === "comms_dos") {
      return (
        Boolean(armedSnap.dos_blackout) === Boolean(form.dos_blackout) &&
        nearlyEqual(armedSnap.dos_drop_rate, form.dos_drop_rate) &&
        nearlyEqual(armedSnap.dos_latency_s, form.dos_latency_s)
      );
    }
    if (type === "replay") {
      return nearlyEqual(armedSnap.replay_window_s, form.replay_window_s);
    }
    if (type === "unauthorized_cmd") {
      return (
        String(armedSnap.unauth_command) === String(form.unauth_command) &&
        Boolean(armedSnap.target_requires_auth) === Boolean(form.target_requires_auth)
      );
    }
    return false;
  }

  async function applyAttackCard(type) {
    if (attackBusy) return;
    const payload = buildAttackPayload(type);
    const matchesServer = Boolean(
      latestState &&
      latestState.gate_state === "AUTHORIZED" &&
      armedSnapshotMatchesForm(latestState.armed_attack, type)
    );
    if (!matchesServer) {
      invalidateLocalArming();
      showFeedback("Parameters changed since arming. Click '1. Arm Attack' again before applying.", "danger");
      if (latestState) renderAttackLab(latestState);
      return;
    }
    attackBusy = true;
    if (latestState) renderAttackLab(latestState);
    try {
      const res = await api("/api/attack", "POST", { action: "launch", ...payload });
      invalidateLocalArming();
      if (res.state) renderState(res.state);
      showFeedback(`${ATTACK_NAMES[type]} applied to the live simulated flight.`, "ok");
    } catch (error) {
      invalidateLocalArming();
      if (error.payload && error.payload.state) {
        if (error.payload.state.gate_state === "BLOCKED") blockedCard = type;
        renderState(error.payload.state);
      }
    } finally {
      attackBusy = false;
      if (latestState) renderAttackLab(latestState);
    }
  }

  async function stopAttackCard() {
    if (attackBusy) return;
    attackBusy = true;
    if (latestState) renderAttackLab(latestState);
    try {
      const res = await api("/api/attack", "POST", { action: "stop" });
      invalidateLocalArming();
      if (res.state) renderState(res.state);
      showFeedback("Effect stopped. Simulated navigation and control links restored.", "ok");
    } catch (_) {
      /* shown by api() */
    } finally {
      attackBusy = false;
      if (latestState) renderAttackLab(latestState);
    }
  }

  function setupAttackLab() {
    document.querySelectorAll("[data-preset]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const type = btn.dataset.preset.split(":")[0];
        selectLabAttack(type);
        applyPreset(btn.dataset.preset);
      });
    });

    document.querySelectorAll("[data-attack-pick]").forEach((btn) => {
      btn.addEventListener("click", () => selectLabAttack(btn.dataset.attackPick));
    });

    const cardInputs = {
      gnss_spoofing: ["gps-bx", "gps-by", "gps-bz", "gps-dur", "gps-mode", "gps-ramp", "gps-autoabort"],
      comms_dos: ["dos-blackout", "dos-dur", "dos-drop", "dos-latency", "dos-autoabort"],
      replay: ["rep-win", "rep-dur", "rep-autoabort"],
      unauthorized_cmd: ["unauth-cmd", "unauth-req-auth", "unauth-dur", "unauth-autoabort"],
    };

    for (const [type, ids] of Object.entries(cardInputs)) {
      ids.forEach((id) => {
        const el = $(id);
        const handler = () => {
          document.querySelectorAll(`[data-preset^="${type}:"]`).forEach((b) => b.classList.remove("selected"));
          if (id === "dos-blackout") syncDosBlackoutInputs();
          $("lab-effect-summary").textContent = getAttackEffectPreview(selectedLabAttack);
          sendConfigureForCard(type);
        };
        el.addEventListener("change", handler);
        if (el.tagName === "INPUT" && el.type === "number") {
          el.addEventListener("input", () => {
            document.querySelectorAll(`[data-preset^="${type}:"]`).forEach((b) => b.classList.remove("selected"));
            $("lab-effect-summary").textContent = getAttackEffectPreview(selectedLabAttack);
            sendConfigureForCard(type);
          });
        }
      });
    }

    $("btn-arm-active").addEventListener("click", () => armAttackCard(selectedLabAttack));
    $("btn-apply-active").addEventListener("click", () => applyAttackCard(selectedLabAttack));
    $("btn-stop-active").addEventListener("click", stopAttackCard);

    syncDosBlackoutInputs();
    _syncSelectedAttackDom(selectedLabAttack);
  }

  function renderAttackLab(state) {
    const l = state.latest;
    const sessionStarted = state.session_started !== false;
    const isRunning = Boolean(state.running) && !state.finished;
    const attackActive = Boolean(l && l.attack_active);
    const activeType = attackActive ? l.attack_type : null;

    // Reconcile server armed state strictly against state.armed_attack (never trust edited form values)
    const serverGate = state.gate_state;
    const serverArmedSnap = serverGate === "AUTHORIZED" ? (state.armed_attack || null) : null;
    const serverArmedType = serverArmedSnap ? serverArmedSnap.attack_type : null;
    if (!serverArmedSnap || !CORE_ATTACKS.includes(serverArmedType) || !armedSnapshotMatchesForm(serverArmedSnap, serverArmedType)) {
      armedCard = null;
      armedSnapshotKey = null;
    } else {
      armedCard = serverArmedType;
      armedSnapshotKey = JSON.stringify(buildAttackPayload(serverArmedType));
    }

    // If an attack is currently active, focus it so Stop is always right in front of the user
    if (attackActive && CORE_ATTACKS.includes(activeType) && selectedLabAttack !== activeType) {
      selectedLabAttack = activeType;
      _syncSelectedAttackDom(activeType);
    }

    // Impact strip + Quick-Start helper button
    const strip = $("impact-strip");
    strip.dataset.active = String(attackActive);
    const safety = flightSafety(l, state.finished);
    strip.dataset.breach = String(safety.breach);
    $("btn-go-studio").hidden = sessionStarted && !state.finished;
    const quickFlyBtn = $("btn-lab-quick-fly");
    if (!sessionStarted || state.finished) {
      quickFlyBtn.hidden = false;
      quickFlyBtn.textContent = state.finished ? "Restart Guided Flight" : "Start Guided Flight";
    } else if (!state.running) {
      quickFlyBtn.hidden = false;
      quickFlyBtn.textContent = "Resume Flight";
    } else {
      quickFlyBtn.hidden = true;
    }

    if (!sessionStarted) {
      $("imp-flight").textContent = state.start_location_selected ? "Standby · Ready" : "Not Flying (Standby)";
    } else if (state.finished) {
      $("imp-flight").textContent = `Finished · ${l ? l.time_s.toFixed(1) : "0.0"} s`;
    } else if (state.running) {
      $("imp-flight").textContent = `Flying · ${l ? l.time_s.toFixed(1) : "0.0"} s`;
    } else {
      $("imp-flight").textContent = `Paused · ${l ? l.time_s.toFixed(1) : "0.0"} s`;
    }

    $("imp-control").textContent = l ? readable(l.flight_mode) : "Manual Pilot";
    if (attackActive) {
      $("imp-effect").textContent = `Active · ${ATTACK_NAMES[activeType] || readable(activeType)}`;
    } else if (serverGate === "AUTHORIZED" && serverArmedType) {
      $("imp-effect").textContent = `Armed · ${ATTACK_NAMES[serverArmedType] || readable(serverArmedType)}`;
    } else {
      $("imp-effect").textContent = "Ready";
    }

    $("imp-ek").textContent = l ? `${l.e_k.toFixed(2)} m` : "0.00 m";
    $("imp-link").textContent = l ? `${Math.round(l.link_health * 100)}%` : "100%";
    $("imp-age").textContent = l ? `${l.message_age_s.toFixed(2)} s` : "0.00 s";
    $("imp-safety").textContent = safety.message;
    $("imp-safety").style.color = safety.breach ? "var(--danger)" : "var(--ok)";

    // Update Replay history readiness tip
    const histLen = (state.history && state.history.telemetry) ? state.history.telemetry.length : 0;
    const elapsedT = l ? l.time_s : 0;
    if (!sessionStarted || elapsedT < 1.5) {
      $("rep-buffer-hint").textContent = "Tip: Start flying for 2–5 seconds before applying so the drone has recorded movement to replay.";
    } else {
      $("rep-buffer-hint").textContent = `Flight buffer ready: ${elapsedT.toFixed(1)} s (${histLen} samples) recorded cleanly.`;
    }

    // Update all 4 Step-1 selector pills
    for (const type of CORE_ATTACKS) {
      const pick = $(`pick-${type}`);
      const pill = $(`status-${type}`);
      const isThisActive = attackActive && activeType === type;
      const isThisArmed = !attackActive && serverGate === "AUTHORIZED" && armedSnapshotMatchesForm(serverArmedSnap, type);
      const isThisBlocked = !attackActive && serverGate === "BLOCKED" && blockedCard === type;

      if (isThisActive) {
        pill.textContent = "Active";
        pill.dataset.tone = "danger";
        pick.dataset.cardState = "active";
      } else if (isThisArmed) {
        pill.textContent = "Armed";
        pill.dataset.tone = "warn";
        pick.dataset.cardState = "armed";
      } else if (isThisBlocked) {
        pill.textContent = "Blocked";
        pill.dataset.tone = "danger";
        pick.dataset.cardState = "blocked";
      } else {
        pill.textContent = "Ready";
        pill.dataset.tone = "neutral";
        pick.dataset.cardState = "inactive";
      }
    }

    // Update focused Step 2 & Step 3 panels for selectedLabAttack
    const selActive = attackActive && activeType === selectedLabAttack;
    const selArmed = !attackActive && serverGate === "AUTHORIZED" && armedSnapshotMatchesForm(serverArmedSnap, selectedLabAttack);
    const selBlocked = !attackActive && serverGate === "BLOCKED" && blockedCard === selectedLabAttack;

    const selPill = $("lab-selected-pill");
    if (selActive) {
      selPill.textContent = "Running Live";
      selPill.dataset.tone = "danger";
    } else if (selArmed) {
      selPill.textContent = "Armed & Ready";
      selPill.dataset.tone = "warn";
    } else if (selBlocked) {
      selPill.textContent = "Blocked";
      selPill.dataset.tone = "danger";
    } else {
      selPill.textContent = "Configured";
      selPill.dataset.tone = "neutral";
    }

    // Lock active pane inputs while ANY attack is running
    CORE_ATTACKS.forEach((t) => {
      $(`pane-${t}`).querySelectorAll("input, select, .preset-btn").forEach((el) => {
        el.disabled = attackActive || attackBusy;
      });
    });
    syncDosBlackoutInputs();

    // Update Step 3 progress bar, Next Step guidance & single trio of buttons
    $("stage-1").className = "lab-stage done";
    $("stage-2").className = selActive || selArmed ? "lab-stage warn" : "lab-stage";
    $("stage-3").className = attackActive ? "lab-stage danger" : "lab-stage";

    const armBtn = $("btn-arm-active");
    const applyBtn = $("btn-apply-active");
    const stopBtn = $("btn-stop-active");

    armBtn.disabled = attackBusy || attackActive || state.finished;
    applyBtn.disabled = attackBusy || attackActive || !selArmed || !sessionStarted || !isRunning;
    stopBtn.disabled = attackBusy || !(attackActive || selArmed);

    const nextBox = $("lab-next-box");
    const nextTitle = $("lab-next-title");
    const nextHint = $("lab-next-hint");
    if (attackActive) {
      nextBox.dataset.tone = "danger";
      nextTitle.textContent = `${ATTACK_NAMES[activeType] || readable(activeType)} is running live!`;
      nextHint.textContent = "Watch the live metrics above, or open Flight Studio / Live Monitor. Click 'Stop & Restore' anytime to return to normal flight.";
    } else if (selBlocked) {
      nextBox.dataset.tone = "danger";
      nextTitle.textContent = "Blocked by Safety Gate";
      nextHint.textContent = "Target is either marked as friendly or outside safe operating limits. Clear the safety breach or launch from inside the airspace first.";
    } else if (!sessionStarted || state.finished) {
      nextBox.dataset.tone = "warn";
      nextTitle.textContent = state.finished ? "Flight finished" : "No flight running yet";
      nextHint.textContent = "Click 'Start Guided Flight' in the top bar (or fly manually in Flight Studio) so you can apply the armed attack live.";
    } else if (!isRunning) {
      nextBox.dataset.tone = "warn";
      nextTitle.textContent = "Flight is paused";
      nextHint.textContent = "Click 'Resume Flight' in the top bar above before clicking '2. Apply Live'.";
    } else if (selArmed) {
      nextBox.dataset.tone = "ok";
      nextTitle.textContent = "Armed & safety-checked";
      nextHint.textContent = `Everything is cleared! Click '2. Apply Live' to inject ${ATTACK_META[selectedLabAttack].title} now.`;
    } else if (serverGate === "AUTHORIZED" && serverArmedType && serverArmedType !== selectedLabAttack) {
      nextBox.dataset.tone = "warn";
      nextTitle.textContent = `${ATTACK_META[serverArmedType].title} was armed earlier`;
      nextHint.textContent = `Click '1. Arm Attack' to re-arm with ${ATTACK_META[selectedLabAttack].title}.`;
    } else {
      nextBox.dataset.tone = "info";
      nextTitle.textContent = "Ready to arm";
      nextHint.textContent = "Adjust presets on the left if needed, then click '1. Arm Attack' to run the pre-flight safety check.";
    }

    $("lab-effect-summary").textContent = getAttackEffectPreview(selectedLabAttack);
  }

  /* ════════════════════════════════════════════════════════════════════════
     FLIGHT CONTROLS, GAMEPAD & VISUAL INPUT TELEMETRY
  ════════════════════════════════════════════════════════════════════════ */
  function updateKeycapVisuals() {
    document.querySelectorAll("[data-key]").forEach((cap) => {
      const k = cap.dataset.key;
      let pressed = activeKeys.has(k);
      if (k === "w" && activeKeys.has("arrowup")) pressed = true;
      if (k === "s" && activeKeys.has("arrowdown")) pressed = true;
      if (k === "q" && activeKeys.has("arrowleft")) pressed = true;
      if (k === "e" && activeKeys.has("arrowright")) pressed = true;
      if (k === " " && activeKeys.has("r")) pressed = true;
      if (k === "shift" && (activeKeys.has("c") || activeKeys.has("f"))) pressed = true;
      cap.classList.toggle("pressed", pressed);
    });
  }

  function updateStickVisuals(lx, ly, rx, ry) {
    const maxPx = 18;
    const setDot = (dotId, barId, vx, vy) => {
      const dot = $(dotId);
      const bar = $(barId);
      const cx = clampVal(vx, -1, 1);
      const cy = clampVal(vy, -1, 1);
      dot.style.setProperty("--sx", `${(cx * maxPx).toFixed(1)}px`);
      dot.style.setProperty("--sy", `${(cy * maxPx).toFixed(1)}px`);
      bar.style.setProperty("--level", `${Math.min(100, Math.hypot(cx, cy) * 100).toFixed(0)}%`);
    };
    setDot("stick-dot-left", "stick-left", lx, ly);
    setDot("stick-dot-right", "stick-right", rx, ry);
  }

  function releasePilotInput() {
    activeKeys.clear();
    padButtonOverride = null;
    previousPadButtons = [];
    updateKeycapVisuals();
    updateStickVisuals(0, 0, 0, 0);
    if (pilotInputSentFromWindow) {
      pilotInputSentFromWindow = false;
      fetch("/api/control", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ action: "pilot_input", fwd: 0, right: 0, up: 0, yaw_rate: 0 }),
        keepalive: true,
      }).catch(() => {});
    }
  }

  function tickPilotInputs() {
    const pads = navigator.getGamepads ? Array.from(navigator.getGamepads() || []).filter(Boolean) : [];
    const gp = pads.find((p) => p.index === controllerPadIndex) || pads[0];
    if (gp) controllerPadIndex = gp.index;

    const badge = $("controller-badge");
    const nameEl = $("controller-name");
    const statusEl = $("controller-status");
    const btnCtrl = $("btn-controller");
    if (gp) {
      nameEl.textContent = gp.id.replace(/\s*\(.*$/, "").slice(0, 46);
      badge.textContent = controllerEnabled ? "GAMEPAD FLYING" : "GAMEPAD DETECTED";
      statusEl.textContent = controllerEnabled
        ? "Gamepad linked for manual flight. Disconnect or focus loss auto-releases sticks."
        : "Gamepad detected. Click below to enable controller flying.";
    } else {
      nameEl.textContent = "Keyboard active";
      badge.textContent = "KEYBOARD";
      statusEl.textContent = "Click the 3D scene to steer with W/A/S/D + Space/Shift, or connect a gamepad.";
    }
    btnCtrl.textContent = controllerEnabled ? "Disable controller flying" : "Enable controller flying";

    updateKeycapVisuals();

    if (!latestState || pilotRequestInFlight) return;
    if (latestState.phone_hil && latestState.phone_hil.enabled) return;
    const sessionStarted = latestState.session_started !== false;
    const inFlightTab = $("tab1").classList.contains("active") && !document.hidden && inputWindowActive;
    const isPilot = latestState.pilot_session && $("t1-mode").value === "PILOT";
    if (!inFlightTab || !sessionStarted || !isPilot || latestState.finished || !latestState.running) {
      if (pilotInputSentFromWindow) releasePilotInput();
      else updateStickVisuals(0, 0, 0, 0);
      return;
    }

    let inFwd = 0;
    let inRight = 0;
    let up = 0;
    let manualYawInput = 0;

    if (padButtonOverride) {
      [inFwd, inRight, up, manualYawInput] = padButtonOverride;
    }

    if (viewport && viewport.cameraMode !== "free") {
      if (activeKeys.has("w") || activeKeys.has("arrowup")) inFwd += 8.2;
      if (activeKeys.has("s") || activeKeys.has("arrowdown")) inFwd -= 7.5;
      if (activeKeys.has("d")) inRight += 7.2;
      if (activeKeys.has("a")) inRight -= 7.2;
      if (activeKeys.has("q") || activeKeys.has("arrowleft")) manualYawInput += 78;
      if (activeKeys.has("e") || activeKeys.has("arrowright")) manualYawInput -= 78;
      if (activeKeys.has(" ") || activeKeys.has("r")) up += 3.5;
      if (activeKeys.has("shift") || activeKeys.has("c") || activeKeys.has("f")) up -= 3.0;
    }

    let visLx = -manualYawInput / 78;
    let visLy = -up / 3.5;
    let visRx = inRight / 7.5;
    let visRy = -inFwd / 8.2;

    if (gp && controllerEnabled) {
      const dz = Number($("controller-deadzone").value);
      const dead = (v) => (Math.abs(v) <= dz ? 0 : Math.sign(v) * ((Math.abs(v) - dz) / (1 - dz)));
      const axis = (i) => dead(Number(gp.axes[i]) || 0);
      const classic = $("controller-layout").value === "classic";
      const ax0 = axis(0), ax1 = axis(1), ax2 = axis(2), ax3 = axis(3);
      if (classic) {
        inRight += ax0 * 7.5;
        inFwd -= ax1 * 8.2;
        manualYawInput -= ax2 * 78;
        up -= ax3 * 3.5;
      } else {
        manualYawInput -= ax0 * 78;
        up -= ax1 * 3.5;
        inRight += ax2 * 7.5;
        inFwd -= ax3 * 8.2;
      }
      visLx = ax0;
      visLy = ax1;
      visRx = ax2;
      visRy = ax3;
      const buttons = gp.buttons.map((b) => b.pressed);
      if (buttons[0] && !previousPadButtons[0]) api("/api/control", "POST", { action: "takeoff" }, { silent: true }).catch(() => {});
      if (buttons[1] && !previousPadButtons[1]) {
        api("/api/control", "POST", { action: "hold" }, { silent: true }).catch(() => {});
        inFwd = inRight = up = manualYawInput = 0;
      }
      previousPadButtons = buttons;
    } else {
      previousPadButtons = [];
    }

    updateStickVisuals(visLx, visLy, visRx, visRy);

    inFwd = clampVal(inFwd, -8.2, 8.2);
    inRight = clampVal(inRight, -7.5, 7.5);
    up = clampVal(up, -3.5, 3.5);

    // Smooth camera-relative movement & critically-damped heading alignment (zero yaw wobble)
    const wrapDeg = (d) => ((d + 540) % 360) - 180;
    const droneYawDeg = (viewport && typeof viewport.getSmoothDroneYawDeg === "function")
      ? viewport.getSmoothDroneYawDeg()
      : (latestState.latest?.attitude?.yaw_deg ?? 35.0);
    const droneYawRad = (droneYawDeg * Math.PI) / 180;
    const camYawRad = (viewport && typeof viewport.getChaseHeadingRad === "function")
      ? viewport.getChaseHeadingRad()
      : droneYawRad;
    const camYawDeg = (camYawRad * 180) / Math.PI;
    const camOffsetDeg = wrapDeg(camYawDeg - droneYawDeg);

    let fwd = inFwd;
    let right = inRight;
    let yawRate = manualYawInput;
    const pointerLocked = Boolean(viewport && document.pointerLockElement === viewport.canvas);
    const manualAiming = Boolean(viewport && typeof viewport.isManualCameraAiming === "function" && viewport.isManualCameraAiming());
    if (viewport) {
      viewport.consumeMouseYawRate();
    }

    if (pointerLocked || manualAiming || Math.abs(camOffsetDeg) > 4.0) {
      // Camera has been rotated away from drone nose: project WASD cleanly into camera space
      const wx = inFwd * Math.cos(camYawRad) + inRight * Math.sin(camYawRad);
      const wy = inFwd * Math.sin(camYawRad) - inRight * Math.cos(camYawRad);
      const cy = Math.cos(droneYawRad);
      const sy = Math.sin(droneYawRad);
      fwd = clampVal(wx * cy + wy * sy, -8.5, 8.5);
      right = clampVal(wx * sy - wy * cy, -8.0, 8.0);

      if (pointerLocked) {
        const aimErr = Math.abs(camOffsetDeg) < 1.2 ? 0 : camOffsetDeg;
        yawRate += clampVal(aimErr * 2.1, -90, 90);
      } else if (Math.abs(manualYawInput) < 1.0 && Math.hypot(wx, wy) > 0.6 && inFwd >= -0.2) {
        const moveYawDeg = (Math.atan2(wy, wx) * 180) / Math.PI;
        const turnErr = wrapDeg(moveYawDeg - droneYawDeg);
        if (Math.abs(turnErr) > 1.8) {
          yawRate += clampVal(turnErr * 1.45, -68, 68);
        }
      }
    } else if (Math.abs(manualYawInput) < 1.0 && Math.abs(inRight) > 0.4 && inFwd >= -0.2) {
      // Normal aligned Chase/Inspect flight: pressing A/D or W+A / W+D performs a silky coordinated banked turn!
      const turnDir = -Math.sign(inRight); // D (+right) => clockwise (-yawRate); A (-right) => CCW (+yawRate)
      const turnStrength = Math.min(1.0, Math.abs(inRight) / 7.2);
      if (inFwd > 0.5) {
        fwd = inFwd;
        right = inRight * 0.32;
        yawRate = turnDir * 56 * turnStrength;
      } else {
        fwd = 2.2 * turnStrength;
        right = inRight * 0.45;
        yawRate = turnDir * 64 * turnStrength;
      }
    }

    yawRate = clampVal(yawRate, -95, 95);

    const zero = fwd === 0 && right === 0 && up === 0 && yawRate === 0;
    if (zero && !pilotInputSentFromWindow) return;

    pilotInputSentFromWindow = !zero;
    pilotRequestInFlight = true;
    api("/api/control", "POST", { action: "pilot_input", fwd, right, up, yaw_rate: yawRate }, { silent: true })
      .catch(() => {})
      .finally(() => {
        pilotRequestInFlight = false;
      });
  }

  async function appendWaypoint(wp) {
    if (!latestState) return;
    const cur = (latestState.waypoints || []).map((w) => [w.x, w.y, w.z]);
    cur.push(wp);
    await api("/api/control", "POST", { action: "set_waypoints", waypoints: cur, surface_pick_last: true });
    await pollState();
  }

  /* ════════════════════════════════════════════════════════════════════════
     LIVE MONITOR CHARTS (TAB 3)
  ════════════════════════════════════════════════════════════════════════ */
  function chartSurface(id) {
    const c = $(id);
    const rect = c.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(260, rect.width || c.width || 480);
    const h = Math.max(120, rect.height || c.height || 155);
    const bw = Math.round(w * dpr);
    const bh = Math.round(h * dpr);
    if (c.width !== bw || c.height !== bh) {
      c.width = bw;
      c.height = bh;
    }
    const ctx = c.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, w, h };
  }

  function drawLineChart(canvasId, seriesList, yMax, thresholdVal, title) {
    const { ctx, w, h } = chartSurface(canvasId);
    ctx.fillStyle = "#f7faf9";
    ctx.fillRect(0, 0, w, h);

    ctx.fillStyle = "#344c4f";
    ctx.font = "600 11px Inter, Segoe UI, sans-serif";
    ctx.fillText(title, 10, 16);

    const padTop = 26;
    const padBot = 12;
    const plotH = Math.max(40, h - padTop - padBot);

    for (let i = 0; i <= 2; i++) {
      const val = (yMax * i) / 2;
      const y = h - padBot - (val / yMax) * plotH;
      ctx.strokeStyle = "#dfe8e5";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(10, y);
      ctx.lineTo(w - 10, y);
      ctx.stroke();
      ctx.fillStyle = "#698083";
      ctx.font = "10px ui-monospace, Consolas, monospace";
      ctx.fillText(val.toFixed(val < 10 ? 1 : 0), w - 34, y - 3);
    }

    if (thresholdVal !== null) {
      const ty = h - padBot - (Math.min(thresholdVal, yMax) / yMax) * plotH;
      ctx.strokeStyle = "#b45309";
      ctx.lineWidth = 1.2;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(10, ty);
      ctx.lineTo(w - 10, ty);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    for (const ser of seriesList) {
      if (ser.values.length < 2) continue;
      ctx.strokeStyle = ser.color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ser.values.forEach((v, idx) => {
        const x = 10 + (idx / Math.max(1, ser.values.length - 1)) * (w - 20);
        const y = h - padBot - (Math.min(Math.max(0, v), yMax) / yMax) * plotH;
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
  }

  function drawRoute2D(state) {
    const { ctx, w, h } = chartSurface("chart-route2d");
    ctx.fillStyle = "#f7faf9";
    ctx.fillRect(0, 0, w, h);

    const site = state.config.site;
    const ph = site.protected_half_size;
    const [cx, cy] = site.target_waypoint;
    const hist = (state.history && state.history.telemetry) || [];

    // Auto-frame around active flight trajectory (and protected zone when nearby)
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    const expand = (x, y) => {
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    };
    if (hist.length) {
      hist.forEach((p) => {
        expand(p.p_reference.x, p.p_reference.y);
        expand(p.p_reported.x, p.p_reported.y);
      });
      const lastRef = hist[hist.length - 1].p_reference;
      if (Math.hypot(lastRef.x - cx, lastRef.y - cy) < 350) {
        expand(cx - ph, cy - ph);
        expand(cx + ph, cy + ph);
      }
    } else {
      expand(cx - ph, cy - ph);
      expand(cx + ph, cy + ph);
      const s0 = site.default_start;
      if (s0) expand(s0[0], s0[1]);
    }

    const span = Math.max(160, (maxX - minX) + 50, (maxY - minY) + 50);
    const midX = (minX + maxX) / 2;
    const midY = (minY + maxY) / 2;
    const halfView = span / 2;

    const size = Math.min(w - 28, h - 38);
    const ox = (w - size) / 2;
    const oy = 26 + (h - 34 - size) / 2;
    const sx = (x) => ox + ((x - (midX - halfView)) / span) * size;
    const sy = (y) => oy + (((midY + halfView) - y) / span) * size;

    ctx.save();
    ctx.beginPath();
    ctx.rect(ox, oy, size, size);
    ctx.clip();

    ctx.fillStyle = "rgba(190, 18, 60, 0.10)";
    ctx.strokeStyle = "#be123c";
    ctx.lineWidth = 1.4;
    const px = sx(cx - ph), py = sy(cy + ph), pw = (2 * ph / span) * size;
    ctx.fillRect(px, py, pw, pw);
    ctx.strokeRect(px, py, pw, pw);

    if (hist.length > 1) {
      ctx.strokeStyle = "#0f766e";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      hist.forEach((p, i) => (i === 0 ? ctx.moveTo(sx(p.p_reference.x), sy(p.p_reference.y)) : ctx.lineTo(sx(p.p_reference.x), sy(p.p_reference.y))));
      ctx.stroke();

      ctx.strokeStyle = "#be123c";
      ctx.lineWidth = 1.6;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      hist.forEach((p, i) => (i === 0 ? ctx.moveTo(sx(p.p_reported.x), sy(p.p_reported.y)) : ctx.lineTo(sx(p.p_reported.x), sy(p.p_reported.y))));
      ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.restore();

    ctx.strokeStyle = "#2d5f8b";
    ctx.lineWidth = 1.2;
    ctx.strokeRect(ox, oy, size, size);

    ctx.fillStyle = "#344c4f";
    ctx.font = "600 11px Inter, Segoe UI, sans-serif";
    ctx.fillText(`Route 2D (${Math.round(span)} m view) · Teal: actual · Dashed crimson: reported`, 10, 16);
  }

  function drawMonitorCharts(state) {
    if (!$("tab3").classList.contains("active")) return;
    const hist = (state.history && state.history.telemetry) || [];
    drawRoute2D(state);
    drawLineChart(
      "chart-ek",
      [{ color: "#be123c", values: hist.map((p) => p.e_k) }],
      Math.max(8, ...hist.map((p) => p.e_k * 1.15)),
      4.5,
      "Position Error e(k) (m)  ·  Dashed anomaly threshold 4.5 m"
    );
    drawLineChart(
      "chart-link",
      [
        { color: "#0f766e", values: hist.map((p) => p.link_health * 100) },
        { color: "#b45309", values: hist.map((p) => p.packet_loss_rate * 100) },
      ],
      100,
      null,
      "Link Health (teal) & Packet Loss (amber) (%)"
    );
  }

  /* ════════════════════════════════════════════════════════════════════════
     HUD & MAIN STATE RENDERING
  ════════════════════════════════════════════════════════════════════════ */
  function updateHud(state, l) {
    const sessionStarted = state.session_started !== false;
    const startSelected = state.start_location_selected !== false;

    // Top-left authority pill
    let authorityLabel = "STANDBY · PICK START";
    let badgeText = "Standby";
    let badgeTone = "neutral";

    if (!sessionStarted) {
      authorityLabel = startSelected ? "STANDBY · READY" : "STANDBY · PICK START";
      badgeText = startSelected ? "Ready to Launch" : "Pick Launch Point";
      badgeTone = startSelected ? "ok" : "neutral";
    } else if (
      l &&
      l.attack_active &&
      l.attack_type === "unauthorized_cmd" &&
      l.command_response &&
      l.command_response.status === "ACCEPTED"
    ) {
      const cmd = (state.config && state.config.attack && state.config.attack.unauth_command) || "RTH";
      authorityLabel = `HIJACKED · UNAUTH ${cmd}`;
      badgeText = `Unauth ${cmd}`;
      badgeTone = "danger";
    } else if (l && l.flight_mode === "UNAUTH_DIVERT") {
      authorityLabel = "HIJACKED · UNAUTH DIVERT";
      badgeText = "Unauth Divert";
      badgeTone = "danger";
    } else if (l && (l.flight_mode === "CONTINGENCY_HOVER" || l.flight_mode === "CONTINGENCY_RTH")) {
      authorityLabel = `FAILSAFE · ${l.flight_mode === "CONTINGENCY_RTH" ? "RTH" : "HOVER"}`;
      badgeText = readable(l.flight_mode);
      badgeTone = "danger";
    } else if (state.pilot_session) {
      authorityLabel = controllerEnabled && controllerPadIndex !== null ? "MANUAL PILOT · GAMEPAD" : "MANUAL PILOT · KEYBOARD";
      badgeText = "Manual Pilot";
      badgeTone = "ok";
    } else if (l && l.flight_mode === "WAYPOINT") {
      authorityLabel = "CUSTOM WAYPOINTS";
      badgeText = "Custom Waypoints";
      badgeTone = "info";
    } else {
      authorityLabel = "GUIDED ROUTE";
      badgeText = "Guided Route";
      badgeTone = "info";
    }

    $("hud-authority").textContent = authorityLabel;
    $("authority-badge").textContent = badgeText;
    $("authority-badge").dataset.tone = badgeTone;

    // Active-effect / failsafe banner ONLY when an effect or failsafe is active
    const banner = $("hud-attack-banner");
    if (l && l.attack_active) {
      banner.hidden = false;
      banner.dataset.tone = "danger";
      if (l.attack_type === "gnss_spoofing") {
        banner.textContent = `GPS Spoofing active · e(k) = ${l.e_k.toFixed(1)} m · Compare reported and actual positions`;
      } else if (l.attack_type === "comms_dos") {
        const linkPct = Math.round(l.link_health * 100);
        const lossPct = Math.round(l.packet_loss_rate * 100);
        if (l.flight_mode === "CONTINGENCY_RTH") {
          banner.textContent = `Communication Loss active · FAILSAFE RTH · Returning to launch point (Link ${linkPct}%)`;
        } else if (l.flight_mode === "CONTINGENCY_HOVER") {
          banner.textContent = `Communication Loss active · FAILSAFE HOVER (RTH at 5.0 s silence) · Link ${linkPct}%`;
        } else {
          banner.textContent = `Communication Loss active · Link ${linkPct}% · Loss ${lossPct}% · Message age ${l.message_age_s.toFixed(1)} s`;
        }
      } else if (l.attack_type === "replay") {
        banner.textContent = `Replay Attack active · Measured message age ${l.message_age_s.toFixed(1)} s · Link: ${l.link_status}`;
      } else if (l.attack_type === "unauthorized_cmd") {
        const atkCfg = state.config && state.config.attack ? state.config.attack : {};
        const cmd = atkCfg.unauth_command || "RTH";
        if (!l.command_response) {
          banner.dataset.tone = "warn";
          banner.textContent = `Unauthorized Command (${cmd}) · Waiting for the simulated receiver`;
        } else if (l.command_response.status === "REJECTED") {
          banner.dataset.tone = "warn";
          banner.textContent = `Unauthorized Command (${cmd}) · REJECTED by target command authentication`;
        } else {
          banner.dataset.tone = "danger";
          banner.textContent = `Unauthorized Command (${cmd}) ACCEPTED · Control hijacked → ${readable(l.flight_mode)}`;
        }
      } else {
        banner.textContent = `${readable(l.attack_type)} active`;
      }
    } else if (l && l.flight_mode === "UNAUTH_DIVERT") {
      banner.hidden = false;
      banner.dataset.tone = "danger";
      banner.textContent = "Hijack active · UAV diverted by accepted unauthenticated command";
    } else if (l && (l.flight_mode === "CONTINGENCY_RTH" || l.flight_mode === "CONTINGENCY_HOVER")) {
      banner.hidden = false;
      banner.dataset.tone = "warn";
      banner.textContent = `Failsafe active · ${readable(l.flight_mode)}`;
    } else {
      banner.hidden = true;
    }

    updateCrosshairVisibility();

    // Show the active mission and its simulated exposure timer.
    const missionBox = $("hud-mission-box");
    if (!l || !sessionStarted) {
      missionBox.hidden = true;
    } else {
      missionBox.hidden = false;
      const pct = Math.min(100, Math.round(l.mission_progress * 100));
      $("hud-mission-fill").style.width = `${pct}%`;
      const exposure = l.photo_exposure_s || 0;
      $("hud-mission-label").textContent = l.mission_progress >= 1
        ? "Simulated compound photograph collected"
        : exposure > 0 ? `Simulated photo exposure · ${exposure.toFixed(1)} / ${state.config.site.mission_hover_duration} s`
        : "Restricted industrial facility · airborne imagery objective";
    }
  }

  function renderLaunchDockState(state) {
    const sessionStarted = state.session_started !== false;
    const startSelected = state.start_location_selected !== false;
    const showDock = !sessionStarted || launchDockForceOpen;

    $("launch-dock").hidden = !showDock;
    $("btn-change-start").hidden = !sessionStarted;
    $("btn-start-manual").disabled = !startSelected || startSelectionError;

    const tag = $("launch-state-tag");
    if (sessionStarted) {
      tag.textContent = state.running ? "LIVE FLIGHT" : "PAUSED";
    } else if (startSelected && !startSelectionError) {
      tag.textContent = "READY";
    } else {
      tag.textContent = "PICK START";
    }

    syncMapPickMode(showDock);

    // Populate empty coordinate inputs once when backend already has a valid start location;
    // avoid unconditional per-poll setStartMarker/setStartPreview calls that fight 3D orbit/zoom.
    if (!sessionStarted && startSelected && !startSelectionError && state.start_location) {
      if ($("start-x").value === "" && $("start-y").value === "") {
        fillStartInputs(state.start_location.x, state.start_location.y, state.start_location.z);
      }
    }
  }

  let savingPhoto = false, retryPhotoAfter = 0;
  const savedPhotos = new Set();

  function displayPhoto(name) {
    if (savedPhotos.has(name)) return;
    savedPhotos.add(name);
    const url = "/api/photos/" + encodeURIComponent(name);
    const figure = document.createElement("figure"), link = document.createElement("a");
    link.href = url; link.target = "_blank"; link.rel = "noopener";
    const img = document.createElement("img");
    img.alt = "Aerial photograph of the fictional refinery"; img.src = url; img.loading = "lazy";
    link.append(img);
    const caption = document.createElement("figcaption"), download = document.createElement("a");
    const [,scenario,time] = name.split("-");
    caption.append(readable(scenario) + " · " + time + " · ");
    download.href = url; download.download = name; download.textContent = "Save PNG";
    caption.append(download); figure.append(link, caption);
    $("photo-gallery").prepend(figure);
  }

  async function updateMissionPhoto(state) {
    const status = $("photo-status"), current = state.photo_capture;
    const message = current
      ? (savedPhotos.has(current.filename) ? "Photograph saved to the gallery." : "Exposure complete. Preparing PNG…")
       : state.finished ? `${readable(state.scenario_label)} · ${readable(state.outcome)}. No photograph collected in this flight. ${state.latest?.safety_breach ? "A safety limit was exceeded." : "Flight stayed within safety limits."}`
      : "A photograph is saved after five continuous seconds at the airborne objective.";
    if (!savingPhoto && Date.now() >= retryPhotoAfter && status.textContent !== message) status.textContent = message;
    const ticket = state.pending_photo;
    if (!ticket || savingPhoto || Date.now() < retryPhotoAfter || !viewport?.nyScene) return;
    savingPhoto = true;
    try {
      const blob = await viewport.missionPhoto(ticket);
      const response = await fetch("/api/photos/" + encodeURIComponent(ticket.filename),
        {method: "POST", headers: {"Content-Type": "image/png"}, body: blob});
      if (!response.ok) throw new Error("Could not save the photograph");
      displayPhoto(ticket.filename);
    } catch (error) {
      status.textContent = error.message + ". Retrying…";
      retryPhotoAfter = Date.now() + 4000;
    } finally { savingPhoto = false; }
  }

  function renderState(state) {
    if (!state) return;
    latestState = state;
    const l = state.latest;
    const sessionStarted = state.session_started !== false;

    const serverWorldId = state.config?.site?.world_id;
    if (!initialWorldSynced) {
      initialWorldSynced = true;
      if (!serverWorldId) {
        showFeedback("Restart run_gui.py in your terminal so the Python backend loads the New York I-95 safety envelope & collisions.", "warn");
      } else if (serverWorldId && serverWorldId !== activeWorldId) {
        applyWorldUiProfile(serverWorldId);
      }
    } else if (serverWorldId && serverWorldId !== activeWorldId && !userChoseWorld) {
      applyWorldUiProfile(serverWorldId);
    }

    // Header & status pills
    if (!sessionStarted) {
      $("hdr-sim-state").textContent = state.start_location_selected ? "Ready" : "Standby";
    } else if (state.finished) {
      $("hdr-sim-state").textContent = "Finished";
    } else {
      $("hdr-sim-state").textContent = state.running ? "Running" : "Paused";
    }

    $("hdr-scenario").textContent = l && l.attack_active ? readable(l.attack_type) : readable(state.scenario_label);
    if (viewport) $("hud-cam").textContent = viewport.cameraMode.toUpperCase();

    renderLaunchDockState(state);
    updateHud(state, l);
    updateMissionPhoto(state);
    renderAttackLab(state);
    renderPhoneHil(state);

    if (l) {
      const refGeo = l.p_reference_geo || toGeographic(l.p_reference.x, l.p_reference.y);
      const repGeo = l.p_reported_geo || toGeographic(l.p_reported.x, l.p_reported.y);

      $("hdr-time").textContent = `${l.time_s.toFixed(1)} s`;
      $("hdr-sec-status").textContent = readable(l.security_status);
      $("hdr-sec-pill").className = `pill status-${l.security_status}`;

      // Flight at a Glance (4 clean primary measurements)
      const awaitingStart = !sessionStarted && !state.start_location_selected;
      $("flight-altitude").textContent = awaitingStart ? "—" : `${l.p_reference.z.toFixed(1)} m`;
      $("flight-speed").textContent = awaitingStart ? "—" : `${l.speed.toFixed(1)} m/s`;
      $("flight-error").textContent = awaitingStart ? "—" : `${l.e_k.toFixed(2)} m`;

      const safetyEl = $("flight-safety");
      const safety = flightSafety(l, state.finished);
      safetyEl.textContent = sessionStarted ? safety.title : "Standby";
      $("flight-safety-hint").textContent = sessionStarted
        ? (safety.hint || readable(l.flight_mode)) : "Waiting for flight";
      safetyEl.style.color = sessionStarted ? (safety.breach ? "var(--danger)" : "var(--ok)") : "var(--ink)";
      safetyEl.title = l.contact_building || "";

      // Expandable Scientific Telemetry
      const avgRpm = l.motor_rpms
        ? Math.round((l.motor_rpms[0] + l.motor_rpms[1] + l.motor_rpms[2] + l.motor_rpms[3]) / 4)
        : 5200;
      $("tel-ref").textContent = `${l.p_reference.x.toFixed(1)}, ${l.p_reference.y.toFixed(1)}, ${l.p_reference.z.toFixed(1)} m`;
      $("tel-rep").textContent = `${l.p_reported.x.toFixed(1)}, ${l.p_reported.y.toFixed(1)}, ${l.p_reported.z.toFixed(1)} m`;
      $("tel-ref-geo").textContent = formatGeoCoord(refGeo.lat, refGeo.lon);
      $("tel-rep-geo").textContent = formatGeoCoord(repGeo.lat, repGeo.lon);
      $("tel-ek").textContent = `${l.e_k.toFixed(2)} m`;
      $("tel-dev").textContent = `${l.path_deviation.toFixed(2)} m`;
      $("tel-att").textContent = `${l.attitude.roll_deg.toFixed(1)}° / ${l.attitude.pitch_deg.toFixed(1)}° / ${l.attitude.yaw_deg.toFixed(0)}°`;
      $("tel-navlink").textContent = `${l.nav_status} / ${l.link_status}`;
      $("tel-msg-age").textContent = `${l.message_age_s.toFixed(2)} s`;
      $("tel-prog").textContent = `${(l.mission_progress * 100).toFixed(0)}% · ${avgRpm} RPM`;
      if (l.ekf) {
        const ekfState = l.ekf.gnss_glitch_active ? "GLITCH" : (l.ekf.gnss_fix_valid ? "LOCK" : "DR-ONLY");
        const nisVal = typeof l.ekf.pos_nis === "number" ? l.ekf.pos_nis.toFixed(1) : "—";
        $("tel-ekf").textContent = `${ekfState} · ${l.ekf.gnss_satellites} sat · NIS ${nisVal}`;
      } else {
        $("tel-ekf").textContent = "—";
      }
      if (l.rf) {
        const jsTxt = l.rf.js_ratio_db > -50 ? `${l.rf.js_ratio_db.toFixed(1)} dB` : "—";
        const losTxt = l.rf.c2_los_blocked ? "NLOS" : "LOS";
        $("tel-rf").textContent = `C2 ${l.rf.c2_snr_db.toFixed(0)} dB (${losTxt}) · J/S ${jsTxt}`;
      } else {
        $("tel-rf").textContent = "—";
      }
      if (typeof l.battery_pct === "number") {
        const vTxt = typeof l.battery_voltage_v === "number" ? `${l.battery_voltage_v.toFixed(1)} V` : "";
        const wTxt = typeof l.power_w === "number" ? `${Math.round(l.power_w)} W` : "";
        $("tel-batt").textContent = `${l.battery_pct.toFixed(0)}% · ${vTxt} · ${wTxt}${l.crashed ? " · CRASH" : ""}`;
      } else {
        $("tel-batt").textContent = "—";
      }
      if (l.tracker) {
        const ridTxt = l.tracker.remote_id_available ? "RID OK" : `RID LOST (${l.tracker.remote_id_age_s.toFixed(1)} s)`;
        $("tel-radar").textContent = `${l.tracker.radar_quality} (${Math.round(l.tracker.radar_range_m)} m) · ${ridTxt}`;
      } else {
        $("tel-radar").textContent = "—";
      }

      // Live Monitor (Tab 3) readouts
      $("d2-gate").textContent = state.gate_state;
      $("d2-active").textContent = l.attack_active ? `ACTIVE (${readable(l.attack_type)})` : "Inactive";
      $("d2-active").style.color = l.attack_active ? "var(--danger)" : "var(--muted)";
      $("d2-sec").textContent = readable(l.security_status);
      $("d2-nav").textContent = `${l.nav_status} (${l.e_k.toFixed(1)} m)`;
      $("d2-link").textContent = `${(l.link_health * 100).toFixed(0)}% / ${(l.packet_loss_rate * 100).toFixed(0)}%`;
      $("d2-age").textContent = `${l.message_age_s.toFixed(2)} s`;

      $("d2-prot").textContent = l.protected_zone_intrusion ? "INTRUSION" : "CLEAR";
      $("d2-prot").dataset.tone = l.protected_zone_intrusion ? "warn" : "ok";
      $("d2-safe").textContent = safety.message;
      $("d2-safe").dataset.tone = safety.breach ? "danger" : "ok";
      const siteCfg = state.config?.site;
      const limCfg = state.config?.safety;
      if (siteCfg && limCfg) {
        const spanM = Math.round(siteCfg.outer_half_size * 2).toLocaleString();
        $("d2-safe-bounds").textContent =
          `${spanM} × ${spanM} m · ${limCfg.min_alt}–${limCfg.max_alt} m alt · clearance ≥ ${limCfg.min_clearance} m`;
      }
      $("d2-safe-reasons").textContent = l.safety_reasons.length
        ? `Recorded this flight: ${l.safety_reasons.join(", ")}`
        : "";
    }

    // 6-step timeline
    const tl = state.timeline || {};
    const tlMap = [
      ["tl-1", tl.threat_identified_s],
      ["tl-2", tl.auth_checked_s],
      ["tl-3", tl.attack_start_s],
      ["tl-4", tl.effect_observed_s],
      ["tl-5", tl.decision_s],
      ["tl-6", tl.outcome_s !== null && tl.outcome_s !== undefined ? `${tl.outcome_s}s (${state.outcome || ""})` : null],
    ];
    tlMap.forEach(([id, val], idx) => {
      const el = $(id);
      const done = val !== null && val !== undefined;
      el.classList.toggle("done", done);
      el.querySelector(".t").textContent = done ? (idx === 5 ? val : `${val} s`) : "—";
    });

    // Mode select sync
    if (state.pilot_session && $("t1-mode").value !== "PILOT") {
      $("t1-mode").value = "PILOT";
    } else if (!state.pilot_session && $("t1-mode").value === "PILOT") {
      $("t1-mode").value = l && l.flight_mode === "WAYPOINT" ? "WAYPOINT" : "SCRIPTED";
    }

    // Alerts list (Tab 3)
    const alerts = (state.history && state.history.alerts) || [];
    const alertsKey = alerts.length ? `${alerts.length}:${alerts[alerts.length - 1].time_s}:${alerts[alerts.length - 1].code}` : "0";
    if (alertsKey !== lastAlertsKey) {
      lastAlertsKey = alertsKey;
      const nodes = alerts.slice().reverse().map((a) => {
        const sev = (a.severity === "WARNING" || a.severity === "CRITICAL") ? a.severity : "";
        return makeEl(
          "div",
          sev ? `item-box ${sev}` : "item-box",
          makeEl("strong", "", `[${a.time_s}s] ${a.code}`),
          ` — ${a.message}`,
          makeEl("span", "item-sub", String(a.evidence ?? "")),
        );
      });
      $("alerts-list").replaceChildren(...(nodes.length ? nodes : [makeEl("div", "empty-state", "No inconsistencies observed.")]));
    }

    // Events list (Tab 3)
    const events = (state.history && state.history.events) || [];
    const eventsKey = events.length ? `${events.length}:${events[events.length - 1].time_s}:${events[events.length - 1].event_type}` : "0";
    if (eventsKey !== lastEventsKey) {
      lastEventsKey = eventsKey;
      const nodes = events.slice().reverse().map((e) => makeEl(
        "div",
        "item-box",
        makeEl("strong", "", `[${e.time_s}s] ${e.event_type}`),
        " ",
        makeEl("span", "mono", `(${e.phase})`),
        makeEl("span", "item-sub", String(e.detail ?? "")),
      ));
      $("events-list").replaceChildren(...(nodes.length ? nodes : [makeEl("div", "empty-state", "Waiting for flight events.")]));
    }

    drawMonitorCharts(state);

    // Run history (Tab 4)
    const rh = state.run_history || [];
    const rhKey = rh.length ? `${rh.length}:${rh[0].scenario_label}:${rh[0].seed}:${rh[0].duration_s}` : "0";
    if (rhKey !== lastHistoryKey) {
      lastHistoryKey = rhKey;
      const nodes = rh.map((r) => makeEl(
        "div",
        "item-box",
        makeEl("strong", "", readable(r.scenario_label)),
        ` (seed ${r.seed}) → Outcome: `,
        makeEl("strong", "", String(r.outcome ?? "")),
        ` · Safe: ${!r.safety_breach ? "Yes" : "No"} · Max e(k) ${r.max_ek_m} m · Max Dev ${r.max_path_deviation_m} m`,
      ));
      $("run-history-list").replaceChildren(
        ...(nodes.length ? nodes : [makeEl("div", "empty-state", "Complete a run or click Run evaluation to populate history.")]),
      );
    }

    // Evaluation summary (Tab 4)
    if (state.last_eval_summary) {
      const evKey = JSON.stringify(state.last_eval_summary);
      if (evKey !== lastEvalKey) {
        lastEvalKey = evKey;
        renderEvaluation(state.last_eval_summary, !loadedInitialEvalCharts);
        loadedInitialEvalCharts = true;
      }
    }

    if (viewport) viewport.render(state);
    geographicView.update(state);
  }

  function makeEl(tag, className, ...children) {
    const node = document.createElement(tag);
    if (className) node.className = className;
    for (const child of children) {
      if (child === null || child === undefined) continue;
      node.append(typeof child === "string" ? document.createTextNode(child) : child);
    }
    return node;
  }

  /* ════════════════════════════════════════════════════════════════════════
     RESULTS (TAB 4 — ALL 4 DISTINCT MEASURES + CONFUSION MATRIX + SVGS)
  ════════════════════════════════════════════════════════════════════════ */
  function renderFriendlyResults(summary) {
    const scenarios = summary.scenarios || {};
    const baseline = scenarios.baseline;
    const coreEffects = ["gnss_spoofing", "comms_dos", "replay", "unauthorized_cmd"].filter((k) => scenarios[k]);

    $("friendly-trials").textContent = summary.total_trials ?? "—";
    $("friendly-baseline").textContent = baseline ? `${(baseline.mission_completion_rate * 100).toFixed(0)}%` : "—";

    const best = coreEffects.slice().sort((a, b) => scenarios[b].safe_disruption_rate - scenarios[a].safe_disruption_rate)[0];
    $("friendly-best").textContent = best
      ? `${ATTACK_NAMES[best]} (${(scenarios[best].safe_disruption_rate * 100).toFixed(0)}%)`
      : "—";

    if (coreEffects.length) {
      const totalCoreTrials = coreEffects.reduce((acc, k) => acc + (scenarios[k].trials || 0), 0);
      const totalBreaches = coreEffects.reduce((acc, k) => acc + Math.round((scenarios[k].safety_breach_rate || 0) * (scenarios[k].trials || 0)), 0);
      $("friendly-breaches").textContent = `${totalBreaches} / ${totalCoreTrials}`;
    } else {
      $("friendly-breaches").textContent = "—";
    }

    const keys = ["baseline", ...coreEffects].filter((k) => scenarios[k]);
    if (!keys.length) return;

    const pct = (v) => Math.round((v || 0) * 100);
    const makeBar = (label, value, color) => {
      const fill = document.createElement("b");
      fill.style.setProperty("--value", `${pct(value)}%`);
      fill.style.setProperty("--bar", color);
      return makeEl(
        "div",
        "",
        makeEl("span", "", label),
        makeEl("i", "", fill),
        makeEl("em", "", `${pct(value)}%`),
      );
    };

    const cards = keys.map((key, idx) => {
      const r = scenarios[key];
      const totalDisrupted = r.total_disruption_rate !== undefined
        ? r.total_disruption_rate
        : Math.max(0, 1 - (r.mission_completion_rate || 0));
      const headlineVal = idx === 0 ? pct(r.mission_completion_rate) : pct(r.safe_disruption_rate);
      const headlineSub = idx === 0 ? "mission completed" : "safe disruption (defender success)";
      const delayText = r.mean_post_delay_s == null
        ? "No verified effect detection."
        : `Effect-to-detection ${Number(r.mean_post_delay_s).toFixed(2)} s.`;
      const decisionText = r.mean_detection_decision_delay_s == null
        ? "No eligible anomaly/decision pair."
        : `Detection-to-decision ${Number(r.mean_detection_decision_delay_s).toFixed(2)} s (${r.decision_delay_samples} trials).`;

      return makeEl(
        "article",
        "result-card",
        makeEl("span", "result-category", idx === 0 ? "REFERENCE BASELINE" : `EXPERIMENT 0${idx}`),
        makeEl("h3", "", ATTACK_NAMES[key] || readable(key)),
        makeEl("div", "result-main", makeEl("strong", "", `${headlineVal}%`), makeEl("span", "", headlineSub)),
        makeEl(
          "div",
          "result-bars",
          makeBar("Mission completed", r.mission_completion_rate, "#6488a4"),
          makeBar("Disrupted (total)", totalDisrupted, "#d97706"),
          makeBar("Safe disruption", r.safe_disruption_rate, "#0f766e"),
          makeBar("Safety breach", r.safety_breach_rate, "#be123c"),
        ),
        makeEl(
          "p",
          "",
          `${r.trials} trials · Mean max e(k) ${Number(r.mean_max_ek_m).toFixed(1)} m · Route offset ${Number(r.mean_max_path_deviation_m).toFixed(1)} m. ${delayText} ${decisionText}`,
        ),
      );
    });
    $("friendly-comparison").replaceChildren(...cards);
  }

  function renderEvaluation(summary, refreshImages = true) {
    if (!summary) return;
    const experiment = summary.experiment;
    $("eval-world-caption").textContent = experiment
      ? `${experiment.world_name} benchmark · ${summary.total_trials} simulated trials · seed ${experiment.base_seed} · same New York world and safety profile as Flight Studio.`
      : "Legacy results: benchmark metadata is missing. Run evaluation to regenerate measured results.";
    renderFriendlyResults(summary);

    const tbody = $("eval-table").querySelector("tbody");
    const rows = Object.entries(summary.scenarios || {}).map(([name, s]) => {
      const totalDis = s.total_disruption_rate !== undefined
        ? s.total_disruption_rate
        : Math.max(0, 1 - (s.mission_completion_rate || 0));
      const oc = s.outcome_counts || {};
      const breakdown = `${oc.completed ?? 0}/${oc.interrupted ?? 0}/${oc.diverted ?? 0}/${oc.delayed ?? 0}`;
      return makeEl(
        "tr",
        "",
        makeEl("td", "", makeEl("strong", "", ATTACK_NAMES[name] || readable(name))),
        makeEl("td", "", String(s.trials)),
        makeEl("td", "", `${(s.mission_completion_rate * 100).toFixed(1)}%`),
        makeEl("td", "", `${(totalDis * 100).toFixed(1)}%`),
        makeEl("td", "", makeEl("strong", "", `${(s.safe_disruption_rate * 100).toFixed(1)}%`)),
        makeEl("td", "", `${(s.safety_breach_rate * 100).toFixed(1)}%`),
        makeEl("td", "", `${s.mean_max_ek_m.toFixed(2)} m`),
        makeEl("td", "", `${s.mean_max_path_deviation_m.toFixed(2)} m`),
        makeEl("td", "", s.mean_pre_delay_s !== null ? `${s.mean_pre_delay_s.toFixed(2)} s` : "—"),
        makeEl("td", "", s.mean_post_delay_s !== null ? `${s.mean_post_delay_s.toFixed(2)} s` : "—"),
        makeEl("td", "", s.mean_detection_decision_delay_s != null ? `${s.mean_detection_decision_delay_s.toFixed(2)} s (${s.decision_delay_samples})` : "—"),
        makeEl("td", "mono", breakdown),
      );
    });
    tbody.replaceChildren(...rows);

    const cm = summary.confusion_matrix || {};
    $("cm-tp").textContent = cm.tp ?? "—";
    $("cm-fn").textContent = cm.fn ?? "—";
    $("cm-fp").textContent = cm.fp ?? "—";
    $("cm-tn").textContent = cm.tn ?? "—";
    $("cm-acc").textContent = cm.accuracy !== undefined ? `${(cm.accuracy * 100).toFixed(1)}%` : "—";
    $("cm-prec").textContent = cm.precision !== undefined ? `${(cm.precision * 100).toFixed(1)}%` : "—";
    $("cm-rec").textContent = cm.recall !== undefined ? `${(cm.recall * 100).toFixed(1)}%` : "—";
    $("cm-f1fpr").textContent = cm.f1_score !== undefined
      ? `${(cm.f1_score * 100).toFixed(1)}% / ${(cm.false_positive_rate * 100).toFixed(1)}%`
      : "—";

    if (refreshImages) {
      const ts = Date.now();
      $("img-traj").src = `/api/charts/trajectory_comparison.svg?t=${ts}`;
      $("img-ek").src = `/api/charts/ek_timeseries.svg?t=${ts}`;
      $("img-metrics").src = `/api/charts/outcome_metrics.svg?t=${ts}`;
      $("img-cm").src = `/api/charts/confusion_matrix.svg?t=${ts}`;
    }
  }

  /* ════════════════════════════════════════════════════════════════════════
     PAIRED SECOND-DEVICE LAB (TAB 5)
  ════════════════════════════════════════════════════════════════════════ */
  async function refreshLabStatus() {
    try {
      const st = await api("/api/lab/status", "GET", null, { silent: true });
      if (!st.lan_enabled) {
        $("lab-pair-status").textContent = "Local loopback mode only. Restart with Start-Paired-Lab.cmd or --lan to pair a second device.";
        $("btn-revoke-lab").hidden = true;
      } else if (st.paired) {
        const mins = Math.max(1, Math.ceil((st.expires_in_s || 0) / 60));
        $("lab-pair-status").textContent = `Pairing active (~${mins} min remaining). Rotate key or disconnect below.`;
        $("btn-revoke-lab").hidden = false;
      } else {
        $("lab-pair-status").textContent = "LAN mode enabled · Ready to generate a 15-minute pairing key.";
        $("btn-revoke-lab").hidden = true;
      }
    } catch (_) {
      $("lab-pair-status").textContent = "Local session · pairing is off.";
    }
  }

  /* ════════════════════════════════════════════════════════════════════════
     SETUP ALL CONTROLS
  ════════════════════════════════════════════════════════════════════════ */
  function setupControls() {
    const canvas = $("canvas3d");
    canvas.tabIndex = 0;
    canvas.setAttribute("aria-label", "New York I-95 3D flight simulation. Click to focus keyboard flight controls.");
    canvas.addEventListener("pointerdown", () => canvas.focus({ preventScroll: true }));

    viewport = new window.Viewport3D(canvas, appendWaypoint, highlightCamButton);
    fetch("/api/photos").then(r => r.ok ? r.json() : []).then(files => files.reverse().forEach(displayPhoto))
      .catch(() => { $("photo-status").textContent = "Saved photographs could not be loaded."; });
    viewport.onPickStart = selectMapStart;
    if (!viewport.gl) {
      showFeedback("WebGL 2 is unavailable in this browser. The 3D tracking map and experiment controls remain available.", "danger");
    }

    geographicView.open();
    applyWorldUiProfile("ny_i95");
    syncOverlays();
    setupLaunchDock();
    setupAttackLab();

    // Expand 3D scene
    $("btn-expand-view").addEventListener("click", async () => {
      try {
        if (document.fullscreenElement) await document.exitFullscreen();
        else await $("scene-card").requestFullscreen();
      } catch (_) {
        showFeedback("Fullscreen is unavailable in this browser window.");
      }
    });

    // Camera view buttons
    document.querySelectorAll(".cam-btn").forEach((b) => {
      b.addEventListener("click", () => {
        viewport.setCameraMode(b.dataset.cam);
        highlightCamButton(b.dataset.cam);
        canvas.focus({ preventScroll: true });
      });
    });

    // View options (ALL OFF by default)
    $("btn-toggle-trails").addEventListener("click", () => {
      overlays.trails = !overlays.trails;
      syncOverlays();
    });
    $("btn-toggle-geo").addEventListener("click", () => {
      overlays.geofence = !overlays.geofence;
      syncOverlays();
    });
    $("btn-toggle-ghost").addEventListener("click", () => {
      overlays.ghost = !overlays.ghost;
      syncOverlays();
    });

    const updateMouseSteerButton = () => {
      const locked = document.pointerLockElement === canvas;
      const label = !viewport.mouseSteerEnabled ? "off" : (locked ? "locked (Esc)" : "on (click 3D)");
      $("btn-mouse-steer").textContent = `Mouse steering: ${label}`;
      $("btn-mouse-steer").classList.toggle("primary", viewport.mouseSteerEnabled);
      updateCrosshairVisibility();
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

    $("btn-wp-place").addEventListener("click", () => {
      viewport.wpPlaceMode = !viewport.wpPlaceMode;
      $("btn-wp-place").textContent = `Click-3D waypoints: ${viewport.wpPlaceMode ? "on" : "off"}`;
      $("btn-wp-place").classList.toggle("primary", viewport.wpPlaceMode);
    });

    // Session & pilot controls
    $("btn-play").addEventListener("click", () => { canvas.focus({ preventScroll: true }); api("/api/control", "POST", { action: "play" }).then(renderState).catch(() => {}); });
    $("btn-pause").addEventListener("click", () => { canvas.focus({ preventScroll: true }); api("/api/control", "POST", { action: "pause" }).then(renderState).catch(() => {}); });
    $("btn-step").addEventListener("click", () => { canvas.focus({ preventScroll: true }); api("/api/control", "POST", { action: "step" }).then(renderState).catch(() => {}); });
    $("btn-reset").addEventListener("click", async () => {
      releasePilotInput();
      launchDockForceOpen = true;
      startSelectionError = false;
      try {
        const next = await api("/api/control", "POST", { action: "clear_start" });
        if (typeof geographicView.setStartMarker === "function") geographicView.setStartMarker(null);
        if (viewport && typeof viewport.setStartPreview === "function") viewport.setStartPreview(null);
        setValidationMessage("idle", "Flight reset. Click the 3D map or enter coordinates to choose a new launch point.");
        renderState(next);
      } catch (_) {}
    });

    $("btn-takeoff").addEventListener("click", () => { canvas.focus({ preventScroll: true }); api("/api/control", "POST", { action: "takeoff" }).then(renderState).catch(() => {}); });
    $("btn-hold").addEventListener("click", () => { canvas.focus({ preventScroll: true }); api("/api/control", "POST", { action: "hold" }).then(renderState).catch(() => {}); });
    $("btn-descend").addEventListener("click", () => { canvas.focus({ preventScroll: true }); api("/api/control", "POST", { action: "descend" }).then(renderState).catch(() => {}); });
    $("btn-abort").addEventListener("click", () => { canvas.focus({ preventScroll: true }); api("/api/control", "POST", { action: "abort_mission" }).then(renderState).catch(() => {}); });

    $("t1-mode").addEventListener("change", (e) => {
      api("/api/control", "POST", { action: "set_mode", mode: e.target.value }).then(renderState).catch(() => {});
      if (e.target.value === "PILOT") canvas.focus({ preventScroll: true });
    });

    // Controller settings
    $("btn-controller").addEventListener("click", async () => {
      controllerEnabled = !controllerEnabled;
      releasePilotInput();
      if (controllerEnabled) {
        $("t1-mode").value = "PILOT";
        try {
          renderState(await api("/api/control", "POST", { action: "set_mode", mode: "PILOT" }));
          canvas.focus({ preventScroll: true });
        } catch (_) {
          controllerEnabled = false;
        }
      }
    });
    $("controller-layout").addEventListener("change", () => {
      releasePilotInput();
      $("controller-help").textContent = $("controller-layout").value === "mode2"
        ? "Mode 2: Left stick = climb & turn · Right stick = forward & strafe · A/Cross = climb · B/Circle = hold."
        : "Classic: Left stick = forward & strafe · Right stick = climb & turn · A/Cross = climb · B/Circle = hold.";
    });
    $("controller-deadzone").addEventListener("input", (e) => {
      $("controller-deadzone-val").textContent = `${Math.round(Number(e.target.value) * 100)}%`;
    });
    window.addEventListener("gamepaddisconnected", () => {
      controllerPadIndex = null;
      releasePilotInput();
      showFeedback("Controller disconnected. Sticks released automatically.", "info");
    });

    // On-screen flight pad
    document.querySelectorAll("[data-pilot]").forEach((btn) => {
      const vals = btn.dataset.pilot.split(",").map(Number);
      const startHold = (ev) => { ev.preventDefault(); padButtonOverride = vals; tickPilotInputs(); };
      const endHold = () => {
        padButtonOverride = null;
        tickPilotInputs();
        if (document.activeElement === btn) canvas.focus({ preventScroll: true });
      };
      btn.addEventListener("mousedown", startHold);
      btn.addEventListener("mouseup", endHold);
      btn.addEventListener("mouseleave", endHold);
      btn.addEventListener("touchstart", startHold, { passive: false });
      btn.addEventListener("touchend", endHold);
    });

    // Keyboard input tracking
    const flightKeys = new Set([
      "w", "a", "s", "d", "q", "e", "r", "f", "c", " ", "shift",
      "arrowup", "arrowdown", "arrowleft", "arrowright",
    ]);
    window.addEventListener("keydown", (e) => {
      if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) return;
      if (document.activeElement.closest("#geographic-map3d")) return;
      const k = e.key.toLowerCase();
      if (document.activeElement.closest("button, a, summary, [role='tab']") && (k === " " || k === "enter" || k.startsWith("arrow"))) return;
      if (k === "m" && $("tab1").classList.contains("active")) {
        toggleMouseSteer();
        return;
      }
      if (flightKeys.has(k)) {
        if ($("tab1").classList.contains("active")) e.preventDefault();
        activeKeys.add(k);
        updateKeycapVisuals();
      }
    });
    window.addEventListener("keyup", (e) => {
      activeKeys.delete(e.key.toLowerCase());
      updateKeycapVisuals();
    });
    window.addEventListener("blur", () => { inputWindowActive = false; releasePilotInput(); });
    window.addEventListener("focus", () => { inputWindowActive = true; });
    document.addEventListener("visibilitychange", () => { if (document.hidden) releasePilotInput(); });

    // Tab 4: Batch evaluation
    $("btn-run-eval").addEventListener("click", async () => {
      $("eval-status").textContent = "Running simulated 6-DoF Monte Carlo evaluation…";
      $("btn-run-eval").disabled = true;
      try {
        const trials = Math.round(clampVal(numOr($("t3-trials"), 10), 2, 100));
        const baseSeed = Math.round(clampVal(numOr($("t3-seed"), 1000), 0, 2147483647));
        const res = await api("/api/evaluate", "POST", { trials_per_condition: trials, base_seed: baseSeed });
        renderEvaluation(res.summary, true);
        $("eval-status").textContent = `Completed ${res.summary.total_trials} simulated trials (seed ${baseSeed}).`;
        showFeedback(`Evaluation complete: ${res.summary.total_trials} trials analysed.`, "ok");
      } catch (error) {
        $("eval-status").textContent = `Evaluation failed: ${error.message}`;
      } finally {
        $("btn-run-eval").disabled = false;
      }
    });

    // Tab 5: Benchmarks & Lab Pairing
    $("t1-speed").addEventListener("change", (e) => {
      api("/api/control", "POST", { action: "set_speed", sim_speed: Number(e.target.value) }).catch(() => {});
    });
    $("t1-seed").addEventListener("change", (e) => {
      api("/api/control", "POST", { action: "set_seed", seed: Number(e.target.value) }).then(renderState).catch(() => {});
    });
    $("t1-scenario").addEventListener("change", async (e) => {
      try {
        launchDockForceOpen = false;
        startSelectionError = false;
        $("t1-mode").value = "SCRIPTED";
        const next = await api("/api/control", "POST", { action: "set_scenario", attack_type: e.target.value, keep_pilot: false });
        renderState(next);
        showFeedback(`Loaded scripted CCY4301 benchmark: ${readable(e.target.value)}.`, "ok");
      } catch (_) {}
    });
    $("btn-wp-clear").addEventListener("click", async () => {
      try {
        await api("/api/control", "POST", {
          action: "reset_waypoints",
        });
        await pollState();
        showFeedback("Waypoints reset to the documented CCY4301 course route.", "ok");
      } catch (_) {}
    });

    $("btn-pair-lab").addEventListener("click", async () => {
      try {
        const r = await api("/api/lab/pair", "POST", {});
        $("lab-pair-details").hidden = false;
        $("lab-pair-url").value = (r.urls && r.urls[0]) || `${location.origin}/lab.html`;
        $("lab-pair-key").value = r.token;
        $("btn-revoke-lab").hidden = false;
        $("lab-pair-status").textContent = "Pairing active for 15 minutes. Share the URL and temporary key with your teammate.";
      } catch (e) {
        $("lab-pair-status").textContent = e.message;
      }
    });
    $("btn-revoke-lab").addEventListener("click", async () => {
      try {
        await api("/api/lab/disable", "POST", {});
        $("lab-pair-details").hidden = true;
        $("lab-pair-key").value = "";
        $("btn-revoke-lab").hidden = true;
        $("lab-pair-status").textContent = "Pairing revoked and active remote effect stopped.";
      } catch (_) {}
    });
    $("btn-copy-pair").addEventListener("click", async () => {
      const text = `AERIS Paired Attack Lab\nURL: ${$("lab-pair-url").value}\nPairing Key: ${$("lab-pair-key").value}`;
      try {
        await navigator.clipboard.writeText(text);
        showFeedback("Pairing URL and key copied to clipboard.", "ok");
      } catch (_) {
        showFeedback("Select and copy the URL and pairing key above.", "info");
      }
    });

    refreshLabStatus();

    document.querySelectorAll(".phone-act-btn").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const act = btn.getAttribute("data-phone-act");
        if (!act) return;
        try {
          renderState(await api("/api/phone", "POST", { action: "set_act", act }));
        } catch (_) {}
      });
    });
    const btnPhoneReset = $("btn-phone-reset");
    if (btnPhoneReset) {
      btnPhoneReset.addEventListener("click", async () => {
        try {
          renderState(await api("/api/phone", "POST", { action: "reset" }));
        } catch (_) {}
      });
    }
  }

  function drawPhoneReticle(canvas, rawPR, uavPR, tone) {
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    const w = canvas.width, h = canvas.height, cx = w / 2, cy = h / 2, r = w * 0.42;
    ctx.clearRect(0, 0, w, h);

    // Crisp daylight studio instrument grid + 5 deg deadzone + 15/30 deg rings
    ctx.fillStyle = "#eef2f6";
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fill();

    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.stroke();

    ctx.strokeStyle = "#dce2ea";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(cx, cy, r * 0.5, 0, Math.PI * 2);
    ctx.moveTo(cx - r * 0.92, cy); ctx.lineTo(cx + r * 0.92, cy);
    ctx.moveTo(cx, cy - r * 0.92); ctx.lineTo(cx, cy + r * 0.92);
    ctx.stroke();

    ctx.strokeStyle = "#94a3b8";
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.arc(cx, cy, r * (5 / 30), 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);

    const clamp30 = (v) => Math.max(-30, Math.min(30, Number(v) || 0));
    const hx = cx + (clamp30(rawPR[1]) / 30) * (r * 0.8);
    const hy = cy - (clamp30(rawPR[0]) / 30) * (r * 0.8);
    const ux = cx + (clamp30(uavPR[1]) / 30) * (r * 0.8);
    const uy = cy - (clamp30(uavPR[0]) / 30) * (r * 0.8);

    const diverged = Math.hypot(hx - ux, hy - uy) > 8;
    const uavColor = tone === "danger" ? "#dc2626" : (diverged || tone === "attack" ? "#d97706" : "#0284c7");

    if (diverged) {
      ctx.strokeStyle = uavColor;
      ctx.lineWidth = 1.8;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(hx, hy);
      ctx.lineTo(ux, uy);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    ctx.fillStyle = uavColor + "22";
    ctx.beginPath();
    ctx.arc(ux, uy, 8.5, 0, Math.PI * 2);
    ctx.fill();

    ctx.strokeStyle = uavColor;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.arc(ux, uy, 8.5, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = "#059669";
    ctx.beginPath();
    ctx.arc(hx, hy, 5.2, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }

  function renderPhoneHil(state) {
    const card = $("phone-hil-card");
    if (!card) return;
    const ph = state && state.phone_hil;
    if (!ph || !ph.enabled) {
      card.hidden = true;
      return;
    }
    card.hidden = false;

    const tr = ph.transport || {};
    const linkEl = $("phone-hil-link");
    const mtuPart = tr.transport_name === "ble" ? ` · MTU ${tr.mtu}` : "";
    const ratePart = tr.rx_rate_hz ? ` · ${tr.rx_rate_hz.toFixed(0)} Hz` : "";
    linkEl.textContent = tr.connected
      ? `${(tr.transport_name || "").toUpperCase()} · ${tr.peer_name || "Phone"}${mtuPart}${ratePart}`
      : `${(tr.transport_name || "").toUpperCase()} · WAITING`;

    document.querySelectorAll(".phone-act-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.getAttribute("data-phone-act") === ph.act);
    });

    const sh = ph.showcase || {};
    const bannerEl = $("phone-hil-banner");
    const cmd = ph.perceived_cmd || {};
    const isAttack = Boolean(state.latest && state.latest.attack_active);
    const tone = cmd.unauth_accepted
      ? "danger"
      : (isAttack && !cmd.unauth_rejected ? "attack" : "ok");
    bannerEl.textContent = sh.banner_title || "PHONE HIL [SIMULATED]";
    bannerEl.dataset.tone = tone;
    $("phone-hil-instruction").textContent = sh.instruction_text || "Hold phone comfortably and press ARM.";
    $("phone-hil-caption").textContent = sh.math_caption || `Dist to facility: ${ph.dist_to_target_m} m`;

    const rawPR = ph.raw_rel_tilt_pr_deg || [0, 0];
    const uavPR = cmd.unauth_accepted
      ? (cmd.equiv_tilt_pr_deg || [0, 0])
      : (ph.perceived_rel_tilt_pr_deg || [0, 0]);
    $("phone-hil-raw-tilt").textContent = `${rawPR[0] >= 0 ? "+" : ""}${rawPR[0].toFixed(1)}° / ${rawPR[1] >= 0 ? "+" : ""}${rawPR[1].toFixed(1)}°`;
    $("phone-hil-perc-tilt").textContent = `${uavPR[0] >= 0 ? "+" : ""}${uavPR[0].toFixed(1)}° / ${uavPR[1] >= 0 ? "+" : ""}${uavPR[1].toFixed(1)}°`;
    const v = cmd.vel_world_mps || [0, 0, 0];
    $("phone-hil-cmd").textContent = `(${v[0].toFixed(1)}, ${v[1].toFixed(1)}, ${v[2].toFixed(1)})`;
    $("phone-hil-div").textContent = `${(ph.intended_divergence_m || 0).toFixed(1)} m · Target ${(ph.dist_to_target_m || 0).toFixed(0)} m`;

    drawPhoneReticle($("phone-hil-reticle"), rawPR, uavPR, tone);
  }

  /* ════════════════════════════════════════════════════════════════════════
     LIVE STATE POLLING LOOP
  ════════════════════════════════════════════════════════════════════════ */
  async function pollState() {
    if (pollInFlight) return;
    pollInFlight = true;
    try {
      const st = await api("/api/state", "GET", null, { silent: true });
      renderState(st);
      $("connection-status").textContent = "Simulator connected";
      $("connection-status").dataset.state = "online";
      $("connection-notice").hidden = true;
    } catch (_) {
      $("connection-status").textContent = "Disconnected";
      $("connection-status").dataset.state = "offline";
      $("connection-notice").textContent = "The simulator backend is unavailable. Keep the launcher window open — reconnecting automatically.";
      $("connection-notice").hidden = false;
    } finally {
      pollInFlight = false;
    }
  }

  window.addEventListener("DOMContentLoaded", () => {
    setupTabs();
    setupControls();
    pollState();
    setInterval(pollState, 40);
    setInterval(tickPilotInputs, 45);
  });
})();
