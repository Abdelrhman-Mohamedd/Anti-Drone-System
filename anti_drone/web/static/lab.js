/* AERIS Paired Attack Lab Companion — Credentials stay in tab-scoped sessionStorage. */
(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const storageKey = "aeris-paired-lab-token";
  const CORE_EFFECTS = ["gnss_spoofing", "comms_dos", "replay"];

  const definitions = {
    gnss_spoofing: {
      name: "GPS Spoofing",
      description: "Feeds a synthetic position offset into the simulated GPS receiver. The real drone is never teleported—drift comes from the controller reacting to the false reading.",
      observation: "Compare actual and reported positions. Their difference e(k) measures the simulated navigation bias.",
    },
    comms_dos: {
      name: "Communication Loss / DoS",
      description: "Delays or drops simulated control messages between operator and UAV. Sustained loss triggers hover (2 s) and return-to-launch (5 s) failsafes.",
      observation: "Watch link health fall and the UAV transition into failsafe hover or return-to-launch.",
    },
    replay: {
      name: "Replay Attack",
      description: "Replaces fresh operator or guidance packets with older commands recorded earlier in this flight, causing stale or reversed flight actions.",
      observation: "Watch message age rise while the UAV repeats earlier recorded motion.",
    },
  };

  const PRESETS = {
    "gnss_spoofing:gentle": { east: 16, north: -12, z: 0, mode: "ramp", ramp: 4.0, dur: 35 },
    "gnss_spoofing:standard": { east: 36, north: -27, z: 0, mode: "ramp", ramp: 3.0, dur: 45 },
    "gnss_spoofing:strong": { east: 60, north: -45, z: 0, mode: "step", ramp: 2.0, dur: 60 },
    "comms_dos:partial": { blackout: false, drop: 75, latency: 0.6, dur: 35 },
    "comms_dos:latency": { blackout: false, drop: 35, latency: 2.0, dur: 40 },
    "comms_dos:blackout": { blackout: true, drop: 100, latency: 0.0, dur: 45 },
    "replay:recent": { win: 4, dur: 30 },
    "replay:standard": { win: 10, dur: 45 },
    "replay:deep": { win: 20, dur: 60 },
  };

  let token = "";
  let paired = false;
  let connected = false;
  let busy = false;
  let selected = "gnss_spoofing";
  let state = null;
  let armedPayload = null;
  let armedEffect = null;
  let blockedEffect = null;
  let pollTimer = null;
  let polling = false;
  let requestGeneration = 0;
  let eventKey = "";

  try {
    token = sessionStorage.getItem(storageKey) || "";
  } catch (_) {
    /* Storage can be unavailable in restricted tabs. */
  }

  $("host-address").textContent = "Host address: " + location.host;
  $("paired-host").textContent = location.host;

  function saveToken(value) {
    token = value;
    try {
      if (value) sessionStorage.setItem(storageKey, value);
      else sessionStorage.removeItem(storageKey);
    } catch (_) {
      /* Keep only in-memory session credential. */
    }
  }

  function feedback(message, level = "info") {
    $("feedback").textContent = message;
    $("feedback").dataset.level = level;
    $("feedback").hidden = !message;
  }

  function setConnection(label, mode) {
    $("connection-label").textContent = label;
    $("connection").dataset.state = mode;
  }

  function showPairing(message = "") {
    paired = false;
    connected = false;
    armedPayload = null;
    armedEffect = null;
    blockedEffect = null;
    state = null;
    requestGeneration++;
    saveToken("");
    clearTimeout(pollTimer);
    $("pair-card").hidden = false;
    $("paired-banner").hidden = true;
    $("pair-code").value = "";
    setConnection("Not paired", "off");
    $("effect-status-title").textContent = "Waiting for host telemetry";
    $("effect-status-description").textContent = "Pair to receive live measurements.";
    $("effect-status").dataset.active = "false";
    $("gate-label").textContent = "Inactive";
    $("gate-label").dataset.tone = "neutral";
    $("flight-state").textContent = "Waiting";
    $("flight-state").dataset.tone = "neutral";
    for (const id of ["position-error", "link-health", "message-age", "flight-time", "actual-position", "reported-position"]) {
      $(id).textContent = "—";
    }
    $("safety-state").textContent = "Waiting for telemetry";
    $("safety-state").dataset.breach = "false";
    $("last-update").textContent = "No measurements received yet.";
    $("event-list").replaceChildren();
    const li = document.createElement("li");
    li.className = "empty-event";
    li.textContent = "Pair to see the live experiment timeline.";
    $("event-list").append(li);
    feedback(message, message ? "info" : "info");
    updateControls();
  }

  async function request(path, payloadData, credential = token) {
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 5000);
    try {
      const response = await fetch(path, {
        method: payloadData ? "POST" : "GET",
        credentials: "omit",
        cache: "no-store",
        headers: {
          "X-Aeris-Lab-Token": credential,
          ...(payloadData ? { "Content-Type": "application/json" } : {}),
        },
        body: payloadData ? JSON.stringify(payloadData) : undefined,
        signal: controller.signal,
      });
      const result = await response.json().catch(() => ({}));
      if (!response.ok) {
        const error = new Error(
          result.error ||
            (response.status === 401
              ? "Pairing expired or was revoked. Ask the host for a new pairing key."
              : "The host could not accept this request.")
        );
        error.status = response.status;
        throw error;
      }
      return result;
    } catch (error) {
      if (error.name === "AbortError") {
        throw new Error("The host did not respond. Check that both devices remain on the same network.");
      }
      throw error;
    } finally {
      clearTimeout(timeout);
    }
  }

  const number = (value, digits = 1, unit = "") =>
    Number.isFinite(value) ? value.toFixed(digits) + (unit ? " " + unit : "") : "—";
  const position = (p) =>
    p && [p.x, p.y, p.z].every(Number.isFinite) ? [p.x, p.y, p.z].map((v) => v.toFixed(1)).join(" / ") : "—";
  const readable = (value) =>
    String(value || "—").replaceAll("_", " ").toLowerCase().replace(/^./, (c) => c.toUpperCase());

  function updateCardBadges() {
    const active = Boolean(state?.latest?.attack_active);
    const activeType = active ? state.latest.attack_type : null;
    const serverGate = state?.gate_state;
    const serverArmedType = state?.armed_attack?.attack_type || (serverGate === "AUTHORIZED" ? state?.config?.attack?.attack_type : null);

    for (const effect of CORE_EFFECTS) {
      const el = $(`card-status-${effect}`);
      if (!el) continue;
      if (active && activeType === effect) {
        el.textContent = "Active";
        el.dataset.tone = "danger";
      } else if (!active && serverGate === "AUTHORIZED" && armedEffect === effect && serverArmedType === effect) {
        el.textContent = "Armed";
        el.dataset.tone = "warn";
      } else if (!active && serverGate === "BLOCKED" && blockedEffect === effect) {
        el.textContent = "Blocked";
        el.dataset.tone = "danger";
      } else {
        el.textContent = "Inactive";
        el.dataset.tone = "neutral";
      }
    }

    const gate = $("gate-label");
    if (active && activeType === selected) {
      gate.textContent = "Active";
      gate.dataset.tone = "danger";
    } else if (!active && serverGate === "AUTHORIZED" && armedEffect === selected && serverArmedType === selected) {
      gate.textContent = "Armed";
      gate.dataset.tone = "warn";
    } else if (!active && serverGate === "BLOCKED" && blockedEffect === selected) {
      gate.textContent = "Blocked";
      gate.dataset.tone = "danger";
    } else {
      gate.textContent = "Inactive";
      gate.dataset.tone = "neutral";
    }
  }

  function updateControls() {
    const active = Boolean(state?.latest?.attack_active);
    const sessionStarted = state?.session_started !== false;
    const ready = paired && connected && sessionStarted && Boolean(state?.running) && !state?.finished;
    const isArmedThis = Boolean(armedPayload && armedEffect === selected && state?.gate_state === "AUTHORIZED");

    $("arm").disabled = !paired || !connected || Boolean(state?.finished) || active || busy;
    $("apply").disabled = !ready || active || busy || !isArmedThis;
    $("stop").disabled = !paired || busy || !(active || state?.gate_state === "AUTHORIZED");
    $("disconnect").disabled = busy;
    $("effect-form").setAttribute("aria-busy", String(busy));

    const blackoutOn = $("blackout").checked;
    for (const element of $("effect-form").querySelectorAll("input, select, .preset-btn")) {
      const inHiddenPanel = Boolean(element.closest(".settings")?.hidden);
      const isDosSub = (element.id === "packet-loss" || element.id === "latency") && blackoutOn;
      element.disabled = !paired || busy || active || inHiddenPanel || isDosSub;
    }
    for (const button of document.querySelectorAll("[data-effect]")) {
      button.disabled = busy || active;
    }

    $("action-help").textContent = !paired
      ? "Pair with the host simulator to enable controls."
      : !connected
      ? "Reconnecting to host. Controls return when live telemetry resumes."
      : active
      ? "Effect is active on the host. Stop it before switching or editing parameters."
      : state?.finished
      ? "Host flight finished. Ask the host operator to start a new flight."
      : !sessionStarted
      ? "Host is in standby. Ask the host operator to pick a start location and start flight."
      : !state?.running
      ? "Host flight is paused. Ask the host operator to resume before applying."
      : isArmedThis
      ? "Armed and verified. Click '2. Apply' when ready."
      : "Choose a preset or parameters, click '1. Arm', then click '2. Apply'.";

    updateCardBadges();
  }

  function render(next) {
    state = next;
    const latest = state.latest;
    connected = true;
    setConnection("Paired · live", "on");

    if (state.gate_state !== "AUTHORIZED") {
      armedPayload = null;
      armedEffect = null;
    }

    const sessionStarted = state.session_started !== false;
    const flightBadge = $("flight-state");
    if (!sessionStarted) {
      flightBadge.textContent = "Standby";
      flightBadge.dataset.tone = "neutral";
    } else if (state.finished) {
      flightBadge.textContent = "Finished";
      flightBadge.dataset.tone = "neutral";
    } else if (state.running) {
      flightBadge.textContent = "Running";
      flightBadge.dataset.tone = "ok";
    } else {
      flightBadge.textContent = "Paused";
      flightBadge.dataset.tone = "warn";
    }

    if (latest) {
      const active = Boolean(latest.attack_active);
      const def = definitions[latest.attack_type] || {
        name: "Host command experiment", observation: "The host is testing simulated command validation."
      };
      $("effect-status").dataset.active = String(active);
      $("effect-status-title").textContent = active ? `${def.name} is active` : "No effect active";
      $("effect-status-description").textContent = active
        ? def.observation
        : !sessionStarted
        ? "Host is waiting to start flight."
        : state.finished ? "The flight has finished." : "No synthetic disruption is currently being applied.";
      $("position-error").textContent = number(latest.e_k, 2, "m");
      $("link-health").textContent = Number.isFinite(latest.link_health) ? number(latest.link_health * 100, 0, "%") : "—";
      $("message-age").textContent = number(latest.message_age_s, 2, "s");
      $("flight-time").textContent = number(latest.time_s, 1, "s");
      $("actual-position").textContent = position(latest.p_reference);
      $("reported-position").textContent = position(latest.p_reported);
      const safety = flightSafety(latest, state.finished);
      $("safety-state").textContent = safety.message;
      $("safety-state").dataset.breach = String(safety.breach);
      $("last-update").textContent =
        "Live from host · " +
        new Date().toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" }) +
        " · " +
        readable(latest.flight_mode);
    }

    renderEvents(state.history?.events || []);
    updateControls();
  }

  function renderEvents(events) {
    const current = events.slice(-6).reverse();
    const key = JSON.stringify(current);
    if (key === eventKey) return;
    eventKey = key;
    const list = $("event-list");
    list.replaceChildren();
    if (!current.length) {
      const li = document.createElement("li");
      li.className = "empty-event";
      li.textContent = "No host events recorded yet.";
      list.append(li);
      return;
    }
    for (const event of current) {
      const li = document.createElement("li");
      const time = document.createElement("time");
      const content = document.createElement("div");
      const title = document.createElement("strong");
      const detail = document.createElement("span");
      time.textContent = number(event.time_s, 1, "s");
      title.textContent = readable(event.event_type);
      detail.className = "event-detail";
      detail.textContent = event.detail || "";
      content.append(title, detail);
      li.append(time, content);
      list.append(li);
    }
  }

  async function poll() {
    if (!paired || !token || polling) return;
    polling = true;
    const generation = requestGeneration;
    let delay = 250;
    try {
      const next = await request("/api/lab/state");
      if (generation === requestGeneration && paired) render(next);
    } catch (error) {
      if (generation !== requestGeneration) return;
      if (error.status === 401) {
        showPairing("Pairing expired or was revoked. Ask the host for a new pairing key.");
        return;
      }
      connected = false;
      setConnection("Reconnecting", "error");
      updateControls();
      $("last-update").textContent = "Connection interrupted. Showing last received telemetry.";
      delay = error.status === 429 ? 1000 : 1500;
    } finally {
      polling = false;
      if (paired && generation === requestGeneration) pollTimer = setTimeout(poll, delay);
    }
  }

  async function connect(code) {
    $("pair-submit").disabled = true;
    setConnection("Connecting", "off");
    feedback("");
    try {
      const next = await request("/api/lab/state", undefined, code);
      requestGeneration++;
      saveToken(code);
      paired = true;
      connected = true;
      eventKey = "";
      $("pair-card").hidden = true;
      $("paired-banner").hidden = false;
      $("pair-code").value = "";
      render(next);
      feedback("Connected to host simulator. Choose an experiment, arm, and apply when ready.", "success");
      clearTimeout(pollTimer);
      pollTimer = setTimeout(poll, 250);
    } catch (error) {
      showPairing(
        error.status === 401
          ? "That pairing key is invalid or expired. Ask the host to generate a new key."
          : error.message
      );
    } finally {
      $("pair-submit").disabled = false;
    }
  }

  function payload() {
    if (!$("effect-form").reportValidity()) return null;
    const data = {
      attack_type: selected,
      duration_s: Number($("duration").value),
      auto_safety_abort: true,
    };
    if (selected === "gnss_spoofing") {
      Object.assign(data, {
        spoof_bias_x: Number($("gps-east").value),
        spoof_bias_y: Number($("gps-north").value),
        spoof_bias_z: Number($("gps-z").value),
        spoof_mode: $("gps-mode").value,
        spoof_ramp_s: Number($("gps-ramp").value),
      });
    } else if (selected === "comms_dos") {
      const blackout = $("blackout").checked;
      Object.assign(data, {
        dos_blackout: blackout,
        dos_drop_rate: blackout ? 1.0 : Number($("packet-loss").value) / 100,
        dos_latency_s: blackout ? 0.0 : Number($("latency").value),
      });
    } else {
      data.replay_window_s = Number($("replay-window").value);
    }
    if (Object.values(data).some((v) => typeof v === "number" && !Number.isFinite(v))) {
      feedback("Enter a valid number for every parameter.", "danger");
      return null;
    }
    return data;
  }

  function applyPreset(presetKey) {
    if (!paired || busy || state?.latest?.attack_active) return;
    const p = PRESETS[presetKey];
    if (!p) return;
    const effect = presetKey.split(":")[0];
    if (effect !== selected) return;

    document.querySelectorAll(`[data-preset^="${effect}:"]`).forEach((b) => {
      b.classList.toggle("selected", b.dataset.preset === presetKey);
    });

    if (effect === "gnss_spoofing") {
      $("gps-east").value = p.east;
      $("gps-north").value = p.north;
      $("gps-z").value = p.z;
      $("gps-mode").value = p.mode;
      $("gps-ramp").value = p.ramp;
      $("duration").value = p.dur;
    } else if (effect === "comms_dos") {
      $("blackout").checked = p.blackout;
      $("packet-loss").value = p.drop;
      $("latency").value = p.latency;
      $("duration").value = p.dur;
      if (!p.blackout) $("comms-advanced").open = true;
    } else if (effect === "replay") {
      $("replay-window").value = p.win;
      $("duration").value = p.dur;
    }

    if (armedPayload) {
      armedPayload = null;
      armedEffect = null;
      feedback("Preset applied. Click '1. Arm' again before applying.", "info");
    }
    updateControls();
  }

  async function mutate(action) {
    if (busy || !paired) return;
    const data = action === "stop" ? {} : payload();
    if (!data) return;

    if (action === "launch" && (JSON.stringify(data) !== armedPayload || armedEffect !== selected)) {
      armedPayload = null;
      armedEffect = null;
      feedback("Parameters changed since arming. Click '1. Arm' again before applying.", "danger");
      updateControls();
      return;
    }

    busy = true;
    blockedEffect = null;
    updateControls();
    feedback("");
    try {
      if (action === "authorize_arm") {
        const configured = await request("/api/lab/attack", { action: "configure", ...data });
        if (!configured.ok) throw new Error(configured.reason || "Host could not configure this effect.");
      }
      const result = await request("/api/lab/attack", { action, ...data });
      if (result.state) render(result.state);
      if (!result.ok) {
        armedPayload = null;
        armedEffect = null;
        if (result.state?.gate_state === "BLOCKED") blockedEffect = selected;
        feedback(result.reason || "Host blocked this effect. Check flight and safety status.", "danger");
      } else if (action === "authorize_arm") {
        armedPayload = JSON.stringify(data);
        armedEffect = selected;
        feedback(`${definitions[selected].name} armed. Click '2. Apply' when ready.`, "success");
      } else if (action === "launch") {
        armedPayload = null;
        armedEffect = null;
        feedback(`${definitions[selected].name} applied to host flight.`, "success");
      } else {
        armedPayload = null;
        armedEffect = null;
        feedback("Effect stopped. Simulated data stream restored.", "success");
      }
    } catch (error) {
      armedPayload = null;
      armedEffect = null;
      if (error.status === 401) showPairing("Pairing expired or was revoked. Ask the host for a new key.");
      else feedback(error.message || "Request did not complete.", "danger");
    } finally {
      busy = false;
      updateControls();
    }
  }

  $("pair-form").addEventListener("submit", (event) => {
    event.preventDefault();
    const code = $("pair-code").value.trim();
    if (code) connect(code);
  });
  $("disconnect").addEventListener("click", () => {
    showPairing("This device is disconnected. The host retains full control of pairing and any active effect.");
  });

  for (const button of document.querySelectorAll("[data-effect]")) {
    button.addEventListener("click", () => {
      if (state?.latest?.attack_active) return;
      selected = button.dataset.effect;
      armedPayload = null;
      armedEffect = null;
      blockedEffect = null;
      for (const option of document.querySelectorAll("[data-effect]")) {
        const isSel = option === button;
        option.classList.toggle("selected", isSel);
        option.setAttribute("aria-pressed", String(isSel));
      }
      $("gps-settings").hidden = selected !== "gnss_spoofing";
      $("comms-settings").hidden = selected !== "comms_dos";
      $("replay-settings").hidden = selected !== "replay";
      $("effect-description").textContent = definitions[selected].description;
      feedback("");
      updateControls();
    });
  }

  document.querySelectorAll("[data-preset]").forEach((btn) => {
    btn.addEventListener("click", () => applyPreset(btn.dataset.preset));
  });

  $("effect-form").addEventListener("input", () => {
    document.querySelectorAll(`[data-preset^="${selected}:"]`).forEach((b) => b.classList.remove("selected"));
    if (armedPayload) {
      armedPayload = null;
      armedEffect = null;
      feedback("Parameters changed. Click '1. Arm' again before applying.", "info");
    }
    updateControls();
  });
  $("effect-form").addEventListener("submit", (event) => event.preventDefault());
  $("blackout").addEventListener("change", () => {
    if (armedPayload) {
      armedPayload = null;
      armedEffect = null;
    }
    updateControls();
  });

  $("arm").addEventListener("click", () => mutate("authorize_arm"));
  $("apply").addEventListener("click", () => mutate("launch"));
  $("stop").addEventListener("click", () => mutate("stop"));

  updateControls();
  if (token) connect(token);
})();
