// ============================================================================
// Module: js/controls.js
// Purpose: View navigation, Mission Command controls, cruise velocity regulator
//          + inline slider, 2-click armed header Kill Stack button, collapsible
//          event console, custom spline waypoints, YAML I/O, teleport & URDF.
// ============================================================================

import { appState, clearConsoleLog, postAction, setToast } from "./api.js";
import { setSliderFromSync, updateMotionSummary } from "./sliders.js";

const HEADING_META = {
  tangent: { text: "TANGENT", color: "var(--accent-emerald)" },
  crab: { text: "CRAB 0°", color: "var(--accent-cyan)" },
  spin: { text: "SPIN 0→180°", color: "var(--accent-amber)" },
};

export function switchView(view) {
  appState.activeView = view;
  const views = {
    decks: document.getElementById("view-decks"),
    rviz: document.getElementById("view-rviz"),
    swerve: document.getElementById("view-swerve"),
    telemetry: document.getElementById("view-telemetry"),
  };
  Object.entries(views).forEach(([name, el]) => {
    if (el) el.style.display = name === view ? "grid" : "none";
  });

  document.querySelectorAll(".nav-tab").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.view === view);
  });

  appState.onViewChanged(view);
}

export function updateProfileUI(prof) {
  appState.latestParams.profile = prof;
  const sc = document.getElementById("btn-prof-scurve");
  const tr = document.getElementById("btn-prof-trap");
  if (sc) sc.classList.toggle("active-sim", prof === "scurve");
  if (tr) tr.classList.toggle("active-sim", prof !== "scurve");
  updateMotionSummary();
}

export function updatePresetUI(preset) {
  appState.latestParams.preset = preset;
  document.querySelectorAll("[data-preset]").forEach((btn) => {
    btn.classList.toggle("active-task", btn.dataset.preset === preset);
  });
}

export function updateHeadingUI(mode) {
  appState.latestParams.heading_mode = mode;
  document.querySelectorAll("[data-heading]").forEach((btn) => {
    btn.classList.toggle("active-sub", btn.dataset.heading === mode);
  });
  const badge = document.getElementById("heading-mode-badge");
  const meta = HEADING_META[mode] || HEADING_META.tangent;
  if (badge) {
    badge.textContent = meta.text;
    badge.style.color = meta.color;
  }
}

export function updateRunModeUI(mode) {
  const isLoop = mode === "loop";
  appState.latestParams.run_mode = isLoop ? "loop" : "single";
  const pill = document.getElementById("pill-loop");
  const text = document.getElementById("text-loop");
  if (pill) pill.classList.toggle("active", isLoop);
  if (text) text.textContent = isLoop ? "LOOP" : "SINGLE";
}

export function updateZeroOvershootUI(on) {
  appState.latestParams.zero_overshoot = Boolean(on);
  const pill = document.getElementById("pill-zo");
  const text = document.getElementById("text-zo");
  const chk = document.getElementById("chk-zero-overshoot");
  if (pill) pill.classList.toggle("active", Boolean(on));
  if (text) text.textContent = on ? "ON" : "OFF";
  if (chk) chk.checked = Boolean(on);
  updatePipelineFlags();
  updateMotionSummary();
}

export function updatePipelineFlags() {
  const pm = appState.latestParams;
  const setFlag = (id, on) => {
    const el = document.getElementById(id);
    if (el) el.classList.toggle("on", Boolean(on));
  };
  setFlag("flag-ff", pm.use_feedforward);
  setFlag("flag-zo", pm.zero_overshoot);
  setFlag("flag-azopt", pm.azimuth_optimization);
  setFlag("flag-desat", pm.desaturate_and_discretize);

  const geom = document.getElementById("pipeline-geom-tag");
  if (geom) {
    geom.textContent = `L=${Number(pm.wheelbase || 0.6).toFixed(2)}m × W=${Number(pm.trackwidth || 0.6).toFixed(2)}m · R=${Number(pm.wheel_radius || 0.08).toFixed(3)}m`;
  }
}

export function updateSpeedRegulatorUI(vMax) {
  const val = Math.max(0.5, Math.min(4.5, Number(vMax) || 2.4));
  appState.latestParams.v_max = val;

  const mainEl = document.getElementById("val-speed-display");
  const kmhEl = document.getElementById("val-speed-kmh");
  const inlineSlider = document.getElementById("speed-slider-inline");
  if (mainEl) mainEl.textContent = val.toFixed(2);
  if (kmhEl) kmhEl.textContent = `${(val * 3.6).toFixed(1)} km/h`;
  if (inlineSlider) {
    inlineSlider.value = val;
    const pct = ((val - 0.5) / 4.0) * 100;
    inlineSlider.style.background = `linear-gradient(90deg, rgba(56, 189, 248, 0.55) 0%, rgba(56, 189, 248, 0.55) ${pct}%, #222c3a ${pct}%, #222c3a 100%)`;
  }

  document.querySelectorAll("[data-speed]").forEach((btn) => {
    const p = parseFloat(btn.dataset.speed);
    btn.classList.toggle("active-speed", Math.abs(val - p) < 0.05);
  });
  updateMotionSummary();
}

function dispatchCruiseSpeed(nextVal, notify = true) {
  const clamped = Math.max(0.5, Math.min(4.5, parseFloat(nextVal.toFixed(2))));
  appState.speedOverrideUntil = Date.now() + 1200;
  updateSpeedRegulatorUI(clamped);
  setSliderFromSync("v_max", clamped);
  postAction({
    action: "set_param",
    name: "v_max",
    type: "double",
    value: clamped,
    to_ctrl: true,
    to_sim: true,
  });
  if (notify) {
    setToast(
      `Cruise velocity target set -> ${clamped.toFixed(2)} m/s (${(clamped * 3.6).toFixed(1)} km/h)`,
      "info",
    );
  }
}

export function updateUrdfSummary() {
  const pm = appState.latestParams;
  const compEl = document.getElementById("urdf-compute");
  const detEl = document.getElementById("urdf-detail");
  const box = document.getElementById("urdf-summary-box");
  if (!compEl || !detEl || !box) return;

  const comp = compEl.value.toUpperCase();
  const det = detEl.value;
  const frames = ["base_link", "chassis_link", "compute_link", "4×steer/wheel"];
  if (document.getElementById("urdf-bumpers")?.checked)
    frames.push("bumper_link");
  if (document.getElementById("urdf-lidar")?.checked) frames.push("lidar_link");
  if (document.getElementById("urdf-camera")?.checked)
    frames.push("camera_link+optical");
  if (document.getElementById("urdf-imu")?.checked) frames.push("imu_link");

  box.textContent =
    `Geometry: L=${pm.wheelbase.toFixed(2)}m × W=${pm.trackwidth.toFixed(2)}m, ` +
    `R=${pm.wheel_radius.toFixed(3)}m | Compute: ${comp} (${det})\nTF Links: ${frames.join(", ")}`;
  updatePipelineFlags();
}

export function initControls() {
  // Top View Switcher Nav Tabs
  document.querySelectorAll(".nav-tab").forEach((btn) => {
    btn.addEventListener("click", () => switchView(btn.dataset.view));
  });

  // Quick cross-view jumps from View 1 cockpit headers
  document
    .getElementById("btn-goto-rviz")
    ?.addEventListener("click", () => switchView("rviz"));
  document
    .getElementById("btn-goto-swerve")
    ?.addEventListener("click", () => switchView("swerve"));
  document
    .getElementById("btn-goto-telemetry")
    ?.addEventListener("click", () => switchView("telemetry"));

  // View 1 Deck 02 embedded [3D RViz | 4-Pod] viewport toggle
  document.querySelectorAll("[data-viz]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const mode = btn.dataset.viz === "pods" ? "pods" : "rviz";
      appState.missionVizMode = mode;
      document.querySelectorAll("[data-viz]").forEach((b) => {
        b.classList.toggle("active", b.dataset.viz === mode);
      });
      const rvizCv = document.getElementById("mission-rviz-canvas");
      const rvizBar = document.getElementById("mission-rviz-bar");
      const podCv = document.getElementById("mission-swerve-canvas");
      const titleEl = document.getElementById("mission-viz-title");
      if (rvizCv) rvizCv.style.display = mode === "rviz" ? "block" : "none";
      if (rvizBar) rvizBar.style.display = mode === "rviz" ? "flex" : "none";
      if (podCv) podCv.style.display = mode === "pods" ? "block" : "none";
      if (titleEl) {
        titleEl.textContent =
          mode === "rviz" ? "3D RViz Scene" : "4-Module Vector Schematic";
      }
      appState.onViewChanged(appState.activeView);
    });
  });

  // View 2 Full-Screen 3D RViz quick transport & waypoint actions
  document
    .getElementById("rviz-btn-play")
    ?.addEventListener("click", () => document.getElementById("btn-play")?.click());
  document
    .getElementById("rviz-btn-stop")
    ?.addEventListener("click", () => document.getElementById("btn-stop")?.click());
  document
    .getElementById("rviz-btn-reset")
    ?.addEventListener("click", () => document.getElementById("btn-reset")?.click());
  document
    .getElementById("rviz-btn-step")
    ?.addEventListener("click", () => document.getElementById("btn-step")?.click());
  document
    .getElementById("rviz-btn-perturb")
    ?.addEventListener("click", () => document.getElementById("btn-perturb")?.click());
  document
    .getElementById("rviz-btn-xlock")
    ?.addEventListener("click", () => document.getElementById("btn-xlock")?.click());

  document
    .getElementById("rviz-wp-undo")
    ?.addEventListener("click", () => postAction({ action: "pop_waypoint" }));
  document.getElementById("rviz-wp-apply")?.addEventListener("click", () => {
    appState.clearCharts();
    postAction({ action: "apply_waypoints" });
  });
  document
    .getElementById("rviz-wp-clear")
    ?.addEventListener("click", () => postAction({ action: "clear_waypoints" }));

  // View 3 Engineering Sub-Tabs
  document.querySelectorAll(".sub-tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      document
        .querySelectorAll(".sub-tab-btn")
        .forEach((b) => b.classList.remove("active"));
      document
        .querySelectorAll(".tab-pane")
        .forEach((p) => p.classList.remove("active"));
      btn.classList.add("active");
      document.getElementById(btn.dataset.tab)?.classList.add("active");
    });
  });

  // Event Console Height Cycler (Default -> Expanded -> Collapsed -> Default)
  const logFooter = document.getElementById("system-log-footer");
  const logSizeBtn = document.getElementById("btn-log-size");
  let logMode = 0; // 0=default(116px), 1=expanded(220px), 2=collapsed(28px)
  if (logFooter && logSizeBtn) {
    logSizeBtn.addEventListener("click", () => {
      logMode = (logMode + 1) % 3;
      logFooter.classList.toggle("expanded", logMode === 1);
      logFooter.classList.toggle("collapsed", logMode === 2);
      logSizeBtn.textContent =
        logMode === 0 ? "Expand" : logMode === 1 ? "Collapse" : "Restore";
      setTimeout(() => appState.onViewChanged(appState.activeView), 200);
    });
  }

  // Velocity Profile
  document.getElementById("btn-prof-scurve")?.addEventListener("click", () => {
    updateProfileUI("scurve");
    postAction({
      action: "set_param",
      name: "profile",
      type: "string",
      value: "scurve",
      to_ctrl: true,
      to_sim: true,
    });
    setToast("Velocity profile: S-Curve (jerk-limited)", "info");
  });
  document.getElementById("btn-prof-trap")?.addEventListener("click", () => {
    updateProfileUI("trap");
    postAction({
      action: "set_param",
      name: "profile",
      type: "string",
      value: "trap",
      to_ctrl: true,
      to_sim: true,
    });
    setToast("Velocity profile: Trapezoidal", "info");
  });

  // Trajectory Presets & Heading Reference
  document.querySelectorAll("[data-preset]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const preset = btn.dataset.preset;
      updatePresetUI(preset);
      appState.clearCharts();
      postAction({
        action: "set_param",
        name: "preset",
        type: "string",
        value: preset,
        to_ctrl: false,
        to_sim: true,
      });
      setToast(`Trajectory selected: ${preset.toUpperCase()}`, "info");
    });
  });

  document.querySelectorAll("[data-heading]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const mode = btn.dataset.heading;
      updateHeadingUI(mode);
      postAction({
        action: "set_param",
        name: "heading_mode",
        type: "string",
        value: mode,
        to_ctrl: true,
        to_sim: true,
      });
      setToast(`Heading reference -> ${mode.toUpperCase()}`, "info");
    });
  });

  // Execution Flags
  document.getElementById("card-opt-loop")?.addEventListener("click", () => {
    const next = appState.latestParams.run_mode === "loop" ? "single" : "loop";
    updateRunModeUI(next);
    postAction({
      action: "set_param",
      name: "run_mode",
      type: "string",
      value: next,
      to_ctrl: true,
      to_sim: true,
    });
    setToast(
      next === "loop"
        ? "Continuous Loop Mode ENABLED"
        : "Switched to Single Run mode",
      "info",
    );
  });

  document.getElementById("card-opt-zo")?.addEventListener("click", () => {
    const next = !appState.latestParams.zero_overshoot;
    updateZeroOvershootUI(next);
    postAction({
      action: "set_param",
      name: "zero_overshoot",
      type: "bool",
      value: next,
      to_ctrl: true,
      to_sim: false,
    });
    setToast(
      `Zero-Overshoot Terminal Braking -> ${next ? "ON" : "OFF"}`,
      "info",
    );
  });

  // Cruise Velocity Regulator (+ inline range slider)
  document.getElementById("btn-spd-dec")?.addEventListener("click", () => {
    dispatchCruiseSpeed((appState.latestParams.v_max || 2.4) - 0.2);
  });
  document.getElementById("btn-spd-inc")?.addEventListener("click", () => {
    dispatchCruiseSpeed((appState.latestParams.v_max || 2.4) + 0.2);
  });
  document.querySelectorAll("[data-speed]").forEach((btn) => {
    btn.addEventListener("click", () =>
      dispatchCruiseSpeed(parseFloat(btn.dataset.speed)),
    );
  });

  const inlineSlider = document.getElementById("speed-slider-inline");
  if (inlineSlider) {
    let spdTimer = null;
    inlineSlider.addEventListener("input", () => {
      const val = parseFloat(inlineSlider.value);
      if (!Number.isFinite(val)) return;
      appState.speedOverrideUntil = Date.now() + 1200;
      updateSpeedRegulatorUI(val);
      setSliderFromSync("v_max", val);
      if (spdTimer) clearTimeout(spdTimer);
      spdTimer = setTimeout(() => dispatchCruiseSpeed(val, false), 45);
    });
  }

  // Header Compact Two-Click Armed Kill / Shutdown ROS 2 Stack
  const killBtn = document.getElementById("btn-kill");
  const killText = document.getElementById("btn-kill-text");
  let killArmed = false;
  let killTimer = null;
  const disarmKill = () => {
    killArmed = false;
    if (killTimer) {
      clearTimeout(killTimer);
      killTimer = null;
    }
    if (killBtn && !appState.shuttingDown) {
      killBtn.className = "hdr-kill-btn";
      if (killText) killText.textContent = "KILL STACK";
    }
  };
  if (killBtn) {
    killBtn.addEventListener("click", async () => {
      if (appState.shuttingDown) return;
      if (!killArmed) {
        killArmed = true;
        killBtn.className = "hdr-kill-btn armed";
        if (killText) killText.textContent = "CONFIRM KILL (4s)";
        setToast(
          "Kill armed: click again within 4s to terminate all ROS 2 processes (Esc to cancel)",
          "warn",
        );
        killTimer = setTimeout(() => {
          disarmKill();
          setToast("Kill request cancelled.", "sys");
        }, 4000);
        return;
      }
      disarmKill();
      appState.shuttingDown = true;
      killBtn.disabled = true;
      killBtn.className = "hdr-kill-btn stopped";
      if (killText) killText.textContent = "TERMINATING...";
      setToast(
        "Shutting down ROS 2 simulation, controller, RViz2, and Web UI processes...",
        "err",
      );
      await postAction({ action: "shutdown" });
    });
  }
  window.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && killArmed) {
      disarmKill();
      setToast("Kill request cancelled.", "sys");
    }
  });

  // Transport & Tactical Operations
  document.getElementById("btn-play")?.addEventListener("click", () => {
    if (appState.xLockedState) {
      postAction({ action: "x_lock", locked: false });
      return;
    }
    const t = appState.latestTelemetry;
    if (
      t &&
      !t.paused &&
      t.finished &&
      appState.latestParams.run_mode === "single" &&
      !t.manual_override
    ) {
      appState.clearCharts();
    }
    postAction({ action: "toggle_play_pause" });
  });

  document.getElementById("btn-stop")?.addEventListener("click", () => {
    appState.clearCharts();
    postAction({ action: "stop" });
  });
  document.getElementById("btn-reset")?.addEventListener("click", () => {
    appState.clearCharts();
    postAction({ action: "reset" });
  });
  document
    .getElementById("btn-step")
    ?.addEventListener("click", () => postAction({ action: "step" }));
  document
    .getElementById("btn-perturb")
    ?.addEventListener("click", () => postAction({ action: "perturb" }));
  document
    .getElementById("btn-inject-imp")
    ?.addEventListener("click", () => postAction({ action: "perturb" }));
  document
    .getElementById("btn-flip-imp")
    ?.addEventListener("click", () => postAction({ action: "flip_perturb" }));
  document.getElementById("btn-xlock")?.addEventListener("click", () => {
    postAction({ action: "x_lock", locked: !appState.xLockedState });
  });

  // Telemetry & Console Utilities
  document
    .getElementById("btn-clear-trail")
    ?.addEventListener("click", () => postAction({ action: "clear_trail" }));
  document
    .getElementById("btn-clear-charts")
    ?.addEventListener("click", () => appState.clearCharts());
  document
    .getElementById("btn-clear-log")
    ?.addEventListener("click", clearConsoleLog);

  // YAML Import & Export
  document.getElementById("btn-export-yaml")?.addEventListener("click", () => {
    window.location.href = "/api/export_yaml";
    setToast("Downloading swerve_lqr_params.yaml...", "sys");
  });

  const yamlInput = document.getElementById("yaml-file-input");
  document
    .getElementById("btn-import-yaml")
    ?.addEventListener("click", () => yamlInput?.click());
  yamlInput?.addEventListener("change", async () => {
    if (!yamlInput.files || yamlInput.files.length === 0) return;
    try {
      const text = await yamlInput.files[0].text();
      const res = await fetch("/api/import_yaml", {
        method: "POST",
        headers: { "Content-Type": "text/plain" },
        body: text,
      });
      const out = await res.json();
      if (out.message) setToast(out.message, "info");
    } catch (err) {
      setToast("Failed to import YAML: " + err.message, "err");
    }
    yamlInput.value = "";
  });

  // Custom Spline Waypoints
  document.getElementById("btn-wp-add")?.addEventListener("click", () => {
    const x = parseFloat(document.getElementById("wp-x-in").value) || 0;
    const y = parseFloat(document.getElementById("wp-y-in").value) || 0;
    postAction({ action: "add_waypoint", x, y });
  });
  document
    .getElementById("btn-wp-undo")
    ?.addEventListener("click", () => postAction({ action: "pop_waypoint" }));
  document.getElementById("btn-wp-apply")?.addEventListener("click", () => {
    appState.clearCharts();
    postAction({ action: "apply_waypoints" });
  });
  document
    .getElementById("btn-wp-clear")
    ?.addEventListener("click", () =>
      postAction({ action: "clear_waypoints" }),
    );

  // Boolean tuning checkboxes
  const bindBool = (id, paramName, toCtrl, toSim, extraCb) => {
    const el = document.getElementById(id);
    if (!el) return;
    el.addEventListener("change", () => {
      appState.latestParams[paramName] = el.checked;
      if (extraCb) extraCb(el.checked);
      updatePipelineFlags();
      postAction({
        action: "set_param",
        name: paramName,
        type: "bool",
        value: el.checked,
        to_ctrl: toCtrl,
        to_sim: toSim,
      });
    });
  };
  bindBool(
    "chk-zero-overshoot",
    "zero_overshoot",
    true,
    false,
    updateZeroOvershootUI,
  );
  bindBool("chk-feedforward", "use_feedforward", true, false);
  bindBool("chk-azopt", "azimuth_optimization", true, false);
  bindBool("chk-cosine", "cosine_scaling", true, false);
  bindBool("chk-desat", "desaturate_and_discretize", true, false);

  // Sim Lab HIL & Pose Teleport
  document
    .getElementById("btn-ideal-plant")
    ?.addEventListener("click", () =>
      postAction({ action: "reset_ideal_plant" }),
    );
  document.getElementById("btn-tp-snap")?.addEventListener("click", () => {
    const t = appState.latestTelemetry;
    if (!t) {
      setToast("No live robot pose available yet", "warn");
      return;
    }
    document.getElementById("tp-x").value = t.pose_x.toFixed(2);
    document.getElementById("tp-y").value = t.pose_y.toFixed(2);
    document.getElementById("tp-yaw").value = t.pose_theta_deg.toFixed(1);
    setToast("Snapped live robot pose into teleport fields", "sys");
  });
  document.getElementById("btn-tp-go")?.addEventListener("click", () => {
    postAction({
      action: "teleport",
      x: parseFloat(document.getElementById("tp-x").value) || 0,
      y: parseFloat(document.getElementById("tp-y").value) || 0,
      yaw_deg: parseFloat(document.getElementById("tp-yaw").value) || 0,
    });
  });

  // Edge Device Profile & Live 3D URDF Configurator
  document.getElementById("btn-apply-device")?.addEventListener("click", () => {
    postAction({
      action: "apply_device_profile",
      profile: document.getElementById("device-profile-select").value,
    });
  });
  [
    "urdf-compute",
    "urdf-detail",
    "urdf-bumpers",
    "urdf-lidar",
    "urdf-camera",
    "urdf-imu",
  ].forEach((id) => {
    document.getElementById(id)?.addEventListener("change", updateUrdfSummary);
  });
  document.getElementById("btn-reload-urdf")?.addEventListener("click", () => {
    postAction({
      action: "reload_urdf",
      compute_platform: document.getElementById("urdf-compute").value,
      detail_level: document.getElementById("urdf-detail").value,
      enable_bumpers: document.getElementById("urdf-bumpers").checked,
      enable_lidar: document.getElementById("urdf-lidar").checked,
      enable_camera: document.getElementById("urdf-camera").checked,
      enable_imu: document.getElementById("urdf-imu").checked,
    });
  });
}
