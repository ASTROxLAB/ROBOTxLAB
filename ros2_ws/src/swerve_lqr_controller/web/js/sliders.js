// ============================================================================
// Module: js/sliders.js
// Purpose: Declarative ROS 2 parameter specifications with precision range
//          sliders, direct numeric input entry, per-parameter default reset,
//          40 ms debounced dispatch, and non-fighting SSE synchronization.
// ============================================================================

import { appState, postAction } from "./api.js";

export const SLIDER_SPECS = [
  // Motion tab
  {
    group: "sliders-motion",
    label: "Cruise Speed",
    name: "v_max",
    min: 0.5,
    max: 4.5,
    step: 0.1,
    init: 2.4,
    unit: "m/s",
    dec: 1,
    color: "cyan",
    ctrl: true,
    sim: true,
  },
  {
    group: "sliders-motion",
    label: "Max Accel",
    name: "a_acc",
    min: 0.3,
    max: 4.0,
    step: 0.1,
    init: 1.5,
    unit: "m/s²",
    dec: 1,
    color: "emerald",
    ctrl: true,
    sim: true,
  },
  {
    group: "sliders-motion",
    label: "Max Decel",
    name: "a_dec",
    min: 0.3,
    max: 4.5,
    step: 0.1,
    init: 1.8,
    unit: "m/s²",
    dec: 1,
    color: "coral",
    ctrl: true,
    sim: true,
  },
  {
    group: "sliders-motion",
    label: "Corner Lat Accel",
    name: "a_lat",
    min: 0.4,
    max: 3.5,
    step: 0.1,
    init: 1.6,
    unit: "m/s²",
    dec: 1,
    color: "amber",
    ctrl: true,
    sim: true,
  },
  {
    group: "sliders-motion",
    label: "S-Curve Max Jerk",
    name: "max_jerk",
    min: 1.0,
    max: 12.0,
    step: 0.5,
    init: 5.5,
    unit: "m/s³",
    dec: 1,
    color: "light",
    ctrl: true,
    sim: false,
  },

  // LQR & DARE tab
  {
    group: "sliders-lqr",
    label: "Position Weight",
    name: "q_pos",
    min: 1.0,
    max: 60.0,
    step: 0.5,
    init: 18.0,
    unit: "",
    dec: 1,
    color: "cyan",
    ctrl: true,
    sim: false,
  },
  {
    group: "sliders-lqr",
    label: "Velocity Weight",
    name: "q_vel",
    min: 0.2,
    max: 20.0,
    step: 0.2,
    init: 4.0,
    unit: "",
    dec: 1,
    color: "cyan",
    ctrl: true,
    sim: false,
  },
  {
    group: "sliders-lqr",
    label: "Accel Effort Cost",
    name: "r_acc",
    min: 0.1,
    max: 10.0,
    step: 0.1,
    init: 1.0,
    unit: "",
    dec: 1,
    color: "cyan",
    ctrl: true,
    sim: false,
  },
  {
    group: "sliders-lqr",
    label: "Heading Weight",
    name: "q_yaw",
    min: 1.0,
    max: 40.0,
    step: 0.5,
    init: 12.0,
    unit: "",
    dec: 1,
    color: "emerald",
    ctrl: true,
    sim: false,
  },
  {
    group: "sliders-lqr",
    label: "Yaw Rate Weight",
    name: "q_omega",
    min: 0.2,
    max: 15.0,
    step: 0.2,
    init: 2.6,
    unit: "",
    dec: 1,
    color: "emerald",
    ctrl: true,
    sim: false,
  },
  {
    group: "sliders-lqr",
    label: "Prediction Horizon",
    name: "prediction_horizon_s",
    min: 0.5,
    max: 3.0,
    step: 0.1,
    init: 1.6,
    unit: "s",
    dec: 1,
    color: "light",
    ctrl: true,
    sim: false,
  },

  // Swerve tab
  {
    group: "sliders-swerve",
    label: "Max Wheel Speed",
    name: "max_wheel_speed",
    min: 1.5,
    max: 6.0,
    step: 0.1,
    init: 4.2,
    unit: "m/s",
    dec: 1,
    color: "cyan",
    ctrl: true,
    sim: false,
  },
  {
    group: "sliders-swerve",
    label: "Module Steer Slew",
    name: "module_slew_rate",
    min: 4.0,
    max: 25.0,
    step: 0.5,
    init: 14.0,
    unit: "rad/s",
    dec: 1,
    color: "light",
    ctrl: false,
    sim: true,
  },
  {
    group: "sliders-swerve",
    label: "Module Drive Accel",
    name: "module_accel_lim",
    min: 3.0,
    max: 20.0,
    step: 0.5,
    init: 9.0,
    unit: "m/s²",
    dec: 1,
    color: "light",
    ctrl: false,
    sim: true,
  },

  // Sim Lab HIL & Disturbance tab
  {
    group: "sliders-hil",
    label: "Drive Gain Scale k",
    name: "drive_gain",
    min: 0.9,
    max: 1.1,
    step: 0.01,
    init: 1.0,
    unit: "×",
    dec: 2,
    color: "amber",
    ctrl: false,
    sim: true,
  },
  {
    group: "sliders-hil",
    label: "Cmd Bus Latency",
    name: "cmd_latency_ticks",
    min: 0,
    max: 8,
    step: 1,
    init: 0,
    unit: "ticks",
    dec: 0,
    color: "coral",
    ctrl: false,
    sim: true,
    isInt: true,
  },
  {
    group: "sliders-hil",
    label: "Odom Pos Noise σ_xy",
    name: "odom_pos_noise_std",
    min: 0.0,
    max: 0.05,
    step: 0.002,
    init: 0.0,
    unit: "m",
    dec: 3,
    color: "cyan",
    ctrl: false,
    sim: true,
  },
  {
    group: "sliders-hil",
    label: "Odom Vel Noise σ_v",
    name: "odom_vel_noise_std",
    min: 0.0,
    max: 0.15,
    step: 0.005,
    init: 0.0,
    unit: "m/s",
    dec: 3,
    color: "cyan",
    ctrl: false,
    sim: true,
  },
  {
    group: "sliders-hil",
    label: "Odom Yaw Noise σ_θ",
    name: "odom_yaw_noise_std",
    min: 0.0,
    max: 0.05,
    step: 0.002,
    init: 0.0,
    unit: "rad",
    dec: 3,
    color: "purple",
    ctrl: false,
    sim: true,
  },
  {
    group: "sliders-perturb",
    label: "Lateral Shift Impulse",
    name: "perturb_lat_m",
    min: -1.2,
    max: 1.2,
    step: 0.05,
    init: 0.45,
    unit: "m",
    dec: 2,
    color: "coral",
    ctrl: false,
    sim: true,
  },
  {
    group: "sliders-perturb",
    label: "Yaw Kick Impulse",
    name: "perturb_yaw_deg",
    min: -90.0,
    max: 90.0,
    step: 5.0,
    init: 25.0,
    unit: "deg",
    dec: 1,
    color: "amber",
    ctrl: false,
    sim: true,
  },

  // URDF & Device tab
  {
    group: "sliders-device",
    label: "RViz Marker Decimation",
    name: "marker_stride",
    min: 1,
    max: 10,
    step: 1,
    init: 2,
    unit: "ticks",
    dec: 0,
    color: "light",
    ctrl: false,
    sim: true,
    isInt: true,
  },
];

const sliderMap = new Map();
const debounceTimers = new Map();

function formatNum(spec, val) {
  return spec.isInt ? String(Math.round(val)) : Number(val).toFixed(spec.dec);
}

function updateTrackFill(entry, val) {
  const pct =
    ((val - entry.spec.min) / Math.max(1e-6, entry.spec.max - entry.spec.min)) *
    100;
  const clamped = Math.max(0, Math.min(100, pct));
  entry.input.style.background = `linear-gradient(90deg, rgba(56, 189, 248, 0.55) 0%, rgba(56, 189, 248, 0.55) ${clamped}%, #222c3a ${clamped}%, #222c3a 100%)`;
  const isModified = Math.abs(val - entry.spec.init) > entry.spec.step * 0.25;
  entry.resetBtn.classList.toggle("modified", isModified);
}

export function updateMotionSummary() {
  const box = document.getElementById("motion-summary-box");
  if (!box) return;
  const pm = appState.latestParams;
  const prof = pm.profile === "trap" ? "Trapezoidal" : "S-Curve (Jerk-Lim)";
  const zo = pm.zero_overshoot ? "ON" : "OFF";
  box.textContent =
    `Profile: ${prof} | Zero-Overshoot: ${zo}\n` +
    `v_max=${Number(pm.v_max || 2.4).toFixed(1)} m/s | ` +
    `a_acc=${Number(pm.a_acc || 1.5).toFixed(1)} | ` +
    `a_dec=${Number(pm.a_dec || 1.8).toFixed(1)} | ` +
    `a_lat=${Number(pm.a_lat || 1.6).toFixed(1)} m/s² | ` +
    `j_max=${Number(pm.max_jerk || 5.5).toFixed(1)} m/s³`;
}

function syncSpeedWidget(num) {
  appState.latestParams.v_max = num;
  appState.speedOverrideUntil = Date.now() + 1200;
  const mainEl = document.getElementById("val-speed-display");
  const kmhEl = document.getElementById("val-speed-kmh");
  const inlineSlider = document.getElementById("speed-slider-inline");
  if (mainEl) mainEl.textContent = num.toFixed(2);
  if (kmhEl) kmhEl.textContent = `${(num * 3.6).toFixed(1)} km/h`;
  if (inlineSlider) inlineSlider.value = num;
  document.querySelectorAll("[data-speed]").forEach((btn) => {
    btn.classList.toggle(
      "active-speed",
      Math.abs(num - parseFloat(btn.dataset.speed)) < 0.05,
    );
  });
}

function dispatchSliderChange(entry, rawVal, immediate = false) {
  const { spec } = entry;
  const clamped = Math.min(spec.max, Math.max(spec.min, rawVal));
  const num = spec.isInt
    ? Math.round(clamped)
    : parseFloat(clamped.toFixed(spec.dec));

  entry.input.value = num;
  entry.numInput.value = formatNum(spec, num);
  updateTrackFill(entry, num);

  appState.latestParams[spec.name] = num;
  if (spec.name === "v_max") syncSpeedWidget(num);
  if (spec.group === "sliders-motion") updateMotionSummary();

  const send = () => {
    postAction({
      action: "set_param",
      name: spec.name,
      type: spec.isInt ? "int" : "double",
      value: num,
      to_ctrl: spec.ctrl,
      to_sim: spec.sim,
    });
  };

  if (debounceTimers.has(spec.name))
    clearTimeout(debounceTimers.get(spec.name));
  if (immediate) {
    send();
  } else {
    debounceTimers.set(spec.name, setTimeout(send, 40));
  }
}

export function initSliders() {
  for (const spec of SLIDER_SPECS) {
    const container = document.getElementById(spec.group);
    if (!container) continue;

    const row = document.createElement("div");
    row.className = "slider-row";

    const top = document.createElement("div");
    top.className = "slider-top";

    const lblGrp = document.createElement("div");
    lblGrp.className = "slider-label-group";

    const lbl = document.createElement("span");
    lbl.className = "slider-label";
    lbl.textContent = spec.label;

    const keyEl = document.createElement("span");
    keyEl.className = "slider-param-key";
    keyEl.textContent = spec.name;

    lblGrp.appendChild(lbl);
    lblGrp.appendChild(keyEl);

    const rightWrap = document.createElement("div");
    rightWrap.className = "slider-input-wrap";

    const numInput = document.createElement("input");
    numInput.type = "number";
    numInput.className = `slider-num-input ${spec.color}`;
    numInput.min = spec.min;
    numInput.max = spec.max;
    numInput.step = spec.step;
    numInput.value = formatNum(spec, spec.init);
    numInput.ariaLabel = spec.label;

    const unitEl = document.createElement("span");
    unitEl.className = "slider-unit";
    unitEl.textContent = spec.unit || "—";

    const resetBtn = document.createElement("button");
    resetBtn.type = "button";
    resetBtn.className = "slider-reset-btn";
    resetBtn.title = `Reset ${spec.name} to default (${formatNum(spec, spec.init)})`;
    resetBtn.textContent = "↺";

    rightWrap.appendChild(numInput);
    rightWrap.appendChild(unitEl);
    rightWrap.appendChild(resetBtn);

    top.appendChild(lblGrp);
    top.appendChild(rightWrap);

    const trackRow = document.createElement("div");
    trackRow.className = "slider-track-row";

    const minBound = document.createElement("span");
    minBound.className = "slider-bound";
    minBound.textContent = formatNum(spec, spec.min);

    const input = document.createElement("input");
    input.type = "range";
    input.min = spec.min;
    input.max = spec.max;
    input.step = spec.step;
    input.value = spec.init;

    const maxBound = document.createElement("span");
    maxBound.className = "slider-bound max";
    maxBound.textContent = formatNum(spec, spec.max);

    trackRow.appendChild(minBound);
    trackRow.appendChild(input);
    trackRow.appendChild(maxBound);

    const entry = { spec, input, numInput, resetBtn, dragging: false };
    sliderMap.set(spec.name, entry);
    updateTrackFill(entry, spec.init);

    input.addEventListener("pointerdown", () => {
      entry.dragging = true;
    });
    const endDrag = () => {
      entry.dragging = false;
    };
    input.addEventListener("pointerup", endDrag);
    input.addEventListener("pointercancel", endDrag);
    input.addEventListener("blur", endDrag);

    input.addEventListener("input", () => {
      const val = spec.isInt
        ? parseInt(input.value, 10)
        : parseFloat(input.value);
      if (Number.isFinite(val)) dispatchSliderChange(entry, val, false);
    });

    numInput.addEventListener("focus", () => {
      entry.dragging = true;
    });
    numInput.addEventListener("blur", () => {
      entry.dragging = false;
      const val = spec.isInt
        ? parseInt(numInput.value, 10)
        : parseFloat(numInput.value);
      if (Number.isFinite(val)) {
        dispatchSliderChange(entry, val, true);
      } else {
        numInput.value = formatNum(spec, parseFloat(input.value));
      }
    });
    numInput.addEventListener("keydown", (e) => {
      if (e.key === "Enter") numInput.blur();
    });

    resetBtn.addEventListener("click", () => {
      dispatchSliderChange(entry, spec.init, true);
    });

    row.appendChild(top);
    row.appendChild(trackRow);
    container.appendChild(row);
  }
  updateMotionSummary();
}

export function setSliderFromSync(name, val) {
  const entry = sliderMap.get(name);
  if (!entry || entry.dragging) return;
  const clamped = Math.min(entry.spec.max, Math.max(entry.spec.min, val));
  entry.input.value = clamped;
  entry.numInput.value = formatNum(entry.spec, clamped);
  updateTrackFill(entry, clamped);
}

export function getSliderVal(name, fallback) {
  const entry = sliderMap.get(name);
  if (!entry) return fallback;
  const v = parseFloat(entry.input.value);
  return Number.isFinite(v) ? v : fallback;
}
