// ============================================================================
// Module: js/api.js
// Purpose: Shared HTTP REST client, live event console logger, Retina canvas
//          scaler, and reactive state shared across all ES6 modules.
// ============================================================================

export const RAD_TO_DEG = 180.0 / Math.PI;

export const appState = {
  activeView: "decks",
  missionVizMode: "rviz",
  latestTelemetry: null,
  latestParams: {
    control_rate_hz: 50.0,
    wheelbase: 0.6,
    trackwidth: 0.6,
    wheel_radius: 0.08,
    v_max: 2.4,
    a_acc: 1.5,
    a_dec: 1.8,
    a_lat: 1.6,
    max_jerk: 5.5,
    run_mode: "single",
    profile: "scurve",
    preset: "scurve",
    heading_mode: "tangent",
    zero_overshoot: true,
    use_feedforward: true,
    azimuth_optimization: true,
    cosine_scaling: true,
    desaturate_and_discretize: true,
    manual_override: false,
    max_wheel_speed: 4.2,
  },
  xLockedState: false,
  shuttingDown: false,
  speedOverrideUntil: 0,
  clearCharts: () => {},
  onViewChanged: () => {},
};

export function fmtSigned(v, decimals) {
  const num = Number.isFinite(v) ? v : 0;
  return (num >= 0 ? "+" : "") + num.toFixed(decimals);
}

export function prepareCanvas(canvas) {
  if (!canvas) return null;
  const rect = canvas.getBoundingClientRect();
  if (rect.width < 4 || rect.height < 4) return null;
  const dpr = window.devicePixelRatio || 1;
  const w = Math.max(10, Math.round(rect.width));
  const h = Math.max(10, Math.round(rect.height));
  const bw = Math.round(w * dpr);
  const bh = Math.round(h * dpr);
  if (canvas.width !== bw || canvas.height !== bh) {
    canvas.width = bw;
    canvas.height = bh;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

function nowStamp() {
  const d = new Date();
  const pad = (n) => String(n).padStart(2, "0");
  return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
}

function updateLogCount() {
  const el = document.getElementById("console-output");
  const badge = document.getElementById("log-count");
  if (!el || !badge) return;
  const n = el.children.length;
  badge.textContent = n === 1 ? "1 entry" : `${n} entries`;
}

export function appendLog(msg, level = "info") {
  const el = document.getElementById("console-output");
  if (!el || !msg) return;
  const line = document.createElement("div");
  line.className = `log-line log-${level}`;
  line.textContent = `[${nowStamp()}] ${msg}`;
  el.appendChild(line);
  while (el.children.length > 150) {
    el.removeChild(el.firstChild);
  }
  el.scrollTop = el.scrollHeight;
  updateLogCount();
}

export function setToast(msg, level = "sys") {
  appendLog(msg, level);
}

export function clearConsoleLog() {
  const el = document.getElementById("console-output");
  if (!el) return;
  el.innerHTML = "";
  appendLog("Event log cleared.", "sys");
}

export async function postAction(payload) {
  try {
    const res = await fetch("/api/action", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    if (!data.ok && data.message) {
      appendLog(data.message, "warn");
    }
    return data;
  } catch (err) {
    if (!appState.shuttingDown) {
      appendLog("Web API request failed: " + err.message, "err");
    }
    return { ok: false };
  }
}
