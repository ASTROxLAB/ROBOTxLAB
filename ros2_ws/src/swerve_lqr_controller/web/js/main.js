// ============================================================================
// Module: js/main.js
// Purpose: Browser entry point assembling the 4-view Robotics Control Station
//          (Mission Control Cockpit, Embedded 3D Web-RViz, Swerve Kinematics,
//          and Telemetry & Tuning Studio) with ResizeObserver auto-scaling.
// ============================================================================

import { appendLog, appState, fmtSigned } from "./api.js";
import { TelemetryChart } from "./telemetry_chart.js";
import { SwerveVisualizer } from "./swerve_visualizer.js";
import { RvizViewport } from "./rviz_viewport.js";
import { initTeleopControls } from "./teleop_pad.js";
import { initSliders } from "./sliders.js";
import {
  initControls,
  updatePipelineFlags,
  updateSpeedRegulatorUI,
  updateUrdfSummary,
} from "./controls.js";
import { connectTelemetryStream } from "./state_sync.js";

// View 4 full oscilloscope charts
const charts = {
  vel: new TelemetryChart("chart-vel", {
    title: "Speed v(t) vs v_ref [m/s]",
    unit: "m/s",
    priLabel: "LQR",
    priColor: "#38bdf8",
    secLabel: "Ref",
    secColor: "#8b949e",
    secDashed: true,
    fixedRange: true,
    yMin: 0.0,
    yMax: 2.8,
    yDec: 1,
    valDec: 2,
  }),
  acc: new TelemetryChart("chart-acc", {
    title: "Longitudinal Accel a(t) [m/s²]",
    unit: "m/s²",
    priLabel: "+Acc",
    priColor: "#10b981",
    secLabel: "-Dec",
    secColor: "#ef4444",
    bipolar: true,
    fixedRange: false,
    minHalfSpan: 2.0,
    yDec: 1,
    valDec: 2,
  }),
  err: new TelemetryChart("chart-err", {
    title: "Cross-Track Error ey(t) [m]",
    unit: "m",
    priLabel: "ey",
    priColor: "#38bdf8",
    fixedRange: false,
    minHalfSpan: 0.15,
    yDec: 2,
    valDec: 4,
  }),
  yaw: new TelemetryChart("chart-yaw", {
    title: "Heading Error eθ(t) [deg]",
    unit: "deg",
    priLabel: "eθ",
    priColor: "#a78bfa",
    fixedRange: false,
    minHalfSpan: 8.0,
    yDec: 1,
    valDec: 2,
  }),
};

// View 1 cockpit embedded live mini-oscilloscopes
const missionCharts = {
  vel: new TelemetryChart("mission-chart-vel", {
    title: "SPEED v(t) / v_ref [m/s]",
    unit: "m/s",
    priLabel: "v",
    priColor: "#38bdf8",
    secLabel: "ref",
    secColor: "#8b949e",
    secDashed: true,
    fixedRange: true,
    compact: true,
    yMin: 0.0,
    yMax: 2.8,
    yDec: 1,
    valDec: 2,
  }),
  err: new TelemetryChart("mission-chart-err", {
    title: "CROSS-TRACK ERROR ey(t) [m]",
    unit: "m",
    priLabel: "ey",
    priColor: "#f59e0b",
    fixedRange: false,
    compact: true,
    minHalfSpan: 0.1,
    yDec: 2,
    valDec: 4,
  }),
};

// Embedded 3D Web-RViz (View 1 Deck 02) & Full-Screen 3D Web-RViz (View 2)
const missionRviz = new RvizViewport("mission-rviz-canvas", {
  embedded: true,
  defaultCamMode: "follow",
  dist: 7.4,
});

const fullRviz = new RvizViewport("rviz-canvas", {
  embedded: false,
  defaultCamMode: "orbit",
  dist: 14.5,
  onCursorMove: (gp) => {
    const el = document.getElementById("rviz-cursor-pos");
    if (el) {
      el.textContent = `CURSOR: X ${fmtSigned(gp.x, 2)}m, Y ${fmtSigned(gp.y, 2)}m`;
    }
  },
  onMeasureChange: (m) => {
    const pill = document.getElementById("rviz-hud-measure");
    if (!pill) return;
    if (!m) {
      pill.style.display = "none";
      return;
    }
    const dist = Math.hypot(m.x1 - m.x0, m.y1 - m.y0);
    const deg = (Math.atan2(m.y1 - m.y0, m.x1 - m.x0) * 180) / Math.PI;
    pill.style.display = "inline-block";
    pill.innerHTML = `DIST: <strong class="cyan">${dist.toFixed(2)} m · ${deg.toFixed(1)}°</strong>`;
  },
});

const rvizViews = [missionRviz, fullRviz];
const swerveViz = new SwerveVisualizer();

// Wire View 1 embedded RViz mini camera buttons
document.querySelectorAll("[data-mcam]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const mode = btn.dataset.mcam;
    missionRviz.setCamMode(mode);
    document.querySelectorAll("[data-mcam]").forEach((b) => {
      b.classList.toggle("active", b.dataset.mcam === mode);
    });
  });
});
document.getElementById("btn-mcam-fit")?.addEventListener("click", () => {
  missionRviz.fitTrack();
  document.querySelectorAll("[data-mcam]").forEach((b) => {
    b.classList.toggle("active", b.dataset.mcam === "orbit");
  });
});

// Wire View 2 full-screen 3D RViz tools, camera & Display layers
const TOOL_HINTS = {
  orbit: "ORBIT / PAN",
  pose: "DRAG POSE ON GROUND",
  waypoint: "CLICK GROUND TO ADD",
  measure: "DRAG RULER ON GROUND",
};
document.querySelectorAll("[data-rviz-tool]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const tool = btn.dataset.rvizTool;
    fullRviz.setTool(tool);
    document.querySelectorAll("[data-rviz-tool]").forEach((b) => {
      b.classList.toggle("active", b.dataset.rvizTool === tool);
    });
    const hint = document.getElementById("rviz-tool-hint");
    if (hint) hint.textContent = TOOL_HINTS[tool] || "ORBIT / PAN";
  });
});

document.querySelectorAll("[data-rviz-cam]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const mode = btn.dataset.rvizCam;
    fullRviz.setCamMode(mode);
    document.querySelectorAll("[data-rviz-cam]").forEach((b) => {
      b.classList.toggle("active", b.dataset.rvizCam === mode);
    });
  });
});
document.getElementById("rviz-cam-fit")?.addEventListener("click", () => {
  fullRviz.fitTrack();
  document.querySelectorAll("[data-rviz-cam]").forEach((b) => {
    b.classList.toggle("active", b.dataset.rvizCam === "orbit");
  });
});
document.getElementById("rviz-cam-robot")?.addEventListener("click", () => fullRviz.focusRobot());
document.getElementById("rviz-cam-reset")?.addEventListener("click", () => {
  fullRviz.resetCamera();
  document.querySelectorAll("[data-rviz-cam]").forEach((b) => {
    b.classList.toggle("active", b.dataset.rvizCam === "orbit");
  });
});
document.getElementById("rviz-zoom-in")?.addEventListener("click", () => fullRviz.zoomBy(1 / 1.25));
document.getElementById("rviz-zoom-out")?.addEventListener("click", () => fullRviz.zoomBy(1.25));

document.querySelectorAll("[data-rviz-layer]").forEach((chk) => {
  chk.addEventListener("change", () => {
    fullRviz.setLayer(chk.dataset.rvizLayer, chk.checked);
    missionRviz.setLayer(chk.dataset.rvizLayer, chk.checked);
  });
});

initSliders();
initControls();
initTeleopControls(swerveViz);
updateSpeedRegulatorUI(appState.latestParams.v_max);
updateUrdfSummary();
updatePipelineFlags();

const redrawVisible = () => {
  if (appState.activeView === "decks") {
    if (appState.missionVizMode === "rviz") {
      missionRviz.render();
    } else {
      swerveViz.renderAll();
    }
    Object.values(missionCharts).forEach((c) => c.draw());
  } else if (appState.activeView === "rviz") {
    fullRviz.render();
  } else if (appState.activeView === "telemetry") {
    Object.values(charts).forEach((c) => c.draw());
  } else if (appState.activeView === "swerve") {
    swerveViz.renderAll();
  }
};

appState.onViewChanged = () => {
  requestAnimationFrame(redrawVisible);
};

if (typeof ResizeObserver !== "undefined") {
  let rafId = 0;
  const schedule = () => {
    if (rafId) return;
    rafId = requestAnimationFrame(() => {
      rafId = 0;
      redrawVisible();
    });
  };
  const ro = new ResizeObserver(schedule);
  [...Object.values(charts), ...Object.values(missionCharts)].forEach((c) => {
    if (c.canvas) ro.observe(c.canvas);
  });
  if (swerveViz.canvas) ro.observe(swerveViz.canvas);
  if (swerveViz.missionCanvas) ro.observe(swerveViz.missionCanvas);
  if (missionRviz.canvas) ro.observe(missionRviz.canvas);
  if (fullRviz.canvas) ro.observe(fullRviz.canvas);
  ["compass-fl", "compass-fr", "compass-bl", "compass-br"].forEach((id) => {
    const el = document.getElementById(id);
    if (el) ro.observe(el);
  });
}

appendLog("4WIS/4WID Swerve LQR Control Station + Embedded 3D Web-RViz initialized.", "sys");
appendLog('Standby ready — press Space or click "Engage LQR Tracking" to start.', "info");
window.addEventListener("resize", redrawVisible);
connectTelemetryStream(charts, missionCharts, swerveViz, rvizViews);
requestAnimationFrame(redrawVisible);
