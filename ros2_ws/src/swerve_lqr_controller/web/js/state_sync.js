// ============================================================================
// Module: js/state_sync.js
// Purpose: Streams 25 Hz ROS 2 SSE state snapshots across all 3 views:
//          View 1 (Unified Mission Control Cockpit: SE(2) state, 4-pod table &
//          schematic, mini-charts, dual-axis DARE gains, loop budget),
//          View 2 (Swerve Kinematics), and View 3 (Oscilloscope & Tuning).
// ============================================================================

import { appState, fmtSigned, setToast } from "./api.js";
import {
  SLIDER_SPECS,
  setSliderFromSync,
  getSliderVal,
  updateMotionSummary,
} from "./sliders.js";
import { setManualModeUI } from "./teleop_pad.js";
import {
  updateHeadingUI,
  updatePipelineFlags,
  updatePresetUI,
  updateProfileUI,
  updateRunModeUI,
  updateSpeedRegulatorUI,
  updateUrdfSummary,
  updateZeroOvershootUI,
} from "./controls.js";
import { recomputeSceneBounds, rvizScene } from "./rviz_viewport.js";

const PHASE_NAMES = ["ACCEL", "CRUISE", "CORNER", "BRAKING", "GOAL", "PAUSED"];

function setTopStatus(cls, text) {
  const badge = document.getElementById("status-badge");
  const label = document.getElementById("status-text");
  if (badge) badge.className = `status-badge ${cls}`;
  if (label) label.textContent = text;
}

const ICON_PLAY = '<path d="M4 2.8L13 8l-9 5.2V2.8z"/>';
const ICON_PAUSE =
  '<rect x="3.5" y="2.8" width="3.2" height="10.4" rx="0.6"/><rect x="9.3" y="2.8" width="3.2" height="10.4" rx="0.6"/>';
const ICON_LOCK =
  '<rect x="3.5" y="7" width="9" height="6.5" rx="1" fill="none" stroke="currentColor" stroke-width="1.6"/><path d="M5.5 7V5a2.5 2.5 0 0 1 5 0v2" fill="none" stroke="currentColor" stroke-width="1.6"/>';

function setPlayButtonState(cls, text, icon = ICON_PLAY) {
  const btn = document.getElementById("btn-play");
  const lbl = document.getElementById("btn-play-label");
  const ico = document.getElementById("btn-play-icon");
  if (btn) btn.className = `engage-action-btn ${cls}`.trim();
  if (lbl) lbl.textContent = text;
  if (ico) ico.innerHTML = icon;
}

function applySyncedParams(pm) {
  appState.latestParams = { ...appState.latestParams, ...pm };
  for (const spec of SLIDER_SPECS) {
    if (pm[spec.name] !== undefined)
      setSliderFromSync(spec.name, pm[spec.name]);
  }

  if (pm.preset) updatePresetUI(pm.preset);
  if (pm.heading_mode) updateHeadingUI(pm.heading_mode);
  if (pm.run_mode) updateRunModeUI(pm.run_mode);
  if (pm.profile) updateProfileUI(pm.profile);
  if (pm.zero_overshoot !== undefined)
    updateZeroOvershootUI(Boolean(pm.zero_overshoot));
  if (pm.v_max !== undefined && Date.now() > appState.speedOverrideUntil) {
    updateSpeedRegulatorUI(pm.v_max);
  }

  const devSel = document.getElementById("device-profile-select");
  if (devSel && pm.device_profile) devSel.value = pm.device_profile;

  const setChk = (id, v) => {
    const el = document.getElementById(id);
    if (el) el.checked = Boolean(v);
  };
  setChk("chk-feedforward", pm.use_feedforward);
  setChk("chk-azopt", pm.azimuth_optimization);
  setChk("chk-cosine", pm.cosine_scaling);
  setChk("chk-desat", pm.desaturate_and_discretize);

  if (pm.manual_override !== undefined) {
    setManualModeUI(Boolean(pm.manual_override));
  }

  const uComp = document.getElementById("urdf-compute");
  const uDet = document.getElementById("urdf-detail");
  if (uComp && pm.urdf_compute) uComp.value = pm.urdf_compute;
  if (uDet && pm.urdf_detail) uDet.value = pm.urdf_detail;
  setChk("urdf-bumpers", pm.urdf_bumpers);
  setChk("urdf-lidar", pm.urdf_lidar);
  setChk("urdf-camera", pm.urdf_camera);
  setChk("urdf-imu", pm.urdf_imu);
  updateUrdfSummary();
  updateMotionSummary();
  updatePipelineFlags();
}

export function connectTelemetryStream(
  charts,
  missionCharts,
  swerveViz,
  rvizViews = [],
) {
  let lastParamRev = -1;
  let lastToastSeq = -1;
  let lastSelectCustomSeq = -1;
  let lastChartTime = -1;
  let hwChartT0 = -1;
  let fetchingSceneRev = -1;

  const fetchSceneIfNeeded = (rev) => {
    if (rev === undefined || rev === rvizScene.sceneRev || rev === fetchingSceneRev) {
      return;
    }
    fetchingSceneRev = rev;
    fetch("/api/scene")
      .then((res) => res.json())
      .then((sc) => {
        if (!sc) return;
        rvizScene.sceneRev = sc.scene_rev ?? rev;
        rvizScene.refPath = Array.isArray(sc.ref_path) ? sc.ref_path : [];
        rvizScene.hasStart = Boolean(sc.has_start);
        rvizScene.start = Array.isArray(sc.start) ? sc.start : [0, 0];
        rvizScene.hasGoal = Boolean(sc.has_goal);
        rvizScene.goal = Array.isArray(sc.goal) ? sc.goal : [0, 0];
        rvizScene.customWaypoints = Array.isArray(sc.custom_waypoints)
          ? sc.custom_waypoints
          : [];
        recomputeSceneBounds();
        rvizViews.forEach((v) => v.onSceneUpdated());
      })
      .catch(() => {
        fetchingSceneRev = -1;
      });
  };

  const allCharts = [...Object.values(charts), ...Object.values(missionCharts)];

  appState.clearCharts = () => {
    allCharts.forEach((c) => c.clear());
    lastChartTime = -1;
    hwChartT0 = -1;
  };

  const setTxt = (id, v) => {
    const el = document.getElementById(id);
    if (el) el.textContent = v;
  };

  const applySnapshot = (state) => {
    if (!state) return;

    if (state.toast_seq !== undefined && state.toast_seq !== lastToastSeq) {
      lastToastSeq = state.toast_seq;
      if (state.toast_text) setToast(state.toast_text, "info");
    }

    if (
      state.select_custom_seq !== undefined &&
      state.select_custom_seq !== lastSelectCustomSeq
    ) {
      if (lastSelectCustomSeq >= 0 && state.select_custom_seq > 0) {
        updatePresetUI("custom");
      }
      lastSelectCustomSeq = state.select_custom_seq;
    }

    if (state.params && state.param_rev !== lastParamRev) {
      lastParamRev = state.param_rev;
      applySyncedParams(state.params);
    }

    // Edge Device & Host Health
    if (state.device) {
      const d = state.device;
      setTxt("device-badge", d.short_tag || "PC");
      setTxt("deck1-host-tag", `HOST: ${d.short_tag || "PC"} (${d.arch})`);
      setTxt(
        "host-info-box",
        `Detected: ${d.model_name} (${d.arch}, ${d.cpu_cores} cores)\nBuild Target: ${d.build_target}`,
      );

      const cpuTxt = `${d.cpu_pct.toFixed(1)}%`;
      const tempTxt = d.temp_c > 0 ? `${d.temp_c.toFixed(1)}°C` : "N/A";
      const ramTxt =
        d.ram_total_mb > 0
          ? `${Math.round(d.ram_used_mb)}/${Math.round(d.ram_total_mb)} MB`
          : "-- MB";

      const diagCpu = document.getElementById("diag-cpu-temp");
      if (diagCpu) {
        diagCpu.textContent = `${cpuTxt} · ${tempTxt}`;
        diagCpu.className =
          "v " +
          (d.temp_c >= d.crit_temp_c
            ? "diag-error"
            : d.temp_c >= d.warn_temp_c
              ? "diag-warn"
              : "diag-ok");
      }
      setTxt("diag-ram-arch", `${ramTxt} · ${d.arch}`);

      setTxt("dev-cpu", `${d.cpu_pct.toFixed(1)} %`);
      setTxt("dev-temp", tempTxt);
      setTxt("dev-ram", ramTxt);
      setTxt("dev-arch", d.arch);
    }

    // Exact 2x2 SDA DARE Solver Readouts (Both XY and Yaw axes on View 1 & View 3)
    if (state.dare) {
      const dr = state.dare;
      setTxt(
        "diag-dare-xy",
        `[${dr.kp_xy.toFixed(2)}, ${dr.kv_xy.toFixed(2)}]`,
      );
      setTxt("diag-dare-zxy", `ζ=${dr.zeta_xy.toFixed(2)} (${dr.iter_xy} it)`);
      setTxt(
        "diag-dare-yaw",
        `[${dr.kp_yaw.toFixed(2)}, ${dr.kv_yaw.toFixed(2)}]`,
      );
      setTxt(
        "diag-dare-zyaw",
        `ζ=${dr.zeta_yaw.toFixed(2)} (${dr.iter_yaw} it)`,
      );

      setTxt("dare-kxy", `[${dr.kp_xy.toFixed(2)}, ${dr.kv_xy.toFixed(2)}]`);
      setTxt("dare-kyaw", `[${dr.kp_yaw.toFixed(2)}, ${dr.kv_yaw.toFixed(2)}]`);
      setTxt("dare-zxy", `${dr.zeta_xy.toFixed(2)} (${dr.iter_xy} it)`);
      setTxt("dare-zyaw", `${dr.zeta_yaw.toFixed(2)} (${dr.iter_yaw} it)`);
    }

    // Core Telemetry & Control State
    const t = state.telemetry;
    if (t) {
      appState.latestTelemetry = t;
      appState.xLockedState = Boolean(t.x_locked);

      const xlockBtn = document.getElementById("btn-xlock");
      if (xlockBtn)
        xlockBtn.classList.toggle("active-xlock", appState.xLockedState);

      const isStandby = t.paused && t.sim_time < 0.01 && !t.manual_override;
      const valMode = document.getElementById("val-mode");
      const diagOverall = document.getElementById("diag-overall");

      if (state.sim_online || state.ctrl_online) {
        if (t.x_locked) {
          setTopStatus("xlock", "X-LOCK BRAKE");
          if (valMode) {
            valMode.textContent = "X-LOCK";
            valMode.className = "amber";
          }
          setPlayButtonState("state-pause", "Release X-Lock Brake", ICON_LOCK);
        } else if (t.manual_override) {
          setTopStatus("manual", "MANUAL TELEOP");
          if (valMode) {
            valMode.textContent = "MANUAL";
            valMode.className = "violet";
          }
          setPlayButtonState(
            t.paused ? "" : "state-pause",
            t.paused ? "Resume Manual Sim" : "Pause Simulation",
            t.paused ? ICON_PLAY : ICON_PAUSE,
          );
        } else if (isStandby) {
          setTopStatus("standby", "STANDBY");
          if (valMode) {
            valMode.textContent = "STANDBY";
            valMode.className = "amber";
          }
          setPlayButtonState("", "Engage LQR Tracking", ICON_PLAY);
        } else if (t.paused) {
          setTopStatus("standby", "PAUSED");
          if (valMode) {
            valMode.textContent = "PAUSED";
            valMode.className = "amber";
          }
          setPlayButtonState("", "Resume LQR Tracking", ICON_PLAY);
        } else if (t.finished && appState.latestParams.run_mode === "single") {
          setTopStatus("standby", "GOAL REACHED");
          if (valMode) {
            valMode.textContent = "GOAL";
            valMode.className = "emerald";
          }
          setPlayButtonState("", "Run Trajectory Again", ICON_PLAY);
        } else {
          const ph = PHASE_NAMES[t.phase_code] || "TRACKING";
          setTopStatus("tracking", `LQR ${ph}`);
          if (valMode) {
            valMode.textContent = ph;
            valMode.className = "cyan";
          }
          setPlayButtonState("state-pause", "Pause LQR Tracking", ICON_PAUSE);
        }

        if (diagOverall) {
          diagOverall.textContent = state.ctrl_online ? "NOMINAL" : "SIM ONLY";
          diagOverall.className = state.ctrl_online
            ? "group-badge diag-ok"
            : "group-badge diag-warn";
        }
      } else {
        setTopStatus("stopped", "WAITING ROS 2");
        if (diagOverall) {
          diagOverall.textContent = "OFFLINE";
          diagOverall.className = "group-badge diag-wait";
        }
      }

      // Header clock & 6-State SE(2) Matrix (View 1)
      const rateHz = appState.latestParams.control_rate_hz || 50;
      const periodMs = 1000.0 / Math.max(1.0, rateHz);
      setTxt(
        "hdr-clock",
        `${Math.round(rateHz)} HZ · t=${t.sim_time.toFixed(2)}s`,
      );
      setTxt("pipeline-rate-tag", `${Math.round(rateHz)} HZ · ${periodMs.toFixed(0)} ms`);

      setTxt("val-x", fmtSigned(t.pose_x, 3));
      setTxt("val-y", fmtSigned(t.pose_y, 3));
      setTxt("val-yaw", fmtSigned(t.pose_theta_deg, 1));
      setTxt("val-body-vx", fmtSigned(t.body_vx, 2));
      setTxt("val-body-vy", fmtSigned(t.body_vy, 2));
      setTxt("val-body-omega", fmtSigned(t.omega, 2));

      // Tracking Precision KPIs (View 1 + View 3)
      setTxt("val-rmse", t.rmse.toFixed(4));
      setTxt("hud-ey", fmtSigned(t.ey, 3));
      setTxt("val-peak", t.peak_ey.toFixed(4));
      setTxt("hud-eth", fmtSigned(t.e_theta_deg, 1));
      setTxt("val-over", t.overshoot.toFixed(4));

      setTxt("kpi-rmse", `${t.rmse.toFixed(4)} m`);
      setTxt("kpi-peak", `${t.peak_ey.toFixed(4)} m`);
      setTxt("kpi-eth", `${Math.abs(t.e_theta_deg).toFixed(1)}°`);
      setTxt("kpi-over", `${t.overshoot.toFixed(4)} m`);

      // Progress & Velocity Strip
      const totalS = Math.max(0.01, t.total_s);
      const pct = Math.min(
        100,
        Math.max(0, Math.round((t.s_proj / totalS) * 100)),
      );
      const pFill = document.getElementById("progress-fill");
      if (pFill) pFill.style.width = `${pct}%`;
      setTxt(
        "progress-label",
        `${t.s_proj.toFixed(2)} / ${totalS.toFixed(2)} m (${pct}%)`,
      );
      setTxt(
        "val-telem-spd",
        `${t.speed.toFixed(2)} / ${t.v_ref.toFixed(2)} m/s`,
      );
      const accEl = document.getElementById("val-telem-acc");
      if (accEl) {
        accEl.textContent = `${fmtSigned(t.a_long, 2)} m/s²`;
        accEl.className = t.a_long >= -0.05 ? "emerald" : "coral";
      }

      // Goal Distance / Laps / Final Stop Error
      if (appState.latestParams.run_mode === "loop") {
        setTxt("val-dist-title", "Laps");
        setTxt("val-dist-unit", "cnt");
        setTxt("val-dist", `${t.laps}`);
        setTxt("kpi-dist-title", "Completed Laps");
        setTxt("kpi-dist", `${t.laps}`);
      } else if (t.finished) {
        const mm = (t.dist_goal * 1000.0).toFixed(1);
        setTxt("val-dist-title", "Stop Err");
        setTxt("val-dist-unit", "mm");
        setTxt("val-dist", mm);
        setTxt("kpi-dist-title", "Final Stop Error");
        setTxt("kpi-dist", `${mm} mm`);
      } else {
        setTxt("val-dist-title", "Goal Dist");
        setTxt("val-dist-unit", "m");
        setTxt("val-dist", t.dist_goal.toFixed(2));
        setTxt("kpi-dist-title", "Goal Distance");
        setTxt("kpi-dist", `${t.dist_goal.toFixed(2)} m`);
      }

      // Real-Time Loop Timing & Tick Budget Bar
      const timingStr =
        state.ctrl_online && state.sim_online
          ? `${Math.round(t.ctrl_exec_us)} / ${Math.round(t.sim_step_us)} µs`
          : state.ctrl_online
            ? `${Math.round(t.ctrl_exec_us)} µs`
            : state.sim_online
              ? `-- / ${Math.round(t.sim_step_us)} µs`
              : "-- / -- µs";
      setTxt("diag-timing", timingStr);
      setTxt("kpi-timing", timingStr);

      const totalUs =
        (state.ctrl_online ? t.ctrl_exec_us : 0) +
        (state.sim_online ? t.sim_step_us : 0);
      const budgetPct = Math.min(100, (totalUs / (periodMs * 1000.0)) * 100.0);
      setTxt(
        "diag-budget-pct",
        `${budgetPct.toFixed(1)}% / ${periodMs.toFixed(0)}ms`,
      );
      const bFill = document.getElementById("diag-budget-fill");
      if (bFill) {
        bFill.style.width = `${Math.max(2, budgetPct).toFixed(1)}%`;
        bFill.style.background =
          budgetPct > 70
            ? "var(--accent-red)"
            : budgetPct > 35
              ? "var(--accent-amber)"
              : "var(--accent-emerald)";
      }

      setTxt("wp-count-lbl", `Staged: ${t.custom_wp_count} pts`);

      // View 2 Full-Screen 3D RViz HUD readouts
      setTxt(
        "rviz-hud-pose",
        `${fmtSigned(t.pose_x, 2)}, ${fmtSigned(t.pose_y, 2)} m · ${fmtSigned(t.pose_theta_deg, 1)}°`,
      );
      setTxt("rviz-hud-spd", `${t.speed.toFixed(2)} / ${t.v_ref.toFixed(2)} m/s`);
      setTxt("rviz-hud-ey", `${fmtSigned(t.ey, 3)} m`);
      setTxt("rviz-hud-eth", `${fmtSigned(t.e_theta_deg, 1)}°`);

      // View 3 Swerve Chassis Kinematics Summary
      setTxt(
        "sw-val-pos",
        `${fmtSigned(t.pose_x, 2)}, ${fmtSigned(t.pose_y, 2)}`,
      );
      setTxt("sw-val-yaw", `${fmtSigned(t.pose_theta_deg, 1)}°`);
      setTxt(
        "sw-val-bvel",
        `${fmtSigned(t.body_vx, 2)}, ${fmtSigned(t.body_vy, 2)}`,
      );
      setTxt(
        "sw-val-spd",
        `${t.speed.toFixed(2)} m/s · ${fmtSigned(t.omega, 2)} r/s`,
      );

      // Push live samples to View 3 Oscilloscope AND View 1 Mini-Charts
      if (state.sim_online) {
        if (t.sim_time + 0.05 < lastChartTime) appState.clearCharts();
        if (t.sim_time > lastChartTime + 0.005) {
          charts.vel.pushSample(t.sim_time, t.speed, t.v_ref);
          charts.acc.pushSample(t.sim_time, t.a_long);
          charts.err.pushSample(t.sim_time, t.ey);
          charts.yaw.pushSample(t.sim_time, t.e_theta_deg);
          missionCharts.vel.pushSample(t.sim_time, t.speed, t.v_ref);
          missionCharts.err.pushSample(t.sim_time, t.ey);
          lastChartTime = t.sim_time;
        }
      } else if (state.ctrl_online) {
        const nowS = performance.now() * 0.001;
        if (hwChartT0 < 0) hwChartT0 = nowS;
        const tRel = nowS - hwChartT0;
        if (tRel > lastChartTime + 0.02) {
          charts.vel.pushSample(tRel, t.speed, t.v_ref);
          charts.err.pushSample(tRel, t.ey);
          charts.yaw.pushSample(tRel, t.e_theta_deg);
          missionCharts.vel.pushSample(tRel, t.speed, t.v_ref);
          missionCharts.err.pushSample(tRel, t.ey);
          lastChartTime = tRel;
        }
      }
    }

    // View 1 & View 2 Swerve Kinematics Visualizers
    if (state.modules) {
      const m = state.modules;
      const vLim = getSliderVal("max_wheel_speed", 4.2);
      const actAng = m.actual_valid
        ? m.actual_angle
        : m.cmd_valid
          ? m.cmd_angle
          : [0, 0, 0, 0];
      const actSpd = m.actual_valid
        ? m.actual_speed
        : m.cmd_valid
          ? m.cmd_speed
          : [0, 0, 0, 0];
      const cmdAng = m.cmd_valid ? m.cmd_angle : [0, 0, 0, 0];
      const cmdSpd = m.cmd_valid ? m.cmd_speed : [0, 0, 0, 0];
      swerveViz.update(actAng, actSpd, cmdAng, cmdSpd, m.cmd_valid, vLim);
      rvizViews.forEach((v) => v.updateModules(actAng, actSpd));
    }

    // Embedded & Full-Screen 3D Web-RViz Scene Sync
    if (state.scene) {
      const sc = state.scene;
      fetchSceneIfNeeded(sc.scene_rev);
      rvizScene.hasProj = Boolean(sc.has_proj);
      rvizScene.projX = sc.proj_x || 0;
      rvizScene.projY = sc.proj_y || 0;
      rvizScene.impulseDia = sc.impulse_dia || 0;
      rvizScene.impulseAlpha = sc.impulse_alpha || 0;
      if (Array.isArray(sc.trail)) rvizScene.trail = sc.trail;
      if (Array.isArray(sc.pred_path)) rvizScene.predPath = sc.pred_path;
    }

    if (appState.activeView === "rviz") {
      rvizViews.forEach((v) => {
        if (!v.embedded) v.render();
      });
    } else if (appState.activeView === "decks" && appState.missionVizMode === "rviz") {
      rvizViews.forEach((v) => {
        if (v.embedded) v.render();
      });
    }
  };

  const sseBadge = document.getElementById("sse-badge");
  const streamTag = document.getElementById("terminal-stream-tag");
  const es = new EventSource("/api/stream");

  es.onopen = () => {
    if (sseBadge) {
      sseBadge.textContent = "SSE LIVE";
      sseBadge.className = "sse-pill live";
    }
    if (streamTag) streamTag.textContent = "SSE 25 HZ";
  };
  es.onmessage = (evt) => {
    try {
      applySnapshot(JSON.parse(evt.data));
    } catch (_) {}
  };
  es.onerror = () => {
    if (appState.shuttingDown) {
      if (sseBadge) {
        sseBadge.textContent = "OFFLINE";
        sseBadge.className = "sse-pill stopped";
      }
      if (streamTag) streamTag.textContent = "OFFLINE";
      setTopStatus("stopped", "SYSTEM OFFLINE");
      const killText = document.getElementById("btn-kill-text");
      if (killText) killText.textContent = "TERMINATED";
      const playBtn = document.getElementById("btn-play");
      if (playBtn) playBtn.disabled = true;
      setPlayButtonState(
        "state-offline",
        "Platform Offline — Re-run ./run_sim.sh",
      );
      setToast(
        "All ROS 2 processes stopped cleanly. Close this tab or run ./run_sim.sh to launch again.",
        "err",
      );
      es.close();
      return;
    }
    if (sseBadge) {
      sseBadge.textContent = "RECONNECTING";
      sseBadge.className = "sse-pill";
    }
  };
}
