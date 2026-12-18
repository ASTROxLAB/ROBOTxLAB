// ============================================================================
// Module: js/swerve_visualizer.js
// Purpose: Engineering-grade 4WIS/4WID Swerve Kinematics renderer:
//          - View 1 embedded Mission Control schematic + 4-pod telemetry table
//          - View 2 full-scale schematic with outboard non-overlapping callouts,
//            REP-103 triad, resultant body twist vector, ICR projection & rays
//          - View 2 aviation HSI-style Azimuth Compass Instruments (zero text
//            overlap with center hub)
// ============================================================================

import { RAD_TO_DEG, appState, fmtSigned, prepareCanvas } from "./api.js";

const POD_KEYS = ["fl", "fr", "bl", "br"];

function wrapAngleRad(a) {
  return Math.atan2(Math.sin(a), Math.cos(a));
}

export class SwerveVisualizer {
  constructor() {
    this.canvas = document.getElementById("swerve-canvas");
    this.missionCanvas = document.getElementById("mission-swerve-canvas");
    this.actualAngle = [0, 0, 0, 0];
    this.actualSpeed = [0, 0, 0, 0];
    this.cmdAngle = [0, 0, 0, 0];
    this.cmdSpeed = [0, 0, 0, 0];
    this.hasCmd = false;
    this.maxSpeed = 4.2;
  }

  update(actualAngle, actualSpeed, cmdAngle, cmdSpeed, hasCmd, maxSpeed) {
    for (let i = 0; i < 4; i++) {
      this.actualAngle[i] = actualAngle[i] || 0;
      this.actualSpeed[i] = actualSpeed[i] || 0;
      this.cmdAngle[i] = cmdAngle[i] || 0;
      this.cmdSpeed[i] = cmdSpeed[i] || 0;
    }
    this.hasCmd = Boolean(hasCmd);
    this.maxSpeed = Math.max(0.5, maxSpeed || 4.2);
    this.renderAll();
  }

  previewBodyTwist(vx, vy, omega) {
    const halfL = (appState.latestParams.wheelbase || 0.6) * 0.5;
    const halfW = (appState.latestParams.trackwidth || 0.6) * 0.5;
    const mounts = [
      [+halfL, +halfW],
      [+halfL, -halfW],
      [-halfL, +halfW],
      [-halfL, -halfW],
    ];
    for (let i = 0; i < 4; i++) {
      const [lx, ly] = mounts[i];
      const vix = vx - omega * ly;
      const viy = vy + omega * lx;
      const spd = Math.hypot(vix, viy);
      if (spd > 0.01) {
        const rawAng = Math.atan2(viy, vix);
        let delta = wrapAngleRad(rawAng - this.actualAngle[i]);
        let optSpd = spd;
        if (Math.abs(delta) > Math.PI * 0.5) {
          delta = wrapAngleRad(delta - Math.sign(delta) * Math.PI);
          optSpd = -optSpd;
        }
        this.cmdAngle[i] = wrapAngleRad(this.actualAngle[i] + delta);
        this.cmdSpeed[i] = optSpd;
      } else {
        this.cmdSpeed[i] = 0;
      }
    }
    this.hasCmd = true;
    this.renderAll();
  }

  renderAll() {
    if (appState.activeView === "decks") {
      if (appState.missionVizMode === "pods") {
        this.renderSchematic(this.missionCanvas, true);
      }
      this.renderMissionPodTable();
    } else if (appState.activeView === "swerve") {
      this.renderSchematic(this.canvas, false);
      this.renderCompassCards();
    }
  }

  renderMissionPodTable() {
    for (let i = 0; i < 4; i++) {
      const k = POD_KEYS[i];
      const angRad = this.actualAngle[i];
      const angDeg = angRad * RAD_TO_DEG;
      const spd = this.actualSpeed[i];
      const ratio = Math.min(1, Math.abs(spd) / this.maxSpeed);
      const saturated = ratio >= 0.94;
      const errDeg = this.hasCmd
        ? Math.abs(wrapAngleRad(this.cmdAngle[i] - angRad)) * RAD_TO_DEG
        : 0;

      const angEl = document.getElementById(`pod-ang-${k}`);
      if (angEl) angEl.textContent = `${fmtSigned(angDeg, 1)}°`;

      const radEl = document.getElementById(`pod-rad-${k}`);
      if (radEl) radEl.textContent = fmtSigned(angRad, 2);

      const spdEl = document.getElementById(`pod-spd-${k}`);
      if (spdEl) {
        spdEl.textContent = `${fmtSigned(spd, 2)} m/s`;
        spdEl.style.color = saturated
          ? "#f59e0b"
          : spd < -0.04
            ? "#fda4af"
            : "#38bdf8";
      }

      const errEl = document.getElementById(`pod-err-${k}`);
      if (errEl) {
        errEl.textContent = `${errDeg.toFixed(1)}°`;
        errEl.style.color = errDeg > 8.0 ? "#f59e0b" : "#6e7b8b";
      }

      const stEl = document.getElementById(`pod-st-${k}`);
      if (stEl) {
        if (appState.xLockedState) {
          stEl.textContent = "LOCK";
          stEl.className = "pod-state-badge lock";
        } else if (saturated) {
          stEl.textContent = "SAT";
          stEl.className = "pod-state-badge sat";
        } else if (spd < -0.05) {
          stEl.textContent = "REV";
          stEl.className = "pod-state-badge rev";
        } else {
          stEl.textContent = "FWD";
          stEl.className = "pod-state-badge";
        }
      }
    }

    // Update ICR readout badge on View 1 canvas overlay
    const icrTag = document.getElementById("mission-icr-tag");
    const t = appState.latestTelemetry;
    if (icrTag) {
      if (t && Math.abs(t.omega) > 0.08) {
        const rTurn = Math.hypot(t.body_vx, t.body_vy) / Math.abs(t.omega);
        icrTag.textContent = `ICR R=${rTurn.toFixed(2)} m`;
      } else {
        icrTag.textContent = "ICR: ∞ (STRAIGHT)";
      }
    }
  }

  renderCompassCards() {
    for (let i = 0; i < 4; i++) {
      const k = POD_KEYS[i];
      const angRad = this.actualAngle[i];
      const angDeg = angRad * RAD_TO_DEG;
      const spd = this.actualSpeed[i];
      const ratio = Math.min(1, Math.abs(spd) / this.maxSpeed);
      const saturated = ratio >= 0.94;
      const errDeg = this.hasCmd
        ? Math.abs(wrapAngleRad(this.cmdAngle[i] - angRad)) * RAD_TO_DEG
        : 0;

      const card = document.getElementById(`card-mod-${k}`);
      if (card) card.classList.toggle("saturated", saturated);

      const angEl = document.getElementById(`angle-text-${k}`);
      if (angEl) angEl.textContent = `${fmtSigned(angDeg, 1)}°`;

      const radEl = document.getElementById(`rad-val-${k}`);
      if (radEl) radEl.textContent = `${fmtSigned(angRad, 2)} rad`;

      const spdEl = document.getElementById(`speed-val-${k}`);
      if (spdEl) {
        spdEl.textContent = `${fmtSigned(spd, 2)} m/s`;
        spdEl.style.color = saturated
          ? "#f59e0b"
          : spd < -0.04
            ? "#fda4af"
            : "#38bdf8";
      }

      const barEl = document.getElementById(`speed-bar-${k}`);
      if (barEl) {
        barEl.style.width = `${(ratio * 100).toFixed(1)}%`;
        barEl.style.background = saturated
          ? "#f59e0b"
          : spd < -0.04
            ? "#fb7185"
            : "#38bdf8";
      }

      const errEl = document.getElementById(`cmd-err-${k}`);
      if (errEl) {
        errEl.textContent = `${errDeg.toFixed(1)}°`;
        errEl.style.color = errDeg > 8.0 ? "#f59e0b" : "#9aa7b8";
      }

      const invEl = document.getElementById(`inv-badge-${k}`);
      if (invEl) {
        if (appState.xLockedState) {
          invEl.textContent = "LOCK";
          invEl.style.color = "#f59e0b";
        } else if (saturated) {
          invEl.textContent = "SAT";
          invEl.style.color = "#f59e0b";
        } else if (spd < -0.05) {
          invEl.textContent = "REV";
          invEl.style.color = "#fda4af";
        } else {
          invEl.textContent = "FWD";
          invEl.style.color = "#10b981";
        }
      }

      this.drawCompassDial(
        `compass-${k}`,
        angRad,
        spd,
        this.cmdAngle[i],
        this.cmdSpeed[i],
      );
    }
  }

  // Aviation HSI-style Azimuth Instrument (clean center hub, cardinal labels, no text overlap!)
  drawCompassDial(canvasId, angRad, spd, cmdAngRad, cmdSpd) {
    const canvas = document.getElementById(canvasId);
    const prep = prepareCanvas(canvas);
    if (!prep) return;
    const { ctx, w, h } = prep;
    ctx.clearRect(0, 0, w, h);

    const cx = w * 0.5;
    const cy = h * 0.5;
    const size = Math.min(w, h);
    const r = Math.max(22, size * 0.355);

    // Subtle instrument face fill
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fillStyle = "#0c1118";
    ctx.fill();
    ctx.strokeStyle = "#283446";
    ctx.lineWidth = 1.5;
    ctx.stroke();

    // Inner reference ring
    ctx.beginPath();
    ctx.arc(cx, cy, r * 0.58, 0, Math.PI * 2);
    ctx.strokeStyle = "rgba(44, 56, 73, 0.55)";
    ctx.lineWidth = 1;
    ctx.stroke();

    // Crosshairs
    ctx.strokeStyle = "rgba(44, 56, 73, 0.45)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - r + 9, cy);
    ctx.lineTo(cx + r - 9, cy);
    ctx.moveTo(cx, cy - r + 9);
    ctx.lineTo(cx, cy + r - 9);
    ctx.stroke();

    // Bearing ticks every 15 deg (major 90, medium 45)
    for (let deg = 0; deg < 360; deg += 15) {
      const a = ((deg - 90) * Math.PI) / 180;
      const major = deg % 90 === 0;
      const med = deg % 45 === 0 && !major;
      const len = major ? 8 : med ? 5.5 : 3.2;
      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(a) * r, cy + Math.sin(a) * r);
      ctx.lineTo(cx + Math.cos(a) * (r - len), cy + Math.sin(a) * (r - len));
      ctx.strokeStyle = major
        ? deg === 0
          ? "#10b981"
          : "#38bdf8"
        : med
          ? "#4c5c72"
          : "#2a3545";
      ctx.lineWidth = major ? 1.8 : 1;
      ctx.stroke();
    }

    // Outer cardinal degree labels (cleanly anchored inside canvas bounds)
    if (size >= 90) {
      ctx.font = '600 9px "JetBrains Mono", monospace';
      ctx.textBaseline = "middle";
      ctx.textAlign = "center";
      ctx.fillStyle = "#10b981";
      ctx.fillText("0°", cx, cy - r - 8);
      ctx.fillStyle = "#636e7b";
      ctx.fillText("±180", cx, cy + r + 9);
      ctx.textAlign = "right";
      ctx.fillText("+90", cx - r - 5, cy);
      ctx.textAlign = "left";
      ctx.fillText("-90", cx + r + 5, cy);
    }

    // Commanded target ghost needle (dashed cyan)
    if (this.hasCmd && Math.abs(cmdSpd) > 0.04) {
      const ca = -cmdAngRad - Math.PI * 0.5;
      ctx.save();
      ctx.setLineDash([3, 3]);
      ctx.strokeStyle = "rgba(56, 189, 248, 0.72)";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(ca) * (r - 6), cy + Math.sin(ca) * (r - 6));
      ctx.stroke();
      ctx.restore();
    }

    // Actual wheel orientation bar (double-ended spindle + forward arrowhead)
    const na = -angRad - Math.PI * 0.5;
    const tipR = r - 7;
    const tailR = r * 0.42;
    const col = appState.xLockedState
      ? "#f59e0b"
      : Math.abs(spd) > 0.05
        ? spd >= 0
          ? "#10b981"
          : "#fb7185"
        : "#38bdf8";

    // Tail line
    ctx.beginPath();
    ctx.moveTo(cx - Math.cos(na) * tailR, cy - Math.sin(na) * tailR);
    ctx.lineTo(cx + Math.cos(na) * tipR, cy + Math.sin(na) * tipR);
    ctx.strokeStyle = col;
    ctx.lineWidth = 2.4;
    ctx.stroke();

    // Forward triangle arrowhead on bearing rim
    const ax = cx + Math.cos(na) * (r - 4);
    const ay = cy + Math.sin(na) * (r - 4);
    const perp = na + Math.PI * 0.5;
    const bx = cx + Math.cos(na) * (r - 12);
    const by = cy + Math.sin(na) * (r - 12);
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(bx + Math.cos(perp) * 4.2, by + Math.sin(perp) * 4.2);
    ctx.lineTo(bx - Math.cos(perp) * 4.2, by - Math.sin(perp) * 4.2);
    ctx.closePath();
    ctx.fillStyle = col;
    ctx.fill();

    // Clean mechanical center boss
    ctx.beginPath();
    ctx.arc(cx, cy, 4.5, 0, Math.PI * 2);
    ctx.fillStyle = "#0f131a";
    ctx.fill();
    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = 1.6;
    ctx.stroke();
  }

  // Unified high-precision schematic renderer for both View 1 (compact) and View 2 (full)
  renderSchematic(targetCanvas, compact = false) {
    const prep = prepareCanvas(targetCanvas);
    if (!prep) return;
    const { ctx, w, h } = prep;
    ctx.clearRect(0, 0, w, h);

    const cx = w * 0.5;
    const cy = h * 0.5;
    const wb = appState.latestParams.wheelbase || 0.6;
    const tw = appState.latestParams.trackwidth || 0.6;
    const maxDim = Math.max(wb, tw, 0.45);
    const scaleFactor = compact ? 2.3 : 2.6;
    const ppm =
      Math.min(w * (compact ? 0.72 : 0.72), h * 0.88) / (maxDim * scaleFactor);

    // 1. Metric engineering grid (0.10 m cells)
    const gridPx = Math.max(18, 0.1 * ppm);
    ctx.strokeStyle = "rgba(44, 56, 73, 0.28)";
    ctx.lineWidth = 1;
    for (let x = cx % gridPx; x < w; x += gridPx) {
      const rx = Math.round(x) + 0.5;
      ctx.beginPath();
      ctx.moveTo(rx, 0);
      ctx.lineTo(rx, h);
      ctx.stroke();
    }
    for (let y = cy % gridPx; y < h; y += gridPx) {
      const ry = Math.round(y) + 0.5;
      ctx.beginPath();
      ctx.moveTo(0, ry);
      ctx.lineTo(w, ry);
      ctx.stroke();
    }

    // Center datum axes
    ctx.save();
    ctx.setLineDash([4, 5]);
    ctx.strokeStyle = "rgba(56, 189, 248, 0.18)";
    ctx.beginPath();
    ctx.moveTo(cx, 12);
    ctx.lineTo(cx, h - 12);
    ctx.moveTo(12, cy);
    ctx.lineTo(w - 12, cy);
    ctx.stroke();
    ctx.restore();

    const halfX = wb * 0.5 * ppm;
    const halfY = tw * 0.5 * ppm;
    const pad = Math.max(14, Math.min(28, ppm * 0.075));

    const pods = [
      { id: "FL", mx: cx - halfY, my: cy - halfX, idx: 0, side: -1 },
      { id: "FR", mx: cx + halfY, my: cy - halfX, idx: 1, side: +1 },
      { id: "BL", mx: cx - halfY, my: cy + halfX, idx: 2, side: -1 },
      { id: "BR", mx: cx + halfY, my: cy + halfX, idx: 3, side: +1 },
    ];

    // 2. Live ICR projection + perpendicular steering rays
    const t = appState.latestTelemetry;
    if (t && Math.abs(t.omega) > 0.14) {
      const icrX = -t.body_vy / t.omega;
      const icrY = t.body_vx / t.omega;
      const ix = cx - icrY * ppm;
      const iy = cy - icrX * ppm;
      if (Math.hypot(ix - cx, iy - cy) < Math.max(w, h) * 0.55) {
        ctx.save();
        ctx.setLineDash([3, 4]);
        ctx.strokeStyle = "rgba(167, 139, 250, 0.32)";
        ctx.lineWidth = 1;
        for (const pod of pods) {
          ctx.beginPath();
          ctx.moveTo(pod.mx, pod.my);
          ctx.lineTo(ix, iy);
          ctx.stroke();
        }
        ctx.strokeStyle = "rgba(167, 139, 250, 0.72)";
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(ix, iy);
        ctx.stroke();
        ctx.restore();

        ctx.beginPath();
        ctx.arc(ix, iy, 4.5, 0, Math.PI * 2);
        ctx.fillStyle = "#a78bfa";
        ctx.fill();
        ctx.font = '700 9.5px "JetBrains Mono", monospace';
        ctx.fillStyle = "#c4b5fd";
        ctx.textAlign = "center";
        ctx.fillText("ICR", ix, iy - 9);
      }
    }

    // 3. Parametric Chassis Frame
    ctx.save();
    ctx.translate(cx, cy);

    // Outer bumper silhouette
    ctx.beginPath();
    ctx.roundRect(
      -halfY - pad,
      -halfX - pad,
      (halfY + pad) * 2,
      (halfX + pad) * 2,
      10,
    );
    ctx.fillStyle = "rgba(15, 19, 26, 0.88)";
    ctx.fill();
    ctx.strokeStyle = appState.xLockedState ? "#f59e0b" : "#2c3849";
    ctx.lineWidth = 1.6;
    ctx.stroke();

    // Inner structural frame
    ctx.beginPath();
    ctx.roundRect(-halfY, -halfX, halfY * 2, halfX * 2, 4);
    ctx.strokeStyle = "rgba(154, 167, 184, 0.16)";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    // Diagonal cross-bracing (subtle CAD feel)
    ctx.strokeStyle = "rgba(44, 56, 73, 0.35)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(-halfY, -halfX);
    ctx.lineTo(halfY, halfX);
    ctx.moveTo(halfY, -halfX);
    ctx.lineTo(-halfY, halfX);
    ctx.stroke();

    // Forward (+X) precision indicator
    const fTop = -halfX - pad + 5;
    ctx.beginPath();
    ctx.moveTo(0, fTop);
    ctx.lineTo(-9, fTop + 11);
    ctx.lineTo(9, fTop + 11);
    ctx.closePath();
    ctx.fillStyle = "#10b981";
    ctx.fill();

    ctx.font = '700 9.5px "JetBrains Mono", monospace';
    ctx.fillStyle = "#10b981";
    ctx.textAlign = "center";
    ctx.fillText("FRONT +X", 0, fTop + 23);

    // Dimension annotation inside bottom rail (full view only so compact view stays clean)
    if (!compact) {
      ctx.fillStyle = "#6e7b8b";
      ctx.font = '600 9.5px "JetBrains Mono", monospace';
      ctx.fillText(
        `L=${wb.toFixed(2)}m × W=${tw.toFixed(2)}m`,
        0,
        halfX + pad - 7,
      );
    }

    // Resultant chassis body velocity vector (v_body) from origin
    if (t) {
      const vMag = Math.hypot(t.body_vx, t.body_vy);
      if (vMag > 0.04) {
        const vecScale = Math.min(
          halfX * 0.68,
          (vMag / this.maxSpeed) * halfX * 0.95 + 12,
        );
        const ux = -t.body_vy / vMag;
        const uy = -t.body_vx / vMag;
        const ex = ux * vecScale;
        const ey = uy * vecScale;
        ctx.strokeStyle = "#10b981";
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(ex, ey);
        ctx.stroke();

        const ang = Math.atan2(ey, ex);
        ctx.beginPath();
        ctx.moveTo(ex, ey);
        ctx.lineTo(
          ex - Math.cos(ang - 0.45) * 7,
          ey - Math.sin(ang - 0.45) * 7,
        );
        ctx.lineTo(
          ex - Math.cos(ang + 0.45) * 7,
          ey - Math.sin(ang + 0.45) * 7,
        );
        ctx.closePath();
        ctx.fillStyle = "#10b981";
        ctx.fill();
      }

      // Angular velocity ω arc around origin
      if (Math.abs(t.omega) > 0.06) {
        const rArc = Math.min(24, halfX * 0.34);
        const sweep = Math.min(Math.PI * 0.85, Math.abs(t.omega) * 0.45);
        const ccw = t.omega > 0;
        ctx.strokeStyle = "#a78bfa";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        if (ccw) {
          ctx.arc(0, 0, rArc, -Math.PI * 0.5, -Math.PI * 0.5 - sweep, true);
        } else {
          ctx.arc(0, 0, rArc, -Math.PI * 0.5, -Math.PI * 0.5 + sweep, false);
        }
        ctx.stroke();
      }
    }

    // Center chassis origin reticle
    ctx.beginPath();
    ctx.arc(0, 0, 4, 0, Math.PI * 2);
    ctx.fillStyle = "#38bdf8";
    ctx.fill();
    ctx.restore();

    // 4. Draw 4 Corner Swerve Pods + Non-overlapping Outboard Callouts
    const ringR = Math.max(13, Math.min(24, ppm * 0.082));
    const ww = Math.max(10, ringR * 0.68);
    const wh = Math.max(24, ringR * 1.72);
    const maxArrow = Math.min(compact ? 54 : 80, halfX * 0.92);

    for (const pod of pods) {
      const ang = this.actualAngle[pod.idx];
      const spd = this.actualSpeed[pod.idx];
      const cmdAng = this.cmdAngle[pod.idx];
      const cmdSpd = this.cmdSpeed[pod.idx];

      // Azimuth slewing ring
      ctx.beginPath();
      ctx.arc(pod.mx, pod.my, ringR, 0, Math.PI * 2);
      ctx.strokeStyle = "rgba(56, 189, 248, 0.28)";
      ctx.lineWidth = 1.4;
      ctx.stroke();

      // Commanded ghost wheel
      if (this.hasCmd && Math.abs(cmdSpd) > 0.05) {
        ctx.save();
        ctx.translate(pod.mx, pod.my);
        ctx.rotate(-cmdAng);
        ctx.setLineDash([3, 3]);
        ctx.strokeStyle = "rgba(56, 189, 248, 0.5)";
        ctx.lineWidth = 1.3;
        ctx.beginPath();
        ctx.roundRect(-ww * 0.5, -wh * 0.5, ww, wh, 3);
        ctx.stroke();
        ctx.restore();
      }

      // Actual wheel assembly + drive vector
      ctx.save();
      ctx.translate(pod.mx, pod.my);
      ctx.rotate(-ang);

      const tireStroke = appState.xLockedState
        ? "#f59e0b"
        : Math.abs(spd) > 0.05
          ? "#10b981"
          : "#38bdf8";

      ctx.beginPath();
      ctx.roundRect(-ww * 0.5, -wh * 0.5, ww, wh, 3);
      ctx.fillStyle = "#0a0e14";
      ctx.fill();
      ctx.strokeStyle = tireStroke;
      ctx.lineWidth = 1.8;
      ctx.stroke();

      // Tire tread lines
      ctx.strokeStyle = "rgba(255, 255, 255, 0.2)";
      ctx.lineWidth = 1;
      for (let ty = -wh * 0.5 + 5; ty <= wh * 0.5 - 5; ty += 5) {
        ctx.beginPath();
        ctx.moveTo(-ww * 0.5 + 2, ty);
        ctx.lineTo(ww * 0.5 - 2, ty);
        ctx.stroke();
      }

      // Hub center
      ctx.beginPath();
      ctx.arc(0, 0, 2.5, 0, Math.PI * 2);
      ctx.fillStyle = "#e6edf3";
      ctx.fill();

      // Velocity vector arrow
      if (Math.abs(spd) > 0.03) {
        const arrowLen = Math.min(
          maxArrow,
          (Math.abs(spd) / this.maxSpeed) * maxArrow + 10,
        );
        const dir = Math.sign(spd);
        const tipY = -dir * arrowLen;
        const vecCol = spd >= 0 ? "#38bdf8" : "#fb7185";

        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(0, tipY);
        ctx.strokeStyle = vecCol;
        ctx.lineWidth = 2.4;
        ctx.stroke();

        ctx.beginPath();
        ctx.moveTo(0, tipY - 6 * dir);
        ctx.lineTo(-4.2, tipY);
        ctx.lineTo(4.2, tipY);
        ctx.closePath();
        ctx.fillStyle = vecCol;
        ctx.fill();
      }
      ctx.restore();

      // Outboard Callout Badge (placed laterally OUTSIDE chassis so North/South arrows NEVER collide!)
      const badgeW = compact ? 74 : 90;
      const badgeH = compact ? 30 : 34;
      const gapX = pad + (compact ? 10 : 16);
      let bx = pod.side < 0 ? pod.mx - gapX - badgeW : pod.mx + gapX;
      bx = Math.max(6, Math.min(w - badgeW - 6, bx));
      const by = Math.max(
        10,
        Math.min(h - badgeH - 10, pod.my - badgeH * 0.5),
      );

      // Leader line from pod ring to callout box
      const anchorX = pod.side < 0 ? bx + badgeW : bx;
      ctx.strokeStyle = "rgba(100, 116, 139, 0.45)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(pod.mx + pod.side * (ringR + 2), pod.my);
      ctx.lineTo(anchorX, by + badgeH * 0.5);
      ctx.stroke();

      // Backing plate
      ctx.fillStyle = "rgba(15, 19, 26, 0.92)";
      ctx.strokeStyle = "#263142";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(bx, by, badgeW, badgeH, 3);
      ctx.fill();
      ctx.stroke();

      // Callout text
      const tx = bx + 6;
      ctx.textAlign = "left";
      ctx.textBaseline = "top";
      ctx.font = compact
        ? '700 9.5px "JetBrains Mono", monospace'
        : '700 10.5px "JetBrains Mono", monospace';
      ctx.fillStyle = "#e6edf3";
      ctx.fillText(`${pod.id} ${fmtSigned(ang * RAD_TO_DEG, 1)}°`, tx, by + 4);

      ctx.font = compact
        ? '600 9px "JetBrains Mono", monospace'
        : '600 10px "JetBrains Mono", monospace';
      ctx.fillStyle =
        Math.abs(spd) > 0.05 ? (spd >= 0 ? "#38bdf8" : "#fda4af") : "#6e7b8b";
      ctx.fillText(`${fmtSigned(spd, 2)} m/s`, tx, by + (compact ? 16 : 18));
    }

    // 5. Bottom-left REP-103 triad & bottom-right metric scale bar (View 2 full schematic)
    if (!compact) {
      // REP-103 Frame Triad
      const ox = 28;
      const oy = h - 24;
      const len = 24;
      ctx.strokeStyle = "#10b981";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ox, oy - len);
      ctx.stroke();
      ctx.strokeStyle = "#38bdf8";
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ox - len, oy);
      ctx.stroke();

      ctx.font = '700 9.5px "JetBrains Mono", monospace';
      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillStyle = "#10b981";
      ctx.fillText("+X", ox + 4, oy - len + 2);
      ctx.fillStyle = "#38bdf8";
      ctx.textAlign = "center";
      ctx.fillText("+Y", ox - len + 2, oy - 9);

      // Metric Scale Bar (0.20 m)
      const barPx = 0.2 * ppm;
      const sx2 = w - 16;
      const sx1 = sx2 - barPx;
      const sy = h - 18;
      ctx.strokeStyle = "#8b949e";
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(sx1, sy - 4);
      ctx.lineTo(sx1, sy);
      ctx.lineTo(sx2, sy);
      ctx.lineTo(sx2, sy - 4);
      ctx.stroke();
      ctx.fillStyle = "#8b949e";
      ctx.textAlign = "center";
      ctx.textBaseline = "bottom";
      ctx.fillText("0.20 m", (sx1 + sx2) * 0.5, sy - 5);
    }
  }
}
