// ============================================================================
// Module: js/rviz_viewport.js
// Purpose: Zero-dependency Embedded 3D Web-RViz Viewport Engine (REP-103)
//          - 3D Perspective Orbit / Follow-Chassis / Orthographic Top-Down camera
//          - True 3D depth-sorted shaded parametric URDF 4WIS/4WID robot model
//            (chassis, bumpers+LEDs, Jetson/NUC/RPi compute bay, 3D LiDAR,
//             RGB-D camera, MEMS IMU, 4 articulated turrets & spinning wheels)
//          - All RViz2 marker layers: 1m/5m grid, velocity-colored ref spline,
//            driven trail, LQR predicted horizon, beacons, custom waypoints,
//            wheel velocity vectors, cross-track ey + ref bead, ICR, TF axes
//          - Interactive RViz tools: Orbit/Pan, 2D Pose Estimate (/initialpose),
//            Publish Waypoint (/clicked_point), and Distance/Bearing Measure
// ============================================================================

import {
  RAD_TO_DEG,
  appState,
  postAction,
  prepareCanvas,
  setToast,
} from "./api.js";

// Shared ROS 2 scene state fed by /api/scene and /api/stream
export const rvizScene = {
  sceneRev: -1,
  refPath: [], // [[x, y, r, g, b], ...]
  hasStart: false,
  start: [0, 0],
  hasGoal: false,
  goal: [0, 0],
  customWaypoints: [], // [[x, y], ...]
  trail: [], // [[x, y], ...]
  predPath: [], // [[x, y], ...]
  hasProj: false,
  projX: 0,
  projY: 0,
  impulseDia: 0,
  impulseAlpha: 0,
  bounds: { minX: -2, maxX: 10, minY: -4, maxY: 4, cx: 4, cy: 0, span: 12 },
};

export function recomputeSceneBounds() {
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  const include = (x, y) => {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;
  };
  for (const pt of rvizScene.refPath) include(pt[0], pt[1]);
  for (const wp of rvizScene.customWaypoints) include(wp[0], wp[1]);
  if (!Number.isFinite(minX)) {
    minX = -4;
    maxX = 8;
    minY = -4;
    maxY = 4;
  }
  const cx = 0.5 * (minX + maxX);
  const cy = 0.5 * (minY + maxY);
  const span = Math.max(4.0, maxX - minX, maxY - minY);
  rvizScene.bounds = { minX, maxX, minY, maxY, cx, cy, span };
}

// Color shading utility for 3D directional lighting
function shadeRgb(rgb, factor) {
  const f = Math.max(0.18, Math.min(1.25, factor));
  const r = Math.min(255, Math.round(rgb[0] * f));
  const g = Math.min(255, Math.round(rgb[1] * f));
  const b = Math.min(255, Math.round(rgb[2] * f));
  return `rgb(${r},${g},${b})`;
}

// URDF industrial material palette (mirrors urdf/parts/materials_inertia.xacro)
const MAT = {
  chassisDark: [20, 30, 48],
  chassisFrame: [42, 57, 80],
  anodized: [28, 34, 45],
  aluminum: [152, 168, 188],
  tire: [28, 34, 44],
  spoke: [215, 226, 240],
  cyan: [42, 206, 240],
  emerald: [32, 206, 146],
  amber: [248, 188, 36],
  red: [242, 66, 94],
  pcbGreen: [24, 128, 78],
  imuBlue: [42, 108, 236],
  glass: [12, 20, 34],
  bumper: [34, 44, 62],
};

// Light direction (normalized)
const SUN = (() => {
  const x = 0.42;
  const y = -0.34;
  const z = 0.84;
  const m = Math.hypot(x, y, z);
  return [x / m, y / m, z / m];
})();

export class RvizViewport {
  constructor(canvasId, opts = {}) {
    this.canvas = document.getElementById(canvasId);
    this.embedded = Boolean(opts.embedded);
    this.onCursorMove = opts.onCursorMove || null;
    this.onMeasureChange = opts.onMeasureChange || null;

    // Camera state
    this.camMode = opts.defaultCamMode || (this.embedded ? "follow" : "orbit"); // orbit | follow | top
    this.yaw = opts.yaw ?? -1.18;
    this.pitch = opts.pitch ?? 0.78;
    this.dist = opts.dist ?? (this.embedded ? 6.8 : 14.5);
    this.fx = 0.0;
    this.fy = 0.0;
    this.fz = 0.06;
    this.fovRad = (42 * Math.PI) / 180;
    this.hasAutoFitted = false;

    // Interactive tool: orbit | pose | waypoint | measure
    this.tool = "orbit";
    this.dragState = null; // { mode, sx, sy, yaw0, pitch0, fx0, fy0, gx0, gy0, gx1, gy1 }
    this.measurePts = null; // { x0, y0, x1, y1 }
    this.cursorGround = null;

    // Display layer visibility (RViz Displays tree)
    this.layers = {
      grid: true,
      robot: true,
      refPath: true,
      trail: true,
      predPath: true,
      wheelVectors: true,
      errorIcr: true,
      beacons: true,
      tf: true,
    };

    // Animated wheel spin angles & latest robot state
    this.wheelSpin = [0, 0, 0, 0];
    this.lastRenderMs = performance.now();
    this.actualAngle = [0, 0, 0, 0];
    this.actualSpeed = [0, 0, 0, 0];

    this._bindEvents();
  }

  setLayer(name, visible) {
    if (name in this.layers) {
      this.layers[name] = Boolean(visible);
      this.render();
    }
  }

  setCamMode(mode) {
    this.camMode = mode;
    if (mode === "top") {
      this.pitch = Math.PI * 0.5;
    } else if (this.pitch > 1.48) {
      this.pitch = 0.78;
    }
    this.render();
  }

  setTool(tool) {
    this.tool = tool;
    this.dragState = null;
    if (tool !== "measure") {
      this.measurePts = null;
      if (this.onMeasureChange) this.onMeasureChange(null);
    }
    if (this.canvas) {
      this.canvas.style.cursor =
        tool === "orbit" ? "grab" : tool === "pose" ? "crosshair" : "cell";
    }
    this.render();
  }

  fitTrack() {
    const b = rvizScene.bounds;
    this.fx = b.cx;
    this.fy = b.cy;
    this.dist = Math.max(5.5, Math.min(36, b.span * 1.32));
    if (this.camMode === "follow") {
      this.camMode = "orbit";
    }
    this.render();
  }

  focusRobot() {
    const t = appState.latestTelemetry;
    if (t) {
      this.fx = t.pose_x;
      this.fy = t.pose_y;
    }
    this.dist = this.embedded ? 6.2 : 8.5;
    this.render();
  }

  resetCamera() {
    this.yaw = -1.18;
    this.pitch = this.camMode === "top" ? Math.PI * 0.5 : 0.78;
    if (this.embedded) {
      this.camMode = "follow";
      this.dist = 6.8;
    } else {
      this.camMode = "orbit";
      this.fitTrack();
    }
    this.render();
  }

  zoomBy(factor) {
    this.dist = Math.max(1.8, Math.min(52, this.dist * factor));
    this.render();
  }

  updateModules(actAng, actSpd) {
    for (let i = 0; i < 4; i++) {
      this.actualAngle[i] = actAng[i] || 0;
      this.actualSpeed[i] = actSpd[i] || 0;
    }
  }

  onSceneUpdated() {
    if (!this.hasAutoFitted && rvizScene.refPath.length >= 2) {
      this.hasAutoFitted = true;
      if (!this.embedded) {
        this.fitTrack();
      } else {
        const t = appState.latestTelemetry;
        this.fx = t ? t.pose_x : rvizScene.bounds.cx;
        this.fy = t ? t.pose_y : rvizScene.bounds.cy;
      }
    }
    this.render();
  }

  // ==================== CAMERA PROJECTION & GROUND RAYCAST ====================
  _computeCamera(w, h) {
    const t = appState.latestTelemetry;
    if (this.camMode === "follow" && t) {
      this.fx = t.pose_x;
      this.fy = t.pose_y;
    }

    if (this.camMode === "top") {
      const scale = (0.86 * Math.min(w, h)) / Math.max(2.0, this.dist);
      return {
        ortho: true,
        w,
        h,
        fx: this.fx,
        fy: this.fy,
        scale,
        eye: [this.fx, this.fy, this.dist],
      };
    }

    const cp = Math.cos(this.pitch);
    const sp = Math.sin(this.pitch);
    const cy = Math.cos(this.yaw);
    const sy = Math.sin(this.yaw);
    const eye = [
      this.fx + this.dist * cp * cy,
      this.fy + this.dist * cp * sy,
      this.fz + this.dist * sp,
    ];

    let fxv = this.fx - eye[0];
    let fyv = this.fy - eye[1];
    let fzv = this.fz - eye[2];
    const fm = Math.hypot(fxv, fyv, fzv) || 1;
    const fwd = [fxv / fm, fyv / fm, fzv / fm];

    // right = normalize(cross(fwd, [0, 0, 1])) = [fwd.y, -fwd.x, 0]
    let rx = fwd[1];
    let ry = -fwd[0];
    const rm = Math.hypot(rx, ry) || 1;
    const right = [rx / rm, ry / rm, 0];

    // up = cross(right, fwd)
    const up = [
      right[1] * fwd[2] - right[2] * fwd[1],
      right[2] * fwd[0] - right[0] * fwd[2],
      right[0] * fwd[1] - right[1] * fwd[0],
    ];

    const focal = (0.5 * Math.min(w, h)) / Math.tan(this.fovRad * 0.5);
    return { ortho: false, w, h, eye, fwd, right, up, focal };
  }

  _project(cam, x, y, z) {
    if (cam.ortho) {
      return {
        x: cam.w * 0.5 + (x - cam.fx) * cam.scale,
        y: cam.h * 0.5 - (y - cam.fy) * cam.scale,
        d: 60 - z,
        s: cam.scale,
      };
    }
    const dx = x - cam.eye[0];
    const dy = y - cam.eye[1];
    const dz = z - cam.eye[2];
    const cz = dx * cam.fwd[0] + dy * cam.fwd[1] + dz * cam.fwd[2];
    if (cz < 0.12) return null;
    const cx = dx * cam.right[0] + dy * cam.right[1] + dz * cam.right[2];
    const cy = dx * cam.up[0] + dy * cam.up[1] + dz * cam.up[2];
    const inv = cam.focal / cz;
    return {
      x: cam.w * 0.5 + cx * inv,
      y: cam.h * 0.5 - cy * inv,
      d: cz,
      s: inv,
    };
  }

  _screenToGround(cam, sx, sy) {
    if (cam.ortho) {
      return {
        x: cam.fx + (sx - cam.w * 0.5) / cam.scale,
        y: cam.fy - (sy - cam.h * 0.5) / cam.scale,
      };
    }
    const nx = (sx - cam.w * 0.5) / cam.focal;
    const ny = -(sy - cam.h * 0.5) / cam.focal;
    const dirX = cam.fwd[0] + nx * cam.right[0] + ny * cam.up[0];
    const dirY = cam.fwd[1] + nx * cam.right[1] + ny * cam.up[1];
    const dirZ = cam.fwd[2] + nx * cam.right[2] + ny * cam.up[2];
    if (Math.abs(dirZ) < 1e-4) return null;
    const t = -cam.eye[2] / dirZ;
    if (t <= 0 || t > 300) return null;
    return {
      x: cam.eye[0] + t * dirX,
      y: cam.eye[1] + t * dirY,
    };
  }

  // ==================== INTERACTIVE POINTER & WHEEL EVENTS ====================
  _bindEvents() {
    if (!this.canvas) return;

    this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());

    this.canvas.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        const factor = e.deltaY > 0 ? 1.12 : 1 / 1.12;
        this.zoomBy(factor);
      },
      { passive: false },
    );

    this.canvas.addEventListener("pointerdown", (e) => {
      const rect = this.canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left;
      const sy = e.clientY - rect.top;
      const cam = this._computeCamera(rect.width, rect.height);
      const gp = this._screenToGround(cam, sx, sy);

      try {
        this.canvas.setPointerCapture(e.pointerId);
      } catch (_) {}

      const isPan =
        e.button === 1 ||
        e.button === 2 ||
        e.shiftKey ||
        this.camMode === "top";

      if (this.tool === "waypoint" && e.button === 0 && !e.shiftKey) {
        if (gp) {
          postAction({ action: "add_waypoint", x: gp.x, y: gp.y });
          setToast(
            `RViz waypoint staged at (${gp.x.toFixed(2)} m, ${gp.y.toFixed(2)} m)`,
            "info",
          );
        }
        return;
      }

      if (this.tool === "pose" && e.button === 0 && !e.shiftKey) {
        if (gp) {
          this.dragState = {
            mode: "pose",
            gx0: gp.x,
            gy0: gp.y,
            gx1: gp.x,
            gy1: gp.y,
          };
          this.render();
        }
        return;
      }

      if (this.tool === "measure" && e.button === 0 && !e.shiftKey) {
        if (gp) {
          this.measurePts = { x0: gp.x, y0: gp.y, x1: gp.x, y1: gp.y };
          this.dragState = { mode: "measure" };
          if (this.onMeasureChange) this.onMeasureChange(this.measurePts);
          this.render();
        }
        return;
      }

      if (isPan) {
        if (this.camMode === "follow") this.camMode = "orbit";
        this.dragState = {
          mode: "pan",
          sx,
          sy,
          fx0: this.fx,
          fy0: this.fy,
          gp0: gp,
        };
      } else {
        this.dragState = {
          mode: "orbit",
          sx,
          sy,
          yaw0: this.yaw,
          pitch0: this.pitch,
        };
        this.canvas.style.cursor = "grabbing";
      }
    });

    this.canvas.addEventListener("pointermove", (e) => {
      const rect = this.canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left;
      const sy = e.clientY - rect.top;
      const cam = this._computeCamera(rect.width, rect.height);
      const gp = this._screenToGround(cam, sx, sy);
      this.cursorGround = gp;
      if (this.onCursorMove && gp) this.onCursorMove(gp);

      if (!this.dragState) return;

      if (this.dragState.mode === "orbit") {
        const dx = sx - this.dragState.sx;
        const dy = sy - this.dragState.sy;
        this.yaw = this.dragState.yaw0 - dx * 0.0075;
        this.pitch = Math.max(
          0.14,
          Math.min(1.52, this.dragState.pitch0 + dy * 0.0065),
        );
        this.render();
      } else if (this.dragState.mode === "pan") {
        const dx = sx - this.dragState.sx;
        const dy = sy - this.dragState.sy;
        const mpp = cam.ortho ? 1 / cam.scale : this.dist / cam.focal;
        if (cam.ortho) {
          this.fx = this.dragState.fx0 - dx * mpp;
          this.fy = this.dragState.fy0 + dy * mpp;
        } else {
          // Pan along camera right & ground-projected forward
          const rx = cam.right[0];
          const ry = cam.right[1];
          const gx = -ry;
          const gy = rx;
          this.fx = this.dragState.fx0 - dx * mpp * rx + dy * mpp * gx;
          this.fy = this.dragState.fy0 - dx * mpp * ry + dy * mpp * gy;
        }
        this.render();
      } else if (this.dragState.mode === "pose" && gp) {
        this.dragState.gx1 = gp.x;
        this.dragState.gy1 = gp.y;
        this.render();
      } else if (this.dragState.mode === "measure" && gp && this.measurePts) {
        this.measurePts.x1 = gp.x;
        this.measurePts.y1 = gp.y;
        if (this.onMeasureChange) this.onMeasureChange(this.measurePts);
        this.render();
      }
    });

    const endDrag = (e) => {
      if (!this.dragState) return;
      if (this.dragState.mode === "pose") {
        const { gx0, gy0, gx1, gy1 } = this.dragState;
        const dx = gx1 - gx0;
        const dy = gy1 - gy0;
        const yawDeg =
          Math.hypot(dx, dy) > 0.05 ? Math.atan2(dy, dx) * RAD_TO_DEG : 0.0;
        postAction({ action: "teleport", x: gx0, y: gy0, yaw_deg: yawDeg });
        setToast(
          `2D Pose Estimate -> (${gx0.toFixed(2)} m, ${gy0.toFixed(2)} m, ${yawDeg.toFixed(1)}°)`,
          "info",
        );
      }
      this.dragState = null;
      this.canvas.style.cursor =
        this.tool === "orbit"
          ? "grab"
          : this.tool === "pose"
            ? "crosshair"
            : "cell";
      try {
        this.canvas.releasePointerCapture(e.pointerId);
      } catch (_) {}
      this.render();
    };
    this.canvas.addEventListener("pointerup", endDrag);
    this.canvas.addEventListener("pointercancel", endDrag);
  }

  // ==================== 3D GEOMETRY PRIMITIVES ====================
  _draw3DPolyLine(ctx, cam, pts, z, strokeStyle, lineWidth, dashed = false) {
    if (!pts || pts.length < 2) return;
    ctx.save();
    ctx.strokeStyle = strokeStyle;
    ctx.lineWidth = lineWidth;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    if (dashed) ctx.setLineDash([5, 4]);
    ctx.beginPath();
    let started = false;
    for (const pt of pts) {
      const p = this._project(cam, pt[0], pt[1], z);
      if (!p) {
        started = false;
        continue;
      }
      if (!started) {
        ctx.moveTo(p.x, p.y);
        started = true;
      } else {
        ctx.lineTo(p.x, p.y);
      }
    }
    ctx.stroke();
    ctx.restore();
  }

  _drawGroundDisc(
    ctx,
    cam,
    cx,
    cy,
    z,
    radius,
    fillStyle,
    strokeStyle,
    lineWidth = 1.4,
  ) {
    const segs = 20;
    ctx.beginPath();
    let ok = true;
    for (let i = 0; i <= segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      const p = this._project(
        cam,
        cx + Math.cos(a) * radius,
        cy + Math.sin(a) * radius,
        z,
      );
      if (!p) {
        ok = false;
        break;
      }
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    if (!ok) return;
    ctx.closePath();
    if (fillStyle) {
      ctx.fillStyle = fillStyle;
      ctx.fill();
    }
    if (strokeStyle) {
      ctx.strokeStyle = strokeStyle;
      ctx.lineWidth = lineWidth;
      ctx.stroke();
    }
  }

  _drawArrow3D(ctx, cam, x0, y0, z0, x1, y1, z1, color, width = 2.4) {
    const p0 = this._project(cam, x0, y0, z0);
    const p1 = this._project(cam, x1, y1, z1);
    if (!p0 || !p1) return;
    const dx = p1.x - p0.x;
    const dy = p1.y - p0.y;
    const len = Math.hypot(dx, dy);
    if (len < 2) return;

    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(p0.x, p0.y);
    ctx.lineTo(p1.x, p1.y);
    ctx.stroke();

    const ux = dx / len;
    const uy = dy / len;
    const head = Math.min(10, Math.max(5, len * 0.28));
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(
      p1.x - ux * head - uy * head * 0.45,
      p1.y - uy * head + ux * head * 0.45,
    );
    ctx.lineTo(
      p1.x - ux * head + uy * head * 0.45,
      p1.y - uy * head - ux * head * 0.45,
    );
    ctx.closePath();
    ctx.fill();
  }

  _drawTfAxes(ctx, cam, ox, oy, oz, yaw, scale = 0.42, label = "") {
    const c = Math.cos(yaw);
    const s = Math.sin(yaw);
    this._drawArrow3D(
      ctx,
      cam,
      ox,
      oy,
      oz,
      ox + c * scale,
      oy + s * scale,
      oz,
      "#ef4444",
      1.8,
    );
    this._drawArrow3D(
      ctx,
      cam,
      ox,
      oy,
      oz,
      ox - s * scale,
      oy + c * scale,
      oz,
      "#10b981",
      1.8,
    );
    this._drawArrow3D(
      ctx,
      cam,
      ox,
      oy,
      oz,
      ox,
      oy,
      oz + scale * 0.85,
      "#38bdf8",
      1.8,
    );
    if (label) {
      const p = this._project(cam, ox, oy, oz - 0.02);
      if (p) {
        ctx.font = '600 9.5px "JetBrains Mono", monospace';
        ctx.fillStyle = "#8b949e";
        ctx.textAlign = "left";
        ctx.fillText(label, p.x + 5, p.y + 10);
      }
    }
  }

  // ==================== 3D SHADED PARAMETRIC URDF ROBOT MODEL ====================
  _draw3DRobot(ctx, cam, poseX, poseY, poseYaw, aLong, paused, finished) {
    const pm = appState.latestParams;
    const L = pm.wheelbase || 0.6;
    const W = pm.trackwidth || 0.6;
    const R = pm.wheel_radius || 0.08;
    const wWidth = 0.055;
    const halfL = L * 0.5;
    const halfW = W * 0.5;
    const steerZ = R + 0.085;
    const frameZ = steerZ + 0.055;
    const deckZ = frameZ + 0.022;

    const cR = Math.cos(poseYaw);
    const sR = Math.sin(poseYaw);
    const toWorld = (bx, by, bz) => [
      poseX + bx * cR - by * sR,
      poseY + bx * sR + by * cR,
      bz,
    ];

    // Subtle ground drop shadow beneath chassis
    const shadowHalfL = halfL + 0.11;
    const shadowHalfW = halfW + 0.11;
    const shadowCorners = [
      toWorld(+shadowHalfL, +shadowHalfW, 0.002),
      toWorld(+shadowHalfL, -shadowHalfW, 0.002),
      toWorld(-shadowHalfL, -shadowHalfW, 0.002),
      toWorld(-shadowHalfL, +shadowHalfW, 0.002),
    ].map((pt) => this._project(cam, pt[0], pt[1], pt[2]));
    if (shadowCorners.every(Boolean)) {
      ctx.fillStyle = "rgba(0, 0, 0, 0.42)";
      ctx.beginPath();
      ctx.moveTo(shadowCorners[0].x, shadowCorners[0].y);
      for (let i = 1; i < 4; i++)
        ctx.lineTo(shadowCorners[i].x, shadowCorners[i].y);
      ctx.closePath();
      ctx.fill();
    }

    const faces = [];

    const pushFace = (worldPts, baseRgb, strokeRgba = "rgba(9,12,16,0.45)") => {
      const proj = [];
      let depthSum = 0;
      for (const wp of worldPts) {
        const p = this._project(cam, wp[0], wp[1], wp[2]);
        if (!p) return;
        proj.push(p);
        depthSum += p.d;
      }
      // Compute world normal for flat Lambert lighting
      const ax = worldPts[1][0] - worldPts[0][0];
      const ay = worldPts[1][1] - worldPts[0][1];
      const az = worldPts[1][2] - worldPts[0][2];
      const bx = worldPts[2][0] - worldPts[0][0];
      const by = worldPts[2][1] - worldPts[0][1];
      const bz = worldPts[2][2] - worldPts[0][2];
      let nx = ay * bz - az * by;
      let ny = az * bx - ax * bz;
      let nz = ax * by - ay * bx;
      const nm = Math.hypot(nx, ny, nz) || 1;
      nx /= nm;
      ny /= nm;
      nz /= nm;

      // Backface culling (in screen space via signed area)
      const area2 =
        (proj[1].x - proj[0].x) * (proj[2].y - proj[0].y) -
        (proj[1].y - proj[0].y) * (proj[2].x - proj[0].x);
      if (area2 > 0) {
        // Flip normal check if wound opposite; keep double-sided safety for thin slabs
        nx = -nx;
        ny = -ny;
        nz = -nz;
      }

      const ndl = Math.abs(nx * SUN[0] + ny * SUN[1] + nz * SUN[2]);
      const lit = 0.46 + 0.62 * ndl;
      faces.push({
        depth: depthSum / proj.length,
        proj,
        fill: shadeRgb(baseRgb, lit),
        stroke: strokeRgba,
      });
    };

    const addBoxBody = (
      cx,
      cy,
      cz,
      sx,
      sy,
      sz,
      rgb,
      localYaw = 0,
      parentOffset = null,
    ) => {
      const hx = sx * 0.5;
      const hy = sy * 0.5;
      const hz = sz * 0.5;
      const cl = Math.cos(localYaw);
      const sl = Math.sin(localYaw);
      const vLocal = [
        [-hx, -hy, -hz],
        [+hx, -hy, -hz],
        [+hx, +hy, -hz],
        [-hx, +hy, -hz],
        [-hx, -hy, +hz],
        [+hx, -hy, +hz],
        [+hx, +hy, +hz],
        [-hx, +hy, +hz],
      ];
      const vWorld = vLocal.map(([vx, vy, vz]) => {
        let bx = cx + vx * cl - vy * sl;
        let by = cy + vx * sl + vy * cl;
        let bz = cz + vz;
        if (parentOffset) {
          bx += parentOffset[0];
          by += parentOffset[1];
          bz += parentOffset[2];
        }
        return toWorld(bx, by, bz);
      });
      // 6 faces (skip bottom face when close to ground for speed)
      const quads = [
        [4, 5, 6, 7], // top
        [0, 1, 5, 4], // -Y
        [2, 3, 7, 6], // +Y
        [1, 2, 6, 5], // +X
        [3, 0, 4, 7], // -X
      ];
      for (const q of quads) {
        pushFace([vWorld[q[0]], vWorld[q[1]], vWorld[q[2]], vWorld[q[3]]], rgb);
      }
    };

    const addCylZBody = (cx, cy, cz, rad, h, rgb, segs = 10) => {
      const hz = h * 0.5;
      const topPts = [];
      const botPts = [];
      for (let i = 0; i < segs; i++) {
        const a = (i / segs) * Math.PI * 2;
        const px = cx + Math.cos(a) * rad;
        const py = cy + Math.sin(a) * rad;
        topPts.push(toWorld(px, py, cz + hz));
        botPts.push(toWorld(px, py, cz - hz));
      }
      pushFace(topPts, rgb);
      for (let i = 0; i < segs; i++) {
        const j = (i + 1) % segs;
        pushFace([botPts[i], botPts[j], topPts[j], topPts[i]], rgb);
      }
    };

    // Wheel cylinder aligned along pod Y axis (rolls around local Y)
    const addWheelPod = (lx, ly, steerAng, spinAng) => {
      // Steering turret collar & aluminum fork
      addCylZBody(lx, ly, steerZ, 0.046, 0.044, MAT.anodized, 8);
      addBoxBody(0, 0, R + 0.045, 0.068, 0.088, 0.022, MAT.aluminum, steerAng, [
        lx,
        ly,
        0,
      ]);

      // 8-sided 3D tire cylinder rotated by steerAng + spinAng
      const segs = 8;
      const cS = Math.cos(steerAng);
      const sS = Math.sin(steerAng);
      const hy = wWidth * 0.5;
      const ringL = [];
      const ringR = [];
      for (let i = 0; i < segs; i++) {
        const a = spinAng + (i / segs) * Math.PI * 2;
        const vx = Math.cos(a) * R;
        const vz = R + Math.sin(a) * R;
        const wxL = lx + vx * cS - hy * sS;
        const wyL = ly + vx * sS + hy * cS;
        const wxR = lx + vx * cS + hy * sS;
        const wyR = ly + vx * sS - hy * cS;
        ringL.push(toWorld(wxL, wyL, vz));
        ringR.push(toWorld(wxR, wyR, vz));
      }
      // Side faces + tread facets
      pushFace(ringL, MAT.tire);
      pushFace(ringR, MAT.tire);
      for (let i = 0; i < segs; i++) {
        const j = (i + 1) % segs;
        const treadCol = i % 2 === 0 ? MAT.tire : [38, 46, 60];
        pushFace([ringL[i], ringL[j], ringR[j], ringR[i]], treadCol);
      }
      // Silver rotating hub spoke bar on both sides of wheel
      const spLen = R * 0.65;
      addBoxBody(
        0,
        +hy + 0.004,
        R,
        spLen * 2,
        0.008,
        0.014,
        MAT.spoke,
        steerAng,
        [lx, ly, 0],
      );
      addBoxBody(
        0,
        -hy - 0.004,
        R,
        spLen * 2,
        0.008,
        0.014,
        MAT.spoke,
        steerAng,
        [lx, ly, 0],
      );
    };

    // 1. Four Corner Articulated Swerve Pods
    const mounts = [
      [+halfL, +halfW],
      [+halfL, -halfW],
      [-halfL, +halfW],
      [-halfL, -halfW],
    ];
    for (let i = 0; i < 4; i++) {
      addWheelPod(
        mounts[i][0],
        mounts[i][1],
        this.actualAngle[i],
        this.wheelSpin[i],
      );
    }

    // 2. Main Chassis Lower Frame & Anodized Top Deck
    addBoxBody(
      0,
      0,
      frameZ - 0.018,
      L * 0.92,
      W * 0.92,
      0.044,
      MAT.chassisDark,
    );
    addBoxBody(
      0,
      0,
      frameZ + 0.006,
      L + 0.14,
      W + 0.14,
      0.024,
      MAT.chassisFrame,
    );
    addBoxBody(0, 0, deckZ, L + 0.08, W + 0.08, 0.016, MAT.anodized);

    // Front directional heading chevron strip on deck (+X)
    addBoxBody(
      +halfL - 0.02,
      0,
      deckZ + 0.011,
      0.055,
      W * 0.42,
      0.008,
      MAT.cyan,
    );

    // 3. Optional Perimeter Bumpers & DRL / Brake LEDs
    if (pm.urdf_bumpers !== false) {
      const bX = halfL + 0.095;
      const bY = halfW + 0.095;
      addBoxBody(+bX, 0, frameZ, 0.028, W + 0.12, 0.036, MAT.bumper);
      addBoxBody(-bX, 0, frameZ, 0.028, W + 0.12, 0.036, MAT.bumper);
      addBoxBody(0, +bY, frameZ, L + 0.06, 0.024, 0.032, MAT.bumper);
      addBoxBody(0, -bY, frameZ, L + 0.06, 0.024, 0.032, MAT.bumper);
      // Front Cyan DRL
      addBoxBody(
        +bX + 0.016,
        0,
        frameZ + 0.004,
        0.01,
        W * 0.65,
        0.016,
        MAT.cyan,
      );
      // Rear dynamic accel/brake LED bar
      const tailRgb =
        !paused && !finished && aLong > 0.18
          ? MAT.emerald
          : !paused && !finished && aLong < -0.18
            ? MAT.red
            : [110, 32, 46];
      addBoxBody(
        -bX - 0.016,
        0,
        frameZ + 0.004,
        0.014,
        W * 0.68,
        0.02,
        tailRgb,
      );
    }

    // 4. Compute Payload Bay (Jetson / NUC / RPi / Generic)
    const comp = pm.urdf_compute || "jetson";
    const compZ = deckZ + 0.034;
    if (comp === "jetson") {
      addBoxBody(-0.04, 0, compZ, 0.17, 0.17, 0.052, MAT.anodized);
      addBoxBody(-0.04, 0, compZ + 0.028, 0.15, 0.15, 0.008, MAT.emerald);
    } else if (comp === "nuc") {
      addBoxBody(-0.04, 0, compZ, 0.14, 0.14, 0.048, MAT.chassisFrame);
      addBoxBody(+0.032, 0, compZ, 0.008, 0.06, 0.012, MAT.cyan);
    } else if (comp === "rpi") {
      addBoxBody(-0.04, 0, compZ - 0.008, 0.12, 0.09, 0.022, MAT.pcbGreen);
      addBoxBody(-0.04, 0, compZ + 0.008, 0.05, 0.05, 0.014, MAT.aluminum);
    } else {
      addBoxBody(-0.04, 0, compZ, 0.18, 0.16, 0.05, MAT.aluminum);
    }

    // 5. Optional 3D LiDAR Cage & Turret
    if (pm.urdf_lidar !== false) {
      const mastZ = deckZ + 0.095;
      addCylZBody(+0.05, 0, deckZ + 0.045, 0.038, 0.075, MAT.aluminum, 8);
      addCylZBody(+0.05, 0, mastZ, 0.058, 0.042, MAT.glass, 10);
      addCylZBody(+0.05, 0, mastZ + 0.026, 0.058, 0.014, MAT.chassisFrame, 10);
    }

    // 6. Optional Stereo RGB-D Camera Bar
    if (pm.urdf_camera !== false) {
      addBoxBody(
        +halfL + 0.02,
        0,
        deckZ + 0.032,
        0.032,
        0.13,
        0.032,
        MAT.aluminum,
      );
      addBoxBody(
        +halfL + 0.038,
        0,
        deckZ + 0.032,
        0.008,
        0.1,
        0.018,
        MAT.glass,
      );
    }

    // 7. Optional MEMS IMU Module
    if (pm.urdf_imu !== false) {
      addBoxBody(+0.13, +0.08, deckZ + 0.014, 0.042, 0.042, 0.016, MAT.imuBlue);
    }

    // Painter's algorithm sort: back-to-front (largest depth drawn first)
    faces.sort((a, b) => b.depth - a.depth);
    for (const f of faces) {
      ctx.fillStyle = f.fill;
      ctx.beginPath();
      ctx.moveTo(f.proj[0].x, f.proj[0].y);
      for (let i = 1; i < f.proj.length; i++)
        ctx.lineTo(f.proj[i].x, f.proj[i].y);
      ctx.closePath();
      ctx.fill();
      if (f.stroke) {
        ctx.strokeStyle = f.stroke;
        ctx.lineWidth = 0.7;
        ctx.stroke();
      }
    }
  }

  // ==================== MAIN FRAME RENDER ====================
  render() {
    if (!this.canvas || this.canvas.offsetParent === null) return;
    const prep = prepareCanvas(this.canvas);
    if (!prep) return;
    const { ctx, w, h } = prep;

    // Integrate wheel spin smoothly
    const now = performance.now();
    const dt = Math.min(0.1, Math.max(0.0, (now - this.lastRenderMs) * 0.001));
    this.lastRenderMs = now;
    const wheelR = appState.latestParams.wheel_radius || 0.08;
    const t = appState.latestTelemetry;
    if (t && !t.paused) {
      for (let i = 0; i < 4; i++) {
        this.wheelSpin[i] =
          (this.wheelSpin[i] + (this.actualSpeed[i] / wheelR) * dt) %
          (Math.PI * 2);
      }
    }

    // 1. Matte dark engineering background
    ctx.fillStyle = "#080b10";
    ctx.fillRect(0, 0, w, h);

    const cam = this._computeCamera(w, h);

    // 2. Layer: World Metric Grid (1m minor, 5m major, dynamic span around focal point)
    if (this.layers.grid) {
      const halfSpan = Math.min(35, Math.max(12, Math.ceil(this.dist * 1.45)));
      const gx0 = Math.floor(this.fx) - halfSpan;
      const gx1 = Math.floor(this.fx) + halfSpan;
      const gy0 = Math.floor(this.fy) - halfSpan;
      const gy1 = Math.floor(this.fy) + halfSpan;

      for (let gx = gx0; gx <= gx1; gx++) {
        const major = gx % 5 === 0;
        const isAxis = gx === 0;
        ctx.strokeStyle = isAxis
          ? "rgba(16, 185, 129, 0.30)"
          : major
            ? "rgba(48, 64, 92, 0.55)"
            : "rgba(30, 40, 56, 0.42)";
        ctx.lineWidth = isAxis ? 1.4 : major ? 1.0 : 0.75;
        const p0 = this._project(cam, gx, gy0, 0);
        const p1 = this._project(cam, gx, gy1, 0);
        if (p0 && p1) {
          ctx.beginPath();
          ctx.moveTo(p0.x, p0.y);
          ctx.lineTo(p1.x, p1.y);
          ctx.stroke();
        }
      }
      for (let gy = gy0; gy <= gy1; gy++) {
        const major = gy % 5 === 0;
        const isAxis = gy === 0;
        ctx.strokeStyle = isAxis
          ? "rgba(239, 68, 68, 0.30)"
          : major
            ? "rgba(48, 64, 92, 0.55)"
            : "rgba(30, 40, 56, 0.42)";
        ctx.lineWidth = isAxis ? 1.4 : major ? 1.0 : 0.75;
        const p0 = this._project(cam, gx0, gy, 0);
        const p1 = this._project(cam, gx1, gy, 0);
        if (p0 && p1) {
          ctx.beginPath();
          ctx.moveTo(p0.x, p0.y);
          ctx.lineTo(p1.x, p1.y);
          ctx.stroke();
        }
      }
    }

    // 3. Layer: World odom TF frame
    if (this.layers.tf) {
      this._drawTfAxes(ctx, cam, 0, 0, 0.01, 0, 0.55, "odom");
    }

    // 4. Layer: Velocity-colored Reference Path Ribbon
    if (this.layers.refPath && rvizScene.refPath.length >= 2) {
      const rp = rvizScene.refPath;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      const lw = this.embedded ? 3.2 : 4.2;
      for (let i = 1; i < rp.length; i++) {
        const a = rp[i - 1];
        const b = rp[i];
        const p0 = this._project(cam, a[0], a[1], 0.015);
        const p1 = this._project(cam, b[0], b[1], 0.015);
        if (!p0 || !p1) continue;
        const r = Math.round((a[2] ?? 0.22) * 255);
        const g = Math.round((a[3] ?? 0.74) * 255);
        const bl = Math.round((a[4] ?? 0.97) * 255);
        ctx.strokeStyle = `rgba(${r},${g},${bl},0.92)`;
        ctx.lineWidth = lw;
        ctx.beginPath();
        ctx.moveTo(p0.x, p0.y);
        ctx.lineTo(p1.x, p1.y);
        ctx.stroke();
      }
    }

    // 5. Layer: Start/Goal Beacons & Custom Staged Waypoints
    if (this.layers.beacons) {
      if (rvizScene.hasStart) {
        this._drawGroundDisc(
          ctx,
          cam,
          rvizScene.start[0],
          rvizScene.start[1],
          0.01,
          0.2,
          "rgba(16, 185, 129, 0.35)",
          "#10b981",
          1.6,
        );
        const ps = this._project(
          cam,
          rvizScene.start[0],
          rvizScene.start[1],
          0.16,
        );
        if (ps && !this.embedded) {
          ctx.font = '700 9.5px "JetBrains Mono", monospace';
          ctx.fillStyle = "#10b981";
          ctx.textAlign = "center";
          ctx.fillText("START", ps.x, ps.y);
        }
      }
      if (rvizScene.hasGoal) {
        const gx = rvizScene.goal[0];
        const gy = rvizScene.goal[1];
        this._drawGroundDisc(
          ctx,
          cam,
          gx,
          gy,
          0.012,
          0.24,
          "rgba(56, 189, 248, 0.28)",
          "#38bdf8",
          1.8,
        );
        const gb = this._project(cam, gx, gy, 0.015);
        const gt = this._project(cam, gx, gy, 0.48);
        if (gb && gt) {
          ctx.strokeStyle = "#38bdf8";
          ctx.lineWidth = 2.2;
          ctx.beginPath();
          ctx.moveTo(gb.x, gb.y);
          ctx.lineTo(gt.x, gt.y);
          ctx.stroke();
          ctx.beginPath();
          ctx.arc(gt.x, gt.y, 4, 0, Math.PI * 2);
          ctx.fillStyle = "#38bdf8";
          ctx.fill();
          if (!this.embedded) {
            ctx.font = '700 9.5px "JetBrains Mono", monospace';
            ctx.fillStyle = "#38bdf8";
            ctx.textAlign = "center";
            ctx.fillText("GOAL", gt.x, gt.y - 8);
          }
        }
      }
      // Custom staged waypoints
      if (rvizScene.customWaypoints.length > 0) {
        this._draw3DPolyLine(
          ctx,
          cam,
          rvizScene.customWaypoints,
          0.06,
          "rgba(245, 158, 11, 0.78)",
          2.0,
          true,
        );
        rvizScene.customWaypoints.forEach((wp, idx) => {
          const p = this._project(cam, wp[0], wp[1], 0.08);
          if (!p) return;
          ctx.beginPath();
          ctx.arc(p.x, p.y, 5, 0, Math.PI * 2);
          ctx.fillStyle = "#f59e0b";
          ctx.fill();
          ctx.strokeStyle = "#090c10";
          ctx.lineWidth = 1.2;
          ctx.stroke();
          ctx.font = '700 9px "JetBrains Mono", monospace';
          ctx.fillStyle = "#fde68a";
          ctx.textAlign = "center";
          ctx.fillText(`W${idx + 1}`, p.x, p.y - 8);
        });
      }
    }

    // 6. Layer: Driven Trajectory Trail (Cyan)
    if (this.layers.trail && rvizScene.trail.length >= 2) {
      this._draw3DPolyLine(
        ctx,
        cam,
        rvizScene.trail,
        0.025,
        "rgba(56, 189, 248, 0.88)",
        2.3,
      );
    }

    // 7. Layer: LQR Predicted Horizon Path (Violet)
    if (this.layers.predPath && rvizScene.predPath.length >= 2) {
      this._draw3DPolyLine(
        ctx,
        cam,
        rvizScene.predPath,
        0.045,
        "rgba(192, 132, 252, 0.95)",
        2.8,
      );
      const last = rvizScene.predPath[rvizScene.predPath.length - 1];
      const pl = this._project(cam, last[0], last[1], 0.045);
      if (pl) {
        ctx.beginPath();
        ctx.arc(pl.x, pl.y, 3.5, 0, Math.PI * 2);
        ctx.fillStyle = "#d8b4fe";
        ctx.fill();
      }
    }

    // 8. Robot Pose & Dynamic Overlays
    const poseX = t ? t.pose_x : 0;
    const poseY = t ? t.pose_y : 0;
    const poseYaw = t ? (t.pose_theta_deg * Math.PI) / 180 : 0;

    // Layer: Disturbance shockwave, Cross-Track ey normal & ICR
    if (this.layers.errorIcr && t) {
      if (rvizScene.impulseAlpha > 0.02 && rvizScene.impulseDia > 0.1) {
        this._drawGroundDisc(
          ctx,
          cam,
          poseX,
          poseY,
          0.03,
          rvizScene.impulseDia * 0.5,
          `rgba(249, 115, 22, ${(rvizScene.impulseAlpha * 0.25).toFixed(2)})`,
          `rgba(249, 115, 22, ${rvizScene.impulseAlpha.toFixed(2)})`,
          2.2,
        );
      }
      if (rvizScene.hasProj) {
        this._draw3DPolyLine(
          ctx,
          cam,
          [
            [rvizScene.projX, rvizScene.projY],
            [poseX, poseY],
          ],
          0.035,
          "rgba(251, 113, 133, 0.92)",
          2.2,
        );
        const pr = this._project(cam, rvizScene.projX, rvizScene.projY, 0.04);
        if (pr) {
          ctx.beginPath();
          ctx.arc(pr.x, pr.y, 4.5, 0, Math.PI * 2);
          ctx.fillStyle = "#38bdf8";
          ctx.fill();
        }
      }
      // ICR pin & ray
      if (Math.abs(t.omega) > 0.22 && !t.paused && !t.finished) {
        const icrBx = -t.body_vy / t.omega;
        const icrBy = +t.body_vx / t.omega;
        if (Math.hypot(icrBx, icrBy) < 5.0) {
          const c = Math.cos(poseYaw);
          const s = Math.sin(poseYaw);
          const ix = poseX + icrBx * c - icrBy * s;
          const iy = poseY + icrBx * s + icrBy * c;
          this._draw3DPolyLine(
            ctx,
            cam,
            [
              [poseX, poseY],
              [ix, iy],
            ],
            0.02,
            "rgba(167, 139, 250, 0.55)",
            1.4,
            true,
          );
          const ib = this._project(cam, ix, iy, 0.02);
          const it = this._project(cam, ix, iy, 0.24);
          if (ib && it) {
            ctx.strokeStyle = "#a78bfa";
            ctx.lineWidth = 2.4;
            ctx.beginPath();
            ctx.moveTo(ib.x, ib.y);
            ctx.lineTo(it.x, it.y);
            ctx.stroke();
            ctx.beginPath();
            ctx.arc(it.x, it.y, 3.5, 0, Math.PI * 2);
            ctx.fillStyle = "#c4b5fd";
            ctx.fill();
          }
        }
      }
    }

    // 9. Layer: 3D Parametric URDF RobotModel
    if (this.layers.robot) {
      this._draw3DRobot(
        ctx,
        cam,
        poseX,
        poseY,
        poseYaw,
        t ? t.a_long : 0,
        t ? t.paused : true,
        t ? t.finished : false,
      );
    }

    // 10. Layer: Per-Wheel 3D Velocity Vectors
    if (this.layers.wheelVectors) {
      const halfL = (appState.latestParams.wheelbase || 0.6) * 0.5;
      const halfW = (appState.latestParams.trackwidth || 0.6) * 0.5;
      const R = appState.latestParams.wheel_radius || 0.08;
      const mounts = [
        [+halfL, +halfW],
        [+halfL, -halfW],
        [-halfL, +halfW],
        [-halfL, -halfW],
      ];
      const cR = Math.cos(poseYaw);
      const sR = Math.sin(poseYaw);
      for (let i = 0; i < 4; i++) {
        const spd = this.actualSpeed[i];
        if (!appState.xLockedState && Math.abs(spd) < 0.06) continue;
        const ang = this.actualAngle[i];
        const len = appState.xLockedState
          ? 0.24
          : Math.max(-0.9, Math.min(0.9, spd * 0.26));
        const bx0 = mounts[i][0];
        const by0 = mounts[i][1];
        const bx1 = bx0 + len * Math.cos(ang);
        const by1 = by0 + len * Math.sin(ang);
        const wx0 = poseX + bx0 * cR - by0 * sR;
        const wy0 = poseY + bx0 * sR + by0 * cR;
        const wx1 = poseX + bx1 * cR - by1 * sR;
        const wy1 = poseY + bx1 * sR + by1 * cR;
        const col = appState.xLockedState
          ? "#f59e0b"
          : spd >= 0
            ? "#10b981"
            : "#fb7185";
        this._drawArrow3D(ctx, cam, wx0, wy0, R, wx1, wy1, R, col, 2.3);
      }
    }

    // 11. Layer: Robot base_link TF axes
    if (this.layers.tf) {
      this._drawTfAxes(ctx, cam, poseX, poseY, 0.02, poseYaw, 0.36, "");
    }

    // 12. Interactive Tool Overlays (2D Pose Estimate arrow & Measure ruler)
    if (this.dragState && this.dragState.mode === "pose") {
      const { gx0, gy0, gx1, gy1 } = this.dragState;
      this._drawGroundDisc(
        ctx,
        cam,
        gx0,
        gy0,
        0.02,
        0.24,
        "rgba(56, 189, 248, 0.25)",
        "#38bdf8",
        1.8,
      );
      this._drawArrow3D(
        ctx,
        cam,
        gx0,
        gy0,
        0.03,
        gx1,
        gy1,
        0.03,
        "#38bdf8",
        3.0,
      );
    }

    if (this.measurePts) {
      const { x0, y0, x1, y1 } = this.measurePts;
      this._draw3DPolyLine(
        ctx,
        cam,
        [
          [x0, y0],
          [x1, y1],
        ],
        0.04,
        "#38bdf8",
        2.2,
        true,
      );
      const pm = this._project(cam, 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.14);
      const dist = Math.hypot(x1 - x0, y1 - y0);
      const deg = Math.atan2(y1 - y0, x1 - x0) * RAD_TO_DEG;
      if (pm) {
        const txt = `${dist.toFixed(2)} m · ${deg.toFixed(1)}°`;
        ctx.font = '700 11px "JetBrains Mono", monospace';
        const tw = ctx.measureText(txt).width + 12;
        ctx.fillStyle = "rgba(9, 12, 16, 0.88)";
        ctx.strokeStyle = "#38bdf8";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.roundRect(pm.x - tw * 0.5, pm.y - 10, tw, 20, 3);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = "#e6edf3";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(txt, pm.x, pm.y);
      }
    }

    // 13. Crisp viewport compass gizmo in bottom-right corner
    const gx = w - 26;
    const gy = h - 26;
    const gr = 14;
    ctx.beginPath();
    ctx.arc(gx, gy, gr, 0, Math.PI * 2);
    ctx.fillStyle = "rgba(15, 19, 26, 0.82)";
    ctx.fill();
    ctx.strokeStyle = "#2c3849";
    ctx.lineWidth = 1;
    ctx.stroke();

    const pO = this._project(cam, this.fx, this.fy, 0);
    const pX = this._project(cam, this.fx + 1, this.fy, 0);
    const pY = this._project(cam, this.fx, this.fy + 1, 0);
    if (pO && pX && pY) {
      const drawGizmoAxis = (pEnd, col, lbl) => {
        const dx = pEnd.x - pO.x;
        const dy = pEnd.y - pO.y;
        const m = Math.hypot(dx, dy) || 1;
        const ex = gx + (dx / m) * (gr - 3);
        const ey = gy + (dy / m) * (gr - 3);
        ctx.strokeStyle = col;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(gx, gy);
        ctx.lineTo(ex, ey);
        ctx.stroke();
        ctx.font = '700 8px "JetBrains Mono", monospace';
        ctx.fillStyle = col;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(lbl, gx + (dx / m) * (gr + 6), gy + (dy / m) * (gr + 6));
      };
      drawGizmoAxis(pX, "#ef4444", "X");
      drawGizmoAxis(pY, "#10b981", "Y");
    }
  }
}
