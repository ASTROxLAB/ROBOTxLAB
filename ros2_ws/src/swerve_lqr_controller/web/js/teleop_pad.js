// ============================================================================
// Module: js/teleop_pad.js
// Purpose: R1-inspired circular 2D omnidirectional virtual joystick, yaw spin
//          rate stepper (CCW / STOP / CW), kinematic stance presets, and
//          keyboard shortcuts (WASD + Q/E for teleop, Space/S/R for mission).
// ============================================================================

import { appState, fmtSigned, postAction, setToast } from "./api.js";

let activeViz = null;
let joyVx = 0.0;
let joyVy = 0.0;
let joyYaw = 0.0;
let yawTarget = 2.0;
let joyDragging = false;
const heldKeys = new Set();

function sendTeleop(vx, vy, omega) {
  postAction({ action: "teleop", vx, vy, omega });
}

function updateJoyReadouts() {
  const vxEl = document.getElementById("joy-vx");
  const vyEl = document.getElementById("joy-vy");
  const spdEl = document.getElementById("joy-spd");
  if (vxEl) vxEl.textContent = fmtSigned(joyVx, 2);
  if (vyEl) vyEl.textContent = fmtSigned(joyVy, 2);
  if (spdEl) spdEl.textContent = Math.hypot(joyVx, joyVy).toFixed(2);
}

function updateYawUI() {
  const lbl = document.getElementById("lbl-yaw-target");
  if (lbl) lbl.textContent = yawTarget.toFixed(1);

  document.querySelectorAll("[data-yaw-preset]").forEach((btn) => {
    const val = parseFloat(btn.dataset.yawPreset);
    btn.classList.toggle("active-yaw-preset", Math.abs(yawTarget - val) < 0.05);
  });

  const disp = document.getElementById("val-yaw-rate-disp");
  if (disp) {
    disp.textContent = `${fmtSigned(joyYaw, 2)} rad/s`;
    disp.style.color =
      Math.abs(joyYaw) > 0.01 ? "var(--nv-green)" : "var(--cyan-primary)";
  }

  const ccw = document.getElementById("btn-spin-ccw");
  const cw = document.getElementById("btn-spin-cw");
  if (ccw) ccw.classList.toggle("active-spin-dir", joyYaw > 0.01);
  if (cw) cw.classList.toggle("active-spin-dir", joyYaw < -0.01);
}

export function setManualModeUI(on) {
  appState.latestParams.manual_override = Boolean(on);
  const manualChk = document.getElementById("chk-manual-override");
  if (manualChk) manualChk.checked = Boolean(on);

  const cardAuto = document.getElementById("card-mode-auto");
  const cardManual = document.getElementById("card-mode-manual");
  if (cardAuto) cardAuto.classList.toggle("active-auto", !on);
  if (cardManual) cardManual.classList.toggle("active-manual", Boolean(on));

  if (!on) {
    joyVx = 0;
    joyVy = 0;
    joyYaw = 0;
    heldKeys.clear();
    const thumb = document.getElementById("joystick-thumb");
    if (thumb) {
      thumb.classList.remove("active");
      thumb.style.transform = "translate(-50%, -50%)";
    }
    updateJoyReadouts();
    updateYawUI();
  }
}

export function setManualOverride(on, notify = true) {
  setManualModeUI(on);
  postAction({
    action: "set_param",
    name: "manual_override",
    type: "bool",
    value: Boolean(on),
    to_ctrl: false,
    to_sim: true,
  });
  if (on && appState.latestTelemetry && appState.latestTelemetry.paused) {
    postAction({ action: "set_paused", paused: false });
  }
  if (notify) {
    setToast(
      on
        ? "Manual Holonomic Teleop ENABLED — drag 2D joystick, use Spin controls, or press WASD + Q/E"
        : "Returned control to Autonomous LQR Path Tracker",
      "sys",
    );
  }
}

function ensureManualEngaged() {
  if (!appState.latestParams.manual_override) {
    setManualOverride(true, false);
  } else if (appState.latestTelemetry && appState.latestTelemetry.paused) {
    postAction({ action: "set_paused", paused: false });
  }
  if (appState.xLockedState) {
    postAction({ action: "x_lock", locked: false });
  }
}

function clearStanceHighlights() {
  ["btn-stance-zero", "btn-stance-xlock", "btn-stance-crab"].forEach((id) => {
    const el = document.getElementById(id);
    if (el) el.classList.remove("active-zero", "active-xlock", "active-crab");
  });
}

export function initTeleopControls(swerveViz) {
  activeViz = swerveViz;

  const manualChk = document.getElementById("chk-manual-override");
  if (manualChk) {
    manualChk.addEventListener("change", () =>
      setManualOverride(manualChk.checked, true),
    );
  }

  // Deck 01 clickable Live Mode cards
  const cardAuto = document.getElementById("card-mode-auto");
  const cardManual = document.getElementById("card-mode-manual");
  if (cardAuto) {
    cardAuto.addEventListener("click", () => {
      if (appState.latestParams.manual_override) setManualOverride(false, true);
    });
  }
  if (cardManual) {
    cardManual.addEventListener("click", () => {
      if (!appState.latestParams.manual_override) setManualOverride(true, true);
    });
  }

  // Kinematic Stance Presets
  const btnZero = document.getElementById("btn-stance-zero");
  const btnXlock = document.getElementById("btn-stance-xlock");
  const btnCrab = document.getElementById("btn-stance-crab");
  const btnStop = document.getElementById("btn-stance-stop");

  if (btnZero) {
    btnZero.addEventListener("click", () => {
      clearStanceHighlights();
      btnZero.classList.add("active-zero");
      ensureManualEngaged();
      joyVx = 0;
      joyVy = 0;
      joyYaw = 0;
      updateJoyReadouts();
      updateYawUI();
      sendTeleop(0.004, 0.0, 0.0);
      setTimeout(() => sendTeleop(0.0, 0.0, 0.0), 180);
      if (activeViz) activeViz.previewBodyTwist(0.05, 0.0, 0.0);
      setToast("Stance preset dispatched: ZERO STEER (0°)", "info");
    });
  }

  if (btnXlock) {
    btnXlock.addEventListener("click", () => {
      clearStanceHighlights();
      const next = !appState.xLockedState;
      if (next) btnXlock.classList.add("active-xlock");
      postAction({ action: "x_lock", locked: next });
      setToast(
        next ? "Engaged 45° X-Lock defense stance" : "Released X-Lock stance",
        "warn",
      );
    });
  }

  if (btnCrab) {
    btnCrab.addEventListener("click", () => {
      clearStanceHighlights();
      btnCrab.classList.add("active-crab");
      ensureManualEngaged();
      joyVx = 0;
      joyVy = 0;
      joyYaw = 0;
      updateJoyReadouts();
      updateYawUI();
      sendTeleop(0.0, 0.004, 0.0);
      setTimeout(() => sendTeleop(0.0, 0.0, 0.0), 180);
      if (activeViz) activeViz.previewBodyTwist(0.0, 0.05, 0.0);
      setToast("Stance preset dispatched: CRAB 90°", "info");
    });
  }

  if (btnStop) {
    btnStop.addEventListener("click", () => {
      clearStanceHighlights();
      joyVx = 0;
      joyVy = 0;
      joyYaw = 0;
      heldKeys.clear();
      const thumb = document.getElementById("joystick-thumb");
      if (thumb) {
        thumb.classList.remove("active");
        thumb.style.transform = "translate(-50%, -50%)";
      }
      updateJoyReadouts();
      updateYawUI();
      if (appState.xLockedState)
        postAction({ action: "x_lock", locked: false });
      sendTeleop(0.0, 0.0, 0.0);
      setToast("Stopped swerve motion (holding current module angles)", "sys");
    });
  }

  // Yaw Spin Stepper & Direction Buttons
  const setYawTarget = (val) => {
    yawTarget = Math.max(0.5, Math.min(5.0, parseFloat(val.toFixed(1))));
    if (Math.abs(joyYaw) > 0.01) {
      joyYaw = Math.sign(joyYaw) * yawTarget;
    }
    updateYawUI();
  };

  const decYaw = document.getElementById("btn-yaw-dec");
  const incYaw = document.getElementById("btn-yaw-inc");
  if (decYaw)
    decYaw.addEventListener("click", () => setYawTarget(yawTarget - 0.5));
  if (incYaw)
    incYaw.addEventListener("click", () => setYawTarget(yawTarget + 0.5));

  document.querySelectorAll("[data-yaw-preset]").forEach((btn) => {
    btn.addEventListener("click", () =>
      setYawTarget(parseFloat(btn.dataset.yawPreset)),
    );
  });

  const spinCcw = document.getElementById("btn-spin-ccw");
  const spinStop = document.getElementById("btn-spin-stop");
  const spinCw = document.getElementById("btn-spin-cw");

  if (spinCcw) {
    spinCcw.addEventListener("click", () => {
      clearStanceHighlights();
      ensureManualEngaged();
      joyYaw = +yawTarget;
      updateYawUI();
      sendTeleop(joyVx, joyVy, joyYaw);
      if (activeViz) activeViz.previewBodyTwist(joyVx, joyVy, joyYaw);
    });
  }
  if (spinCw) {
    spinCw.addEventListener("click", () => {
      clearStanceHighlights();
      ensureManualEngaged();
      joyYaw = -yawTarget;
      updateYawUI();
      sendTeleop(joyVx, joyVy, joyYaw);
      if (activeViz) activeViz.previewBodyTwist(joyVx, joyVy, joyYaw);
    });
  }
  if (spinStop) {
    spinStop.addEventListener("click", () => {
      joyYaw = 0.0;
      updateYawUI();
      sendTeleop(joyVx, joyVy, 0.0);
    });
  }

  // 2D Circular Virtual Joystick Pointer Handler
  const pad = document.getElementById("joystick-pad");
  const thumb = document.getElementById("joystick-thumb");

  const handlePointer = (e) => {
    const rect = pad.getBoundingClientRect();
    const cx = rect.left + rect.width * 0.5;
    const cy = rect.top + rect.height * 0.5;
    const maxR = Math.max(20, rect.width * 0.5 - 15);

    let dx = e.clientX - cx;
    let dy = e.clientY - cy;
    const dist = Math.hypot(dx, dy);
    if (dist > maxR) {
      dx = (dx / dist) * maxR;
      dy = (dy / dist) * maxR;
    }

    thumb.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;

    const vScale = appState.latestParams.v_max || 2.4;
    let nx = -dy / maxR;
    let ny = -dx / maxR;
    if (Math.hypot(nx, ny) < 0.06) {
      nx = 0;
      ny = 0;
    }
    joyVx = nx * vScale;
    joyVy = ny * vScale;
    updateJoyReadouts();
    if (activeViz) activeViz.previewBodyTwist(joyVx, joyVy, joyYaw);
  };

  if (pad && thumb) {
    pad.addEventListener("pointerdown", (e) => {
      clearStanceHighlights();
      ensureManualEngaged();
      joyDragging = true;
      thumb.classList.add("active");
      try {
        pad.setPointerCapture(e.pointerId);
      } catch (_) {}
      handlePointer(e);
    });
    pad.addEventListener("pointermove", (e) => {
      if (joyDragging) handlePointer(e);
    });
    const stopDrag = (e) => {
      if (!joyDragging) return;
      joyDragging = false;
      thumb.classList.remove("active");
      try {
        pad.releasePointerCapture(e.pointerId);
      } catch (_) {}
      thumb.style.transform = "translate(-50%, -50%)";
      joyVx = 0;
      joyVy = 0;
      updateJoyReadouts();
      sendTeleop(0, 0, joyYaw);
    };
    pad.addEventListener("pointerup", stopDrag);
    pad.addEventListener("pointercancel", stopDrag);
  }

  // Keyboard shortcuts (mission shortcuts + WASD/QE teleop)
  window.addEventListener("keydown", (e) => {
    const tag = document.activeElement ? document.activeElement.tagName : "";
    if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;

    const k = e.key.toLowerCase();
    if (k === " ") {
      e.preventDefault();
      document.getElementById("btn-play")?.click();
      return;
    }
    if (!appState.latestParams.manual_override) {
      if (k === "r") {
        e.preventDefault();
        document.getElementById("btn-reset")?.click();
        return;
      }
      if (k === "s") {
        e.preventDefault();
        document.getElementById("btn-stop")?.click();
        return;
      }
      return;
    }
    if (
      [
        "w",
        "a",
        "s",
        "d",
        "q",
        "e",
        "arrowup",
        "arrowdown",
        "arrowleft",
        "arrowright",
      ].includes(k)
    ) {
      e.preventDefault();
      heldKeys.add(k);
    }
  });

  window.addEventListener("keyup", (e) => {
    const k = e.key.toLowerCase();
    if (
      heldKeys.delete(k) &&
      heldKeys.size === 0 &&
      !joyDragging &&
      appState.latestParams.manual_override
    ) {
      sendTeleop(0, 0, joyYaw);
    }
  });

  // 20 Hz continuous Twist publisher while manual override is active
  setInterval(() => {
    if (!appState.latestParams.manual_override) return;
    const vScale = appState.latestParams.v_max || 2.4;
    let vx = joyVx;
    let vy = joyVy;
    let omega = joyYaw;

    if (heldKeys.size > 0) {
      let kx = 0;
      let ky = 0;
      if (heldKeys.has("w") || heldKeys.has("arrowup")) kx += 1;
      if (heldKeys.has("s") || heldKeys.has("arrowdown")) kx -= 1;
      if (heldKeys.has("a") || heldKeys.has("arrowleft")) ky += 1;
      if (heldKeys.has("d") || heldKeys.has("arrowright")) ky -= 1;
      const mag = Math.hypot(kx, ky);
      if (mag > 0) {
        vx = (kx / mag) * vScale;
        vy = (ky / mag) * vScale;
      }
      if (heldKeys.has("q")) omega += yawTarget;
      if (heldKeys.has("e")) omega -= yawTarget;
    }

    if (joyDragging || heldKeys.size > 0 || Math.abs(omega) > 0.02) {
      sendTeleop(vx, vy, omega);
    }
  }, 50);

  updateJoyReadouts();
  updateYawUI();
}
