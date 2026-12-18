// ============================================================================
// Module: js/telemetry_chart.js
// Purpose: Engineering-grade high-DPI HTML5 Canvas time-series oscilloscope
//          with Y-axis scale ticks (hi/mid/lo), X-axis time gridlines, live
//          readout badge, bipolar shading, and hover crosshair inspection.
// ============================================================================

import { fmtSigned, prepareCanvas } from "./api.js";

export class TelemetryChart {
  constructor(canvasId, opts) {
    this.canvas = document.getElementById(canvasId);
    this.title = opts.title;
    this.unit = opts.unit || "";
    this.priLabel = opts.priLabel || "";
    this.priColor = opts.priColor || "#38bdf8";
    this.secLabel = opts.secLabel || "";
    this.secColor = opts.secColor || "#8b949e";
    this.secDashed = Boolean(opts.secDashed);
    this.bipolar = Boolean(opts.bipolar);
    this.fixedRange = Boolean(opts.fixedRange);
    this.compact = Boolean(opts.compact);
    this.yMin = opts.yMin ?? -1;
    this.yMax = opts.yMax ?? 1;
    this.minHalfSpan = opts.minHalfSpan ?? 0.2;
    this.yDec = opts.yDec ?? 1;
    this.valDec = opts.valDec ?? 2;
    this.maxSamples = 600;
    this.samples = [];
    this.hovering = false;
    this.hoverX = 0;

    if (this.canvas) {
      this.canvas.addEventListener("mousemove", (e) => {
        const r = this.canvas.getBoundingClientRect();
        this.hoverX = e.clientX - r.left;
        this.hovering = true;
        this.draw();
      });
      this.canvas.addEventListener("mouseleave", () => {
        this.hovering = false;
        this.draw();
      });
    }
  }

  clear() {
    this.samples.length = 0;
    this.draw();
  }

  pushSample(t, primary, secondary = 0) {
    if (
      this.samples.length > 0 &&
      t + 0.05 < this.samples[this.samples.length - 1].t
    ) {
      this.samples.length = 0;
    }
    this.samples.push({ t, pri: primary, sec: secondary });
    if (this.samples.length > this.maxSamples) {
      this.samples.shift();
    }
    this.draw();
  }

  draw() {
    if (!this.canvas || this.canvas.offsetParent === null) return;
    const prep = prepareCanvas(this.canvas);
    if (!prep) return;
    const { ctx, w, h } = prep;
    ctx.clearRect(0, 0, w, h);

    // Matte oscilloscope panel well + crisp 1px border
    ctx.fillStyle = "#0a0e14";
    ctx.strokeStyle = this.hovering ? "rgba(56, 189, 248, 0.55)" : "#1e2633";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(0.5, 0.5, w - 1, h - 1, 4);
    ctx.fill();
    ctx.stroke();

    const headerH = this.compact ? 20 : 24;
    const bottomPad = this.compact ? 14 : 18;
    const leftPad = this.compact ? 38 : 44;
    const rightPad = 10;

    // Subtle header separator
    ctx.strokeStyle = "rgba(30, 38, 51, 0.9)";
    ctx.beginPath();
    ctx.moveTo(1, headerH);
    ctx.lineTo(w - 1, headerH);
    ctx.stroke();

    const plot = {
      left: leftPad,
      top: headerH + 6,
      width: Math.max(10, w - leftPad - rightPad),
      height: Math.max(10, h - headerH - bottomPad - 8),
    };
    plot.right = plot.left + plot.width;
    plot.bottom = plot.top + plot.height;

    // Resolve hover sample
    let hovered = null;
    if (this.hovering && this.samples.length >= 2) {
      const ratio = Math.min(
        1,
        Math.max(0, (this.hoverX - plot.left) / plot.width),
      );
      const t0 = this.samples[0].t;
      const tTarget =
        t0 +
        ratio * Math.max(0.01, this.samples[this.samples.length - 1].t - t0);
      let bestDt = Infinity;
      for (const s of this.samples) {
        const d = Math.abs(s.t - tTarget);
        if (d < bestDt) {
          bestDt = d;
          hovered = s;
        }
      }
    }

    // Header title
    ctx.font = this.compact
      ? '700 10px "Inter", sans-serif'
      : '700 11px "Inter", sans-serif';
    ctx.fillStyle = "#cbd5e1";
    ctx.textBaseline = "middle";
    ctx.textAlign = "left";
    ctx.fillText(this.title, 8, headerH * 0.5 + 0.5);

    // Header right: hover inspection OR live current value + legend
    ctx.font = this.compact
      ? '600 10px "JetBrains Mono", monospace'
      : '600 10.5px "JetBrains Mono", monospace';
    ctx.textAlign = "right";

    const latest =
      this.samples.length > 0 ? this.samples[this.samples.length - 1] : null;
    if (hovered) {
      const txt =
        this.secLabel && !this.bipolar
          ? `t=${hovered.t.toFixed(2)}s  ${this.priLabel}=${fmtSigned(hovered.pri, this.valDec)}  ${this.secLabel}=${fmtSigned(hovered.sec, this.valDec)}`
          : `t=${hovered.t.toFixed(2)}s  ${this.priLabel}=${fmtSigned(hovered.pri, this.valDec)}${this.unit ? " " + this.unit : ""}`;
      ctx.fillStyle = "#e6edf3";
      ctx.fillText(txt, w - 8, headerH * 0.5 + 0.5);
    } else {
      let rx = w - 8;
      if (latest) {
        const liveStr =
          this.secLabel && !this.bipolar
            ? `${latest.pri.toFixed(this.valDec)} / ${latest.sec.toFixed(this.valDec)}`
            : `${fmtSigned(latest.pri, this.valDec)}${this.unit ? " " + this.unit : ""}`;
        ctx.fillStyle = this.priColor;
        ctx.fillText(liveStr, rx, headerH * 0.5 + 0.5);
        rx -= ctx.measureText(liveStr).width + 10;
      }
      if (!this.compact) {
        if (this.secLabel) {
          const tag = (this.secDashed ? "-- " : "— ") + this.secLabel;
          ctx.fillStyle = this.secColor;
          ctx.fillText(tag, rx, headerH * 0.5 + 0.5);
          rx -= ctx.measureText(tag).width + 9;
        }
        if (this.priLabel) {
          const tag = "— " + this.priLabel;
          ctx.fillStyle = this.priColor;
          ctx.fillText(tag, rx, headerH * 0.5 + 0.5);
        }
      }
    }

    // Compute Y bounds
    let lo = this.yMin;
    let hi = this.yMax;
    if (!this.fixedRange) {
      let peak = this.minHalfSpan;
      for (const s of this.samples) {
        peak = Math.max(peak, Math.abs(s.pri));
        if (this.secLabel && !this.bipolar)
          peak = Math.max(peak, Math.abs(s.sec));
      }
      lo = -peak * 1.15;
      hi = peak * 1.15;
    } else {
      for (const s of this.samples) {
        hi = Math.max(hi, Math.max(s.pri, s.sec) * 1.08);
      }
    }

    const span = Math.max(1e-4, hi - lo);
    const mapY = (v) =>
      plot.bottom - Math.min(1, Math.max(0, (v - lo) / span)) * plot.height;

    const mid = 0.5 * (lo + hi);
    const yTop = mapY(hi);
    const yMid = mapY(mid);
    const yBot = mapY(lo);

    // Horizontal gridlines
    ctx.strokeStyle = "#18202c";
    ctx.lineWidth = 1;
    for (const y of [yTop, yMid, yBot]) {
      ctx.beginPath();
      ctx.moveTo(plot.left, Math.round(y) + 0.5);
      ctx.lineTo(plot.right, Math.round(y) + 0.5);
      ctx.stroke();
    }

    // Vertical time gridlines (4 divisions)
    for (let i = 0; i <= 4; i++) {
      const gx = Math.round(plot.left + (plot.width * i) / 4) + 0.5;
      ctx.beginPath();
      ctx.moveTo(gx, plot.top);
      ctx.lineTo(gx, plot.bottom);
      ctx.stroke();
    }

    // Emphasized zero axis when bipolar/signed
    if (lo < 0 && hi > 0) {
      const y0 = Math.round(mapY(0)) + 0.5;
      ctx.save();
      ctx.strokeStyle = "#334155";
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(plot.left, y0);
      ctx.lineTo(plot.right, y0);
      ctx.stroke();
      ctx.restore();
    }

    // Y-axis tick labels (hi, mid/0, lo)
    ctx.fillStyle = "#6e7b8b";
    ctx.font = '500 9.5px "JetBrains Mono", monospace';
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    ctx.fillText(hi.toFixed(this.yDec), plot.left - 5, yTop);
    if (plot.height > 44) {
      const midVal = lo < 0 && hi > 0 ? 0 : mid;
      ctx.fillText(midVal.toFixed(this.yDec), plot.left - 5, mapY(midVal));
    }
    ctx.fillText(lo.toFixed(this.yDec), plot.left - 5, yBot);

    if (this.samples.length < 2) {
      ctx.fillStyle = "#4c5665";
      ctx.font = '600 10.5px "JetBrains Mono", monospace';
      ctx.textAlign = "center";
      ctx.fillText(
        "AWAITING TELEMETRY STREAM",
        plot.left + plot.width * 0.5,
        plot.top + plot.height * 0.5,
      );
      return;
    }

    const t0 = this.samples[0].t;
    const tEnd = this.samples[this.samples.length - 1].t;
    const tSpan = Math.max(0.5, tEnd - t0);
    const mapX = (t) => plot.left + ((t - t0) / tSpan) * plot.width;

    // X-axis time tick labels
    ctx.fillStyle = "#636e7b";
    ctx.font = '500 9.5px "JetBrains Mono", monospace';
    ctx.textBaseline = "top";
    ctx.textAlign = "left";
    ctx.fillText(`${t0.toFixed(1)}s`, plot.left, plot.bottom + 3);
    if (!this.compact && plot.width > 160) {
      ctx.textAlign = "center";
      ctx.fillText(
        `${(t0 + tSpan * 0.5).toFixed(1)}s`,
        plot.left + plot.width * 0.5,
        plot.bottom + 3,
      );
    }
    ctx.textAlign = "right";
    ctx.fillText(`${tEnd.toFixed(1)}s`, plot.right, plot.bottom + 3);

    // Plot traces
    if (this.bipolar) {
      const y0 = mapY(0);
      for (let i = 1; i < this.samples.length; i++) {
        const s0 = this.samples[i - 1];
        const s1 = this.samples[i];
        const x1 = mapX(s0.t);
        const y1 = mapY(s0.pri);
        const x2 = mapX(s1.t);
        const y2 = mapY(s1.pri);
        const pos = s1.pri >= 0;

        ctx.fillStyle = pos
          ? "rgba(16, 185, 129, 0.16)"
          : "rgba(239, 68, 68, 0.16)";
        ctx.beginPath();
        ctx.moveTo(x1, y0);
        ctx.lineTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.lineTo(x2, y0);
        ctx.closePath();
        ctx.fill();

        ctx.strokeStyle = pos ? this.priColor : this.secColor;
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.stroke();
      }
    } else {
      // Secondary reference curve
      if (this.secLabel) {
        ctx.save();
        ctx.strokeStyle = this.secColor;
        ctx.lineWidth = 1.25;
        if (this.secDashed) ctx.setLineDash([4, 3]);
        ctx.beginPath();
        this.samples.forEach((s, idx) => {
          const x = mapX(s.t);
          const y = mapY(s.sec);
          if (idx === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();
        ctx.restore();
      }

      // Subtle translucent area fill under primary curve
      const baseLineY = lo < 0 && hi > 0 ? mapY(0) : plot.bottom;
      ctx.save();
      ctx.globalAlpha = 0.09;
      ctx.fillStyle = this.priColor;
      ctx.beginPath();
      ctx.moveTo(mapX(this.samples[0].t), baseLineY);
      this.samples.forEach((s) => ctx.lineTo(mapX(s.t), mapY(s.pri)));
      ctx.lineTo(mapX(this.samples[this.samples.length - 1].t), baseLineY);
      ctx.closePath();
      ctx.fill();
      ctx.restore();

      // Primary trace
      ctx.strokeStyle = this.priColor;
      ctx.lineWidth = 1.75;
      ctx.beginPath();
      this.samples.forEach((s, idx) => {
        const x = mapX(s.t);
        const y = mapY(s.pri);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    // Hover crosshair & active marker
    if (hovered) {
      const hx = mapX(hovered.t);
      const hy = mapY(hovered.pri);
      ctx.save();
      ctx.strokeStyle = "rgba(154, 167, 184, 0.55)";
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(hx, plot.top);
      ctx.lineTo(hx, plot.bottom);
      ctx.stroke();
      ctx.restore();

      ctx.fillStyle = this.priColor;
      ctx.strokeStyle = "#0a0e14";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(hx, hy, 3.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    }
  }
}
