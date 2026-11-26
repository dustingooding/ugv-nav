"use strict";

// Rolling time-series chart on a canvas. One y-axis per chart; limits are drawn as dashed reference lines.
// All charts share one hover time so the crosshair lines up across the dashboard.
class StripChart {
  constructor(container, spec, hover) {
    this.spec = spec;
    this.hover = hover;
    const root = document.createElement("div");
    root.className = "chart";
    const head = document.createElement("div");
    head.className = "chart-head";
    const title = document.createElement("span");
    title.className = "chart-title";
    title.textContent = `${spec.title} [${spec.unit}]`;
    this.titleElement = title;
    const legend = document.createElement("span");
    legend.className = "legend";
    for (const series of spec.series) {
      const item = document.createElement("span");
      const swatch = document.createElement("i");
      swatch.className = series.dash ? "swatch dots" : "swatch line";
      swatch.style.setProperty("--c", series.color);
      item.append(swatch, series.label);
      legend.append(item);
    }
    if (spec.limits) {
      const item = document.createElement("span");
      const swatch = document.createElement("i");
      swatch.className = "swatch line";
      swatch.style.setProperty("--c", "var(--limit)");
      item.append(swatch, spec.limitLabel || "limit");
      legend.append(item);
    }
    head.append(title, legend);
    this.canvas = document.createElement("canvas");
    root.append(head, this.canvas);
    container.append(root);

    this.canvas.addEventListener("mousemove", (event) => {
      const rect = this.canvas.getBoundingClientRect();
      this.hover.fraction = (event.clientX - rect.left - this.plotLeft) / (rect.width - this.plotLeft - 6);
    });
    this.canvas.addEventListener("mouseleave", () => { this.hover.fraction = null; });
  }

  setTitle(title, unit) {
    this.titleElement.textContent = `${title} [${unit}]`;
  }

  draw(samples, windowSeconds, colors) {
    const canvas = this.canvas;
    const ratio = window.devicePixelRatio || 1;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    if (samples.length < 2) return;

    const tEnd = samples[samples.length - 1].t;
    const tStart = tEnd - windowSeconds;
    const visible = samples.filter((s) => s.t >= tStart);

    const values = [];
    for (const sample of visible) {
      for (const series of this.spec.series) values.push(series.value(sample));
      if (this.spec.limits) values.push(...this.spec.limits(sample));
    }
    let lo = Math.min(...values);
    let hi = Math.max(...values);
    if (this.spec.includeZero) { lo = Math.min(lo, 0); hi = Math.max(hi, 0); }
    const minSpan = this.spec.minSpan || 1e-3;
    if (hi - lo < minSpan) { const mid = (hi + lo) / 2; lo = mid - minSpan / 2; hi = mid + minSpan / 2; }
    const pad = (hi - lo) * 0.08;
    lo -= pad; hi += pad;

    this.plotLeft = 40;
    const plot = { left: this.plotLeft, right: width - 6, top: 6, bottom: height - 16 };
    const x = (t) => plot.left + ((t - tStart) / windowSeconds) * (plot.right - plot.left);
    const y = (v) => plot.bottom - ((v - lo) / (hi - lo)) * (plot.bottom - plot.top);

    ctx.font = "10px system-ui, sans-serif";
    ctx.fillStyle = colors.textSecondary;
    ctx.strokeStyle = colors.grid;
    ctx.lineWidth = 1;
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const tick of niceTicks(lo, hi, 4)) {
      const py = Math.round(y(tick)) + 0.5;
      ctx.beginPath(); ctx.moveTo(plot.left, py); ctx.lineTo(plot.right, py); ctx.stroke();
      ctx.fillText(formatTick(tick), plot.left - 4, py);
    }
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    for (let t = Math.ceil(tStart / 5) * 5; t <= tEnd; t += 5) {
      ctx.fillText(`${t.toFixed(0)}s`, x(t), plot.bottom + 3);
    }

    if (this.spec.limits) {
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = colors.limit;
      ctx.lineWidth = 1.5;
      const limitCount = this.spec.limits(visible[0]).length;
      for (let index = 0; index < limitCount; index++) {
        ctx.beginPath();
        visible.forEach((s, i) => {
          const px = x(s.t), py = y(this.spec.limits(s)[index]);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
      }
      ctx.restore();
    }

    for (const series of this.spec.series) {
      ctx.save();
      ctx.strokeStyle = series.color;
      ctx.lineWidth = 2;
      ctx.lineJoin = "round";
      if (series.dash) ctx.setLineDash([2, 4]);
      ctx.beginPath();
      visible.forEach((s, i) => {
        const px = x(s.t), py = y(series.value(s));
        if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.restore();
    }

    if (this.hover.fraction !== null && this.hover.fraction >= 0 && this.hover.fraction <= 1) {
      this.drawHover(ctx, visible, tStart, windowSeconds, plot, x, y, colors);
    }
  }

  drawHover(ctx, visible, tStart, windowSeconds, plot, x, y, colors) {
    const target = tStart + this.hover.fraction * windowSeconds;
    let nearest = visible[0];
    for (const s of visible) if (Math.abs(s.t - target) < Math.abs(nearest.t - target)) nearest = s;
    const px = x(nearest.t);
    ctx.strokeStyle = colors.textSecondary;
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(px, plot.top); ctx.lineTo(px, plot.bottom); ctx.stroke();

    const lines = [`t = ${nearest.t.toFixed(2)} s`];
    for (const series of this.spec.series) {
      const value = series.value(nearest);
      lines.push(`${series.label}: ${value.toFixed(this.spec.digits ?? 2)}`);
      ctx.fillStyle = series.color;
      ctx.strokeStyle = colors.surface;
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(px, y(value), 4, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    }
    ctx.font = "11px system-ui, sans-serif";
    const boxWidth = Math.max(...lines.map((l) => ctx.measureText(l).width)) + 12;
    const boxHeight = lines.length * 14 + 6;
    const boxLeft = px + boxWidth + 10 > plot.right ? px - boxWidth - 8 : px + 8;
    ctx.fillStyle = "rgba(11,11,11,0.9)";
    ctx.fillRect(boxLeft, plot.top, boxWidth, boxHeight);
    ctx.fillStyle = colors.textPrimary;
    ctx.textAlign = "left";
    ctx.textBaseline = "top";
    lines.forEach((line, i) => ctx.fillText(line, boxLeft + 6, plot.top + 4 + i * 14));
  }
}

function niceTicks(lo, hi, count) {
  const span = hi - lo;
  const rough = span / count;
  const magnitude = Math.pow(10, Math.floor(Math.log10(rough)));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * magnitude).find((s) => s >= rough) || rough;
  const ticks = [];
  for (let t = Math.ceil(lo / step) * step; t <= hi; t += step) ticks.push(Math.abs(t) < step * 1e-6 ? 0 : t);
  return ticks;
}

function formatTick(value) {
  const abs = Math.abs(value);
  if (abs >= 100) return value.toFixed(0);
  if (abs >= 10) return value.toFixed(0);
  if (abs >= 1) return value.toFixed(1);
  return value.toFixed(2);
}
