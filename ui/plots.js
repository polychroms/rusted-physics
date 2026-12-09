import { themePalette } from './utils.js';

export function drawTelemetryPlot(ctx, w, h, historyData, channel, selectedBodyId) {
  ctx.clearRect(0, 0, w, h);
  const pal = themePalette();
  const padL = 44;
  const padR = 14;
  const padT = 14;
  const padB = 22;
  const pw = Math.max(40, w - padL - padR);
  const ph = Math.max(40, h - padT - padB);

  ctx.fillStyle = pal.light ? 'rgba(248, 250, 255, 0.72)' : 'rgba(10, 6, 9, 0.45)';
  ctx.fillRect(padL, padT, pw, ph);
  ctx.strokeStyle = pal.gridMajor;
  ctx.lineWidth = 1;
  ctx.strokeRect(padL, padT, pw, ph);

  const energy = historyData?.energies || [];
  const bodyHist = selectedBodyId ? historyData?.bodies?.[String(selectedBodyId)] || [] : [];

  let series = [];
  let xLabel = 't (s)';
  if (channel === 'energy') {
    if (energy.length < 2) {
      drawEmpty(ctx, w, h, 'Press Play to record Ek, Ep, Ee, and Etot over time', pal);
      return;
    }
    series = [
      { name: 'Ek', color: pal.cyan, pts: energy.map((p) => [p.t, p.ek]) },
      { name: 'Ep', color: pal.emerald, pts: energy.map((p) => [p.t, p.ep]) },
      { name: 'Ee', color: pal.violet, pts: energy.map((p) => [p.t, p.ee]) },
      { name: 'Etot', color: pal.accent, pts: energy.map((p) => [p.t, p.etot]) },
    ];
  } else {
    if (bodyHist.length < 2) {
      drawEmpty(ctx, w, h, 'Select a dynamic body & press Play to plot telemetry', pal);
      return;
    }
    if (channel === 'kinematics') {
      series = [
        { name: '|v| (m/s)', color: pal.cyan, pts: bodyHist.map((s) => [s.t, s.speed]) },
        { name: '|a| (m/s²)', color: pal.amber, pts: bodyHist.map((s) => [s.t, s.accel]) },
      ];
    } else if (channel === 'position') {
      series = [
        { name: 'y (m)', color: pal.emerald, pts: bodyHist.map((s) => [s.t, s.y]) },
        { name: 'vy (m/s)', color: pal.rose, pts: bodyHist.map((s) => [s.t, s.vy]) },
      ];
    } else {
      xLabel = 'x (m)';
      series = [
        { name: 'vx vs x', color: pal.accent, pts: bodyHist.map((s) => [s.x, s.vx]) },
      ];
    }
  }

  let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
  for (const s of series) {
    for (const [x, y] of s.pts) {
      if (x < xMin) xMin = x;
      if (x > xMax) xMax = x;
      if (y < yMin) yMin = y;
      if (y > yMax) yMax = y;
    }
  }
  if (!Number.isFinite(xMin) || xMax - xMin < 1e-6) {
    xMin -= 0.5;
    xMax += 0.5;
  }
  if (!Number.isFinite(yMin) || yMax - yMin < 1e-6) {
    yMin -= 0.5;
    yMax += 0.5;
  } else {
    const dy = (yMax - yMin) * 0.1;
    yMin -= dy;
    yMax += dy;
  }

  const sx = (x) => padL + ((x - xMin) / (xMax - xMin)) * pw;
  const sy = (y) => padT + ph - ((y - yMin) / (yMax - yMin)) * ph;

  ctx.strokeStyle = pal.gridMinor;
  for (let i = 1; i < 4; i++) {
    const gy = padT + (ph * i) / 4;
    ctx.beginPath();
    ctx.moveTo(padL, gy);
    ctx.lineTo(padL + pw, gy);
    ctx.stroke();
  }

  for (const s of series) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 1.9;
    ctx.beginPath();
    s.pts.forEach(([x, y], idx) => {
      const px = sx(x);
      const py = sy(y);
      if (idx === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  ctx.fillStyle = pal.inkMuted;
  ctx.font = '10px "JetBrains Mono", monospace';
  ctx.textAlign = 'right';
  ctx.fillText(yMax.toFixed(1), padL - 5, padT + 9);
  ctx.fillText(yMin.toFixed(1), padL - 5, padT + ph);
  ctx.textAlign = 'left';
  ctx.fillText(`${xLabel}: ${xMin.toFixed(1)} .. ${xMax.toFixed(1)}`, padL, h - 6);

  let lx = padL + 8;
  for (const s of series) {
    ctx.fillStyle = s.color;
    ctx.fillRect(lx, padT + 6, 10, 3);
    ctx.fillText(s.name, lx + 14, padT + 10);
    lx += ctx.measureText(s.name).width + 28;
  }
}

function drawEmpty(ctx, w, h, msg, pal) {
  ctx.fillStyle = pal.inkMuted;
  ctx.font = '12px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(msg, w * 0.5, h * 0.5);
}
