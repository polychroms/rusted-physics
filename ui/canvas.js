import { themePalette } from './utils.js';

export function worldToScreen(wx, wy, cam, w, h) {
  return [
    w * 0.5 + (wx - cam.cx) * cam.ppm,
    h * 0.5 - (wy - cam.cy) * cam.ppm,
  ];
}

export function screenToWorld(sx, sy, cam, w, h) {
  return [
    cam.cx + (sx - w * 0.5) / cam.ppm,
    cam.cy - (sy - h * 0.5) / cam.ppm,
  ];
}

function rgbCss([r, g, b], a = 1) {
  return a >= 1 ? `rgb(${r},${g},${b})` : `rgba(${r},${g},${b},${a})`;
}

const badgeWidthCache = new Map();

function drawBadge(ctx, x, y, text, color, pal) {
  ctx.font = '600 11px "JetBrains Mono", ui-monospace, monospace';
  let tw = badgeWidthCache.get(text);
  if (tw === undefined) {
    tw = ctx.measureText(text).width;
    if (badgeWidthCache.size > 400) badgeWidthCache.clear();
    badgeWidthCache.set(text, tw);
  }
  const pw = tw + 10;
  const ph = 18;
  ctx.fillStyle = pal.labelBg;
  ctx.beginPath();
  ctx.roundRect(x - pw * 0.5, y - ph * 0.5, pw, ph, 5);
  ctx.fill();
  ctx.fillStyle = color;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, x, y + 0.5);
}

function drawArrow(ctx, x0, y0, x1, y1, color, width = 2.2) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const len = Math.hypot(dx, dy);
  if (len < 3) return;
  const ux = dx / len;
  const uy = dy / len;
  const hl = Math.min(10, len * 0.42);
  const hw = hl * 0.45;
  const bx = x1 - ux * hl;
  const by = y1 - uy * hl;

  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(bx, by);
  ctx.stroke();

  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(bx - uy * hw, by + ux * hw);
  ctx.lineTo(bx + uy * hw, by - ux * hw);
  ctx.closePath();
  ctx.fill();
}

function arrowLenWorld(magN, cam, view) {
  const px = Math.max(22, Math.min(165, magN * (view.force_scale || 3.2)));
  return px / cam.ppm;
}

export function drawPhysicsStage(ctx, w, h, snap, cam, view, draft, measure, trailMap = null) {
  ctx.clearRect(0, 0, w, h);
  const pal = themePalette();

  // 1. Batched metric grid & axes (3 draw calls total).
  if (view.show_grid) {
    let step = 0.5;
    if (cam.ppm < 26) step = 2.0;
    else if (cam.ppm < 46) step = 1.0;
    else if (cam.ppm > 140) step = 0.25;

    const [wxMin, wyMax] = screenToWorld(0, 0, cam, w, h);
    const [wxMax, wyMin] = screenToWorld(w, h, cam, w, h);
    const gx0 = Math.floor(wxMin / step);
    const gx1 = Math.ceil(wxMax / step);
    const gy0 = Math.floor(wyMin / step);
    const gy1 = Math.ceil(wyMax / step);

    ctx.lineWidth = 1;
    ctx.strokeStyle = pal.gridMinor;
    ctx.beginPath();
    for (let gx = gx0; gx <= gx1; gx++) {
      const wx = gx * step;
      if (Math.abs(wx - Math.round(wx)) >= 1e-4) {
        const [sx] = worldToScreen(wx, 0, cam, w, h);
        ctx.moveTo(sx, 0);
        ctx.lineTo(sx, h);
      }
    }
    for (let gy = gy0; gy <= gy1; gy++) {
      const wy = gy * step;
      if (Math.abs(wy - Math.round(wy)) >= 1e-4) {
        const [, sy] = worldToScreen(0, wy, cam, w, h);
        ctx.moveTo(0, sy);
        ctx.lineTo(w, sy);
      }
    }
    ctx.stroke();

    ctx.strokeStyle = pal.gridMajor;
    ctx.beginPath();
    for (let gx = gx0; gx <= gx1; gx++) {
      const wx = gx * step;
      if (Math.abs(wx) >= 1e-6 && Math.abs(wx - Math.round(wx)) < 1e-4) {
        const [sx] = worldToScreen(wx, 0, cam, w, h);
        ctx.moveTo(sx, 0);
        ctx.lineTo(sx, h);
      }
    }
    for (let gy = gy0; gy <= gy1; gy++) {
      const wy = gy * step;
      if (Math.abs(wy) >= 1e-6 && Math.abs(wy - Math.round(wy)) < 1e-4) {
        const [, sy] = worldToScreen(0, wy, cam, w, h);
        ctx.moveTo(0, sy);
        ctx.lineTo(w, sy);
      }
    }
    ctx.stroke();

    ctx.strokeStyle = pal.axis;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    const [axX] = worldToScreen(0, 0, cam, w, h);
    const [, axY] = worldToScreen(0, 0, cam, w, h);
    if (axX >= 0 && axX <= w) { ctx.moveTo(axX, 0); ctx.lineTo(axX, h); }
    if (axY >= 0 && axY <= h) { ctx.moveTo(0, axY); ctx.lineTo(w, axY); }
    ctx.stroke();
  }

  if (!snap) return;
  const sel = snap.selection;
  const isSel = (kind, id) => sel && sel.kind === kind && sel.id === id;

  // 2. Fluid Zones.
  for (const f of snap.fluids || []) {
    const [x0, y0] = worldToScreen(f.pos[0] - f.width * 0.5, f.pos[1] + f.height * 0.5, cam, w, h);
    const [x1, y1] = worldToScreen(f.pos[0] + f.width * 0.5, f.pos[1] - f.height * 0.5, cam, w, h);
    const rw = x1 - x0;
    const rh = y1 - y0;
    const grad = ctx.createLinearGradient(0, y0, 0, y1);
    grad.addColorStop(0, rgbCss(f.color, 0.28));
    grad.addColorStop(1, rgbCss(f.color, 0.12));
    ctx.fillStyle = grad;
    ctx.fillRect(x0, y0, rw, rh);
    ctx.strokeStyle = isSel('Fluid', f.id) ? pal.accent : rgbCss(f.color, 0.72);
    ctx.lineWidth = isSel('Fluid', f.id) ? 2.4 : 1.5;
    ctx.strokeRect(x0, y0, rw, rh);
    ctx.fillStyle = rgbCss(f.color, 0.95);
    ctx.font = '600 11px system-ui, sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(`${f.label} (ρ=${f.density.toFixed(2)})`, x0 + 6, y0 + 14);
  }

  // 3. Trails & Projectile Arcs.
  if (view.show_trails) {
    for (const b of snap.bodies || []) {
      const tr = (trailMap && trailMap.get(b.id)) || b.trail;
      if (!tr || tr.length < 2) continue;
      ctx.strokeStyle = rgbCss(b.color, 0.42);
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      tr.forEach(([tx, ty], i) => {
        const [sx, sy] = worldToScreen(tx, ty, cam, w, h);
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      });
      ctx.stroke();
    }
  }
  if (view.show_projectiles && snap.sim_time === 0) {
    ctx.save();
    ctx.setLineDash([5, 4]);
    for (const b of snap.bodies || []) {
      const arc = b.projectile_arc;
      if (!arc || arc.length < 2) continue;
      ctx.strokeStyle = pal.cyan;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      arc.forEach(([px, py], i) => {
        const [sx, sy] = worldToScreen(px, py, cam, w, h);
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      });
      ctx.stroke();
    }
    ctx.restore();
  }

  // 4. Belts & Belt Connectors (behind foreground bodies where appropriate).
  for (const belt of snap.belts || []) {
    const pts = belt.path_points || [];
    if (pts.length < 2) continue;
    ctx.strokeStyle = isSel('Belt', belt.id) ? pal.accent : rgbCss(belt.color, 0.92);
    ctx.lineWidth = isSel('Belt', belt.id) ? 4.2 : 3.0;
    ctx.beginPath();
    pts.forEach(([bx, by], i) => {
      const [sx, sy] = worldToScreen(bx, by, cam, w, h);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
  }

  // 5. Cables.
  for (const cab of snap.cables || []) {
    const pts = cab.path_points || [];
    if (pts.length < 2) continue;
    ctx.strokeStyle = isSel('Cable', cab.id) ? pal.accent : (cab.is_taut ? pal.ink : pal.inkMuted);
    ctx.lineWidth = isSel('Cable', cab.id) ? 3.2 : 2.1;
    ctx.beginPath();
    pts.forEach(([px, py], i) => {
      const [sx, sy] = worldToScreen(px, py, cam, w, h);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
  }

  // 6. Springs.
  for (const sp of snap.springs || []) {
    const [ax, ay] = worldToScreen(sp.a_world[0], sp.a_world[1], cam, w, h);
    const [bx, by] = worldToScreen(sp.b_world[0], sp.b_world[1], cam, w, h);
    const dx = bx - ax;
    const dy = by - ay;
    const dist = Math.hypot(dx, dy);
    ctx.strokeStyle = isSel('Spring', sp.id) ? pal.accent : rgbCss(sp.color, 0.95);
    ctx.lineWidth = isSel('Spring', sp.id) ? 2.8 : 2.0;
    if (dist > 8) {
      const ux = dx / dist;
      const uy = dy / dist;
      const nx = -uy;
      const ny = ux;
      const coils = 10;
      const amp = 6.5;
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      for (let i = 1; i < coils; i++) {
        const t = i / coils;
        const side = i % 2 === 0 ? amp : -amp;
        ctx.lineTo(ax + dx * t + nx * side, ay + dy * t + ny * side);
      }
      ctx.lineTo(bx, by);
      ctx.stroke();
    }
  }

  // 7. Rods.
  for (const r of snap.rods || []) {
    const [ax, ay] = worldToScreen(r.a_world[0], r.a_world[1], cam, w, h);
    const [bx, by] = worldToScreen(r.b_world[0], r.b_world[1], cam, w, h);
    ctx.strokeStyle = isSel('Rod', r.id) ? pal.accent : rgbCss(r.color, 0.92);
    ctx.lineWidth = isSel('Rod', r.id) ? 4.0 : 2.8;
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(bx, by);
    ctx.stroke();
  }

  // 8. Rigid Bodies.
  for (const b of snap.bodies || []) {
    const selected = isSel('Body', b.id);
    const strokeCol = selected ? pal.accent : pal.ink;
    const strokeW = selected ? 2.8 : 1.7;
    const fillCol = b.is_static
      ? (pal.light ? 'rgba(148,163,184,0.34)' : rgbCss(b.color, 0.34))
      : rgbCss(b.color, 0.78);

    if (b.local_poly && b.local_poly.length >= 3) {
      const [cx, cy] = worldToScreen(b.pos[0], b.pos[1], cam, w, h);
      ctx.save();
      ctx.translate(cx, cy);
      if (Math.abs(b.angle) > 1e-5) ctx.rotate(-b.angle);
      ctx.beginPath();
      const lp = b.local_poly;
      for (let i = 0; i < lp.length; i++) {
        const sx = lp[i][0] * cam.ppm;
        const sy = -lp[i][1] * cam.ppm;
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      }
      ctx.closePath();
      ctx.fillStyle = fillCol;
      ctx.fill();
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = strokeW;
      ctx.stroke();
      if (b.shape_kind === 'Cogwheel') {
        const rPx = (b.shape_params?.radius || 0.5) * cam.ppm;
        ctx.beginPath();
        ctx.arc(0, 0, Math.max(3, rPx * 0.25), 0, Math.PI * 2);
        ctx.stroke();
      }
      ctx.restore();
    } else if (b.polygon_world && b.polygon_world.length >= 3) {
      ctx.beginPath();
      b.polygon_world.forEach(([vx, vy], i) => {
        const [sx, sy] = worldToScreen(vx, vy, cam, w, h);
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      });
      ctx.closePath();
      ctx.fillStyle = fillCol;
      ctx.fill();
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = strokeW;
      ctx.stroke();

      if (b.shape_kind === 'Cogwheel') {
        const [cx, cy] = worldToScreen(b.pos[0], b.pos[1], cam, w, h);
        const rPx = (b.shape_params?.radius || 0.5) * cam.ppm;
        ctx.beginPath();
        ctx.arc(cx, cy, Math.max(3, rPx * 0.25), 0, Math.PI * 2);
        ctx.stroke();
      }
    } else {
      const [cx, cy] = worldToScreen(b.pos[0], b.pos[1], cam, w, h);
      const rad = Math.max(4, (b.shape_params?.radius || 0.4) * cam.ppm);
      ctx.beginPath();
      ctx.arc(cx, cy, rad, 0, Math.PI * 2);
      ctx.fillStyle = fillCol;
      ctx.fill();
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = strokeW;
      ctx.stroke();

      const ang = b.shape_kind === 'Pulley' ? (b.pulley_spin || b.angle) : b.angle;
      const spokeCount = b.shape_kind === 'Wheel' ? 4 : (b.shape_kind === 'Pulley' ? 3 : 1);
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = 1.6;
      for (let k = 0; k < spokeCount; k++) {
        const a = ang + (k * Math.PI * 2) / spokeCount;
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(cx + Math.cos(a) * rad * 0.86, cy - Math.sin(a) * rad * 0.86);
        ctx.stroke();
      }
      if (b.shape_kind === 'Wheel') {
        ctx.beginPath();
        ctx.arc(cx, cy, rad * 0.58, 0, Math.PI * 2);
        ctx.strokeStyle = pal.accent;
        ctx.lineWidth = 1.3;
        ctx.stroke();
      }
      if (b.shape_kind === 'Pulley') {
        ctx.beginPath();
        ctx.arc(cx, cy, Math.max(2.5, rad * 0.22), 0, Math.PI * 2);
        ctx.fillStyle = pal.accent;
        ctx.fill();
      }
    }

    if (!b.is_static || b.shape_kind === 'Pulley') {
      const [lx, ly] = worldToScreen(b.pos[0], b.pos[1], cam, w, h);
      ctx.fillStyle = pal.ink;
      ctx.font = '700 11px system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(b.label, lx, ly);
    }
  }

  // 9. Belt connectors.
  for (const bc of snap.belt_connectors || []) {
    const [sx, sy] = worldToScreen(bc.pos[0], bc.pos[1], cam, w, h);
    const rPx = Math.max(5, bc.radius * cam.ppm);
    ctx.beginPath();
    ctx.arc(sx, sy, rPx, 0, Math.PI * 2);
    ctx.strokeStyle = isSel('BeltConnector', bc.id) ? pal.accent : pal.amber;
    ctx.lineWidth = 1.8;
    ctx.stroke();
  }

  // 10. Pins & Motors.
  for (const p of snap.pins || []) {
    const [sx, sy] = worldToScreen(p.world_pos[0], p.world_pos[1], cam, w, h);
    ctx.beginPath();
    ctx.arc(sx, sy, 5.5, 0, Math.PI * 2);
    ctx.fillStyle = p.motor_enabled ? pal.amber : pal.inkMuted;
    ctx.fill();
    ctx.strokeStyle = isSel('Pin', p.id) ? pal.accent : pal.ink;
    ctx.lineWidth = 1.8;
    ctx.stroke();
  }

  // 11. Circuit Boxes & Electric Devices.
  for (const cm of snap.circuits || []) {
    for (const lnk of cm.links || []) {
      const [x0, y0] = worldToScreen(lnk.from[0], lnk.from[1], cam, w, h);
      const [x1, y1] = worldToScreen(lnk.to[0], lnk.to[1], cam, w, h);
      ctx.strokeStyle = lnk.active ? pal.amber : pal.cyan;
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      const cp = Math.max(24, Math.min(80, Math.abs(x1 - x0) * 0.45));
      ctx.bezierCurveTo(x0 + cp, y0, x1 - cp, y1, x1, y1);
      ctx.stroke();
    }

    const [tlx, tly] = worldToScreen(cm.center[0] - cm.size[0] * 0.5, cm.center[1] + cm.size[1] * 0.5, cam, w, h);
    const [brx, bry] = worldToScreen(cm.center[0] + cm.size[0] * 0.5, cm.center[1] - cm.size[1] * 0.5, cam, w, h);
    ctx.fillStyle = pal.light ? 'rgba(236, 244, 255, 0.92)' : 'rgba(20, 26, 38, 0.90)';
    ctx.strokeStyle = isSel('Circuit', cm.id) ? pal.accent : pal.cyan;
    ctx.lineWidth = isSel('Circuit', cm.id) ? 2.6 : 1.8;
    ctx.beginPath();
    ctx.roundRect(tlx, tly, brx - tlx, bry - tly, 7);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = pal.ink;
    ctx.font = '700 10.5px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(`⚡ ${cm.label} (${cm.total_power_w.toFixed(1)}W)`, (tlx + brx) * 0.5, tly + 13);

    for (const p of cm.input_ports || []) {
      const [px, py] = worldToScreen(p.pos[0], p.pos[1], cam, w, h);
      ctx.fillStyle = p.linked_src ? pal.cyan : pal.inkMuted;
      ctx.beginPath();
      ctx.arc(px, py, 5, 0, Math.PI * 2);
      ctx.fill();
    }
    for (const p of cm.output_ports || []) {
      const [px, py] = worldToScreen(p.pos[0], p.pos[1], cam, w, h);
      ctx.fillStyle = Math.abs(p.voltage) > 0.3 ? pal.emerald : pal.inkMuted;
      ctx.beginPath();
      ctx.arc(px, py, 5, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  for (const dev of snap.electric_devices || []) {
    const [sx, sy] = worldToScreen(dev.world_pos[0], dev.world_pos[1], cam, w, h);
    const active = dev.power > 0.05;
    ctx.beginPath();
    ctx.arc(sx, sy, 13, 0, Math.PI * 2);
    ctx.fillStyle = active ? 'rgba(251, 191, 73, 0.85)' : 'rgba(71, 85, 105, 0.78)';
    ctx.fill();
    ctx.strokeStyle = isSel('ElectricDevice', dev.id) ? pal.accent : pal.ink;
    ctx.lineWidth = 1.8;
    ctx.stroke();
    ctx.fillStyle = '#0b070a';
    ctx.font = '800 10px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    const tag = dev.kind === 'Motor' ? 'M' : dev.kind === 'Light' ? 'L' : dev.kind === 'Pump' ? 'P' : dev.kind === 'Electromagnet' ? 'B' : 'G';
    ctx.fillText(tag, sx, sy + 0.5);
  }

  // 12. Applied Forces.
  for (const f of snap.forces || []) {
    const mag = Math.hypot(f.vec_world[0], f.vec_world[1]);
    if (mag < 0.05) continue;
    const lenW = arrowLenWorld(mag, cam, view);
    const [x0, y0] = worldToScreen(f.start_world[0], f.start_world[1], cam, w, h);
    const [x1, y1] = worldToScreen(
      f.start_world[0] + (f.vec_world[0] / mag) * lenW,
      f.start_world[1] + (f.vec_world[1] / mag) * lenW,
      cam, w, h
    );
    drawArrow(ctx, x0, y0, x1, y1, pal.rose, isSel('Force', f.id) ? 3.2 : 2.3);
    if (view.show_fbd_labels) drawBadge(ctx, x1 + 10, y1 - 8, `${f.label}=${mag.toFixed(1)}N`, pal.rose, pal);
  }

  // 13. Velocity & Acceleration vectors.
  if (view.show_vel_acc) {
    for (const b of snap.bodies || []) {
      if (b.is_static) continue;
      const spd = Math.hypot(b.vel[0], b.vel[1]);
      if (spd > 0.08) {
        const [x0, y0] = worldToScreen(b.pos[0], b.pos[1], cam, w, h);
        const [x1, y1] = worldToScreen(b.pos[0] + b.vel[0] * 0.25, b.pos[1] + b.vel[1] * 0.25, cam, w, h);
        drawArrow(ctx, x0, y0, x1, y1, pal.cyan, 2.0);
        if (view.show_fbd_labels) drawBadge(ctx, x1, y1 - 10, `v=${spd.toFixed(2)}`, pal.cyan, pal);
      }
      const acc = Math.hypot(b.telem.accel[0], b.telem.accel[1]);
      if (acc > 0.08) {
        const [x0, y0] = worldToScreen(b.pos[0], b.pos[1], cam, w, h);
        const [x1, y1] = worldToScreen(b.pos[0] + b.telem.accel[0] * 0.14, b.pos[1] + b.telem.accel[1] * 0.14, cam, w, h);
        drawArrow(ctx, x0, y0, x1, y1, pal.amber, 1.9);
      }
    }
  }

  // 14. FBD & Weight Decomposition (G = Gn + Gt).
  if (view.show_fbd || view.decompose_gravity) {
    const colGn = pal.light ? '#db2777' : '#f472b6';
    const colGt = pal.light ? '#ea580c' : '#fb923c';
    for (const b of snap.bodies || []) {
      if (b.is_static) continue;
      const [ox, oy] = worldToScreen(b.pos[0], b.pos[1], cam, w, h);
      if (view.show_fbd) {
        const vecs = [
          ['G', b.telem.gravity, '#ef4444'],
          ['N', b.telem.normal, '#22c55e'],
          ['Ff', b.telem.friction, '#f59e0b'],
          ['T', b.telem.tension, '#a855f7'],
          ['Fe', b.telem.elastic, '#d946ef'],
          ['FA', b.telem.buoyancy, '#38bdf8'],
          ['R', b.telem.reaction, '#14b8a6'],
        ];
        for (const [sym, v, col] of vecs) {
          const mag = Math.hypot(v[0], v[1]);
          if (mag < 0.08) continue;
          const lenW = arrowLenWorld(mag, cam, view);
          const [ex, ey] = worldToScreen(b.pos[0] + (v[0] / mag) * lenW, b.pos[1] + (v[1] / mag) * lenW, cam, w, h);
          drawArrow(ctx, ox, oy, ex, ey, col, 2.3);
          if (view.show_fbd_labels) {
            drawBadge(ctx, ex, ey + (v[1] < 0 ? 12 : -10), `${sym}=${mag.toFixed(1)}N`, col, pal);
          }
        }
      }
      if (view.decompose_gravity && b.weight_decomp) {
        const wd = b.weight_decomp;
        const gMag = Math.hypot(wd.total[0], wd.total[1]);
        if (gMag > 0.1) {
          const gLenW = arrowLenWorld(gMag, cam, view);
          const scale = gLenW / gMag;
          const [gx, gy] = worldToScreen(b.pos[0] + wd.total[0] * scale, b.pos[1] + wd.total[1] * scale, cam, w, h);
          const [gnx, gny] = worldToScreen(b.pos[0] + wd.normal[0] * scale, b.pos[1] + wd.normal[1] * scale, cam, w, h);
          const [gtx, gty] = worldToScreen(b.pos[0] + wd.tangential[0] * scale, b.pos[1] + wd.tangential[1] * scale, cam, w, h);

          if (!view.show_fbd) {
            drawArrow(ctx, ox, oy, gx, gy, '#ef4444', 2.3);
            if (view.show_fbd_labels) drawBadge(ctx, gx, gy + 12, `G=${gMag.toFixed(1)}N`, '#ef4444', pal);
          }
          ctx.save();
          ctx.setLineDash([4, 4]);
          ctx.strokeStyle = pal.inkMuted;
          ctx.lineWidth = 1.2;
          ctx.beginPath();
          ctx.moveTo(gnx, gny);
          ctx.lineTo(gx, gy);
          ctx.moveTo(gtx, gty);
          ctx.lineTo(gx, gy);
          ctx.stroke();
          ctx.restore();

          drawArrow(ctx, ox, oy, gnx, gny, colGn, 2.2);
          drawArrow(ctx, ox, oy, gtx, gty, colGt, 2.2);

          // Alpha arc between G and Gn.
          const aG = Math.atan2(gy - oy, gx - ox);
          const aGn = Math.atan2(gny - oy, gnx - ox);
          let diff = aGn - aG;
          while (diff > Math.PI) diff -= Math.PI * 2;
          while (diff < -Math.PI) diff += Math.PI * 2;
          ctx.strokeStyle = colGn;
          ctx.lineWidth = 1.4;
          ctx.beginPath();
          ctx.arc(ox, oy, 22, aG, aG + diff, diff < 0);
          ctx.stroke();

          const gnMag = Math.hypot(wd.normal[0], wd.normal[1]);
          const gtMag = Math.hypot(wd.tangential[0], wd.tangential[1]);
          if (view.show_fbd_labels) {
            drawBadge(ctx, gnx, gny + 12, `Gn=${gnMag.toFixed(1)}N`, colGn, pal);
            drawBadge(ctx, gtx + 10, gty - 10, `Gt=${gtMag.toFixed(1)}N`, colGt, pal);
          }
          drawBadge(ctx, (ox + gnx) * 0.5 + 14, (oy + gny) * 0.5, `α=${wd.alpha_deg.toFixed(1)}°`, colGn, pal);
        }
      }
    }
  }

  // 15. Active Draft Rubberband / Polygon / Multi-node Cable & Belt preview.
  if (draft) {
    ctx.save();
    ctx.strokeStyle = pal.accent;
    ctx.fillStyle = 'rgba(255, 138, 76, 0.16)';
    ctx.lineWidth = 2;
    ctx.setLineDash([5, 4]);
    if (draft.kind === 'rect') {
      const [x0, y0] = worldToScreen(draft.x0, draft.y0, cam, w, h);
      const [x1, y1] = worldToScreen(draft.x1, draft.y1, cam, w, h);
      ctx.fillRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
      ctx.strokeRect(Math.min(x0, x1), Math.min(y0, y1), Math.abs(x1 - x0), Math.abs(y1 - y0));
    } else if (draft.kind === 'circle') {
      const [cx, cy] = worldToScreen(draft.cx, draft.cy, cam, w, h);
      const rPx = Math.max(4, draft.radius * cam.ppm);
      ctx.beginPath();
      ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    } else if (draft.kind === 'line') {
      const [x0, y0] = worldToScreen(draft.x0, draft.y0, cam, w, h);
      const [x1, y1] = worldToScreen(draft.x1, draft.y1, cam, w, h);
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.stroke();
    } else if (draft.kind === 'poly' && draft.pts.length) {
      ctx.beginPath();
      draft.pts.forEach(([px, py], i) => {
        const [sx, sy] = worldToScreen(px, py, cam, w, h);
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      });
      if (draft.cursor) {
        const [sx, sy] = worldToScreen(draft.cursor[0], draft.cursor[1], cam, w, h);
        ctx.lineTo(sx, sy);
      }
      ctx.stroke();
    }
    ctx.restore();
  }

  // 16. Ruler measurement overlay.
  if (measure) {
    const [ax, ay] = worldToScreen(measure.a[0], measure.a[1], cam, w, h);
    const [bx, by] = worldToScreen(measure.b[0], measure.b[1], cam, w, h);
    ctx.strokeStyle = pal.amber;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(bx, by);
    ctx.stroke();
    const dx = measure.b[0] - measure.a[0];
    const dy = measure.b[1] - measure.a[1];
    const dist = Math.hypot(dx, dy);
    const ang = (Math.atan2(dy, dx) * 180) / Math.PI;
    drawBadge(ctx, (ax + bx) * 0.5, (ay + by) * 0.5 - 12, `d=${dist.toFixed(2)}m · θ=${ang.toFixed(1)}°`, pal.amber, pal);
  }
}
