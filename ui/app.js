import { drawPhysicsStage, screenToWorld } from './canvas.js';
import { CircuitLabController } from './circuit.js';
import { drawTelemetryPlot } from './plots.js';
import { esc, invoke, mountLiquidSelect, refreshThemePalette, setupCanvasDpr, TOOLS } from './utils.js';

const $ = (id) => document.getElementById(id);

const view = {
  show_fbd: true,
  decompose_gravity: false,
  show_vel_acc: false,
  show_projectiles: true,
  show_trails: true,
  show_fbd_labels: true,
  show_grid: true,
  snap_to_grid: true,
  force_scale: 3.2,
};

let snap = null;
let bodyById = new Map();
let trailMap = new Map();
let cam = { cx: 0, cy: 1.5, ppm: 55 };
let simRect = { left: 0, top: 0, w: window.innerWidth, h: window.innerHeight };
let workspace = 'physics';
let activeTool = 'Select';
let rightTab = 'inspector';
let graphChan = 'energy';
let graphsOpen = false;
let historyData = null;

const toolOpts = {
  polyMode: 'free',
  polyStatic: false,
  cogTeeth: 12,
  wheelGrip: 1.0,
  electricMode: 'Motor',
};

let draft = null;
let dragAction = null;
let pendingDragMove = null;
let dragInFlight = false;
let simStepInFlight = false;
let measure = null;
let statusTimer = null;
let clab = null;

let loopActive = false;
let dirtyDraw = true;
let lastHudUpdateMs = 0;
let lastGraphMs = 0;

function wakeLoop() {
  dirtyDraw = true;
  if (!loopActive) {
    loopActive = true;
    requestAnimationFrame(frameLoop);
  }
}

function showToast(msg) {
  const el = $('status-toast');
  el.textContent = msg;
  el.classList.remove('hidden');
  clearTimeout(statusTimer);
  statusTimer = setTimeout(() => el.classList.add('hidden'), 2600);
}

function snapCoord(v) {
  return view.snap_to_grid ? Math.round(v * 2) * 0.5 : v;
}

function rebuildLookupMaps() {
  bodyById = new Map();
  for (const b of snap?.bodies || []) {
    bodyById.set(b.id, b);
  }
}

function resetTrailsFromSnap() {
  trailMap = new Map();
  for (const b of snap?.bodies || []) {
    if (b.trail && b.trail.length) {
      trailMap.set(b.id, b.trail.slice());
    } else if (!b.is_static) {
      trailMap.set(b.id, [[b.pos[0], b.pos[1]]]);
    }
  }
}

function pushTrailPoint(id, x, y) {
  let arr = trailMap.get(id);
  if (!arr) {
    arr = [[x, y]];
    trailMap.set(id, arr);
    return;
  }
  const last = arr[arr.length - 1];
  const dx = x - last[0];
  const dy = y - last[1];
  if (dx * dx + dy * dy > 0.0012) {
    if (arr.length >= 300) arr.shift();
    arr.push([x, y]);
  }
}

function applyFrameDelta(delta) {
  if (!snap || !delta) return;
  snap.sim_time = delta.sim_time;
  snap.energy = delta.energy;

  for (const db of delta.bodies || []) {
    const b = bodyById.get(db.id);
    if (!b) continue;
    b.pos = db.pos;
    b.angle = db.angle;
    b.pulley_spin = db.pulley_spin;
    b.vel = db.vel;
    b.telem = db.telem;
    b.weight_decomp = db.weight_decomp;
    if (!b.is_static) pushTrailPoint(db.id, db.pos[0], db.pos[1]);
  }

  if (delta.springs?.length && snap.springs?.length) {
    const m = new Map(delta.springs.map((s) => [s[0], s]));
    for (const s of snap.springs) {
      const u = m.get(s.id);
      if (u) { s.a_world = u[1]; s.b_world = u[2]; }
    }
  }
  if (delta.cables?.length && snap.cables?.length) {
    const m = new Map(delta.cables.map((c) => [c[0], c]));
    for (const c of snap.cables) {
      const u = m.get(c.id);
      if (u) { c.path_points = u[1]; c.is_taut = u[2]; }
    }
  }
  if (delta.belts?.length && snap.belts?.length) {
    const m = new Map(delta.belts.map((b) => [b[0], b[1]]));
    for (const b of snap.belts) {
      const pts = m.get(b.id);
      if (pts) b.path_points = pts;
    }
  }
  if (delta.rods?.length && snap.rods?.length) {
    const m = new Map(delta.rods.map((r) => [r[0], r]));
    for (const r of snap.rods) {
      const u = m.get(r.id);
      if (u) { r.a_world = u[1]; r.b_world = u[2]; }
    }
  }
  if (delta.belt_connectors?.length && snap.belt_connectors?.length) {
    const m = new Map(delta.belt_connectors.map((c) => [c[0], c[1]]));
    for (const c of snap.belt_connectors) {
      const p = m.get(c.id);
      if (p) c.pos = p;
    }
  }
  if (delta.pins?.length && snap.pins?.length) {
    const m = new Map(delta.pins.map((p) => [p[0], p[1]]));
    for (const p of snap.pins) {
      const wp = m.get(p.id);
      if (wp) p.world_pos = wp;
    }
  }
  if (delta.forces?.length && snap.forces?.length) {
    const m = new Map(delta.forces.map((f) => [f[0], f]));
    for (const f of snap.forces) {
      const u = m.get(f.id);
      if (u) { f.start_world = u[1]; f.vec_world = u[2]; }
    }
  }
  if (delta.circuits?.length) {
    snap.circuits = delta.circuits;
  }
  if (delta.electric_devices?.length && snap.electric_devices?.length) {
    const m = new Map(delta.electric_devices.map((d) => [d[0], d]));
    for (const d of snap.electric_devices) {
      const u = m.get(d.id);
      if (u) { d.world_pos = u[1]; d.power = u[2]; }
    }
  }

  if (historyData) {
    historyData.energies.push({
      t: delta.sim_time,
      ek: delta.energy.ek,
      ep: delta.energy.ep_grav,
      ee: delta.energy.ep_elastic,
      etot: delta.energy.total,
    });
    if (historyData.energies.length > 600) historyData.energies.shift();
    if (delta.graph_body_id && delta.graph_sample) {
      const k = String(delta.graph_body_id);
      if (!historyData.bodies[k]) historyData.bodies[k] = [];
      const arr = historyData.bodies[k];
      arr.push(delta.graph_sample);
      if (arr.length > 900) arr.shift();
    }
  }
}

function fitCamera() {
  if (!snap) return;
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  const expand = (x, y, r = 0.6) => {
    minX = Math.min(minX, x - r);
    maxX = Math.max(maxX, x + r);
    minY = Math.min(minY, y - r);
    maxY = Math.max(maxY, y + r);
  };
  for (const b of snap.bodies || []) {
    if (b.label === 'Ground' && (snap.bodies.length > 1 || (snap.circuits || []).length > 0)) continue;
    if (b.polygon_world) {
      for (const [vx, vy] of b.polygon_world) expand(vx, vy, 0.25);
    } else {
      expand(b.pos[0], b.pos[1], b.shape_params?.radius || 0.6);
    }
  }
  for (const f of snap.fluids || []) expand(f.pos[0], f.pos[1], Math.max(f.width, f.height) * 0.55);
  for (const cm of snap.circuits || []) expand(cm.center[0], cm.center[1], 1.5);
  if (!Number.isFinite(minX)) {
    minX = -6; maxX = 6; minY = -1; maxY = 5;
  }
  cam.cx = (minX + maxX) * 0.5;
  cam.cy = (minY + maxY) * 0.5;
  const availW = Math.max(320, window.innerWidth - 430);
  const availH = Math.max(240, window.innerHeight - 160);
  const spanX = Math.max(4, maxX - minX + 2.4);
  const spanY = Math.max(3, maxY - minY + 2.0);
  cam.ppm = Math.max(18, Math.min(140, Math.min(availW / spanX, availH / spanY)));
  wakeLoop();
}

function applyTheme(slug, persist = true) {
  document.documentElement.setAttribute('data-theme', slug);
  refreshThemePalette();
  $('sel-theme').value = slug;
  if (persist) localStorage.setItem('rusted_physics_theme', slug);
  invoke('set_theme_cmd', { theme: slug }).catch(() => {});
  wakeLoop();
}

function renderDock() {
  const dock = $('left-dock');
  dock.innerHTML = '';
  for (const t of TOOLS) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'tool-btn' + (t.id === activeTool ? ' active' : '');
    b.title = `${t.label} (${t.key})`;
    b.innerHTML = `<svg class="tool-ico" viewBox="0 0 20 20">${t.svg}</svg><span>${t.label}</span>`;
    b.addEventListener('click', () => setTool(t.id));
    dock.appendChild(b);
  }
}

function setTool(id) {
  activeTool = id;
  draft = null;
  renderDock();
  renderDraftPill();
  wakeLoop();
}

function renderDraftPill() {
  const pill = $('draft-pill');
  pill.innerHTML = '';
  let show = false;
  if (activeTool === 'Polygon') {
    show = true;
    pill.innerHTML = `
      <span style="font-weight:700;color:var(--rust)">Polygon:</span>
      <select id="opt-poly" class="sm">
        <option value="free">Free Vertices</option>
        <option value="5">Pentagon (5)</option>
        <option value="6">Hexagon (6)</option>
        <option value="star">5-Star</option>
        <option value="lbracket">L-Bracket</option>
      </select>
      <button id="opt-poly-static" class="gbtn ${toolOpts.polyStatic ? 'active' : ''}">${toolOpts.polyStatic ? 'Static' : 'Dynamic'}</button>
      ${draft?.kind === 'poly' ? '<button id="btn-finish-poly" class="gbtn btn-rust">✓ Close Polygon</button>' : ''}
    `;
  } else if (activeTool === 'Cogwheel') {
    show = true;
    pill.innerHTML = `
      <span style="font-weight:700;color:var(--rust)">Cogwheel Teeth:</span>
      <input id="opt-cog-teeth" class="ginput" style="width:62px" type="number" min="4" max="64" value="${toolOpts.cogTeeth}"/>
      <span class="prop-val">4..64</span>
    `;
  } else if (activeTool === 'Wheel') {
    show = true;
    pill.innerHTML = `
      <span style="font-weight:700;color:var(--rust)">Tire Grip:</span>
      <select id="opt-wheel-grip" class="sm">
        <option value="0.08">Drift (0.08)</option>
        <option value="0.45">Wet (0.45)</option>
        <option value="1.0">Road (1.00)</option>
        <option value="1.6">Sport (1.60)</option>
        <option value="2.4">Off-Road (2.40)</option>
      </select>
    `;
  } else if (activeTool === 'Electric') {
    show = true;
    pill.innerHTML = `
      <span style="font-weight:700;color:var(--rust)">Device:</span>
      <select id="opt-elec-mode" class="sm">
        <option value="Motor">Motor (M)</option>
        <option value="Light">Lamp (L)</option>
        <option value="Pump">Fluid Pump (P)</option>
        <option value="Electromagnet">Magnet (B)</option>
        <option value="Dynamo">Dynamo (G)</option>
      </select>
    `;
  } else if ((activeTool === 'Cable' || activeTool === 'Belt') && draft?.pts?.length) {
    show = true;
    pill.innerHTML = `
      <span style="font-weight:700;color:var(--rust)">${activeTool}: ${draft.pts.length} pt(s)</span>
      <button id="btn-finish-chain" class="gbtn btn-rust">✓ Finish ${activeTool}</button>
      <button id="btn-cancel-chain" class="gbtn">Cancel</button>
    `;
  }

  pill.classList.toggle('hidden', !show);
  if (!show) return;

  const polySel = $('opt-poly');
  if (polySel) {
    polySel.value = toolOpts.polyMode;
    mountLiquidSelect(polySel);
    polySel.addEventListener('change', () => { toolOpts.polyMode = polySel.value; draft = null; wakeLoop(); });
  }
  const polySt = $('opt-poly-static');
  if (polySt) {
    polySt.addEventListener('click', () => {
      toolOpts.polyStatic = !toolOpts.polyStatic;
      renderDraftPill();
    });
  }
  const finPoly = $('btn-finish-poly');
  if (finPoly) {
    finPoly.addEventListener('click', async () => {
      if (draft?.pts?.length >= 3) {
        snap = await invoke('create_shape_cmd', {
          kind: 'polygon', x0: 0, y0: 0, x1: 0, y1: 0, pts: draft.pts,
          options: { is_static: toolOpts.polyStatic },
        });
        draft = null;
        renderDraftPill();
        syncUiFromSnap();
      }
    });
  }
  const cogInp = $('opt-cog-teeth');
  if (cogInp) {
    cogInp.addEventListener('change', () => {
      toolOpts.cogTeeth = Math.max(4, Math.min(64, Math.round(Number(cogInp.value) || 12)));
      cogInp.value = String(toolOpts.cogTeeth);
    });
  }
  const gripSel = $('opt-wheel-grip');
  if (gripSel) {
    gripSel.value = String(toolOpts.wheelGrip);
    mountLiquidSelect(gripSel);
    gripSel.addEventListener('change', () => { toolOpts.wheelGrip = Number(gripSel.value) || 1.0; });
  }
  const elecSel = $('opt-elec-mode');
  if (elecSel) {
    elecSel.value = toolOpts.electricMode;
    mountLiquidSelect(elecSel);
    elecSel.addEventListener('change', () => { toolOpts.electricMode = elecSel.value; });
  }
  const finChain = $('btn-finish-chain');
  if (finChain) finChain.addEventListener('click', () => finalizeChainDraft());
  const canChain = $('btn-cancel-chain');
  if (canChain) canChain.addEventListener('click', () => { draft = null; renderDraftPill(); wakeLoop(); });
}

async function finalizeChainDraft() {
  if (!draft || draft.pts.length < 2) {
    draft = null;
    renderDraftPill();
    wakeLoop();
    return;
  }
  snap = await invoke('create_link_cmd', {
    kind: activeTool,
    x0: draft.pts[0][0],
    y0: draft.pts[0][1],
    x1: draft.pts[draft.pts.length - 1][0],
    y1: draft.pts[draft.pts.length - 1][1],
    pts: draft.pts,
  });
  draft = null;
  renderDraftPill();
  syncUiFromSnap();
}

function updateLiveReadouts(force = false) {
  if (!snap) return;
  const now = performance.now();
  if (!force && now - lastHudUpdateMs < 90) return;
  lastHudUpdateMs = now;

  $('hud-stats').textContent = `t = ${snap.sim_time.toFixed(2)} s · Etot = ${snap.energy.total.toFixed(2)} J · ${snap.bodies.length} bodies`;

  if (rightTab === 'formulas') {
    const box = $('live-form-energy');
    if (box) {
      const e = snap.energy;
      box.innerHTML =
        `Ek = ½mv² + ½Iω² = ${e.ek.toFixed(3)} J<br/>` +
        `Ep = mgy         = ${e.ep_grav.toFixed(3)} J<br/>` +
        `Ee = ½k(Δx)²     = ${e.ep_elastic.toFixed(3)} J<br/>` +
        `Etot             = ${e.total.toFixed(3)} J<br/>` +
        `W_nc = E − E0    = ${e.w_nc >= 0 ? '+' : ''}${e.w_nc.toFixed(3)} J`;
    }
    const selB = snap.selection?.kind === 'Body' ? bodyById.get(snap.selection.id) : null;
    const fBody = $('live-form-body');
    const fWdTitle = $('live-form-wd-title');
    const fWdBox = $('live-form-wd');
    if (selB && fBody) {
      const g = snap.settings.gravity;
      const gMag = selB.mass * g;
      const spd = Math.hypot(selB.vel[0], selB.vel[1]);
      fBody.innerHTML =
        `Weight   G = mg   = ${gMag.toFixed(3)} N<br/>` +
        `Area     A        = ${selB.area.toFixed(3)} m²<br/>` +
        `Density  ρ = m/A  = ${selB.density.toFixed(3)} kg/m²<br/>` +
        `Inertia  I        = ${selB.inertia.toFixed(4)} kg·m²<br/>` +
        `Momentum |p| = mv = ${(selB.mass * spd).toFixed(3)} kg·m/s`;
      if (!selB.is_static && fWdTitle && fWdBox) {
        if (selB.weight_decomp) {
          const wd = selB.weight_decomp;
          const gn = Math.hypot(wd.normal[0], wd.normal[1]);
          const gt = Math.hypot(wd.tangential[0], wd.tangential[1]);
          fWdTitle.textContent = `Weight Decomposition (α = ${wd.alpha_deg.toFixed(1)}°)`;
          fWdBox.innerHTML =
            `G = Gn + Gt  (G² = Gn² + Gt²)<br/>` +
            `Gt = mg sin α = ${gt.toFixed(2)} N<br/>` +
            `Gn = mg cos α = ${gn.toFixed(2)} N<br/>` +
            `Ff,max = μs Gn = ${(selB.mu_s * gn).toFixed(2)} N`;
        } else {
          fWdTitle.textContent = 'Weight Decomposition (α = 0.0°)';
          fWdBox.innerHTML = `Gt = mg sin 0° = 0.00 N<br/>Gn = mg cos 0° = ${gMag.toFixed(2)} N`;
        }
      }
    }
    return;
  }

  if (rightTab === 'inspector' && snap.selection?.kind === 'Body') {
    const b = bodyById.get(snap.selection.id);
    if (!b) return;
    const mag = (v) => Math.hypot(v[0], v[1]).toFixed(2);
    const vEl = $('live-v');
    if (vEl) vEl.textContent = `${Math.hypot(b.vel[0], b.vel[1]).toFixed(3)} m/s`;
    const aEl = $('live-a');
    if (aEl) aEl.textContent = `${Math.hypot(b.telem.accel[0], b.telem.accel[1]).toFixed(3)} m/s²`;
    const gEl = $('live-g');
    if (gEl) gEl.textContent = `${mag(b.telem.gravity)} N`;
    const nftEl = $('live-nft');
    if (nftEl) nftEl.textContent = `${mag(b.telem.normal)} / ${mag(b.telem.friction)} / ${mag(b.telem.tension)} N`;
    const fnetEl = $('live-fnet');
    if (fnetEl) fnetEl.textContent = `${mag(b.telem.net)} N`;

    const gtLbl = $('live-gt-lbl');
    const gtVal = $('live-gt-val');
    const gnRow = $('live-gn-row');
    const gnLbl = $('live-gn-lbl');
    const gnVal = $('live-gn-val');
    if (gtLbl && gtVal && gnRow && gnLbl && gnVal) {
      if (b.weight_decomp) {
        gtLbl.textContent = `Gt (sin ${b.weight_decomp.alpha_deg.toFixed(1)}°)`;
        gtVal.textContent = `${mag(b.weight_decomp.tangential)} N`;
        gnRow.classList.remove('hidden');
        gnLbl.textContent = `Gn (cos ${b.weight_decomp.alpha_deg.toFixed(1)}°)`;
        gnVal.textContent = `${mag(b.weight_decomp.normal)} N`;
      } else {
        gtLbl.textContent = 'Gt / Gn (α = 0°)';
        gtVal.textContent = `0.00 / ${mag(b.telem.gravity)} N`;
        gnRow.classList.add('hidden');
      }
    }
  }
}

function renderRightDrawer() {
  const body = $('drawer-body');
  if (!snap) return;

  if (rightTab === 'outliner') {
    let html = `<div class="card"><div class="card-title"><span>Bodies (${snap.bodies.length})</span></div>`;
    for (const b of snap.bodies) {
      const act = snap.selection?.kind === 'Body' && snap.selection.id === b.id;
      html += `<button class="outliner-item ${act ? 'active' : ''}" data-sel-kind="Body" data-sel-id="${b.id}"><span>${b.is_static ? '⚓' : '●'} ${esc(b.label)}</span><span class="prop-val">${esc(b.shape_kind)}</span></button>`;
    }
    html += `</div>`;
    if (snap.fluids.length || snap.circuits.length || snap.electric_devices.length) {
      html += `<div class="card"><div class="card-title"><span>Systems & Fluids</span></div>`;
      for (const f of snap.fluids) {
        const act = snap.selection?.kind === 'Fluid' && snap.selection.id === f.id;
        html += `<button class="outliner-item ${act ? 'active' : ''}" data-sel-kind="Fluid" data-sel-id="${f.id}"><span>≈ ${esc(f.label)}</span><span class="prop-val">ρ=${f.density.toFixed(1)}</span></button>`;
      }
      for (const cm of snap.circuits) {
        const act = snap.selection?.kind === 'Circuit' && snap.selection.id === cm.id;
        html += `<button class="outliner-item ${act ? 'active' : ''}" data-sel-kind="Circuit" data-sel-id="${cm.id}"><span>⚡ ${esc(cm.label)}</span><span class="prop-val">${cm.total_power_w.toFixed(1)}W</span></button>`;
      }
      for (const d of snap.electric_devices) {
        const act = snap.selection?.kind === 'ElectricDevice' && snap.selection.id === d.id;
        html += `<button class="outliner-item ${act ? 'active' : ''}" data-sel-kind="ElectricDevice" data-sel-id="${d.id}"><span>⚙ ${esc(d.label)}</span><span class="prop-val">${esc(d.kind)}</span></button>`;
      }
      html += `</div>`;
    }
    const links = [
      ...snap.springs.map((s) => ['Spring', s.id, `${s.label} (k=${s.k.toFixed(0)})`]),
      ...snap.cables.map((c) => ['Cable', c.id, `${c.label} (${c.length.toFixed(2)}m)`]),
      ...snap.belts.map((b) => ['Belt', b.id, `${b.label} (${b.current_length.toFixed(2)}m)`]),
      ...snap.rods.map((r) => ['Rod', r.id, `${r.label} (${r.length.toFixed(2)}m)`]),
      ...snap.pins.map((p) => ['Pin', p.id, `${p.label}${p.motor_enabled ? ' (Motor)' : ''}`]),
      ...snap.forces.map((f) => ['Force', f.id, `${f.label} (${f.magnitude.toFixed(1)}N)`]),
    ];
    if (links.length) {
      html += `<div class="card"><div class="card-title"><span>Constraints & Forces (${links.length})</span></div>`;
      for (const [k, id, lbl] of links) {
        const act = snap.selection?.kind === k && snap.selection.id === id;
        html += `<button class="outliner-item ${act ? 'active' : ''}" data-sel-kind="${k}" data-sel-id="${id}"><span>${esc(lbl)}</span><span class="prop-val">${k}</span></button>`;
      }
      html += `</div>`;
    }
    body.innerHTML = html;
    body.querySelectorAll('[data-sel-kind]').forEach((btn) => {
      btn.addEventListener('click', async () => {
        snap = await invoke('select_item_cmd', {
          selection: { kind: btn.dataset.selKind, id: Number(btn.dataset.selId) },
        });
        syncUiFromSnap();
      });
    });
    return;
  }

  if (rightTab === 'formulas') {
    const selB = snap.selection?.kind === 'Body' ? bodyById.get(snap.selection.id) : null;
    let html = `
      <div class="card">
        <div class="card-title"><span>Conservation of Energy</span></div>
        <div id="live-form-energy" class="mono-box"></div>
      </div>
    `;
    if (selB) {
      html += `
        <div class="card">
          <div class="card-title"><span>Selected: ${esc(selB.label)}</span></div>
          <div id="live-form-body" class="mono-box"></div>
        </div>
      `;
      if (!selB.is_static) {
        html += `
          <div class="card">
            <div class="card-title"><span id="live-form-wd-title">Weight Decomposition</span></div>
            <div id="live-form-wd" class="mono-box"></div>
          </div>
        `;
      }
    }
    body.innerHTML = html;
    updateLiveReadouts(true);
    return;
  }

  if (rightTab === 'world' || !snap.selection) {
    const s = snap.settings;
    body.innerHTML = `
      <div class="card">
        <div class="card-title"><span>World Physics Settings</span></div>
        <div class="prop-row"><label>Gravity g (m/s²)</label><input id="w-grav" class="ginput" type="number" step="0.1" value="${s.gravity.toFixed(2)}"/></div>
        <div class="bar-group">
          <button class="gbtn" data-g="9.81">Earth</button>
          <button class="gbtn" data-g="1.62">Moon</button>
          <button class="gbtn" data-g="3.72">Mars</button>
          <button class="gbtn" data-g="0">0g</button>
        </div>
        <div class="prop-row"><label>Air drag</label><input id="w-drag" class="ginput" type="number" step="0.02" value="${s.air_drag.toFixed(3)}"/></div>
        <div class="prop-row"><label>Substeps / 60Hz</label><input id="w-sub" class="ginput" type="number" min="1" max="128" step="1" value="${s.substeps}"/></div>
        <div class="prop-row"><label>Default Density</label><input id="w-rho" class="ginput" type="number" step="0.5" value="${s.default_density.toFixed(2)}"/></div>
        <div class="prop-row"><label>Time Scale</label><input id="w-spd" class="ginput" type="number" step="0.25" min="0.1" max="3" value="${snap.sim_speed.toFixed(2)}"/></div>
      </div>
      <div class="card">
        <div class="card-title"><span>Visuals & Weight Decomposition</span></div>
        <label class="prop-row"><span style="color:var(--text-sec)">Weight Decomposition (Gt, Gn)</span><input id="w-wd" type="checkbox" ${view.decompose_gravity ? 'checked' : ''}/></label>
        <label class="prop-row"><span style="color:var(--text-sec)">Free-Body Vectors (FBD)</span><input id="w-fbd" type="checkbox" ${view.show_fbd ? 'checked' : ''}/></label>
        <label class="prop-row"><span style="color:var(--text-sec)">Numeric Labels (N)</span><input id="w-lbl" type="checkbox" ${view.show_fbd_labels ? 'checked' : ''}/></label>
        <div class="mono-box">
          <span style="color:#ef4444">G   Weight (mg)</span><br/>
          <span style="color:#f472b6">Gn  Weight normal (mg cos α)</span><br/>
          <span style="color:#fb923c">Gt  Weight tangential (mg sin α)</span><br/>
          <span style="color:#22c55e">N   Normal contact</span> · <span style="color:#f59e0b">Ff Friction</span><br/>
          <span style="color:#a855f7">T   Cable tension</span> · <span style="color:#d946ef">Fe Spring</span>
        </div>
      </div>
      <div class="card">
        <div class="card-title"><span>Scene Actions</span></div>
        <div class="bar-group">
          <button id="w-clear" class="gbtn btn-danger">Clear Scene</button>
          <button id="w-update-check" class="gbtn">Check Updates</button>
        </div>
      </div>
    `;
    const pushWorld = () => invoke('set_sim_settings_cmd', {
      gravity: Number($('w-grav').value),
      airDrag: Number($('w-drag').value),
      substeps: Math.max(1, Math.round(Number($('w-sub').value) || 8)),
      defaultDensity: Number($('w-rho').value),
      simSpeed: Number($('w-spd').value),
    }).then((ns) => { snap = ns; syncUiFromSnap(); });
    ['w-grav', 'w-drag', 'w-sub', 'w-rho', 'w-spd'].forEach((id) => $(id).addEventListener('change', pushWorld));
    body.querySelectorAll('[data-g]').forEach((b) => b.addEventListener('click', () => { $('w-grav').value = b.dataset.g; pushWorld(); }));
    $('w-wd').addEventListener('change', () => { view.decompose_gravity = $('w-wd').checked; syncViewButtons(); wakeLoop(); });
    $('w-fbd').addEventListener('change', () => { view.show_fbd = $('w-fbd').checked; syncViewButtons(); wakeLoop(); });
    $('w-lbl').addEventListener('change', () => { view.show_fbd_labels = $('w-lbl').checked; syncViewButtons(); wakeLoop(); });
    $('w-clear').addEventListener('click', async () => { snap = await invoke('clear_scene_cmd'); resetTrailsFromSnap(); syncUiFromSnap(); fitCamera(); });
    $('w-update-check').addEventListener('click', () => checkUpdates(true));
    return;
  }

  // Selected Item Inspector.
  const sel = snap.selection;
  if (sel.kind === 'Body') {
    const b = bodyById.get(sel.id);
    if (!b) return;
    let shapeControls = '';
    if (b.shape_kind === 'Cogwheel') {
      shapeControls = `<div class="prop-row"><label>Cog Teeth</label><div class="bar-group"><button id="b-tdec" class="gbtn">−</button><span class="prop-val">${b.shape_params.teeth}</span><button id="b-tinc" class="gbtn">+</button></div></div>`;
    } else if (b.shape_kind === 'Wheel') {
      shapeControls = `<div class="prop-row"><label>Tire Grip</label><input id="b-grip" class="ginput" type="number" step="0.1" min="0" max="2.5" value="${b.shape_params.grip.toFixed(2)}"/></div>`;
    } else if (b.shape_kind === 'Pulley') {
      shapeControls = `<div class="bar-group"><button id="b-pul-mot" class="gbtn btn-rust">⚙ Add / Edit Motor</button><button id="b-pul-belt" class="gbtn">➰ Connect Belt</button></div>`;
    }

    body.innerHTML = `
      <div class="card">
        <div class="card-title"><span>Body: ${esc(b.label)}</span><div class="bar-group"><button id="b-dup" class="gbtn">Copy</button><button id="b-del" class="gbtn btn-danger">Del</button></div></div>
        <div class="prop-row"><label>Label</label><input id="b-lbl" class="ginput wide" type="text" value="${esc(b.label)}"/></div>
        <div class="prop-row"><label>Static (Anchored)</label><input id="b-static" type="checkbox" ${b.is_static ? 'checked' : ''}/></div>
        <div class="prop-row"><label>Lock Rotation</label><input id="b-lockr" type="checkbox" ${b.lock_rotation ? 'checked' : ''}/></div>
        <div class="prop-row"><label>Mass (kg)</label><input id="b-mass" class="ginput" type="number" step="0.2" min="0.05" value="${b.mass.toFixed(2)}"/></div>
        <div class="prop-row"><label>Density ρ (kg/m²)</label><input id="b-rho" class="ginput" type="number" step="0.2" min="0.05" value="${b.density.toFixed(2)}"/></div>
        <div class="prop-row"><label>Angle (deg)</label><input id="b-ang" class="ginput" type="number" step="5" value="${((b.angle * 180) / Math.PI).toFixed(1)}"/></div>
        <div class="prop-row"><label>Friction μs / μk</label><div class="bar-group"><input id="b-mus" class="ginput" style="width:52px" type="number" step="0.05" value="${b.mu_s.toFixed(2)}"/><input id="b-muk" class="ginput" style="width:52px" type="number" step="0.05" value="${b.mu_k.toFixed(2)}"/></div></div>
        <div class="prop-row"><label>Restitution e</label><input id="b-rest" class="ginput" type="number" step="0.05" min="0" max="1" value="${b.restitution.toFixed(2)}"/></div>
        ${shapeControls}
      </div>
      <div class="card">
        <div class="card-title"><span>Live Forces & Kinematics</span></div>
        <div class="prop-row"><label>|v|</label><span id="live-v" class="prop-val"></span></div>
        <div class="prop-row"><label>|a|</label><span id="live-a" class="prop-val"></span></div>
        <div class="prop-row"><label>G (Weight)</label><span id="live-g" class="prop-val"></span></div>
        ${!b.is_static ? `
          <div class="prop-row"><label id="live-gt-lbl">Gt</label><span id="live-gt-val" class="prop-val"></span></div>
          <div id="live-gn-row" class="prop-row"><label id="live-gn-lbl">Gn</label><span id="live-gn-val" class="prop-val"></span></div>
        ` : ''}
        <div class="prop-row"><label>N / Ff / T</label><span id="live-nft" class="prop-val"></span></div>
        <div class="prop-row"><label>F_net</label><span id="live-fnet" class="prop-val"></span></div>
        ${!b.is_static ? `<label class="prop-row"><span style="color:var(--text-sec)">Show Weight Decomposition (Gt / Gn)</span><input id="b-wd-chk" type="checkbox" ${view.decompose_gravity ? 'checked' : ''}/></label>` : ''}
      </div>
    `;
    updateLiveReadouts(true);
    const patchBody = (patch) => invoke('update_selected_cmd', { patch }).then((ns) => { snap = ns; syncUiFromSnap(); });
    $('b-lbl').addEventListener('change', () => patchBody({ label: $('b-lbl').value }));
    $('b-static').addEventListener('change', () => patchBody({ is_static: $('b-static').checked }));
    $('b-lockr').addEventListener('change', () => patchBody({ lock_rotation: $('b-lockr').checked }));
    $('b-mass').addEventListener('change', () => patchBody({ mass: Number($('b-mass').value) }));
    $('b-rho').addEventListener('change', () => patchBody({ density: Number($('b-rho').value) }));
    $('b-ang').addEventListener('change', () => patchBody({ angle_deg: Number($('b-ang').value) }));
    $('b-mus').addEventListener('change', () => patchBody({ mu_s: Number($('b-mus').value) }));
    $('b-muk').addEventListener('change', () => patchBody({ mu_k: Number($('b-muk').value) }));
    $('b-rest').addEventListener('change', () => patchBody({ restitution: Number($('b-rest').value) }));
    $('b-dup').addEventListener('click', () => invoke('duplicate_selected_cmd').then((ns) => { snap = ns; resetTrailsFromSnap(); syncUiFromSnap(); }));
    $('b-del').addEventListener('click', () => deleteSelected());
    $('b-wd-chk')?.addEventListener('change', () => { view.decompose_gravity = $('b-wd-chk').checked; syncViewButtons(); wakeLoop(); });
    $('b-tdec')?.addEventListener('click', () => patchBody({ teeth: Math.max(4, b.shape_params.teeth - 1) }));
    $('b-tinc')?.addEventListener('click', () => patchBody({ teeth: Math.min(64, b.shape_params.teeth + 1) }));
    $('b-grip')?.addEventListener('change', () => patchBody({ grip: Number($('b-grip').value) }));
    $('b-pul-mot')?.addEventListener('click', () => invoke('pulley_quick_drive_cmd', { id: b.id, mode: 'motor' }).then((ns) => { snap = ns; syncUiFromSnap(); }));
    $('b-pul-belt')?.addEventListener('click', () => {
      invoke('pulley_quick_drive_cmd', { id: b.id, mode: 'belt' }).then((ns) => { snap = ns; setTool('Belt'); syncUiFromSnap(); showToast('Pulley Belt Connector ready — click next wheel/pulley'); });
    });
    return;
  }

  const patchSel = (patch) => invoke('update_selected_cmd', { patch }).then((ns) => { snap = ns; syncUiFromSnap(); });
  if (sel.kind === 'Pin') {
    const p = snap.pins.find((x) => x.id === sel.id);
    if (!p) return;
    body.innerHTML = `<div class="card"><div class="card-title"><span>Pin Joint: ${esc(p.label)}</span><button id="s-del" class="gbtn btn-danger">Del</button></div>
      <label class="prop-row"><span>Enable Motor</span><input id="p-mot" type="checkbox" ${p.motor_enabled ? 'checked' : ''}/></label>
      <div class="prop-row"><label>Target ω (rad/s)</label><input id="p-spd" class="ginput" type="number" step="0.5" value="${p.motor_speed.toFixed(2)}"/></div>
      <div class="prop-row"><label>Max Torque (N·m)</label><input id="p-trq" class="ginput" type="number" step="5" value="${p.max_motor_torque.toFixed(1)}"/></div>
    </div>`;
    $('p-mot').addEventListener('change', () => patchSel({ motor_enabled: $('p-mot').checked }));
    $('p-spd').addEventListener('change', () => patchSel({ motor_speed: Number($('p-spd').value) }));
    $('p-trq').addEventListener('change', () => patchSel({ max_motor_torque: Number($('p-trq').value) }));
    $('s-del').addEventListener('click', deleteSelected);
  } else if (sel.kind === 'Spring') {
    const s = snap.springs.find((x) => x.id === sel.id);
    if (!s) return;
    body.innerHTML = `<div class="card"><div class="card-title"><span>Spring: ${esc(s.label)}</span><button id="s-del" class="gbtn btn-danger">Del</button></div>
      <div class="prop-row"><label>Stiffness k (N/m)</label><input id="sp-k" class="ginput" type="number" step="5" value="${s.k.toFixed(1)}"/></div>
      <div class="prop-row"><label>Rest L0 (m)</label><input id="sp-l0" class="ginput" type="number" step="0.1" value="${s.rest_length.toFixed(3)}"/></div>
      <div class="prop-row"><label>Damping c</label><input id="sp-d" class="ginput" type="number" step="0.2" value="${s.damping.toFixed(2)}"/></div>
    </div>`;
    $('sp-k').addEventListener('change', () => patchSel({ k: Number($('sp-k').value) }));
    $('sp-l0').addEventListener('change', () => patchSel({ rest_length: Number($('sp-l0').value) }));
    $('sp-d').addEventListener('change', () => patchSel({ damping: Number($('sp-d').value) }));
    $('s-del').addEventListener('click', deleteSelected);
  } else if (sel.kind === 'Force') {
    const f = snap.forces.find((x) => x.id === sel.id);
    if (!f) return;
    body.innerHTML = `<div class="card"><div class="card-title"><span>Applied Force: ${esc(f.label)}</span><button id="s-del" class="gbtn btn-danger">Del</button></div>
      <div class="prop-row"><label>Magnitude (N)</label><input id="f-mag" class="ginput" type="number" step="1" value="${f.magnitude.toFixed(2)}"/></div>
      <div class="prop-row"><label>Angle (deg)</label><input id="f-ang" class="ginput" type="number" step="5" value="${f.angle_deg.toFixed(1)}"/></div>
      <div class="prop-row"><label>Harmonic f (Hz)</label><input id="f-hz" class="ginput" type="number" step="0.1" value="${f.frequency_hz.toFixed(2)}"/></div>
    </div>`;
    $('f-mag').addEventListener('change', () => patchSel({ magnitude: Number($('f-mag').value) }));
    $('f-ang').addEventListener('change', () => patchSel({ angle_deg: Number($('f-ang').value) }));
    $('f-hz').addEventListener('change', () => patchSel({ frequency_hz: Number($('f-hz').value) }));
    $('s-del').addEventListener('click', deleteSelected);
  } else if (sel.kind === 'Fluid') {
    const f = snap.fluids.find((x) => x.id === sel.id);
    if (!f) return;
    body.innerHTML = `<div class="card"><div class="card-title"><span>Fluid: ${esc(f.label)}</span><button id="s-del" class="gbtn btn-danger">Del</button></div>
      <div class="prop-row"><label>Density ρ</label><input id="fl-rho" class="ginput" type="number" step="0.2" value="${f.density.toFixed(2)}"/></div>
      <div class="prop-row"><label>Linear Drag</label><input id="fl-drg" class="ginput" type="number" step="0.2" value="${f.drag.toFixed(2)}"/></div>
    </div>`;
    $('fl-rho').addEventListener('change', () => patchSel({ density: Number($('fl-rho').value) }));
    $('fl-drg').addEventListener('change', () => patchSel({ drag: Number($('fl-drg').value) }));
    $('s-del').addEventListener('click', deleteSelected);
  } else if (sel.kind === 'Circuit') {
    const cm = snap.circuits.find((x) => x.id === sel.id);
    if (!cm) return;
    body.innerHTML = `<div class="card"><div class="card-title"><span>Circuit Box: ${esc(cm.label)}</span><button id="s-del" class="gbtn btn-danger">Del</button></div>
      <div class="mono-box">Output Power: ${cm.total_power_w.toFixed(2)} W</div>
      <button id="cm-edit" class="gbtn btn-rust">⚡ Open in Circuit Lab</button>
    </div>`;
    $('cm-edit').addEventListener('click', async () => {
      clab.state = await invoke('circuit_edit_module_cmd', { moduleId: cm.id });
      setWorkspace('circuit');
    });
    $('s-del').addEventListener('click', deleteSelected);
  } else {
    body.innerHTML = `<div class="card"><div class="card-title"><span>${esc(sel.kind)} #${sel.id}</span><button id="s-del" class="gbtn btn-danger">Delete</button></div></div>`;
    $('s-del').addEventListener('click', deleteSelected);
  }
}

async function deleteSelected() {
  snap = await invoke('delete_selected_cmd');
  syncUiFromSnap();
}

function syncViewButtons() {
  document.querySelectorAll('#view-pill [data-view]').forEach((b) => {
    b.classList.toggle('active', Boolean(view[b.dataset.view]));
  });
}

function syncUiFromSnap() {
  if (!snap) return;
  rebuildLookupMaps();
  const playBtn = $('btn-play');
  playBtn.textContent = snap.playing ? '⏸ Pause' : '▶ Play';
  playBtn.classList.toggle('btn-emerald', !snap.playing);
  playBtn.classList.toggle('btn-rust', snap.playing);
  $('btn-undo').disabled = !snap.can_undo;
  $('btn-redo').disabled = !snap.can_redo;
  renderRightDrawer();
  updateLiveReadouts(true);
  wakeLoop();
}

function setWorkspace(ws) {
  workspace = ws;
  document.querySelectorAll('#seg-workspace button').forEach((b) => b.classList.toggle('active', b.dataset.ws === ws));
  const isClab = ws === 'circuit';
  clab.active = isClab;
  $('circuit-stage').classList.toggle('hidden', !isClab);
  $('left-dock').classList.toggle('hidden', isClab);
  $('right-drawer').classList.toggle('hidden', isClab);
  $('view-pill').classList.toggle('hidden', isClab);
  $('hud-stats').classList.toggle('hidden', isClab);
  if (isClab) clab.refresh().then(wakeLoop);
  else wakeLoop();
}

async function checkUpdates(manual = false) {
  try {
    const res = await invoke('check_updates_cmd');
    const btn = $('btn-update');
    if (res?.available) {
      btn.classList.remove('hidden');
      btn.textContent = `⬇ v${res.available.version}`;
      btn.classList.add('btn-rust');
      btn.onclick = async () => {
        showToast('Downloading update...');
        await invoke('install_update_cmd');
      };
    } else if (manual) {
      showToast(`Up to date (${snap?.version || '0.14.2'})`);
    }
  } catch (err) {
    if (manual) showToast(String(err));
  }
}

function updateCanvasRect() {
  const r = $('sim-canvas').getBoundingClientRect();
  simRect = { left: r.left, top: r.top, w: Math.max(100, r.width), h: Math.max(100, r.height) };
}

function bindCanvasEvents() {
  const canvas = $('sim-canvas');
  updateCanvasRect();
  window.addEventListener('resize', () => { updateCanvasRect(); wakeLoop(); });
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());

  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    const sx = e.clientX - simRect.left;
    const sy = e.clientY - simRect.top;
    const [wx0, wy0] = screenToWorld(sx, sy, cam, simRect.w, simRect.h);
    const factor = e.deltaY < 0 ? 1.12 : 0.89;
    cam.ppm = Math.max(12, Math.min(240, cam.ppm * factor));
    const [wx1, wy1] = screenToWorld(sx, sy, cam, simRect.w, simRect.h);
    cam.cx += wx0 - wx1;
    cam.cy += wy0 - wy1;
    wakeLoop();
  }, { passive: false });

  canvas.addEventListener('mousedown', async (e) => {
    const sx = e.clientX - simRect.left;
    const sy = e.clientY - simRect.top;
    const [wx, wy] = screenToWorld(sx, sy, cam, simRect.w, simRect.h);
    const swx = snapCoord(wx);
    const swy = snapCoord(wy);

    if (e.button === 1 || e.button === 2) {
      dragAction = { kind: 'pan', x: e.clientX, y: e.clientY, cx: cam.cx, cy: cam.cy };
      wakeLoop();
      return;
    }

    if (activeTool === 'Select') {
      const hit = await invoke('hit_test_cmd', { wx, wy, ppm: cam.ppm, decomposeGravity: view.decompose_gravity });
      snap = await invoke('select_item_cmd', { selection: hit });
      syncUiFromSnap();
      if (hit?.kind === 'Body') {
        const b = bodyById.get(hit.id);
        if (b) dragAction = { kind: 'moveBody', id: b.id, dx: b.pos[0] - wx, dy: b.pos[1] - wy, committed: false };
      } else if (hit?.kind === 'Fluid') {
        const f = snap.fluids.find((x) => x.id === hit.id);
        if (f) dragAction = { kind: 'moveFluid', id: f.id, dx: f.pos[0] - wx, dy: f.pos[1] - wy, committed: false };
      } else {
        dragAction = { kind: 'pan', x: e.clientX, y: e.clientY, cx: cam.cx, cy: cam.cy };
      }
      wakeLoop();
      return;
    }

    if (activeTool === 'Measure') {
      measure = { a: [wx, wy], b: [wx, wy] };
      dragAction = { kind: 'measure' };
      wakeLoop();
      return;
    }

    if (activeTool === 'Polygon' && toolOpts.polyMode === 'free') {
      if (!draft || draft.kind !== 'poly') draft = { kind: 'poly', pts: [[swx, swy]], cursor: [swx, swy] };
      else {
        const [fx, fy] = draft.pts[0];
        if (draft.pts.length >= 3 && Math.hypot(swx - fx, swy - fy) < 14 / cam.ppm) {
          snap = await invoke('create_shape_cmd', { kind: 'polygon', x0: 0, y0: 0, x1: 0, y1: 0, pts: draft.pts, options: { is_static: toolOpts.polyStatic } });
          draft = null;
          syncUiFromSnap();
        } else {
          draft.pts.push([swx, swy]);
        }
      }
      renderDraftPill();
      wakeLoop();
      return;
    }

    if (activeTool === 'Cable' || activeTool === 'Belt') {
      if (!draft || draft.kind !== 'poly') draft = { kind: 'poly', pts: [[swx, swy]], cursor: [swx, swy] };
      else draft.pts.push([swx, swy]);
      renderDraftPill();
      wakeLoop();
      return;
    }

    if (activeTool === 'Pulley' || activeTool === 'Pin' || activeTool === 'Electric') {
      if (activeTool === 'Pulley') {
        snap = await invoke('create_shape_cmd', { kind: 'pulley', x0: swx, y0: swy, x1: swx, y1: swy, pts: [], options: {} });
      } else if (activeTool === 'Pin') {
        snap = await invoke('create_link_cmd', { kind: 'Pin', x0: swx, y0: swy, x1: swx, y1: swy, pts: [] });
      } else {
        snap = await invoke('create_electric_cmd', { mode: toolOpts.electricMode, wx: swx, wy: swy });
      }
      syncUiFromSnap();
      return;
    }

    if (['Circle', 'Cogwheel', 'Wheel'].includes(activeTool)) {
      draft = { kind: 'circle', cx: swx, cy: swy, radius: 0.45 };
      dragAction = { kind: 'draftCircle' };
    } else if (['Box', 'Ramp', 'Wall', 'Fluid', 'Polygon'].includes(activeTool)) {
      draft = { kind: 'rect', x0: swx, y0: swy, x1: swx, y1: swy };
      dragAction = { kind: 'draftRect' };
    } else if (['Spring', 'Rod', 'Force', 'Velocity'].includes(activeTool)) {
      draft = { kind: 'line', x0: swx, y0: swy, x1: swx, y1: swy };
      dragAction = { kind: 'draftLine' };
    }
    wakeLoop();
  });

  window.addEventListener('mousemove', (e) => {
    if (workspace !== 'physics') return;
    if (!dragAction && draft?.kind !== 'poly') return;

    const sx = e.clientX - simRect.left;
    const sy = e.clientY - simRect.top;
    const [wx, wy] = screenToWorld(sx, sy, cam, simRect.w, simRect.h);
    const swx = snapCoord(wx);
    const swy = snapCoord(wy);

    if (draft?.kind === 'poly') {
      draft.cursor = [swx, swy];
      wakeLoop();
    }
    if (!dragAction) return;

    if (dragAction.kind === 'pan') {
      cam.cx = dragAction.cx - (e.clientX - dragAction.x) / cam.ppm;
      cam.cy = dragAction.cy + (e.clientY - dragAction.y) / cam.ppm;
      wakeLoop();
    } else if (dragAction.kind === 'moveBody') {
      const commitUndo = !dragAction.committed;
      dragAction.committed = true;
      pendingDragMove = { cmd: 'move_body_cmd', args: { id: dragAction.id, x: wx + dragAction.dx, y: wy + dragAction.dy, commitUndo } };
      wakeLoop();
    } else if (dragAction.kind === 'moveFluid') {
      const commitUndo = !dragAction.committed;
      dragAction.committed = true;
      pendingDragMove = { cmd: 'move_fluid_cmd', args: { id: dragAction.id, x: wx + dragAction.dx, y: wy + dragAction.dy, commitUndo } };
      wakeLoop();
    } else if (dragAction.kind === 'measure') {
      measure.b = [wx, wy];
      wakeLoop();
    } else if (dragAction.kind === 'draftCircle') {
      draft.radius = Math.max(0.25, Math.hypot(swx - draft.cx, swy - draft.cy));
      wakeLoop();
    } else if (dragAction.kind === 'draftRect' || dragAction.kind === 'draftLine') {
      draft.x1 = swx;
      draft.y1 = swy;
      wakeLoop();
    }
  });

  window.addEventListener('mouseup', async () => {
    if (!dragAction) return;
    const action = dragAction;
    dragAction = null;
    if (action.kind === 'draftCircle' && draft) {
      snap = await invoke('create_shape_cmd', {
        kind: activeTool.toLowerCase(), x0: draft.cx, y0: draft.cy, x1: draft.cx + draft.radius, y1: draft.cy, pts: [],
        options: { radius: draft.radius, teeth: toolOpts.cogTeeth, grip: toolOpts.wheelGrip },
      });
      draft = null;
      syncUiFromSnap();
    } else if (action.kind === 'draftRect' && draft) {
      snap = await invoke('create_shape_cmd', {
        kind: activeTool.toLowerCase(), x0: draft.x0, y0: draft.y0, x1: draft.x1, y1: draft.y1, pts: [],
        options: { poly_mode: toolOpts.polyMode, is_static: toolOpts.polyStatic },
      });
      draft = null;
      syncUiFromSnap();
    } else if (action.kind === 'draftLine' && draft) {
      snap = await invoke('create_link_cmd', {
        kind: activeTool, x0: draft.x0, y0: draft.y0, x1: draft.x1, y1: draft.y1, pts: [],
      });
      draft = null;
      syncUiFromSnap();
    }
    wakeLoop();
  });
}

async function flushDragMove() {
  if (!pendingDragMove || dragInFlight) return false;
  const msg = pendingDragMove;
  pendingDragMove = null;
  dragInFlight = true;
  try {
    snap = await invoke(msg.cmd, msg.args);
    rebuildLookupMaps();
  } finally {
    dragInFlight = false;
  }
  return true;
}

async function stepPhysicsFrame() {
  if (!snap?.playing || simStepInFlight) return false;
  simStepInFlight = true;
  try {
    const delta = await invoke('step_frame_cmd', { steps: 1 });
    applyFrameDelta(delta);
  } finally {
    simStepInFlight = false;
  }
  return true;
}

async function frameLoop(now) {
  try {
    if (workspace === 'circuit') {
      await clab.tickAndDraw(now);
      if (clab.state?.live_running || clab.dragPan || clab.dragCompId || dirtyDraw) {
        dirtyDraw = false;
        requestAnimationFrame(frameLoop);
      } else {
        loopActive = false;
      }
      return;
    }

    const dragged = await flushDragMove();
    const stepped = await stepPhysicsFrame();
    const wasDirty = dirtyDraw;
    if (dragged || stepped || wasDirty) {
      dirtyDraw = false;
      const canvas = $('sim-canvas');
      const { ctx, w, h } = setupCanvasDpr(canvas);
      drawPhysicsStage(ctx, w, h, snap, cam, view, draft, measure, trailMap);
      if (stepped || dragged) updateLiveReadouts(false);
      if (graphsOpen && (wasDirty || now - lastGraphMs >= 66)) {
        lastGraphMs = now;
        const gc = setupCanvasDpr($('graphs-canvas'), 120);
        const selB = snap?.selection?.kind === 'Body' ? snap.selection.id : snap?.bodies?.find((b) => !b.is_static)?.id;
        drawTelemetryPlot(gc.ctx, gc.w, gc.h, historyData, graphChan, selB);
      }
    }

    if (snap?.playing || dirtyDraw || pendingDragMove || dragAction?.kind === 'pan' || dragAction?.kind === 'measure') {
      requestAnimationFrame(frameLoop);
    } else {
      loopActive = false;
    }
  } catch (err) {
    console.error('frameLoop error:', err);
    loopActive = false;
  }
}

async function boot() {
  clab = new CircuitLabController({
    canvas: $('circuit-canvas'),
    onToast: showToast,
    onWake: wakeLoop,
    onImported: (ns) => {
      snap = ns;
      resetTrailsFromSnap();
      setWorkspace('physics');
      syncUiFromSnap();
      fitCamera();
      showToast('Circuit Box imported to scene');
    },
  });

  const init = await invoke('init_studio_cmd');
  snap = init.snap;
  resetTrailsFromSnap();
  $('brand-ver').textContent = `v${init.version}`;
  const theme = localStorage.getItem('rusted_physics_theme') || init.theme || 'liquid-rust';
  applyTheme(theme, false);

  const presetSel = $('sel-preset');
  for (const p of init.presets) {
    const o = document.createElement('option');
    o.value = p.slug;
    o.textContent = p.title;
    o.title = p.summary;
    presetSel.appendChild(o);
  }
  if (snap.preset_slug) presetSel.value = snap.preset_slug;
  mountLiquidSelect(presetSel);
  mountLiquidSelect($('sel-theme'));

  presetSel.addEventListener('change', async () => {
    snap = await invoke('load_preset_cmd', { slug: presetSel.value });
    historyData = graphsOpen ? await invoke('get_telemetry_history_cmd') : null;
    draft = null;
    measure = null;
    resetTrailsFromSnap();
    syncUiFromSnap();
    fitCamera();
    showToast(`Loaded: ${snap.scene_name}`);
  });
  $('sel-theme').addEventListener('change', () => applyTheme($('sel-theme').value, true));
  $('btn-play').addEventListener('click', async () => {
    snap = await invoke('set_playing_cmd', { playing: !snap.playing });
    syncUiFromSnap();
  });
  $('btn-step').addEventListener('click', async () => {
    const delta = await invoke('step_frame_cmd', { steps: 1 });
    applyFrameDelta(delta);
    updateLiveReadouts(true);
    wakeLoop();
  });
  $('btn-reset').addEventListener('click', async () => {
    snap = await invoke('reset_scene_cmd');
    historyData = graphsOpen ? await invoke('get_telemetry_history_cmd') : null;
    resetTrailsFromSnap();
    syncUiFromSnap();
  });
  $('btn-undo').addEventListener('click', async () => {
    snap = await invoke('undo_cmd');
    resetTrailsFromSnap();
    syncUiFromSnap();
  });
  $('btn-redo').addEventListener('click', async () => {
    snap = await invoke('redo_cmd');
    resetTrailsFromSnap();
    syncUiFromSnap();
  });
  $('btn-fit').addEventListener('click', fitCamera);
  $('btn-dock').addEventListener('click', () => { $('left-dock').classList.toggle('hidden'); $('btn-dock').classList.toggle('active'); });
  $('btn-inspector').addEventListener('click', () => { $('right-drawer').classList.toggle('hidden'); $('btn-inspector').classList.toggle('active'); });
  $('btn-help').addEventListener('click', () => $('help-modal').classList.toggle('hidden'));
  $('btn-close-help').addEventListener('click', () => $('help-modal').classList.add('hidden'));
  $('clab-back').addEventListener('click', () => setWorkspace('physics'));

  document.querySelectorAll('#seg-workspace button').forEach((b) => b.addEventListener('click', () => setWorkspace(b.dataset.ws)));
  document.querySelectorAll('#seg-right-tab button').forEach((b) => b.addEventListener('click', () => {
    rightTab = b.dataset.rtab;
    document.querySelectorAll('#seg-right-tab button').forEach((x) => x.classList.toggle('active', x.dataset.rtab === rightTab));
    renderRightDrawer();
  }));
  document.querySelectorAll('#view-pill [data-view]').forEach((b) => b.addEventListener('click', () => {
    const k = b.dataset.view;
    view[k] = !view[k];
    syncViewButtons();
    wakeLoop();
  }));
  $('btn-graphs').addEventListener('click', async () => {
    graphsOpen = !graphsOpen;
    $('graphs-drawer').classList.toggle('hidden', !graphsOpen);
    $('btn-graphs').classList.toggle('active', graphsOpen);
    if (graphsOpen) historyData = await invoke('get_telemetry_history_cmd');
    wakeLoop();
  });
  $('btn-close-graphs').addEventListener('click', () => {
    graphsOpen = false;
    $('graphs-drawer').classList.add('hidden');
    $('btn-graphs').classList.remove('active');
  });
  document.querySelectorAll('#seg-graph-chan button').forEach((b) => b.addEventListener('click', () => {
    graphChan = b.dataset.gchan;
    document.querySelectorAll('#seg-graph-chan button').forEach((x) => x.classList.toggle('active', x.dataset.gchan === graphChan));
    wakeLoop();
  }));

  $('btn-open').addEventListener('click', async () => {
    const res = await invoke('open_scene_dialog_cmd');
    if (res) {
      snap = res;
      resetTrailsFromSnap();
      syncUiFromSnap();
      fitCamera();
      showToast(`Opened ${snap.scene_name}`);
    }
  });
  $('btn-save').addEventListener('click', async () => { const msg = await invoke('save_scene_dialog_cmd'); if (msg) showToast(msg); });
  $('btn-svg').addEventListener('click', async () => { const msg = await invoke('export_svg_dialog_cmd', { showFbd: view.show_fbd, decomposeGravity: view.decompose_gravity }); if (msg) showToast(msg); });
  $('btn-csv').addEventListener('click', async () => { const msg = await invoke('export_csv_dialog_cmd'); if (msg) showToast(msg); });

  window.addEventListener('keydown', async (e) => {
    if (['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement?.tagName)) return;
    if (e.code === 'Space') { e.preventDefault(); snap = await invoke('set_playing_cmd', { playing: !snap.playing }); syncUiFromSnap(); }
    else if (e.key === 'f' || e.key === 'F' || e.key === '0') fitCamera();
    else if (e.key === 'Delete' || e.key === 'Backspace') deleteSelected();
    else if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); snap = await invoke('undo_cmd'); resetTrailsFromSnap(); syncUiFromSnap(); }
    else if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'y') { e.preventDefault(); snap = await invoke('redo_cmd'); resetTrailsFromSnap(); syncUiFromSnap(); }
    else if (e.key === 'Enter' && (activeTool === 'Cable' || activeTool === 'Belt')) finalizeChainDraft();
    else if (e.key === 'Escape') { draft = null; measure = null; renderDraftPill(); wakeLoop(); }
    else if (!e.ctrlKey && !e.metaKey) {
      const m = TOOLS.find((t) => t.key.toLowerCase() === e.key.toLowerCase());
      if (m) setTool(m.id);
    }
  });

  renderDock();
  syncViewButtons();
  bindCanvasEvents();
  syncUiFromSnap();
  fitCamera();
  checkUpdates(false);
}

boot().catch((e) => {
  console.error(e);
  showToast(`Startup error: ${e}`);
});
