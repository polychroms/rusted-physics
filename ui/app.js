import { drawPhysicsStage, screenToWorld } from './canvas.js';
import { CircuitLabController } from './circuit.js';
import { drawTelemetryPlot } from './plots.js';
import { esc, invoke, mountLiquidSelect, setupCanvasDpr, TOOLS } from './utils.js';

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
let cam = { cx: 0, cy: 1.5, ppm: 55 };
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
let measure = null;
let statusTimer = null;
let toastMsg = '';
let clab = null;

function showToast(msg) {
  toastMsg = msg;
  const el = $('status-toast');
  el.textContent = msg;
  el.classList.remove('hidden');
  clearTimeout(statusTimer);
  statusTimer = setTimeout(() => el.classList.add('hidden'), 2600);
}

function snapCoord(v) {
  return view.snap_to_grid ? Math.round(v * 2) * 0.5 : v;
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
}

function applyTheme(slug, persist = true) {
  document.documentElement.setAttribute('data-theme', slug);
  $('sel-theme').value = slug;
  if (persist) localStorage.setItem('rusted_physics_theme', slug);
  invoke('set_theme_cmd', { theme: slug }).catch(() => {});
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
    polySel.addEventListener('change', () => { toolOpts.polyMode = polySel.value; draft = null; });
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
  if (finChain) {
    finChain.addEventListener('click', () => finalizeChainDraft());
  }
  const canChain = $('btn-cancel-chain');
  if (canChain) {
    canChain.addEventListener('click', () => { draft = null; renderDraftPill(); });
  }
}

async function finalizeChainDraft() {
  if (!draft || draft.pts.length < 2) {
    draft = null;
    renderDraftPill();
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
    const e = snap.energy;
    let html = `
      <div class="card">
        <div class="card-title"><span>Conservation of Energy</span></div>
        <div class="mono-box">
          Ek = ½mv² + ½Iω² = ${e.ek.toFixed(3)} J<br/>
          Ep = mgy         = ${e.ep_grav.toFixed(3)} J<br/>
          Ee = ½k(Δx)²     = ${e.ep_elastic.toFixed(3)} J<br/>
          Etot             = ${e.total.toFixed(3)} J<br/>
          W_nc = E − E0    = ${e.w_nc >= 0 ? '+' : ''}${e.w_nc.toFixed(3)} J
        </div>
      </div>
    `;
    const selB = snap.selection?.kind === 'Body'
      ? snap.bodies.find((b) => b.id === snap.selection.id)
      : null;
    if (selB) {
      const g = snap.settings.gravity;
      const gMag = selB.mass * g;
      const spd = Math.hypot(selB.vel[0], selB.vel[1]);
      html += `
        <div class="card">
          <div class="card-title"><span>Selected: ${esc(selB.label)}</span></div>
          <div class="mono-box">
            Weight   G = mg   = ${gMag.toFixed(3)} N<br/>
            Area     A        = ${selB.area.toFixed(3)} m²<br/>
            Density  ρ = m/A  = ${selB.density.toFixed(3)} kg/m²<br/>
            Inertia  I        = ${selB.inertia.toFixed(4)} kg·m²<br/>
            Momentum |p| = mv = ${(selB.mass * spd).toFixed(3)} kg·m/s
          </div>
        </div>
      `;
      if (!selB.is_static) {
        if (selB.weight_decomp) {
          const wd = selB.weight_decomp;
          const gn = Math.hypot(wd.normal[0], wd.normal[1]);
          const gt = Math.hypot(wd.tangential[0], wd.tangential[1]);
          html += `
            <div class="card">
              <div class="card-title"><span>Weight Decomposition (α = ${wd.alpha_deg.toFixed(1)}°)</span></div>
              <div class="mono-box">
                G = Gn + Gt  (G² = Gn² + Gt²)<br/>
                Gt = mg sin α = ${gt.toFixed(2)} N<br/>
                Gn = mg cos α = ${gn.toFixed(2)} N<br/>
                Ff,max = μs Gn = ${(selB.mu_s * gn).toFixed(2)} N
              </div>
            </div>
          `;
        } else if (gMag > 1e-4) {
          html += `
            <div class="card">
              <div class="card-title"><span>Weight Decomposition (α = 0.0°)</span></div>
              <div class="mono-box">
                Gt = mg sin 0° = 0.00 N<br/>
                Gn = mg cos 0° = ${gMag.toFixed(2)} N
              </div>
            </div>
          `;
        }
      }
    }
    body.innerHTML = html;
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
    $('w-wd').addEventListener('change', () => { view.decompose_gravity = $('w-wd').checked; syncViewButtons(); });
    $('w-fbd').addEventListener('change', () => { view.show_fbd = $('w-fbd').checked; syncViewButtons(); });
    $('w-lbl').addEventListener('change', () => { view.show_fbd_labels = $('w-lbl').checked; syncViewButtons(); });
    $('w-clear').addEventListener('click', async () => { snap = await invoke('clear_scene_cmd'); syncUiFromSnap(); fitCamera(); });
    $('w-update-check').addEventListener('click', () => checkUpdates(true));
    return;
  }

  // Selected Item Inspector.
  const sel = snap.selection;
  if (sel.kind === 'Body') {
    const b = snap.bodies.find((x) => x.id === sel.id);
    if (!b) return;
    const mag = (v) => Math.hypot(v[0], v[1]).toFixed(2);
    let shapeControls = '';
    if (b.shape_kind === 'Cogwheel') {
      shapeControls = `<div class="prop-row"><label>Cog Teeth</label><div class="bar-group"><button id="b-tdec" class="gbtn">−</button><span class="prop-val">${b.shape_params.teeth}</span><button id="b-tinc" class="gbtn">+</button></div></div>`;
    } else if (b.shape_kind === 'Wheel') {
      shapeControls = `<div class="prop-row"><label>Tire Grip</label><input id="b-grip" class="ginput" type="number" step="0.1" min="0" max="2.5" value="${b.shape_params.grip.toFixed(2)}"/></div>`;
    } else if (b.shape_kind === 'Pulley') {
      shapeControls = `<div class="bar-group"><button id="b-pul-mot" class="gbtn btn-rust">⚙ Add / Edit Motor</button><button id="b-pul-belt" class="gbtn">➰ Connect Belt</button></div>`;
    }
    const wdRows = b.weight_decomp
      ? `<div class="prop-row"><label>Gt (sin ${b.weight_decomp.alpha_deg.toFixed(1)}°)</label><span class="prop-val">${mag(b.weight_decomp.tangential)} N</span></div>
         <div class="prop-row"><label>Gn (cos ${b.weight_decomp.alpha_deg.toFixed(1)}°)</label><span class="prop-val">${mag(b.weight_decomp.normal)} N</span></div>`
      : (!b.is_static ? `<div class="prop-row"><label>Gt / Gn (α = 0°)</label><span class="prop-val">0.00 / ${mag(b.telem.gravity)} N</span></div>` : '');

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
        <div class="prop-row"><label>|v|</label><span class="prop-val">${Math.hypot(b.vel[0], b.vel[1]).toFixed(3)} m/s</span></div>
        <div class="prop-row"><label>|a|</label><span class="prop-val">${Math.hypot(b.telem.accel[0], b.telem.accel[1]).toFixed(3)} m/s²</span></div>
        <div class="prop-row"><label>G (Weight)</label><span class="prop-val">${mag(b.telem.gravity)} N</span></div>
        ${wdRows}
        <div class="prop-row"><label>N / Ff / T</label><span class="prop-val">${mag(b.telem.normal)} / ${mag(b.telem.friction)} / ${mag(b.telem.tension)} N</span></div>
        <div class="prop-row"><label>F_net</label><span class="prop-val">${mag(b.telem.net)} N</span></div>
        ${!b.is_static ? `<label class="prop-row"><span style="color:var(--text-sec)">Show Weight Decomposition (Gt / Gn)</span><input id="b-wd-chk" type="checkbox" ${view.decompose_gravity ? 'checked' : ''}/></label>` : ''}
      </div>
    `;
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
    $('b-dup').addEventListener('click', () => invoke('duplicate_selected_cmd').then((ns) => { snap = ns; syncUiFromSnap(); }));
    $('b-del').addEventListener('click', () => deleteSelected());
    $('b-wd-chk')?.addEventListener('change', () => { view.decompose_gravity = $('b-wd-chk').checked; syncViewButtons(); });
    $('b-tdec')?.addEventListener('click', () => patchBody({ teeth: Math.max(4, b.shape_params.teeth - 1) }));
    $('b-tinc')?.addEventListener('click', () => patchBody({ teeth: Math.min(64, b.shape_params.teeth + 1) }));
    $('b-grip')?.addEventListener('change', () => patchBody({ grip: Number($('b-grip').value) }));
    $('b-pul-mot')?.addEventListener('click', () => invoke('pulley_quick_drive_cmd', { id: b.id, mode: 'motor' }).then((ns) => { snap = ns; syncUiFromSnap(); }));
    $('b-pul-belt')?.addEventListener('click', () => {
      invoke('pulley_quick_drive_cmd', { id: b.id, mode: 'belt' }).then((ns) => { snap = ns; setTool('Belt'); syncUiFromSnap(); showToast('Pulley Belt Connector ready — click next wheel/pulley'); });
    });
    return;
  }

  // Generic property cards for Pin / Spring / Force / Fluid / Cable / Belt / Circuit / ElectricDevice.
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
  const playBtn = $('btn-play');
  playBtn.textContent = snap.playing ? '⏸ Pause' : '▶ Play';
  playBtn.classList.toggle('btn-emerald', !snap.playing);
  playBtn.classList.toggle('btn-rust', snap.playing);
  $('btn-undo').disabled = !snap.can_undo;
  $('btn-redo').disabled = !snap.can_redo;
  $('hud-stats').textContent = `t = ${snap.sim_time.toFixed(2)} s · Etot = ${snap.energy.total.toFixed(2)} J · ${snap.bodies.length} bodies`;
  renderRightDrawer();
}

function setWorkspace(ws) {
  workspace = ws;
  document.querySelectorAll('#seg-workspace button').forEach((b) => b.classList.toggle('active', b.dataset.ws === ws));
  const isClab = ws === 'circuit';
  $('circuit-stage').classList.toggle('hidden', !isClab);
  $('left-dock').classList.toggle('hidden', isClab);
  $('right-drawer').classList.toggle('hidden', isClab);
  $('view-pill').classList.toggle('hidden', isClab);
  $('hud-stats').classList.toggle('hidden', isClab);
  if (isClab) clab.refresh();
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
      showToast(`Up to date (${snap?.version || '0.14.0'})`);
    }
  } catch (err) {
    if (manual) showToast(String(err));
  }
}

function bindCanvasEvents() {
  const canvas = $('sim-canvas');
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());

  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const [wx0, wy0] = screenToWorld(sx, sy, cam, rect.width, rect.height);
    const factor = e.deltaY < 0 ? 1.12 : 0.89;
    cam.ppm = Math.max(12, Math.min(240, cam.ppm * factor));
    const [wx1, wy1] = screenToWorld(sx, sy, cam, rect.width, rect.height);
    cam.cx += wx0 - wx1;
    cam.cy += wy0 - wy1;
  }, { passive: false });

  canvas.addEventListener('mousedown', async (e) => {
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const [wx, wy] = screenToWorld(sx, sy, cam, rect.width, rect.height);
    const swx = snapCoord(wx);
    const swy = snapCoord(wy);

    if (e.button === 1 || e.button === 2) {
      dragAction = { kind: 'pan', x: e.clientX, y: e.clientY, cx: cam.cx, cy: cam.cy };
      return;
    }

    if (activeTool === 'Select') {
      const hit = await invoke('hit_test_cmd', { wx, wy, ppm: cam.ppm, decomposeGravity: view.decompose_gravity });
      snap = await invoke('select_item_cmd', { selection: hit });
      syncUiFromSnap();
      if (hit?.kind === 'Body') {
        const b = snap.bodies.find((x) => x.id === hit.id);
        if (b) dragAction = { kind: 'moveBody', id: b.id, dx: b.pos[0] - wx, dy: b.pos[1] - wy, committed: false };
      } else if (hit?.kind === 'Fluid') {
        const f = snap.fluids.find((x) => x.id === hit.id);
        if (f) dragAction = { kind: 'moveFluid', id: f.id, dx: f.pos[0] - wx, dy: f.pos[1] - wy, committed: false };
      } else {
        dragAction = { kind: 'pan', x: e.clientX, y: e.clientY, cx: cam.cx, cy: cam.cy };
      }
      return;
    }

    if (activeTool === 'Measure') {
      measure = { a: [wx, wy], b: [wx, wy] };
      dragAction = { kind: 'measure' };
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
      return;
    }

    if (activeTool === 'Cable' || activeTool === 'Belt') {
      if (!draft || draft.kind !== 'poly') draft = { kind: 'poly', pts: [[swx, swy]], cursor: [swx, swy] };
      else draft.pts.push([swx, swy]);
      renderDraftPill();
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
  });

  window.addEventListener('mousemove', async (e) => {
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const [wx, wy] = screenToWorld(sx, sy, cam, rect.width, rect.height);
    const swx = snapCoord(wx);
    const swy = snapCoord(wy);

    if (draft?.kind === 'poly') draft.cursor = [swx, swy];

    if (!dragAction) return;
    if (dragAction.kind === 'pan') {
      cam.cx = dragAction.cx - (e.clientX - dragAction.x) / cam.ppm;
      cam.cy = dragAction.cy + (e.clientY - dragAction.y) / cam.ppm;
    } else if (dragAction.kind === 'moveBody') {
      const commitUndo = !dragAction.committed;
      dragAction.committed = true;
      snap = await invoke('move_body_cmd', { id: dragAction.id, x: wx + dragAction.dx, y: wy + dragAction.dy, commitUndo });
    } else if (dragAction.kind === 'moveFluid') {
      const commitUndo = !dragAction.committed;
      dragAction.committed = true;
      snap = await invoke('move_fluid_cmd', { id: dragAction.id, x: wx + dragAction.dx, y: wy + dragAction.dy, commitUndo });
    } else if (dragAction.kind === 'measure') {
      measure.b = [wx, wy];
    } else if (dragAction.kind === 'draftCircle') {
      draft.radius = Math.max(0.25, Math.hypot(swx - draft.cx, swy - draft.cy));
    } else if (dragAction.kind === 'draftRect' || dragAction.kind === 'draftLine') {
      draft.x1 = swx;
      draft.y1 = swy;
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
  });
}

async function frameLoop() {
  if (workspace === 'circuit') {
    await clab.tickAndDraw();
  } else {
    if (snap?.playing) {
      snap = await invoke('step_simulation_cmd', { steps: 1 });
      syncUiFromSnap();
      if (graphsOpen) historyData = await invoke('get_telemetry_history_cmd');
    }
    const canvas = $('sim-canvas');
    const { ctx, w, h } = setupCanvasDpr(canvas);
    drawPhysicsStage(ctx, w, h, snap, cam, view, draft, measure);
    if (graphsOpen) {
      const gc = setupCanvasDpr($('graphs-canvas'), 120);
      const selB = snap?.selection?.kind === 'Body' ? snap.selection.id : snap?.bodies?.find((b) => !b.is_static)?.id;
      drawTelemetryPlot(gc.ctx, gc.w, gc.h, historyData, graphChan, selB);
    }
  }
  requestAnimationFrame(frameLoop);
}

async function boot() {
  clab = new CircuitLabController({
    canvas: $('circuit-canvas'),
    onToast: showToast,
    onImported: (ns) => { snap = ns; setWorkspace('physics'); syncUiFromSnap(); fitCamera(); showToast('Circuit Box imported to scene'); },
  });

  const init = await invoke('init_studio_cmd');
  snap = init.snap;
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
    historyData = null;
    draft = null;
    measure = null;
    fitCamera();
    syncUiFromSnap();
    showToast(`Loaded: ${snap.scene_name}`);
  });
  $('sel-theme').addEventListener('change', () => applyTheme($('sel-theme').value, true));
  $('btn-play').addEventListener('click', async () => { snap = await invoke('set_playing_cmd', { playing: !snap.playing }); syncUiFromSnap(); });
  $('btn-step').addEventListener('click', async () => { snap = await invoke('step_simulation_cmd', { steps: 1 }); if (graphsOpen) historyData = await invoke('get_telemetry_history_cmd'); syncUiFromSnap(); });
  $('btn-reset').addEventListener('click', async () => { snap = await invoke('reset_scene_cmd'); historyData = null; syncUiFromSnap(); });
  $('btn-undo').addEventListener('click', async () => { snap = await invoke('undo_cmd'); syncUiFromSnap(); });
  $('btn-redo').addEventListener('click', async () => { snap = await invoke('redo_cmd'); syncUiFromSnap(); });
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
  }));
  $('btn-graphs').addEventListener('click', async () => {
    graphsOpen = !graphsOpen;
    $('graphs-drawer').classList.toggle('hidden', !graphsOpen);
    $('btn-graphs').classList.toggle('active', graphsOpen);
    if (graphsOpen) historyData = await invoke('get_telemetry_history_cmd');
  });
  $('btn-close-graphs').addEventListener('click', () => { graphsOpen = false; $('graphs-drawer').classList.add('hidden'); $('btn-graphs').classList.remove('active'); });
  document.querySelectorAll('#seg-graph-chan button').forEach((b) => b.addEventListener('click', () => {
    graphChan = b.dataset.gchan;
    document.querySelectorAll('#seg-graph-chan button').forEach((x) => x.classList.toggle('active', x.dataset.gchan === graphChan));
  }));

  $('btn-open').addEventListener('click', async () => {
    const res = await invoke('open_scene_dialog_cmd');
    if (res) { snap = res; fitCamera(); syncUiFromSnap(); showToast(`Opened ${snap.scene_name}`); }
  });
  $('btn-save').addEventListener('click', async () => { const msg = await invoke('save_scene_dialog_cmd'); if (msg) showToast(msg); });
  $('btn-svg').addEventListener('click', async () => { const msg = await invoke('export_svg_dialog_cmd', { showFbd: view.show_fbd, decomposeGravity: view.decompose_gravity }); if (msg) showToast(msg); });
  $('btn-csv').addEventListener('click', async () => { const msg = await invoke('export_csv_dialog_cmd'); if (msg) showToast(msg); });

  window.addEventListener('keydown', async (e) => {
    if (['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement?.tagName)) return;
    if (e.code === 'Space') { e.preventDefault(); snap = await invoke('set_playing_cmd', { playing: !snap.playing }); syncUiFromSnap(); }
    else if (e.key === 'f' || e.key === 'F' || e.key === '0') fitCamera();
    else if (e.key === 'Delete' || e.key === 'Backspace') deleteSelected();
    else if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); snap = await invoke('undo_cmd'); syncUiFromSnap(); }
    else if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'y') { e.preventDefault(); snap = await invoke('redo_cmd'); syncUiFromSnap(); }
    else if (e.key === 'Enter' && (activeTool === 'Cable' || activeTool === 'Belt')) finalizeChainDraft();
    else if (e.key === 'Escape') { draft = null; measure = null; renderDraftPill(); }
    else if (!e.ctrlKey && !e.metaKey) {
      const m = TOOLS.find((t) => t.key.toLowerCase() === e.key.toLowerCase());
      if (m) setTool(m.id);
    }
  });

  renderDock();
  syncViewButtons();
  bindCanvasEvents();
  fitCamera();
  syncUiFromSnap();
  checkUpdates(false);
  requestAnimationFrame(frameLoop);
}

boot().catch((e) => {
  console.error(e);
  showToast(`Startup error: ${e}`);
});
