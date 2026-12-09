import { esc, invoke, mountLiquidSelect, setupCanvasDpr, themePalette } from './utils.js';

const CLAB_ITEMS = [
  { idx: 0, label: 'BAT', title: 'Battery (DC cell)' },
  { idx: 1, label: 'PV', title: 'Solar Panel' },
  { idx: 3, label: 'SW', title: 'Switch' },
  { idx: 4, label: 'R', title: 'Resistor' },
  { idx: 5, label: 'POT', title: 'Potentiometer' },
  { idx: 6, label: 'D', title: 'Diode' },
  { idx: 7, label: 'C', title: 'Capacitor' },
  { idx: 8, label: 'LAMP', title: 'Lamp' },
  { idx: 9, label: 'IN', title: 'IN Port' },
  { idx: 10, label: 'OUT', title: 'OUT Port' },
  { idx: 11, label: 'GND', title: 'Ground 0V' },
];

export class CircuitLabController {
  constructor({ canvas, onToast, onImported, onWake }) {
    this.canvas = canvas;
    this.onToast = onToast;
    this.onImported = onImported;
    this.onWake = onWake || (() => {});
    this.active = false;
    this.lastStepMs = 0;
    this.stepInFlight = false;
    this.tool = 'select';
    this.placeKindIdx = 4;
    this.placeRot = 0;
    this.selectedCompId = null;
    this.wireStart = null;
    this.hoverGrid = null;
    this.cam = { cx: 0, cy: 0, cellPx: 36 };
    this.state = null;
    this.dragPan = null;
    this.dragCompId = null;

    this.initControls();
    this.bindCanvas();
  }

  initControls() {
    const palWrap = document.getElementById('clab-palette');
    palWrap.innerHTML = '';
    for (const item of CLAB_ITEMS) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'gbtn';
      btn.dataset.clplace = String(item.idx);
      btn.textContent = item.label;
      btn.title = item.title;
      btn.addEventListener('click', () => {
        this.tool = 'place';
        this.placeKindIdx = item.idx;
        this.wireStart = null;
        this.syncToolbar();
      });
      palWrap.appendChild(btn);
    }

    document.querySelectorAll('#clab-tool-seg button').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.tool = btn.dataset.cltool;
        this.wireStart = null;
        this.syncToolbar();
      });
    });

    document.getElementById('clab-rotate').addEventListener('click', async () => {
      if (this.selectedCompId) {
        this.state = await invoke('circuit_rotate_component_cmd', { id: this.selectedCompId });
        this.renderInspector();
      } else {
        this.placeRot = (this.placeRot + 1) % 4;
        this.onToast(`Rotation: ${this.placeRot * 90}°`);
      }
    });

    document.getElementById('clab-run').addEventListener('click', async () => {
      this.state = await invoke('circuit_toggle_live_cmd');
      document.getElementById('clab-run').textContent = this.state.live_running ? 'Live' : 'Paused';
    });

    document.getElementById('clab-import').addEventListener('click', async () => {
      const snap = await invoke('circuit_import_to_scene_cmd');
      this.onImported(snap);
    });

    const tplSel = document.getElementById('clab-template');
    tplSel.addEventListener('change', async () => {
      this.state = await invoke('circuit_load_template_cmd', { template: tplSel.value });
      this.selectedCompId = null;
      this.fitView();
      this.renderInspector();
    });
  }

  syncToolbar() {
    document.querySelectorAll('#clab-tool-seg button').forEach((b) => {
      b.classList.toggle('active', b.dataset.cltool === this.tool);
    });
    document.querySelectorAll('#clab-palette button').forEach((b) => {
      b.classList.toggle('active', this.tool === 'place' && Number(b.dataset.clplace) === this.placeKindIdx);
    });
  }

  async refresh() {
    this.state = await invoke('circuit_get_state_cmd');
    const tplSel = document.getElementById('clab-template');
    if (tplSel.options.length === 0 && this.state.templates) {
      for (const [slug, title] of this.state.templates) {
        const opt = document.createElement('option');
        opt.value = slug;
        opt.textContent = title;
        tplSel.appendChild(opt);
      }
      mountLiquidSelect(tplSel);
    }
    this.fitView();
    this.renderInspector();
  }

  fitView() {
    const comps = this.state?.components || [];
    if (comps.length === 0) {
      this.cam = { cx: 0, cy: 0, cellPx: 36 };
      return;
    }
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const c of comps) {
      minX = Math.min(minX, c.gx);
      maxX = Math.max(maxX, c.gx);
      minY = Math.min(minY, c.gy);
      maxY = Math.max(maxY, c.gy);
    }
    this.cam.cx = (minX + maxX) * 0.5;
    this.cam.cy = (minY + maxY) * 0.5;
    const spanX = Math.max(8, maxX - minX + 6);
    const spanY = Math.max(6, maxY - minY + 6);
    this.cam.cellPx = Math.max(22, Math.min(48, Math.min((window.innerWidth - 360) / spanX, (window.innerHeight - 160) / spanY)));
  }

  screenToGrid(sx, sy, w, h) {
    return [
      Math.round(this.cam.cx + (sx - w * 0.5) / this.cam.cellPx),
      Math.round(this.cam.cy - (sy - h * 0.5) / this.cam.cellPx),
    ];
  }

  gridToScreen(gx, gy, w, h) {
    return [
      w * 0.5 + (gx - this.cam.cx) * this.cam.cellPx,
      h * 0.5 - (gy - this.cam.cy) * this.cam.cellPx,
    ];
  }

  bindCanvas() {
    this.canvas.addEventListener('contextmenu', (e) => e.preventDefault());
    this.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const f = e.deltaY < 0 ? 1.1 : 0.91;
      this.cam.cellPx = Math.max(16, Math.min(72, this.cam.cellPx * f));
      this.onWake();
    }, { passive: false });

    this.canvas.addEventListener('mousedown', async (e) => {
      const rect = this.canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left;
      const sy = e.clientY - rect.top;
      const [gx, gy] = this.screenToGrid(sx, sy, rect.width, rect.height);
      if (e.button === 1 || e.button === 2) {
        this.dragPan = { x: e.clientX, y: e.clientY, cx: this.cam.cx, cy: this.cam.cy };
        return;
      }

      if (this.tool === 'select') {
        const hit = (this.state?.components || []).find((c) => Math.abs(c.gx - gx) <= 1 && Math.abs(c.gy - gy) <= 1);
        if (hit) {
          this.selectedCompId = hit.id;
          if (hit.kind_tag === 'Switch') {
            this.state = await invoke('circuit_toggle_switch_cmd', { id: hit.id });
          } else {
            this.dragCompId = hit.id;
          }
        } else {
          this.selectedCompId = null;
          this.dragPan = { x: e.clientX, y: e.clientY, cx: this.cam.cx, cy: this.cam.cy };
        }
        this.renderInspector();
      } else if (this.tool === 'place') {
        this.state = await invoke('circuit_place_component_cmd', {
          kindIdx: this.placeKindIdx,
          gx,
          gy,
          rot: this.placeRot,
        });
        this.renderInspector();
      } else if (this.tool === 'wire') {
        if (!this.wireStart) {
          this.wireStart = [gx, gy];
        } else {
          this.state = await invoke('circuit_add_wire_cmd', {
            ax: this.wireStart[0],
            ay: this.wireStart[1],
            bx: gx,
            by: gy,
          });
          this.wireStart = null;
        }
      } else if (this.tool === 'erase') {
        this.state = await invoke('circuit_erase_at_cmd', { gx, gy });
        this.renderInspector();
      }
      this.onWake();
    });

    window.addEventListener('mousemove', async (e) => {
      if (!this.active) return;
      const info = setupCanvasDpr(this.canvas);
      const rect = this.canvas.getBoundingClientRect();
      const sx = e.clientX - rect.left;
      const sy = e.clientY - rect.top;
      this.hoverGrid = this.screenToGrid(sx, sy, info.w, info.h);
      if (this.dragPan) {
        this.cam.cx = this.dragPan.cx - (e.clientX - this.dragPan.x) / this.cam.cellPx;
        this.cam.cy = this.dragPan.cy + (e.clientY - this.dragPan.y) / this.cam.cellPx;
        this.onWake();
      } else if (this.dragCompId) {
        const [gx, gy] = this.hoverGrid;
        this.state = await invoke('circuit_move_component_cmd', { id: this.dragCompId, gx, gy });
        this.onWake();
      } else if (this.wireStart) {
        this.onWake();
      }
    });

    window.addEventListener('mouseup', () => {
      this.dragPan = null;
      this.dragCompId = null;
    });
  }

  renderInspector() {
    const box = document.getElementById('circuit-inspector');
    const c = (this.state?.components || []).find((x) => x.id === this.selectedCompId);
    if (!c) {
      box.classList.add('hidden');
      box.innerHTML = '';
      return;
    }
    box.classList.remove('hidden');
    let fields = `<div class="card-title"><span>${esc(c.label)}</span><span>${esc(c.kind_tag)}</span></div>`;
    fields += `<div class="mono-box">V = ${c.voltage.toFixed(2)} V · I = ${c.current.toFixed(3)} A · P = ${c.power.toFixed(2)} W</div>`;
    if (c.editable_label) {
      fields += `<div class="prop-row"><label>${esc(c.editable_label)}</label><input id="clab-val" class="ginput" type="number" step="0.1" value="${c.editable_value}"/></div>`;
    }
    fields += `<div class="bar-group"><button id="clab-del" class="gbtn btn-danger">Delete</button></div>`;
    box.innerHTML = fields;
    const inp = document.getElementById('clab-val');
    if (inp) {
      inp.addEventListener('change', async () => {
        const val = Number(inp.value);
        if (Number.isFinite(val)) {
          this.state = await invoke('circuit_set_value_cmd', { id: c.id, value: val });
          this.renderInspector();
        }
      });
    }
    document.getElementById('clab-del').addEventListener('click', async () => {
      this.state = await invoke('circuit_erase_at_cmd', { gx: c.gx, gy: c.gy });
      this.selectedCompId = null;
      this.renderInspector();
    });
  }

  async tickAndDraw(now = performance.now()) {
    if (this.state?.live_running && !this.stepInFlight && now - this.lastStepMs >= 60) {
      this.lastStepMs = now;
      this.stepInFlight = true;
      try {
        this.state = await invoke('circuit_step_cmd');
      } finally {
        this.stepInFlight = false;
      }
    }
    const { ctx, w, h } = setupCanvasDpr(this.canvas);
    ctx.clearRect(0, 0, w, h);
    const pal = themePalette();
    if (!this.state) return;

    const cp = this.cam.cellPx;
    const gx0 = Math.floor(this.cam.cx - (w * 0.5) / cp) - 1;
    const gx1 = Math.ceil(this.cam.cx + (w * 0.5) / cp) + 1;
    const gy0 = Math.floor(this.cam.cy - (h * 0.5) / cp) - 1;
    const gy1 = Math.ceil(this.cam.cy + (h * 0.5) / cp) + 1;

    ctx.fillStyle = pal.gridMajor;
    for (let x = gx0; x <= gx1; x++) {
      for (let y = gy0; y <= gy1; y++) {
        const [sx, sy] = this.gridToScreen(x, y, w, h);
        ctx.fillRect(sx - 1, sy - 1, 2, 2);
      }
    }

    // Wires.
    for (const wire of this.state.wires || []) {
      const [ax, ay] = this.gridToScreen(wire.ax, wire.ay, w, h);
      const [bx, by] = this.gridToScreen(wire.bx, wire.by, w, h);
      ctx.strokeStyle = Math.abs(wire.current) > 1e-3 ? pal.emerald : pal.cyan;
      ctx.lineWidth = Math.abs(wire.current) > 1e-3 ? 2.6 : 1.8;
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(bx, by);
      ctx.stroke();
    }

    if (this.wireStart && this.hoverGrid) {
      const [ax, ay] = this.gridToScreen(this.wireStart[0], this.wireStart[1], w, h);
      const [bx, by] = this.gridToScreen(this.hoverGrid[0], this.hoverGrid[1], w, h);
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = pal.accent;
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(bx, ay);
      ctx.lineTo(bx, by);
      ctx.stroke();
      ctx.restore();
    }

    // Components.
    for (const c of this.state.components || []) {
      const [cx, cy] = this.gridToScreen(c.gx, c.gy, w, h);
      const selected = c.id === this.selectedCompId;
      ctx.strokeStyle = selected ? pal.accent : pal.ink;
      ctx.fillStyle = pal.labelBg;
      ctx.lineWidth = selected ? 2.6 : 1.8;

      ctx.beginPath();
      ctx.roundRect(cx - 18, cy - 13, 36, 26, 6);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = c.kind_tag === 'Switch' && c.switch_closed ? pal.emerald : pal.ink;
      ctx.font = '700 10px "JetBrains Mono", monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(c.label, cx, cy);

      for (const [px, py] of c.pins || []) {
        const [sx, sy] = this.gridToScreen(px, py, w, h);
        ctx.fillStyle = pal.cyan;
        ctx.beginPath();
        ctx.arc(sx, sy, 3.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }
}
