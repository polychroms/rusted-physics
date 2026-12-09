export function invoke(cmd, args = {}) {
  if (!window.__TAURI__ || !window.__TAURI__.core) {
    return Promise.reject(new Error('Tauri IPC runtime unavailable'));
  }
  return window.__TAURI__.core.invoke(cmd, args);
}

export function esc(s) {
  return String(s ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

export function isLightTheme() {
  return document.documentElement.getAttribute('data-theme') === 'paper-light';
}

let cachedPal = null;

export function refreshThemePalette() {
  const cs = getComputedStyle(document.documentElement);
  const v = (name, fallback) => cs.getPropertyValue(name).trim() || fallback;
  const light = isLightTheme();
  cachedPal = {
    light,
    gridMinor: v('--grid-minor', 'rgba(255,186,150,0.06)'),
    gridMajor: v('--grid-major', 'rgba(255,175,135,0.14)'),
    axis: v('--axis-line', 'rgba(255,152,102,0.34)'),
    ink: v('--ink', '#fff7f2'),
    inkMuted: v('--ink-muted', '#d6b6a8'),
    labelBg: v('--label-bg', 'rgba(20,11,15,0.88)'),
    accent: v('--rust', '#ff8a4c'),
    cyan: v('--cyan', '#56d4ff'),
    emerald: v('--emerald', '#4ade9f'),
    amber: v('--amber', '#fbbf49'),
    violet: v('--violet', '#c084fc'),
    rose: v('--rose', '#fb7185'),
  };
  return cachedPal;
}

export function themePalette() {
  return cachedPal || refreshThemePalette();
}

const canvasCache = new WeakMap();

export function setupCanvasDpr(canvas, minH = 60) {
  let info = canvasCache.get(canvas);
  if (!info) {
    info = { w: 0, h: 0, dpr: 1, dirty: true, ctx: canvas.getContext('2d') };
    const measure = () => {
      const rect = canvas.getBoundingClientRect();
      info.dpr = Math.max(window.devicePixelRatio || 1, 1);
      info.w = Math.max(Math.floor(rect.width), 100);
      info.h = Math.max(Math.floor(rect.height), minH);
      info.dirty = false;
    };
    measure();
    if (typeof ResizeObserver !== 'undefined') {
      new ResizeObserver(measure).observe(canvas);
    }
    window.addEventListener('resize', () => { info.dirty = true; });
    canvasCache.set(canvas, info);
  } else if (info.dirty || (info.w <= 100 && canvas.clientWidth > 100)) {
    const rect = canvas.getBoundingClientRect();
    info.dpr = Math.max(window.devicePixelRatio || 1, 1);
    info.w = Math.max(Math.floor(rect.width), 100);
    info.h = Math.max(Math.floor(rect.height), minH);
    info.dirty = false;
  }
  const tw = Math.floor(info.w * info.dpr);
  const th = Math.floor(info.h * info.dpr);
  if (canvas.width !== tw || canvas.height !== th) {
    canvas.width = tw;
    canvas.height = th;
  }
  info.ctx.setTransform(info.dpr, 0, 0, info.dpr, 0, 0);
  return info;
}

let activeMenu = null;

function closeActiveMenu() {
  if (!activeMenu) return;
  activeMenu.menu.remove();
  activeMenu.trigger.classList.remove('open');
  activeMenu = null;
}

if (typeof window !== 'undefined') {
  window.addEventListener('resize', closeActiveMenu);
  document.addEventListener('click', (e) => {
    if (activeMenu && !activeMenu.menu.contains(e.target) && !activeMenu.trigger.contains(e.target)) {
      closeActiveMenu();
    }
  });
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') closeActiveMenu();
  });
}

export function mountLiquidSelect(selectEl) {
  if (!selectEl) return selectEl;
  let wrap = selectEl.nextElementSibling;
  if (!wrap || !wrap.classList.contains('lg-select')) {
    wrap = document.createElement('div');
    wrap.className = selectEl.classList.contains('sm') ? 'lg-select sm' : 'lg-select';
    const trigger = document.createElement('button');
    trigger.type = 'button';
    trigger.className = 'lg-select-trigger';
    const lbl = document.createElement('span');
    lbl.className = 'lg-select-label';
    const caret = document.createElement('span');
    caret.textContent = '▾';
    trigger.append(lbl, caret);
    wrap.appendChild(trigger);
    selectEl.classList.add('lg-hidden-native');
    selectEl.after(wrap);

    const sync = () => {
      const opt = selectEl.selectedOptions[0] || selectEl.options[0];
      lbl.textContent = opt ? opt.textContent : '';
      trigger.title = opt?.title || selectEl.title || lbl.textContent;
    };

    const desc = Object.getOwnPropertyDescriptor(HTMLSelectElement.prototype, 'value');
    if (desc) {
      Object.defineProperty(selectEl, 'value', {
        get() { return desc.get.call(this); },
        set(val) { desc.set.call(this, val); sync(); },
        configurable: true,
      });
    }
    selectEl._syncLiquid = sync;

    trigger.addEventListener('click', (e) => {
      e.stopPropagation();
      if (activeMenu?.select === selectEl) {
        closeActiveMenu();
        return;
      }
      closeActiveMenu();
      const menu = document.createElement('div');
      menu.className = 'glass-menu lg-select-menu';
      for (const opt of selectEl.options) {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'lg-select-opt' + (opt.value === selectEl.value ? ' active' : '');
        b.textContent = opt.textContent;
        b.title = opt.title || opt.textContent;
        b.addEventListener('click', () => {
          selectEl.value = opt.value;
          selectEl.dispatchEvent(new Event('change', { bubbles: true }));
          closeActiveMenu();
        });
        menu.appendChild(b);
      }
      document.body.appendChild(menu);
      const tr = trigger.getBoundingClientRect();
      const mr = menu.getBoundingClientRect();
      let left = tr.left;
      let top = tr.bottom + 4;
      if (left + mr.width > window.innerWidth - 8) left = Math.max(8, window.innerWidth - mr.width - 8);
      if (top + mr.height > window.innerHeight - 8) top = Math.max(8, tr.top - mr.height - 4);
      menu.style.left = `${left}px`;
      menu.style.top = `${top}px`;
      trigger.classList.add('open');
      activeMenu = { select: selectEl, menu, trigger };
    });
  }
  selectEl._syncLiquid?.();
  return selectEl;
}

export const TOOLS = [
  { id: 'Select', label: 'Select', key: 'V', svg: '<polygon points="4,3 4,17 8,13.5 16,13"/>' },
  { id: 'Measure', label: 'Ruler', key: 'M', svg: '<path d="M3 16 L16 3 M7 12 L9 14 M11 8 L13 10"/>' },
  { id: 'Box', label: 'Block', key: 'B', svg: '<rect x="3.5" y="4.5" width="13" height="11" rx="1.5"/>' },
  { id: 'Circle', label: 'Ball', key: 'C', svg: '<circle cx="10" cy="10" r="6.5"/>' },
  { id: 'Ramp', label: 'Ramp', key: 'R', svg: '<polygon points="3,16 17,16 17,4"/>' },
  { id: 'Wall', label: 'Wall', key: 'W', svg: '<rect x="2.5" y="7" width="15" height="6"/><line x1="6" y1="13" x2="10" y2="7"/><line x1="11" y1="13" x2="15" y2="7"/>' },
  { id: 'Polygon', label: 'Polygon', key: 'O', svg: '<polygon points="10,2.5 17,7.5 14.5,16 5.5,16 3,7.5"/>' },
  { id: 'Cogwheel', label: 'Cog', key: 'K', svg: '<circle cx="10" cy="10" r="4.2"/><circle cx="10" cy="10" r="7" stroke-dasharray="2.5 2.1"/>' },
  { id: 'Wheel', label: 'Wheel', key: 'T', svg: '<circle cx="10" cy="10" r="6.8"/><circle cx="10" cy="10" r="2.2"/><line x1="10" y1="3.5" x2="10" y2="16.5"/><line x1="3.5" y1="10" x2="16.5" y2="10"/>' },
  { id: 'Pulley', label: 'Pulley', key: 'P', svg: '<circle cx="10" cy="8.5" r="5.2"/><circle cx="10" cy="8.5" r="1.4"/><line x1="4.8" y1="8.5" x2="4.8" y2="17"/><line x1="15.2" y1="8.5" x2="15.2" y2="17"/>' },
  { id: 'Fluid', label: 'Water', key: 'U', svg: '<path d="M3 10 Q6.5 7.5 10 10 T17 10 V16.5 H3 Z"/>' },
  { id: 'Electric', label: 'Electric', key: 'E', svg: '<polygon points="11,2.5 5.5,10.5 9.5,10.5 8.5,17.5 14.5,9.5 10.5,9.5"/>' },
  { id: 'Spring', label: 'Spring', key: 'S', svg: '<polyline points="2,10 4.5,6 7,14 9.5,6 12,14 14.5,6 17,10"/>' },
  { id: 'Cable', label: 'Cable', key: 'L', svg: '<path d="M3 5 Q10 17 17 5"/><circle cx="3" cy="5" r="1.5"/><circle cx="17" cy="5" r="1.5"/>' },
  { id: 'Belt', label: 'Belt', key: 'N', svg: '<circle cx="6.2" cy="11" r="3.4"/><circle cx="14.2" cy="8.5" r="2.6"/><line x1="5.5" y1="7.6" x2="14" y2="5.9"/><line x1="6.8" y1="14.3" x2="14.5" y2="11.1"/>' },
  { id: 'Rod', label: 'Rod', key: 'D', svg: '<line x1="4" y1="16" x2="16" y2="4"/><circle cx="4" cy="16" r="1.8"/><circle cx="16" cy="4" r="1.8"/>' },
  { id: 'Pin', label: 'Pin/Mot', key: 'H', svg: '<circle cx="10" cy="10" r="5.5"/><circle cx="10" cy="10" r="1.8"/>' },
  { id: 'Force', label: 'Force', key: 'F', svg: '<line x1="3.5" y1="16.5" x2="16" y2="4"/><polyline points="10,4 16,4 16,10"/>' },
  { id: 'Velocity', label: 'Launch', key: 'I', svg: '<path d="M3 15 Q9.5 4 16.5 12"/><polyline points="13,12 16.5,12 16.5,8.5"/>' },
];
