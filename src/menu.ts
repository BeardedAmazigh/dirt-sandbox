import { layout, setLayout, layoutName, localize, onLayoutChange, type Layout } from './keys';

/** The player's settings, kept in the browser between visits. */
export interface Settings {
  /** Graphics level; 'auto' picks one for the graphics chip and lowers the resolution when it is slow. */
  quality: 'auto' | 'low' | 'medium' | 'high';
  /** Version of the graphics settings (older saves move to 'auto'). */
  gfxVer: number;
  shadows: boolean;
  /** Grass tufts and wild flowers round the camera. */
  grass: boolean;
  /** The frame-rate and simulation line at the top right. */
  stats: boolean;
  /** Camera orbit speed (×) and whether dragging up looks down. */
  sensitivity: number; invertY: boolean;
  /** Volumes 0..1. */
  master: number; machines: number; ambience: number;
  muted: boolean;
  /** Contour lines on the ground, and their spacing (m). */
  contours: boolean; contourStep: number;
  /** The soil threads' solver: the TypeScript one, or the same solver from the Rust core (from the next start). */
  core: 'js' | 'rust';
}

const STORE = 'dirt-sandbox.settings';
export const DEFAULTS: Settings = {
  quality: 'auto', gfxVer: 2, shadows: true, grass: true, stats: true, sensitivity: 1, invertY: false,
  master: 0.8, machines: 1, ambience: 0.8, muted: false,
  contours: true, contourStep: 1,
  core: 'js',
};

export function loadSettings(): Settings {
  try {
    const raw = localStorage.getItem(STORE);
    if (raw) {
      const st: Settings = { ...DEFAULTS, ...JSON.parse(raw) };
      // Saved before there was an automatic level (when HIGH was the default): automatic now.
      if (st.gfxVer !== DEFAULTS.gfxVer) { st.quality = 'auto'; st.gfxVer = DEFAULTS.gfxVer; }
      return st;
    }
  } catch { /* storage blocked or corrupt: defaults */ }
  return { ...DEFAULTS };
}
function saveSettings(s: Settings) {
  try { localStorage.setItem(STORE, JSON.stringify(s)); } catch { /* storage blocked */ }
}

const STYLE = `
.gmenu { position: fixed; inset: 0; z-index: 8; display: flex; align-items: center; justify-content: center; color: #f3ead6;
  font-family: 'Inter', system-ui, sans-serif; background: radial-gradient(ellipse at center, rgba(18,20,22,0.55), rgba(18,20,22,0.88));
  backdrop-filter: blur(3px); transition: opacity 0.2s ease; }
.gmenu.closed { opacity: 0; visibility: hidden; pointer-events: none; transition: opacity 0.15s ease, visibility 0s 0.15s; }
.gmenu button { font: inherit; color: inherit; cursor: pointer; }
.gmenu .box { width: min(560px, calc(100vw - 40px)); max-height: calc(100vh - 60px); overflow: auto; background: rgba(28,32,35,0.94);
  border: 1px solid rgba(255,255,255,0.08); border-radius: 14px; padding: 26px 30px 24px; box-shadow: 0 20px 60px rgba(0,0,0,0.5); }
.gmenu .head { display: flex; align-items: baseline; justify-content: space-between; margin-bottom: 18px; }
.gmenu .title { font-size: 26px; font-weight: 900; letter-spacing: 0.12em; }
.gmenu .title b { color: #e8b04a; }
.gmenu .sub { font-size: 10px; letter-spacing: 0.24em; color: #8f969b; }
.gmenu .list { display: flex; flex-direction: column; gap: 8px; }
.gmenu .item { text-align: left; background: rgba(255,255,255,0.04); border: 1px solid rgba(255,255,255,0.07); border-radius: 9px;
  padding: 12px 16px; font-size: 14px; font-weight: 800; letter-spacing: 0.16em; display: flex; justify-content: space-between; align-items: center; }
.gmenu .item small { font-weight: 500; letter-spacing: 0.04em; color: #8f969b; font-size: 12px; }
.gmenu .item:hover, .gmenu .item:focus-visible { background: rgba(232,176,74,0.14); border-color: rgba(232,176,74,0.5); outline: none; }
.gmenu .item.primary { background: #e8b04a; color: #1d1a14; border-color: #e8b04a; box-shadow: 0 3px 0 #9c6f22; }
.gmenu .item.primary small { color: #5a4318; }
.gmenu .item.primary:hover { background: #f2c062; }
.gmenu .row { display: grid; grid-template-columns: 170px 1fr; align-items: center; gap: 12px; padding: 9px 0; border-bottom: 1px solid rgba(255,255,255,0.05); }
.gmenu .row > span { font-size: 12px; letter-spacing: 0.14em; color: #c9c1ae; font-weight: 700; }
.gmenu .seg { display: flex; gap: 4px; flex-wrap: wrap; }
.gmenu .seg button { background: rgba(255,255,255,0.05); border: 1px solid rgba(255,255,255,0.08); border-radius: 6px; padding: 5px 10px;
  font-size: 11px; font-weight: 800; letter-spacing: 0.14em; color: #b9b2a2; }
.gmenu .seg button.on { background: #e8b04a; color: #1d1a14; border-color: #e8b04a; }
.gmenu .seg button:disabled { opacity: 0.35; cursor: default; }
.gmenu input[type=range] { width: 100%; accent-color: #e8b04a; }
.gmenu .val { font-size: 11px; color: #8f969b; font-variant-numeric: tabular-nums; margin-left: 8px; }
.gmenu .slider { display: flex; align-items: center; }
.gmenu .back { margin-top: 18px; background: none; border: 0; color: #8f969b; font-size: 12px; letter-spacing: 0.18em; font-weight: 800; padding: 6px 0; }
.gmenu .back:hover { color: #e8b04a; }
.gmenu .keys { display: grid; grid-template-columns: auto auto 1fr; gap: 6px 8px; align-items: center; font-size: 13px; color: #e4dccb; }
.gmenu .keys .sub { grid-column: 1 / -1; margin-top: 8px; }
.gmenu .keys span.mouse { grid-column: span 2; font-size: 11px; color: #e8b04a; }
.gmenu kbd { display: inline-block; min-width: 22px; text-align: center; font: 800 11px 'Inter', system-ui, sans-serif; color: #1d1a14;
  background: #efe6d2; border-radius: 4px; padding: 3px 5px; box-shadow: 0 2px 0 #9c9480; }
.gmenu h4 { margin: 18px 0 8px; font-size: 11px; letter-spacing: 0.24em; color: #e8b04a; }
.gmenu .note { font-size: 11px; color: #8f969b; margin-top: 10px; line-height: 1.5; }
`;

type Page = 'main' | 'settings' | 'audio' | 'controls';

/**
 * The pause menu: Esc while driving. The game stands still behind it. Resume, the garage (pick
 * another machine), reset the machine, settings (graphics, camera, keyboard, simulation), audio
 * and the controls.
 */
export class GameMenu {
  readonly el: HTMLElement;
  open = false;
  settings: Settings;
  /** The menu's buttons. */
  onResume: (() => void) | null = null;
  onGarage: (() => void) | null = null;
  onReset: (() => void) | null = null;
  /** Settings changed (applied at once). */
  onChange: ((s: Settings) => void) | null = null;
  /** The simulation switch: whether it can run on the GPU, whether it does, and the switch. */
  sim: { available: () => boolean; onGpu: () => boolean; toggle: () => void } | null = null;
  /** The level AUTO chose and its resolution (shown beside it), e.g. 'MEDIUM 90%'. */
  autoLevel = '';
  /** The keys of the machine being driven (HTML grid rows), for the controls page. */
  machineKeys: (() => { name: string; html: string }) | null = null;
  private box: HTMLElement;
  private page: Page = 'main';

  constructor(private canOpen: () => boolean) {
    this.settings = loadSettings();
    const s = document.createElement('style');
    s.textContent = STYLE;
    document.head.appendChild(s);
    this.el = document.createElement('div');
    this.el.className = 'gmenu closed';
    this.el.innerHTML = '<div class="box"></div>';
    this.box = this.el.firstElementChild as HTMLElement;
    document.body.appendChild(this.el);
    // Clicking the dimmed backdrop resumes.
    this.el.addEventListener('pointerdown', (e) => { if (e.target === this.el) this.close(); });
    // Esc while driving opens it; in the menu it goes back a page, then resumes. (The garage
    // handles its own Esc first and marks the event.)
    window.addEventListener('keydown', (e) => {
      if (e.code !== 'Escape' || e.defaultPrevented) return;
      if (this.open) { if (this.page === 'main') this.close(); else this.show('main'); }
      else if (this.canOpen()) this.openMenu();
      e.preventDefault();
    });
    onLayoutChange(() => { if (this.open) this.show(this.page); });
  }

  openMenu() {
    if (this.open) return;
    this.open = true;
    this.el.classList.remove('closed');
    this.show('main');
  }

  close() {
    if (!this.open) return;
    this.open = false;
    this.el.classList.add('closed');
    (document.activeElement as HTMLElement | null)?.blur?.();
    this.onResume?.();
  }

  /** Update one setting from outside (the M key mutes). */
  set<K extends keyof Settings>(k: K, v: Settings[K]) {
    this.settings[k] = v;
    saveSettings(this.settings);
    if (this.open) this.show(this.page);
  }

  private change<K extends keyof Settings>(k: K, v: Settings[K], redraw = true) {
    this.settings[k] = v;
    saveSettings(this.settings);
    this.onChange?.(this.settings);
    if (redraw) this.show(this.page);
  }

  private show(page: Page) {
    this.page = page;
    const st = this.settings;
    const head = (t: string, sub: string) => `<div class="head"><div class="title">${t}</div><div class="sub">${sub}</div></div>`;
    const back = '<button class="back" data-a="back">◂ BACK</button>';
    const seg = (key: string, opts: [string, string][], cur: string, dis = false) =>
      `<div class="seg" data-seg="${key}">${opts.map(([v, t]) => `<button data-v="${v}" class="${v === cur ? 'on' : ''}" ${dis ? 'disabled' : ''}>${t}</button>`).join('')}</div>`;
    const onOff = (key: keyof Settings) => seg(key, [['1', 'ON'], ['0', 'OFF']], st[key] ? '1' : '0');
    const slider = (key: keyof Settings, min: number, max: number, step: number, fmt: (v: number) => string) =>
      `<div class="slider"><input type="range" data-r="${key}" min="${min}" max="${max}" step="${step}" value="${st[key]}"><span class="val" data-rv="${key}">${fmt(st[key] as number)}</span></div>`;
    const pct = (v: number) => `${Math.round(v * 100)}%`;

    let html = '';
    if (page === 'main') {
      html = head('DIRT <b>SANDBOX</b>', 'PAUSED') + `<div class="list">
        <button class="item primary" data-a="resume">RESUME <small>Esc</small></button>
        <button class="item" data-a="garage">GARAGE <small>pick another machine</small></button>
        <button class="item" data-a="reset">RESET MACHINE <small>back on its wheels where it stands</small></button>
        <button class="item" data-a="settings">SETTINGS <small>graphics · camera · keyboard</small></button>
        <button class="item" data-a="audio">AUDIO <small>${st.muted ? 'muted' : `volume ${pct(st.master)}`}</small></button>
        <button class="item" data-a="controls">CONTROLS <small>keys and mouse</small></button>
        <button class="item" data-a="bench">BENCHMARK <small>about 6 minutes of set scenes, then a report to send</small></button>
      </div>`;
    } else if (page === 'settings') {
      const sim = this.sim;
      html = head('SETTINGS', 'SAVED IN THIS BROWSER') + `
        <div class="row"><span>GRAPHICS</span>${seg('quality', [['auto', `AUTO${st.quality === 'auto' && this.autoLevel ? ` · ${this.autoLevel}` : ''}`], ['low', 'LOW'], ['medium', 'MEDIUM'], ['high', 'HIGH']], st.quality)}</div>
        <div class="row"><span>SHADOWS</span>${onOff('shadows')}</div>
        <div class="row"><span>GRASS &amp; FLOWERS</span>${onOff('grass')}</div>
        <div class="row"><span>FPS / SIM LINE</span>${onOff('stats')}</div>
        <div class="row"><span>CONTOUR LINES</span>${onOff('contours')}</div>
        <div class="row"><span>CONTOUR SPACING</span>${seg('contourStep', [['0.5', '0.5 M'], ['1', '1 M'], ['2', '2 M']], String(st.contourStep), !st.contours)}</div>
        <div class="row"><span>CAMERA SPEED</span>${slider('sensitivity', 0.3, 2.5, 0.1, (v) => `${v.toFixed(1)}×`)}</div>
        <div class="row"><span>INVERT CAMERA</span>${onOff('invertY')}</div>
        <div class="row"><span>KEYBOARD</span>${seg('layout', [['auto', `AUTO${layout() === 'auto' ? ` · ${layoutName()}` : ''}`], ['qwerty', 'QWERTY'], ['azerty', 'AZERTY']], layout())}</div>
        <div class="row"><span>SIMULATION</span>${seg('sim', [['cpu', 'CPU'], ['gpu', 'GPU']], sim?.onGpu() ? 'gpu' : 'cpu', !sim?.available())}</div>
        <div class="row"><span>SOIL SOLVER</span>${seg('core', [['js', 'STANDARD'], ['rust', 'RUST CORE']], st.core)}</div>
        <div class="note">Contour lines follow the ground as you dig, with a bolder line every five; <kbd>X</kbd> turns them on and off. Graphics AUTO picks a level for your graphics chip and lowers the resolution while it can't keep up; LOW drops outlines, smoothing and most shadows for slower computers.${sim?.available() ? '' : ' The GPU simulation needs a browser with WebGPU.'} SOIL SOLVER: RUST CORE runs the same soil physics from the new Rust engine, faster per core (experimental; it applies the next time the game starts).</div>
        ${back}`;
    } else if (page === 'audio') {
      html = head('AUDIO', st.muted ? 'MUTED' : '') + `
        <div class="row"><span>SOUND</span>${seg('muted', [['0', 'ON'], ['1', 'MUTED']], st.muted ? '1' : '0')}</div>
        <div class="row"><span>MASTER</span>${slider('master', 0, 1, 0.05, pct)}</div>
        <div class="row"><span>MACHINES</span>${slider('machines', 0, 1, 0.05, pct)}</div>
        <div class="row"><span>RIVER &amp; MEADOW</span>${slider('ambience', 0, 1, 0.05, pct)}</div>
        <div class="note"><kbd>M</kbd> mutes and unmutes at any time.</div>
        ${back}`;
    } else {
      const mk = this.machineKeys?.();
      html = head('CONTROLS', mk ? mk.name : '') + `
        <h4>THIS MACHINE</h4><div class="keys">${mk?.html ?? ''}</div>
        <h4>EVERY MACHINE</h4><div class="keys">
          <kbd>1</kbd><kbd>4</kbd><span>gear 1–4 (slow … full speed)</span>
          <kbd>F</kbd><span></span><span>cruise control on / off (<kbd>S</kbd> stops)</span>
          <kbd>V</kbd><kbd data-code="Tab">Tab</kbd><span>switch machine (or click its picture at the top)</span>
          <kbd>R</kbd><span></span><span>reset machine</span>
          <kbd>H</kbd><span></span><span>show / hide the key help</span>
          <kbd>M</kbd><span></span><span>mute</span>
          <kbd>P</kbd><span></span><span>simulation on GPU / CPU</span>
          <kbd data-code="Escape">Esc</kbd><span></span><span>this menu</span>
          <span class="mouse">drag</span><span>orbit the camera · wheel to zoom</span>
        </div>
        <div class="note">Reversing steers like a car on every machine: <kbd>S</kbd> + <kbd>D</kbd> backs round to the right. Gamepad: RT / LT drive, RB / LB turn, X / B gear down / up, A cruise, View switches machine.</div>
        ${back}`;
    }
    this.box.innerHTML = html;
    localize(this.box);
    this.wire();
    if (page === 'main') (this.box.querySelector('.item.primary') as HTMLElement | null)?.focus();
  }

  private wire() {
    this.box.querySelectorAll<HTMLElement>('[data-a]').forEach((b) => b.addEventListener('click', () => {
      const a = b.dataset.a;
      if (a === 'resume') this.close();
      else if (a === 'garage') { this.open = false; this.el.classList.add('closed'); this.onGarage?.(); }
      else if (a === 'reset') { this.onReset?.(); this.close(); }
      else if (a === 'bench') { const u = new URL(location.href); u.searchParams.set('bench', 'all'); location.href = u.toString(); }
      else if (a === 'back') this.show('main');
      else this.show(a as Page);
    }));
    this.box.querySelectorAll<HTMLElement>('[data-seg]').forEach((g) => g.querySelectorAll<HTMLButtonElement>('button').forEach((b) => b.addEventListener('click', () => {
      const key = g.dataset.seg!, v = b.dataset.v!;
      if (key === 'layout') { setLayout(v as Layout); this.show(this.page); return; }
      if (key === 'sim') { if ((v === 'gpu') !== this.sim?.onGpu()) this.sim?.toggle(); this.show(this.page); return; }
      if (key === 'quality') this.change('quality', v as Settings['quality']);
      else if (key === 'muted') this.change('muted', v === '1');
      else if (key === 'contourStep') this.change('contourStep', parseFloat(v));
      else if (key === 'core') this.change('core', v as Settings['core']);
      else this.change(key as 'shadows', v === '1');
    })));
    this.box.querySelectorAll<HTMLInputElement>('input[data-r]').forEach((r) => r.addEventListener('input', () => {
      const key = r.dataset.r as 'master', v = parseFloat(r.value);
      this.change(key, v, false);
      const lbl = this.box.querySelector(`[data-rv="${key}"]`);
      if (lbl) lbl.textContent = key === 'sensitivity' as string ? `${v.toFixed(1)}×` : `${Math.round(v * 100)}%`;
    }));
  }
}
