import { PACES } from './daynight';
import { localize } from './keys';

interface BarMachine { name: string; model: string; special?: boolean }

const STYLE = `
.topbar { position: fixed; left: 50%; top: 10px; transform: translateX(-50%); display: flex; align-items: stretch; gap: 8px;
  pointer-events: none; z-index: 4; font-family: 'Inter', system-ui, sans-serif; color: #f3ead6; }
.topbar.hidden { display: none; }
.topbar .blk { pointer-events: auto; background: rgba(28,32,35,0.86); border: 1px solid rgba(255,255,255,0.08); border-radius: 10px;
  box-shadow: 0 8px 24px rgba(0,0,0,0.25); display: flex; align-items: center; padding: 5px; gap: 4px; }
.topbar button { font: inherit; color: inherit; cursor: pointer; border: 0; background: none; }
.topbar .fleet { overflow-x: auto; max-width: calc(100vw - 330px); scrollbar-width: none; }
.topbar .ico { position: relative; flex: 0 0 auto; width: 52px; height: 34px; padding: 0; border-radius: 7px; overflow: hidden;
  border: 1px solid transparent; background: #3a4045; opacity: 0.78; transition: opacity 0.12s, transform 0.12s, border-color 0.12s; }
.topbar .ico canvas { display: block; width: 100%; height: 100%; }
.topbar .ico:hover { opacity: 1; transform: translateY(1px); border-color: rgba(232,176,74,0.55); }
.topbar .ico.on { opacity: 1; border-color: #e8b04a; box-shadow: 0 0 0 1px #e8b04a; }
.topbar .ico .lamp { position: absolute; right: 3px; top: 3px; width: 7px; height: 7px; border-radius: 50%; background: #ffe7a6;
  box-shadow: 0 0 6px 2px rgba(255,220,140,0.9); display: none; }
.topbar .ico.lit .lamp { display: block; }
.topbar .tip { position: absolute; top: 52px; left: 50%; transform: translateX(-50%); white-space: nowrap; font-size: 10px; letter-spacing: 0.2em;
  font-weight: 700; color: #e8b04a; background: rgba(28,32,35,0.92); padding: 4px 8px; border-radius: 5px; opacity: 0; transition: opacity 0.15s; pointer-events: none; }
.topbar .tip.show { opacity: 1; }
.topbar .time { flex-direction: column; justify-content: center; gap: 2px; padding: 4px 10px; min-width: 84px; }
.topbar .clock { font-size: 18px; font-weight: 800; font-variant-numeric: tabular-nums; letter-spacing: 0.04em; line-height: 1; display: flex; align-items: center; gap: 6px; }
.topbar .clock i { font-style: normal; font-size: 14px; }
.topbar .pace { font-size: 9px; letter-spacing: 0.16em; color: #8f969b; padding: 2px 0 0; text-align: left; }
.topbar .pace b { color: #e8b04a; }
.topbar .lightsw { flex-direction: column; gap: 1px; padding: 4px 8px; font-size: 9px; letter-spacing: 0.18em; color: #8f969b; font-weight: 700; }
.topbar .lightsw .bulb { font-size: 17px; line-height: 1; filter: grayscale(1) brightness(0.8); }
.topbar button.lightsw.on { color: #e8b04a; }
.topbar .lightsw.on .bulb { filter: none; text-shadow: 0 0 8px rgba(255,210,120,0.9); }
.topbar .lightsw:disabled { opacity: 0.35; cursor: default; }
.topbar kbd { font-size: 9px; line-height: 12px; min-width: 10px; padding: 0 3px; }
`;

/**
 * The bar along the top while driving: the clock (click it to change how fast the day goes), the
 * machine's lights, and every machine as a small picture to jump straight into.
 */
export class TopBar {
  readonly el: HTMLElement;
  /** A machine's picture was clicked. */
  onPick: ((i: number) => void) | null = null;
  onLights: (() => void) | null = null;
  onPace: (() => void) | null = null;
  private icons: HTMLButtonElement[] = [];
  private canvases: HTMLCanvasElement[] = [];
  private clock: HTMLElement; private pace: HTMLElement; private lightsw: HTMLButtonElement; private tip: HTMLElement;
  private shown = '';

  constructor(machines: BarMachine[]) {
    const s = document.createElement('style');
    s.textContent = STYLE;
    document.head.appendChild(s);
    this.el = document.createElement('div');
    this.el.className = 'topbar hidden';
    this.el.innerHTML = `
      <button class="blk time" data-k="time" title="Click: how fast the day passes"><span class="clock"><i data-k="sky">☀</i><span data-k="clock">--:--</span></span><span class="pace" data-k="pace"></span></button>
      <button class="blk lightsw" data-k="lights" title="Lights on / off"><span class="bulb">💡</span><span>LIGHTS <kbd>X</kbd></span></button>
      <div class="blk fleet" data-k="fleet"></div>
      <div class="tip" data-k="tip"></div>`;
    document.body.appendChild(this.el);
    const q = (k: string) => this.el.querySelector(`[data-k="${k}"]`) as HTMLElement;
    this.clock = q('clock'); this.pace = q('pace'); this.lightsw = q('lights') as HTMLButtonElement; this.tip = q('tip');
    const fleet = q('fleet');
    machines.forEach((m, i) => {
      const b = document.createElement('button');
      b.className = 'ico';
      const c = document.createElement('canvas');
      c.width = 116; c.height = 76;
      b.append(c);
      const lamp = document.createElement('span'); lamp.className = 'lamp'; b.append(lamp);
      b.addEventListener('click', () => { this.onPick?.(i); b.blur(); });
      b.addEventListener('mouseenter', () => { this.tip.textContent = `${m.name} · ${m.model}`; this.tip.classList.add('show'); });
      b.addEventListener('mouseleave', () => this.tip.classList.remove('show'));
      fleet.append(b);
      this.icons.push(b); this.canvases.push(c);
    });
    q('time').addEventListener('click', (e) => { this.onPace?.(); (e.currentTarget as HTMLElement).blur(); });
    this.lightsw.addEventListener('click', () => { this.onLights?.(); this.lightsw.blur(); });
    localize(this.el);
  }

  /** Copies a machine's card picture into its icon. */
  setPicture(i: number, from: HTMLCanvasElement) {
    const c = this.canvases[i];
    c.getContext('2d')?.drawImage(from, from.width * 0.1, from.height * 0.06, from.width * 0.8, from.height * 0.88, 0, 0, c.width, c.height);
  }

  setVisible(on: boolean) { this.el.classList.toggle('hidden', !on); }

  update(active: number, lit: boolean[], canLight: boolean, clock: string, pace: number, sunUp: boolean) {
    const k = `${active}|${lit.join()}|${canLight}|${clock}|${pace}|${sunUp}`;
    if (k === this.shown) return;
    this.shown = k;
    this.icons.forEach((b, i) => { b.classList.toggle('on', i === active); b.classList.toggle('lit', lit[i]); });
    this.lightsw.classList.toggle('on', lit[active]);
    this.lightsw.disabled = !canLight;
    this.clock.textContent = clock;
    (this.el.querySelector('[data-k="sky"]') as HTMLElement).textContent = sunUp ? '☀' : '☾';
    const p = PACES[pace];
    this.pace.innerHTML = p === 1 ? '<b>REAL TIME</b>' : `<b>×${p}</b> · ${Math.round(1440 / p)} MIN DAY`;
  }
}
