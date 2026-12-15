import { localize, onLayoutChange } from './keys';

/** What the panel shows about the machine being driven. */
export interface HudMachine {
  name: string; model: string; travelLabel: string; loadLabel?: string;
  /** A special machine (unlocked through missions or bought). */
  special?: boolean;
  /** Units of the load and of what has been moved (m³ unless given). */
  loadUnit?: string; movedUnit?: string;
  /** Something that carries no load (the car): the load row is hidden; and the moved row's label. */
  noLoad?: boolean; movedLabel?: string;
  speed: number; load: number; bucketCapacity: number; moved: number;
}

export const HELP: Record<string, string> = {
  EXCAVATOR: `
          <kbd>W</kbd><kbd>S</kbd><span>drive</span>
          <kbd>A</kbd><kbd>D</kbd><span>turn</span>
          <kbd>Q</kbd><kbd>E</kbd><span>swing house</span>
          <kbd>I</kbd><kbd>K</kbd><span>boom up / down</span>
          <kbd>J</kbd><kbd>L</kbd><span>stick in / out</span>
          <kbd>U</kbd><kbd>O</kbd><span>bucket curl / dump</span>`,
  'WALKING EXCAVATOR': `
          <kbd>W</kbd><kbd>S</kbd><span>walk forward / back</span>
          <kbd>A</kbd><kbd>D</kbd><span>turn on the spot</span>
          <kbd>Q</kbd><kbd>E</kbd><span>swing house</span>
          <kbd>I</kbd><kbd>K</kbd><span>boom up / down</span>
          <kbd>J</kbd><kbd>L</kbd><span>stick in / out</span>
          <kbd>U</kbd><kbd>O</kbd><span>bucket curl / dump</span>`,
  'WHEEL LOADER': `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>
          <kbd>I</kbd><kbd>K</kbd><span>lift arm up / down</span>
          <kbd>U</kbd><kbd>O</kbd><span>bucket curl / dump</span>`,
  'BACKHOE LOADER': `
          <kbd>C</kbd><span></span><span>turn the seat: loader / backhoe</span>
          <kbd>T</kbd><kbd>G</kbd><span>stabilisers down / up</span>
          <span class="sub">Facing the loader</span>
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>
          <kbd>I</kbd><kbd>K</kbd><span>loader arm up / down</span>
          <kbd>U</kbd><kbd>O</kbd><span>bucket roll back / dump</span>
          <span class="sub">Facing the backhoe</span>
          <kbd>Q</kbd><kbd>E</kbd><span>swing left / right</span>
          <kbd>I</kbd><kbd>K</kbd><span>boom up / down</span>
          <kbd>J</kbd><kbd>L</kbd><span>dipper in / out</span>
          <kbd>U</kbd><kbd>O</kbd><span>bucket curl / dump</span>`,
  'MOTOR GRADER': `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>
          <kbd>I</kbd><kbd>K</kbd><span>blade up / down</span>
          <kbd>U</kbd><kbd>O</kbd><span>bank blade (left / right end up)</span>
          <kbd>J</kbd><kbd>L</kbd><span>turn the circle (blade angle)</span>
          <kbd>Q</kbd><kbd>E</kbd><span>side-shift blade left / right</span>
          <kbd>T</kbd><kbd>G</kbd><span>front blade up / down</span>
          <kbd>B</kbd><kbd>N</kbd><span>ripper up / down</span>`,
  BULLDOZER: `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse</span>
          <kbd>A</kbd><kbd>D</kbd><span>turn</span>
          <kbd>I</kbd><kbd>K</kbd><span>blade up / down</span>
          <kbd>U</kbd><kbd>O</kbd><span>blade pitch back / forward</span>
          <kbd>Q</kbd><kbd>E</kbd><span>tilt blade (left / right end up)</span>`,
  'DUMP TRUCK': `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse (brake)</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>
          <kbd>I</kbd><kbd>K</kbd><span>tip body up / lower</span>`,
  'HAUL TRUCK': `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse (brake)</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>
          <kbd>I</kbd><kbd>K</kbd><span>tip body up / lower</span>`,
  'SITE CAR': `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse (brake)</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>`,
  'TRUCK CRANE': `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse (brake)</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>
          <kbd>T</kbd><kbd>G</kbd><span>outriggers out and down / up and in</span>
          <kbd>Q</kbd><kbd>E</kbd><span>slew house (boom raised)</span>
          <kbd>I</kbd><kbd>K</kbd><span>boom up / down</span>
          <kbd>J</kbd><kbd>L</kbd><span>hoist up / lower hook</span>
          <kbd>U</kbd><kbd>O</kbd><span>hook on the load / release</span>`,
};

HELP['MOBILE CRANE'] = HELP['TRUCK CRANE'];
HELP['RECOVERY CRANE'] = `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse</span>
          <kbd>A</kbd><kbd>D</kbd><span>turn</span>
          <kbd>Q</kbd><kbd>E</kbd><span>slew house</span>
          <kbd>I</kbd><kbd>K</kbd><span>boom up / down</span>
          <kbd>J</kbd><kbd>L</kbd><span>hoist up / lower both hooks</span>
          <kbd>U</kbd><kbd>O</kbd><span>hook on the load / release</span>`;
HELP.TRANSPORTER = `
          <kbd>W</kbd><kbd>S</kbd><span>drive forward / reverse</span>
          <kbd>A</kbd><kbd>D</kbd><span>steer</span>
          <kbd>K</kbd><span>lower the ramps</span>
          <kbd>I</kbd><span>raise the ramps</span>`;
HELP['CREW WAGON'] = HELP['SITE CAR'];
HELP['CRAWLER DOZER'] = HELP.BULLDOZER;

/** HTML overlay: machine panel, stats and key help. */
export class Hud {
  private el: HTMLElement;
  private speed: HTMLElement;
  private loadBar: HTMLElement;
  private loadText: HTMLElement;
  private moved: HTMLElement;
  private stats: HTMLElement;
  private help: HTMLElement;
  private title: HTMLElement;
  private travel: HTMLElement;
  private keys: HTMLElement;
  private loadLabel: HTMLElement;
  private movedUnit: HTMLElement;
  private loadRow: HTMLElement;
  private movedLabel: HTMLElement;
  private gear: HTMLElement;
  private gearText: HTMLElement;
  private shown = '';
  private simsw: HTMLButtonElement;
  private simShown = '';
  /** Clicked the simulation switch. */
  onSimToggle: (() => void) | null = null;

  constructor() {
    this.el = document.createElement('div');
    this.el.className = 'hud';
    this.el.innerHTML = `
      <div class="panel machine">
        <div class="title" data-k="title"></div>
        <div class="row"><span class="label" data-k="travel">TRACKS</span><span class="big" data-k="speed">0.0</span><span class="unit">km/h</span></div>
        <div class="row" data-k="loadRow"><span class="label" data-k="loadLabel">BUCKET</span>
          <span class="bar"><span data-k="loadBar"></span></span><span class="unit" data-k="loadText">0.00 m³</span></div>
        <div class="row"><span class="label">GEAR</span><span data-k="gear">4</span><span class="unit" data-k="gearText"></span></div>
        <div class="row"><span class="label" data-k="movedLabel">MOVED</span><span data-k="moved">0.0</span><span class="unit" data-k="movedUnit">m³</span></div>
        <div class="hint"><kbd>H</kbd> controls · <kbd data-code="Escape">Esc</kbd> menu</div>
      </div>
      <div class="stats" data-k="stats"></div>
      <button class="simsw" data-k="simsw" title="Run the soil and water simulation on the graphics card (GPU) or the processor (CPU). Key: P"></button>
      <div class="credit">Models (Sketchfab): excavator “Excavator 1” by ✮Unforgettable Name✮, CC BY-NC 4.0 · wheel loader from “bulldozers” by wzah520, CC BY 4.0 · motor grader from “Caterpillar 140H Motor Grader” by Stanz, CC BY 4.0 · dump truck from “Kraz 250 dump truck”, haul truck from “Magirus 290 dump truck”, truck crane from “Kraz 250 KS-4562” and mobile crane from “KS-5363 mobile crane”, all by Randonavt, CC BY 4.0 · site car from “1989 Chevrolet Suburban” by Randomness, CC BY 4.0 (markings removed) · crew wagon from “1970 Truck” by Raphael Escamilla, CC BY 4.0 · walking excavator from “Interplanetary Excavator” by Nordban, CC BY-NC 4.0 · backhoe loader from “JCB Backhoe loader” by sarvesh12, CC BY 4.0 (markings removed) · bulldozer from “Bulldozer” by semyon.kan, CC BY 4.0 · crawler dozer from “DT 75” by Stanz, CC BY 4.0 · recovery crane from “Military "HDTT" Goliath Transport” by Lwifff, CC BY 4.0 (repainted) · transporter from “STL56_ Trailer” by ALI1388, CC BY 4.0 (painted) · trees and plants from “Low Poly Forest” by mikeW, CC BY 4.0 (recoloured) · rocks from “Free Pack - Rocks Stylized” by PolyOne Studio, CC BY 4.0 (recoloured) · sounds from CC0 field recordings on Freesound by Ryding, cpark12, C-V, kyles, eZZin, MillennialGhost and others (full list in sounds/CREDITS.txt)</div>
      <div class="panel help" data-k="help">
        <div class="title">CONTROLS</div>
        <div class="grid" data-k="keys"></div>
        <div class="grid" style="margin-top: 6px">
          <kbd>1</kbd><kbd>4</kbd><span>gear 1–4 (slow … full speed)</span>
          <kbd>F</kbd><span></span><span>cruise control on / off (<kbd>S</kbd> stops)</span>
          <kbd>V</kbd><span></span><span>switch machine (or click its picture at the top)</span>
          <kbd>R</kbd><span></span><span>reset machine</span>
          <kbd>M</kbd><span></span><span>mute</span>
          <kbd>P</kbd><span></span><span>simulation on GPU / CPU</span>
          <kbd>X</kbd><span></span><span>contour lines on / off</span>
          <span class="mouse">drag</span><span></span><span>orbit camera · wheel zoom</span>
        </div>
        <div class="foot">Gamepad: ISO layout · RT/LT drive · RB/LB turn · X/B gear down / up · A cruise · View: switch machine</div>
      </div>`;
    document.body.appendChild(this.el);
    localize(this.el);
    onLayoutChange(() => localize(this.el));
    const q = (k: string) => this.el.querySelector(`[data-k="${k}"]`) as HTMLElement;
    this.speed = q('speed'); this.loadBar = q('loadBar'); this.loadText = q('loadText');
    this.moved = q('moved'); this.stats = q('stats'); this.help = q('help');
    this.title = q('title'); this.travel = q('travel'); this.keys = q('keys'); this.loadLabel = q('loadLabel');
    this.gear = q('gear'); this.gearText = q('gearText');
    this.movedUnit = q('movedUnit'); this.loadRow = q('loadRow'); this.movedLabel = q('movedLabel');
    this.simsw = q('simsw') as HTMLButtonElement;
    this.simsw.addEventListener('click', () => { this.onSimToggle?.(); this.simsw.blur(); });
  }

  /** The simulation switch: where it runs now, and whether the GPU can be chosen at all. */
  setSim(gpu: boolean, available: boolean) {
    const k = `${gpu}${available}`;
    if (k === this.simShown) return;
    this.simShown = k;
    this.simsw.innerHTML = `SIMULATION <b class="${gpu ? 'on' : ''}">GPU</b><b class="${gpu ? '' : 'on'}">CPU</b>`;
    this.simsw.disabled = !available;
    this.simsw.title = available
      ? 'CPU: soil and water are solved on worker threads across the processor\'s cores; the GPU only draws. GPU: they are solved on the graphics card instead. (P)'
      : 'This browser offers no GPU simulation (WebGPU / float textures): soil and water run on CPU worker threads.';
  }

  /** Hides the driving panels while the garage is open (the credits stay). */
  setGarage(on: boolean) { this.el.classList.toggle('garage', on); }
  /** Shows or hides the frame-rate and simulation line. */
  setStatsVisible(on: boolean) { this.stats.style.display = on ? '' : 'none'; }

  toggleHelp() { this.help.classList.toggle('hidden'); }

  update(ex: HudMachine, particles: number, fps: number, muted: boolean, gear?: { gear: number; of: number; top: number; cruise: boolean }, sim = '') {
    if (this.shown !== ex.name + ex.travelLabel + (ex.loadLabel ?? '')) {
      this.shown = ex.name + ex.travelLabel + (ex.loadLabel ?? '');
      this.title.innerHTML = `${ex.name} <span class="model">${ex.model}</span>${ex.special ? ' <span class="special">SPECIAL</span>' : ''}`;
      this.travel.textContent = ex.travelLabel;
      this.loadLabel.textContent = ex.loadLabel ?? 'BUCKET';
      this.keys.innerHTML = HELP[ex.name] ?? '';
      localize(this.keys);
      this.movedUnit.textContent = ex.movedUnit ?? 'm³';
      this.loadRow.style.display = ex.noLoad ? 'none' : '';
      this.movedLabel.textContent = ex.movedLabel ?? 'MOVED';
    }
    this.speed.textContent = (ex.speed * 3.6).toFixed(1);
    const frac = ex.load / ex.bucketCapacity;
    this.loadBar.style.width = `${Math.round(Math.min(1, frac) * 100)}%`;
    this.loadBar.classList.toggle('over', frac > 1);
    this.loadText.textContent = ex.loadUnit === 't'
      ? `${ex.load.toFixed(1)} / ${ex.bucketCapacity.toFixed(1)} t`
      : `${ex.load.toFixed(2)} ${ex.loadUnit ?? 'm³'}`;
    this.moved.textContent = ex.moved.toFixed(1);
    if (gear) {
      this.gear.textContent = `${gear.gear}`;
      this.gearText.innerHTML = `/ ${gear.of} · up to ${(gear.top * 3.6).toFixed(gear.top * 3.6 < 10 ? 1 : 0)} km/h${gear.cruise ? ' · <span class="cruise">CRUISE</span>' : ''}`;
    }
    this.stats.textContent = `${fps.toFixed(0)} fps · ${particles} soil grains${sim ? ` · ${sim}` : ''}${muted ? ' · muted' : ''}`;
  }
}
