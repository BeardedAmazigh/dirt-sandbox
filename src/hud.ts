import type { Excavator } from './excavator';

/** HTML overlay: machine panel, stats and key help. */
export class Hud {
  private el: HTMLElement;
  private speed: HTMLElement;
  private loadBar: HTMLElement;
  private loadText: HTMLElement;
  private moved: HTMLElement;
  private stats: HTMLElement;
  private help: HTMLElement;

  constructor() {
    this.el = document.createElement('div');
    this.el.className = 'hud';
    this.el.innerHTML = `
      <div class="panel machine">
        <div class="title">EXCAVATOR <span class="model">EX-22</span></div>
        <div class="row"><span class="label">TRACKS</span><span class="big" data-k="speed">0.0</span><span class="unit">km/h</span></div>
        <div class="row"><span class="label">BUCKET</span>
          <span class="bar"><span data-k="loadBar"></span></span><span class="unit" data-k="loadText">0.00 m³</span></div>
        <div class="row"><span class="label">MOVED</span><span data-k="moved">0.0</span><span class="unit">m³</span></div>
        <div class="hint"><kbd>H</kbd> controls</div>
      </div>
      <div class="stats" data-k="stats"></div>
      <div class="credit">Excavator model: “Excavator 1” by ✮Unforgettable Name✮ (Sketchfab), CC BY-NC 4.0</div>
      <div class="panel help" data-k="help">
        <div class="title">CONTROLS</div>
        <div class="grid">
          <kbd>W</kbd><kbd>S</kbd><span>drive</span>
          <kbd>A</kbd><kbd>D</kbd><span>turn</span>
          <kbd>Q</kbd><kbd>E</kbd><span>swing house</span>
          <kbd>I</kbd><kbd>K</kbd><span>boom up / down</span>
          <kbd>J</kbd><kbd>L</kbd><span>stick in / out</span>
          <kbd>U</kbd><kbd>O</kbd><span>bucket curl / dump</span>
          <kbd>R</kbd><span></span><span>reset machine</span>
          <kbd>M</kbd><span></span><span>mute</span>
          <span class="mouse">drag</span><span></span><span>orbit camera · wheel zoom</span>
        </div>
        <div class="foot">Gamepad: ISO layout · RT/LT drive · RB/LB turn</div>
      </div>`;
    document.body.appendChild(this.el);
    const q = (k: string) => this.el.querySelector(`[data-k="${k}"]`) as HTMLElement;
    this.speed = q('speed'); this.loadBar = q('loadBar'); this.loadText = q('loadText');
    this.moved = q('moved'); this.stats = q('stats'); this.help = q('help');
  }

  toggleHelp() { this.help.classList.toggle('hidden'); }

  update(ex: Excavator, particles: number, fps: number, muted: boolean) {
    this.speed.textContent = (ex.speed * 3.6).toFixed(1);
    const frac = ex.load / ex.bucketCapacity;
    this.loadBar.style.width = `${Math.round(frac * 100)}%`;
    this.loadText.textContent = `${ex.load.toFixed(2)} m³`;
    this.moved.textContent = ex.moved.toFixed(1);
    this.stats.textContent = `${fps.toFixed(0)} fps · ${particles} dirt particles${muted ? ' · muted' : ''}`;
  }
}
