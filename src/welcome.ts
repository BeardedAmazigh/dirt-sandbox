import { layout, layoutName, localize, onLayoutChange, setLayout, type Layout } from './keys';
import { HELP } from './hud';

/** What the welcome screen shows of a machine (read from the machine itself). */
export interface ShowMachine {
  name: string; model: string; travelLabel: string; loadLabel?: string; loadUnit?: string;
  special?: boolean; noLoad?: boolean; bucketCapacity: number; topSpeed: number;
  body: { mass(): number };
}

interface About { kind: string; blurb: string }
const ABOUT: Record<string, About> = {
  EXCAVATOR: { kind: 'DIG', blurb: 'A crawler excavator. Swing the house round, reach out with boom and stick and carve the ground away a bucket at a time: dig pits and ponds, build heaps, load the trucks.' },
  'WHEEL LOADER': { kind: 'LOAD', blurb: 'Quick on four big tyres. Drive into loose dirt to fill the bucket, lift it high and tip it into a truck or onto a heap.' },
  'BACKHOE LOADER': { kind: 'DIG · LOAD', blurb: 'Two machines in one: a loader bucket at the front, a digging arm at the back. Turn the seat to change ends, and put the stabilisers down before you dig.' },
  BULLDOZER: { kind: 'PUSH', blurb: 'The heavyweight. Drop the blade and shove whole banks of earth across the site. Its steel tracks grip hard on slopes and press ruts into the ground they cross.' },
  'CRAWLER DOZER': { kind: 'PUSH', blurb: 'A small, nimble dozer on narrow tracks, for tidy grading, trimming banks and tight corners.' },
  'MOTOR GRADER': { kind: 'GRADE', blurb: 'A long blade slung under the frame, to cut and level roads. Angle it, bank it, slide it sideways, and rip hard ground with the ripper at the back.' },
  'DUMP TRUCK': { kind: 'HAUL', blurb: 'A six-wheeled tipper. Get it loaded, drive the dirt to where it is needed and raise the body to dump it.' },
  'HAUL TRUCK': { kind: 'HAUL', blurb: 'A bigger tipper for heavier loads and longer runs across the valley.' },
  'TRUCK CRANE': { kind: 'LIFT', blurb: 'A crane on a truck. Drive to the job, set the outriggers down, raise the boom and lift rocks, logs, pipes and yard kit on its hook.' },
  'MOBILE CRANE': { kind: 'LIFT', blurb: 'The heavy lifter: a long boom and 45 t of counterweight. Set the outriggers down and it lifts the other machines, even the bulldozer, with the boom raised steep.' },
  'RECOVERY CRANE': { kind: 'LIFT · RECOVER', blurb: 'A crane on heavy tracks, with a house that turns right round and a stout boom with two hooks. It goes where trucks cannot, hooks onto stuck or toppled machines and lifts them out, level, from both hooks.' },
  TRANSPORTER: { kind: 'HAUL · MACHINES', blurb: 'An eight-wheel-drive tractor with a six-axle low trailer. Lower the ramps, drive a machine up onto the timber deck, raise them and take it across the valley.' },
  'SITE CAR': { kind: 'DRIVE', blurb: 'A tough four-by-four for getting round the valley fast, over fields, through fords and up the tracks.' },
  'CREW WAGON': { kind: 'DRIVE', blurb: 'An old crew truck with a long bed. Slow, sturdy and happy off the road.' },
  'WALKING EXCAVATOR': { kind: 'DIG · SPECIAL', blurb: 'An excavator that walks on four hydraulic legs. It strides over ground no tracked machine could cross, and its huge bucket moves hillsides.' },
};

const STYLE = `
.welcome { position: fixed; inset: 0; pointer-events: none; color: #f3ead6; font-family: 'Inter', system-ui, sans-serif; z-index: 5;
  background: linear-gradient(90deg, rgba(18,20,22,0.82) 0%, rgba(18,20,22,0.55) 26%, rgba(18,20,22,0) 48%),
              linear-gradient(0deg, rgba(18,20,22,0.85) 0%, rgba(18,20,22,0.35) 24%, rgba(18,20,22,0) 40%);
  transition: opacity 0.35s ease; }
.welcome.closed { opacity: 0; visibility: hidden; transition: opacity 0.25s ease, visibility 0s 0.25s; }
.welcome button { font: inherit; color: inherit; cursor: pointer; pointer-events: auto; }
.welcome .brand { position: absolute; left: 44px; top: 34px; }
.welcome .word { font-size: 44px; font-weight: 900; letter-spacing: 0.08em; line-height: 0.95; text-shadow: 0 3px 0 #1d1a14, 0 8px 24px rgba(0,0,0,0.4); }
.welcome .word b { color: #e8b04a; display: block; }
.welcome .tag { margin-top: 10px; font-size: 13px; color: #c9c1ae; letter-spacing: 0.04em; max-width: 340px; line-height: 1.45; }
.welcome .detail { position: absolute; left: 44px; top: 190px; width: 390px; max-height: calc(100vh - 400px); overflow: auto; pointer-events: auto; }
.welcome .chip { display: inline-block; font-size: 10px; font-weight: 800; letter-spacing: 0.22em; color: #1d1a14; background: #e8b04a; padding: 3px 8px; border-radius: 3px; }
.welcome .name { margin-top: 10px; font-size: 32px; font-weight: 900; letter-spacing: 0.04em; line-height: 1.05; }
.welcome .model { font-size: 12px; letter-spacing: 0.3em; color: #8f969b; margin-top: 4px; }
.welcome .blurb { margin-top: 12px; font-size: 14px; line-height: 1.55; color: #e4dccb; }
.welcome .specs { display: grid; grid-template-columns: repeat(auto-fit, minmax(84px, 1fr)); gap: 8px; margin-top: 16px; }
.welcome .spec { background: rgba(28,32,35,0.86); border: 1px solid rgba(255,255,255,0.08); border-radius: 8px; padding: 8px 10px; }
.welcome .spec i { display: block; font-style: normal; font-size: 9px; letter-spacing: 0.22em; color: #8f969b; }
.welcome .spec span { font-size: 17px; font-weight: 800; font-variant-numeric: tabular-nums; }
.welcome .spec small { font-size: 11px; color: #b9b2a2; margin-left: 3px; }
.welcome .actions { display: flex; align-items: center; gap: 14px; margin-top: 18px; }
.welcome .drive { background: #e8b04a; color: #1d1a14; border: 0; border-radius: 8px; padding: 12px 26px; font-weight: 900; font-size: 15px; letter-spacing: 0.18em; box-shadow: 0 4px 0 #9c6f22, 0 10px 24px rgba(0,0,0,0.35); }
.welcome .drive:hover { background: #f2c062; }
.welcome .drive:active { transform: translateY(2px); box-shadow: 0 2px 0 #9c6f22; }
.welcome .keyhint { font-size: 11px; color: #8f969b; }
.welcome .ctl { position: absolute; right: 18px; top: 62px; max-width: 300px; background: rgba(28,32,35,0.86); border: 1px solid rgba(255,255,255,0.08); border-radius: 8px; padding: 10px 12px; }
.welcome .ctl .t { font-size: 10px; letter-spacing: 0.28em; color: #e8b04a; font-weight: 700; margin-bottom: 6px; }
.welcome .ctl .grid { display: grid; grid-template-columns: auto auto 1fr; gap: 5px 6px; align-items: center; font-size: 12px; }
.welcome .ctl .sub { grid-column: 1 / -1; margin-top: 3px; font-size: 10px; letter-spacing: 0.12em; color: #e8b04a; text-transform: uppercase; }
.welcome .top { position: absolute; right: 18px; top: 16px; display: flex; gap: 10px; align-items: center; pointer-events: auto; }
.welcome .layout { display: flex; align-items: center; gap: 4px; background: rgba(28,32,35,0.86); border: 1px solid rgba(255,255,255,0.08); border-radius: 6px; padding: 4px 4px 4px 10px; font-size: 10px; font-weight: 700; letter-spacing: 0.18em; color: #8f969b; }
.welcome .layout button { border: 0; background: none; color: #8f969b; font-size: 10px; font-weight: 700; letter-spacing: 0.1em; padding: 4px 7px; border-radius: 4px; }
.welcome .layout button.on { background: #e8b04a; color: #1d1a14; }
.welcome .rail-wrap { position: absolute; left: 0; right: 0; bottom: 26px; pointer-events: none; }
.welcome .rail-head { display: flex; align-items: baseline; gap: 14px; margin: 0 44px 8px; }
.welcome .rail-head .t { font-size: 11px; letter-spacing: 0.32em; color: #e8b04a; font-weight: 700; }
.welcome .rail-head .n { font-size: 11px; color: #8f969b; letter-spacing: 0.1em; }
.welcome .rail { display: flex; gap: 10px; overflow-x: auto; padding: 6px 44px 10px; pointer-events: auto; scroll-behavior: smooth; scrollbar-width: thin; scrollbar-color: #e8b04a33 transparent; }
.welcome .card { flex: 0 0 156px; text-align: left; background: rgba(28,32,35,0.9); border: 1px solid rgba(255,255,255,0.08); border-radius: 10px; padding: 0; overflow: hidden;
  transition: transform 0.15s ease, border-color 0.15s ease, box-shadow 0.15s ease; }
.welcome .card:hover { transform: translateY(-3px); border-color: rgba(232,176,74,0.5); }
.welcome .card.sel { border-color: #e8b04a; box-shadow: 0 0 0 2px #e8b04a, 0 10px 24px rgba(0,0,0,0.4); transform: translateY(-4px); }
.welcome .card canvas { display: block; width: 156px; height: 96px; background: linear-gradient(#a9c8dd, #d8e6ee); }
.welcome .card .cn { padding: 7px 9px 1px; font-size: 11px; font-weight: 800; letter-spacing: 0.08em; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
.welcome .card .ck { padding: 0 9px 8px; font-size: 9px; letter-spacing: 0.2em; color: #8f969b; }
.welcome .card .ck em { font-style: normal; color: #1d1a14; background: #e8b04a; padding: 0 4px; border-radius: 2px; margin-left: 4px; }
@media (max-height: 640px), (max-width: 1100px) { .welcome .ctl { display: none; } }
@media (max-height: 760px) { .welcome .detail { top: 160px; } .welcome .word { font-size: 36px; } }
@media (max-width: 760px) { .welcome .detail { width: auto; right: 20px; left: 20px; } .welcome .brand { left: 20px; } }
`;

/**
 * The welcome screen and garage: the game's title over the live valley, every machine on a rail of
 * cards with a picture taken in the game, and the chosen one's story, figures and controls. The
 * camera circles the chosen machine behind it. Opens at start; Esc brings it back while driving.
 */
export class Welcome {
  readonly el: HTMLElement;
  open = true;
  selected: ShowMachine;
  /** Thumbnails still to take (main takes one a frame). */
  readonly toShoot: { m: ShowMachine; canvas: HTMLCanvasElement }[] = [];
  /** A machine was chosen on the rail. */
  onSelect: ((m: ShowMachine) => void) | null = null;
  /** Drive was pressed. */
  onDrive: ((m: ShowMachine) => void) | null = null;
  /** The garage was opened while driving. */
  onOpen: (() => void) | null = null;
  /** Escape in the garage: back to the machine being driven. */
  onResume: (() => void) | null = null;
  private cards = new Map<ShowMachine, HTMLElement>();
  private q: (k: string) => HTMLElement;
  private started = false;

  constructor(private machines: ShowMachine[], first: ShowMachine) {
    this.selected = first;
    if (!document.getElementById('welcome-style')) {
      const s = document.createElement('style');
      s.id = 'welcome-style'; s.textContent = STYLE;
      document.head.appendChild(s);
    }
    this.el = document.createElement('div');
    this.el.className = 'welcome';
    this.el.innerHTML = `
      <div class="brand"><div class="word">DIRT<b>SANDBOX</b></div>
        <div class="tag">A valley of soil, rock and water that behaves like the real thing. Pick a machine and shape the land.</div></div>
      <div class="top"><div class="layout" data-k="layout">KEYS</div></div>
      <div class="detail">
        <span class="chip" data-k="chip"></span>
        <div class="name" data-k="name"></div>
        <div class="model" data-k="model"></div>
        <div class="blurb" data-k="blurb"></div>
        <div class="specs" data-k="specs"></div>
        <div class="actions"><button class="drive" data-k="drive">DRIVE ▸</button>
          <span class="keyhint"><kbd data-code="Enter">Enter</kbd> drive · <kbd data-code="ArrowLeft">◂</kbd><kbd data-code="ArrowRight">▸</kbd> browse</span></div>
      </div>
      <div class="ctl"><div class="t">CONTROLS</div><div class="grid" data-k="keys"></div></div>
      <div class="rail-wrap"><div class="rail-head"><span class="t">THE FLEET</span><span class="n" data-k="count"></span></div>
        <div class="rail" data-k="rail"></div></div>`;
    document.body.appendChild(this.el);
    this.q = (k: string) => this.el.querySelector(`[data-k="${k}"]`) as HTMLElement;
    this.q('count').textContent = `${machines.length} machines · drag to look around · the menu (Esc) brings you back here`;

    const rail = this.q('rail');
    for (const m of machines) {
      const card = document.createElement('button');
      card.className = 'card';
      const canvas = document.createElement('canvas');
      canvas.width = 312; canvas.height = 192;
      const kind = ABOUT[m.name]?.kind.replace(' · SPECIAL', '') ?? '';
      card.innerHTML = `<div class="cn">${m.name}</div><div class="ck">${m.model} · ${kind}${m.special ? '<em>SPECIAL</em>' : ''}</div>`;
      card.prepend(canvas);
      card.addEventListener('click', () => { this.select(m); card.blur(); });
      card.addEventListener('dblclick', () => this.drive());
      rail.appendChild(card);
      this.cards.set(m, card);
      this.toShoot.push({ m, canvas });
    }
    this.q('drive').addEventListener('click', () => this.drive());

    window.addEventListener('keydown', (e) => {
      // Esc in the garage: back to the machine being driven. (While driving, Esc opens the menu.)
      if (e.code === 'Escape') {
        if (this.open && this.started) { this.hide(); this.onResume?.(); e.preventDefault(); }
        return;
      }
      if (!this.open) return;
      if (e.code === 'ArrowRight' || e.code === 'ArrowLeft') {
        const i = this.machines.indexOf(this.selected), n = this.machines.length;
        this.select(this.machines[(i + (e.code === 'ArrowRight' ? 1 : n - 1)) % n]);
        e.preventDefault();
      } else if (e.code === 'Enter' || e.code === 'NumpadEnter') {
        this.drive();
        e.preventDefault();
      }
    });
    onLayoutChange(() => { this.renderLayout(); localize(this.el); });
    this.renderLayout();
    this.select(first, false);
  }

  private renderLayout() {
    const box = this.q('layout');
    const cur = layout();
    const opts: [Layout, string][] = [['auto', `AUTO${cur === 'auto' ? ` · ${layoutName()}` : ''}`], ['qwerty', 'QWERTY'], ['azerty', 'AZERTY']];
    box.innerHTML = `KEYS ${opts.map(([l, t]) => `<button data-l="${l}" class="${cur === l ? 'on' : ''}">${t}</button>`).join('')}`;
    box.querySelectorAll('button').forEach((b) => b.addEventListener('click', () => { setLayout(b.dataset.l as Layout); b.blur(); }));
  }

  select(m: ShowMachine, notify = true) {
    this.cards.get(this.selected)?.classList.remove('sel');
    this.selected = m;
    const card = this.cards.get(m);
    card?.classList.add('sel');
    card?.scrollIntoView({ block: 'nearest', inline: 'center', behavior: notify ? 'smooth' : 'auto' });
    const a = ABOUT[m.name] ?? { kind: '', blurb: '' };
    this.q('chip').textContent = a.kind;
    this.q('name').textContent = m.name;
    this.q('model').textContent = m.model;
    this.q('blurb').textContent = a.blurb;
    const kmh = m.topSpeed * 3.6;
    const specs = [
      ['WEIGHT', (m.body.mass() / 1000).toFixed(1), 't'],
      ['TOP SPEED', kmh.toFixed(kmh < 10 ? 1 : 0), 'km/h'],
      ['RUNS ON', m.travelLabel === 'BRAKED' ? 'WHEELS' : m.travelLabel, ''],
    ];
    if (!m.noLoad && m.loadUnit !== 't') specs.push([m.loadLabel ?? 'BUCKET', m.bucketCapacity.toFixed(1), 'm³']);
    this.q('specs').innerHTML = specs.map(([l, v, u]) => `<div class="spec"><i>${l}</i><span>${v}</span>${u ? `<small>${u}</small>` : ''}</div>`).join('');
    this.q('keys').innerHTML = HELP[m.name] ?? '';
    localize(this.el);
    if (notify) this.onSelect?.(m);
  }

  drive() {
    this.started = true;
    this.hide();
    this.onDrive?.(this.selected);
  }

  show() {
    this.open = true;
    this.el.classList.remove('closed');
    this.select(this.selected, false);
    this.onSelect?.(this.selected);
  }

  hide() {
    this.open = false;
    this.el.classList.add('closed');
  }

}
