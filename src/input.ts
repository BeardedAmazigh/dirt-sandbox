import type { ExcavatorInput } from './excavator';

export type Action = 'reset' | 'help' | 'mute' | 'switch' | 'seat' | 'gear1' | 'gear2' | 'gear3' | 'gear4' | 'gearUp' | 'gearDown' | 'cruise' | 'sim' | 'contours';

/** Keyboard + mouse + gamepad. Gamepad uses the common ISO excavator layout. */
export class Input {
  private keys = new Set<string>();
  private pressed = new Set<Action>();
  private padSwitch = false;
  private padSeat = false;
  private padBtn: boolean[] = [];
  private drag = { active: false, x: 0, y: 0, dx: 0, dy: 0, wheel: 0 };

  constructor(el: HTMLElement) {
    window.addEventListener('keydown', (e) => {
      this.keys.add(e.code);
      if (e.code === 'KeyR') this.pressed.add('reset');
      if (e.code === 'KeyH') this.pressed.add('help');
      if (e.code === 'KeyM') this.pressed.add('mute');
      if (e.code === 'KeyC') this.pressed.add('seat');
      if (!e.repeat) {
        const g = ['Digit1', 'Digit2', 'Digit3', 'Digit4'].indexOf(e.code);
        if (g >= 0) this.pressed.add(`gear${g + 1}` as Action);
        if (e.code === 'KeyF') this.pressed.add('cruise');
        if (e.code === 'KeyP') this.pressed.add('sim');
        if (e.code === 'KeyX') this.pressed.add('contours');
      }
      if (e.code === 'KeyV' || e.code === 'Tab') { this.pressed.add('switch'); e.preventDefault(); }
    });
    window.addEventListener('keyup', (e) => this.keys.delete(e.code));
    window.addEventListener('blur', () => this.keys.clear());
    el.addEventListener('pointerdown', (e) => {
      this.drag.active = true; this.drag.x = e.clientX; this.drag.y = e.clientY;
      el.setPointerCapture(e.pointerId);
    });
    el.addEventListener('pointermove', (e) => {
      if (!this.drag.active) return;
      this.drag.dx += e.clientX - this.drag.x; this.drag.dy += e.clientY - this.drag.y;
      this.drag.x = e.clientX; this.drag.y = e.clientY;
    });
    el.addEventListener('pointerup', () => { this.drag.active = false; });
    el.addEventListener('wheel', (e) => { this.drag.wheel += e.deltaY; e.preventDefault(); }, { passive: false });
    el.addEventListener('contextmenu', (e) => e.preventDefault());
  }

  private axis(neg: string, pos: string) {
    return (this.keys.has(pos) ? 1 : 0) - (this.keys.has(neg) ? 1 : 0);
  }

  read(out: ExcavatorInput) {
    out.throttle = this.axis('KeyS', 'KeyW');
    out.steer = this.axis('KeyA', 'KeyD');
    out.swing = this.axis('KeyE', 'KeyQ');
    out.boom = this.axis('KeyK', 'KeyI');
    out.stick = this.axis('KeyJ', 'KeyL');
    out.bucket = this.axis('KeyU', 'KeyO');
    out.aux1 = this.axis('KeyG', 'KeyT');
    out.aux2 = this.axis('KeyN', 'KeyB');

    const pad = navigator.getGamepads?.().find((p) => p && p.connected);
    if (pad) {
      const dz = (v: number) => (Math.abs(v) < 0.15 ? 0 : v);
      const [lx, ly, rx, ry] = [0, 1, 2, 3].map((i) => dz(pad.axes[i] ?? 0));
      // ISO: left stick X = swing, left Y = stick; right Y = boom, right X = bucket.
      if (lx) out.swing = -lx;
      if (ly) out.stick = -ly;
      if (ry) out.boom = -ry;
      if (rx) out.bucket = rx;
      const rt = pad.buttons[7]?.value ?? 0, lt = pad.buttons[6]?.value ?? 0;
      if (rt || lt) out.throttle = rt - lt;
      const rb = pad.buttons[5]?.pressed ? 1 : 0, lb = pad.buttons[4]?.pressed ? 1 : 0;
      if (rb || lb) out.steer = rb - lb;
      // D-pad: up/down = front tool (push blade), left/right = rear tool (ripper).
      const du = pad.buttons[12]?.pressed ? 1 : 0, dd = pad.buttons[13]?.pressed ? 1 : 0;
      if (du || dd) out.aux1 = du - dd;
      const dl = pad.buttons[14]?.pressed ? 1 : 0, dr = pad.buttons[15]?.pressed ? 1 : 0;
      if (dl || dr) out.aux2 = dl - dr;
      if (pad.buttons[3]?.pressed) this.pressed.add('reset');
      // View/back button: next machine (on press, not while held).
      const sw = !!pad.buttons[8]?.pressed;
      if (sw && !this.padSwitch) this.pressed.add('switch');
      this.padSwitch = sw;
      // Menu/start button: turn the seat round (backhoe loader).
      const seat = !!pad.buttons[9]?.pressed;
      if (seat && !this.padSeat) this.pressed.add('seat');
      this.padSeat = seat;
      // A: cruise control on / off; B / X: gear up / down (on press).
      for (const [b, a] of [[0, 'cruise'], [1, 'gearUp'], [2, 'gearDown']] as [number, Action][]) {
        const down = !!pad.buttons[b]?.pressed;
        if (down && !this.padBtn[b]) this.pressed.add(a);
        this.padBtn[b] = down;
      }
    }
  }

  consume(a: Action) {
    const had = this.pressed.has(a);
    this.pressed.delete(a);
    return had;
  }

  orbit() {
    const o = { dx: this.drag.dx, dy: this.drag.dy, wheel: this.drag.wheel };
    this.drag.dx = 0; this.drag.dy = 0; this.drag.wheel = 0;
    return o;
  }
}
