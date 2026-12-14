/**
 * Key labels that follow the player's keyboard layout. The game reads physical key positions
 * (KeyboardEvent.code): the key where W sits on a US keyboard drives forward on every layout, and on
 * an AZERTY keyboard that key reads Z. Labels come from the browser's layout map where it offers
 * one, else from the letters the keys have typed so far, else from a layout the player picks.
 */
export type Layout = 'auto' | 'qwerty' | 'azerty';

const STORE = 'dirt-sandbox.keys';
const AZERTY: Record<string, string> = { KeyQ: 'A', KeyA: 'Q', KeyW: 'Z', KeyZ: 'W', KeyM: ',' };
let layoutMap: Map<string, string> | null = null;
const typed = new Map<string, string>();
const listeners = new Set<() => void>();
let chosen: Layout = 'auto';
try { chosen = (localStorage.getItem(STORE) as Layout) || 'auto'; } catch { /* storage blocked */ }

const plain = (code: string) => code.replace(/^Key|^Digit/, '');
const notify = () => { for (const f of listeners) f(); };

(navigator as unknown as { keyboard?: { getLayoutMap?: () => Promise<Map<string, string>> } }).keyboard?.getLayoutMap?.()
  .then((m) => { layoutMap = m; notify(); })
  .catch(() => { /* not offered (e.g. inside a frame) */ });

window.addEventListener('keydown', (e) => {
  if (!e.code.startsWith('Key') || e.key.length !== 1 || e.ctrlKey || e.metaKey || e.altKey) return;
  const k = e.key.toUpperCase();
  if (k.toLowerCase() === k.toUpperCase() && !/[,;]/.test(k)) return; // not a letter (dead keys, digits)
  if (typed.get(e.code) !== k) { typed.set(e.code, k); if (chosen === 'auto') notify(); }
}, true);

/** The letter printed on the key at this physical position. */
export function keyLabel(code: string): string {
  if (chosen === 'azerty') return AZERTY[code] ?? plain(code);
  if (chosen === 'qwerty') return plain(code);
  const k = layoutMap?.get(code) ?? typed.get(code);
  return k && k.length === 1 ? k.toUpperCase() : plain(code);
}

export function layout() { return chosen; }
/** The layout the labels show now, by name. */
export function layoutName() {
  const q = keyLabel('KeyQ'), y = keyLabel('KeyY');
  return q === 'A' ? 'AZERTY' : y === 'Z' ? 'QWERTZ' : 'QWERTY';
}
export function setLayout(l: Layout) {
  chosen = l;
  try { localStorage.setItem(STORE, l); } catch { /* storage blocked */ }
  notify();
}
export function onLayoutChange(f: () => void) { listeners.add(f); }

/**
 * Relabels the <kbd> letters inside an element. Each keeps the key position it was written for
 * (a US letter, or data-code), so it can be relabelled again when the layout changes.
 */
export function localize(root: ParentNode) {
  root.querySelectorAll('kbd').forEach((k) => {
    let code = k.dataset.code;
    if (!code) {
      const t = (k.textContent ?? '').trim();
      if (!/^[A-Z]$/.test(t)) return;
      code = k.dataset.code = `Key${t}`;
    }
    if (code.startsWith('Key')) k.textContent = keyLabel(code);
  });
}
