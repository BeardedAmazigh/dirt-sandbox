import { Core, instantiateCore } from './rustSlab';
// The simulation core, built by engine/build.sh (wasm/dirt_core.wasm, as base64: about 60 kB in the
// worker's script) so it loads wherever the game does, with no separate file for the host to serve.
import b64 from './wasm/dirtCore';

/** Load this thread's instance of the Rust simulation core. */
export function loadCore(): Promise<Core> {
  if (typeof WebAssembly === 'undefined') return Promise.reject(new Error('no WebAssembly'));
  const bin = atob(b64);
  const bytes = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
  return instantiateCore(bytes, false);
}
