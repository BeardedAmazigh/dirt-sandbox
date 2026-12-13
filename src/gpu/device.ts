/**
 * The GPU device for the simulations (WebGPU compute). Rendering stays on three.js's WebGL2
 * renderer; the soil grains are solved here. Requested once at start-up.
 */

let device: GPUDevice | null = null;
let info = 'none';

/** Ask the browser for a WebGPU device, preferring the fast GPU. Null when there is none. */
export async function initGpu(): Promise<GPUDevice | null> {
  if (device) return device;
  try {
    const gpu = (navigator as Navigator & { gpu?: GPU }).gpu;
    if (!gpu) return null;
    const adapter = await gpu.requestAdapter({ powerPreference: 'high-performance' });
    if (!adapter) return null;
    const L = adapter.limits;
    device = await adapter.requestDevice({
      requiredLimits: {
        maxStorageBufferBindingSize: Math.min(L.maxStorageBufferBindingSize, 256 << 20),
        maxBufferSize: Math.min(L.maxBufferSize, 256 << 20),
      },
    });
    const ai = (adapter as GPUAdapter & { info?: GPUAdapterInfo }).info;
    info = ai ? [ai.vendor, ai.architecture, ai.description].filter(Boolean).join(' ') || 'gpu' : 'gpu';
    device.lost.then((e) => { console.warn('GPU device lost:', e.message); device = null; });
    device.addEventListener('uncapturederror', (e) => console.error('WebGPU:', (e as GPUUncapturedErrorEvent).error.message));
    return device;
  } catch (e) {
    console.warn('WebGPU unavailable', e);
    return null;
  }
}

export function gpuInfo() { return info; }
