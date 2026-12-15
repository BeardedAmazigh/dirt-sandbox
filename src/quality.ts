import * as THREE from 'three';

/** What each graphics level draws. */
export interface Preset {
  /** Multisampling of the scene (samples a pixel). */
  samples: number;
  /** Ink outlines round machines, trees and rocks (an extra pass over them). */
  outlines: boolean;
  /** Sun shadow map size (texels a side). */
  shadowMap: number;
  /** Share of grass tufts drawn. */
  grass: number;
  /** Trees cast shadows within this distance of the camera (m). */
  treeShadows: number;
  /** Machines cast shadows within this distance of the camera (m). */
  machineShadows: number;
  /** Highest render resolution, as a share of the screen's (device pixels, at most 2 a CSS pixel). */
  maxScale: number;
  /** The lowest the automatic resolution may go. */
  minScale: number;
}

export const PRESETS: Record<'low' | 'medium' | 'high', Preset> = {
  high: { samples: 4, outlines: true, shadowMap: 2048, grass: 1, treeShadows: 48, machineShadows: 90, maxScale: 1, minScale: 1 },
  medium: { samples: 2, outlines: true, shadowMap: 2048, grass: 0.65, treeShadows: 30, machineShadows: 50, maxScale: 1, minScale: 1 },
  low: { samples: 0, outlines: false, shadowMap: 1024, grass: 0.4, treeShadows: 16, machineShadows: 30, maxScale: 0.8, minScale: 0.8 },
};

/**
 * The graphics chip's name as the browser reports it ('' if hidden), and whether it looks like one
 * built into the processor (sharing the computer's memory): Intel HD/UHD/Iris, AMD's Radeon Vega and
 * "Radeon Graphics" APUs, phone and tablet chips, or a software renderer.
 */
export function gpuInfo(gl: THREE.WebGLRenderer): { name: string; integrated: boolean } {
  let name = '';
  try {
    const ctx = gl.getContext();
    const ext = ctx.getExtension('WEBGL_debug_renderer_info');
    name = String(ext ? ctx.getParameter(ext.UNMASKED_RENDERER_WEBGL) : ctx.getParameter(ctx.RENDERER));
  } catch { /* hidden */ }
  const integrated = /Intel|UHD|Iris|Vega \d+ Graphics|Radeon\(TM\) Graphics|Radeon Graphics|Mali|Adreno|PowerVR|SwiftShader|llvmpipe|Basic Render/i.test(name);
  return { name, integrated };
}

/**
 * Automatic resolution: watches how long frames take and how much of that the game's own code (the
 * simulation, and handing the frame to the graphics chip) accounts for. Frames slower than the
 * target while that code takes well under the frame mean the graphics chip is what holds them up:
 * the scene is drawn at a lower resolution (down to `min`). When frames are back on time for a
 * while, it climbs back up. When the processor is what is slow, the resolution is left alone,
 * since lowering it would only blur the picture.
 */
export class AutoScale {
  scale = 1;
  private frames = 0; private frameMs = 0; private cpuMs = 0;
  private t = 0; private calm = 0; private holdUp = 0;

  constructor(public min: number, public max: number) { this.scale = max; }

  /** Call once a frame: `dt` the frame's length (s), `cpu` the game's own time in it (ms). Returns true if the scale changed. */
  update(dt: number, cpu: number): boolean {
    this.frames++; this.frameMs += dt * 1000; this.cpuMs += cpu; this.t += dt;
    this.holdUp = Math.max(0, this.holdUp - dt);
    if (this.t < 1.5) return false;
    const frame = this.frameMs / this.frames, own = this.cpuMs / this.frames;
    this.frames = 0; this.frameMs = 0; this.cpuMs = 0; const span = this.t; this.t = 0;
    const before = this.scale;
    if (frame > 1000 / 52 && own < frame * 0.7 && this.scale > this.min) {
      this.scale = Math.max(this.min, this.scale - (frame > 1000 / 35 ? 0.15 : 0.08));
      this.calm = 0; this.holdUp = 12;
    } else if (frame < 1000 / 57) {
      this.calm += span;
      if (this.calm > 5 && this.holdUp <= 0 && this.scale < this.max) { this.scale = Math.min(this.max, this.scale + 0.05); this.calm = 0; }
    } else this.calm = 0;
    return this.scale !== before;
  }
}
