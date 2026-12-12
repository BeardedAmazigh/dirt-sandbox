import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';

/**
 * Trees, bushes, grass and flowers taken from "Low Poly Forest" by mikeW (CC BY 4.0) and
 * recoloured to the game's palette by tools/prep-vegetation.mjs. Each node is one plant,
 * standing on y = 0, with flat per-face colours in COLOR_0.
 */

export type Species = 'pine' | 'broad' | 'birch';
export interface Dims { trunkR: number; trunkH: number; crownY: number; crownR: number; crownH: number; top: number }

export interface Vegetation {
  /** Plant geometry by node name: pine0..2, broad0..2, birch0..2 (+ "_far"), bush, grass, flower0, flower1. */
  geo: Map<string, THREE.BufferGeometry>;
  /** Measured sizes of each tree species at scale 1. */
  dims: Partial<Record<Species, Dims>>;
}

/** Loads a pack of flat-coloured models (vegetation.glb, rocks.glb): geometry by node name, plus any measured sizes. */
export async function loadModelPack(url: string): Promise<Vegetation> {
  const gltf = await new GLTFLoader().loadAsync(url);
  const geo = new Map<string, THREE.BufferGeometry>();
  gltf.scene.updateMatrixWorld(true);
  gltf.scene.traverse((o) => {
    const mesh = o as THREE.Mesh;
    if (!mesh.isMesh) return;
    let g = mesh.geometry.clone();
    g.applyMatrix4(mesh.matrixWorld);
    if (g.index) g = g.toNonIndexed();
    for (const k of Object.keys(g.attributes)) if (k !== 'position' && k !== 'color') g.deleteAttribute(k);
    g.computeVertexNormals();
    g.computeBoundingSphere();
    geo.set(mesh.name || o.parent?.name || '', g);
  });
  const extras = (gltf.parser.json.asset?.extras ?? {}) as { dims?: Vegetation['dims'] };
  return { geo, dims: extras.dims ?? {} };
}
