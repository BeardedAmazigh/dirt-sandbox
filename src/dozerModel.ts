import * as THREE from 'three';

/**
 * The crawler dozer, built in code (our own design, no outside model): a tracked tractor with a
 * semi-U blade on push arms and a single-shank ripper behind.
 *
 * Machine frame: +Z forward, +X left, Y up; the origin sits RIDE metres above the bottom of the
 * tracks (the track contacts' rest length), between them, a little ahead of mid-track.
 */
export const DOZER = {
  ride: 0.6,
  halfSpan: 1.2, // track centre lines
  shoeW: 0.6,
  idler: { y: -0.13, z: 1.75, r: 0.47 },
  sprocket: { y: -0.13, z: -1.65, r: 0.47 },
  /** Push-arm trunnions (on the track frames), and the blade pins at lift 0 relative to them. */
  trunnion: new THREE.Vector3(0, -0.2, 0.2),
  pin: new THREE.Vector3(0, -0.05, 2.75),
  /** Cutting edge's middle relative to the blade pins (pitch 0). */
  edge: new THREE.Vector3(0, -0.35, 0.3),
  bladeHalfW: 2.2,
  bladeH: 1.85,
  /** Ripper: where the beam hangs (z), the shank tip below the beam, and the beam's travel. */
  ripperZ: -3.0,
  ripperTip: new THREE.Vector3(0, -1.35, 0.15),
  ripperUp: 1.35, ripperDown: -0.3,
};

export interface DozerPose {
  /** Push arms about their trunnions (rad, + raises the blade). */
  lift: number;
  /** Blade about its pins (rad, + tips its top forward and its edge back under it). */
  pitch: number;
  /** Blade about the machine's long axis (rad, + raises its left end). */
  tilt: number;
  /** Ripper: 0 raised clear … 1 shank fully down. */
  ripper: number;
}

export interface DozerRig {
  model: THREE.Group;
  /** The blade's steel (moldboard), origin at the cutting edge's middle. */
  blade: THREE.Group;
  ripperBeam: THREE.Group;
  pose(p: DozerPose): void;
  /** Belt travel (m) per track [left (+X), right], to run the shoes round. */
  tracks(travel: number[]): void;
}

const C = {
  paint: '#d8a23c', paintDark: '#b98428', dark: '#2a2b2d', under: '#3a3936', steel: '#8f9296',
  edge: '#6f6a64', glass: '#2c4255', black: '#18191a', light: '#f3efd8',
};

export function buildDozer(): DozerRig {
  const std = (color: string, rough = 0.6, metal = 0.1) => new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal });
  const M = {
    paint: std(C.paint, 0.55), paintDark: std(C.paintDark, 0.6), dark: std(C.dark, 0.8), under: std(C.under, 0.85, 0.2),
    steel: std(C.steel, 0.4, 0.6), edge: std(C.edge, 0.5, 0.5), glass: std(C.glass, 0.15, 0.3), black: std(C.black, 0.9),
    light: new THREE.MeshStandardMaterial({ color: C.light, emissive: '#6b6550', roughness: 0.3 }),
  };
  const model = new THREE.Group();
  const box = (parent: THREE.Object3D, m: THREE.Material, x0: number, x1: number, y0: number, y1: number, z0: number, z1: number) => {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0), m);
    mesh.position.set((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
    parent.add(mesh);
    return mesh;
  };
  const cyl = (parent: THREE.Object3D, m: THREE.Material, r: number, len: number, x: number, y: number, z: number, axis: 'x' | 'y' | 'z', seg = 14) => {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, seg), m);
    if (axis === 'x') mesh.rotation.z = Math.PI / 2;
    if (axis === 'z') mesh.rotation.x = Math.PI / 2;
    mesh.position.set(x, y, z);
    parent.add(mesh);
    return mesh;
  };
  /** A bar from a to b (parent frame) with the given cross-section. */
  const bar = (parent: THREE.Object3D, m: THREE.Material, w: number, h: number) => {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, 1), m);
    parent.add(mesh);
    return (a: THREE.Vector3, b: THREE.Vector3) => {
      parent.updateWorldMatrix(true, false);
      mesh.position.copy(a).add(b).multiplyScalar(0.5);
      mesh.scale.z = a.distanceTo(b);
      mesh.lookAt(parent.localToWorld(b.clone()));
    };
  };

  // ---------------------------------------------------------------- undercarriage
  const D = DOZER, I = D.idler, S = D.sprocket;
  const loopZ0 = S.z, loopZ1 = I.z, R = I.r + 0.04; // shoe path: round the wheels, just outside them
  const straight = loopZ1 - loopZ0, loopLen = 2 * straight + 2 * Math.PI * R;
  const PITCH = 0.27, SHOES = Math.round(loopLen / PITCH);
  const shoeGeo = (() => {
    const plate = new THREE.BoxGeometry(D.shoeW, 0.05, PITCH * 0.92);
    const grouser = new THREE.BoxGeometry(D.shoeW, 0.07, 0.05);
    grouser.translate(0, -0.055, 0);
    const g = new THREE.BufferGeometry();
    const parts = [plate, grouser].map((p) => p.toNonIndexed());
    const pos = parts.flatMap((p) => Array.from(p.getAttribute('position').array as Float32Array));
    const nrm = parts.flatMap((p) => Array.from(p.getAttribute('normal').array as Float32Array));
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute('normal', new THREE.Float32BufferAttribute(nrm, 3));
    return g;
  })();
  const shoes = new THREE.InstancedMesh(shoeGeo, M.under, SHOES * 2);
  shoes.castShadow = shoes.receiveShadow = true;
  shoes.frustumCulled = false;
  model.add(shoes);
  const shoeAt = (s: number, out: THREE.Vector3, tan: THREE.Vector3) => {
    // Bottom run forwards, round the idler, top run backwards, round the sprocket.
    s = ((s % loopLen) + loopLen) % loopLen;
    if (s < straight) { out.set(0, I.y - R, loopZ0 + s); tan.set(0, 0, 1); return; }
    s -= straight;
    if (s < Math.PI * R) { const a = s / R; out.set(0, I.y - R * Math.cos(a), loopZ1 + R * Math.sin(a)); tan.set(0, Math.sin(a), Math.cos(a)); return; }
    s -= Math.PI * R;
    if (s < straight) { out.set(0, I.y + R, loopZ1 - s); tan.set(0, 0, -1); return; }
    s -= straight;
    const a = s / R;
    out.set(0, S.y + R * Math.cos(a), loopZ0 - R * Math.sin(a)); tan.set(0, -Math.sin(a), -Math.cos(a));
  };
  const mtx = new THREE.Matrix4(), qq = new THREE.Quaternion(), pp = new THREE.Vector3(), tt = new THREE.Vector3(), one = new THREE.Vector3(1, 1, 1);
  const up = new THREE.Vector3(), xAxis = new THREE.Vector3(1, 0, 0), basis = new THREE.Matrix4();
  const tracks = (travel: number[]) => {
    for (let side = 0; side < 2; side++) {
      const x = side === 0 ? D.halfSpan : -D.halfSpan;
      for (let k = 0; k < SHOES; k++) {
        shoeAt(k * (loopLen / SHOES) + travel[side], pp, tt);
        // Shoe faces outwards from the loop: its grouser points away from the wheels.
        up.set(0, -tt.z, tt.y); // tangent turned a quarter (outward normal is -up)
        qq.setFromRotationMatrix(basis.makeBasis(xAxis, up.negate(), tt));
        pp.x = x;
        shoes.setMatrixAt(side * SHOES + k, mtx.compose(pp, qq, one));
      }
    }
    shoes.instanceMatrix.needsUpdate = true;
  };
  tracks([0, 0]);
  for (const side of [1, -1]) {
    const x = side * D.halfSpan;
    // Track frame, idler, sprocket, rollers.
    box(model, M.under, x - 0.2, x + 0.2, -0.42, 0.02, S.z + 0.2, I.z - 0.25);
    const idler = cyl(model, M.under, I.r - 0.03, 0.42, x, I.y, I.z, 'x', 20);
    idler.castShadow = true;
    cyl(model, M.steel, 0.16, 0.46, x, I.y, I.z, 'x');
    const spr = cyl(model, M.dark, S.r, 0.32, x, S.y, S.z, 'x', 11);
    spr.castShadow = true;
    cyl(model, M.paintDark, 0.22, 0.5, x, S.y, S.z, 'x');
    for (let k = 0; k < 6; k++) cyl(model, M.under, 0.14, 0.44, x, -0.42, S.z + 0.6 + k * ((I.z - S.z - 1.2) / 5), 'x', 12);
    for (const z of [-0.5, 0.7]) cyl(model, M.under, 0.1, 0.3, x, 0.3, z, 'x', 10);
    // Fender over the track.
    box(model, M.paint, side > 0 ? 0.82 : -1.6, side > 0 ? 1.6 : -0.82, 0.38, 0.46, -2.0, 1.95);
  }

  // ---------------------------------------------------------------- tractor
  box(model, M.dark, -0.8, 0.8, -0.15, 0.45, -2.2, 2.35); // main frame
  box(model, M.paint, -0.8, 0.8, 0.45, 1.5, 0.25, 2.4); // engine hood
  box(model, M.paint, -0.66, 0.66, 1.5, 1.62, 0.4, 2.3); // hood top
  box(model, M.black, -0.7, 0.7, 0.55, 1.42, 2.4, 2.46); // radiator grille
  for (let k = 0; k < 6; k++) box(model, M.paintDark, -0.7, 0.7, 0.62 + k * 0.14, 0.67 + k * 0.14, 2.46, 2.5);
  box(model, M.dark, -0.9, 0.9, -0.1, 0.5, 2.35, 2.6); // front frame and guard
  cyl(model, M.black, 0.085, 1.0, -0.45, 2.05, 1.7, 'y'); // exhaust stack
  cyl(model, M.dark, 0.14, 0.32, 0.42, 1.78, 1.5, 'y'); // air precleaner
  // Operator's station.
  box(model, M.paint, -0.9, 0.9, 0.45, 1.05, -1.95, 0.25);
  box(model, M.glass, -0.8, 0.8, 1.05, 2.42, -1.35, 0.15);
  for (const x of [-0.82, 0.82]) for (const z of [-1.37, 0.17]) box(model, M.paintDark, x - 0.05, x + 0.05, 1.05, 2.45, z - 0.05, z + 0.05);
  box(model, M.paint, -0.98, 0.98, 2.42, 2.58, -1.55, 0.38); // roof
  for (const x of [-0.6, 0.6]) {
    box(model, M.light, x - 0.12, x + 0.12, 2.6, 2.72, 0.2, 0.3);
    box(model, M.light, x - 0.12, x + 0.12, 2.6, 2.72, -1.48, -1.38);
  }
  box(model, M.paint, -0.95, 0.95, 0.45, 1.4, -2.3, -1.9); // fuel tank
  box(model, M.dark, -0.8, 0.8, -0.25, 0.9, -2.6, -2.25); // ripper mount

  // ---------------------------------------------------------------- blade
  const liftG = new THREE.Group();
  liftG.position.copy(D.trunnion);
  model.add(liftG);
  const tiltG = new THREE.Group();
  tiltG.position.copy(D.pin);
  liftG.add(tiltG);
  const pitchG = new THREE.Group();
  tiltG.add(pitchG);
  const blade = new THREE.Group();
  blade.position.copy(D.edge);
  pitchG.add(blade);
  {
    // Moldboard cross-section (u = forward, v = up, from the cutting edge): the concave face, then
    // the back. Extruded across the blade's width.
    const sh = new THREE.Shape();
    const yc = 0.95, zc = 1.2, Rb = Math.hypot(yc, zc - 0.1);
    const face: [number, number][] = [];
    for (let k = 0; k <= 12; k++) {
      const y = (k / 12) * D.bladeH;
      face.push([zc - Math.sqrt(Rb * Rb - (y - yc) ** 2), y]);
    }
    sh.moveTo(face[0][0], face[0][1]);
    for (const [u, v] of face.slice(1)) sh.lineTo(u, v);
    sh.lineTo(-0.3, D.bladeH);
    sh.lineTo(-0.48, D.bladeH - 0.25);
    sh.lineTo(-0.48, 0.25);
    sh.lineTo(-0.2, 0.0);
    sh.closePath();
    const W = D.bladeHalfW * 2;
    const g = new THREE.ExtrudeGeometry(sh, { depth: W, bevelEnabled: false, curveSegments: 1 });
    g.rotateY(-Math.PI / 2);
    g.translate(D.bladeHalfW, 0, 0);
    const mold = new THREE.Mesh(g, M.paint);
    mold.castShadow = mold.receiveShadow = true;
    blade.add(mold);
  }
  // Wings: the blade's ends turned forward (semi-U), and the end bits.
  const wings = new THREE.Group();
  pitchG.add(wings);
  wings.position.copy(D.edge);
  for (const side of [1, -1]) {
    const w = new THREE.Group();
    w.position.set(side * D.bladeHalfW, 0, -0.05);
    w.rotation.y = side * -0.45;
    wings.add(w);
    box(w, M.paint, -0.05, 0.05, 0.05, D.bladeH - 0.08, -0.1, 0.62);
    box(w, M.edge, -0.06, 0.06, -0.02, 0.18, 0.0, 0.66);
  }
  box(wings, M.edge, -D.bladeHalfW, D.bladeHalfW, -0.02, 0.16, 0.02, 0.2);
  for (const x of [-1.5, -0.5, 0.5, 1.5]) box(wings, M.paintDark, x - 0.06, x + 0.06, 0.25, D.bladeH - 0.15, -0.58, -0.44); // back ribs
  // Push arms (C-frame) outside the tracks, trunnion to blade pins, with the pin bosses.
  const armX = D.halfSpan + 0.42;
  for (const side of [1, -1]) {
    bar(liftG, M.paint, 0.22, 0.34)(new THREE.Vector3(side * armX, 0, 0), new THREE.Vector3(side * 1.45, D.pin.y, D.pin.z - 0.1));
    cyl(liftG, M.dark, 0.17, 0.3, side * armX, 0, 0, 'x');
  }
  bar(liftG, M.paintDark, 0.16, 0.16)(new THREE.Vector3(1.45, D.pin.y + 0.1, D.pin.z - 0.4), new THREE.Vector3(-1.45, D.pin.y + 0.1, D.pin.z - 0.4));
  // Lift cylinders: hood front to the blade's back, and the tilt brace.
  const rams: { barrel: THREE.Mesh; rod: THREE.Mesh; a: THREE.Vector3; b: THREE.Vector3; bObj: THREE.Object3D }[] = [];
  const ram = (a: THREE.Vector3, bObj: THREE.Object3D, b: THREE.Vector3, r: number) => {
    const bg = new THREE.CylinderGeometry(r, r, 1, 12); bg.translate(0, 0.5, 0); bg.rotateX(Math.PI / 2);
    const rg = new THREE.CylinderGeometry(r * 0.55, r * 0.55, 1, 10); rg.translate(0, 0.5, 0); rg.rotateX(Math.PI / 2);
    const barrel = new THREE.Mesh(bg, M.paint), rod = new THREE.Mesh(rg, M.steel);
    model.add(barrel, rod);
    rams.push({ barrel, rod, a, b, bObj });
  };
  for (const side of [1, -1]) ram(new THREE.Vector3(side * 0.78, 1.25, 2.3), blade, new THREE.Vector3(side * 0.75, 1.45, -0.42), 0.1);
  ram(new THREE.Vector3(-armX, 0.15, 0.6), blade, new THREE.Vector3(-1.75, 1.2, -0.45), 0.08);

  // ---------------------------------------------------------------- ripper
  const ripperBeam = new THREE.Group();
  ripperBeam.position.set(0, D.ripperUp, D.ripperZ);
  model.add(ripperBeam);
  box(ripperBeam, M.paint, -0.62, 0.62, -0.16, 0.16, -0.22, 0.22);
  {
    const shank = new THREE.Shape();
    shank.moveTo(-0.12, 0.35); shank.lineTo(0.2, 0.35); shank.lineTo(0.22, -1.05); shank.lineTo(0.15, -1.35);
    shank.lineTo(-0.05, -1.25); shank.lineTo(-0.15, -0.9); shank.closePath();
    const g = new THREE.ExtrudeGeometry(shank, { depth: 0.12, bevelEnabled: false });
    g.rotateY(-Math.PI / 2); g.translate(0.06, 0, 0);
    const m = new THREE.Mesh(g, M.dark);
    m.castShadow = true;
    ripperBeam.add(m);
  }
  const links = [-0.45, 0.45].flatMap((x) => [
    { f: bar(model, M.paintDark, 0.1, 0.14), a: new THREE.Vector3(x, 0.75, -2.55), b: new THREE.Vector3(x, 0.12, 0.2) },
    { f: bar(model, M.paintDark, 0.1, 0.14), a: new THREE.Vector3(x, 0.05, -2.55), b: new THREE.Vector3(x, -0.12, 0.2) },
  ]);
  for (const x of [-0.25, 0.25]) ram(new THREE.Vector3(x, 1.25, -2.4), ripperBeam, new THREE.Vector3(x, 0.16, 0.1), 0.09);

  model.traverse((o) => { if ((o as THREE.Mesh).isMesh) { o.castShadow = true; o.receiveShadow = true; } });

  const wa = new THREE.Vector3(), wb = new THREE.Vector3(), dir = new THREE.Vector3(), zq = new THREE.Quaternion(), z1 = new THREE.Vector3(0, 0, 1);
  const pose = (p: DozerPose) => {
    liftG.rotation.x = -p.lift;
    tiltG.rotation.z = p.tilt;
    pitchG.rotation.x = p.pitch;
    ripperBeam.position.y = THREE.MathUtils.lerp(D.ripperUp, D.ripperDown, p.ripper);
    model.updateMatrixWorld(true);
    for (const l of links) {
      l.f(l.a, wb.set(l.a.x, ripperBeam.position.y + l.b.y, D.ripperZ + l.b.z));
    }
    for (const r of rams) {
      wa.copy(r.a);
      r.bObj.localToWorld(wb.copy(r.b));
      model.worldToLocal(wb);
      const len = wa.distanceTo(wb);
      dir.copy(wb).sub(wa).normalize();
      zq.setFromUnitVectors(z1, dir);
      r.barrel.position.copy(wa); r.barrel.quaternion.copy(zq); r.barrel.scale.set(1, 1, len * 0.6);
      r.rod.position.copy(wb); r.rod.quaternion.copy(zq).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI));
      r.rod.scale.set(1, 1, len * 0.55);
    }
  };
  pose({ lift: 0, pitch: 0, tilt: 0, ripper: 0 });
  return { model, blade, ripperBeam, pose, tracks };
}
