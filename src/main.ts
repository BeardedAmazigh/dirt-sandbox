import * as THREE from 'three';
import { traces } from './traces';
import { GameMenu, type Settings } from './menu';
import { HELP } from './hud';
import RAPIER from '@dimforge/rapier3d-compat';
import { Sleeper } from './sleeper';
import { AutoScale, gpuInfo, PRESETS, type Preset } from './quality';
import { Renderer } from './render';
import { Terrain, HALF, CELL, contours } from './terrain';
import { createSky, createLights, createFarTerrain, Grass, Boulders, Bushes, Rocks, River } from './scenery';
import { Forest } from './trees';
import { Water } from './water';
import { Rubble } from './rubble';
import { loadModelPack, type Vegetation } from './vegetation';
import { Props } from './props';
import { Clods } from './dirt';
import { GranularSim, GrainSolver, configureGrains } from './granular';
import { initGpu } from './gpu/device';
import { Excavator, ExcavatorInput } from './excavator';
import { Input, type Action } from './input';
import { Hud } from './hud';
import { Welcome } from './welcome';
import { TopBar } from './topbar';
import { SoundSystem, type Voice } from './audio';
import { loadExcavatorRig, ExcavatorRig } from './excavatorModel';
import { loadLoaderRig } from './loaderModel';
import { WheelLoader } from './loader';
import { loadGraderRig } from './graderModel';
import { MotorGrader } from './grader';
import { loadTruckRig, TRUCK_HT30 } from './truckModel';
import { DumpTruck } from './truck';
import { loadCraneRig, CRANE_MC25 } from './craneModel';
import { TruckCrane } from './crane';
import { Car, SITE_CAR, CREW_WAGON } from './car';
import { TruckChassis } from './chassis';
import { loadCarRig, CAR_CW } from './carModel';
import { loadWalkerRig } from './walkerModel';
import { loadBackhoeRig } from './backhoeModel';
import { BackhoeLoader } from './backhoe';
import { Dozer } from './dozer';
import { loadDozerRig, DOZER_BZ24, DOZER_CZ7 } from './dozerModel';
import { RecoveryCrane } from './recovery';
import { loadRecoveryRig } from './recoveryModel';
import { Transporter } from './transporter';
import { loadTransporterRig } from './transporterModel';
import { Stones } from './stones';
import type { TreeHitters } from './trees';
import { stepLaps, frameLaps } from './perf';
import { Bench, benchRequested } from './bench';

type Machine = Excavator | WheelLoader | MotorGrader | DumpTruck | TruckCrane | BackhoeLoader | Car | Dozer | RecoveryCrane | Transporter;

const PHYSICS_DT = 1 / 60;
const CRANE_AT = { x: 24, z: 8, yaw: Math.PI * 0.5 };
const BACKHOE_AT = { x: 9, z: 17, yaw: Math.PI * 0.4 };
const MOBILE_CRANE_AT = { x: -8, z: 24, yaw: Math.PI * 0.5 }; // its boom reaches 23 m ahead
const CAR_AT = { x: -3, z: -1, yaw: -Math.PI * 0.3 };
const WAGON_AT = { x: -16, z: -12, yaw: -Math.PI * 0.75 }; // in the open beside the grader
const HAULER_AT = { x: 19, z: -11, yaw: Math.PI * 0.62 };
/** Gears: each one's share of the machine's top speed. */
const GEAR_SHARE = [0.25, 0.5, 0.75, 1];
const DOZER_AT = { x: 30, z: -1.5, yaw: Math.PI * 0.25 }; // open meadow ahead of it to push in
const CRAWLER_AT = { x: 33, z: -6, yaw: Math.PI * 0.25 }; // beside the bulldozer, its own strip of meadow ahead
const WALKER_AT = { x: -4, z: -14, yaw: Math.PI * 0.15 };
/** The recovery crane: on the track to the contractor's yard, facing it. */
const RECOVERY_AT = { x: -28, z: 20, yaw: -Math.PI * 0.5 };
/** The transporter: on the road north of the yard, its trailer behind it, heading for the bridge. */
const TRANSPORTER_AT = { x: -24.6, z: 57, yaw: 0.19 };
/**
 * Special machines are not part of the standard fleet: later they will be unlocked through
 * missions or bought. Until there are missions and a shop, they are all unlocked.
 */
const SPECIALS_UNLOCKED = true;
/**
 * The walking excavator: a massive machine on four hydraulic legs, built 1.5 times the size it was
 * first fitted at (see WALKER_SCALE), so weight goes up with its volume (×3.4) and its rams and
 * swing motor with what they have to move.
 */
const WALKER_SPEC = {
  name: 'WALKING EXCAVATOR', model: 'STRIDER', travelLabel: 'LEGS', special: true,
  mass: 100000, armMass: 12000, armForce: 640000, swingTorque: 480000, bucketOpen: 65,
};
const SUN_OFFSET = new THREE.Vector3(-55, 48, 38);
/** Card pictures look at a machine from this far round from its heading (its front quarter). */
const SHOT_YAW = 0.75;
/** Actions dropped while the garage is open (they would act on a machine nobody is driving). */
const GARAGE_IGNORES: Action[] = ['reset', 'switch', 'seat', 'gear1', 'gear2', 'gear3', 'gear4', 'gearUp', 'gearDown', 'cruise'];

async function main() {
  await RAPIER.init();
  const loading = document.getElementById('loading');
  if (loading) loading.textContent = 'SHAPING THE LAND…';
  await new Promise((r) => setTimeout(r, 30)); // let the message show before the heavy work
  const app = document.getElementById('app')!;
  const renderer = new Renderer(app);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(55, 1, 0.1, 1600);

  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  world.timestep = PHYSICS_DT;

  createSky(scene);
  const sun = createLights(scene);
  createFarTerrain(scene);

  const terrain = new Terrain(world);
  scene.add(terrain.mesh);
  traces.attach(terrain);
  scene.add(traces.group);
  const river = new River(scene);
  // Where the soil and water are simulated: on the processor's cores (worker threads) unless the
  // player chose the GPU (the switch in the corner, remembered), or ?sim=cpu / gpu / main in the
  // address ('main': all on the game's own thread, for comparison).
  const SIM_KEY = 'dirt-sandbox.solver';
  const simPref = new URLSearchParams(location.search).get('sim') ?? (() => { try { return localStorage.getItem(SIM_KEY); } catch { return null; } })();
  const solver: GrainSolver = simPref === 'gpu' || simPref === 'main' ? simPref : 'cpu';
  const water = new Water(scene, terrain, renderer.gl, solver);
  terrain.submerged = (ix, iz) => water.sim.depthAt(ix * CELL - HALF, iz * CELL - HALF) > 0.08;
  TruckChassis.waterAt = (x, z) => water.sim.depthAt(x, z);
  let veg: Vegetation | null = null;
  try {
    veg = await loadModelPack(import.meta.env.VITE_VEGETATION_URL || `${import.meta.env.BASE_URL}models/vegetation.glb`);
  } catch (e) {
    console.warn('vegetation models failed to load; using the built-in shapes', e);
  }
  const forest = new Forest(scene, world, terrain, veg);
  const grass = new Grass(scene, terrain, veg);
  const bushes = new Bushes(scene, terrain, veg);
  const clods = new Clods(scene, terrain);
  // The soil grains are solved on worker threads (sim/grainsWorker.ts), or on the GPU (WebGPU
  // compute) if the player chose it. The device is set up either way, so they can switch over.
  const gpuDevice = await initGpu();
  configureGrains();
  const grains = new GranularSim(scene, terrain, clods, gpuDevice, solver);
  const simLabel = () => {
    const b = grains.backend;
    const soil = b === 'gpu' ? 'GPU' : b === 'cpu' ? `CPU ${grains.threadsUsed || 1}/${grains.threadsAvailable} threads${grains.core === 'rust' ? ' (Rust core)' : grains.core === 'check' ? ' (core check)' : ''}` : 'CPU main thread';
    const wb = water.backend;
    return `soil ${soil} · water ${wb === 'gpu' ? 'GPU' : wb === 'cpu' ? 'CPU thread' : 'CPU main thread'}`;
  };
  const simOnGpu = () => grains.backend === 'gpu' || !!water.sim.gpu;
  const toggleSim = () => {
    if (!grains.gpuAvailable && !water.gpuAvailable) return;
    const gpu = !simOnGpu();
    grains.setBackend(gpu ? 'gpu' : 'cpu');
    water.setBackend(gpu ? 'gpu' : 'cpu');
    try { localStorage.setItem(SIM_KEY, gpu ? 'gpu' : 'cpu'); } catch { /* private mode: not remembered */ }
  };
  const rubble = new Rubble(scene, terrain);
  let rockPack: Vegetation | null = null;
  try {
    rockPack = await loadModelPack(import.meta.env.VITE_ROCKS_URL || `${import.meta.env.BASE_URL}models/rocks.glb`);
  } catch (e) {
    console.warn('rock models failed to load; using the built-in shapes', e);
  }
  const boulders = new Boulders(scene, world, terrain, rockPack);
  // Every bucket's cut of native ground turns up a few stones.
  const stones = new Stones(terrain, boulders);
  grains.onNativeCut = (x, y, z, vol, spread) => stones.fromBucket(x, y, z, vol, spread);
  new Rocks(scene, world, terrain, rockPack);
  const props = new Props(scene, world, terrain);
  let sleeperRef: Sleeper | null = null;
  terrain.onSurfaceChanged = (x0, z0, x1, z1) => {
    grass.onSurfaceChanged(x0, z0, x1, z1);
    bushes.onSurfaceChanged(x0, z0, x1, z1);
    clods.onSurfaceChanged(x0, z0, x1, z1);
    rubble.onSurfaceChanged(x0, z0, x1, z1);
    forest.onSurfaceChanged(x0, z0, x1, z1);
    water.onSurfaceChanged(x0, z0, x1, z1);
    props.onSurfaceChanged(x0, z0, x1, z1);
    sleeperRef?.wakeArea(x0 * CELL - HALF, z0 * CELL - HALF, x1 * CELL - HALF, z1 * CELL - HALF);
  };

  // Invisible walls at the plot boundary.
  const walls = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  for (const [x, z, hx, hz] of [[HALF, 0, 0.5, HALF], [-HALF, 0, 0.5, HALF], [0, HALF, HALF, 0.5], [0, -HALF, HALF, 0.5]]) {
    world.createCollider(RAPIER.ColliderDesc.cuboid(hx, 40, hz).setTranslation(x, 0, z), walls);
  }

  let rig: ExcavatorRig | null = null;
  try {
    rig = await loadExcavatorRig(import.meta.env.VITE_MODEL_URL || `${import.meta.env.BASE_URL}models/excavator.glb`);
  } catch (e) {
    console.warn('Excavator model failed to load; using the built-in one.', e);
  }
  const excavator = new Excavator(scene, world, terrain, grains, 4, 6, Math.PI * 0.85, rig);
  let loader: WheelLoader | null = null;
  try {
    const lrig = await loadLoaderRig(`${import.meta.env.VITE_LOADER_URL || `${import.meta.env.BASE_URL}models/loader.glb`}`);
    loader = new WheelLoader(scene, world, terrain, grains, lrig, -7, 13, -Math.PI * 0.25);
  } catch (e) {
    console.warn('Wheel loader model failed to load; the loader is not available.', e);
  }
  let grader: MotorGrader | null = null;
  try {
    const grig = await loadGraderRig(`${import.meta.env.VITE_GRADER_URL || `${import.meta.env.BASE_URL}models/grader.glb`}`);
    grader = new MotorGrader(scene, world, terrain, grains, grig, -16, 2, -Math.PI * 0.5);
  } catch (e) {
    console.warn('Motor grader model failed to load; the grader is not available.', e);
  }
  let truck: DumpTruck | null = null;
  try {
    const trig = await loadTruckRig(`${import.meta.env.VITE_TRUCK_URL || `${import.meta.env.BASE_URL}models/truck.glb`}`);
    truck = new DumpTruck(scene, world, terrain, grains, trig, 12, -4, Math.PI * 0.62);
  } catch (e) {
    console.warn('Dump truck model failed to load; the truck is not available.', e);
  }
  let hauler: DumpTruck | null = null;
  try {
    const hrig = await loadTruckRig(`${import.meta.env.VITE_TRUCK2_URL || `${import.meta.env.BASE_URL}models/truck2.glb`}`, TRUCK_HT30);
    hauler = new DumpTruck(scene, world, terrain, grains, hrig, HAULER_AT.x, HAULER_AT.z, HAULER_AT.yaw);
  } catch (e) {
    console.warn('Haul truck model failed to load; it is not available.', e);
  }
  let crane: TruckCrane | null = null;
  try {
    const crig = await loadCraneRig(`${import.meta.env.VITE_CRANE_URL || `${import.meta.env.BASE_URL}models/crane.glb`}`);
    crane = new TruckCrane(scene, world, terrain, crig, CRANE_AT.x, CRANE_AT.z, CRANE_AT.yaw);
  } catch (e) {
    console.warn('Truck crane model failed to load; the crane is not available.', e);
  }
  let crane2: TruckCrane | null = null;
  try {
    const c2rig = await loadCraneRig(`${import.meta.env.VITE_CRANE2_URL || `${import.meta.env.BASE_URL}models/crane2.glb`}`, CRANE_MC25);
    crane2 = new TruckCrane(scene, world, terrain, c2rig, MOBILE_CRANE_AT.x, MOBILE_CRANE_AT.z, MOBILE_CRANE_AT.yaw);
  } catch (e) {
    console.warn('Mobile crane model failed to load; it is not available.', e);
  }
  let car: Car | null = null;
  try {
    const carRig = await loadCarRig(`${import.meta.env.VITE_CAR_URL || `${import.meta.env.BASE_URL}models/car.glb`}`);
    car = new Car(scene, world, terrain, carRig, SITE_CAR, CAR_AT.x, CAR_AT.z, CAR_AT.yaw);
  } catch (e) {
    console.warn('Site car model failed to load; it is not available.', e);
  }  let wagon: Car | null = null;
  try {
    const wagonRig = await loadCarRig(`${import.meta.env.VITE_WAGON_URL || `${import.meta.env.BASE_URL}models/wagon.glb`}`, CAR_CW);
    wagon = new Car(scene, world, terrain, wagonRig, CREW_WAGON, WAGON_AT.x, WAGON_AT.z, WAGON_AT.yaw);
  } catch (e) {
    console.warn('Crew wagon model failed to load; it is not available.', e);
  }

  let backhoe: BackhoeLoader | null = null;
  try {
    const brig = await loadBackhoeRig(`${import.meta.env.VITE_BACKHOE_URL || `${import.meta.env.BASE_URL}models/backhoe.glb`}`);
    backhoe = new BackhoeLoader(scene, world, terrain, grains, brig, BACKHOE_AT.x, BACKHOE_AT.z, BACKHOE_AT.yaw);
  } catch (e) {
    console.warn('Backhoe loader model failed to load; it is not available.', e);
  }
  let dozer: Dozer | null = null;
  try {
    const drig = await loadDozerRig(`${import.meta.env.VITE_DOZER_URL || `${import.meta.env.BASE_URL}models/dozer.glb`}`, DOZER_BZ24);
    dozer = new Dozer(scene, world, terrain, grains, stones, drig, DOZER_AT.x, DOZER_AT.z, DOZER_AT.yaw);
  } catch (e) {
    console.warn('Bulldozer model failed to load; it is not available.', e);
  }
  let crawler: Dozer | null = null;
  try {
    const crig = await loadDozerRig(`${import.meta.env.VITE_CRAWLER_URL || `${import.meta.env.BASE_URL}models/crawler.glb`}`, DOZER_CZ7);
    crawler = new Dozer(scene, world, terrain, grains, stones, crig, CRAWLER_AT.x, CRAWLER_AT.z, CRAWLER_AT.yaw);
  } catch (e) {
    console.warn('Crawler dozer model failed to load; it is not available.', e);
  }
  let recovery: RecoveryCrane | null = null;
  try {
    const rrig = await loadRecoveryRig(`${import.meta.env.VITE_RECOVERY_URL || `${import.meta.env.BASE_URL}models/recovery.glb`}`);
    recovery = new RecoveryCrane(scene, world, terrain, rrig, RECOVERY_AT.x, RECOVERY_AT.z, RECOVERY_AT.yaw);
  } catch (e) {
    console.warn('Recovery crane model failed to load; it is not available.', e);
  }
  let transporter: Transporter | null = null;
  try {
    const trig = await loadTransporterRig(`${import.meta.env.VITE_TRANSPORTER_URL || `${import.meta.env.BASE_URL}models/transporter.glb`}`);
    transporter = new Transporter(scene, world, terrain, trig, TRANSPORTER_AT.x, TRANSPORTER_AT.z, TRANSPORTER_AT.yaw);
  } catch (e) {
    console.warn('Transporter model failed to load; it is not available.', e);
  }
  let walker: Excavator | null = null;
  if (SPECIALS_UNLOCKED) {
    try {
      const wrig = await loadWalkerRig(`${import.meta.env.VITE_WALKER_URL || `${import.meta.env.BASE_URL}models/walker.glb`}`);
      walker = new Excavator(scene, world, terrain, grains, WALKER_AT.x, WALKER_AT.z, WALKER_AT.yaw, wrig, WALKER_SPEC);
    } catch (e) {
      console.warn('Walking excavator model failed to load; it is not available.', e);
    }
  }
  const machines: Machine[] = [excavator, loader, backhoe, dozer, crawler, grader, truck, hauler, crane, crane2, recovery, transporter, car, wagon, walker].filter((m): m is Machine => !!m);
  // The crane's hook takes hold of loose things, not of the other machines.
  // The truck crane is for rocks, logs and yard kit; the mobile crane lifts machines too (its
  // limiter says which: a car or a dozer, not the walking excavator).
  if (crane) for (const m of machines) crane.noLift.add(m.body.handle);
  // The recovery crane is for getting machines out of trouble: it lifts any its limiter allows,
  // but not the other cranes' hook blocks; theirs do not take hold of its hooks either.
  if (recovery) {
    for (const c of [crane, crane2]) if (c) recovery.noLift.add(c.hook.handle);
    for (const h of recovery.hookBodies) { crane?.noLift.add(h.handle); crane2?.noLift.add(h.handle); }
  }
  let active: Machine = excavator;

  const input = new Input(renderer.gl.domElement);
  const hud = new Hud();
  hud.onSimToggle = () => toggleSim();
  // The welcome screen (and, from Esc, the garage): picking a machine shows it; Drive hands it over.
  const welcome = new Welcome(machines, excavator);
  let driving: Machine = excavator;
  hud.setGarage(true);
  // The bar along the top while driving: every machine to jump into.
  const bar = new TopBar(machines);
  const garage = (on: boolean) => { hud.setGarage(on); bar.setVisible(!on); };
  welcome.onSelect = (m) => { active = m as Machine; };
  welcome.onDrive = (m) => { active = driving = m as Machine; garage(false); };
  welcome.onResume = () => { active = driving; garage(false); };
  welcome.onOpen = () => garage(true);
  bar.onPick = (i) => { active = driving = machines[i]; };
  // Each machine's voice: which idle recording and how fast its engine fires (bigger engines fire slower).
  const voiceOf = (m: Machine): Voice =>
    m === walker ? { idle: 'idle', base: 36, legs: true, level: 1.15 }
      : m === excavator ? { idle: 'idle', base: 43, tracks: true }
        : m === loader ? { idle: 'idle_deep', base: 34, wheels: true, level: 1.1 }
          : m === backhoe ? { idle: 'idle', base: 50, wheels: true, level: 0.85 }
            : m === grader ? { idle: 'idle_deep', base: 31, wheels: true }
              : m === dozer ? { idle: 'idle_deep', base: 30, tracks: true, level: 1.15 }
              : m === crawler ? { idle: 'idle', base: 38, tracks: true, level: 0.9 }
              : m === truck ? { idle: 'truck_idle', base: 40, truck: true, level: 1.05 }
                : m === hauler ? { idle: 'truck_idle', base: 34, truck: true, level: 1.15 }
                  : m === crane2 ? { idle: 'idle_deep', base: 29, wheels: true, level: 1.1 }
                  : m === recovery ? { idle: 'idle_deep', base: 27, tracks: true, level: 1.2 }
                  : m === transporter ? { idle: 'truck_idle', base: 30, truck: true, level: 1.25 }
                    : m === car ? { idle: 'truck_idle', base: 58, wheels: true, level: 0.7 }
                    : m === wagon ? { idle: 'truck_idle', base: 50, wheels: true, level: 0.75 }
                  : { idle: 'truck_idle', base: 45, wheels: true };
  const audio = new SoundSystem(machines.map((m) => ({ m, v: voiceOf(m) })));

  // The pause menu (Esc while driving): the game stands still behind it.
  const menu = new GameMenu(() => !welcome.open);
  menu.onResume = () => audio.setPaused(false);
  menu.onGarage = () => { audio.setPaused(false); welcome.show(); welcome.onOpen?.(); };
  menu.onReset = () => resetMachine();
  menu.sim = { available: () => grains.gpuAvailable || water.gpuAvailable, onGpu: simOnGpu, toggle: () => toggleSim() };
  menu.machineKeys = () => ({ name: active.name, html: HELP[active.name] ?? '' });
  // Graphics level: AUTO takes MEDIUM on a graphics chip built into the processor, HIGH otherwise,
  // and lowers the resolution while the chip can't keep up (see AutoScale).
  const gpu = gpuInfo(renderer.gl);
  let preset: Preset = PRESETS.high, autoScale: AutoScale | null = null;
  const machineMeshes = machines.map((m) => { const l: THREE.Object3D[] = []; m.root.traverse((o) => { if ((o as THREE.Mesh).isMesh && o.castShadow) l.push(o); }); return l; });
  let shadowCheck = 0;
  /** Machines far from the camera stop casting shadows (most of what is drawn in the shadow pass). */
  const machineShadows = (dt: number) => {
    if ((shadowCheck -= dt) > 0) return;
    shadowCheck = 0.5;
    const r2 = preset.machineShadows * preset.machineShadows;
    machines.forEach((m, i) => {
      const p = m.root.position, on = (p.x - cam.target.x) ** 2 + (p.z - cam.target.z) ** 2 < r2;
      for (const o of machineMeshes[i]) o.castShadow = on;
    });
  };
  const applySettings = (st: Settings) => {
    const level = st.quality === 'auto' ? (gpu.integrated ? 'medium' : 'high') : st.quality;
    preset = PRESETS[level];
    if (st.quality === 'auto') {
      const min = gpu.integrated ? 0.6 : 0.7;
      if (!autoScale) autoScale = new AutoScale(min, preset.maxScale);
      autoScale.min = min; autoScale.max = preset.maxScale; autoScale.scale = Math.min(autoScale.scale, preset.maxScale);
    } else autoScale = null;
    const scale = autoScale ? autoScale.scale : preset.maxScale;
    menu.autoLevel = st.quality === 'auto' ? `${level.toUpperCase()}${scale < 1 ? ` ${Math.round(scale * 100)}%` : ''}` : '';
    const pr = Math.min(window.devicePixelRatio, 2);
    if (renderer.gl.getPixelRatio() !== pr) { renderer.gl.setPixelRatio(pr); resize(); }
    renderer.setScale(scale);
    renderer.setSamples(preset.samples);
    renderer.outlines = preset.outlines;
    grass.setDensity(preset.grass);
    forest.setShadowReach(preset.treeShadows);
    shadowCheck = 0;
    const map = preset.shadowMap;
    if (sun.castShadow !== st.shadows || sun.shadow.mapSize.x !== map) {
      sun.castShadow = st.shadows;
      sun.shadow.mapSize.set(map, map);
      sun.shadow.map?.dispose(); (sun.shadow as { map: THREE.WebGLRenderTarget | null }).map = null;
    }
    grass.setVisible(st.grass);
    hud.setStatsVisible(st.stats);
    contours.on.value = st.contours ? 1 : 0;
    contours.step.value = st.contourStep;
    audio.setVolumes(st.master, st.machines, st.ambience);
    if (audio.muted !== st.muted) audio.setMuted(st.muted);
  };
  menu.onChange = applySettings;
  // Distance from a point to the nearest water (sampled on rings, refreshed twice a second).
  let waterDist = 1e9, waterAt = -1;
  const waterNear = (x: number, z: number) => {
    const now = performance.now();
    if (now - waterAt < 500) return waterDist;
    waterAt = now; waterDist = 1e9;
    for (const r of [0, 4, 8, 14, 22, 32, 45]) {
      const n = r ? 12 : 1;
      for (let k = 0; k < n; k++) {
        const a = (k / n) * Math.PI * 2;
        if (water.sim.depthAt(x + Math.cos(a) * r, z + Math.sin(a) * r) > 0.15) { waterDist = r; return r; }
      }
    }
    return waterDist;
  };

  // Camera orbit state
  const cam = { yaw: Math.PI * 0.85 + Math.PI, pitch: 0.42, dist: 15, target: new THREE.Vector3() };
  excavator.root.getWorldPosition(cam.target);

  const resize = () => {
    renderer.resize(window.innerWidth, window.innerHeight);
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
  };
  window.addEventListener('resize', resize);
  resize();
  applySettings(menu.settings);

  let acc = 0;
  /** The benchmark, when the address asks for one (?bench=...). */
  let bench: Bench | null = null;
  /** Automatic resolution held still (during a benchmark). */
  let scaleHeld = false;
  let simOnlyFrames = 0;
  let last = performance.now();
  let fpsSmooth = 60;
  const totalAtStart = terrain.totalMaterial();
  const ctl: ExcavatorInput = { throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 };
  const idle: ExcavatorInput = { throttle: 0, steer: 0, swing: 0, boom: 0, stick: 0, bucket: 0, aux1: 0, aux2: 0 };

  // Things at rest sleep (see Sleeper): the whole map starts asleep, as it was built resting.
  // (Not the walking excavator: its legs keep footing state that does not survive a sleep.)
  const restless = walker ? [walker] : [];
  const sleeper = new Sleeper(world, PHYSICS_DT, new Set([...machines.map((m) => m.body.handle), ...(recovery ? recovery.hookBodies.map((b) => b.handle) : []), ...(transporter ? [transporter.trailer.handle] : [])]),
    (x, z) => terrain.inBounds(x, z, 0) ? terrain.heightAt(x, z) : -Infinity);
  // (Ground edits made while building the map go into its collider first, and new bodies only take
  // to sleep once the physics has stepped them once.)
  terrain.update(0);
  world.step();
  if (transporter) sleeper.link([transporter.body.handle, transporter.trailer.handle]);
  if (recovery) sleeper.link([recovery.body.handle, ...recovery.hookBodies.map((b) => b.handle)]);
  sleeper.settleAll();
  sleeperRef = sleeper;
  const keepAwake = new Set<number>();
  /** Parked machines asleep (not stepped). */
  const dozing = new Set<Machine>();

  // Expose for automated tests / debugging.
  (window as unknown as { __game: unknown }).__game = {
    THREE, scene, excavator, loader, backhoe, dozer, crawler, grader, truck, hauler, crane, crane2, recovery, transporter, car, wagon, walker, machines, gearOf: (m: Machine) => gearOf(m), terrain, grains, rubble, boulders, stones, forest, props, water, audio, ctl, world, cam, renderer,
    welcome, bar, sleeper, gpu, menu, applySettings: () => applySettings(menu.settings), get autoScale() { return autoScale; }, get preset() { return preset; },
    get active() { return active; },
    setActive: (m: Machine) => { active = m; },
    overrideInput: null as null | Partial<ExcavatorInput>,
    stepFixed: (n: number) => { for (let i = 0; i < n; i++) physicsStep(); },
    /** As stepFixed, letting the GPU finish (and read back) every step: for tests. */
    stepFixedAsync: async (n: number) => { for (let i = 0; i < n; i++) { physicsStep(); await grains.gpuIdle(); } },
    materialDrift: () => terrain.totalMaterial() + grains.volume - totalAtStart,
  };
  const game = (window as unknown as { __game: { overrideInput: null | Partial<ExcavatorInput> } }).__game;

  const treeHitters: TreeHitters[] = machines.flatMap((m) => m.tools.map((tool) => ({
    bucketTouches: (x: number, z: number, r: number, y0: number, y1: number) => tool.touches(x, z, r, y0, y1),
    bucketPos: (out: THREE.Vector3) => tool.pos(out),
    body: m.body,
    get swingSpeed() { return m.swingSpeed; },
  })));
  // A machine with no tool (the truck) still knocks trees down and breaks fences with its hull.
  for (const m of machines) {
    if (m.tools.length) continue;
    treeHitters.push({
      bucketTouches: () => false,
      bucketPos: (out: THREE.Vector3) => { const t = m.body.translation(); return out.set(t.x, t.y, t.z); },
      body: m.body,
      get swingSpeed() { return m.swingSpeed; },
    });
  }

  /**
   * Gears: each machine keeps its own (1–4, top by default), a share of its top speed. Machines
   * driven by a speed command (tracks, hydrostatic loaders, the grader, the walker's legs) take the
   * stick as a share of the gear's speed, so in a low gear full stick is a steady crawl; trucks keep
   * their pedal and the governor holds them to the gear's speed. Cruise control drives on at the
   * gear's speed with no key held, until S (or F again).
   */
  const gears = new Map<Machine, { gear: number; cruise: boolean }>();
  const gearOf = (m: Machine) => {
    let g = gears.get(m);
    if (!g) gears.set(m, (g = { gear: GEAR_SHARE.length, cruise: false }));
    return g;
  };
  function applyGear(m: Machine, c: ExcavatorInput) {
    const g = gearOf(m);
    for (let k = 1; k <= GEAR_SHARE.length; k++) if (input.consume(`gear${k}` as Action)) g.gear = k;
    if (input.consume('gearUp')) g.gear = Math.min(GEAR_SHARE.length, g.gear + 1);
    if (input.consume('gearDown')) g.gear = Math.max(1, g.gear - 1);
    if (input.consume('cruise')) g.cruise = !g.cruise;
    if (g.cruise) {
      if (c.throttle < -0.05) g.cruise = false;
      else c.throttle = 1;
    }
    const share = GEAR_SHARE[g.gear - 1];
    if (m instanceof TruckChassis) m.speedLimit = share;
    else c.throttle *= share;
  }

  const stepEvents = new RAPIER.EventQueue(true);
  function physicsStep() {
    bench?.beforeStep();
    stepLaps.start();
    input.read(ctl);
    if (game.overrideInput) Object.assign(ctl, game.overrideInput);
    // In the garage the machines stand idle (tests driving through overrideInput still drive).
    const playing = !welcome.open || !!game.overrideInput;
    if (!playing) for (const a of GARAGE_IGNORES) input.consume(a);
    applyGear(active, ctl);
    if (input.consume('reset')) resetMachine();
    if (input.consume('switch') && machines.length > 1) active = driving = machines[(machines.indexOf(active) + 1) % machines.length];
    if (input.consume('seat') && 'toggleSeat' in active) active.toggleSeat();
    // Parked machines that have come to rest sleep (see Sleeper) and are not stepped until woken.
    if (active.body.isSleeping()) active.body.wakeUp();
    // What rides on the transporter's deck: woken with it while it is driven (it moves under them).
    stepLaps.lap(0);
    if (transporter) {
      transporter.updateCarried(machines.map((m) => m.body));
      if (active === transporter && !transporter.trailer.isSleeping()) for (const b of transporter.carried) if (b.isSleeping()) b.wakeUp();
    }
    for (const m of machines) {
      if (m !== active && m.body.isSleeping() && m !== walker) { dozing.add(m); continue; }
      // Woken (bumped, or moved): what it remembered of its contacts and footing is stale.
      if (dozing.delete(m)) m.resetContacts();
      m.step(PHYSICS_DT, playing && m === active ? ctl : idle);
    }
    stepLaps.lap(1);
    // The earth in motion: grains in and around the buckets, under gravity and friction.
    grains.step(PHYSICS_DT);
    stepLaps.lap(2);
    forest.beforeStep(treeHitters);
    // (Rapier only runs contact hooks when it is given an event queue to fill.)
    world.step(stepEvents, forest.hooks);
    stepLaps.lap(3);
    boulders.surface(terrain, PHYSICS_DT);
    forest.step(PHYSICS_DT, treeHitters);
    props.step(PHYSICS_DT, treeHitters);
    stepLaps.lap(4);
    terrain.relax(4);
    stepLaps.lap(5);
    { keepAwake.clear(); keepAwake.add(active.body.handle); for (const m of restless) keepAwake.add(m.body.handle); if (transporter && active === transporter) { keepAwake.add(transporter.trailer.handle); for (const b of transporter.carried) keepAwake.add(b.handle); } const a = active.body.translation(); sleeper.step(keepAwake, cam.target.x, cam.target.z, a.x, a.z); }
    stepLaps.lap(6);
    bench?.afterStep();
  }


  function resetMachine() {
    const m = active;
    const t = m.body.translation();
    const y = terrain.heightAt(t.x, t.z) + 1.5;
    const yaw = new THREE.Euler().setFromQuaternion(m.root.quaternion, 'YXZ').y;
    m.body.setTranslation({ x: t.x, y, z: t.z }, true);
    m.body.setRotation(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw), true);
    m.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
    m.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    if (m === transporter) transporter.bringTrailer();
    m.resetContacts();
  }

  // Card pictures: the machine alone (the others hidden for a moment), from its front quarter, taken
  // from the game's own canvas straight after drawing, before the frame's real view replaces it.
  const snapCam = new THREE.PerspectiveCamera(26, 1, 0.5, 900);
  const sizes = new Map<Machine, number>();
  let framesDrawn = 0;
  function sizeOf(m: Machine) {
    let r = sizes.get(m);
    if (r === undefined) { r = new THREE.Box3().setFromObject(m.root).getSize(new THREE.Vector3()).length() / 2; sizes.set(m, r); }
    return r;
  }
  function shoot(m: Machine, canvas: HTMLCanvasElement) {
    const box = new THREE.Box3().setFromObject(m.root);
    const c = box.getCenter(new THREE.Vector3());
    const r = box.getSize(new THREE.Vector3()).length() / 2;
    const el = renderer.gl.domElement, W = el.width, H = el.height;
    const a = canvas.width / canvas.height;
    let ch = H, cw = H * a;
    if (cw > W) { cw = W; ch = W / a; }
    snapCam.aspect = W / H;
    snapCam.updateProjectionMatrix();
    const halfV = THREE.MathUtils.degToRad(snapCam.fov / 2) * (ch / H);
    const d = (r * 0.72) / Math.sin(halfV);
    const yaw = new THREE.Euler().setFromQuaternion(m.root.quaternion, 'YXZ').y + SHOT_YAW, pitch = 0.42;
    snapCam.position.set(c.x + Math.sin(yaw) * Math.cos(pitch) * d, c.y + Math.sin(pitch) * d, c.z + Math.cos(yaw) * Math.cos(pitch) * d);
    snapCam.lookAt(c);
    const shown = machines.map((o) => o.root.visible);
    for (const o of machines) o.root.visible = o === m;
    sun.target.position.copy(c); sun.position.copy(c).add(SUN_OFFSET); sun.target.updateMatrixWorld();
    renderer.render(scene, snapCam);
    const g = canvas.getContext('2d');
    g?.drawImage(el, (W - cw) / 2, (H - ch) / 2, cw, ch, 0, 0, canvas.width, canvas.height);
    machines.forEach((o, i) => { o.root.visible = shown[i]; });
  }

  function frame(now: number) {
    // Tests can hold the game still (nothing simulated or drawn) while they step it themselves.
    if ((game as unknown as { paused?: boolean }).paused) { last = now; requestAnimationFrame(frame); return; }
    const rawDt = (now - last) / 1000;
    const dt = Math.min(0.1, rawDt);
    last = now;
    const cpu0 = performance.now();
    frameLaps.start();
    fpsSmooth += (1 / Math.max(dt, 1e-3) - fpsSmooth) * 0.05;

    // The menu holds the game still: nothing is simulated, the scene is still drawn behind it.
    if (menu.open) { audio.setPaused(true); renderer.render(scene, camera); requestAnimationFrame(frame); return; }
    acc += dt;
    let steps = 0;
    // At most two steps a frame: when a frame runs late, catching up in full makes the next one later
    // still (and the frame rate collapses); the simulation runs a little slow instead.
    if (bench?.simOnly) { for (; steps < 8; steps++) physicsStep(); acc = 0; }
    while (acc >= PHYSICS_DT && steps < 2) {
      physicsStep();
      acc -= PHYSICS_DT;
      steps++;
    }
    if (steps === 2) acc = Math.min(acc, PHYSICS_DT);
    frameLaps.lap(0);

    terrain.setView(cam.target);
    terrain.update(dt);
    traces.update(dt);
    grass.update(dt, cam.target);
    rubble.update(dt, cam.target);
    river.update(dt);
    boulders.sync();
    props.sync();
    grains.sync(dt);
    for (const m of machines) m.updateVisual();
    water.focus.copy(cam.target);
    water.update(dt, machines, grains);

    // Machine pictures for the welcome screen's cards: one a frame, once the valley has drawn.
    if (welcome.toShoot.length && ++framesDrawn > 20) { const s = welcome.toShoot.shift()!; shoot(s.m as Machine, s.canvas); bar.setPicture(machines.indexOf(s.m as Machine), s.canvas); }

    // Camera (in the garage it circles the chosen machine slowly)
    if (welcome.open) {
      const k = 1 - Math.exp(-dt * 1.5);
      cam.yaw += dt * 0.12;
      cam.dist += (THREE.MathUtils.clamp(sizeOf(active) * 2.3, 9, 45) - cam.dist) * k;
      cam.pitch += (0.3 - cam.pitch) * k;
    }
    const o = input.orbit();
    const sens = menu.settings.sensitivity;
    cam.yaw -= o.dx * 0.005 * sens;
    cam.pitch = THREE.MathUtils.clamp(cam.pitch + o.dy * 0.004 * sens * (menu.settings.invertY ? -1 : 1), 0.05, 1.35);
    cam.dist = THREE.MathUtils.clamp(cam.dist * Math.pow(1.0015, o.wheel), 5, 70);
    const tgt = (cam as { focus?: THREE.Vector3 }).focus?.clone() ?? active.root.position.clone().add(new THREE.Vector3(0, 2.2, 0));
    cam.target.lerp(tgt, 1 - Math.exp(-dt * 6));
    const off = new THREE.Vector3(
      Math.sin(cam.yaw) * Math.cos(cam.pitch), Math.sin(cam.pitch), Math.cos(cam.yaw) * Math.cos(cam.pitch),
    ).multiplyScalar(cam.dist);
    camera.position.copy(cam.target).add(off);
    const groundBelow = terrain.inBounds(camera.position.x, camera.position.z, 0)
      ? terrain.heightAt(camera.position.x, camera.position.z) : -1e9;
    if (camera.position.y < groundBelow + 0.8) camera.position.y = groundBelow + 0.8;
    camera.lookAt(cam.target);
    forest.update(dt, cam.target, camera.position);

    // Shadow frustum follows the action.
    sun.target.position.copy(cam.target);
    sun.position.copy(cam.target).add(SUN_OFFSET);
    bar.update(machines.indexOf(active));

    audio.update(dt, {
      active, ctl, camera, focus: cam.target, grains, splashes: water.events, waterNear,
      groundAt: (x, z) => terrain.inBounds(x, z, 0) ? terrain.heightAt(x, z) : -1e9,
    });
    if (input.consume('mute')) { audio.toggleMute(); menu.set('muted', audio.muted); }
    if (input.consume('contours')) { menu.set('contours', !menu.settings.contours); applySettings(menu.settings); }
    if (input.consume('help')) hud.toggleHelp();
    if (input.consume('sim')) toggleSim();
    hud.setSim(simOnGpu(), grains.gpuAvailable || water.gpuAvailable);
    { const g = gearOf(active); hud.update(active, grains.count, fpsSmooth, audio.muted, { gear: g.gear, of: GEAR_SHARE.length, top: active.topSpeed * GEAR_SHARE[g.gear - 1], cruise: g.cruise }, simLabel()); }

    machineShadows(dt);
    frameLaps.lap(1);
    // (The simulation-only benchmark draws one frame in twenty, to show where it is.)
    if (!bench?.simOnly || ++simOnlyFrames % 20 === 0) {
      bench?.gpu.begin();
      renderer.render(scene, camera);
      bench?.gpu.end();
    }
    frameLaps.lap(2);
    // Automatic resolution (not while a menu or the garage is up: their frames say little).
    if (autoScale && !scaleHeld && !welcome.open && rawDt < 0.5 && autoScale.update(rawDt, performance.now() - cpu0)) {
      renderer.setScale(autoScale.scale);
      const level = gpu.integrated ? 'MEDIUM' : 'HIGH';
      menu.autoLevel = `${level}${autoScale.scale < 1 ? ` ${Math.round(autoScale.scale * 100)}%` : ''}`;
    }
    bench?.afterFrame(rawDt * 1000);
    requestAnimationFrame(frame);
  }

  window.addEventListener('keydown', () => audio.start(), { once: true });
  window.addEventListener('pointerdown', () => audio.start(), { once: true });
  loading?.remove();
  const asked = benchRequested();
  if (asked) {
    bench = new Bench({
      world, terrain, grains,
      water: { get threadMs() { return water.backend === 'cpu' ? water.sim.threadMs : undefined; }, get backend() { return water.backend; } },
      machines: { excavator, loader: loader ?? undefined, dozer: dozer ?? undefined, transporter: transporter ?? undefined },
      setActive: (m) => { active = driving = m as Machine; },
      setInput: (i) => { game.overrideInput = i; },
      setFocus: (p) => { (cam as { focus?: THREE.Vector3 }).focus = p ?? undefined; },
      holdScale: (on) => { scaleHeld = on; },
      hideWelcome: () => welcome.hide(),
      placeOnDeck: (m) => {
        if (!transporter) return false;
        const r = transporter.trailer.rotation(), t = transporter.trailer.translation();
        const q = new THREE.Quaternion(r.x, r.y, r.z, r.w);
        const p = new THREE.Vector3(0, 1.45, -7.3).applyQuaternion(q).add(t as THREE.Vector3);
        m.body.setTranslation(p, true); m.body.setRotation(q, true);
        m.body.setLinvel({ x: 0, y: 0, z: 0 }, true); m.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
        return true;
      },
      gl: renderer.gl.getContext() as WebGL2RenderingContext,
      canvas: renderer.gl.domElement,
      info: () => ({
        build: __BUILD__, userAgent: navigator.userAgent, cores: navigator.hardwareConcurrency ?? 0,
        deviceMemoryGB: (navigator as unknown as { deviceMemory?: number }).deviceMemory ?? 'n/a',
        gpu: gpu.name, integratedGpu: gpu.integrated, quality: menu.settings.quality, preset: PRESETS.high === preset ? 'high' : PRESETS.medium === preset ? 'medium' : 'low',
        renderScale: autoScale ? autoScale.scale : preset.maxScale,
        canvas: `${renderer.gl.domElement.width}x${renderer.gl.domElement.height}`, devicePixelRatio: window.devicePixelRatio,
        grainSolver: grains.backend, grainThreadsAvailable: grains.threadsAvailable, grainCore: grains.core || 'n/a', waterSolver: water.backend,
        crossOriginIsolated: !!(self as unknown as { crossOriginIsolated?: boolean }).crossOriginIsolated,
        desktopApp: !!(window as unknown as { dirtDesktop?: unknown }).dirtDesktop,
      }),
    }, asked);
  }
  requestAnimationFrame(frame);
}

main().catch((e) => {
  console.error(e);
  const el = document.getElementById('loading');
  if (el) el.textContent = 'Failed to start: ' + (e as Error).message;
});
