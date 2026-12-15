// Rapier collision groups: (membership << 16) | filter.
const TERRAIN = 1, VEHICLE = 2, PARTICLE = 4, PROP = 8, TOOL = 16, DEBRIS = 32, DECK = 64;
/** Membership bit of a deck machines drive onto (a transporter's): see propLoad.onDeck. */
export const DECK_BIT = DECK;
const g = (member: number, filter: number) => ((member << 16) | filter) >>> 0;

export const GROUPS = {
  vehicle: g(VEHICLE, TERRAIN | PARTICLE | PROP | VEHICLE | DECK),
  tool: g(TOOL, PARTICLE | PROP | DEBRIS),
  /** Parts of a machine that meet props and other machines but not the ground (a dump body). */
  vehicleNoGround: g(VEHICLE, PROP | VEHICLE | DECK),
  /** A wheel's tyre: meets boulders, logs and other machines; the ground is felt through a ray. */
  tyre: g(VEHICLE, PROP | VEHICLE),
  /** Queries for the machines (their hulls, tyres, bodies), as a tool meets them. */
  machineQuery: g(VEHICLE, VEHICLE),
  /** A crawler dozer's hull and track frames: heavy steel that crushes through dirt clods rather than riding on them. */
  crawler: g(VEHICLE, TERRAIN | PROP | VEHICLE | DECK),
  /** Ray queries for what stands on the ground (boulders, logs), the ground itself read from the height grid. */
  propQuery: g(VEHICLE, PROP | DECK),
  /** Ray queries for track/tyre contact: hit ground and props, not dirt particles. */
  groundQuery: g(VEHICLE, TERRAIN | PROP | DECK),
};
export const GROUPS_EXTRA = {
  particle: g(PARTICLE, 0xffff),
  prop: g(PROP, 0xffff),
  terrain: g(TERRAIN, 0xffff),
  /** Foliage of a fallen tree: rests on the ground and other props; machines pass through it. */
  foliage: g(PROP, TERRAIN | PROP),
  /**
   * Small wreckage (splintered boards, a sign): lands on the ground and props and is shoved by
   * buckets and blades, but a machine's hull and wheels crush through it rather than snagging.
   */
  debris: g(DEBRIS, TERRAIN | PROP | DEBRIS | TOOL),
  /**
   * A transporter's deck and ramps: machines stand on it through their wheel and track rays (as on
   * the ground), their hulls meet it, props rest on it. Tyres don't (their rays carry them), nor
   * buckets and blades.
   */
  deck: g(DECK, VEHICLE | PROP | PARTICLE),
};
