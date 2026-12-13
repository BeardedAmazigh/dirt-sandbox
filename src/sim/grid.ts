/** The map's grid, shared by the game and the simulation threads (no imports: workers load it). */
export const N = 1536; // cells per side
export const CELL = 0.25; // metres per cell: fine enough to show each bucket bite
export const SIZE = N * CELL; // 384 m: the whole map is diggable
export const HALF = SIZE / 2;
