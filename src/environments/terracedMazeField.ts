/**
 * Terraced Maze / Non-Convex Corridor Field Topology Generator.
 * Represents terraced agricultural benches, stone retaining walls, and winding
 * non-convex pockets (2-cell wide serpentine corridors).
 * Gives a structural advantage to Wall-Follow DFS + A* Backtrack.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, DockingHubConfig, GRID_HEIGHT, GRID_WIDTH, ObstacleKind } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { stampPestHotspots } from './hotspotField';

export interface TerracedMazeOptions {
  seed: number;
  withHotspots?: boolean;
  customDocks?: readonly DockingHubConfig[];
}

export function generateTerracedMazeField(options: TerracedMazeOptions): FieldGrid {
  const { seed, withHotspots = true, customDocks } = options;
  const rng = new SeededRNG(seed);
  const grid = new FieldGrid();

  if (customDocks) {
    grid.setDockHubs(customDocks);
  }
  grid.clear();

  // Serpentine 2-cell terrace walls across interior [4..35]
  for (let y = 5; y <= 34; y += 3) {
    const dirRight = ((y - 5) / 3 + (seed & 1)) % 2 === 0;
    const gateA = dirRight ? rng.nextInt(28, 34) : rng.nextInt(5, 11);
    const gateB = rng.nextInt(16, 23);

    for (let x = 4; x <= 35; x++) {
      const inGate =
        (x >= gateA && x <= gateA + 1) || (x >= gateB && x <= gateB + 1);
      if (!inGate && !grid.isDockZone(x, y)) {
        grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
      }
    }
  }

  // Add vertical pocket dividers creating non-convex L/U alcoves inside bands
  for (let x = 8; x <= 32; x += 6) {
    for (let y = 6; y <= 33; y++) {
      if ((y - 5) % 3 === 0) continue;
      if ((y - 5) % 3 === 1 && rng.chance(0.75) && !grid.isDockZone(x, y)) {
        grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
      }
    }
  }

  // Clear 2-cell buffer around all active docks
  for (const h of grid.getDockHubs()) {
    for (let dy = -2; dy <= 2; dy++) {
      for (let dx = -2; dx <= 2; dx++) {
        const cx = h.centerCoordinates.x + dx;
        const cy = h.centerCoordinates.y + dy;
        if (grid.isInBounds(cx, cy) && grid.getCell(cx, cy) === CellType.OBSTACLE) {
          grid.setCell(cx, cy, CellType.UNCOV_CROP);
        }
      }
    }
  }
  grid.applyDockingHubs();

  // Ensure 100% connectivity via edge/spine repair if any pocket was sealed
  let val = validateFieldConnectivity(grid);
  if (!val.isValid) {
    for (let y = 4; y <= 35; y++) {
      if (grid.getCell(4, y) === CellType.OBSTACLE) grid.setCell(4, y, CellType.UNCOV_CROP);
      if (grid.getCell(35, y) === CellType.OBSTACLE) grid.setCell(35, y, CellType.UNCOV_CROP);
    }
    grid.applyDockingHubs();
    val = validateFieldConnectivity(grid);
    if (!val.isValid) {
      for (let y = 1; y < GRID_HEIGHT - 1; y++) {
        if (grid.getCell(20, y) === CellType.OBSTACLE) grid.setCell(20, y, CellType.UNCOV_CROP);
      }
      grid.applyDockingHubs();
    }
  }

  // Stamp stepped terrace elevations (0..3)
  for (let y = 0; y < GRID_HEIGHT; y++) {
    const band = Math.min(3, Math.floor((y / GRID_HEIGHT) * 4));
    for (let x = 0; x < GRID_WIDTH; x++) {
      if (grid.getCell(x, y) !== CellType.OBSTACLE) {
        grid.setElevation(x, y, band);
      }
    }
  }

  if (withHotspots) {
    stampPestHotspots(grid, seed, 3);
  }

  return grid;
}
