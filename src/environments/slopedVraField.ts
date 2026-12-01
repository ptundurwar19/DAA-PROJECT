/**
 * Sloped Hilltop & Variable-Rate Prescription (VRA) Field Topology Generator.
 * Features multi-level elevation contours (0..4), dense canopy VRA zones (2x spray),
 * and severe pest hotspots (3x priority, 2x spray).
 * Gives a clear physics advantage to SA_2OPT_VRA (Simulated Annealing 2-Opt).
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, DockingHubConfig, GRID_HEIGHT, GRID_WIDTH, ObstacleKind } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { stampPestHotspots } from './hotspotField';

export interface SlopedVraOptions {
  seed: number;
  withHotspots?: boolean;
  customDocks?: readonly DockingHubConfig[];
}

export function generateSlopedVraField(options: SlopedVraOptions): FieldGrid {
  const { seed, withHotspots = true, customDocks } = options;
  const rng = new SeededRNG(seed);
  const grid = new FieldGrid();

  if (customDocks) {
    grid.setDockHubs(customDocks);
  }
  grid.clear();

  // 1. Generate smooth hilltop / ridge elevation field (0..4)
  const peakX = rng.nextInt(15, 24);
  const peakY = rng.nextInt(15, 24);
  for (let y = 0; y < GRID_HEIGHT; y++) {
    for (let x = 0; x < GRID_WIDTH; x++) {
      const dist = Math.hypot(x - peakX, y - peakY);
      const elev = Math.max(0, Math.min(4, Math.round(4.4 - dist / 4.2)));
      grid.setElevation(x, y, elev);

      // Variable-Rate dense canopy patches on mid/lower slopes (2x demand, 2x priority)
      if (!grid.isDockZone(x, y)) {
        const wave = Math.sin((x + seed) * 0.25) + Math.cos((y - seed) * 0.25);
        if (wave > 0.75) {
          const idx = grid.getIndex(x, y);
          grid.setDemandByIndex(idx, 2);
          grid.setPriorityByIndex(idx, 2);
        }
      }
    }
  }

  // 2. Place sparse boulder / ridge outcrops (non-blocking)
  let placed = 0;
  let attempts = 0;
  while (placed < 10 && attempts < 300) {
    attempts++;
    const x = rng.nextInt(5, GRID_WIDTH - 6);
    const y = rng.nextInt(5, GRID_HEIGHT - 6);
    if (grid.isDockZone(x, y) || grid.getCell(x, y) === CellType.OBSTACLE) continue;

    let nearDock = false;
    for (const h of grid.getDockHubs()) {
      if (
        Math.abs(x - h.centerCoordinates.x) <= 2 &&
        Math.abs(y - h.centerCoordinates.y) <= 2
      ) {
        nearDock = true;
        break;
      }
    }
    if (nearDock) continue;

    grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
    placed++;
  }

  grid.applyDockingHubs();
  if (!validateFieldConnectivity(grid).isValid) {
    for (let i = 0; i < grid.totalCells; i++) {
      if (grid.getCellByIndex(i) === CellType.OBSTACLE) {
        const { x, y } = grid.getCoordinates(i);
        grid.setCell(x, y, CellType.UNCOV_CROP);
      }
    }
    grid.applyDockingHubs();
  }

  if (withHotspots) {
    stampPestHotspots(grid, seed, 5);
  }

  return grid;
}
