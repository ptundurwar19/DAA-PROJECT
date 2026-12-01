/**
 * Row-Crop Commercial Farm Topology Generator (OPEN_ACREAGE).
 * Represents a broad commercial farm with perimeter FALLOW headlands, a central
 * north-south tractor access road, east-west planted crop beds separated by 1-cell
 * FALLOW irrigation furrows, and sparse deterministic irrigation pylons.
 * Structurally favors Unit II Divide & Conquer Spatial Bisection + Dijkstra.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, DockingHubConfig, GRID_HEIGHT, GRID_WIDTH, ObstacleKind } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { stampPestHotspots } from './hotspotField';

export interface OpenFieldOptions {
  seed: number;
  /** Number of sparse obstacles (irrigation towers/pylons), 0 to 20. Default 6 */
  sparsePylonCount?: number;
  withHotspots?: boolean;
  customDocks?: readonly DockingHubConfig[];
}

export function generateOpenAcreage(options: OpenFieldOptions): FieldGrid {
  const { seed, sparsePylonCount = 6, withHotspots = true, customDocks } = options;
  const rng = new SeededRNG(seed);
  const grid = new FieldGrid();

  if (customDocks) {
    grid.setDockHubs(customDocks);
  }

  // 1. Start clean, then stamp realistic perimeter headlands, central farm road, and crop beds
  grid.clear();
  for (let y = 0; y < GRID_HEIGHT; y++) {
    for (let x = 0; x < GRID_WIDTH; x++) {
      if (grid.isDockZone(x, y)) continue;
      const isHeadland = x < 3 || x >= GRID_WIDTH - 3 || y < 3 || y >= GRID_HEIGHT - 3;
      const isCentralRoad = x === 19 || x === 20;
      const isFurrow = !isHeadland && (y - 3) % 3 === 2;
      if (isHeadland || isCentralRoad || isFurrow) {
        grid.setCell(x, y, CellType.FALLOW);
      }
    }
  }

  // 2. Protect active 3x3 docking hubs and 2-cell buffer clearance zones around them
  const hubs = grid.getDockHubs();
  const isProtectedArea = (x: number, y: number): boolean => {
    for (const h of hubs) {
      if (
        Math.abs(x - h.centerCoordinates.x) <= 2 &&
        Math.abs(y - h.centerCoordinates.y) <= 2
      ) {
        return true;
      }
    }
    return false;
  };

  // 3. Place sparse isolated physical obstacles (irrigation towers, weather masts, pylons) inside crop beds
  let placed = 0;
  let attempts = 0;
  const maxAttempts = sparsePylonCount * 60;

  while (placed < sparsePylonCount && attempts < maxAttempts) {
    attempts++;
    const x = rng.nextInt(4, GRID_WIDTH - 5);
    const y = rng.nextInt(4, GRID_HEIGHT - 5);

    if (isProtectedArea(x, y)) continue;
    if (x >= 18 && x <= 21) continue; // Keep central tractor road clear
    if (grid.getCell(x, y) !== CellType.UNCOV_CROP) continue;

    // Avoid clustering obstacles adjacent to each other
    let hasAdjacentObstacle = false;
    for (let dy = -1; dy <= 1 && !hasAdjacentObstacle; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if (grid.getCell(x + dx, y + dy) === CellType.OBSTACLE) {
          hasAdjacentObstacle = true;
          break;
        }
      }
    }

    if (!hasAdjacentObstacle) {
      grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
      placed++;
    }
  }

  // 4. Ensure docking hubs are cleanly stamped
  grid.applyDockingHubs();

  // 5. Academic connectivity validation
  const validation = validateFieldConnectivity(grid);
  if (!validation.isValid) {
    grid.clear();
  }

  if (withHotspots) {
    stampPestHotspots(grid, seed);
  }

  return grid;
}
