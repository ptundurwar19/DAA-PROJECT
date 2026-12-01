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

  // 1. Generate rectangular concentric hillside terrace elevation (0..6) + 5-row wide contour beds
  const peakX = rng.nextInt(16, 23);
  const peakY = rng.nextInt(16, 23);
  for (let y = 0; y < GRID_HEIGHT; y++) {
    for (let x = 0; x < GRID_WIDTH; x++) {
      const ring = Math.max(Math.abs(x - peakX), Math.abs(y - peakY));
      const elev = Math.max(0, Math.min(6, Math.round(6.0 - ring / 2.6)));
      grid.setElevation(x, y, elev);

      if (!grid.isDockZone(x, y)) {
        const isHeadland = x < 3 || x >= GRID_WIDTH - 3 || y < 3 || y >= GRID_HEIGHT - 3;
        // Contour grass-bunds every 6th Chebyshev ring (5-cell-wide constant-elevation crop terraces)
        const isContourBund = !isHeadland && ring > 2 && ring % 6 === 5;
        if (isHeadland || isContourBund) {
          grid.setCell(x, y, CellType.FALLOW);
        } else {
          const idx = grid.getIndex(x, y);
          const wave = Math.sin((x + seed) * 0.25) + Math.cos((y - seed) * 0.25);
          if (elev <= 1 && wave > 0.35) {
            grid.setDemandByIndex(idx, 3);
            grid.setPriorityByIndex(idx, 2);
          } else if (wave > 0.55) {
            grid.setDemandByIndex(idx, 2);
            grid.setPriorityByIndex(idx, 2);
          }
        }
      }
    }
  }

  // 2. Place sparse boulder outcrops cleanly inside mid contour beds
  let placed = 0;
  let attempts = 0;
  while (placed < 5 && attempts < 300) {
    attempts++;
    const x = rng.nextInt(5, GRID_WIDTH - 6);
    const y = rng.nextInt(5, GRID_HEIGHT - 6);
    if (grid.isDockZone(x, y) || grid.getCell(x, y) !== CellType.UNCOV_CROP) continue;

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
