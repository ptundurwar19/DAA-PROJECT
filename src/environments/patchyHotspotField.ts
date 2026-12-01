/**
 * Patchy / Spot-Spray Hotspot Field Topology Generator.
 * Represents fragmented smallholder crop plots / greenhouse beds separated by
 * traversable FALLOW farm tracks and stone borders, with concentrated Pest Hotspots.
 * Gives an exact structural advantage to DP_HELD_KARP (Connected-Patch Knapsack + TSP DP).
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, DockingHubConfig, GRID_HEIGHT, GRID_WIDTH, ObstacleKind } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';
import { validateFieldConnectivity } from '../simulation/connectivity';

export interface PatchyFieldOptions {
  seed: number;
  patchCount?: number;
  customDocks?: readonly DockingHubConfig[];
}

export function generatePatchyHotspotsField(options: PatchyFieldOptions): FieldGrid {
  const { seed, patchCount = 11, customDocks } = options;
  const rng = new SeededRNG(seed);
  const grid = new FieldGrid();

  if (customDocks) {
    grid.setDockHubs(customDocks);
  }
  grid.clear();

  // Fill non-dock area with traversable FALLOW ground (farm tracks / bare soil)
  for (let y = 0; y < GRID_HEIGHT; y++) {
    for (let x = 0; x < GRID_WIDTH; x++) {
      if (!grid.isDockZone(x, y)) {
        grid.setCell(x, y, CellType.FALLOW);
      }
    }
  }

  // Stamp separated crop islands (3x4 to 6x6 blocks), some severe pest hotspots
  const centers: { x: number; y: number; rx: number; ry: number; hotspot: boolean }[] = [];
  let attempts = 0;
  while (centers.length < patchCount && attempts < patchCount * 40) {
    attempts++;
    const rx = rng.nextInt(2, 3);
    const ry = rng.nextInt(2, 3);
    const cx = rng.nextInt(5, GRID_WIDTH - 6);
    const cy = rng.nextInt(5, GRID_HEIGHT - 6);

    // Avoid overlapping docks or merging into another crop island (keep >= 2 fallow gap)
    let nearDock = false;
    for (const h of grid.getDockHubs()) {
      if (
        Math.abs(cx - h.centerCoordinates.x) <= rx + 3 &&
        Math.abs(cy - h.centerCoordinates.y) <= ry + 3
      ) {
        nearDock = true;
        break;
      }
    }
    if (nearDock) continue;

    let overlaps = false;
    for (const c of centers) {
      if (Math.abs(cx - c.x) <= rx + c.rx + 2 && Math.abs(cy - c.y) <= ry + c.ry + 2) {
        overlaps = true;
        break;
      }
    }
    if (overlaps) continue;

    const isHotspot = centers.length < Math.ceil(patchCount * 0.55);
    centers.push({ x: cx, y: cy, rx, ry, hotspot: isHotspot });

    for (let dy = -ry; dy <= ry; dy++) {
      for (let dx = -rx; dx <= rx; dx++) {
        const px = cx + dx;
        const py = cy + dy;
        if (grid.isInBounds(px, py) && !grid.isDockZone(px, py)) {
          grid.setCell(px, py, CellType.UNCOV_CROP);
          const idx = grid.getIndex(px, py);
          if (isHotspot) {
            grid.setPriorityByIndex(idx, 3);
            grid.setDemandByIndex(idx, 2);
          } else {
            grid.setPriorityByIndex(idx, 1);
            grid.setDemandByIndex(idx, 1);
          }
        }
      }
    }
  }

  // Add sparse hedgerow windbreaks (obstacles) between tracks
  for (let i = 0; i < 6; i++) {
    const ox = rng.nextInt(6, GRID_WIDTH - 7);
    const oy = rng.nextInt(6, GRID_HEIGHT - 7);
    if (grid.getCell(ox, oy) === CellType.FALLOW && !grid.isDockZone(ox, oy)) {
      grid.setCell(ox, oy, CellType.OBSTACLE, ObstacleKind.TREE_CANOPY);
    }
  }

  grid.applyDockingHubs();
  if (!validateFieldConnectivity(grid).isValid) {
    // Clear obstacles if any isolated a cell
    for (let i = 0; i < grid.totalCells; i++) {
      if (grid.getCellByIndex(i) === CellType.OBSTACLE) {
        const { x, y } = grid.getCoordinates(i);
        grid.setCell(x, y, CellType.FALLOW);
      }
    }
    grid.applyDockingHubs();
  }

  return grid;
}
