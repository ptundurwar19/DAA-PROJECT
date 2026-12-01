/**
 * Structured Orchard Field Topology Generator.
 * Implements 4-quadrant mirrored corridor synthesis with recursive backtracking
 * to produce non-convex obstacle layouts with guaranteed topological fairness for all 4 docks.
 * DAA Syllabus Unit II (Recursion & Backtracking) & Unit I (BFS Connectivity Validation).
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, DOCK_SIZE, DockingHubConfig, GRID_WIDTH, GRID_HEIGHT, ObstacleKind } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { stampPestHotspots } from './hotspotField';

export interface OrchardFieldOptions {
  seed: number;
  /** Row spacing: 2 or 3 cells apart. Default 3 */
  rowSpacing?: number;
  /** Gap probability for tractor/UAV cross-passages. Default 0.35 */
  passageFrequency?: number;
  /** Additional non-convex barrier clusters. Default 2 */
  barrierClusters?: number;
  withHotspots?: boolean;
  customDocks?: readonly DockingHubConfig[];
}

export function generateStructuredOrchard(options: OrchardFieldOptions): FieldGrid {
  const {
    seed,
    rowSpacing = 3,
    passageFrequency = 0.35,
    barrierClusters = 2,
    withHotspots = true,
    customDocks,
  } = options;

  const rng = new SeededRNG(seed);
  const grid = new FieldGrid();
  if (customDocks) {
    grid.setDockHubs(customDocks);
  }
  grid.clear();

  // Half-dimensions for 4-quadrant symmetry
  const halfW = GRID_WIDTH / 2;  // 20
  const halfH = GRID_HEIGHT / 2; // 20

  // 2D matrix for single quadrant [20x20]
  // 0 = CROP, 1 = OBSTACLE
  const quad = new Uint8Array(halfW * halfH);

  // Helper to read/write quadrant
  const getQ = (x: number, y: number) => quad[y * halfW + x];
  const setQ = (x: number, y: number, v: number) => {
    quad[y * halfW + x] = v;
  };

  // 1. Establish protected zone for docking hub (3x3 plus 2 cell departure zone)
  const isProtectedInQuadrant = (x: number, y: number): boolean => {
    return x < (DOCK_SIZE + 2) && y < (DOCK_SIZE + 2);
  };

  // Keep central cross alleys open (x >= 18 or y >= 18) for main arterial corridors
  const isArterialCorridor = (x: number, y: number): boolean => {
    return x >= halfW - 2 || y >= halfH - 2;
  };

  // 2. Generate structured orchard rows
  // Alternating tree hedgerows and spray alleys
  for (let x = 4; x < halfW - 2; x += rowSpacing) {
    for (let y = 3; y < halfH - 2; y++) {
      if (isProtectedInQuadrant(x, y) || isArterialCorridor(x, y)) continue;

      // Tree line with randomized cross-breezeways
      if (!rng.chance(passageFrequency)) {
        setQ(x, y, 1); // Tree trunk / barrier
      }
    }
  }

  // 3. Recursive backtracking non-convex canopy/hedgerow pockets
  // Places connected L/U-shaped non-convex barrier segments in interior sectors, then carves cross-paths
  const placeNonConvexCluster = (cx: number, cy: number, depth: number) => {
    if (depth <= 0) return;
    const dirs: [number, number][] = [
      [0, -1], [1, 0], [0, 1], [-1, 0]
    ];
    const shuffledDirs = rng.shuffle(dirs);

    if (!isProtectedInQuadrant(cx, cy) && !isArterialCorridor(cx, cy)) {
      setQ(cx, cy, 1);
    }

    for (const [dx, dy] of shuffledDirs) {
      const nx = cx + dx;
      const ny = cy + dy;
      if (
        nx >= 6 && nx < halfW - 3 &&
        ny >= 5 && ny < halfH - 3 &&
        !isProtectedInQuadrant(nx, ny) &&
        !isArterialCorridor(nx, ny)
      ) {
        if (getQ(nx, ny) === 0 && rng.chance(0.55)) {
          setQ(nx, ny, 1);
          placeNonConvexCluster(nx, ny, depth - 1);
          break; // Grow a single winding non-convex arm per cluster
        }
      }
    }
  };

  for (let c = 0; c < barrierClusters; c++) {
    const rx = rng.nextInt(6, halfW - 5);
    const ry = rng.nextInt(5, halfH - 5);
    placeNonConvexCluster(rx, ry, 4);
  }

  // Ensure every open cell in the quadrant is reachable from arterial corridor (halfW - 1, halfH - 1)
  // before mirroring, preserving exact 4-quadrant symmetry and 100% field connectivity.
  const qVisited = new Uint8Array(halfW * halfH);
  const qQueue = new Int16Array(halfW * halfH * 2);
  let qHead = 0;
  let qTail = 0;
  const seedX = halfW - 1;
  const seedY = halfH - 1;
  qVisited[seedY * halfW + seedX] = 1;
  qQueue[qTail++] = seedX;
  qQueue[qTail++] = seedY;
  const dirs4: [number, number][] = [[0, -1], [1, 0], [0, 1], [-1, 0]];

  while (qHead < qTail) {
    const qx = qQueue[qHead++];
    const qy = qQueue[qHead++];
    for (const [dx, dy] of dirs4) {
      const nx = qx + dx;
      const ny = qy + dy;
      if (nx >= 0 && nx < halfW && ny >= 0 && ny < halfH) {
        const idx = ny * halfW + nx;
        if (qVisited[idx] === 0 && getQ(nx, ny) === 0) {
          qVisited[idx] = 1;
          qQueue[qTail++] = nx;
          qQueue[qTail++] = ny;
        }
      }
    }
  }

  for (let y = 0; y < halfH; y++) {
    for (let x = 0; x < halfW; x++) {
      if (getQ(x, y) === 0 && qVisited[y * halfW + x] === 0) {
        setQ(x, y, 1); // Seal unreachable micro-pocket cleanly within canopy block
      }
    }
  }

  // 4. Mirror the 20x20 quadrant to all 4 quadrants (40x40 total)
  for (let y = 0; y < halfH; y++) {
    for (let x = 0; x < halfW; x++) {
      const isTree = getQ(x, y) === 1;
      const val = isTree ? CellType.OBSTACLE : CellType.UNCOV_CROP;
      const kind = isTree ? ObstacleKind.TREE_CANOPY : undefined;

      // Quadrant 1: Top-Left (x, y)
      grid.setCell(x, y, val, kind);

      // Quadrant 2: Top-Right (mirrored X)
      grid.setCell(GRID_WIDTH - 1 - x, y, val, kind);

      // Quadrant 3: Bottom-Left (mirrored Y)
      grid.setCell(x, GRID_HEIGHT - 1 - y, val, kind);

      // Quadrant 4: Bottom-Right (mirrored X & Y)
      grid.setCell(GRID_WIDTH - 1 - x, GRID_HEIGHT - 1 - y, val, kind);
    }
  }

  // 5. Ensure the 4 docking hubs are unconditionally cleared and marked
  grid.applyDockingHubs();

  // Also ensure departure corridors from each dock into the orchard are guaranteed open
  const clearDeparture = (startX: number, startY: number, dx: number, dy: number, steps: number) => {
    for (let s = 0; s < steps; s++) {
      grid.setCell(startX + s * dx, startY + s * dy, CellType.UNCOV_CROP);
    }
  };

  // Departure paths from Alpha (TL)
  clearDeparture(DOCK_SIZE, 1, 1, 0, 3);
  clearDeparture(1, DOCK_SIZE, 0, 1, 3);

  // Departure paths from Bravo (TR)
  clearDeparture(GRID_WIDTH - 1 - DOCK_SIZE, 1, -1, 0, 3);
  clearDeparture(GRID_WIDTH - 2, DOCK_SIZE, 0, 1, 3);

  // Departure paths from Charlie (BL)
  clearDeparture(DOCK_SIZE, GRID_HEIGHT - 2, 1, 0, 3);
  clearDeparture(1, GRID_HEIGHT - 1 - DOCK_SIZE, 0, -1, 3);

  // Departure paths from Delta (BR)
  clearDeparture(GRID_WIDTH - 1 - DOCK_SIZE, GRID_HEIGHT - 2, -1, 0, 3);
  clearDeparture(GRID_WIDTH - 2, GRID_HEIGHT - 1 - DOCK_SIZE, 0, -1, 3);

  // Re-apply active dock hubs cleanly and clear 1-cell clearance ring around custom docks
  if (customDocks) {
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
  }
  grid.applyDockingHubs();

  // 6. Connectivity validation & automatic repair if an obstacle isolated any sector
  let validation = validateFieldConnectivity(grid);
  if (!validation.isValid) {
    // If any docking hub or pocket is isolated, punch through cross-alleys
    // Ensure central axes are fully open
    const midX = GRID_WIDTH / 2;
    const midY = GRID_HEIGHT / 2;
    for (let i = 0; i < GRID_WIDTH; i++) {
      if (grid.getCell(i, midY) === CellType.OBSTACLE) grid.setCell(i, midY, CellType.UNCOV_CROP);
      if (grid.getCell(i, midY - 1) === CellType.OBSTACLE) grid.setCell(i, midY - 1, CellType.UNCOV_CROP);
      if (grid.getCell(midX, i) === CellType.OBSTACLE) grid.setCell(midX, i, CellType.UNCOV_CROP);
      if (grid.getCell(midX - 1, i) === CellType.OBSTACLE) grid.setCell(midX - 1, i, CellType.UNCOV_CROP);
    }
    grid.applyDockingHubs();
    validation = validateFieldConnectivity(grid);
  }

  if (withHotspots) {
    stampPestHotspots(grid, seed);
  }

  return grid;
}
