/**
 * Wind-Aligned Strip Decomposition + Outward-Inward Chaining & Simple Lawnmower Sweep.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { CellType, Coordinates, TOTAL_CELLS } from './types';
import { DEFAULT_WIND_CONFIG, WindConfig } from './plannerTypes';

const DIRS4: readonly [number, number][] = [
  [0, -1],
  [1, 0],
  [0, 1],
  [-1, 0],
];

interface CropStrip {
  cells: Coordinates[];
  start: Coordinates;
  end: Coordinates;
}

/**
 * Simple fixed-column lawnmower tour for DIJKSTRA_SWEEP baseline comparison.
 */
export function buildSimpleBoustrophedonTour(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;
  const pts: Coordinates[] = [];

  for (let x = 0; x < W; x++) {
    const col = dockCenter.x > W / 2 ? W - 1 - x : x;
    const rev = (x & 1) === 1;
    for (let y = 0; y < H; y++) {
      const row = rev ? H - 1 - y : y;
      const idx = row * W + col;
      if (owner[idx] === uavIndex && grid.getCellByIndex(idx) === CellType.UNCOV_CROP) {
        pts.push({ x: col, y: row });
      }
    }
  }

  return pts;
}

/**
 * Decomposes a UAV's flow-balanced sector into maximal straight crop strips
 * oriented crosswind when beneficial, then chains them outward-inward with BFS wall-avoidance.
 */
export function buildSTCSectorWaypoints(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  windConfig: WindConfig = DEFAULT_WIND_CONFIG
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;

  let verticalContiguous = 0;
  let horizontalContiguous = 0;
  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const idx = y * W + x;
      if (owner[idx] !== uavIndex || grid.getCellByIndex(idx) !== CellType.UNCOV_CROP) continue;
      if (
        y + 1 < H &&
        owner[(y + 1) * W + x] === uavIndex &&
        grid.getCell(x, y + 1) === CellType.UNCOV_CROP
      ) {
        verticalContiguous++;
      }
      if (
        x + 1 < W &&
        owner[y * W + (x + 1)] === uavIndex &&
        grid.getCell(x + 1, y) === CellType.UNCOV_CROP
      ) {
        horizontalContiguous++;
      }
    }
  }

  // Prefer crosswind strips to minimize headwind/tailwind energy penalty
  let vertScore = verticalContiguous;
  let horizScore = horizontalContiguous;
  if (windConfig.windStrength > 0) {
    if (windConfig.windDirection === 1 || windConfig.windDirection === 3) {
      vertScore *= 1 + 0.35 * windConfig.windStrength;
    } else {
      horizScore *= 1 + 0.35 * windConfig.windStrength;
    }
  }

  const useVerticalStrips = vertScore >= horizScore;
  const strips: CropStrip[] = [];

  if (useVerticalStrips) {
    for (let x = 0; x < W; x++) {
      let y = 0;
      while (y < H) {
        const idx = y * W + x;
        if (owner[idx] === uavIndex && grid.getCellByIndex(idx) === CellType.UNCOV_CROP) {
          const cells: Coordinates[] = [];
          while (
            y < H &&
            owner[y * W + x] === uavIndex &&
            grid.getCellByIndex(y * W + x) === CellType.UNCOV_CROP
          ) {
            cells.push({ x, y });
            y++;
          }
          strips.push({ cells, start: cells[0], end: cells[cells.length - 1] });
        } else {
          y++;
        }
      }
    }
  } else {
    for (let y = 0; y < H; y++) {
      let x = 0;
      while (x < W) {
        const idx = y * W + x;
        if (owner[idx] === uavIndex && grid.getCellByIndex(idx) === CellType.UNCOV_CROP) {
          const cells: Coordinates[] = [];
          while (
            x < W &&
            owner[y * W + x] === uavIndex &&
            grid.getCellByIndex(y * W + x) === CellType.UNCOV_CROP
          ) {
            cells.push({ x, y });
            x++;
          }
          strips.push({ cells, start: cells[0], end: cells[cells.length - 1] });
        } else {
          x++;
        }
      }
    }
  }

  if (strips.length === 0) return [];

  const used = new Uint8Array(strips.length);
  const waypoints: Coordinates[] = [];

  let firstIdx = 0;
  let firstReverse = false;
  let maxDistFromDock = -1;
  for (let i = 0; i < strips.length; i++) {
    const s = strips[i];
    const dStart = Math.abs(s.start.x - dockCenter.x) + Math.abs(s.start.y - dockCenter.y);
    const dEnd = Math.abs(s.end.x - dockCenter.x) + Math.abs(s.end.y - dockCenter.y);
    if (dStart > maxDistFromDock) {
      maxDistFromDock = dStart;
      firstIdx = i;
      firstReverse = false;
    }
    if (dEnd > maxDistFromDock) {
      maxDistFromDock = dEnd;
      firstIdx = i;
      firstReverse = true;
    }
  }

  used[firstIdx] = 1;
  const firstOrdered = firstReverse ? [...strips[firstIdx].cells].reverse() : strips[firstIdx].cells;
  for (const c of firstOrdered) waypoints.push(c);
  let curPos = firstOrdered[firstOrdered.length - 1];

  const endpointLookup = new Map<number, { stripIdx: number; reverse: boolean }[]>();
  for (let i = 0; i < strips.length; i++) {
    const sIdx = grid.getIndex(strips[i].start.x, strips[i].start.y);
    const eIdx = grid.getIndex(strips[i].end.x, strips[i].end.y);
    if (!endpointLookup.has(sIdx)) endpointLookup.set(sIdx, []);
    endpointLookup.get(sIdx)!.push({ stripIdx: i, reverse: false });
    if (!endpointLookup.has(eIdx)) endpointLookup.set(eIdx, []);
    endpointLookup.get(eIdx)!.push({ stripIdx: i, reverse: true });
  }

  const bfsVisited = new Uint8Array(TOTAL_CELLS);
  const bfsQueue = new Int16Array(TOTAL_CELLS * 2);

  for (let step = 1; step < strips.length; step++) {
    let bestIdx = -1;
    let bestReverse = false;
    let bestScore = Number.POSITIVE_INFINITY;

    for (let i = 0; i < strips.length; i++) {
      if (used[i]) continue;
      const s = strips[i];
      const dStart = Math.abs(s.start.x - curPos.x) + Math.abs(s.start.y - curPos.y);
      const dEnd = Math.abs(s.end.x - curPos.x) + Math.abs(s.end.y - curPos.y);
      if (dStart < bestScore) {
        bestScore = dStart;
        bestIdx = i;
        bestReverse = false;
      }
      if (dEnd < bestScore) {
        bestScore = dEnd;
        bestIdx = i;
        bestReverse = true;
      }
    }

    if (bestScore > 2) {
      bfsVisited.fill(0);
      let head = 0;
      let tail = 0;
      bfsVisited[grid.getIndex(curPos.x, curPos.y)] = 1;
      bfsQueue[tail++] = curPos.x;
      bfsQueue[tail++] = curPos.y;
      let foundBFS = false;

      while (head < tail && !foundBFS) {
        const cx = bfsQueue[head++];
        const cy = bfsQueue[head++];
        const candidates = endpointLookup.get(cy * W + cx);
        if (candidates) {
          for (const cand of candidates) {
            if (!used[cand.stripIdx]) {
              bestIdx = cand.stripIdx;
              bestReverse = cand.reverse;
              foundBFS = true;
              break;
            }
          }
          if (foundBFS) break;
        }

        for (const [dx, dy] of DIRS4) {
          const nx = cx + dx;
          const ny = cy + dy;
          if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
            const nIdx = ny * W + nx;
            if (bfsVisited[nIdx] === 0 && grid.isTraversable(nx, ny)) {
              bfsVisited[nIdx] = 1;
              bfsQueue[tail++] = nx;
              bfsQueue[tail++] = ny;
            }
          }
        }
      }
    }

    if (bestIdx === -1) break;
    used[bestIdx] = 1;
    const chosen = strips[bestIdx];
    const ordered = bestReverse ? [...chosen.cells].reverse() : chosen.cells;
    for (const c of ordered) waypoints.push(c);
    curPos = ordered[ordered.length - 1];
  }

  return waypoints;
}
