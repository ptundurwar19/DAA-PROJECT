/**
 * Unit III Dynamic Programming:
 *   1. Exact Held-Karp Bitmask TSP DP (O(K^2 * 2^K)) over K <= 12 sector crop clusters.
 *   2. 0/1 Knapsack Sortie Packing DP for priority-weighted pest hotspot budgets.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { CellType, Coordinates } from './types';
import { EnergyConfig, WindConfig } from './plannerTypes';
import { findWindTurnPathAStar } from './astar';

export interface CropCluster {
  cells: Coordinates[];
  entry: Coordinates;
  exit: Coordinates;
  prioritySum: number;
  demandSum: number;
}

/**
 * Groups sector crop cells into up to 12 spatial super-blocks and computes the
 * globally optimal inter-cluster visitation sequence via Exact Held-Karp Bitmask DP.
 */
export function buildHeldKarpClusterTour(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  energyConfig: EnergyConfig,
  windConfig: WindConfig
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;
  const TILE = 10;
  const clusters: CropCluster[] = [];

  for (let ty = 0; ty < H; ty += TILE) {
    for (let tx = 0; tx < W; tx += TILE) {
      const cells: Coordinates[] = [];
      let prioritySum = 0;
      let demandSum = 0;

      for (let x = tx; x < tx + TILE && x < W; x++) {
        const rev = ((x - tx) & 1) === 1;
        for (let dy = 0; dy < TILE; dy++) {
          const y = rev ? ty + TILE - 1 - dy : ty + dy;
          if (y >= H) continue;
          const idx = y * W + x;
          if (owner[idx] === uavIndex && grid.getCellByIndex(idx) === CellType.UNCOV_CROP) {
            cells.push({ x, y });
            prioritySum += grid.getPriorityByIndex(idx);
            demandSum += grid.getDemandByIndex(idx);
          }
        }
      }

      if (cells.length > 0) {
        clusters.push({
          cells,
          entry: cells[0],
          exit: cells[cells.length - 1],
          prioritySum,
          demandSum,
        });
      }
    }
  }

  if (clusters.length === 0) return [];

  while (clusters.length > 12) {
    const last = clusters.pop()!;
    const prev = clusters[clusters.length - 1];
    prev.cells.push(...last.cells);
    prev.exit = last.exit;
    prev.prioritySum += last.prioritySum;
    prev.demandSum += last.demandSum;
  }

  const K = clusters.length;
  const startCost = new Float64Array(K);
  const trans: number[][] = Array.from({ length: K }, () => new Array(K).fill(0));

  for (let i = 0; i < K; i++) {
    const p0 = findWindTurnPathAStar(
      grid,
      dockCenter,
      1,
      clusters[i].entry,
      energyConfig,
      windConfig
    );
    startCost[i] =
      (p0 ? p0.energyCost : 1e6) - Math.min(8.0, 0.3 * clusters[i].prioritySum);

    for (let j = 0; j < K; j++) {
      if (i === j) continue;
      const manh =
        Math.abs(clusters[i].exit.x - clusters[j].entry.x) +
        Math.abs(clusters[i].exit.y - clusters[j].entry.y);
      if (manh <= 6) {
        const pij = findWindTurnPathAStar(
          grid,
          clusters[i].exit,
          1,
          clusters[j].entry,
          energyConfig,
          windConfig
        );
        trans[i][j] = pij ? pij.energyCost : 1e6;
      } else {
        trans[i][j] = manh * energyConfig.moveEnergy + energyConfig.turnEnergy;
      }
    }
  }

  const FULL = 1 << K;
  const dp: Float64Array[] = Array.from({ length: FULL }, () => {
    const row = new Float64Array(K);
    row.fill(1e12);
    return row;
  });
  const parent: Int32Array[] = Array.from({ length: FULL }, () => {
    const row = new Int32Array(K);
    row.fill(-1);
    return row;
  });

  for (let i = 0; i < K; i++) {
    dp[1 << i][i] = startCost[i];
  }

  for (let mask = 1; mask < FULL; mask++) {
    for (let last = 0; last < K; last++) {
      if ((mask & (1 << last)) === 0 || dp[mask][last] >= 1e11) continue;
      for (let nxt = 0; nxt < K; nxt++) {
        if ((mask & (1 << nxt)) !== 0) continue;
        const nmask = mask | (1 << nxt);
        const cand = dp[mask][last] + trans[last][nxt];
        if (cand < dp[nmask][nxt]) {
          dp[nmask][nxt] = cand;
          parent[nmask][nxt] = last;
        }
      }
    }
  }

  let bestLast = 0;
  let bestCost = 1e12;
  for (let i = 0; i < K; i++) {
    if (dp[FULL - 1][i] < bestCost) {
      bestCost = dp[FULL - 1][i];
      bestLast = i;
    }
  }

  const order: number[] = [];
  let mask = FULL - 1;
  let curr = bestLast;
  while (curr !== -1) {
    order.push(curr);
    const prev = parent[mask][curr];
    mask ^= 1 << curr;
    curr = prev;
  }
  order.reverse();

  const waypoints: Coordinates[] = [];
  for (const idx of order) {
    waypoints.push(...clusters[idx].cells);
  }
  return waypoints;
}

/**
 * Unit III 0/1 Knapsack DP: selects the highest-priority subset of crop clusters
 * that fits within a single sortie chemical tank budget.
 */
export function packSortieKnapsackDP(
  clusters: readonly CropCluster[],
  tankCapacity: number
): number[] {
  const n = clusters.length;
  const W = Math.max(0, Math.floor(tankCapacity));
  if (n === 0 || W === 0) return [];

  const dp = new Int32Array(W + 1);
  const keep: Uint8Array[] = Array.from({ length: n }, () => new Uint8Array(W + 1));

  for (let i = 0; i < n; i++) {
    const wt = Math.max(1, clusters[i].demandSum);
    const val = clusters[i].prioritySum;
    for (let w = W; w >= wt; w--) {
      if (dp[w - wt] + val > dp[w]) {
        dp[w] = dp[w - wt] + val;
        keep[i][w] = 1;
      }
    }
  }

  const chosen: number[] = [];
  let remW = W;
  for (let i = n - 1; i >= 0; i--) {
    if (remW >= 0 && keep[i][remW] === 1) {
      chosen.push(i);
      remW -= Math.max(1, clusters[i].demandSum);
    }
  }
  chosen.reverse();
  return chosen;
}
