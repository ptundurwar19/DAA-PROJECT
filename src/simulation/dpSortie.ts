/**
 * Unit III Dynamic Programming:
 *   1. Connected-Component Patch Decomposition (obstacle-aware crop islands).
 *   2. 0/1 Knapsack Sortie Packing DP (`packSortieKnapsackDP`) for priority-weighted tank sorties.
 *   3. Exact Held-Karp Bitmask TSP DP (O(K^2 * 2^K)) over K <= 12 clusters per batch.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { CellType, Coordinates, TOTAL_CELLS } from './types';
import { EnergyConfig, WindConfig } from './plannerTypes';
import { findWindTurnPathAStar } from './astar';

export interface CropCluster {
  cells: Coordinates[];
  entry: Coordinates;
  exit: Coordinates;
  prioritySum: number;
  demandSum: number;
}

const DIRS4: readonly [number, number][] = [
  [0, -1],
  [1, 0],
  [0, 1],
  [-1, 0],
];

/**
 * Extracts obstacle-aware connected crop patches inside a UAV's sector,
 * splitting oversized contiguous patches cleanly so K <= 12 per Held-Karp batch.
 */
function extractCropClusters(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  windConfig: WindConfig
): CropCluster[] {
  const W = grid.width;
  const H = grid.height;
  const visited = new Uint8Array(TOTAL_CELLS);
  const queue = new Int16Array(TOTAL_CELLS * 2);
  const rawPatches: Coordinates[][] = [];

  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const idx = y * W + x;
      if (
        visited[idx] === 0 &&
        owner[idx] === uavIndex &&
        grid.getCellByIndex(idx) === CellType.UNCOV_CROP
      ) {
        const comp: Coordinates[] = [];
        let head = 0;
        let tail = 0;
        visited[idx] = 1;
        queue[tail++] = x;
        queue[tail++] = y;

        while (head < tail) {
          const cx = queue[head++];
          const cy = queue[head++];
          comp.push({ x: cx, y: cy });

          for (const [dx, dy] of DIRS4) {
            const nx = cx + dx;
            const ny = cy + dy;
            if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
              const nIdx = ny * W + nx;
              if (
                visited[nIdx] === 0 &&
                owner[nIdx] === uavIndex &&
                grid.getCellByIndex(nIdx) === CellType.UNCOV_CROP
              ) {
                visited[nIdx] = 1;
                queue[tail++] = nx;
                queue[tail++] = ny;
              }
            }
          }
        }
        rawPatches.push(comp);
      }
    }
  }

  // Order each patch internally using obstacle-aware Choset monotone sweeps
  // (prevents bounding-box sweeps from crossing internal tree/terrace walls)
  const clusters: CropCluster[] = [];

  const orderPatchCells = (pts: Coordinates[]): Coordinates[] => {
    const inPatch = new Set(pts.map((p) => p.y * W + p.x));
    let minX = W, maxX = 0, minY = H, maxY = 0;
    for (const p of pts) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }

    const buildMonotoneSlices = (vertical: boolean): Coordinates[][] => {
      interface Sl { pos: number; a: number; b: number }
      interface Cell { slices: Sl[]; lastA: number; lastB: number }
      const done: Cell[] = [];
      let active: Cell[] = [];
      const oMin = vertical ? minX : minY;
      const oMax = vertical ? maxX : maxY;
      const iMin = vertical ? minY : minX;
      const iMax = vertical ? maxY : maxX;

      for (let outer = oMin; outer <= oMax; outer++) {
        const ivs: Sl[] = [];
        let inner = iMin;
        while (inner <= iMax) {
          const x = vertical ? outer : inner;
          const y = vertical ? inner : outer;
          if (inPatch.has(y * W + x)) {
            const a = inner;
            while (inner <= iMax) {
              const cx = vertical ? outer : inner;
              const cy = vertical ? inner : outer;
              if (inPatch.has(cy * W + cx)) inner++;
              else break;
            }
            ivs.push({ pos: outer, a, b: inner - 1 });
          } else {
            inner++;
          }
        }
        if (active.length === 0) {
          active = ivs.map((iv) => ({ slices: [iv], lastA: iv.a, lastB: iv.b }));
          continue;
        }
        const cOv: number[][] = active.map(() => []);
        const iOv: number[][] = ivs.map(() => []);
        for (let ci = 0; ci < active.length; ci++) {
          for (let ii = 0; ii < ivs.length; ii++) {
            if (Math.max(active[ci].lastA, ivs[ii].a) <= Math.min(active[ci].lastB, ivs[ii].b)) {
              cOv[ci].push(ii);
              iOv[ii].push(ci);
            }
          }
        }
        const nextAct: Cell[] = [];
        const usedI = new Uint8Array(ivs.length);
        for (let ci = 0; ci < active.length; ci++) {
          if (cOv[ci].length === 1 && iOv[cOv[ci][0]].length === 1) {
            const iv = ivs[cOv[ci][0]];
            active[ci].slices.push(iv);
            active[ci].lastA = iv.a;
            active[ci].lastB = iv.b;
            nextAct.push(active[ci]);
            usedI[cOv[ci][0]] = 1;
          } else {
            done.push(active[ci]);
          }
        }
        for (let ii = 0; ii < ivs.length; ii++) {
          if (!usedI[ii]) nextAct.push({ slices: [ivs[ii]], lastA: ivs[ii].a, lastB: ivs[ii].b });
        }
        active = nextAct;
      }
      for (const c of active) done.push(c);
      return done.map((c) => {
        const res: Coordinates[] = [];
        for (let s = 0; s < c.slices.length; s++) {
          const sl = c.slices[s];
          const rev = (s & 1) === 1;
          for (let k = sl.a; k <= sl.b; k++) {
            const inn = rev ? sl.b - (k - sl.a) : k;
            res.push(vertical ? { x: sl.pos, y: inn } : { x: inn, y: sl.pos });
          }
        }
        return res;
      });
    };

    const spanX = maxX - minX;
    const spanY = maxY - minY;
    const crossVert = windConfig.windDirection === 1 || windConfig.windDirection === 3;
    const vCells = buildMonotoneSlices(true);
    const hCells = buildMonotoneSlices(false);
    const chosen =
      vCells.length < hCells.length
        ? vCells
        : hCells.length < vCells.length
        ? hCells
        : spanX < spanY
        ? vCells
        : spanY < spanX
        ? hCells
        : crossVert
        ? vCells
        : hCells;

    // Chain monotone sub-cells nearest-endpoint first
    if (chosen.length <= 1) return chosen[0] ?? [];
    const used = new Uint8Array(chosen.length);
    const ordered: Coordinates[] = [...chosen[0]];
    used[0] = 1;
    let cur = ordered[ordered.length - 1];
    for (let step = 1; step < chosen.length; step++) {
      let best = -1;
      let rev = false;
      let bestD = Number.POSITIVE_INFINITY;
      for (let i = 0; i < chosen.length; i++) {
        if (used[i]) continue;
        const c = chosen[i];
        const ds = Math.abs(c[0].x - cur.x) + Math.abs(c[0].y - cur.y);
        const de = Math.abs(c[c.length - 1].x - cur.x) + Math.abs(c[c.length - 1].y - cur.y);
        if (ds < bestD) { bestD = ds; best = i; rev = false; }
        if (de < bestD) { bestD = de; best = i; rev = true; }
      }
      if (best === -1) break;
      used[best] = 1;
      const arr = rev ? [...chosen[best]].reverse() : chosen[best];
      for (const p of arr) ordered.push(p);
      cur = ordered[ordered.length - 1];
    }
    return ordered;
  };

  for (const patch of rawPatches) {
    const ordered = orderPatchCells(patch);
    // Split oversized contiguous patches into manageable ~45-cell sub-clusters
    const chunkSize = ordered.length > 90 ? Math.ceil(ordered.length / Math.ceil(ordered.length / 45)) : ordered.length;
    for (let i = 0; i < ordered.length; i += chunkSize) {
      const slice = ordered.slice(i, i + chunkSize);
      let prioritySum = 0;
      let demandSum = 0;
      for (const c of slice) {
        const idx = grid.getIndex(c.x, c.y);
        prioritySum += grid.getPriorityByIndex(idx);
        demandSum += Math.max(0.5, grid.getDosageByIndex(idx));
      }
      clusters.push({
        cells: slice,
        entry: slice[0],
        exit: slice[slice.length - 1],
        prioritySum,
        demandSum,
      });
    }
  }

  return clusters;
}

/**
 * Solves Exact Held-Karp Bitmask TSP DP over a batch of <= 12 clusters.
 */
function solveHeldKarpBatch(
  grid: FieldGrid,
  clusters: readonly CropCluster[],
  startPoint: Coordinates,
  energyConfig: EnergyConfig,
  windConfig: WindConfig
): CropCluster[] {
  const K = clusters.length;
  if (K <= 1) return [...clusters];

  const startCost = new Float64Array(K);
  const endCost = new Float64Array(K);
  const trans: number[][] = Array.from({ length: K }, () => new Array(K).fill(0));

  for (let i = 0; i < K; i++) {
    const p0 = findWindTurnPathAStar(
      grid,
      startPoint,
      1,
      clusters[i].entry,
      energyConfig,
      windConfig,
      0.7
    );
    const p0Rev = findWindTurnPathAStar(
      grid,
      startPoint,
      1,
      clusters[i].exit,
      energyConfig,
      windConfig,
      0.7
    );
    const e0 = Math.min(p0 ? p0.energyCost : 1e6, p0Rev ? p0Rev.energyCost : 1e6);
    startCost[i] = e0;
    // Closed-loop depot return cost from cluster i back toward startPoint
    const dBack = Math.min(
      Math.abs(clusters[i].exit.x - startPoint.x) + Math.abs(clusters[i].exit.y - startPoint.y),
      Math.abs(clusters[i].entry.x - startPoint.x) + Math.abs(clusters[i].entry.y - startPoint.y)
    );
    endCost[i] = dBack * energyConfig.moveEnergy * 0.6;

    for (let j = 0; j < K; j++) {
      if (i === j) continue;
      const dEE = Math.abs(clusters[i].exit.x - clusters[j].entry.x) + Math.abs(clusters[i].exit.y - clusters[j].entry.y);
      const dES = Math.abs(clusters[i].exit.x - clusters[j].exit.x) + Math.abs(clusters[i].exit.y - clusters[j].exit.y);
      const dSE = Math.abs(clusters[i].entry.x - clusters[j].entry.x) + Math.abs(clusters[i].entry.y - clusters[j].entry.y);
      const dSS = Math.abs(clusters[i].entry.x - clusters[j].exit.x) + Math.abs(clusters[i].entry.y - clusters[j].exit.y);
      const bestManh = Math.min(dEE, dES, dSE, dSS);
      if (bestManh <= 25) {
        const useRevJ = Math.min(dES, dSS) < Math.min(dEE, dSE);
        const targetPt = useRevJ ? clusters[j].exit : clusters[j].entry;
        const fromPt = Math.min(dEE, dES) <= Math.min(dSE, dSS) ? clusters[i].exit : clusters[i].entry;
        const pij = findWindTurnPathAStar(
          grid,
          fromPt,
          1,
          targetPt,
          energyConfig,
          windConfig,
          0.5
        );
        trans[i][j] = pij ? pij.energyCost : 1e6;
      } else {
        trans[i][j] = bestManh * energyConfig.moveEnergy * 1.15 + energyConfig.turnEnergy;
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
    if (dp[FULL - 1][i] + endCost[i] < bestCost) {
      bestCost = dp[FULL - 1][i] + endCost[i];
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

  return order.map((idx) => clusters[idx]);
}

/**
 * Unit III Combined 0/1 Knapsack Sortie Packing + Exact Held-Karp Bitmask TSP DP.
 * Groups crop islands, packs highest-priority islands per sortie tank capacity,
 * and orders each sortie (or batch of <= 12) via exact Held-Karp TSP DP.
 */
export function buildHeldKarpClusterTour(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  energyConfig: EnergyConfig,
  windConfig: WindConfig
): Coordinates[] {
  let remaining = extractCropClusters(grid, owner, uavIndex, windConfig);
  if (remaining.length === 0) return [];

  // When all clusters fit cleanly into Held-Karp (K <= 12), solve exact global TSP first!
  if (remaining.length <= 12) {
    const ordered = solveHeldKarpBatch(grid, remaining, dockCenter, energyConfig, windConfig);
    const waypoints: Coordinates[] = [];
    let anchor: Coordinates = { ...dockCenter };
    for (const cl of ordered) {
      const dEntry = Math.abs(cl.entry.x - anchor.x) + Math.abs(cl.entry.y - anchor.y);
      const dExit = Math.abs(cl.exit.x - anchor.x) + Math.abs(cl.exit.y - anchor.y);
      if (dExit < dEntry) {
        for (let k = cl.cells.length - 1; k >= 0; k--) waypoints.push(cl.cells[k]);
        anchor = cl.entry;
      } else {
        waypoints.push(...cl.cells);
        anchor = cl.exit;
      }
    }
    return waypoints;
  }

  const waypoints: Coordinates[] = [];
  let anchor: Coordinates = { ...dockCenter };

  while (remaining.length > 0) {
    // Scale cluster demand to integer tenths so 0.5x light doses pack accurately in 0/1 Knapsack DP
    const scaled = remaining.map((cl) => ({
      ...cl,
      demandSum: Math.max(1, Math.round(cl.demandSum * 10)),
    }));
    const pickedIndices = packSortieKnapsackDP(scaled, Math.round(energyConfig.tankCapacity * 10));
    let batch: CropCluster[];
    if (pickedIndices.length === 0) {
      remaining.sort(
        (a, b) => b.prioritySum / Math.max(1, b.demandSum) - a.prioritySum / Math.max(1, a.demandSum)
      );
      batch = [remaining.shift()!];
    } else {
      const pickedSet = new Set(pickedIndices);
      batch = pickedIndices.map((idx) => remaining[idx]);
      remaining = remaining.filter((_, idx) => !pickedSet.has(idx));
    }

    while (batch.length > 0) {
      batch.sort(
        (a, b) =>
          Math.min(
            Math.abs(a.entry.x - anchor.x) + Math.abs(a.entry.y - anchor.y),
            Math.abs(a.exit.x - anchor.x) + Math.abs(a.exit.y - anchor.y)
          ) -
          Math.min(
            Math.abs(b.entry.x - anchor.x) + Math.abs(b.entry.y - anchor.y),
            Math.abs(b.exit.x - anchor.x) + Math.abs(b.exit.y - anchor.y)
          )
      );
      let chunk = batch.splice(0, 12);
      if (chunk.length > 1) {
        chunk = solveHeldKarpBatch(grid, chunk, anchor, energyConfig, windConfig);
      }
      for (const cl of chunk) {
        const dEntry = Math.abs(cl.entry.x - anchor.x) + Math.abs(cl.entry.y - anchor.y);
        const dExit = Math.abs(cl.exit.x - anchor.x) + Math.abs(cl.exit.y - anchor.y);
        if (dExit < dEntry) {
          for (let k = cl.cells.length - 1; k >= 0; k--) waypoints.push(cl.cells[k]);
          anchor = cl.entry;
        } else {
          waypoints.push(...cl.cells);
          anchor = cl.exit;
        }
      }
    }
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
