/**
 * Unit V: Edmonds-Karp Max-Flow & Min-Cut Bottleneck Extraction +
 * Flow-Balanced Multi-Dock Sector Assignment.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { CellType, DockingHubConfig, TOTAL_CELLS, createHubFromCenter, getDockPresetHubs } from './types';

const DIRS4: readonly [number, number][] = [
  [0, -1],
  [1, 0],
  [0, 1],
  [-1, 0],
];

export interface MinCutResult {
  maxFlowValue: number;
  bottleneckCellIndices: number[];
}

/**
 * Computes exact vertex-disjoint s-t Max-Flow & Min-Cut bottlenecks from the 4 corner
 * Docking Hubs to the central agricultural hub using Edmonds-Karp BFS augmenting paths.
 */
export function computeDockMinCutEdmondsKarp(grid: FieldGrid): MinCutResult {
  const W = grid.width;
  const H = grid.height;
  const SRC = TOTAL_CELLS * 2;
  const SNK = TOTAL_CELLS * 2 + 1;
  const NUM_NODES = TOTAL_CELLS * 2 + 2;
  const INF = 1_000_000;

  interface FlowEdge {
    to: number;
    rev: number;
    cap: number;
  }

  const adj: FlowEdge[][] = Array.from({ length: NUM_NODES }, () => []);
  const addEdge = (u: number, v: number, cap: number) => {
    const a: FlowEdge = { to: v, rev: adj[v].length, cap };
    const b: FlowEdge = { to: u, rev: adj[u].length, cap: 0 };
    adj[u].push(a);
    adj[v].push(b);
  };

  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      if (!grid.isTraversable(x, y)) continue;
      const idx = grid.getIndex(x, y);
      const isCenter = x >= 18 && x <= 21 && y >= 18 && y <= 21;
      const isDock = grid.isDockZone(x, y);
      const vCap = isDock || isCenter ? INF : 1;
      addEdge(2 * idx, 2 * idx + 1, vCap);

      for (const [dx, dy] of DIRS4) {
        const nx = x + dx;
        const ny = y + dy;
        if (grid.isTraversable(nx, ny)) {
          const nIdx = grid.getIndex(nx, ny);
          addEdge(2 * idx + 1, 2 * nIdx, INF);
        }
      }

      if (isCenter) {
        addEdge(2 * idx + 1, SNK, INF);
      }
    }
  }

  for (const hub of grid.getDockHubs()) {
    const { x, y } = hub.centerCoordinates;
    if (grid.isTraversable(x, y)) {
      addEdge(SRC, 2 * grid.getIndex(x, y), INF);
    }
  }

  let flow = 0;
  const parentNode = new Int32Array(NUM_NODES);
  const parentEdge = new Int32Array(NUM_NODES);
  const queue = new Int32Array(NUM_NODES);

  while (true) {
    parentNode.fill(-1);
    let head = 0;
    let tail = 0;
    queue[tail++] = SRC;
    parentNode[SRC] = SRC;

    while (head < tail && parentNode[SNK] === -1) {
      const u = queue[head++];
      const edges = adj[u];
      for (let ei = 0; ei < edges.length; ei++) {
        const e = edges[ei];
        if (parentNode[e.to] === -1 && e.cap > 0) {
          parentNode[e.to] = u;
          parentEdge[e.to] = ei;
          queue[tail++] = e.to;
          if (e.to === SNK) break;
        }
      }
    }

    if (parentNode[SNK] === -1) break;

    let push = INF;
    for (let v = SNK; v !== SRC; v = parentNode[v]) {
      const u = parentNode[v];
      push = Math.min(push, adj[u][parentEdge[v]].cap);
    }
    for (let v = SNK; v !== SRC; v = parentNode[v]) {
      const u = parentNode[v];
      const ei = parentEdge[v];
      adj[u][ei].cap -= push;
      const rev = adj[u][ei].rev;
      adj[v][rev].cap += push;
    }
    flow += push;
  }

  // Residual BFS from SRC to extract saturated vertex-split Min-Cut bottlenecks
  const reachable = new Uint8Array(NUM_NODES);
  let rHead = 0;
  let rTail = 0;
  queue[rTail++] = SRC;
  reachable[SRC] = 1;

  while (rHead < rTail) {
    const u = queue[rHead++];
    for (const e of adj[u]) {
      if (reachable[e.to] === 0 && e.cap > 0) {
        reachable[e.to] = 1;
        queue[rTail++] = e.to;
      }
    }
  }

  const bottleneckCellIndices: number[] = [];
  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (reachable[2 * i] === 1 && reachable[2 * i + 1] === 0) {
      bottleneckCellIndices.push(i);
    }
  }

  return { maxFlowValue: flow, bottleneckCellIndices };
}

/**
 * Voronoi multi-source BFS assignment across active UAVs.
 * Supports multiple UAVs sharing the same home dock by seeding shared-dock UAVs
 * at distinct neighboring dock-pad cells so each receives a balanced territory.
 */
export function assignVoronoiSectors(
  grid: FieldGrid,
  activeUavs: readonly boolean[] = [true, true, true, true],
  uavDockIndices?: readonly number[]
): Int8Array {
  const W = grid.width;
  const H = grid.height;
  const owner = new Int8Array(TOTAL_CELLS);
  owner.fill(-1);

  const queue = new Int16Array(TOTAL_CELLS * 2);
  let head = 0;
  let tail = 0;

  const hubs = grid.getDockHubs();
  const seedOffsets: [number, number][] = [
    [0, 0],
    [1, 0],
    [0, 1],
    [-1, 0],
    [0, -1],
    [1, 1],
    [-1, -1],
    [1, -1],
    [-1, 1],
  ];
  const dockUseCount = [0, 0, 0, 0];
  if (hubs.length === 0) return owner;

  for (let u = 0; u < activeUavs.length; u++) {
    if (!activeUavs[u]) continue;
    const rawIdx = uavDockIndices ? (uavDockIndices[u] ?? u) : u;
    const dockIdx = ((rawIdx % hubs.length) + hubs.length) % hubs.length;
    const hub = hubs[dockIdx];
    if (!hub) continue;
    const c = hub.centerCoordinates;
    if (!grid.isTraversable(c.x, c.y)) continue;

    const occurrence = dockUseCount[dockIdx]++;
    let sx = c.x;
    let sy = c.y;
    for (let k = occurrence; k < seedOffsets.length; k++) {
      const candX = c.x + seedOffsets[k][0];
      const candY = c.y + seedOffsets[k][1];
      if (grid.isInBounds(candX, candY) && grid.isTraversable(candX, candY) && owner[candY * W + candX] === -1) {
        sx = candX;
        sy = candY;
        break;
      }
    }

    const sIdx = grid.getIndex(sx, sy);
    if (owner[sIdx] === -1) {
      owner[sIdx] = u;
      queue[tail++] = sx;
      queue[tail++] = sy;
    }
  }

  while (head < tail) {
    const cx = queue[head++];
    const cy = queue[head++];
    const cOwner = owner[cy * W + cx];

    for (const [dx, dy] of DIRS4) {
      const nx = cx + dx;
      const ny = cy + dy;
      if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
        const nIdx = ny * W + nx;
        if (owner[nIdx] === -1 && grid.isTraversable(nx, ny)) {
          owner[nIdx] = cOwner;
          queue[tail++] = nx;
          queue[tail++] = ny;
        }
      }
    }
  }

  return owner;
}

/**
 * DARP-inspired connected workload-balanced sector partitioning (Kapoutsis et al. 2017):
 * 1. Computes exact BFS distance fields from each active UAV's launch seed.
 * 2. Iteratively scales multiplicative per-UAV weights to equalize crop demand workload.
 * 3. Repairs any orphan disconnected pockets and refines boundaries without breaking
 *    3x3 local connectivity (zero articulation disconnection).
 */
export function assignFlowBalancedSectors(
  grid: FieldGrid,
  activeUavs: readonly boolean[] = [true, true, true, true],
  uavDockIndices?: readonly number[]
): Int8Array {
  const W = grid.width;
  const H = grid.height;
  const baseOwner = assignVoronoiSectors(grid, activeUavs, uavDockIndices);

  const activeIds: number[] = [];
  for (let u = 0; u < activeUavs.length; u++) {
    if (activeUavs[u]) activeIds.push(u);
  }
  if (activeIds.length <= 1) return baseOwner;

  // Identify deterministic seed coordinate for each active UAV
  const hubs = grid.getDockHubs();
  const seedOffsets: [number, number][] = [
    [0, 0],
    [1, 0],
    [0, 1],
    [-1, 0],
    [0, -1],
    [1, 1],
    [-1, -1],
    [1, -1],
    [-1, 1],
  ];
  const dockUseCount = [0, 0, 0, 0];
  const seeds: { u: number; x: number; y: number }[] = [];
  if (hubs.length === 0) return baseOwner;
  for (const u of activeIds) {
    const rawIdx = uavDockIndices ? (uavDockIndices[u] ?? u) : u;
    const dockIdx = ((rawIdx % hubs.length) + hubs.length) % hubs.length;
    const hub = hubs[dockIdx];
    if (!hub) continue;
    const c = hub.centerCoordinates;
    if (!grid.isTraversable(c.x, c.y)) continue;
    const occ = dockUseCount[dockIdx]++;
    let sx = c.x;
    let sy = c.y;
    for (let k = occ; k < seedOffsets.length; k++) {
      const cx = c.x + seedOffsets[k][0];
      const cy = c.y + seedOffsets[k][1];
      if (grid.isInBounds(cx, cy) && grid.isTraversable(cx, cy)) {
        sx = cx;
        sy = cy;
        break;
      }
    }
    seeds.push({ u, x: sx, y: sy });
  }
  if (seeds.length <= 1) return baseOwner;

  // Precompute exact BFS distance fields from each seed
  const queue = new Int16Array(TOTAL_CELLS * 2);
  const distFields = new Map<number, Int16Array>();
  for (const s of seeds) {
    const dist = new Int16Array(TOTAL_CELLS);
    dist.fill(10000);
    let head = 0;
    let tail = 0;
    dist[s.y * W + s.x] = 0;
    queue[tail++] = s.x;
    queue[tail++] = s.y;
    while (head < tail) {
      const cx = queue[head++];
      const cy = queue[head++];
      const nd = dist[cy * W + cx] + 1;
      for (const [dx, dy] of DIRS4) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
          const nIdx = ny * W + nx;
          if (dist[nIdx] > nd && grid.isTraversable(nx, ny)) {
            dist[nIdx] = nd;
            queue[tail++] = nx;
            queue[tail++] = ny;
          }
        }
      }
    }
    distFields.set(s.u, dist);
  }

  let totalLoad = 0;
  const cellLoad = new Float64Array(TOTAL_CELLS);
  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (grid.getCellByIndex(i) === CellType.UNCOV_CROP) {
      const w = 1 + 0.06 * Math.max(0, grid.getDosageByIndex(i) - 1);
      cellLoad[i] = w;
      totalLoad += w;
    }
  }
  if (totalLoad <= 0) return baseOwner;

  const owner = new Int8Array(TOTAL_CELLS);
  owner.fill(-1);
  const weights = new Float64Array(4);
  weights.fill(1.0);
  const loads = new Float64Array(4);
  const avgLoad = totalLoad / seeds.length;

  // Iterative DARP multiplicative distance weighting
  for (let iter = 0; iter < 24; iter++) {
    loads.fill(0);
    for (let i = 0; i < TOTAL_CELLS; i++) {
      if (grid.getCellByIndex(i) === CellType.OBSTACLE) {
        owner[i] = -1;
        continue;
      }
      let bestU = -1;
      let bestVal = Number.POSITIVE_INFINITY;
      for (const s of seeds) {
        const d = distFields.get(s.u)![i];
        if (d >= 10000) continue;
        const val = d * weights[s.u];
        if (val < bestVal) {
          bestVal = val;
          bestU = s.u;
        }
      }
      owner[i] = bestU;
      if (bestU >= 0) loads[bestU] += cellLoad[i];
    }

    let minL = Number.POSITIVE_INFINITY;
    let maxL = 0;
    for (const s of seeds) {
      if (loads[s.u] < minL) minL = loads[s.u];
      if (loads[s.u] > maxL) maxL = loads[s.u];
    }
    if (maxL - minL <= 0.05 * avgLoad) break;

    for (const s of seeds) {
      const ratio = (loads[s.u] - avgLoad) / Math.max(1, avgLoad);
      weights[s.u] = Math.max(0.8, Math.min(1.25, weights[s.u] * (1.0 + 0.25 * ratio)));
    }
  }

  // Enforce strict per-UAV connectivity from its seed (reassign disconnected pockets)
  const vis = new Uint8Array(TOTAL_CELLS);
  for (const s of seeds) {
    let head = 0;
    let tail = 0;
    const sIdx = s.y * W + s.x;
    if (owner[sIdx] !== s.u) owner[sIdx] = s.u;
    vis[sIdx] = 1;
    queue[tail++] = s.x;
    queue[tail++] = s.y;
    while (head < tail) {
      const cx = queue[head++];
      const cy = queue[head++];
      for (const [dx, dy] of DIRS4) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
          const nIdx = ny * W + nx;
          if (vis[nIdx] === 0 && owner[nIdx] === s.u && grid.isTraversable(nx, ny)) {
            vis[nIdx] = 1;
            queue[tail++] = nx;
            queue[tail++] = ny;
          }
        }
      }
    }
  }

  // Reassign any cell disconnected from its assigned seed to a connected neighbor
  for (let pass = 0; pass < 8; pass++) {
    let fixedAny = false;
    for (let y = 0; y < H; y++) {
      for (let x = 0; x < W; x++) {
        const idx = y * W + x;
        if (!grid.isTraversable(x, y) || vis[idx] === 1) continue;
        for (const [dx, dy] of DIRS4) {
          const nx = x + dx;
          const ny = y + dy;
          if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
            const nIdx = ny * W + nx;
            if (vis[nIdx] === 1 && owner[nIdx] >= 0) {
              owner[idx] = owner[nIdx];
              vis[idx] = 1;
              fixedAny = true;
              break;
            }
          }
        }
      }
    }
    if (!fixedAny) break;
  }

  // Local 3x3 connectivity-safe boundary smoothing to tighten load balance
  const canFlipWithoutSplit = (x: number, y: number, u: number): boolean => {
    const nbrs: [number, number][] = [];
    for (const [dx, dy] of DIRS4) {
      const nx = x + dx;
      const ny = y + dy;
      if (nx >= 0 && nx < W && ny >= 0 && ny < H && owner[ny * W + nx] === u) {
        nbrs.push([nx, ny]);
      }
    }
    if (nbrs.length <= 1) return true;
    // Check that all u-owned 4-neighbors of (x, y) are mutually reachable inside the 3x3 ring excluding (x, y)
    const ringVis = new Uint8Array(9);
    const rq: [number, number][] = [nbrs[0]];
    ringVis[(nbrs[0][1] - (y - 1)) * 3 + (nbrs[0][0] - (x - 1))] = 1;
    let reached = 0;
    while (rq.length > 0) {
      const [cx, cy] = rq.pop()!;
      reached++;
      for (const [dx, dy] of DIRS4) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (Math.abs(nx - x) > 1 || Math.abs(ny - y) > 1) continue;
        if (nx === x && ny === y) continue;
        if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue;
        const rIdx = (ny - (y - 1)) * 3 + (nx - (x - 1));
        if (ringVis[rIdx] === 0 && owner[ny * W + nx] === u) {
          ringVis[rIdx] = 1;
          rq.push([nx, ny]);
        }
      }
    }
    // Every 4-neighbor in nbrs must be visited
    for (const [nx, ny] of nbrs) {
      if (ringVis[(ny - (y - 1)) * 3 + (nx - (x - 1))] === 0) return false;
    }
    return reached >= nbrs.length;
  };

  loads.fill(0);
  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (owner[i] >= 0) loads[owner[i]] += cellLoad[i];
  }
  const targetMax = avgLoad * 1.03;

  for (let pass = 0; pass < 20; pass++) {
    let changed = false;
    for (const s of seeds) {
      const u = s.u;
      if (loads[u] <= targetMax) continue;
      for (let y = 0; y < H && loads[u] > targetMax; y++) {
        for (let x = 0; x < W && loads[u] > targetMax; x++) {
          const idx = y * W + x;
          if (owner[idx] !== u || grid.getCellByIndex(idx) !== CellType.UNCOV_CROP) continue;
          if (grid.isDockZone(x, y)) continue;
          if (!canFlipWithoutSplit(x, y, u)) continue;
          let bestNbr = -1;
          let bestLoad = loads[u] - cellLoad[idx];
          for (const [dx, dy] of DIRS4) {
            const nx = x + dx;
            const ny = y + dy;
            if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
              const nOwner = owner[ny * W + nx];
              if (nOwner >= 0 && nOwner !== u && activeUavs[nOwner] && loads[nOwner] < bestLoad) {
                bestLoad = loads[nOwner];
                bestNbr = nOwner;
              }
            }
          }
          if (bestNbr !== -1) {
            owner[idx] = bestNbr;
            loads[u] -= cellLoad[idx];
            loads[bestNbr] += cellLoad[idx];
            changed = true;
          }
        }
      }
    }
    if (!changed) break;
  }

  return owner;
}

/**
 * Graph k-Median Facility Location Optimizer:
 * Evaluates obstacle-free 3x3 candidate pads via exact BFS distance fields and selects
 * `targetDockCount` (1 to 4) non-overlapping depots minimizing average crop-to-nearest-depot distance.
 */
export function optimizeDockLocationsKMedian(
  grid: FieldGrid,
  targetDockCount?: number
): DockingHubConfig[] {
  const W = grid.width;
  const H = grid.height;
  const baseHubs = grid.getDockHubs();
  const targetK = Math.min(4, Math.max(1, targetDockCount ?? baseHubs.length));

  // 1. Collect valid obstacle-free 3x3 candidate centers on a coarse lattice
  const candidates: { x: number; y: number }[] = [];
  const coords = [4, 9, 14, 19, 25, 30, 35];
  for (const cy of coords) {
    for (const cx of coords) {
      let clear = true;
      for (let dy = -1; dy <= 1 && clear; dy++) {
        for (let dx = -1; dx <= 1; dx++) {
          if (!grid.isTraversable(cx + dx, cy + dy)) {
            clear = false;
            break;
          }
        }
      }
      if (clear) candidates.push({ x: cx, y: cy });
    }
  }

  // Fallback if field is very dense
  if (candidates.length < targetK) {
    return baseHubs.slice(0, targetK).map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }));
  }

  // 2. Sample traversable crop indices (stride 2) for fast k-median objective evaluation
  const sampleIndices: number[] = [];
  for (let y = 0; y < H; y += 2) {
    for (let x = 0; x < W; x += 2) {
      const idx = y * W + x;
      if (grid.isTraversable(x, y)) sampleIndices.push(idx);
    }
  }

  // 3. Precompute exact BFS distance vector from each candidate to sampled crop cells
  const bfsQueue = new Int16Array(TOTAL_CELLS * 2);
  const distFields: Int16Array[] = candidates.map((cand) => {
    const dist = new Int16Array(TOTAL_CELLS);
    dist.fill(10000);
    let head = 0;
    let tail = 0;
    dist[cand.y * W + cand.x] = 0;
    bfsQueue[tail++] = cand.x;
    bfsQueue[tail++] = cand.y;

    while (head < tail) {
      const cx = bfsQueue[head++];
      const cy = bfsQueue[head++];
      const dNext = dist[cy * W + cx] + 1;
      for (const [dx, dy] of DIRS4) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
          const nIdx = ny * W + nx;
          if (dist[nIdx] > dNext && grid.isTraversable(nx, ny)) {
            dist[nIdx] = dNext;
            bfsQueue[tail++] = nx;
            bfsQueue[tail++] = ny;
          }
        }
      }
    }
    return dist;
  });

  // 4. Greedy k-median selection + 1-swap local refinement (k = 4)
  const chosen: number[] = [];
  const currentMin = new Int16Array(sampleIndices.length);
  currentMin.fill(10000);

  const overlapsChosen = (candIdx: number, ignoreSlot = -1): boolean => {
    const c = candidates[candIdx];
    for (let s = 0; s < chosen.length; s++) {
      if (s === ignoreSlot) continue;
      const o = candidates[chosen[s]];
      if (Math.abs(c.x - o.x) <= 3 && Math.abs(c.y - o.y) <= 3) return true;
    }
    return false;
  };

  for (let k = 0; k < targetK; k++) {
    let bestCand = -1;
    let bestTotal = Number.POSITIVE_INFINITY;
    for (let ci = 0; ci < candidates.length; ci++) {
      if (overlapsChosen(ci)) continue;
      const df = distFields[ci];
      let sum = 0;
      for (let s = 0; s < sampleIndices.length; s++) {
        const d = df[sampleIndices[s]];
        sum += d < currentMin[s] ? d : currentMin[s];
      }
      if (sum < bestTotal) {
        bestTotal = sum;
        bestCand = ci;
      }
    }
    if (bestCand === -1) break;
    chosen.push(bestCand);
    const df = distFields[bestCand];
    for (let s = 0; s < sampleIndices.length; s++) {
      const d = df[sampleIndices[s]];
      if (d < currentMin[s]) currentMin[s] = d;
    }
  }

  // 1-swap refinement pass
  const evalSet = (set: number[]): number => {
    let total = 0;
    for (let s = 0; s < sampleIndices.length; s++) {
      const cellIdx = sampleIndices[s];
      let best = 10000;
      for (const ci of set) {
        const d = distFields[ci][cellIdx];
        if (d < best) best = d;
      }
      total += best;
    }
    return total;
  };

  if (chosen.length === targetK && targetK > 1) {
    let bestObj = evalSet(chosen);
    let improved = true;
    while (improved) {
      improved = false;
      for (let slot = 0; slot < targetK; slot++) {
        const orig = chosen[slot];
        for (let ci = 0; ci < candidates.length; ci++) {
          if (overlapsChosen(ci, slot)) continue;
          chosen[slot] = ci;
          const obj = evalSet(chosen);
          if (obj < bestObj) {
            bestObj = obj;
            improved = true;
            break;
          } else {
            chosen[slot] = orig;
          }
        }
      }
    }
  }

  if (targetK === 1) {
    const pt = chosen.length > 0 ? candidates[chosen[0]] : baseHubs[0].centerCoordinates;
    return [createHubFromCenter('TL', 'Farm Depot A (Opt)', pt.x, pt.y)];
  }

  // Assign chosen coordinates to TL/TR/BL/BR slots in consistent spatial order (NW, NE, SW, SE)
  const pts = chosen.map((ci) => candidates[ci]);
  while (pts.length < 4) {
    pts.push((baseHubs[pts.length] ?? baseHubs[0]).centerCoordinates);
  }
  pts.sort((a, b) => a.y - b.y || a.x - b.x);
  const top = pts.slice(0, 2).sort((a, b) => a.x - b.x);
  const bot = pts.slice(2, 4).sort((a, b) => a.x - b.x);
  const ordered = [top[0], top[1], bot[0], bot[1]];

  const defaultTemplates = getDockPresetHubs('CORNERS');
  return defaultTemplates.map((h, idx) =>
    createHubFromCenter(h.id, h.name, ordered[idx].x, ordered[idx].y)
  );
}

/**
 * Unit IV Conflict-Free Dock Pad Interval Scheduling:
 * Given current recharging/returning intervals per dock and pad capacity m,
 * returns the earliest conflict-free start tick (waitTicks) for a new arrival at tick `eta`.
 */
export function computeDockPadWaitTicks(
  dockIntervals: readonly (readonly [number, number][])[],
  dockIdx: number,
  etaTick: number,
  padCapacity: number
): number {
  const intervals = dockIntervals[dockIdx];
  if (!intervals || intervals.length === 0) return 0;
  const cap = Math.max(1, padCapacity);
  const sorted = [...intervals].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const padFreeAt = new Array<number>(cap).fill(0);
  for (const [s, e] of sorted) {
    let minPad = 0;
    for (let p = 1; p < cap; p++) {
      if (padFreeAt[p] < padFreeAt[minPad]) minPad = p;
    }
    const start = Math.max(s, padFreeAt[minPad]);
    padFreeAt[minPad] = start + Math.max(1, e - s);
  }
  let earliestPad = padFreeAt[0];
  for (let p = 1; p < cap; p++) {
    if (padFreeAt[p] < earliestPad) earliestPad = padFreeAt[p];
  }
  return Math.max(0, earliestPad - etaTick);
}
