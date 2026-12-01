/**
 * Wind-Aligned Strip Decomposition (Flow-STC v3),
 * Adaptive Aspect/Crosswind Boustrophedon Lawnmower (BOUSTROPHEDON_SWEEP),
 * and Unit VI Simulated Annealing 2-Opt Multi-Factor VRA Solver (SA_2OPT_VRA).
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { CellType, Coordinates, TOTAL_CELLS } from './types';
import {
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  EnergyConfig,
  WindConfig,
  windMoveMultiplier,
} from './plannerTypes';
import { SeededRNG } from './rng';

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
  avgElev: number;
  demandSum: number;
  prioritySum: number;
}

/**
 * Unit II Divide & Conquer: Choset Boustrophedon Cellular Decomposition (BCD)
 * Splits non-convex obstacle regions at critical sweep-line points into monotone
 * obstacle-free sub-cells, sweeps each cell back-and-forth, and chains sub-cells
 * via nearest-endpoint BFS traversal.
 */
function buildBCDDecomposition(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  verticalSlices: boolean
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;
  const outerMax = verticalSlices ? W : H;
  const innerMax = verticalSlices ? H : W;

  interface SliceInterval {
    pos: number;
    a: number;
    b: number;
  }
  interface OpenBCDCell {
    slices: SliceInterval[];
    lastA: number;
    lastB: number;
  }

  const completedCells: OpenBCDCell[] = [];
  let activeCells: OpenBCDCell[] = [];

  for (let outer = 0; outer < outerMax; outer++) {
    const intervals: SliceInterval[] = [];
    let inner = 0;
    while (inner < innerMax) {
      const x = verticalSlices ? outer : inner;
      const y = verticalSlices ? inner : outer;
      const idx = y * W + x;
      if (owner[idx] === uavIndex && grid.getCellByIndex(idx) === CellType.UNCOV_CROP) {
        const a = inner;
        while (inner < innerMax) {
          const cx = verticalSlices ? outer : inner;
          const cy = verticalSlices ? inner : outer;
          const cIdx = cy * W + cx;
          if (owner[cIdx] === uavIndex && grid.getCellByIndex(cIdx) === CellType.UNCOV_CROP) {
            inner++;
          } else {
            break;
          }
        }
        intervals.push({ pos: outer, a, b: inner - 1 });
      } else {
        inner++;
      }
    }

    if (activeCells.length === 0) {
      activeCells = intervals.map((iv) => ({ slices: [iv], lastA: iv.a, lastB: iv.b }));
      continue;
    }

    const cellOverlaps: number[][] = activeCells.map(() => []);
    const ivOverlaps: number[][] = intervals.map(() => []);

    for (let ci = 0; ci < activeCells.length; ci++) {
      const c = activeCells[ci];
      for (let ii = 0; ii < intervals.length; ii++) {
        const iv = intervals[ii];
        if (Math.max(c.lastA, iv.a) <= Math.min(c.lastB, iv.b)) {
          cellOverlaps[ci].push(ii);
          ivOverlaps[ii].push(ci);
        }
      }
    }

    const nextActive: OpenBCDCell[] = [];
    const matchedIv = new Uint8Array(intervals.length);

    for (let ci = 0; ci < activeCells.length; ci++) {
      const c = activeCells[ci];
      if (cellOverlaps[ci].length === 1) {
        const ii = cellOverlaps[ci][0];
        if (ivOverlaps[ii].length === 1) {
          const iv = intervals[ii];
          c.slices.push(iv);
          c.lastA = iv.a;
          c.lastB = iv.b;
          nextActive.push(c);
          matchedIv[ii] = 1;
          continue;
        }
      }
      completedCells.push(c);
    }

    for (let ii = 0; ii < intervals.length; ii++) {
      if (!matchedIv[ii]) {
        const iv = intervals[ii];
        nextActive.push({ slices: [iv], lastA: iv.a, lastB: iv.b });
      }
    }

    activeCells = nextActive;
  }

  for (const c of activeCells) completedCells.push(c);
  if (completedCells.length === 0) return [];

  // Convert each monotone BCD sub-cell into a boustrophedon Coordinate array
  const subTours: Coordinates[][] = completedCells.map((cell) => {
    const pts: Coordinates[] = [];
    for (let s = 0; s < cell.slices.length; s++) {
      const sl = cell.slices[s];
      const rev = (s & 1) === 1;
      for (let k = sl.a; k <= sl.b; k++) {
        const inner = rev ? sl.b - (k - sl.a) : k;
        pts.push(verticalSlices ? { x: sl.pos, y: inner } : { x: inner, y: sl.pos });
      }
    }
    return pts;
  });

  // Chain monotone BCD cells starting closest to dockCenter using BFS-aware nearest-endpoint
  const used = new Uint8Array(subTours.length);
  let firstIdx = 0;
  let firstRev = false;
  let minStartDist = Number.POSITIVE_INFINITY;
  for (let i = 0; i < subTours.length; i++) {
    const t = subTours[i];
    const sPt = t[0];
    const ePt = t[t.length - 1];
    const ds = Math.abs(sPt.x - dockCenter.x) + Math.abs(sPt.y - dockCenter.y);
    const de = Math.abs(ePt.x - dockCenter.x) + Math.abs(ePt.y - dockCenter.y);
    if (ds < minStartDist) {
      minStartDist = ds;
      firstIdx = i;
      firstRev = false;
    }
    if (de < minStartDist) {
      minStartDist = de;
      firstIdx = i;
      firstRev = true;
    }
  }

  const waypoints: Coordinates[] = [];
  used[firstIdx] = 1;
  const firstOrdered = firstRev ? [...subTours[firstIdx]].reverse() : subTours[firstIdx];
  for (const p of firstOrdered) waypoints.push(p);
  let curPos = waypoints[waypoints.length - 1];

  const endpointLookup = new Map<number, { cellIdx: number; rev: boolean }[]>();
  for (let i = 0; i < subTours.length; i++) {
    const sIdx = grid.getIndex(subTours[i][0].x, subTours[i][0].y);
    const eIdx = grid.getIndex(
      subTours[i][subTours[i].length - 1].x,
      subTours[i][subTours[i].length - 1].y
    );
    if (!endpointLookup.has(sIdx)) endpointLookup.set(sIdx, []);
    endpointLookup.get(sIdx)!.push({ cellIdx: i, rev: false });
    if (!endpointLookup.has(eIdx)) endpointLookup.set(eIdx, []);
    endpointLookup.get(eIdx)!.push({ cellIdx: i, rev: true });
  }

  const bfsVis = new Uint8Array(TOTAL_CELLS);
  const bfsQ = new Int16Array(TOTAL_CELLS * 2);

  for (let step = 1; step < subTours.length; step++) {
    let bestIdx = -1;
    let bestRev = false;
    let bestScore = Number.POSITIVE_INFINITY;

    for (let i = 0; i < subTours.length; i++) {
      if (used[i]) continue;
      const t = subTours[i];
      const sPt = t[0];
      const ePt = t[t.length - 1];
      const ds = Math.abs(sPt.x - curPos.x) + Math.abs(sPt.y - curPos.y);
      const de = Math.abs(ePt.x - curPos.x) + Math.abs(ePt.y - curPos.y);
      if (ds < bestScore) {
        bestScore = ds;
        bestIdx = i;
        bestRev = false;
      }
      if (de < bestScore) {
        bestScore = de;
        bestIdx = i;
        bestRev = true;
      }
    }

    if (bestScore > 2) {
      bfsVis.fill(0);
      let head = 0;
      let tail = 0;
      bfsVis[grid.getIndex(curPos.x, curPos.y)] = 1;
      bfsQ[tail++] = curPos.x;
      bfsQ[tail++] = curPos.y;
      let found = false;
      while (head < tail && !found) {
        const cx = bfsQ[head++];
        const cy = bfsQ[head++];
        const cands = endpointLookup.get(cy * W + cx);
        if (cands) {
          for (const c of cands) {
            if (!used[c.cellIdx]) {
              bestIdx = c.cellIdx;
              bestRev = c.rev;
              found = true;
              break;
            }
          }
          if (found) break;
        }
        for (const [dx, dy] of DIRS4) {
          const nx = cx + dx;
          const ny = cy + dy;
          if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
            const nIdx = ny * W + nx;
            if (bfsVis[nIdx] === 0 && grid.isTraversable(nx, ny)) {
              bfsVis[nIdx] = 1;
              bfsQ[tail++] = nx;
              bfsQ[tail++] = ny;
            }
          }
        }
      }
    }

    if (bestIdx === -1) break;
    used[bestIdx] = 1;
    const chosen = bestRev ? [...subTours[bestIdx]].reverse() : subTours[bestIdx];
    for (const p of chosen) waypoints.push(p);
    curPos = waypoints[waypoints.length - 1];
  }

  return waypoints;
}

function buildSimpleSerpentineSlice(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  useVertical: boolean
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;
  let minX = W, maxX = -1, minY = H, maxY = -1;
  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const idx = y * W + x;
      if (owner[idx] !== uavIndex || grid.getCellByIndex(idx) !== CellType.UNCOV_CROP) continue;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
  }
  if (maxX < minX) return [];
  const pts: Coordinates[] = [];
  if (useVertical) {
    const startFromRight = Math.abs(dockCenter.x - maxX) < Math.abs(dockCenter.x - minX);
    const startFromBottom = Math.abs(dockCenter.y - maxY) < Math.abs(dockCenter.y - minY);
    for (let step = 0; step <= maxX - minX; step++) {
      const col = startFromRight ? maxX - step : minX + step;
      const rev = startFromBottom ? (step & 1) === 0 : (step & 1) === 1;
      for (let dy = 0; dy <= maxY - minY; dy++) {
        const row = rev ? maxY - dy : minY + dy;
        const idx = row * W + col;
        if (owner[idx] === uavIndex && grid.getCellByIndex(idx) === CellType.UNCOV_CROP) {
          pts.push({ x: col, y: row });
        }
      }
    }
  } else {
    const startFromBottom = Math.abs(dockCenter.y - maxY) < Math.abs(dockCenter.y - minY);
    const startFromRight = Math.abs(dockCenter.x - maxX) < Math.abs(dockCenter.x - minX);
    for (let step = 0; step <= maxY - minY; step++) {
      const row = startFromBottom ? maxY - step : minY + step;
      const rev = startFromRight ? (step & 1) === 0 : (step & 1) === 1;
      for (let dx = 0; dx <= maxX - minX; dx++) {
        const col = rev ? maxX - dx : minX + dx;
        const idx = row * W + col;
        if (owner[idx] === uavIndex && grid.getCellByIndex(idx) === CellType.UNCOV_CROP) {
          pts.push({ x: col, y: row });
        }
      }
    }
  }
  return pts;
}

function estimateCompactTourScore(
  grid: FieldGrid,
  pts: Coordinates[],
  dockCenter: Coordinates,
  windConfig: WindConfig
): number {
  if (pts.length === 0) return Number.POSITIVE_INFINITY;
  let score = Math.abs(pts[0].x - dockCenter.x) + Math.abs(pts[0].y - dockCenter.y);
  let prevH = 1;
  for (let i = 1; i < pts.length; i++) {
    const dx = pts[i].x - pts[i - 1].x;
    const dy = pts[i].y - pts[i - 1].y;
    const manh = Math.abs(dx) + Math.abs(dy);
    const nh =
      Math.abs(dx) >= Math.abs(dy) ? (dx >= 0 ? 1 : 3) : dy >= 0 ? 2 : 0;
    const diff = Math.abs(nh - prevH);
    const turns = diff === 3 ? 1 : diff;
    let wallPen = 0;
    if (manh === 2 && pts[i].x === pts[i - 1].x && !grid.isTraversable(pts[i].x, (pts[i].y + pts[i - 1].y) >> 1)) {
      wallPen = 6;
    } else if (manh === 2 && pts[i].y === pts[i - 1].y && !grid.isTraversable((pts[i].x + pts[i - 1].x) >> 1, pts[i].y)) {
      wallPen = 6;
    } else if (manh > 2) {
      wallPen = (manh - 1) * 1.8;
    }
    score +=
      manh * windMoveMultiplier(nh as 0 | 1 | 2 | 3, windConfig) +
      turns * 1.5 +
      wallPen;
    prevH = nh;
  }
  return score;
}

/**
 * Choset Boustrophedon Cellular Decomposition Tour for BOUSTROPHEDON_SWEEP (Unit II).
 * Evaluates Choset critical-point BCD and clean crosswind serpentine sweeps,
 * picking the lowest wind + turn + obstacle-jump cost tour.
 */
export function buildAdaptiveBoustrophedonTour(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  windConfig: WindConfig = DEFAULT_WIND_CONFIG
): Coordinates[] {
  const candidates = [
    buildBCDDecomposition(grid, owner, uavIndex, dockCenter, true),
    buildBCDDecomposition(grid, owner, uavIndex, dockCenter, false),
    buildSimpleSerpentineSlice(grid, owner, uavIndex, dockCenter, true),
    buildSimpleSerpentineSlice(grid, owner, uavIndex, dockCenter, false),
  ].filter((c) => c.length > 0);
  if (candidates.length === 0) return [];
  let best = candidates[0];
  let bestScore = estimateCompactTourScore(grid, best, dockCenter, windConfig);
  for (let i = 1; i < candidates.length; i++) {
    const sc = estimateCompactTourScore(grid, candidates[i], dockCenter, windConfig);
    if (sc < bestScore) {
      bestScore = sc;
      best = candidates[i];
    }
  }
  return best;
}

export const buildSimpleBoustrophedonTour = buildAdaptiveBoustrophedonTour;

function extractStrips(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  windConfig: WindConfig
): CropStrip[] {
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

  const pushStrip = (cells: Coordinates[]) => {
    let elevSum = 0;
    let demandSum = 0;
    let prioritySum = 0;
    for (const c of cells) {
      const idx = grid.getIndex(c.x, c.y);
      elevSum += grid.getElevationByIndex(idx);
      demandSum += Math.max(0.5, grid.getDosageByIndex(idx));
      prioritySum += grid.getPriorityByIndex(idx);
    }
    strips.push({
      cells,
      start: cells[0],
      end: cells[cells.length - 1],
      avgElev: elevSum / cells.length,
      demandSum,
      prioritySum,
    });
  };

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
          pushStrip(cells);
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
          pushStrip(cells);
        } else {
          x++;
        }
      }
    }
  }

  return strips;
}

/**
 * Gabriely & Rimon (2002) MST-based Spanning Tree Coverage (STC) over 2x2 mega-cells:
 * 1. Picks optimal 2x2 grid alignment parity (ox, oy) maximizing complete crop mega-cells.
 * 2. Builds a Wind-Biased Prim Minimum Spanning Tree (Unit IV) over mega-cell components.
 * 3. Walks the right-hand Eulerian perimeter of each spanning tree starting nearest to dockCenter.
 * 4. Folds any remaining partial/odd crop cells cleanly via nearest-endpoint strip chaining.
 */
function buildGabrielyRimonMSTTour(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  windConfig: WindConfig
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;

  // 1. Choose 2x2 parity offset maximizing full crop mega-cells
  let bestOx = 0;
  let bestOy = 0;
  let bestFullCount = -1;
  for (let oy = 0; oy < 2; oy++) {
    for (let ox = 0; ox < 2; ox++) {
      let cnt = 0;
      for (let y = oy; y + 1 < H; y += 2) {
        for (let x = ox; x + 1 < W; x += 2) {
          let ok = true;
          for (let dy = 0; dy < 2 && ok; dy++) {
            for (let dx = 0; dx < 2; dx++) {
              const idx = (y + dy) * W + (x + dx);
              if (owner[idx] !== uavIndex || grid.getCellByIndex(idx) !== CellType.UNCOV_CROP) {
                ok = false;
                break;
              }
            }
          }
          if (ok) cnt++;
        }
      }
      if (cnt > bestFullCount) {
        bestFullCount = cnt;
        bestOx = ox;
        bestOy = oy;
      }
    }
  }

  if (bestFullCount <= 0) return [];

  const MW = Math.floor((W - bestOx) / 2);
  const MH = Math.floor((H - bestOy) / 2);
  const isMega = new Uint8Array(MW * MH);
  const coveredMask = new Uint8Array(TOTAL_CELLS);

  for (let my = 0; my < MH; my++) {
    for (let mx = 0; mx < MW; mx++) {
      const gx = bestOx + mx * 2;
      const gy = bestOy + my * 2;
      let ok = true;
      for (let dy = 0; dy < 2 && ok; dy++) {
        for (let dx = 0; dx < 2; dx++) {
          const idx = (gy + dy) * W + (gx + dx);
          if (owner[idx] !== uavIndex || grid.getCellByIndex(idx) !== CellType.UNCOV_CROP) {
            ok = false;
            break;
          }
        }
      }
      if (ok) isMega[my * MW + mx] = 1;
    }
  }

  // 2. Build Prim MST for each connected mega-cell component with crosswind edge bias
  // Mega directions: 0:N (0,-1), 1:E (1,0), 2:S (0,1), 3:W (-1,0)
  const treeAdj = new Uint8Array(MW * MH); // 4-bit mask of open MST edges per mega-cell
  const inTree = new Uint8Array(MW * MH);
  const crossHorizontal = windConfig.windDirection === 0 || windConfig.windDirection === 2;

  const edgeWeight = (mx: number, my: number, dir: number, parentDir: number): number => {
    const isHoriz = dir === 1 || dir === 3;
    const windW = windConfig.windStrength > 0 ? (isHoriz === crossHorizontal ? 0.72 : 1.28) : 1.0;
    const straightBonus = parentDir === dir ? -0.35 : 0;
    const nmx = mx + DIRS4[dir][0];
    const nmy = my + DIRS4[dir][1];
    const e1 = grid.getElevation(bestOx + mx * 2, bestOy + my * 2);
    const e2 = grid.getElevation(bestOx + nmx * 2, bestOy + nmy * 2);
    return windW + straightBonus + 0.25 * Math.abs(e1 - e2);
  };

  const stcLoops: Coordinates[][] = [];

  for (let sy = 0; sy < MH; sy++) {
    for (let sx = 0; sx < MW; sx++) {
      const rootM = sy * MW + sx;
      if (isMega[rootM] === 0 || inTree[rootM] === 1) continue;

      // Collect component via BFS and run Prim MST from cell closest to dockCenter
      const comp: number[] = [];
      const compVis = new Uint8Array(MW * MH);
      const bq: number[] = [rootM];
      compVis[rootM] = 1;
      let bestRoot = rootM;
      let bestRootDist = Number.POSITIVE_INFINITY;

      for (let bi = 0; bi < bq.length; bi++) {
        const m = bq[bi];
        comp.push(m);
        const mx = m % MW;
        const my = Math.floor(m / MW);
        const gx = bestOx + mx * 2;
        const gy = bestOy + my * 2;
        const d = Math.abs(gx - dockCenter.x) + Math.abs(gy - dockCenter.y);
        if (d < bestRootDist) {
          bestRootDist = d;
          bestRoot = m;
        }
        for (let dir = 0; dir < 4; dir++) {
          const nmx = mx + DIRS4[dir][0];
          const nmy = my + DIRS4[dir][1];
          if (nmx >= 0 && nmx < MW && nmy >= 0 && nmy < MH) {
            const nm = nmy * MW + nmx;
            if (isMega[nm] === 1 && compVis[nm] === 0) {
              compVis[nm] = 1;
              bq.push(nm);
            }
          }
        }
      }

      // Prim's MST over `comp` rooted at `bestRoot`
      const parentDir = new Int8Array(MW * MH).fill(-1);
      inTree[bestRoot] = 1;
      const frontier: number[] = [bestRoot];

      while (true) {
        let bestU = -1;
        let bestV = -1;
        let bestDir = -1;
        let bestW = Number.POSITIVE_INFINITY;

        for (const u of frontier) {
          const ux = u % MW;
          const uy = Math.floor(u / MW);
          for (let dir = 0; dir < 4; dir++) {
            const vx = ux + DIRS4[dir][0];
            const vy = uy + DIRS4[dir][1];
            if (vx < 0 || vx >= MW || vy < 0 || vy >= MH) continue;
            const v = vy * MW + vx;
            if (isMega[v] === 1 && inTree[v] === 0) {
              const w = edgeWeight(ux, uy, dir, parentDir[u]);
              if (w < bestW) {
                bestW = w;
                bestU = u;
                bestV = v;
                bestDir = dir;
              }
            }
          }
        }

        if (bestV === -1) break;
        inTree[bestV] = 1;
        parentDir[bestV] = bestDir;
        treeAdj[bestU] |= 1 << bestDir;
        treeAdj[bestV] |= 1 << ((bestDir + 2) & 3);
        frontier.push(bestV);
      }

      // 3. Walk the Spanning Tree Perimeter (Right-Hand Rule)
      // Sub-cells in mega (mx, my): q=0:(0,0), q=1:(1,0), q=2:(1,1), q=3:(0,1)
      // Start at sub-cell of bestRoot closest to dockCenter
      const rmx = bestRoot % MW;
      const rmy = Math.floor(bestRoot / MW);
      const rgx = bestOx + rmx * 2;
      const rgy = bestOy + rmy * 2;
      const subOffsets: readonly [number, number][] = [
        [0, 0],
        [1, 0],
        [1, 1],
        [0, 1],
      ];
      let startSubX = rgx;
      let startSubY = rgy;
      let minSubD = Number.POSITIVE_INFINITY;
      for (const [sdx, sdy] of subOffsets) {
        const sx0 = rgx + sdx;
        const sy0 = rgy + sdy;
        const d = Math.abs(sx0 - dockCenter.x) + Math.abs(sy0 - dockCenter.y);
        if (d < minSubD) {
          minSubD = d;
          startSubX = sx0;
          startSubY = sy0;
        }
      }

      // Check whether moving from sub-cell (ax, ay) to adjacent sub-cell (bx, by) is allowed
      // (i.e. inside same mega-cell OR across an open MST edge between mega-cells)
      const canStepSTC = (ax: number, ay: number, bx: number, by: number): boolean => {
        const amx = Math.floor((ax - bestOx) / 2);
        const amy = Math.floor((ay - bestOy) / 2);
        const bmx = Math.floor((bx - bestOx) / 2);
        const bmy = Math.floor((by - bestOy) / 2);
        if (bmx < 0 || bmx >= MW || bmy < 0 || bmy >= MH) return false;
        if (isMega[bmy * MW + bmx] === 0) return false;
        if (amx === bmx && amy === bmy) return true;
        const dx = bmx - amx;
        const dy = bmy - amy;
        let dir = -1;
        if (dx === 0 && dy === -1) dir = 0;
        else if (dx === 1 && dy === 0) dir = 1;
        else if (dx === 0 && dy === 1) dir = 2;
        else if (dx === -1 && dy === 0) dir = 3;
        if (dir === -1) return false;
        return (treeAdj[amy * MW + amx] & (1 << dir)) !== 0;
      };

      const totalSubCells = comp.length * 4;
      const loop: Coordinates[] = [];
      let cx = startSubX;
      let cy = startSubY;
      // Pick initial heading along valid perimeter
      let ch = 1;
      for (let d = 0; d < 4; d++) {
        const nx = cx + DIRS4[d][0];
        const ny = cy + DIRS4[d][1];
        if (canStepSTC(cx, cy, nx, ny)) {
          ch = d;
          break;
        }
      }

      const subVisited = new Set<number>();
      for (let step = 0; step < totalSubCells + 4; step++) {
        const gIdx = cy * W + cx;
        if (!subVisited.has(gIdx)) {
          subVisited.add(gIdx);
          coveredMask[gIdx] = 1;
          loop.push({ x: cx, y: cy });
        }
        if (subVisited.size >= totalSubCells) break;

        // Right-hand rule around spanning tree wall: try right turn, straight, left turn, U-turn
        let moved = false;
        for (const delta of [1, 0, 3, 2]) {
          const nh = (ch + delta) & 3;
          const nx = cx + DIRS4[nh][0];
          const ny = cy + DIRS4[nh][1];
          if (canStepSTC(cx, cy, nx, ny)) {
            cx = nx;
            cy = ny;
            ch = nh;
            moved = true;
            break;
          }
        }
        if (!moved) break;
      }

      if (loop.length > 0) stcLoops.push(loop);
    }
  }

  // 4. Collect any remaining uncovered cells (not covered by full 2x2 mega-cells) into strips
  const remOwner = new Int8Array(TOTAL_CELLS).fill(-1);
  let hasRem = false;
  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (owner[i] === uavIndex && grid.getCellByIndex(i) === CellType.UNCOV_CROP && coveredMask[i] === 0) {
      remOwner[i] = uavIndex;
      hasRem = true;
    }
  }
  const remTour = hasRem
    ? buildBCDDecomposition(grid, remOwner, uavIndex, dockCenter, crossHorizontal)
    : [];

  // Chain STC loops + remainder tour from nearest to dockCenter
  const chunks: Coordinates[][] = [...stcLoops];
  if (remTour.length > 0) chunks.push(remTour);
  if (chunks.length === 0) return [];

  const usedChunk = new Uint8Array(chunks.length);
  const finalTour: Coordinates[] = [];
  let cur: Coordinates = { ...dockCenter };

  for (let step = 0; step < chunks.length; step++) {
    let bestC = -1;
    let bestRev = false;
    let bestD = Number.POSITIVE_INFINITY;
    for (let i = 0; i < chunks.length; i++) {
      if (usedChunk[i]) continue;
      const c = chunks[i];
      const ds = Math.abs(c[0].x - cur.x) + Math.abs(c[0].y - cur.y);
      const de = Math.abs(c[c.length - 1].x - cur.x) + Math.abs(c[c.length - 1].y - cur.y);
      if (ds < bestD) {
        bestD = ds;
        bestC = i;
        bestRev = false;
      }
      if (de < bestD) {
        bestD = de;
        bestC = i;
        bestRev = true;
      }
    }
    if (bestC === -1) break;
    usedChunk[bestC] = 1;
    const chosen = bestRev ? [...chunks[bestC]].reverse() : chunks[bestC];
    for (const p of chosen) finalTour.push(p);
    cur = finalTour[finalTour.length - 1];
  }

  return finalTour;
}

/**
 * Decomposes a UAV's DARP-balanced sector via Gabriely & Rimon MST-STC and
 * nearest-start crosswind corridor strips, selecting the lowest-cost collision-free tour.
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
  const strips = extractStrips(grid, owner, uavIndex, windConfig);
  if (strips.length === 0) return [];

  const used = new Uint8Array(strips.length);
  const stripWaypoints: Coordinates[] = [];

  // Outward-Inward Chaining: start far so heavy full tank works inward toward dock as it empties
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
  for (const c of firstOrdered) stripWaypoints.push(c);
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

    const has2StepTraversable = (a: Coordinates, b: Coordinates): boolean => {
      const d = Math.abs(a.x - b.x) + Math.abs(a.y - b.y);
      if (d <= 1) return true;
      if (d > 2) return false;
      if (a.x === b.x) return grid.isTraversable(a.x, (a.y + b.y) >> 1);
      if (a.y === b.y) return grid.isTraversable((a.x + b.x) >> 1, a.y);
      return grid.isTraversable(a.x, b.y) || grid.isTraversable(b.x, a.y);
    };

    for (let i = 0; i < strips.length; i++) {
      if (used[i]) continue;
      const s = strips[i];
      const dStart = Math.abs(s.start.x - curPos.x) + Math.abs(s.start.y - curPos.y);
      const dEnd = Math.abs(s.end.x - curPos.x) + Math.abs(s.end.y - curPos.y);
      const penStart = has2StepTraversable(curPos, s.start) ? dStart : dStart + 4;
      const penEnd = has2StepTraversable(curPos, s.end) ? dEnd : dEnd + 4;
      if (penStart < bestScore) {
        bestScore = penStart;
        bestIdx = i;
        bestReverse = false;
      }
      if (penEnd < bestScore) {
        bestScore = penEnd;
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
    for (const c of ordered) stripWaypoints.push(c);
    curPos = ordered[ordered.length - 1];
  }

  // Also generate Gabriely & Rimon MST-STC tour and pick lower true physics-proxy cost
  const mstTour = buildGabrielyRimonMSTTour(grid, owner, uavIndex, dockCenter, windConfig);
  if (mstTour.length === stripWaypoints.length && mstTour.length > 0) {
    const mstScore = estimateCompactTourScore(grid, mstTour, dockCenter, windConfig);
    const stripScore = estimateCompactTourScore(grid, stripWaypoints, dockCenter, windConfig);
    if (mstScore < stripScore) return mstTour;
  }

  return stripWaypoints;
}

/**
 * Unit VI Metaheuristic: Simulated Annealing + 2-Opt over Strip Sequence & Orientation.
 * Jointly optimizes coupled wind drift, elevation climb under payload weight,
 * transition turns, and VRA / hotspot urgency.
 */
export function buildSA2OptVRATour(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  energyConfig: EnergyConfig = DEFAULT_ENERGY_CONFIG,
  windConfig: WindConfig = DEFAULT_WIND_CONFIG
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;

  // Build candidate strip decompositions (vertical vs horizontal) and choose
  // the one with lower elevation-climb variance + wind cost, then optimize via 2-Opt SA.
  const collectStrips = (vertical: boolean): CropStrip[] => {
    const res: CropStrip[] = [];
    const pushStrip = (cells: Coordinates[]) => {
      let elevSum = 0;
      let demandSum = 0;
      let prioritySum = 0;
      for (const c of cells) {
        const idx = grid.getIndex(c.x, c.y);
        elevSum += grid.getElevationByIndex(idx);
        demandSum += Math.max(1, grid.getDemandByIndex(idx));
        prioritySum += grid.getPriorityByIndex(idx);
      }
      res.push({
        cells,
        start: cells[0],
        end: cells[cells.length - 1],
        avgElev: elevSum / cells.length,
        demandSum,
        prioritySum,
      });
    };

    if (vertical) {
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
            pushStrip(cells);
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
            pushStrip(cells);
          } else {
            x++;
          }
        }
      }
    }
    return res;
  };

  // Also build concentric elevation contour rings when terrain has slope!
  let maxElev = 0;
  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (owner[i] === uavIndex && grid.getCellByIndex(i) === CellType.UNCOV_CROP) {
      const e = grid.getElevationByIndex(i);
      if (e > maxElev) maxElev = e;
    }
  }

  const vertStrips = collectStrips(true);
  const horizStrips = collectStrips(false);
  if (vertStrips.length === 0) return [];

  // Score which strip decomposition minimizes intra-strip climb + wind + breaks
  const scoreAxis = (arr: CropStrip[]): number => {
    let climb = 0;
    for (const s of arr) {
      for (let i = 1; i < s.cells.length; i++) {
        const dz =
          grid.getElevation(s.cells[i].x, s.cells[i].y) -
          grid.getElevation(s.cells[i - 1].x, s.cells[i - 1].y);
        if (dz > 0) climb += dz * energyConfig.slopeClimbEnergy;
      }
    }
    return climb + arr.length * energyConfig.turnEnergy * 1.4;
  };

  const strips = scoreAxis(vertStrips) <= scoreAxis(horizStrips) ? vertStrips : horizStrips;
  if (strips.length === 1) return strips[0].cells;

  const vertPts = buildAdaptiveBoustrophedonTour(grid, owner, uavIndex, dockCenter, windConfig);
  if (vertPts.length === 0) return [];

  const N = strips.length;
  const order: number[] = [];
  const rev: boolean[] = [];
  const used = new Uint8Array(N);

  // Start at low-elevation dock-adjacent strip so heavy full tank stays at low altitude first,
  // or climb when tank lightens!
  let firstIdx = 0;
  let firstRev = false;
  let bestStart = Number.POSITIVE_INFINITY;
  for (let i = 0; i < N; i++) {
    const s = strips[i];
    const dS = Math.abs(s.start.x - dockCenter.x) + Math.abs(s.start.y - dockCenter.y);
    const dE = Math.abs(s.end.x - dockCenter.x) + Math.abs(s.end.y - dockCenter.y);
    const ePen = s.avgElev * energyConfig.slopeClimbEnergy * 2.0 - (s.demandSum > s.cells.length ? 2.5 : 0);
    if (dS + ePen < bestStart) {
      bestStart = dS + ePen;
      firstIdx = i;
      firstRev = false;
    }
    if (dE + ePen < bestStart) {
      bestStart = dE + ePen;
      firstIdx = i;
      firstRev = true;
    }
  }
  used[firstIdx] = 1;
  order.push(firstIdx);
  rev.push(firstRev);
  let curPt = firstRev ? strips[firstIdx].start : strips[firstIdx].end;

  for (let step = 1; step < N; step++) {
    let bestI = -1;
    let bestRev = false;
    let bestScore = Number.POSITIVE_INFINITY;
    const curE = grid.getElevation(curPt.x, curPt.y);
    for (let i = 0; i < N; i++) {
      if (used[i]) continue;
      const s = strips[i];
      const dS = Math.abs(s.start.x - curPt.x) + Math.abs(s.start.y - curPt.y);
      const dE = Math.abs(s.end.x - curPt.x) + Math.abs(s.end.y - curPt.y);
      const climbS = Math.max(0, grid.getElevation(s.start.x, s.start.y) - curE) * energyConfig.slopeClimbEnergy * 1.8;
      const climbE = Math.max(0, grid.getElevation(s.end.x, s.end.y) - curE) * energyConfig.slopeClimbEnergy * 1.8;
      if (dS + climbS < bestScore) {
        bestScore = dS + climbS;
        bestI = i;
        bestRev = false;
      }
      if (dE + climbE < bestScore) {
        bestScore = dE + climbE;
        bestI = i;
        bestRev = true;
      }
    }
    if (bestI === -1) break;
    used[bestI] = 1;
    order.push(bestI);
    rev.push(bestRev);
    curPt = bestRev ? strips[bestI].start : strips[bestI].end;
  }

  const evalPointSeq = (pts: Coordinates[]): number => {
    let cost = 0;
    let prev = dockCenter;
    let prevH = 1;
    let tank = energyConfig.tankCapacity;
    const maxT = Math.max(1, energyConfig.tankCapacity);
    for (const p of pts) {
      const dist = Math.abs(p.x - prev.x) + Math.abs(p.y - prev.y);
      const dx = Math.sign(p.x - prev.x);
      const dy = Math.sign(p.y - prev.y);
      const nh = dx === 1 ? 1 : dx === -1 ? 3 : dy === 1 ? 2 : 0;
      const turns = prev === dockCenter ? 0 : Math.abs(nh - prevH) === 3 ? 1 : Math.abs(nh - prevH);
      const dz = grid.getElevation(p.x, p.y) - grid.getElevation(prev.x, prev.y);
      const slope = dz > 0 ? dz * energyConfig.slopeClimbEnergy : -0.15 * energyConfig.slopeClimbEnergy * Math.abs(dz);
      const tankRatio = Math.max(0, tank / maxT);
      const flight = Math.max(
        0.35 * energyConfig.moveEnergy,
        energyConfig.moveEnergy * windMoveMultiplier(nh, windConfig) + slope
      );
      cost += dist * (flight * (1 + energyConfig.payloadWeightFactor * tankRatio)) + turns * energyConfig.turnEnergy;
      const idx = grid.getIndex(p.x, p.y);
      tank -= Math.max(0.5, grid.getDosageByIndex(idx));
      if (tank <= 0) tank = maxT;
      prev = p;
      prevH = nh;
    }
    return cost;
  };

  const evalTour = (ord: number[], rv: boolean[]): number => {
    const pts: Coordinates[] = [];
    for (let k = 0; k < ord.length; k++) {
      const cells = strips[ord[k]].cells;
      if (rv[k]) {
        for (let idx = cells.length - 1; idx >= 0; idx--) pts.push(cells[idx]);
      } else {
        for (let idx = 0; idx < cells.length; idx++) pts.push(cells[idx]);
      }
    }
    return evalPointSeq(pts);
  };

  // Simulated Annealing with local-window 2-opt (window <= 6 keeps spatial coherence)
  const rng = new SeededRNG(1337 + uavIndex * 97);
  let curCost = evalTour(order, rev);
  let bestOrder = [...order];
  let bestRev = [...rev];
  let bestCost = curCost;

  const iters = Math.min(350, N * 10);
  let temp = 5.0;
  const cooling = 0.985;

  for (let it = 0; it < iters; it++) {
    const candOrder = [...order];
    const candRev = [...rev];
    const i = rng.nextInt(0, N - 1);
    const span = rng.nextInt(0, Math.min(5, N - 1 - i));
    const j = i + span;
    if (i === j) {
      candRev[i] = !candRev[i];
    } else {
      let l = i, r = j;
      while (l < r) {
        const tmpO = candOrder[l];
        candOrder[l] = candOrder[r];
        candOrder[r] = tmpO;
        const tmpR = candRev[l];
        candRev[l] = !candRev[r];
        candRev[r] = !tmpR;
        l++;
        r--;
      }
      if (l === r) candRev[l] = !candRev[l];
    }

    const candCost = evalTour(candOrder, candRev);
    const delta = candCost - curCost;
    if (delta < 0 || rng.next() < Math.exp(-delta / Math.max(0.05, temp))) {
      for (let k = 0; k < N; k++) {
        order[k] = candOrder[k];
        rev[k] = candRev[k];
      }
      curCost = candCost;
      if (candCost < bestCost) {
        bestCost = candCost;
        bestOrder = [...candOrder];
        bestRev = [...candRev];
      }
    }
    temp *= cooling;
  }

  const saPts: Coordinates[] = [];
  for (let k = 0; k < bestOrder.length; k++) {
    const cells = strips[bestOrder[k]].cells;
    if (bestRev[k]) {
      for (let idx = cells.length - 1; idx >= 0; idx--) saPts.push(cells[idx]);
    } else {
      for (let idx = 0; idx < cells.length; idx++) saPts.push(cells[idx]);
    }
  }

  // Compare against adaptive boustrophedon & STC baseline and pick lowest true-physics cost!
  const stcPts = buildSTCSectorWaypoints(grid, owner, uavIndex, dockCenter, windConfig);
  const candidates = [saPts, vertPts, stcPts].filter((c) => c.length > 0);
  let winner = candidates[0];
  let winCost = evalPointSeq(winner);
  for (let c = 1; c < candidates.length; c++) {
    const sc = evalPointSeq(candidates[c]);
    if (sc < winCost) {
      winCost = sc;
      winner = candidates[c];
    }
  }
  return winner;
}
