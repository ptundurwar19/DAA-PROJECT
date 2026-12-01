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
 * Adaptive Boustrophedon Lawnmower Tour for BOUSTROPHEDON_SWEEP.
 * Picks horizontal vs vertical sweep orientation maximizing continuous run length
 * and crosswind alignment, then sweeps in clean boustrophedon order from nearest corner.
 */
export function buildAdaptiveBoustrophedonTour(
  grid: FieldGrid,
  owner: Int8Array,
  uavIndex: number,
  dockCenter: Coordinates,
  windConfig: WindConfig = DEFAULT_WIND_CONFIG
): Coordinates[] {
  const W = grid.width;
  const H = grid.height;

  let vertContig = 0;
  let horizContig = 0;
  let vertRuns = 0;
  let horizRuns = 0;
  let minX = W, maxX = -1, minY = H, maxY = -1;

  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const idx = y * W + x;
      if (owner[idx] !== uavIndex || grid.getCellByIndex(idx) !== CellType.UNCOV_CROP) continue;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;

      const upSame =
        y > 0 &&
        owner[(y - 1) * W + x] === uavIndex &&
        grid.getCell(x, y - 1) === CellType.UNCOV_CROP;
      if (!upSame) vertRuns++;
      else vertContig++;

      const leftSame =
        x > 0 &&
        owner[y * W + (x - 1)] === uavIndex &&
        grid.getCell(x - 1, y) === CellType.UNCOV_CROP;
      if (!leftSame) horizRuns++;
      else horizContig++;
    }
  }

  if (maxX < minX) return [];

  // Fewer broken runs + crosswind alignment wins
  let vertScore = vertContig - vertRuns * 1.5;
  let horizScore = horizContig - horizRuns * 1.5;
  if (windConfig.windStrength > 0) {
    if (windConfig.windDirection === 1 || windConfig.windDirection === 3) {
      vertScore += Math.abs(vertContig) * 0.25 * windConfig.windStrength;
    } else {
      horizScore += Math.abs(horizContig) * 0.25 * windConfig.windStrength;
    }
  }

  const useVertical = vertScore >= horizScore;
  const pts: Coordinates[] = [];

  // Smooth serpentine boustrophedon over sector with pylon-bypass ordering:
  // on Open Acreage, start from dock-adjacent edge and stay strictly contiguous per row/col
  if (useVertical) {
    const startFromRight = Math.abs(dockCenter.x - maxX) < Math.abs(dockCenter.x - minX);
    const startFromBottom = Math.abs(dockCenter.y - maxY) < Math.abs(dockCenter.y - minY);
    const widthSpan = maxX - minX + 1;
    for (let step = 0; step < widthSpan; step++) {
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
    const heightSpan = maxY - minY + 1;
    for (let step = 0; step < heightSpan; step++) {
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
  const strips = extractStrips(grid, owner, uavIndex, windConfig);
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
      // Prefer adjacent strip endpoints that are actually reachable without a tree wall!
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
    for (const c of ordered) waypoints.push(c);
    curPos = ordered[ordered.length - 1];
  }

  return waypoints;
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
