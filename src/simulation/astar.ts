/**
 * Wind/Slope/Turn-Penalized A* Pathfinding & Multi-Source Reverse Dijkstra Dock Energy Oracle.
 * DAA Syllabus Unit I & III: Graph Search & Precomputed Shortest-Cost Field.
 * State space: (cellIndex, heading) => 1600 * 4 = 6400 states.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { Coordinates, TOTAL_CELLS } from './types';
import {
  DEFAULT_WIND_CONFIG,
  EnergyConfig,
  HEADING_DELTAS,
  Heading,
  WindConfig,
  countTurns90,
  windMoveMultiplier,
} from './plannerTypes';

export interface PathResult {
  path: Coordinates[];
  headings: Heading[];
  energyCost: number;
  steps: number;
  turns90: number;
}

export interface DockPathResult extends PathResult {
  dockId: 'TL' | 'TR' | 'BL' | 'BR';
  dockIndex: number;
}

class StateMinHeap {
  private states: Int32Array;
  private priorities: Float64Array;
  private size = 0;

  constructor(capacity: number) {
    this.states = new Int32Array(capacity);
    this.priorities = new Float64Array(capacity);
  }

  public isEmpty(): boolean {
    return this.size === 0;
  }

  public push(state: number, priority: number): void {
    if (this.size >= this.states.length) {
      const nextCap = this.states.length * 2;
      const nextStates = new Int32Array(nextCap);
      const nextPrio = new Float64Array(nextCap);
      nextStates.set(this.states);
      nextPrio.set(this.priorities);
      this.states = nextStates;
      this.priorities = nextPrio;
    }

    let idx = this.size++;
    this.states[idx] = state;
    this.priorities[idx] = priority;

    while (idx > 0) {
      const parent = (idx - 1) >> 1;
      if (this.priorities[parent] <= this.priorities[idx]) break;
      this.swap(idx, parent);
      idx = parent;
    }
  }

  public pop(): { state: number; priority: number } {
    const state = this.states[0];
    const priority = this.priorities[0];
    this.size--;
    if (this.size > 0) {
      this.states[0] = this.states[this.size];
      this.priorities[0] = this.priorities[this.size];
      this.sinkDown(0);
    }
    return { state, priority };
  }

  private sinkDown(idx: number): void {
    while (true) {
      const left = (idx << 1) + 1;
      const right = left + 1;
      let smallest = idx;

      if (left < this.size && this.priorities[left] < this.priorities[smallest]) {
        smallest = left;
      }
      if (right < this.size && this.priorities[right] < this.priorities[smallest]) {
        smallest = right;
      }
      if (smallest === idx) break;
      this.swap(idx, smallest);
      idx = smallest;
    }
  }

  private swap(a: number, b: number): void {
    const ts = this.states[a];
    this.states[a] = this.states[b];
    this.states[b] = ts;

    const tp = this.priorities[a];
    this.priorities[a] = this.priorities[b];
    this.priorities[b] = tp;
  }
}

function edgeFlightCost(
  fromElev: number,
  toElev: number,
  fromHeading: Heading,
  toHeading: Heading,
  energyConfig: EnergyConfig,
  windConfig: WindConfig,
  tankRatio: number
): number {
  const turns = countTurns90(fromHeading, toHeading);
  const moveMult = windMoveMultiplier(toHeading, windConfig);
  const dz = toElev - fromElev;
  const slope =
    dz > 0
      ? energyConfig.slopeClimbEnergy * dz
      : dz < 0
      ? -0.15 * energyConfig.slopeClimbEnergy * Math.abs(dz)
      : 0;
  const baseFlight = Math.max(0.35 * energyConfig.moveEnergy, energyConfig.moveEnergy * moveMult + slope);
  const payload = baseFlight * energyConfig.payloadWeightFactor * tankRatio;
  return baseFlight + payload + turns * energyConfig.turnEnergy;
}

/**
 * Precomputed multi-source Reverse Dijkstra oracle over (cell, heading) states
 * incorporating wind anisotropy, terrain slope climb, and 90-degree turn penalties.
 */
export class DockEnergyOracle {
  private readonly minEnergy: Float64Array;
  private readonly nearestDock: Int8Array;
  private readonly width: number;
  private readonly payloadWeightFactor: number;

  constructor(
    grid: FieldGrid,
    energyConfig: EnergyConfig,
    windConfig: WindConfig = DEFAULT_WIND_CONFIG
  ) {
    this.width = grid.width;
    this.payloadWeightFactor = energyConfig.payloadWeightFactor;
    const numStates = grid.totalCells * 4;
    this.minEnergy = new Float64Array(numStates);
    this.minEnergy.fill(Number.POSITIVE_INFINITY);
    this.nearestDock = new Int8Array(numStates);
    this.nearestDock.fill(-1);

    const heap = new StateMinHeap(numStates);

    const hubs = grid.getDockHubs();
    for (let d = 0; d < hubs.length; d++) {
      const cx = hubs[d].centerCoordinates.x;
      const cy = hubs[d].centerCoordinates.y;
      if (!grid.isTraversable(cx, cy)) continue;
      const cIdx = grid.getIndex(cx, cy);
      for (let h = 0; h < 4; h++) {
        const s = cIdx * 4 + h;
        this.minEnergy[s] = 0;
        this.nearestDock[s] = d;
        heap.push(s, 0);
      }
    }

    while (!heap.isEmpty()) {
      const { state, priority } = heap.pop();
      if (priority > this.minEnergy[state]) continue;

      const cIdx = state >> 2;
      const nh = (state & 3) as Heading;
      const cx = cIdx % this.width;
      const cy = Math.floor(cIdx / this.width);

      const [dx, dy] = HEADING_DELTAS[nh];
      const px = cx - dx;
      const py = cy - dy;
      if (!grid.isTraversable(px, py)) continue;

      const pIdx = py * this.width + px;
      const fromElev = grid.getFlightElevationByIndex(pIdx);
      const toElev = grid.getFlightElevationByIndex(cIdx);
      for (let ph = 0; ph < 4; ph++) {
        const stepCost = edgeFlightCost(
          fromElev,
          toElev,
          ph as Heading,
          nh,
          energyConfig,
          windConfig,
          0 // Bare cost; caller scales by (1 + payloadWeightFactor * tankRatio)
        );
        const nextCost = priority + stepCost;
        const pState = pIdx * 4 + ph;
        if (nextCost < this.minEnergy[pState]) {
          this.minEnergy[pState] = nextCost;
          this.nearestDock[pState] = this.nearestDock[state];
          heap.push(pState, nextCost);
        }
      }
    }
  }

  public getMinReturnEnergy(x: number, y: number, heading: Heading, tankRatio = 0): number {
    const state = (y * this.width + x) * 4 + heading;
    const bare = this.minEnergy[state];
    if (!Number.isFinite(bare)) return bare;
    // Upper bound accounting for payload mass on return flight
    return bare * (1 + this.payloadWeightFactor * Math.max(0, Math.min(1, tankRatio)));
  }

  public getNearestDockIndex(x: number, y: number, heading: Heading): number {
    const state = (y * this.width + x) * 4 + heading;
    return this.nearestDock[state];
  }
}

/**
 * Wind, Slope & Turn-Penalized A* Search from (start, startHeading) to a target coordinate.
 */
export function findWindTurnPathAStar(
  grid: FieldGrid,
  start: Coordinates,
  startHeading: Heading,
  goal: Coordinates,
  energyConfig: EnergyConfig,
  windConfig: WindConfig = DEFAULT_WIND_CONFIG,
  tankRatio = 0.5
): PathResult | null {
  if (!grid.isTraversable(start.x, start.y) || !grid.isTraversable(goal.x, goal.y)) {
    return null;
  }

  if (start.x === goal.x && start.y === goal.y) {
    return {
      path: [{ ...start }],
      headings: [startHeading],
      energyCost: 0,
      steps: 0,
      turns90: 0,
    };
  }

  const numStates = TOTAL_CELLS * 4;
  const gScore = new Float64Array(numStates);
  gScore.fill(Number.POSITIVE_INFINITY);
  const parent = new Int32Array(numStates);
  parent.fill(-1);

  const startIdx = grid.getIndex(start.x, start.y);
  const goalIdx = grid.getIndex(goal.x, goal.y);
  const startState = startIdx * 4 + startHeading;

  const minStepFloor = 0.35 * energyConfig.moveEnergy;
  const minWindMult = Math.max(minStepFloor, energyConfig.moveEnergy * Math.max(0.5, 1.0 - 0.65 * windConfig.windStrength));
  const heuristic = (x: number, y: number): number => {
    const dx = Math.abs(x - goal.x);
    const dy = Math.abs(y - goal.y);
    const manhattan = (dx + dy) * Math.min(minStepFloor, minWindMult * 0.7);
    const minTurn = dx > 0 && dy > 0 ? energyConfig.turnEnergy : 0;
    return manhattan + minTurn;
  };

  const heap = new StateMinHeap(1024);
  gScore[startState] = 0;
  heap.push(startState, heuristic(start.x, start.y));

  let goalState = -1;

  while (!heap.isEmpty()) {
    const { state, priority } = heap.pop();
    const cIdx = state >> 2;

    if (cIdx === goalIdx) {
      goalState = state;
      break;
    }

    const currG = gScore[state];
    const ch = (state & 3) as Heading;
    const cx = cIdx % grid.width;
    const cy = Math.floor(cIdx / grid.width);
    if (priority - heuristic(cx, cy) > currG + 1e-9) continue;
    const fromElev = grid.getFlightElevationByIndex(cIdx);

    for (let nh = 0; nh < 4; nh++) {
      const [dx, dy] = HEADING_DELTAS[nh];
      const nx = cx + dx;
      const ny = cy + dy;
      if (!grid.isTraversable(nx, ny)) continue;

      const nIdx = ny * grid.width + nx;
      const toElev = grid.getFlightElevationByIndex(nIdx);
      const stepCost = edgeFlightCost(
        fromElev,
        toElev,
        ch,
        nh as Heading,
        energyConfig,
        windConfig,
        tankRatio
      );
      const tentativeG = currG + stepCost;
      const nState = nIdx * 4 + nh;

      if (tentativeG < gScore[nState]) {
        gScore[nState] = tentativeG;
        parent[nState] = state;
        heap.push(nState, tentativeG + heuristic(nx, ny));
      }
    }
  }

  if (goalState === -1) return null;

  return reconstructPath(grid, startState, goalState, parent, gScore[goalState]);
}

export const findTurnAwarePathAStar = findWindTurnPathAStar;

/**
 * Finds the minimum-cost dock path accounting for wind, slope, turns, payload, and dock queue load.
 */
export function findBestDockPathAStar(
  grid: FieldGrid,
  start: Coordinates,
  startHeading: Heading,
  energyConfig: EnergyConfig,
  windConfig: WindConfig,
  dockQueuePenalty?: readonly number[],
  tankRatio = 0.25
): DockPathResult | null {
  let best: DockPathResult | null = null;
  let bestScore = Number.POSITIVE_INFINITY;

  const hubs = grid.getDockHubs();
  for (let d = 0; d < hubs.length; d++) {
    const hub = hubs[d];
    const res = findWindTurnPathAStar(
      grid,
      start,
      startHeading,
      hub.centerCoordinates,
      energyConfig,
      windConfig,
      tankRatio
    );
    if (res) {
      const score = res.energyCost + (dockQueuePenalty ? dockQueuePenalty[d] : 0);
      if (score < bestScore) {
        bestScore = score;
        best = {
          ...res,
          dockId: hub.id,
          dockIndex: d,
        };
      }
    }
  }

  return best;
}

function reconstructPath(
  grid: FieldGrid,
  startState: number,
  goalState: number,
  parent: Int32Array,
  energyCost: number
): PathResult {
  const path: Coordinates[] = [];
  const headings: Heading[] = [];

  let curr = goalState;
  while (curr !== -1) {
    const cIdx = curr >> 2;
    const h = (curr & 3) as Heading;
    path.push(grid.getCoordinates(cIdx));
    headings.push(h);
    if (curr === startState) break;
    curr = parent[curr];
  }

  path.reverse();
  headings.reverse();

  let turns90 = 0;
  for (let i = 1; i < headings.length; i++) {
    turns90 += countTurns90(headings[i - 1], headings[i]);
  }

  return {
    path,
    headings,
    energyCost,
    steps: Math.max(0, path.length - 1),
    turns90,
  };
}
