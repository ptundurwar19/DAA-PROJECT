/**
 * V5 Research types, multi-factor agricultural physics model (wind anisotropy,
 * terrain slope climb, payload mass coupling, variable-rate spray drift),
 * GCS commands, and telemetry structures for Multi-UAV Precision Agriculture (CS3212 DAA).
 * STRICT CONSTRAINT: ZERO React or DOM dependencies.
 */

import { Coordinates, DOCKING_HUBS, DockLayoutPreset, TopologyType } from './types';

export type AppTopTab = 'SINGLE' | 'FLEET' | 'BENCHMARK';
export type SimulationMode = 'FLEET' | 'RACE';
export type FleetSize = 1 | 2 | 3 | 4;

export interface SimulationRunRecord {
  id: number;
  mode: SimulationMode;
  fleetSize: FleetSize;
  dockPreset: DockLayoutPreset;
  topology: string;
  seed: number;
  windLabel: string;
  faultInjected: boolean;
  metrics: MissionMetrics;
}

export type Heading = 0 | 1 | 2 | 3; // 0: North, 1: East, 2: South, 3: West

export const HEADING_DELTAS: readonly [number, number][] = [
  [0, -1], // 0: North
  [1, 0],  // 1: East
  [0, 1],  // 2: South
  [-1, 0], // 3: West
];

export type PlannerAlgorithm =
  | 'GREEDY_BASELINE'
  | 'BOUSTROPHEDON_SWEEP'
  | 'ASTAR_BACKTRACK'
  | 'DP_HELD_KARP'
  | 'PROPOSED_FLOW_STC_V3'
  | 'SA_2OPT_VRA';

export interface AlgorithmMetadata {
  id: PlannerAlgorithm;
  name: string;
  shortName: string;
  syllabusTag: string;
  timeComplexity: string;
  bestForTopology: TopologyType;
  bestForLabel: string;
  description: string;
}

export const ALGORITHM_CATALOG: Record<PlannerAlgorithm, AlgorithmMetadata> = {
  GREEDY_BASELINE: {
    id: 'GREEDY_BASELINE',
    name: 'Greedy Nearest-Frontier + BFS Return',
    shortName: 'Greedy',
    syllabusTag: 'Unit I & IV (Baseline)',
    timeComplexity: 'O(V + E) per step',
    bestForTopology: 'OPEN_ACREAGE',
    bestForLabel: 'Baseline Reference',
    description:
      'Uncoordinated nearest-uncovered neighbor with unweighted BFS return. Fast local heuristic used as reference baseline.',
  },
  BOUSTROPHEDON_SWEEP: {
    id: 'BOUSTROPHEDON_SWEEP',
    name: 'Choset Boustrophedon Cellular Decomposition (BCD)',
    shortName: 'Choset BCD',
    syllabusTag: 'Unit II (Divide & Conquer)',
    timeComplexity: 'O(V log V)',
    bestForTopology: 'OPEN_ACREAGE',
    bestForLabel: 'Open Flat Acreage',
    description:
      'Choset (2000) sweep-line critical-point decomposition splits non-convex obstacle regions into monotone convex sub-cells and chains crosswind back-and-forth passes.',
  },
  ASTAR_BACKTRACK: {
    id: 'ASTAR_BACKTRACK',
    name: 'Wall-Follow DFS + Wind/Slope State-Space A*',
    shortName: 'A* Corridor',
    syllabusTag: 'Unit I & II (Search)',
    timeComplexity: 'O(4V log 4V)',
    bestForTopology: 'TERRACED_MAZE',
    bestForLabel: 'Terraced Obstacle Maze',
    description:
      'Degree-aware wall-hugging DFS exploration paired with (x,y,heading) wind/slope A* frontier jumps to conquer non-convex mazes and alcoves.',
  },
  DP_HELD_KARP: {
    id: 'DP_HELD_KARP',
    name: '0/1 Knapsack Sortie + Held-Karp Bitmask TSP DP',
    shortName: 'DP Knapsack+TSP',
    syllabusTag: 'Unit III (Exact DP)',
    timeComplexity: 'O(K²·2^K + K·W)',
    bestForTopology: 'PATCHY_HOTSPOTS',
    bestForLabel: 'Patchy Spot-Spray Hotspots',
    description:
      'Decomposes crop islands into patches, packs priority hotspots per tank sortie via 0/1 Knapsack DP, and sequences patches via exact Held-Karp TSP DP.',
  },
  PROPOSED_FLOW_STC_V3: {
    id: 'PROPOSED_FLOW_STC_V3',
    name: 'DARP + MST-STC + Edmonds-Karp Flow & Dock Scheduler',
    shortName: 'DARP+STC v3',
    syllabusTag: 'Units IV–V (MST + Flow)',
    timeComplexity: 'O(V·E² + V log V)',
    bestForTopology: 'STRUCTURED_ORCHARD',
    bestForLabel: 'Structured Tree Orchard',
    description:
      'Kapoutsis DARP connected workload balancing, Gabriely-Rimon MST Spanning Tree Coverage, Edmonds-Karp Min-Cut bottlenecks, and Unit IV conflict-free dock pad scheduling.',
  },
  SA_2OPT_VRA: {
    id: 'SA_2OPT_VRA',
    name: 'Simulated Annealing 2-Opt Multi-Factor VRA Solver',
    shortName: 'SA 2-Opt VRA',
    syllabusTag: 'Unit VI (Metaheuristic)',
    timeComplexity: 'O(I · S + V log V)',
    bestForTopology: 'SLOPED_VRA_TERRAIN',
    bestForLabel: 'Sloped Terrain & VRA Canopy',
    description:
      'Optimizes contour strip ordering & direction via 2-Opt Simulated Annealing over coupled elevation climb, payload weight, wind drift, and VRA spray priority.',
  },
};

export const ALL_ALGORITHMS: PlannerAlgorithm[] = [
  'GREEDY_BASELINE',
  'BOUSTROPHEDON_SWEEP',
  'ASTAR_BACKTRACK',
  'DP_HELD_KARP',
  'PROPOSED_FLOW_STC_V3',
  'SA_2OPT_VRA',
];

export interface WindConfig {
  /** Direction wind blows TOWARD (0=N, 1=E, 2=S, 3=W) */
  windDirection: Heading;
  /** 0.0 = calm, 0.30 = moderate wind drift asymmetry */
  windStrength: number;
  /** Optional dynamic wind shift at tick 80 */
  shiftAtTick?: number;
  shiftedDirection?: Heading;
  shiftedStrength?: number;
}

export const DEFAULT_WIND_CONFIG: WindConfig = {
  windDirection: 1, // East
  windStrength: 0.3,
};

export function windMoveMultiplier(moveHeading: Heading, wind: WindConfig): number {
  if (wind.windStrength <= 0) return 1.0;
  let diff = Math.abs(moveHeading - wind.windDirection);
  if (diff === 3) diff = 1;
  if (diff === 0) return Math.max(0.5, 1.0 - 0.65 * wind.windStrength); // Tailwind
  if (diff === 2) return 1.0 + 1.25 * wind.windStrength; // Headwind
  return 1.0 + 0.1 * wind.windStrength; // Crosswind
}

export interface EnergyConfig {
  moveEnergy: number;
  turnEnergy: number;
  sprayEnergy: number;
  hoverEnergy: number;
  slopeClimbEnergy: number;
  payloadWeightFactor: number;
  batteryCapacity: number;
  tankCapacity: number;
  rechargeTicks: number;
  dockPadCapacity: number;
  cellSizeMeters: number;
}

export const DEFAULT_ENERGY_CONFIG: EnergyConfig = {
  moveEnergy: 1.0,
  turnEnergy: 1.5,
  sprayEnergy: 0.25,
  hoverEnergy: 0.8,
  slopeClimbEnergy: 0.9,
  payloadWeightFactor: 0.28,
  batteryCapacity: 170,
  tankCapacity: 80,
  rechargeTicks: 3,
  dockPadCapacity: 1,
  cellSizeMeters: 5,
};

export function computeStepEnergyBreakdown(
  fromElev: number,
  toElev: number,
  turns: number,
  moveHeading: Heading,
  tankRatio: number,
  sprayDemand: number,
  energyConfig: EnergyConfig,
  wind: WindConfig
): {
  total: number;
  baseMove: number;
  windDelta: number;
  turnCost: number;
  slopeCost: number;
  payloadCost: number;
  sprayCost: number;
} {
  const baseMove = energyConfig.moveEnergy;
  const windMult = windMoveMultiplier(moveHeading, wind);
  const windDelta = baseMove * (windMult - 1.0);
  const dz = toElev - fromElev;
  const rawSlope =
    dz > 0
      ? energyConfig.slopeClimbEnergy * dz
      : dz < 0
      ? -0.15 * energyConfig.slopeClimbEnergy * Math.abs(dz)
      : 0;
  const baseFlight = Math.max(0.35 * baseMove, baseMove * windMult + rawSlope);
  const payloadCost = baseFlight * energyConfig.payloadWeightFactor * Math.max(0, Math.min(1, tankRatio));
  const turnCost = turns * energyConfig.turnEnergy;
  const sprayCost = sprayDemand > 0 ? energyConfig.sprayEnergy * sprayDemand : 0;
  const total = baseFlight + payloadCost + turnCost + sprayCost;

  return {
    total,
    baseMove,
    windDelta,
    turnCost,
    slopeCost: rawSlope,
    payloadCost,
    sprayCost,
  };
}

export type UAVStatus = 'COVERING' | 'RETURNING' | 'RECHARGING' | 'HOLDING' | 'COMPLETED' | 'FAULTED';

export type UavCommandType = 'RTL' | 'HOLD' | 'RESUME' | 'HOTSPOT_RUSH' | 'FAULT';

export interface UavCommand {
  tick: number;
  uavId: number;
  type: UavCommandType;
}

export interface EnergyBreakdown {
  move: number;
  wind: number;
  turn: number;
  slope: number;
  payload: number;
  spray: number;
  hover: number;
}

export interface UAVSnapshot {
  id: number;
  dockId: 'TL' | 'TR' | 'BL' | 'BR';
  name: string;
  color: string;
  position: Coordinates;
  heading: Heading;
  elevation: number;
  battery: number;
  maxBattery: number;
  tank: number;
  maxTank: number;
  status: UAVStatus;
  stepsTaken: number;
  turns90: number;
  cellsSprayed: number;
  energyConsumed: number;
  sorties: number;
  hoverWaitTicks: number;
  plannedPath: Coordinates[];
}

export interface SimulationFrame {
  tick: number;
  uavs: UAVSnapshot[];
  newlyTreatedIndices: number[];
  activeTrailIndices: number[];
  coveredCropCells: number;
  totalCropCells: number;
  hotspotsCovered: number;
  hotspotsTotal: number;
  sprayDispensedUnits: number;
  driftLossUnits: number;
  totalEnergy: number;
  totalTurns90: number;
  hoverWaitTicks: number;
  energyBreakdown: EnergyBreakdown;
  activeWind: { windDirection: Heading; windStrength: number };
}

export interface MissionMetrics {
  algorithm: PlannerAlgorithm;
  label: string;
  totalCropCells: number;
  coveredCropCells: number;
  coveragePercent: number;
  hotspotsTotal: number;
  hotspotsCovered: number;
  totalEnergy: number;
  energyBreakdown: EnergyBreakdown;
  sprayDispensedUnits: number;
  driftLossUnits: number;
  sprayEfficiencyPercent: number;
  totalSteps: number;
  totalTurns90: number;
  revisitedSteps: number;
  revisitPercent: number;
  hoverWaitTicks: number;
  avgHotspotLatency: number;
  sortiesCount: number;
  makespanTicks: number;
  conflictsResolved: number;
  computeTimeMs: number;
  isComplete: boolean;
}

export interface MissionResult {
  metrics: MissionMetrics;
  frames: SimulationFrame[];
  fullTrails: Coordinates[][];
  sectorOwner: Int8Array;
  bottleneckIndices: number[];
}

export interface BenchmarkComparisonRow {
  algorithm: PlannerAlgorithm;
  metrics: MissionMetrics;
  energySavingsVsBaselinePercent: number;
  turnReductionVsBaselinePercent: number;
}

export const UAV_COLORS: Record<'TL' | 'TR' | 'BL' | 'BR', string> = {
  TL: '#06b6d4', // Cyan (Alpha)
  TR: '#10b981', // Emerald (Bravo)
  BL: '#a855f7', // Violet (Charlie)
  BR: '#f59e0b', // Amber (Delta)
};

export const INITIAL_UAV_HEADINGS: Record<'TL' | 'TR' | 'BL' | 'BR', Heading> = {
  TL: 1,
  TR: 2,
  BL: 0,
  BR: 3,
};

export function getDockCenterById(id: 'TL' | 'TR' | 'BL' | 'BR'): Coordinates {
  const hub = DOCKING_HUBS.find((h) => h.id === id);
  return hub ? { ...hub.centerCoordinates } : { x: 1, y: 1 };
}

export function countTurns90(from: Heading, to: Heading): number {
  const diff = Math.abs(from - to);
  return diff === 3 ? 1 : diff;
}
