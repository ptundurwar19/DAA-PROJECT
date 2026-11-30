/**
 * V3 Research types, anisotropic wind-drift energy model, and telemetry structures
 * for Energy-Aware Multi-UAV Coverage Path Planning (CS3212 DAA).
 * STRICT CONSTRAINT: ZERO React or DOM dependencies.
 */

import { Coordinates, DOCKING_HUBS, DockLayoutPreset } from './types';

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
  | 'DIJKSTRA_SWEEP'
  | 'ASTAR_BACKTRACK'
  | 'DP_HELD_KARP'
  | 'PROPOSED_FLOW_STC_V3';

export interface AlgorithmMetadata {
  id: PlannerAlgorithm;
  name: string;
  shortName: string;
  syllabusTag: string;
  description: string;
}

export const ALGORITHM_CATALOG: Record<PlannerAlgorithm, AlgorithmMetadata> = {
  GREEDY_BASELINE: {
    id: 'GREEDY_BASELINE',
    name: 'Greedy Nearest-Frontier + BFS Return',
    shortName: 'Greedy',
    syllabusTag: 'Unit I & IV (Baseline)',
    description:
      'Uncoordinated nearest-uncovered neighbor with unweighted BFS dock return. High turn, wind, and revisit overhead.',
  },
  DIJKSTRA_SWEEP: {
    id: 'DIJKSTRA_SWEEP',
    name: 'Boustrophedon Lawnmower + Dijkstra Bypass',
    shortName: 'Dijkstra Sweep',
    syllabusTag: 'Unit I & IV',
    description:
      'Fixed vertical lawnmower sweep over Voronoi sectors using unweighted shortest-path bypass without wind/turn alignment.',
  },
  ASTAR_BACKTRACK: {
    id: 'ASTAR_BACKTRACK',
    name: 'Wind/Turn-Penalized A* + DFS Backtrack',
    shortName: 'A* + Backtrack',
    syllabusTag: 'Unit I & IV (Search)',
    description:
      'State-space (x,y,heading) A* search with wind anisotropy and DFS dead-end backtracking.',
  },
  DP_HELD_KARP: {
    id: 'DP_HELD_KARP',
    name: 'Held-Karp Bitmask TSP DP + Knapsack Sortie',
    shortName: 'DP Held-Karp',
    syllabusTag: 'Unit III & VI (Exact DP)',
    description:
      'Exact O(K^2 * 2^K) bitmask TSP ordering over sector super-clusters with priority-aware start scoring.',
  },
  PROPOSED_FLOW_STC_V3: {
    id: 'PROPOSED_FLOW_STC_V3',
    name: 'Flow-Balanced Wind-STC v3 + Contention Guard',
    shortName: 'Proposed v3',
    syllabusTag: 'Units I-VI (Novel)',
    description:
      'Edmonds-Karp flow balancing, crosswind-aligned outward-inward strips, O(1) Reverse-Dijkstra oracle, dock contention routing, and fault recovery.',
  },
};

export interface WindConfig {
  /** Direction wind blows TOWARD (0=N, 1=E, 2=S, 3=W) */
  windDirection: Heading;
  /** 0.0 = calm, 0.30 = moderate wind drift asymmetry */
  windStrength: number;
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
  batteryCapacity: number;
  tankCapacity: number;
  rechargeTicks: number;
  dockPadCapacity: number;
}

export const DEFAULT_ENERGY_CONFIG: EnergyConfig = {
  moveEnergy: 1.0,
  turnEnergy: 1.5,
  sprayEnergy: 0.25,
  hoverEnergy: 0.8,
  batteryCapacity: 160,
  tankCapacity: 80,
  rechargeTicks: 3,
  dockPadCapacity: 1,
};

export type UAVStatus = 'COVERING' | 'RETURNING' | 'RECHARGING' | 'COMPLETED' | 'FAULTED';

export interface UAVSnapshot {
  id: number;
  dockId: 'TL' | 'TR' | 'BL' | 'BR';
  name: string;
  color: string;
  position: Coordinates;
  heading: Heading;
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
  totalEnergy: number;
  totalTurns90: number;
  hoverWaitTicks: number;
}

export interface MissionMetrics {
  algorithm: PlannerAlgorithm;
  label: string;
  totalCropCells: number;
  coveredCropCells: number;
  coveragePercent: number;
  totalEnergy: number;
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
