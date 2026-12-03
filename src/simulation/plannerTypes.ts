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
    name: 'Greedy Nearest-Neighbor + BFS Return',
    shortName: 'Greedy + BFS',
    syllabusTag: 'Units I & IV (Baseline)',
    timeComplexity: 'O(V + E) per step',
    bestForTopology: 'OPEN_ACREAGE',
    bestForLabel: 'Baseline Reference',
    description:
      'Uncoordinated nearest-uncovered crop cell with unweighted BFS dock return. Simple local greedy baseline.',
  },
  BOUSTROPHEDON_SWEEP: {
    id: 'BOUSTROPHEDON_SWEEP',
    name: 'Divide & Conquer Spatial Bisection + Dijkstra',
    shortName: 'D&C + Dijkstra',
    syllabusTag: 'Units II & IV (D&C + Shortest Path)',
    timeComplexity: 'O(V log V)',
    bestForTopology: 'OPEN_ACREAGE',
    bestForLabel: 'Row-Crop Commercial Farm',
    description:
      'Recursively bisects the farm into clean row-crop blocks (Divide & Conquer), sweeps rows minimizing upwind turns, and jumps obstacles via Dijkstra.',
  },
  ASTAR_BACKTRACK: {
    id: 'ASTAR_BACKTRACK',
    name: 'Backtracking DFS + Wind/Slope A* Search',
    shortName: 'Backtrack + A*',
    syllabusTag: 'Units I & IV (Backtracking + A*)',
    timeComplexity: 'O(4V log 4V)',
    bestForTopology: 'TERRACED_MAZE',
    bestForLabel: 'Terraced Hillside Maze',
    description:
      'Degree-aware Backtracking DFS clears deep dead-end terraces while (x,y,heading) Wind/Slope A* escapes alcoves and routes returns.',
  },
  DP_HELD_KARP: {
    id: 'DP_HELD_KARP',
    name: '0/1 Knapsack Sortie + Held-Karp TSP DP',
    shortName: 'Knapsack + TSP DP',
    syllabusTag: 'Unit III (Dynamic Programming)',
    timeComplexity: 'O(K²·2^K + K·W)',
    bestForTopology: 'PATCHY_HOTSPOTS',
    bestForLabel: 'Spot-Spray Pest Patches',
    description:
      'Packs priority crop clusters per tank sortie via 0/1 Knapsack DP and finds the exact minimum-energy cluster order via Held-Karp Bitmask TSP DP.',
  },
  PROPOSED_FLOW_STC_V3: {
    id: 'PROPOSED_FLOW_STC_V3',
    name: "Max-Flow + Prim's MST + Conflict-Free Dock Scheduler",
    shortName: 'Flow+MST+Sched',
    syllabusTag: 'Units IV & V (Proposed Hybrid)',
    timeComplexity: 'O(V·E² + V log V)',
    bestForTopology: 'STRUCTURED_ORCHARD',
    bestForLabel: 'Orchard & 1-Dock Contention',
    description:
      "Proposed: Edmonds-Karp Max-Flow/Min-Cut workload balancing, Prim's MST row tour, O(1) Payload Reverse-Dijkstra oracle, and Conflict-Free Dock Scheduling.",
  },
  SA_2OPT_VRA: {
    id: 'SA_2OPT_VRA',
    name: "TSP Approximation (Prim's MST + Matching + 2-Opt)",
    shortName: 'TSP Approx 2-Opt',
    syllabusTag: 'Units IV–VI (TSP Approx)',
    timeComplexity: 'O(V² + I·S)',
    bestForTopology: 'SLOPED_VRA_TERRAIN',
    bestForLabel: 'Sloped Contour Row-Crops',
    description:
      "Christofides-style TSP Approximation (Prim's MST + odd-endpoint matching + Eulerian shortcut) refined by 2-Opt over uphill climb and liquid payload mass.",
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

export type WeatherPreset =
  | 'CLEAR_CALM'
  | 'MODERATE_BREEZE'
  | 'GUSTY_CROSSWIND'
  | 'HUMID_MIST'
  | 'HOT_ARID'
  | 'RAIN_SQUALL';

export interface WeatherPresetMeta {
  id: WeatherPreset;
  label: string;
  shortLabel: string;
  tempCelsius: number;
  humidityPercent: number;
  windStrength: number;
  batteryDrainMult: number;
  driftMult: number;
  hoverMult: number;
  advisory: string;
}

export const WEATHER_PRESETS: Record<WeatherPreset, WeatherPresetMeta> = {
  CLEAR_CALM: {
    id: 'CLEAR_CALM',
    label: 'Clear & Calm (22°C)',
    shortLabel: 'Clear',
    tempCelsius: 22,
    humidityPercent: 52,
    windStrength: 0,
    batteryDrainMult: 1.0,
    driftMult: 1.0,
    hoverMult: 1.0,
    advisory: 'Optimal zero-drift spray window',
  },
  MODERATE_BREEZE: {
    id: 'MODERATE_BREEZE',
    label: 'Dry Breeze (26°C)',
    shortLabel: 'Breeze',
    tempCelsius: 26,
    humidityPercent: 48,
    windStrength: 0.3,
    batteryDrainMult: 1.0,
    driftMult: 1.0,
    hoverMult: 1.0,
    advisory: 'Standard crosswind spray operations',
  },
  HUMID_MIST: {
    id: 'HUMID_MIST',
    label: 'Humid Dew / Mist (18°C)',
    shortLabel: 'Humid Mist',
    tempCelsius: 18,
    humidityPercent: 84,
    windStrength: 0.15,
    batteryDrainMult: 1.08,
    driftMult: 0.65,
    hoverMult: 1.05,
    advisory: 'Low droplet drift; +8% humid air drag',
  },
  HOT_ARID: {
    id: 'HOT_ARID',
    label: 'Hot Thermal (38°C)',
    shortLabel: 'Hot 38°C',
    tempCelsius: 38,
    humidityPercent: 22,
    windStrength: 0.25,
    batteryDrainMult: 1.18,
    driftMult: 1.45,
    hoverMult: 1.15,
    advisory: 'Thermal air density drop (+18% drain) & high evaporation',
  },
  GUSTY_CROSSWIND: {
    id: 'GUSTY_CROSSWIND',
    label: 'Gusty Wind (29°C)',
    shortLabel: 'Gusty',
    tempCelsius: 29,
    humidityPercent: 40,
    windStrength: 0.45,
    batteryDrainMult: 1.06,
    driftMult: 1.35,
    hoverMult: 1.22,
    advisory: 'High crosswind shear & drift; fly crosswind passes',
  },
  RAIN_SQUALL: {
    id: 'RAIN_SQUALL',
    label: 'Monsoon Gusts (24°C)',
    shortLabel: 'Storm',
    tempCelsius: 24,
    humidityPercent: 92,
    windStrength: 0.48,
    batteryDrainMult: 1.2,
    driftMult: 1.55,
    hoverMult: 1.3,
    advisory: 'Marginal spray weather: heavy turbulence & wash-off risk',
  },
};

export interface WindConfig {
  /** Direction wind blows TOWARD (0=N, 1=E, 2=S, 3=W) */
  windDirection: Heading;
  /** 0.0 = calm, 0.30 = moderate wind drift asymmetry */
  windStrength: number;
  /** Current weather condition preset & aerodynamic/thermal factors */
  weatherPreset?: WeatherPreset;
  tempCelsius?: number;
  humidityPercent?: number;
  batteryDrainMult?: number;
  driftMult?: number;
  hoverMult?: number;
  /** Optional dynamic wind shift at tick 80 */
  shiftAtTick?: number;
  shiftedDirection?: Heading;
  shiftedStrength?: number;
  /** Optional safety abort RTL when storm wind >= 0.45 */
  abortOnStorm?: boolean;
}

export const DEFAULT_WIND_CONFIG: WindConfig = {
  windDirection: 1, // East
  windStrength: 0.3,
  weatherPreset: 'MODERATE_BREEZE',
  tempCelsius: 26,
  humidityPercent: 48,
  batteryDrainMult: 1.0,
  driftMult: 1.0,
  hoverMult: 1.0,
};

export function windMoveMultiplier(moveHeading: Heading, wind: WindConfig): number {
  const weatherDrag = wind.batteryDrainMult ?? 1.0;
  if (wind.windStrength <= 0) return weatherDrag;
  let diff = Math.abs(moveHeading - wind.windDirection);
  if (diff === 3) diff = 1;
  if (diff === 0) return Math.max(0.5, 1.0 - 0.65 * wind.windStrength) * weatherDrag; // Tailwind
  if (diff === 2) return (1.0 + 1.25 * wind.windStrength) * weatherDrag; // Headwind
  return (1.0 + 0.1 * wind.windStrength) * weatherDrag; // Crosswind
}

export type BatteryChargeMode = 'FAST_CHARGE' | 'SWAP';
export type DockServiceSequence = 'PARALLEL' | 'SEQUENTIAL';
export type DockServicePhase =
  | 'NONE'
  | 'WAITING_PAD'
  | 'CHARGING_BATTERY'
  | 'REFILLING_TANK'
  | 'TURNAROUND';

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
  secondsPerTick?: number;
  batteryChargeMode?: BatteryChargeMode;
  batteryChargeRatePerTick?: number;
  batterySwapTicks?: number;
  tankRefillRatePerTick?: number;
  hosePrimeTicks?: number;
  dockServiceSequence?: DockServiceSequence;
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
  rechargeTicks: 14,
  dockPadCapacity: 1,
  cellSizeMeters: 5,
  secondsPerTick: 2.0,
  batteryChargeMode: 'FAST_CHARGE',
  batteryChargeRatePerTick: 14,
  batterySwapTicks: 6,
  tankRefillRatePerTick: 8,
  hosePrimeTicks: 2,
  dockServiceSequence: 'PARALLEL',
};

export interface DockServiceBreakdown {
  batteryTicks: number;
  refillTicks: number;
  primeTicks: number;
  totalServiceTicks: number;
}

export function computeDockServiceBreakdown(
  batteryUsed: number,
  tankUsed: number,
  energyConfig: EnergyConfig
): DockServiceBreakdown {
  const mode = energyConfig.batteryChargeMode ?? 'FAST_CHARGE';
  const chargeRate = Math.max(1, energyConfig.batteryChargeRatePerTick ?? 14);
  const swapTicks = Math.max(1, energyConfig.batterySwapTicks ?? 6);
  const refillRate = Math.max(1, energyConfig.tankRefillRatePerTick ?? 8);
  const primeTicks = Math.max(0, energyConfig.hosePrimeTicks ?? 2);
  const seq = energyConfig.dockServiceSequence ?? 'PARALLEL';

  const batteryTicks =
    batteryUsed <= 0.05
      ? 0
      : mode === 'SWAP'
      ? swapTicks
      : Math.max(1, Math.ceil(batteryUsed / chargeRate));
  const refillTicks =
    tankUsed <= 0.05 ? 0 : Math.max(1, Math.ceil(tankUsed / refillRate));
  const activePrime = batteryTicks > 0 || refillTicks > 0 ? primeTicks : 0;
  const coreTicks =
    seq === 'SEQUENTIAL'
      ? batteryTicks + refillTicks
      : Math.max(batteryTicks, refillTicks);
  const totalServiceTicks = Math.max(1, coreTicks + activePrime);

  return {
    batteryTicks,
    refillTicks,
    primeTicks: activePrime,
    totalServiceTicks,
  };
}

export function computeExpectedDockServiceTicks(energyConfig: EnergyConfig): number {
  return computeDockServiceBreakdown(
    energyConfig.batteryCapacity * 0.78,
    energyConfig.tankCapacity * 0.85,
    energyConfig
  ).totalServiceTicks;
}

export function formatMissionDuration(seconds: number): string {
  const safe = Math.max(0, Math.round(seconds));
  const mins = Math.floor(safe / 60);
  const secs = safe % 60;
  if (mins === 0) return `${secs}s`;
  return `${mins}m ${String(secs).padStart(2, '0')}s`;
}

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
  dockServicePhase: DockServicePhase;
  rechargeTicksLeft: number;
  batteryServiceTicks: number;
  tankRefillTicks: number;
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
  flightTimeSec: number;
  batteryChargeTimeSec: number;
  tankRefillTimeSec: number;
  hoverWaitTimeSec: number;
  totalMissionTimeSec: number;
  totalChargeTicks: number;
  totalRefillTicks: number;
  conflictsResolved: number;
  computeTimeMs: number;
  isComplete: boolean;
  weatherAbortTriggered?: boolean;
  weatherAbortTick?: number;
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
