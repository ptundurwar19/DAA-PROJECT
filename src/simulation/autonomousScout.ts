/**
 * Phase 1 Autonomous Sensor Survey & Map Reconstruction Pipeline.
 * Supports both Same-Drone (1-UAV Sensor -> Dock Refit -> Spray) and
 * Collaborative Multi-UAV Phase-1 Mapping (1-4 UAVs partitioning survey lanes).
 * Computes CHM = DSM - DTM using the active top-down sensor physics,
 * compiles the operational FieldGrid for Fertilizer / Pesticide / Weedicide,
 * and selects the optimal Phase-2 spray algorithm(s).
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { FieldHeightSummary, summarizeFieldHeights } from './canopyHeight';
import { analyzeFieldAndRecommendPlanner, PlannerRecommendation } from './advisorAndExport';
import {
  ChemicalMode,
  Coordinates,
  ExclusionPolicy,
  FieldScoutMap,
  GRID_HEIGHT,
  GRID_WIDTH,
  ObstacleFlightRule,
  TOTAL_CELLS,
} from './types';
import {
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  EnergyConfig,
  FleetSize,
  Heading,
  WindConfig,
  computeDockServiceBreakdown,
  countTurns90,
  windMoveMultiplier,
} from './plannerTypes';
import { compileScoutMapToFieldGrid, ScoutCompileSummary } from '../environments/scoutMock';

export interface ScoutSurveyUavPose {
  id: number;
  position: Coordinates;
  heading: Heading;
}

export interface ScoutSurveyFrame {
  tick: number;
  position: Coordinates;
  heading: Heading;
  uavPositions: ScoutSurveyUavPose[];
  newlySensedIndices: number[];
  discoveredCount: number;
  batteryRemaining: number;
}

export interface AutonomousScoutOptions {
  chemicalMode: ChemicalMode;
  exclusionPolicy: ExclusionPolicy;
  obstacleFlightRule?: ObstacleFlightRule;
  sameDroneMode?: boolean;
  collaborativeScout?: boolean;
  fleetSize?: FleetSize;
  dockAssignments?: number[];
  energyConfig?: EnergyConfig;
  windConfig?: WindConfig;
  swathRadius?: number; // 2 => 5x5 cell sensor footprint at high survey altitude
  surveyAltMeters?: number;
  driftBufferEnabled?: boolean;
  recordFrames?: boolean;
}

export interface AutonomousScoutResult {
  frames: ScoutSurveyFrame[];
  discoveredMask: Uint8Array;
  discoveredCount: number;
  scoutFleetUsed: number;
  surveyTicks: number;
  surveyTimeSec: number;
  surveyEnergy: number;
  refitTurnaroundTicks: number;
  refitTurnaroundSec: number;
  compileSummary: ScoutCompileSummary;
  operationalGrid: FieldGrid;
  heightSummary: FieldHeightSummary;
  recommendation: PlannerRecommendation;
  sameDroneMode: boolean;
}

function stepTowards(from: Coordinates, to: Coordinates, outPath: Coordinates[]): void {
  let x = from.x;
  let y = from.y;
  while (x !== to.x) {
    x += to.x > x ? 1 : -1;
    outPath.push({ x, y });
  }
  while (y !== to.y) {
    y += to.y > y ? 1 : -1;
    outPath.push({ x, y });
  }
}

function headingBetweenCoords(from: Coordinates, to: Coordinates, fallback: Heading): Heading {
  const dx = to.x - from.x;
  const dy = to.y - from.y;
  if (dx === 1 && dy === 0) return 1;
  if (dx === -1 && dy === 0) return 3;
  if (dx === 0 && dy === 1) return 2;
  if (dx === 0 && dy === -1) return 0;
  return fallback;
}

/**
 * Executes Phase 1 autonomous aerial scouting (single or collaborative multi-UAV),
 * builds the agricultural FieldGrid from top-down sensor returns, and computes
 * the optimal Phase 2 spray algorithm(s).
 */
export function runAutonomousScoutSurvey(
  baseEnvironmentGrid: FieldGrid,
  scoutMap: FieldScoutMap,
  options: AutonomousScoutOptions
): AutonomousScoutResult {
  const energyConfig = options.energyConfig ?? DEFAULT_ENERGY_CONFIG;
  const windConfig = options.windConfig ?? DEFAULT_WIND_CONFIG;
  const swathRadius = Math.max(1, Math.min(3, options.swathRadius ?? 2));
  const sameDroneMode = options.sameDroneMode ?? true;
  const fleetSize: FleetSize = options.fleetSize ?? 4;
  const scoutFleetUsed = sameDroneMode
    ? 1
    : options.collaborativeScout
    ? fleetSize
    : 1;
  const recordFrames = options.recordFrames ?? true;
  const obstacleFlightRule = options.obstacleFlightRule ?? 'STRICT';

  const hubs = baseEnvironmentGrid.getDockHubs();

  // Build horizontal survey lane Y coordinates covering all 40 rows
  const stride = swathRadius * 2 + 1;
  const laneYs: number[] = [];
  for (let y = swathRadius; y < GRID_HEIGHT; y += stride) {
    laneYs.push(y);
  }
  const lastCoverageY = laneYs[laneYs.length - 1] ?? 0;
  if (lastCoverageY + swathRadius < GRID_HEIGHT - 1) {
    laneYs.push(Math.max(0, GRID_HEIGHT - 1 - swathRadius));
  }

  // Partition lanes across scoutFleetUsed UAVs cleanly
  const minX = swathRadius;
  const maxX = GRID_WIDTH - 1 - swathRadius;
  const uavPaths: Coordinates[][] = Array.from({ length: scoutFleetUsed }, (_, u) => {
    const dockIdx = Math.max(0, Math.min(hubs.length - 1, options.dockAssignments?.[u] ?? u));
    const home = hubs[dockIdx]?.centerCoordinates ?? hubs[0]?.centerCoordinates ?? { x: 1, y: 1 };
    const startIdx = Math.floor((u * laneYs.length) / scoutFleetUsed);
    const endIdx = Math.floor(((u + 1) * laneYs.length) / scoutFleetUsed);
    const assignedLanes = laneYs.slice(startIdx, endIdx);

    const path: Coordinates[] = [{ ...home }];
    let leftToRight = u % 2 === 0;
    for (const ly of assignedLanes) {
      if (leftToRight) {
        stepTowards(path[path.length - 1], { x: minX, y: ly }, path);
        stepTowards(path[path.length - 1], { x: maxX, y: ly }, path);
      } else {
        stepTowards(path[path.length - 1], { x: maxX, y: ly }, path);
        stepTowards(path[path.length - 1], { x: minX, y: ly }, path);
      }
      leftToRight = !leftToRight;
    }
    stepTowards(path[path.length - 1], home, path);
    return path;
  });

  const maxPathLen = Math.max(...uavPaths.map((p) => p.length));
  const discoveredMask = new Uint8Array(TOTAL_CELLS);
  let discoveredCount = 0;
  const frames: ScoutSurveyFrame[] = [];

  const revealSwath = (cx: number, cy: number, outList: number[]) => {
    for (let dy = -swathRadius; dy <= swathRadius; dy++) {
      for (let dx = -swathRadius; dx <= swathRadius; dx++) {
        const nx = cx + dx;
        const ny = cy + dy;
        if (nx >= 0 && nx < GRID_WIDTH && ny >= 0 && ny < GRID_HEIGHT) {
          const idx = ny * GRID_WIDTH + nx;
          if (discoveredMask[idx] === 0) {
            discoveredMask[idx] = 1;
            discoveredCount++;
            outList.push(idx);
          }
        }
      }
    }
  };

  const headings: Heading[] = new Array(scoutFleetUsed).fill(1);
  const batteries: number[] = new Array(scoutFleetUsed).fill(energyConfig.batteryCapacity);
  let surveyEnergy = 0;

  const initNewly: number[] = [];
  const initPoses: ScoutSurveyUavPose[] = uavPaths.map((p, u) => {
    revealSwath(p[0].x, p[0].y, initNewly);
    return { id: u, position: { ...p[0] }, heading: headings[u] };
  });

  if (recordFrames) {
    frames.push({
      tick: 0,
      position: { ...initPoses[0].position },
      heading: initPoses[0].heading,
      uavPositions: initPoses,
      newlySensedIndices: initNewly,
      discoveredCount,
      batteryRemaining: batteries[0],
    });
  }

  for (let t = 1; t < maxPathLen; t++) {
    const newly: number[] = [];
    const poses: ScoutSurveyUavPose[] = [];

    for (let u = 0; u < scoutFleetUsed; u++) {
      const path = uavPaths[u];
      const curIdx = Math.min(t, path.length - 1);
      const prevIdx = Math.min(t - 1, path.length - 1);
      const prev = path[prevIdx];
      const cur = path[curIdx];

      if (t < path.length) {
        const nextHeading = headingBetweenCoords(prev, cur, headings[u]);
        const turns = countTurns90(headings[u], nextHeading);
        headings[u] = nextHeading;
        const stepCost =
          energyConfig.moveEnergy * 0.75 * windMoveMultiplier(headings[u], windConfig) +
          turns * energyConfig.turnEnergy * 0.7;
        surveyEnergy += stepCost;
        batteries[u] = Math.max(0, batteries[u] - stepCost);
        revealSwath(cur.x, cur.y, newly);
      }

      poses.push({ id: u, position: { ...cur }, heading: headings[u] });
    }

    if (recordFrames) {
      frames.push({
        tick: t,
        position: { ...poses[0].position },
        heading: poses[0].heading,
        uavPositions: poses,
        newlySensedIndices: newly,
        discoveredCount,
        batteryRemaining: Math.min(...batteries),
      });
    }
  }

  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (discoveredMask[i] === 0) {
      discoveredMask[i] = 1;
      discoveredCount++;
    }
  }

  const surveyTicks = Math.max(0, maxPathLen - 1);
  const secPerSurveyTick = (energyConfig.secondsPerTick ?? 2.0) * 0.55;
  const surveyTimeSec = Number((surveyTicks * secPerSurveyTick).toFixed(1));

  const refitBreakdown = computeDockServiceBreakdown(
    Math.min(energyConfig.batteryCapacity, surveyEnergy / scoutFleetUsed),
    energyConfig.tankCapacity,
    energyConfig
  );
  const refitTurnaroundTicks = sameDroneMode ? refitBreakdown.totalServiceTicks + 3 : 0;
  const refitTurnaroundSec = Number(
    (refitTurnaroundTicks * (energyConfig.secondsPerTick ?? 2.0)).toFixed(1)
  );

  const compileSummary = compileScoutMapToFieldGrid(
    baseEnvironmentGrid,
    scoutMap,
    options.chemicalMode,
    options.exclusionPolicy,
    options.driftBufferEnabled
      ? {
          enabled: true,
          windDirection: windConfig.windDirection,
          windStrength: windConfig.windStrength,
        }
      : undefined
  );
  const operationalGrid = compileSummary.grid.withFlightRule(obstacleFlightRule);
  const heightSummary = summarizeFieldHeights(scoutMap.cells);

  const effectiveFleet: FleetSize = sameDroneMode ? 1 : fleetSize;
  const recommendation = analyzeFieldAndRecommendPlanner(
    operationalGrid,
    energyConfig,
    windConfig,
    effectiveFleet,
    sameDroneMode ? [0] : options.dockAssignments
  );

  return {
    frames,
    discoveredMask,
    discoveredCount,
    scoutFleetUsed,
    surveyTicks,
    surveyTimeSec,
    surveyEnergy: Number(surveyEnergy.toFixed(1)),
    refitTurnaroundTicks,
    refitTurnaroundSec,
    compileSummary,
    operationalGrid,
    heightSummary,
    recommendation,
    sameDroneMode,
  };
}
