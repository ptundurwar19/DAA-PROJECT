/**
 * V3 Multi-UAV Coverage Path Planning Simulation Engine (CS3212 DAA).
 * Implements 5 paradigms under Wind Anisotropy, Pest Hotspot Priority/Demand,
 * Dock Pad Contention (Hover Penalty), and Dynamic Fault / Live NFZ Recovery:
 *   1. GREEDY_BASELINE      : Uncoordinated nearest-frontier + BFS return
 *   2. DIJKSTRA_SWEEP       : Lawnmower sweep + unweighted Dijkstra bypass
 *   3. ASTAR_BACKTRACK      : Wind/Turn-penalized A* + DFS backtracking escape
 *   4. DP_HELD_KARP         : Exact O(K^2 * 2^K) Held-Karp Bitmask TSP DP
 *   5. PROPOSED_FLOW_STC_V3 : Edmonds-Karp flow balancing + Crosswind Outward-Inward strips +
 *                             O(1) Reverse-Dijkstra oracle + Contention-aware docking + Fault recovery
 *
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { findShortestPathBFS } from './connectivity';
import {
  DockEnergyOracle,
  findBestDockPathAStar,
  findWindTurnPathAStar,
} from './astar';
import {
  assignFlowBalancedSectors,
  assignVoronoiSectors,
  computeDockMinCutEdmondsKarp,
} from './maxFlow';
import { buildHeldKarpClusterTour } from './dpSortie';
import { buildSimpleBoustrophedonTour, buildSTCSectorWaypoints } from './stc';
import { CellType, Coordinates, TOTAL_CELLS } from './types';
import {
  ALGORITHM_CATALOG,
  BenchmarkComparisonRow,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  EnergyConfig,
  FleetSize,
  HEADING_DELTAS,
  Heading,
  INITIAL_UAV_HEADINGS,
  MissionResult,
  PlannerAlgorithm,
  SimulationFrame,
  UAVSnapshot,
  UAVStatus,
  UAV_COLORS,
  WindConfig,
  countTurns90,
  windMoveMultiplier,
} from './plannerTypes';

interface UAVRuntime {
  id: number;
  dockId: 'TL' | 'TR' | 'BL' | 'BR';
  name: string;
  color: string;
  x: number;
  y: number;
  heading: Heading;
  battery: number;
  tank: number;
  status: UAVStatus;
  rechargeTicksLeft: number;
  targetDock: number;
  stepsTaken: number;
  turns90: number;
  cellsSprayed: number;
  energyConsumed: number;
  sorties: number;
  hoverWaitTicks: number;
  plannedPath: Coordinates[];
  waypointQueue: Coordinates[];
  waypointCursor: number;
  dfsStack: number[];
  fullTrail: Coordinates[];
}

export interface RunMissionOptions {
  algorithm: PlannerAlgorithm;
  fleetSize?: FleetSize;
  energyConfig?: EnergyConfig;
  windConfig?: WindConfig;
  recordFrames?: boolean;
  maxTicks?: number;
  /** Optional dynamic mid-mission UAV fault injection */
  faultAtTick?: number;
  faultUavId?: number;
  /** Optional dynamic No-Fly Zone (NFZ) injection mid-mission */
  dynamicNfz?: { tick: number; cells: Coordinates[] };
}

export function runCoverageMission(
  sourceGrid: FieldGrid,
  options: RunMissionOptions
): MissionResult {
  const startTime = performance.now();
  const algorithm = options.algorithm;
  const fleetSize: FleetSize = options.fleetSize ?? 4;
  const energyConfig = options.energyConfig ?? DEFAULT_ENERGY_CONFIG;
  const windConfig = options.windConfig ?? DEFAULT_WIND_CONFIG;
  const recordFrames = options.recordFrames ?? true;
  const maxTicks = options.maxTicks ?? (fleetSize === 1 ? 6500 : 3000);

  const grid = sourceGrid.clone();
  const hubs = grid.getDockHubs();

  let totalCropCells = 0;
  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (grid.getCellByIndex(i) === CellType.UNCOV_CROP) {
      totalCropCells++;
    }
  }

  let dockOracle = new DockEnergyOracle(grid, energyConfig, windConfig);
  const activeUavs = [0, 1, 2, 3].map((i) => i < fleetSize);

  let sectorOwner =
    algorithm === 'PROPOSED_FLOW_STC_V3'
      ? assignFlowBalancedSectors(grid, activeUavs)
      : assignVoronoiSectors(grid, activeUavs);

  const initialSectorOwner = new Int8Array(sectorOwner);
  const bottleneckIndices = recordFrames
    ? computeDockMinCutEdmondsKarp(grid).bottleneckCellIndices
    : [];

  const uavs: UAVRuntime[] = hubs
    .slice(0, fleetSize)
    .map((hub, idx) => {
      const startPos = { ...hub.centerCoordinates };
      let waypointQueue: Coordinates[] = [];
      if (algorithm === 'PROPOSED_FLOW_STC_V3') {
        waypointQueue = buildSTCSectorWaypoints(grid, sectorOwner, idx, startPos, windConfig);
      } else if (algorithm === 'DIJKSTRA_SWEEP') {
        waypointQueue = buildSimpleBoustrophedonTour(grid, sectorOwner, idx, startPos);
      } else if (algorithm === 'DP_HELD_KARP') {
        waypointQueue = buildHeldKarpClusterTour(
          grid,
          sectorOwner,
          idx,
          startPos,
          energyConfig,
          windConfig
        );
      }

      return {
        id: idx,
        dockId: hub.id,
        name: `UAV-${hub.name.split(' ')[0]}`,
        color: UAV_COLORS[hub.id],
        x: startPos.x,
        y: startPos.y,
        heading: INITIAL_UAV_HEADINGS[hub.id],
        battery: energyConfig.batteryCapacity,
        tank: energyConfig.tankCapacity,
        status: totalCropCells === 0 ? 'COMPLETED' : 'COVERING',
        rechargeTicksLeft: 0,
        targetDock: idx,
        stepsTaken: 0,
        turns90: 0,
        cellsSprayed: 0,
        energyConsumed: 0,
        sorties: 1,
        hoverWaitTicks: 0,
        plannedPath: [],
        waypointQueue,
        waypointCursor: 0,
        dfsStack: [grid.getIndex(startPos.x, startPos.y)],
        fullTrail: [{ ...startPos }],
      };
    });

  let coveredCropCells = 0;
  let revisitedSteps = 0;
  let conflictsResolved = 0;
  let hotspotLatencySum = 0;
  let hotspotSprayedCount = 0;
  let tick = 0;
  const frames: SimulationFrame[] = [];

  if (recordFrames) {
    frames.push(createFrame(0, uavs, [], coveredCropCells, totalCropCells, energyConfig));
  }

  const dfsVisited = new Uint8Array(TOTAL_CELLS);
  for (const u of uavs) {
    dfsVisited[grid.getIndex(u.x, u.y)] = 1;
  }

  const safetyMargin = energyConfig.moveEnergy * 2.5 + energyConfig.turnEnergy * 2;

  const replanSurvivingTours = () => {
    sectorOwner =
      algorithm === 'PROPOSED_FLOW_STC_V3' || algorithm === 'DP_HELD_KARP'
        ? assignFlowBalancedSectors(grid, activeUavs)
        : assignVoronoiSectors(grid, activeUavs);

    for (const u of uavs) {
      if (!activeUavs[u.id]) continue;
      if (algorithm === 'PROPOSED_FLOW_STC_V3') {
        u.waypointQueue = buildSTCSectorWaypoints(
          grid,
          sectorOwner,
          u.id,
          { x: u.x, y: u.y },
          windConfig
        );
      } else if (algorithm === 'DIJKSTRA_SWEEP') {
        u.waypointQueue = buildSimpleBoustrophedonTour(grid, sectorOwner, u.id, {
          x: u.x,
          y: u.y,
        });
      } else if (algorithm === 'DP_HELD_KARP') {
        u.waypointQueue = buildHeldKarpClusterTour(
          grid,
          sectorOwner,
          u.id,
          { x: u.x, y: u.y },
          energyConfig,
          windConfig
        );
      }
      u.waypointCursor = 0;
      u.plannedPath = [];
      if (u.status === 'COMPLETED') {
        u.status = 'COVERING';
      }
    }
  };

  while (coveredCropCells < totalCropCells && tick < maxTicks) {
    tick++;
    const newlyTreatedIndices: number[] = [];

    // 1. Dynamic UAV Fault Injection (Zero-restart dynamic re-partitioning)
    if (
      options.faultAtTick !== undefined &&
      options.faultAtTick > 0 &&
      tick === options.faultAtTick &&
      uavs.length > 1
    ) {
      const fId = options.faultUavId ?? 1;
      if (fId >= 0 && fId < uavs.length && activeUavs[fId]) {
        activeUavs[fId] = false;
        uavs[fId].status = 'FAULTED';
        uavs[fId].plannedPath = [];
        replanSurvivingTours();
      }
    }

    // 2. Dynamic Mid-Mission NFZ Obstacle Injection
    if (options.dynamicNfz && tick === options.dynamicNfz.tick) {
      let removedCrop = 0;
      for (const pt of options.dynamicNfz.cells) {
        if (!grid.isDockZone(pt.x, pt.y) && grid.isInBounds(pt.x, pt.y)) {
          if (grid.getCell(pt.x, pt.y) === CellType.UNCOV_CROP) {
            removedCrop++;
          }
          grid.setCell(pt.x, pt.y, CellType.OBSTACLE);
        }
      }
      totalCropCells = Math.max(coveredCropCells, totalCropCells - removedCrop);
      dockOracle = new DockEnergyOracle(grid, energyConfig, windConfig);
      replanSurvivingTours();
    }

    // Track dock pad occupancy (including UAVs already RETURNING to a dock for contention-free routing)
    const dockLoad = [0, 0, 0, 0];
    const dockPadOccupied = [0, 0, 0, 0];
    for (const u of uavs) {
      if (u.status === 'RECHARGING') {
        dockPadOccupied[u.targetDock]++;
        dockLoad[u.targetDock]++;
      } else if (u.status === 'RETURNING') {
        dockLoad[u.targetDock]++;
      }
    }

    const reservedNextCell = new Set<number>();

    for (const uav of uavs) {
      if (uav.status === 'COMPLETED' || uav.status === 'FAULTED') continue;

      if (uav.status === 'RECHARGING') {
        uav.rechargeTicksLeft--;
        if (uav.rechargeTicksLeft <= 0) {
          uav.battery = energyConfig.batteryCapacity;
          uav.tank = energyConfig.tankCapacity;
          uav.sorties++;
          uav.status = 'COVERING';
          uav.plannedPath = [];
          uav.waypointCursor = 0;
        }
        continue;
      }

      if (uav.status === 'RETURNING') {
        if (uav.plannedPath.length === 0) {
          if (grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
            if (dockPadOccupied[uav.targetDock] >= energyConfig.dockPadCapacity) {
              uav.hoverWaitTicks++;
              uav.energyConsumed += energyConfig.hoverEnergy;
              uav.battery = Math.max(0, uav.battery - energyConfig.hoverEnergy);
            } else {
              dockPadOccupied[uav.targetDock]++;
              uav.status = 'RECHARGING';
              uav.rechargeTicksLeft = energyConfig.rechargeTicks;
            }
            continue;
          }
          const rp = computeReturnPath(grid, uav, algorithm, energyConfig, windConfig, dockLoad);
          if (rp.length > 1) {
            uav.plannedPath = rp.slice(1);
          } else {
            uav.status = 'COMPLETED';
            continue;
          }
        }

        const nextPt = uav.plannedPath[0];
        const nextIdx = grid.getIndex(nextPt.x, nextPt.y);

        if (!grid.isDockZone(nextPt.x, nextPt.y) && reservedNextCell.has(nextIdx)) {
          conflictsResolved++;
          continue;
        }

        uav.plannedPath.shift();
        if (!grid.isDockZone(nextPt.x, nextPt.y)) reservedNextCell.add(nextIdx);

        const stepInfo = advanceUAV(grid, uav, nextPt, energyConfig, windConfig);
        dfsVisited[nextIdx] = 1;
        if (stepInfo.sprayed) {
          coveredCropCells++;
          newlyTreatedIndices.push(nextIdx);
          if (grid.getPriorityByIndex(nextIdx) > 1) {
            hotspotLatencySum += tick;
            hotspotSprayedCount++;
          }
        } else if (stepInfo.revisited) {
          revisitedSteps++;
        }

        if (uav.plannedPath.length === 0 || grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
          uav.plannedPath = [];
          if (dockPadOccupied[uav.targetDock] >= energyConfig.dockPadCapacity) {
            uav.hoverWaitTicks++;
            uav.energyConsumed += energyConfig.hoverEnergy;
            uav.battery = Math.max(0, uav.battery - energyConfig.hoverEnergy);
          } else {
            dockPadOccupied[uav.targetDock]++;
            uav.status = 'RECHARGING';
            uav.rechargeTicksLeft = energyConfig.rechargeTicks;
          }
        }
        continue;
      }

      // COVERING state
      const minReturnEnergy = dockOracle.getMinReturnEnergy(uav.x, uav.y, uav.heading);
      if (uav.tank <= 0 || uav.battery <= minReturnEnergy + safetyMargin) {
        if (grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
          uav.targetDock = uav.id;
          uav.status = 'RECHARGING';
          uav.rechargeTicksLeft = energyConfig.rechargeTicks;
          continue;
        }
        const rp = computeReturnPath(grid, uav, algorithm, energyConfig, windConfig, dockLoad);
        if (rp.length > 1) {
          uav.status = 'RETURNING';
          dockLoad[uav.targetDock]++;
          uav.plannedPath = rp.slice(1);
          const firstStep = uav.plannedPath.shift()!;
          const firstIdx = grid.getIndex(firstStep.x, firstStep.y);
          if (!grid.isDockZone(firstStep.x, firstStep.y) && reservedNextCell.has(firstIdx)) {
            uav.plannedPath.unshift(firstStep);
            conflictsResolved++;
            continue;
          }
          if (!grid.isDockZone(firstStep.x, firstStep.y)) reservedNextCell.add(firstIdx);
          const stepInfo = advanceUAV(grid, uav, firstStep, energyConfig, windConfig);
          dfsVisited[firstIdx] = 1;
          if (stepInfo.sprayed) {
            coveredCropCells++;
            newlyTreatedIndices.push(firstIdx);
            if (grid.getPriorityByIndex(firstIdx) > 1) {
              hotspotLatencySum += tick;
              hotspotSprayedCount++;
            }
          } else if (stepInfo.revisited) {
            revisitedSteps++;
          }
          if (grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
            uav.plannedPath = [];
            uav.status = 'RECHARGING';
            uav.rechargeTicksLeft = energyConfig.rechargeTicks;
          }
          continue;
        }
      }

      const nextStep = selectNextCoverageStep(
        grid,
        uav,
        algorithm,
        sectorOwner,
        dfsVisited,
        energyConfig,
        windConfig
      );

      if (!nextStep) {
        uav.status = 'COMPLETED';
        continue;
      }

      const nextIdx = grid.getIndex(nextStep.x, nextStep.y);
      const nextHeading = headingBetween(uav.x, uav.y, nextStep.x, nextStep.y, uav.heading);
      const stepEnergy =
        energyConfig.moveEnergy * windMoveMultiplier(nextHeading, windConfig) +
        countTurns90(uav.heading, nextHeading) * energyConfig.turnEnergy +
        (grid.getCellByIndex(nextIdx) === CellType.UNCOV_CROP
          ? energyConfig.sprayEnergy * grid.getDemandByIndex(nextIdx)
          : 0);
      const postStepReturn = dockOracle.getMinReturnEnergy(nextStep.x, nextStep.y, nextHeading);

      if (
        grid.getCell(uav.x, uav.y) !== CellType.DOCKING_HUB &&
        uav.battery - stepEnergy < postStepReturn + energyConfig.turnEnergy
      ) {
        const rp = computeReturnPath(grid, uav, algorithm, energyConfig, windConfig, dockLoad);
        if (rp.length > 1) {
          uav.status = 'RETURNING';
          dockLoad[uav.targetDock]++;
          uav.plannedPath = rp.slice(1);
          continue;
        }
      }

      if (!grid.isDockZone(nextStep.x, nextStep.y) && reservedNextCell.has(nextIdx)) {
        conflictsResolved++;
        uav.plannedPath.unshift(nextStep);
        continue;
      }

      if (!grid.isDockZone(nextStep.x, nextStep.y)) reservedNextCell.add(nextIdx);

      const stepInfo = advanceUAV(grid, uav, nextStep, energyConfig, windConfig);
      dfsVisited[nextIdx] = 1;

      if (stepInfo.sprayed) {
        coveredCropCells++;
        newlyTreatedIndices.push(nextIdx);
        if (grid.getPriorityByIndex(nextIdx) > 1) {
          hotspotLatencySum += tick;
          hotspotSprayedCount++;
        }
      } else if (stepInfo.revisited) {
        revisitedSteps++;
      }
    }

    if (recordFrames) {
      frames.push(
        createFrame(tick, uavs, newlyTreatedIndices, coveredCropCells, totalCropCells, energyConfig)
      );
    }

    if (uavs.every((u) => u.status === 'COMPLETED' || u.status === 'FAULTED')) {
      break;
    }
  }

  for (const uav of uavs) {
    if (coveredCropCells >= totalCropCells && uav.status !== 'FAULTED') {
      uav.status = 'COMPLETED';
    }
  }

  if (recordFrames && frames.length > 0) {
    const last = frames[frames.length - 1];
    last.uavs = uavs.map((u) => snapshotUAV(u, energyConfig));
  }

  const totalEnergy = uavs.reduce((sum, u) => sum + u.energyConsumed, 0);
  const totalSteps = uavs.reduce((sum, u) => sum + u.stepsTaken, 0);
  const totalTurns90 = uavs.reduce((sum, u) => sum + u.turns90, 0);
  const sortiesCount = uavs.reduce((sum, u) => sum + u.sorties, 0);
  const hoverWaitTicks = uavs.reduce((sum, u) => sum + u.hoverWaitTicks, 0);
  const computeTimeMs = performance.now() - startTime;

  return {
    metrics: {
      algorithm,
      label: ALGORITHM_CATALOG[algorithm].shortName,
      totalCropCells,
      coveredCropCells,
      coveragePercent: totalCropCells > 0 ? (coveredCropCells / totalCropCells) * 100 : 100,
      totalEnergy,
      totalSteps,
      totalTurns90,
      revisitedSteps,
      revisitPercent: totalSteps > 0 ? (revisitedSteps / totalSteps) * 100 : 0,
      hoverWaitTicks,
      avgHotspotLatency: hotspotSprayedCount > 0 ? hotspotLatencySum / hotspotSprayedCount : 0,
      sortiesCount,
      makespanTicks: tick,
      conflictsResolved,
      computeTimeMs,
      isComplete: coveredCropCells >= totalCropCells,
    },
    frames,
    fullTrails: uavs.map((u) => u.fullTrail),
    sectorOwner: initialSectorOwner,
    bottleneckIndices,
  };
}

export function compareAlgorithmsOnField(
  grid: FieldGrid,
  energyConfig: EnergyConfig = DEFAULT_ENERGY_CONFIG,
  windConfig: WindConfig = DEFAULT_WIND_CONFIG,
  selectedAlgorithms: PlannerAlgorithm[] = [
    'GREEDY_BASELINE',
    'DIJKSTRA_SWEEP',
    'ASTAR_BACKTRACK',
    'DP_HELD_KARP',
    'PROPOSED_FLOW_STC_V3',
  ],
  fleetSize: FleetSize = 4
): BenchmarkComparisonRow[] {
  // Always ensure baseline reference for savings % calculation
  const baselineMetrics = runCoverageMission(grid, {
    algorithm: 'GREEDY_BASELINE',
    fleetSize,
    energyConfig,
    windConfig,
    recordFrames: false,
  }).metrics;

  return selectedAlgorithms.map((algorithm) => {
    const metrics =
      algorithm === 'GREEDY_BASELINE'
        ? baselineMetrics
        : runCoverageMission(grid, {
            algorithm,
            fleetSize,
            energyConfig,
            windConfig,
            recordFrames: false,
          }).metrics;

    const energySavingsVsBaselinePercent =
      baselineMetrics.totalEnergy > 0
        ? ((baselineMetrics.totalEnergy - metrics.totalEnergy) / baselineMetrics.totalEnergy) * 100
        : 0;
    const turnReductionVsBaselinePercent =
      baselineMetrics.totalTurns90 > 0
        ? ((baselineMetrics.totalTurns90 - metrics.totalTurns90) / baselineMetrics.totalTurns90) *
          100
        : 0;

    return {
      algorithm,
      metrics,
      energySavingsVsBaselinePercent,
      turnReductionVsBaselinePercent,
    };
  });
}

function computeReturnPath(
  grid: FieldGrid,
  uav: UAVRuntime,
  algorithm: PlannerAlgorithm,
  energyConfig: EnergyConfig,
  windConfig: WindConfig,
  dockLoad: readonly number[]
): Coordinates[] {
  if (algorithm === 'GREEDY_BASELINE' || algorithm === 'DIJKSTRA_SWEEP') {
    const hubs = grid.getDockHubs();
    const home = hubs[uav.id]?.centerCoordinates ?? hubs[0].centerCoordinates;
    uav.targetDock = uav.id;
    return findShortestPathBFS(grid, { x: uav.x, y: uav.y }, home) ?? [];
  }

  const queuePenalty =
    algorithm === 'PROPOSED_FLOW_STC_V3'
      ? dockLoad.map((load) => load * energyConfig.rechargeTicks * energyConfig.hoverEnergy * 2.5)
      : undefined;

  const best = findBestDockPathAStar(
    grid,
    { x: uav.x, y: uav.y },
    uav.heading,
    energyConfig,
    windConfig,
    queuePenalty
  );
  if (best) {
    uav.targetDock = best.dockIndex;
    return best.path;
  }
  return [];
}

function selectNextCoverageStep(
  grid: FieldGrid,
  uav: UAVRuntime,
  algorithm: PlannerAlgorithm,
  sectorOwner: Int8Array,
  dfsVisited: Uint8Array,
  energyConfig: EnergyConfig,
  windConfig: WindConfig
): Coordinates | null {
  while (uav.plannedPath.length > 0) {
    const next = uav.plannedPath.shift()!;
    if (grid.isTraversable(next.x, next.y)) {
      return next;
    }
  }

  if (
    algorithm === 'PROPOSED_FLOW_STC_V3' ||
    algorithm === 'DIJKSTRA_SWEEP' ||
    algorithm === 'DP_HELD_KARP'
  ) {
    while (uav.waypointCursor < uav.waypointQueue.length) {
      const target = uav.waypointQueue[uav.waypointCursor];
      if (grid.getCell(target.x, target.y) === CellType.UNCOV_CROP) {
        const dist = Math.abs(target.x - uav.x) + Math.abs(target.y - uav.y);
        if (dist === 1) {
          uav.waypointCursor++;
          return target;
        }
        const transit =
          algorithm === 'DIJKSTRA_SWEEP'
            ? findShortestPathBFS(grid, { x: uav.x, y: uav.y }, target)
            : findWindTurnPathAStar(
                grid,
                { x: uav.x, y: uav.y },
                uav.heading,
                target,
                energyConfig,
                windConfig
              )?.path ?? null;

        if (transit && transit.length > 1) {
          uav.waypointCursor++;
          uav.plannedPath = transit.slice(2);
          return transit[1];
        }
      }
      uav.waypointCursor++;
    }

    const stolen = findClosestUncoveredCellBFS(grid, { x: uav.x, y: uav.y });
    if (!stolen) return null;
    const transit =
      algorithm === 'DIJKSTRA_SWEEP'
        ? findShortestPathBFS(grid, { x: uav.x, y: uav.y }, stolen)
        : findWindTurnPathAStar(
            grid,
            { x: uav.x, y: uav.y },
            uav.heading,
            stolen,
            energyConfig,
            windConfig
          )?.path ?? null;
    if (transit && transit.length > 1) {
      uav.plannedPath = transit.slice(2);
      return transit[1];
    }
    return null;
  }

  if (algorithm === 'ASTAR_BACKTRACK') {
    const tryOrder: Heading[] = [
      uav.heading,
      ((uav.heading + 1) & 3) as Heading,
      ((uav.heading + 3) & 3) as Heading,
      ((uav.heading + 2) & 3) as Heading,
    ];

    for (const h of tryOrder) {
      const [dx, dy] = HEADING_DELTAS[h];
      const nx = uav.x + dx;
      const ny = uav.y + dy;
      if (!grid.isTraversable(nx, ny)) continue;
      const idx = grid.getIndex(nx, ny);
      if (grid.getCellByIndex(idx) === CellType.UNCOV_CROP && sectorOwner[idx] === uav.id) {
        uav.dfsStack.push(idx);
        return { x: nx, y: ny };
      }
    }

    while (uav.dfsStack.length > 0) {
      const topIdx = uav.dfsStack[uav.dfsStack.length - 1];
      const topPt = grid.getCoordinates(topIdx);
      let hasUnvisited = false;
      for (const [dx, dy] of HEADING_DELTAS) {
        const nx = topPt.x + dx;
        const ny = topPt.y + dy;
        if (grid.isTraversable(nx, ny)) {
          const nIdx = grid.getIndex(nx, ny);
          if (grid.getCellByIndex(nIdx) === CellType.UNCOV_CROP && sectorOwner[nIdx] === uav.id) {
            hasUnvisited = true;
            break;
          }
        }
      }
      if (hasUnvisited && (topPt.x !== uav.x || topPt.y !== uav.y)) {
        const bp = findWindTurnPathAStar(
          grid,
          { x: uav.x, y: uav.y },
          uav.heading,
          topPt,
          energyConfig,
          windConfig
        );
        if (bp && bp.path.length > 1) {
          uav.plannedPath = bp.path.slice(2);
          return bp.path[1];
        }
      }
      uav.dfsStack.pop();
    }

    const target =
      findClosestUncoveredCellBFS(grid, { x: uav.x, y: uav.y }, sectorOwner, uav.id) ??
      findClosestUncoveredCellBFS(grid, { x: uav.x, y: uav.y });
    if (!target) return null;

    const transit = findWindTurnPathAStar(
      grid,
      { x: uav.x, y: uav.y },
      uav.heading,
      target,
      energyConfig,
      windConfig
    );
    if (transit && transit.path.length > 1) {
      uav.dfsStack.push(grid.getIndex(target.x, target.y));
      uav.plannedPath = transit.path.slice(2);
      return transit.path[1];
    }
    return null;
  }

  // GREEDY_BASELINE
  for (let h = 0; h < 4; h++) {
    const [dx, dy] = HEADING_DELTAS[h];
    const nx = uav.x + dx;
    const ny = uav.y + dy;
    if (!grid.isTraversable(nx, ny)) continue;
    const idx = grid.getIndex(nx, ny);
    if (grid.getCellByIndex(idx) === CellType.UNCOV_CROP && dfsVisited[idx] === 0) {
      return { x: nx, y: ny };
    }
  }

  const target = findClosestUncoveredCellBFS(grid, { x: uav.x, y: uav.y });
  if (!target) return null;
  const bfsTransit = findShortestPathBFS(grid, { x: uav.x, y: uav.y }, target);
  if (bfsTransit && bfsTransit.length > 1) {
    uav.plannedPath = bfsTransit.slice(2);
    return bfsTransit[1];
  }
  return null;
}

function findClosestUncoveredCellBFS(
  grid: FieldGrid,
  start: Coordinates,
  sectorOwner?: Int8Array,
  uavId?: number
): Coordinates | null {
  const W = grid.width;
  const H = grid.height;
  const visited = new Uint8Array(TOTAL_CELLS);
  const queue = new Int16Array(TOTAL_CELLS * 2);
  let head = 0;
  let tail = 0;

  visited[grid.getIndex(start.x, start.y)] = 1;
  queue[tail++] = start.x;
  queue[tail++] = start.y;

  while (head < tail) {
    const cx = queue[head++];
    const cy = queue[head++];
    const cIdx = cy * W + cx;

    if (grid.getCellByIndex(cIdx) === CellType.UNCOV_CROP) {
      if (sectorOwner === undefined || uavId === undefined || sectorOwner[cIdx] === uavId) {
        return { x: cx, y: cy };
      }
    }

    for (const [dx, dy] of HEADING_DELTAS) {
      const nx = cx + dx;
      const ny = cy + dy;
      if (nx >= 0 && nx < W && ny >= 0 && ny < H) {
        const nIdx = ny * W + nx;
        if (visited[nIdx] === 0 && grid.isTraversable(nx, ny)) {
          visited[nIdx] = 1;
          queue[tail++] = nx;
          queue[tail++] = ny;
        }
      }
    }
  }

  return null;
}

function headingBetween(
  fx: number,
  fy: number,
  tx: number,
  ty: number,
  fallback: Heading
): Heading {
  const dx = tx - fx;
  const dy = ty - fy;
  if (dx === 0 && dy === -1) return 0;
  if (dx === 1 && dy === 0) return 1;
  if (dx === 0 && dy === 1) return 2;
  if (dx === -1 && dy === 0) return 3;
  return fallback;
}

function advanceUAV(
  grid: FieldGrid,
  uav: UAVRuntime,
  next: Coordinates,
  energyConfig: EnergyConfig,
  windConfig: WindConfig
): { sprayed: boolean; revisited: boolean } {
  const nextHeading = headingBetween(uav.x, uav.y, next.x, next.y, uav.heading);
  const turns = countTurns90(uav.heading, nextHeading);

  const idx = grid.getIndex(next.x, next.y);
  const cell = grid.getCellByIndex(idx);
  const sprayed = cell === CellType.UNCOV_CROP;
  const revisited = cell === CellType.TREATED_CROP;
  const demand = sprayed ? grid.getDemandByIndex(idx) : 0;

  const stepEnergy =
    energyConfig.moveEnergy * windMoveMultiplier(nextHeading, windConfig) +
    turns * energyConfig.turnEnergy +
    (sprayed ? energyConfig.sprayEnergy * demand : 0);

  uav.x = next.x;
  uav.y = next.y;
  uav.heading = nextHeading;
  uav.stepsTaken++;
  uav.turns90 += turns;
  uav.energyConsumed += stepEnergy;
  uav.battery = Math.max(0, uav.battery - stepEnergy);
  uav.fullTrail.push({ x: next.x, y: next.y });

  if (sprayed) {
    grid.setCellByIndex(idx, CellType.TREATED_CROP);
    uav.cellsSprayed++;
    uav.tank = Math.max(0, uav.tank - demand);
  }

  return { sprayed, revisited };
}

function snapshotUAV(uav: UAVRuntime, energyConfig: EnergyConfig): UAVSnapshot {
  return {
    id: uav.id,
    dockId: uav.dockId,
    name: uav.name,
    color: uav.color,
    position: { x: uav.x, y: uav.y },
    heading: uav.heading,
    battery: uav.battery,
    maxBattery: energyConfig.batteryCapacity,
    tank: uav.tank,
    maxTank: energyConfig.tankCapacity,
    status: uav.status,
    stepsTaken: uav.stepsTaken,
    turns90: uav.turns90,
    cellsSprayed: uav.cellsSprayed,
    energyConsumed: uav.energyConsumed,
    sorties: uav.sorties,
    hoverWaitTicks: uav.hoverWaitTicks,
    plannedPath: uav.plannedPath.map((p) => ({ ...p })),
  };
}

function createFrame(
  tick: number,
  uavs: UAVRuntime[],
  newlyTreatedIndices: number[],
  coveredCropCells: number,
  totalCropCells: number,
  energyConfig: EnergyConfig
): SimulationFrame {
  let totalEnergy = 0;
  let totalTurns90 = 0;
  let hoverWaitTicks = 0;
  const activeTrailIndices: number[] = [];

  for (const u of uavs) {
    totalEnergy += u.energyConsumed;
    totalTurns90 += u.turns90;
    hoverWaitTicks += u.hoverWaitTicks;
    activeTrailIndices.push(u.y * 40 + u.x);
  }

  return {
    tick,
    uavs: uavs.map((u) => snapshotUAV(u, energyConfig)),
    newlyTreatedIndices,
    activeTrailIndices,
    coveredCropCells,
    totalCropCells,
    totalEnergy,
    totalTurns90,
    hoverWaitTicks,
  };
}
