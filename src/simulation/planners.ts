/**
 * V5 Multi-UAV Coverage Path Planning Simulation Engine (CS3212 DAA).
 * Implements 6 finalized DAA paradigms under Wind Anisotropy, Terrain Slope Climb,
 * Payload-Mass Battery Coupling, Variable-Rate Canopy / Pest Hotspots,
 * Dock Pad Contention, Dynamic Fault / NFZ / Wind-Shift Events, and Live GCS Commands:
 *   1. GREEDY_BASELINE      : Uncoordinated nearest-frontier + BFS return
 *   2. BOUSTROPHEDON_SWEEP  : Adaptive crosswind/aspect Lawnmower + Dijkstra bypass
 *   3. ASTAR_BACKTRACK      : Wall-hugging degree-aware DFS + Wind/Slope State-Space A*
 *   4. DP_HELD_KARP         : Connected-Patch 0/1 Knapsack Sortie + Held-Karp Bitmask TSP DP
 *   5. PROPOSED_FLOW_STC_V3 : Edmonds-Karp flow balancing + crosswind STC + Contention Guard
 *   6. SA_2OPT_VRA          : Simulated Annealing 2-Opt multi-factor VRA contour optimizer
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
  computeDockPadWaitTicks,
} from './maxFlow';
import { buildHeldKarpClusterTour } from './dpSortie';
import {
  buildAdaptiveBoustrophedonTour,
  buildSA2OptVRATour,
  buildSTCSectorWaypoints,
} from './stc';
import { CellType, Coordinates, TOTAL_CELLS } from './types';
import {
  ALGORITHM_CATALOG,
  ALL_ALGORITHMS,
  BenchmarkComparisonRow,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  DockServicePhase,
  EnergyBreakdown,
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
  UavCommand,
  WindConfig,
  computeDockServiceBreakdown,
  computeExpectedDockServiceTicks,
  computeStepEnergyBreakdown,
  countTurns90,
  windMoveMultiplier,
} from './plannerTypes';

interface UAVRuntime {
  id: number;
  homeDockIndex: number;
  dockId: 'TL' | 'TR' | 'BL' | 'BR';
  name: string;
  color: string;
  x: number;
  y: number;
  heading: Heading;
  battery: number;
  tank: number;
  status: UAVStatus;
  dockServicePhase: DockServicePhase;
  rechargeTicksLeft: number;
  batteryTicksLeft: number;
  refillTicksLeft: number;
  primeTicksLeft: number;
  chargeStepPerTick: number;
  refillStepPerTick: number;
  chargeTicksSpent: number;
  refillTicksSpent: number;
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
  dockAssignments?: number[];
  energyConfig?: EnergyConfig;
  windConfig?: WindConfig;
  recordFrames?: boolean;
  maxTicks?: number;
  faultAtTick?: number;
  faultUavId?: number;
  dynamicNfz?: { tick: number; cells: Coordinates[] };
  uavCommands?: UavCommand[];
}

export function runCoverageMission(
  sourceGrid: FieldGrid,
  options: RunMissionOptions
): MissionResult {
  const startTime = performance.now();
  const algorithm = options.algorithm;
  const fleetSize: FleetSize = options.fleetSize ?? 4;
  const energyConfig = options.energyConfig ?? DEFAULT_ENERGY_CONFIG;
  let activeWind: WindConfig = { ...(options.windConfig ?? DEFAULT_WIND_CONFIG) };
  const recordFrames = options.recordFrames ?? true;
  const maxTicks = options.maxTicks ?? (fleetSize === 1 ? 6500 : 3000);

  const grid = sourceGrid.clone();
  const hubs = grid.getDockHubs();

  let totalCropCells = 0;
  let hotspotsTotal = 0;
  for (let i = 0; i < TOTAL_CELLS; i++) {
    if (grid.getCellByIndex(i) === CellType.UNCOV_CROP) {
      totalCropCells++;
      if (grid.getPriorityByIndex(i) > 1) hotspotsTotal++;
    }
  }

  let dockOracle = new DockEnergyOracle(grid, energyConfig, activeWind);
  const activeUavs = [0, 1, 2, 3].map((i) => i < fleetSize);
  const uavHomeDocks = [0, 1, 2, 3].map((i) =>
    Math.max(0, Math.min(hubs.length - 1, options.dockAssignments?.[i] ?? i))
  );

  const useFlowBalance = algorithm === 'PROPOSED_FLOW_STC_V3';

  let sectorOwner = useFlowBalance
    ? assignFlowBalancedSectors(grid, activeUavs, uavHomeDocks)
    : assignVoronoiSectors(grid, activeUavs, uavHomeDocks);

  const initialSectorOwner = new Int8Array(sectorOwner);
  const bottleneckIndices = recordFrames
    ? computeDockMinCutEdmondsKarp(grid).bottleneckCellIndices
    : [];

  const buildTourForUav = (
    uavIdx: number,
    startPos: Coordinates,
    wind: WindConfig
  ): Coordinates[] => {
    if (algorithm === 'PROPOSED_FLOW_STC_V3') {
      return buildSTCSectorWaypoints(grid, sectorOwner, uavIdx, startPos, wind);
    }
    if (algorithm === 'BOUSTROPHEDON_SWEEP') {
      return buildAdaptiveBoustrophedonTour(grid, sectorOwner, uavIdx, startPos, wind);
    }
    if (algorithm === 'DP_HELD_KARP') {
      return buildHeldKarpClusterTour(
        grid,
        sectorOwner,
        uavIdx,
        startPos,
        energyConfig,
        wind
      );
    }
    if (algorithm === 'SA_2OPT_VRA') {
      return buildSA2OptVRATour(grid, sectorOwner, uavIdx, startPos, energyConfig, wind);
    }
    return [];
  };

  const uavSlotNames = ['Alpha', 'Bravo', 'Charlie', 'Delta'];
  const uavSlotIds: ('TL' | 'TR' | 'BL' | 'BR')[] = ['TL', 'TR', 'BL', 'BR'];
  const uavs: UAVRuntime[] = [0, 1, 2, 3].slice(0, fleetSize).map((idx) => {
    const dockIdx = uavHomeDocks[idx];
    const hub = hubs[dockIdx] ?? hubs[0];
    const startPos = { ...hub.centerCoordinates };
    return {
      id: idx,
      homeDockIndex: dockIdx,
      dockId: hub.id,
      name: `UAV-${uavSlotNames[idx]}`,
      color: UAV_COLORS[uavSlotIds[idx]],
      x: startPos.x,
      y: startPos.y,
      heading: INITIAL_UAV_HEADINGS[hub.id],
      battery: energyConfig.batteryCapacity,
      tank: energyConfig.tankCapacity,
      status: totalCropCells === 0 ? 'COMPLETED' : 'COVERING',
      dockServicePhase: 'NONE',
      rechargeTicksLeft: 0,
      batteryTicksLeft: 0,
      refillTicksLeft: 0,
      primeTicksLeft: 0,
      chargeStepPerTick: 0,
      refillStepPerTick: 0,
      chargeTicksSpent: 0,
      refillTicksSpent: 0,
      targetDock: dockIdx,
      stepsTaken: 0,
      turns90: 0,
      cellsSprayed: 0,
      energyConsumed: 0,
      sorties: 1,
      hoverWaitTicks: 0,
      plannedPath: [],
      waypointQueue: buildTourForUav(idx, startPos, activeWind),
      waypointCursor: 0,
      dfsStack: [grid.getIndex(startPos.x, startPos.y)],
      fullTrail: [{ ...startPos }],
    };
  });

  let coveredCropCells = 0;
  let hotspotsCovered = 0;
  let revisitedSteps = 0;
  let conflictsResolved = 0;
  let hotspotLatencySum = 0;
  let hotspotSprayedCount = 0;
  let sprayDispensedUnits = 0;
  let driftLossUnits = 0;
  let weatherAbortTriggered = false;
  let weatherAbortTick: number | undefined = undefined;
  const energyBreakdown: EnergyBreakdown = {
    move: 0,
    wind: 0,
    turn: 0,
    slope: 0,
    payload: 0,
    spray: 0,
    hover: 0,
  };
  let tick = 0;
  const frames: SimulationFrame[] = [];

  if (recordFrames) {
    frames.push(
      createFrame(
        0,
        uavs,
        [],
        coveredCropCells,
        totalCropCells,
        hotspotsCovered,
        hotspotsTotal,
        sprayDispensedUnits,
        driftLossUnits,
        energyBreakdown,
        activeWind,
        energyConfig,
        grid
      )
    );
  }

  const dfsVisited = new Uint8Array(TOTAL_CELLS);
  for (const u of uavs) {
    dfsVisited[grid.getIndex(u.x, u.y)] = 1;
  }

  const safetyMargin = energyConfig.moveEnergy * 2.5 + energyConfig.turnEnergy * 2;

  const replanSurvivingTours = () => {
    sectorOwner = useFlowBalance
      ? assignFlowBalancedSectors(grid, activeUavs, uavHomeDocks)
      : assignVoronoiSectors(grid, activeUavs, uavHomeDocks);

    for (const u of uavs) {
      if (!activeUavs[u.id]) continue;
      u.waypointQueue = buildTourForUav(u.id, { x: u.x, y: u.y }, activeWind);
      u.waypointCursor = 0;
      u.plannedPath = [];
      if (u.status === 'COMPLETED') {
        u.status = 'COVERING';
      }
    }
  };

  const cmdMap = new Map<number, UavCommand[]>();
  if (options.uavCommands) {
    for (const cmd of options.uavCommands) {
      if (!cmdMap.has(cmd.tick)) cmdMap.set(cmd.tick, []);
      cmdMap.get(cmd.tick)!.push(cmd);
    }
  }

  const recordSprayOutcome = (
    idx: number,
    heading: Heading,
    stepStats: ReturnType<typeof advanceUAV>
  ) => {
    energyBreakdown.move += stepStats.breakdown.baseMove;
    energyBreakdown.wind += stepStats.breakdown.windDelta;
    energyBreakdown.turn += stepStats.breakdown.turnCost;
    energyBreakdown.slope += stepStats.breakdown.slopeCost;
    energyBreakdown.payload += stepStats.breakdown.payloadCost;
    energyBreakdown.spray += stepStats.breakdown.sprayCost;

    if (stepStats.sprayed) {
      coveredCropCells++;
      sprayDispensedUnits += stepStats.demand;
      // Crosswind flight keeps swath clean (8% base drift at 100% wind); head/tailwind increases drift (24%)
      // Ambient weather humidity/evaporation (driftMult) and tall-canopy release exposure modulate actual drift loss
      const isCrosswind =
        activeWind.windStrength > 0 &&
        (heading & 1) !== (activeWind.windDirection & 1);
      const weatherDriftMult = activeWind.driftMult ?? 1.0;
      const chmMeters = grid.getChmMetersByIndex(idx);
      const chmErr = Math.abs(grid.getChmErrorByIndex(idx));
      const canopyExposureMult =
        1 + (chmMeters > 0 ? chmMeters * 0.06 : grid.getCanopyHeightByIndex(idx) * 0.12);
      const nozzleClearanceMismatch = chmErr * 0.08;
      const baseWindFrac =
        activeWind.windStrength > 0
          ? activeWind.windStrength * (isCrosswind ? 0.08 : 0.24)
          : weatherDriftMult > 1.0
          ? 0.04 * (weatherDriftMult - 1.0)
          : 0;
      const driftFrac = Math.min(
        0.5,
        baseWindFrac * weatherDriftMult * canopyExposureMult + nozzleClearanceMismatch
      );
      driftLossUnits += stepStats.demand * driftFrac;

      if (grid.getPriorityByIndex(idx) > 1) {
        hotspotsCovered++;
        hotspotLatencySum += tick;
        hotspotSprayedCount++;
      }
    } else if (stepStats.revisited) {
      revisitedSteps++;
    }
  };

  const tryEnterDockRecharge = (uav: UAVRuntime, dockPadOccupied: number[]) => {
    const dockedAt = grid.getDockIndexAt(uav.x, uav.y);
    if (dockedAt >= 0) {
      uav.targetDock = dockedAt;
    }
    if (dockPadOccupied[uav.targetDock] >= energyConfig.dockPadCapacity) {
      const hoverCost = energyConfig.hoverEnergy * (activeWind.hoverMult ?? 1.0);
      uav.hoverWaitTicks++;
      uav.dockServicePhase = 'WAITING_PAD';
      uav.energyConsumed += hoverCost;
      uav.battery = Math.max(0, uav.battery - hoverCost);
      energyBreakdown.hover += hoverCost;
    } else {
      dockPadOccupied[uav.targetDock]++;
      const battUsed = Math.max(0, energyConfig.batteryCapacity - uav.battery);
      const tankUsed = Math.max(0, energyConfig.tankCapacity - uav.tank);
      const svc = computeDockServiceBreakdown(battUsed, tankUsed, energyConfig);
      uav.status = 'RECHARGING';
      uav.batteryTicksLeft = svc.batteryTicks;
      uav.refillTicksLeft = svc.refillTicks;
      uav.primeTicksLeft = svc.primeTicks;
      uav.rechargeTicksLeft = svc.totalServiceTicks;
      uav.chargeStepPerTick = svc.batteryTicks > 0 ? battUsed / svc.batteryTicks : 0;
      uav.refillStepPerTick = svc.refillTicks > 0 ? tankUsed / svc.refillTicks : 0;
      uav.dockServicePhase =
        svc.batteryTicks > 0 &&
        (energyConfig.dockServiceSequence === 'SEQUENTIAL' || svc.batteryTicks > svc.refillTicks)
          ? 'CHARGING_BATTERY'
          : svc.refillTicks > 0
          ? 'REFILLING_TANK'
          : 'TURNAROUND';
    }
  };

  while (coveredCropCells < totalCropCells && tick < maxTicks) {
    tick++;
    const newlyTreatedIndices: number[] = [];

    // 1. Dynamic Wind Shift Event
    if (
      activeWind.shiftAtTick !== undefined &&
      activeWind.shiftAtTick > 0 &&
      tick === activeWind.shiftAtTick
    ) {
      activeWind = {
        ...activeWind,
        windDirection: activeWind.shiftedDirection ?? (((activeWind.windDirection + 1) & 3) as Heading),
        windStrength: activeWind.shiftedStrength ?? Math.min(0.45, activeWind.windStrength + 0.15),
      };
      dockOracle = new DockEnergyOracle(grid, energyConfig, activeWind);
      replanSurvivingTours();
    }

    // 1b. Dynamic Storm Weather Safety Abort -> Fleet-wide RTL
    if (
      activeWind.abortOnStorm &&
      !weatherAbortTriggered &&
      activeWind.windStrength >= 0.45
    ) {
      weatherAbortTriggered = true;
      weatherAbortTick = tick;
      for (const u of uavs) {
        if (u.status === 'COVERING' || u.status === 'HOLDING') {
          u.status = 'RETURNING';
          u.plannedPath = [];
        }
      }
    }

    // 2. Dynamic UAV Fault Injection (Zero-restart dynamic re-partitioning)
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

    // 3. Dynamic Mid-Mission NFZ Obstacle Injection
    if (options.dynamicNfz && tick === options.dynamicNfz.tick) {
      let removedCrop = 0;
      let removedHotspots = 0;
      for (const pt of options.dynamicNfz.cells) {
        if (!grid.isDockZone(pt.x, pt.y) && grid.isInBounds(pt.x, pt.y)) {
          if (grid.getCell(pt.x, pt.y) === CellType.UNCOV_CROP) {
            removedCrop++;
            if (grid.getPriorityByIndex(grid.getIndex(pt.x, pt.y)) > 1) {
              removedHotspots++;
            }
          }
          grid.setCell(pt.x, pt.y, CellType.OBSTACLE);
        }
      }
      totalCropCells = Math.max(coveredCropCells, totalCropCells - removedCrop);
      hotspotsTotal = Math.max(hotspotsCovered, hotspotsTotal - removedHotspots);
      dockOracle = new DockEnergyOracle(grid, energyConfig, activeWind);
      replanSurvivingTours();
    }

    // 4. Live GCS Operator Commands
    const tickCmds = cmdMap.get(tick);
    if (tickCmds) {
      for (const cmd of tickCmds) {
        const u = uavs[cmd.uavId];
        if (!u || u.status === 'FAULTED') continue;
        if (cmd.type === 'FAULT') {
          activeUavs[u.id] = false;
          u.status = 'FAULTED';
          u.plannedPath = [];
          replanSurvivingTours();
        } else if (cmd.type === 'HOLD') {
          if (u.status === 'COVERING' || u.status === 'RETURNING') {
            u.status = 'HOLDING';
          }
        } else if (cmd.type === 'RESUME') {
          if (u.status === 'HOLDING') {
            u.status = 'COVERING';
          }
        } else if (cmd.type === 'RTL') {
          if (u.status !== 'RECHARGING') {
            u.status = 'RETURNING';
            u.plannedPath = [];
          }
        } else if (cmd.type === 'HOTSPOT_RUSH') {
          if (u.status !== 'RECHARGING' && u.tank > 0.05) {
            const target = findNearestHotspotBFS(grid, { x: u.x, y: u.y });
            if (target) {
              const rushPath = findWindTurnPathAStar(
                grid,
                { x: u.x, y: u.y },
                u.heading,
                target,
                energyConfig,
                activeWind,
                u.tank / Math.max(1, energyConfig.tankCapacity)
              );
              if (rushPath && rushPath.path.length > 1) {
                u.status = 'COVERING';
                u.plannedPath = rushPath.path.slice(1);
              }
            }
          }
        }
      }
    }

    // Track dock pad occupancy & conflict-free scheduled recharge intervals (Unit IV)
    const expectedDockTicks = computeExpectedDockServiceTicks(energyConfig);
    const dockIntervals: [number, number][][] = [[], [], [], []];
    const dockPadOccupied = [0, 0, 0, 0];
    for (const u of uavs) {
      if (u.status === 'RECHARGING') {
        dockPadOccupied[u.targetDock]++;
        dockIntervals[u.targetDock].push([tick, tick + Math.max(1, u.rechargeTicksLeft)]);
      } else if (u.status === 'RETURNING') {
        const eta = tick + u.plannedPath.length;
        dockIntervals[u.targetDock].push([eta, eta + expectedDockTicks]);
      }
    }

    const reservedNextCell = new Set<number>();
    for (const u of uavs) {
      if ((u.status === 'HOLDING' || u.status === 'COMPLETED') && !grid.isDockZone(u.x, u.y)) {
        reservedNextCell.add(grid.getIndex(u.x, u.y));
      }
    }

    for (const uav of uavs) {
      if (uav.status === 'COMPLETED' || uav.status === 'FAULTED') continue;

      if (uav.status === 'HOLDING') {
        uav.hoverWaitTicks++;
        uav.energyConsumed += energyConfig.hoverEnergy;
        uav.battery = Math.max(0, uav.battery - energyConfig.hoverEnergy);
        energyBreakdown.hover += energyConfig.hoverEnergy;
        continue;
      }

      if (uav.status === 'RECHARGING') {
        if (weatherAbortTriggered) {
          uav.status = 'COMPLETED';
          uav.dockServicePhase = 'NONE';
          continue;
        }
        const seq = energyConfig.dockServiceSequence ?? 'PARALLEL';
        if (seq === 'SEQUENTIAL') {
          if (uav.batteryTicksLeft > 0) {
            uav.batteryTicksLeft--;
            uav.chargeTicksSpent++;
            uav.battery = Math.min(energyConfig.batteryCapacity, uav.battery + uav.chargeStepPerTick);
            uav.dockServicePhase = 'CHARGING_BATTERY';
          } else if (uav.refillTicksLeft > 0) {
            uav.refillTicksLeft--;
            uav.refillTicksSpent++;
            uav.tank = Math.min(energyConfig.tankCapacity, uav.tank + uav.refillStepPerTick);
            uav.dockServicePhase = 'REFILLING_TANK';
          } else if (uav.primeTicksLeft > 0) {
            uav.primeTicksLeft--;
            uav.dockServicePhase = 'TURNAROUND';
          }
        } else {
          // PARALLEL: battery charge/swap and liquid pump run concurrently, followed by hose prime turnaround
          if (uav.batteryTicksLeft > 0 || uav.refillTicksLeft > 0) {
            if (uav.batteryTicksLeft > 0) {
              uav.batteryTicksLeft--;
              uav.chargeTicksSpent++;
              uav.battery = Math.min(energyConfig.batteryCapacity, uav.battery + uav.chargeStepPerTick);
            }
            if (uav.refillTicksLeft > 0) {
              uav.refillTicksLeft--;
              uav.refillTicksSpent++;
              uav.tank = Math.min(energyConfig.tankCapacity, uav.tank + uav.refillStepPerTick);
            }
            uav.dockServicePhase =
              uav.refillTicksLeft >= uav.batteryTicksLeft && uav.refillTicksLeft > 0
                ? 'REFILLING_TANK'
                : uav.batteryTicksLeft > 0
                ? 'CHARGING_BATTERY'
                : uav.primeTicksLeft > 0
                ? 'TURNAROUND'
                : 'NONE';
          } else if (uav.primeTicksLeft > 0) {
            uav.primeTicksLeft--;
            uav.dockServicePhase = 'TURNAROUND';
          }
        }

        uav.rechargeTicksLeft = Math.max(0, uav.rechargeTicksLeft - 1);
        if (uav.rechargeTicksLeft <= 0) {
          uav.battery = energyConfig.batteryCapacity;
          uav.tank = energyConfig.tankCapacity;
          uav.batteryTicksLeft = 0;
          uav.refillTicksLeft = 0;
          uav.primeTicksLeft = 0;
          uav.dockServicePhase = 'NONE';
          uav.sorties++;
          uav.status = 'COVERING';
          uav.plannedPath = [];
          if (algorithm === 'PROPOSED_FLOW_STC_V3') {
            uav.waypointQueue = buildTourForUav(uav.id, { x: uav.x, y: uav.y }, activeWind);
            uav.waypointCursor = 0;
          }
        }
        continue;
      }

      if (uav.status === 'RETURNING') {
        if (uav.plannedPath.length === 0) {
          if (grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
            if (weatherAbortTriggered) {
              uav.status = 'COMPLETED';
            } else {
              tryEnterDockRecharge(uav, dockPadOccupied);
            }
            continue;
          }
          const rp = computeReturnPath(grid, uav, algorithm, energyConfig, activeWind, dockIntervals, tick);
          if (rp.length > 1) {
            uav.plannedPath = rp.slice(1);
            const eta = tick + uav.plannedPath.length;
            dockIntervals[uav.targetDock].push([eta, eta + expectedDockTicks]);
          } else {
            uav.status = 'COMPLETED';
            if (!grid.isDockZone(uav.x, uav.y)) {
              reservedNextCell.add(grid.getIndex(uav.x, uav.y));
            }
            continue;
          }
        }

        const nextPt = uav.plannedPath[0];
        if (!grid.isTraversable(nextPt.x, nextPt.y)) {
          uav.plannedPath = [];
          if (!grid.isDockZone(uav.x, uav.y)) {
            reservedNextCell.add(grid.getIndex(uav.x, uav.y));
          }
          continue;
        }
        const nextIdx = grid.getIndex(nextPt.x, nextPt.y);

        if (!grid.isDockZone(nextPt.x, nextPt.y) && reservedNextCell.has(nextIdx)) {
          conflictsResolved++;
          if (!grid.isDockZone(uav.x, uav.y)) {
            reservedNextCell.add(grid.getIndex(uav.x, uav.y));
          }
          continue;
        }

        uav.plannedPath.shift();
        if (!grid.isDockZone(nextPt.x, nextPt.y)) reservedNextCell.add(nextIdx);

        const stepInfo = advanceUAV(grid, uav, nextPt, energyConfig, activeWind);
        dfsVisited[nextIdx] = 1;
        if (stepInfo.sprayed) newlyTreatedIndices.push(nextIdx);
        recordSprayOutcome(nextIdx, uav.heading, stepInfo);

        if (uav.plannedPath.length === 0 || grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
          uav.plannedPath = [];
          if (weatherAbortTriggered && grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
            uav.status = 'COMPLETED';
          } else {
            tryEnterDockRecharge(uav, dockPadOccupied);
          }
        }
        continue;
      }

      // COVERING state
      const tankRatio = uav.tank / Math.max(1, energyConfig.tankCapacity);
      const minReturnEnergy = dockOracle.getMinReturnEnergy(uav.x, uav.y, uav.heading, tankRatio);
      if (uav.tank <= 0.05 || uav.battery <= minReturnEnergy + safetyMargin) {
        if (grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
          tryEnterDockRecharge(uav, dockPadOccupied);
          continue;
        }
        const rp = computeReturnPath(grid, uav, algorithm, energyConfig, activeWind, dockIntervals, tick);
        if (rp.length > 1) {
          uav.status = 'RETURNING';
          uav.plannedPath = rp.slice(1);
          const eta = tick + uav.plannedPath.length;
          dockIntervals[uav.targetDock].push([eta, eta + expectedDockTicks]);
          const firstStep = uav.plannedPath.shift()!;
          const firstIdx = grid.getIndex(firstStep.x, firstStep.y);
          if (!grid.isDockZone(firstStep.x, firstStep.y) && reservedNextCell.has(firstIdx)) {
            uav.plannedPath.unshift(firstStep);
            conflictsResolved++;
            if (!grid.isDockZone(uav.x, uav.y)) {
              reservedNextCell.add(grid.getIndex(uav.x, uav.y));
            }
            continue;
          }
          if (!grid.isDockZone(firstStep.x, firstStep.y)) reservedNextCell.add(firstIdx);
          const stepInfo = advanceUAV(grid, uav, firstStep, energyConfig, activeWind);
          dfsVisited[firstIdx] = 1;
          if (stepInfo.sprayed) newlyTreatedIndices.push(firstIdx);
          recordSprayOutcome(firstIdx, uav.heading, stepInfo);

          if (grid.getCell(uav.x, uav.y) === CellType.DOCKING_HUB) {
            uav.plannedPath = [];
            tryEnterDockRecharge(uav, dockPadOccupied);
          }
          continue;
        }
      }

      const prevCursor = uav.waypointCursor;
      const prevDfsLen = uav.dfsStack.length;
      const prevPlannedPath = [...uav.plannedPath];
      const nextStep = selectNextCoverageStep(
        grid,
        uav,
        algorithm,
        sectorOwner,
        dfsVisited,
        energyConfig,
        activeWind
      );

      if (!nextStep) {
        uav.status = 'COMPLETED';
        if (!grid.isDockZone(uav.x, uav.y)) {
          reservedNextCell.add(grid.getIndex(uav.x, uav.y));
        }
        continue;
      }

      const nextIdx = grid.getIndex(nextStep.x, nextStep.y);
      const nextHeading = headingBetween(uav.x, uav.y, nextStep.x, nextStep.y, uav.heading);
      const turns = countTurns90(uav.heading, nextHeading);
      const sprayDemand =
        grid.getCellByIndex(nextIdx) === CellType.UNCOV_CROP
          ? Math.max(0.5, grid.getDosageByIndex(nextIdx))
          : 0;
      const stepEval = computeStepEnergyBreakdown(
        grid.getFlightElevation(uav.x, uav.y),
        grid.getFlightElevationByIndex(nextIdx),
        turns,
        nextHeading,
        tankRatio,
        sprayDemand,
        energyConfig,
        activeWind
      );
      const postStepTankRatio = Math.max(0, (uav.tank - sprayDemand) / Math.max(1, energyConfig.tankCapacity));
      const postStepReturn = dockOracle.getMinReturnEnergy(
        nextStep.x,
        nextStep.y,
        nextHeading,
        postStepTankRatio
      );

      if (
        grid.getCell(uav.x, uav.y) !== CellType.DOCKING_HUB &&
        uav.battery - stepEval.total < postStepReturn + energyConfig.turnEnergy
      ) {
        const lastQueued =
          uav.waypointCursor > 0 ? uav.waypointQueue[uav.waypointCursor - 1] : undefined;
        const prevTail = prevPlannedPath[prevPlannedPath.length - 1];
        if (uav.waypointCursor > prevCursor) {
          uav.waypointCursor = prevCursor;
        } else if (
          prevTail &&
          lastQueued &&
          lastQueued.x === prevTail.x &&
          lastQueued.y === prevTail.y
        ) {
          uav.waypointCursor = Math.max(0, uav.waypointCursor - 1);
        }
        uav.dfsStack.length = prevDfsLen;

        const rp = computeReturnPath(grid, uav, algorithm, energyConfig, activeWind, dockIntervals, tick);
        if (rp.length > 1) {
          uav.status = 'RETURNING';
          uav.plannedPath = rp.slice(1);
          const eta = tick + uav.plannedPath.length;
          dockIntervals[uav.targetDock].push([eta, eta + expectedDockTicks]);
          if (!grid.isDockZone(uav.x, uav.y)) {
            reservedNextCell.add(grid.getIndex(uav.x, uav.y));
          }
          continue;
        }
      }

      if (!grid.isDockZone(nextStep.x, nextStep.y) && reservedNextCell.has(nextIdx)) {
        conflictsResolved++;
        uav.plannedPath.unshift(nextStep);
        if (!grid.isDockZone(uav.x, uav.y)) {
          reservedNextCell.add(grid.getIndex(uav.x, uav.y));
        }
        continue;
      }

      if (!grid.isDockZone(nextStep.x, nextStep.y)) reservedNextCell.add(nextIdx);

      const stepInfo = advanceUAV(grid, uav, nextStep, energyConfig, activeWind);
      dfsVisited[nextIdx] = 1;
      if (stepInfo.sprayed) newlyTreatedIndices.push(nextIdx);
      recordSprayOutcome(nextIdx, uav.heading, stepInfo);
    }

    if (recordFrames) {
      frames.push(
        createFrame(
          tick,
          uavs,
          newlyTreatedIndices,
          coveredCropCells,
          totalCropCells,
          hotspotsCovered,
          hotspotsTotal,
          sprayDispensedUnits,
          driftLossUnits,
          energyBreakdown,
          activeWind,
          energyConfig,
          grid
        )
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
    last.uavs = uavs.map((u) => snapshotUAV(u, energyConfig, grid));
  }

  const totalEnergy = uavs.reduce((sum, u) => sum + u.energyConsumed, 0);
  const totalSteps = uavs.reduce((sum, u) => sum + u.stepsTaken, 0);
  const totalTurns90 = uavs.reduce((sum, u) => sum + u.turns90, 0);
  const sortiesCount = uavs.reduce((sum, u) => sum + u.sorties, 0);
  const hoverWaitTicks = uavs.reduce((sum, u) => sum + u.hoverWaitTicks, 0);
  const totalChargeTicks = uavs.reduce((sum, u) => sum + u.chargeTicksSpent, 0);
  const totalRefillTicks = uavs.reduce((sum, u) => sum + u.refillTicksSpent, 0);
  const secPerTick = energyConfig.secondsPerTick ?? 2.0;
  const flightTimeSec = Number((totalSteps * secPerTick).toFixed(1));
  const batteryChargeTimeSec = Number((totalChargeTicks * secPerTick).toFixed(1));
  const tankRefillTimeSec = Number((totalRefillTicks * secPerTick).toFixed(1));
  const hoverWaitTimeSec = Number((hoverWaitTicks * secPerTick).toFixed(1));
  const totalMissionTimeSec = Number((tick * secPerTick).toFixed(1));
  const computeTimeMs = performance.now() - startTime;
  const sprayEfficiencyPercent =
    sprayDispensedUnits > 0
      ? Math.max(0, ((sprayDispensedUnits - driftLossUnits) / sprayDispensedUnits) * 100)
      : 100;

  return {
    metrics: {
      algorithm,
      label: ALGORITHM_CATALOG[algorithm].shortName,
      totalCropCells,
      coveredCropCells,
      coveragePercent: totalCropCells > 0 ? (coveredCropCells / totalCropCells) * 100 : 100,
      hotspotsTotal,
      hotspotsCovered,
      totalEnergy,
      energyBreakdown: { ...energyBreakdown },
      sprayDispensedUnits,
      driftLossUnits,
      sprayEfficiencyPercent,
      totalSteps,
      totalTurns90,
      revisitedSteps,
      revisitPercent: totalSteps > 0 ? (revisitedSteps / totalSteps) * 100 : 0,
      hoverWaitTicks,
      avgHotspotLatency: hotspotSprayedCount > 0 ? hotspotLatencySum / hotspotSprayedCount : 0,
      sortiesCount,
      makespanTicks: tick,
      flightTimeSec,
      batteryChargeTimeSec,
      tankRefillTimeSec,
      hoverWaitTimeSec,
      totalMissionTimeSec,
      totalChargeTicks,
      totalRefillTicks,
      conflictsResolved,
      computeTimeMs,
      isComplete: coveredCropCells >= totalCropCells,
      weatherAbortTriggered,
      weatherAbortTick,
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
  selectedAlgorithms: PlannerAlgorithm[] = [...ALL_ALGORITHMS],
  fleetSize: FleetSize = 4,
  dockAssignments?: number[]
): BenchmarkComparisonRow[] {
  const baselineMetrics = runCoverageMission(grid, {
    algorithm: 'GREEDY_BASELINE',
    fleetSize,
    dockAssignments,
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
            dockAssignments,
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
  dockIntervals: readonly (readonly [number, number][])[],
  currentTick: number
): Coordinates[] {
  if (algorithm === 'GREEDY_BASELINE') {
    const hubs = grid.getDockHubs();
    const homeIdx = uav.homeDockIndex;
    const home = hubs[homeIdx]?.centerCoordinates ?? hubs[0].centerCoordinates;
    uav.targetDock = homeIdx;
    return findShortestPathBFS(grid, { x: uav.x, y: uav.y }, home) ?? [];
  }

  const tankRatio = uav.tank / Math.max(1, energyConfig.tankCapacity);
  if (algorithm === 'PROPOSED_FLOW_STC_V3') {
    const hubs = grid.getDockHubs();
    let bestPath: Coordinates[] = [];
    let bestDock = uav.targetDock;
    let bestScore = Number.POSITIVE_INFINITY;
    for (let d = 0; d < hubs.length; d++) {
      const res = findWindTurnPathAStar(
        grid,
        { x: uav.x, y: uav.y },
        uav.heading,
        hubs[d].centerCoordinates,
        energyConfig,
        windConfig,
        tankRatio
      );
      if (!res) continue;
      const eta = currentTick + res.steps;
      const waitTicks = computeDockPadWaitTicks(
        dockIntervals,
        d,
        eta,
        energyConfig.dockPadCapacity
      );
      const score = res.energyCost + waitTicks * energyConfig.hoverEnergy * 2.0;
      if (score < bestScore) {
        bestScore = score;
        bestPath = res.path;
        bestDock = d;
      }
    }
    if (bestPath.length > 0) {
      uav.targetDock = bestDock;
      return bestPath;
    }
    return [];
  }

  const best = findBestDockPathAStar(
    grid,
    { x: uav.x, y: uav.y },
    uav.heading,
    energyConfig,
    windConfig,
    undefined,
    tankRatio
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
    const manh = Math.abs(next.x - uav.x) + Math.abs(next.y - uav.y);
    if (manh === 1 && grid.isTraversable(next.x, next.y)) {
      return next;
    }
    // Path broken by dynamic NFZ: clear remainder and re-acquire target cleanly
    uav.plannedPath = [];
    break;
  }

  const tankRatio = uav.tank / Math.max(1, energyConfig.tankCapacity);

  if (
    algorithm === 'PROPOSED_FLOW_STC_V3' ||
    algorithm === 'BOUSTROPHEDON_SWEEP' ||
    algorithm === 'DP_HELD_KARP' ||
    algorithm === 'SA_2OPT_VRA'
  ) {
    while (uav.waypointCursor < uav.waypointQueue.length) {
      const target = uav.waypointQueue[uav.waypointCursor];
      if (grid.getCell(target.x, target.y) === CellType.UNCOV_CROP) {
        const dist = Math.abs(target.x - uav.x) + Math.abs(target.y - uav.y);
        if (dist === 1) {
          uav.waypointCursor++;
          return target;
        }
        const transit = findWindTurnPathAStar(
          grid,
          { x: uav.x, y: uav.y },
          uav.heading,
          target,
          energyConfig,
          windConfig,
          tankRatio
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
    const transit = findWindTurnPathAStar(
      grid,
      { x: uav.x, y: uav.y },
      uav.heading,
      stolen,
      energyConfig,
      windConfig,
      tankRatio
    )?.path ?? null;
    if (transit && transit.length > 1) {
      uav.plannedPath = transit.slice(2);
      return transit[1];
    }
    return null;
  }

  if (algorithm === 'ASTAR_BACKTRACK') {
    // Wall-hugging, degree-aware DFS + Wind/Slope A* frontier escape:
    // Score uncovered neighbors in sector by: fewer uncovered neighbors (wall-hugging/Warnsdorff),
    // straight-ahead heading continuity, and wind/slope step cost.
    const candidates: { pt: Coordinates; score: number }[] = [];
    const curElev = grid.getFlightElevation(uav.x, uav.y);

    for (let nh = 0; nh < 4; nh++) {
      const [dx, dy] = HEADING_DELTAS[nh];
      const nx = uav.x + dx;
      const ny = uav.y + dy;
      if (!grid.isTraversable(nx, ny)) continue;
      const idx = grid.getIndex(nx, ny);
      if (grid.getCellByIndex(idx) === CellType.UNCOV_CROP && sectorOwner[idx] === uav.id) {
        // Count remaining uncovered neighbors around (nx, ny)
        let deg = 0;
        for (const [adx, ady] of HEADING_DELTAS) {
          const ax = nx + adx;
          const ay = ny + ady;
          if (grid.isTraversable(ax, ay)) {
            const aIdx = grid.getIndex(ax, ay);
            if (grid.getCellByIndex(aIdx) === CellType.UNCOV_CROP && sectorOwner[aIdx] === uav.id) {
              deg++;
            }
          }
        }
        const turns = countTurns90(uav.heading, nh as Heading);
        const dz = Math.max(0, grid.getFlightElevationByIndex(idx) - curElev);
        // Strongly preserve straight corridor flow (turns * 2.4) while using Warnsdorff degree
        // to hug walls/alcoves before open spaces
        const score =
          turns * 2.4 +
          deg * 0.7 +
          windMoveMultiplier(nh as Heading, windConfig) * 0.35 +
          dz * 0.3;
        candidates.push({ pt: { x: nx, y: ny }, score });
      }
    }

    if (candidates.length > 0) {
      candidates.sort((a, b) => a.score - b.score);
      const chosen = candidates[0].pt;
      uav.dfsStack.push(grid.getIndex(chosen.x, chosen.y));
      return chosen;
    }

    // Prefer closest uncovered cell in sector via BFS + Wind/Slope A* transit
    // (avoids walking back across long already-sprayed DFS trails in mazes)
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
      windConfig,
      tankRatio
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

function findNearestHotspotBFS(
  grid: FieldGrid,
  start: Coordinates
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

    if (
      grid.getCellByIndex(cIdx) === CellType.UNCOV_CROP &&
      grid.getPriorityByIndex(cIdx) > 1
    ) {
      return { x: cx, y: cy };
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
): {
  sprayed: boolean;
  revisited: boolean;
  demand: number;
  breakdown: ReturnType<typeof computeStepEnergyBreakdown>;
} {
  const nextHeading = headingBetween(uav.x, uav.y, next.x, next.y, uav.heading);
  const turns = countTurns90(uav.heading, nextHeading);

  const idx = grid.getIndex(next.x, next.y);
  const cell = grid.getCellByIndex(idx);
  const sprayed = cell === CellType.UNCOV_CROP;
  const revisited = cell === CellType.TREATED_CROP;
  const demand = sprayed ? Math.max(0.5, grid.getDosageByIndex(idx)) : 0;

  const tankRatio = uav.tank / Math.max(1, energyConfig.tankCapacity);
  const breakdown = computeStepEnergyBreakdown(
    grid.getFlightElevation(uav.x, uav.y),
    grid.getFlightElevationByIndex(idx),
    turns,
    nextHeading,
    tankRatio,
    demand,
    energyConfig,
    windConfig
  );

  uav.x = next.x;
  uav.y = next.y;
  uav.heading = nextHeading;
  uav.stepsTaken++;
  uav.turns90 += turns;
  uav.energyConsumed += breakdown.total;
  uav.battery = Math.max(0, uav.battery - breakdown.total);
  uav.fullTrail.push({ x: next.x, y: next.y });

  if (sprayed) {
    grid.setCellByIndex(idx, CellType.TREATED_CROP);
    uav.cellsSprayed++;
    uav.tank = Math.max(0, uav.tank - demand);
  }

  return { sprayed, revisited, demand, breakdown };
}

function snapshotUAV(
  uav: UAVRuntime,
  energyConfig: EnergyConfig,
  grid: FieldGrid
): UAVSnapshot {
  return {
    id: uav.id,
    dockId: uav.dockId,
    name: uav.name,
    color: uav.color,
    position: { x: uav.x, y: uav.y },
    heading: uav.heading,
    elevation: grid.getElevation(uav.x, uav.y),
    battery: uav.battery,
    maxBattery: energyConfig.batteryCapacity,
    tank: uav.tank,
    maxTank: energyConfig.tankCapacity,
    status: uav.status,
    dockServicePhase: uav.dockServicePhase,
    rechargeTicksLeft: uav.rechargeTicksLeft,
    batteryServiceTicks: uav.batteryTicksLeft,
    tankRefillTicks: uav.refillTicksLeft,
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
  hotspotsCovered: number,
  hotspotsTotal: number,
  sprayDispensedUnits: number,
  driftLossUnits: number,
  energyBreakdown: EnergyBreakdown,
  activeWind: WindConfig,
  energyConfig: EnergyConfig,
  grid: FieldGrid
): SimulationFrame {
  return {
    tick,
    uavs: uavs.map((u) => snapshotUAV(u, energyConfig, grid)),
    newlyTreatedIndices,
    activeTrailIndices: [],
    coveredCropCells,
    totalCropCells,
    hotspotsCovered,
    hotspotsTotal,
    sprayDispensedUnits,
    driftLossUnits,
    totalEnergy: uavs.reduce((s, u) => s + u.energyConsumed, 0),
    totalTurns90: uavs.reduce((s, u) => s + u.turns90, 0),
    hoverWaitTicks: uavs.reduce((s, u) => s + u.hoverWaitTicks, 0),
    energyBreakdown: { ...energyBreakdown },
    activeWind: {
      windDirection: activeWind.windDirection,
      windStrength: activeWind.windStrength,
    },
  };
}
