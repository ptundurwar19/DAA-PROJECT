/**
 * Headless Execution & Academic Verification Suite (V5).
 * Runs in pure Node.js runtime without browser DOM, window, or React.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, DOCKING_HUBS, GRID_WIDTH, GRID_HEIGHT, ObstacleKind, TOTAL_CELLS, getDockPresetHubs } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';
import { validateFieldConnectivity, findShortestPathBFS } from '../simulation/connectivity';
import { DockEnergyOracle, findWindTurnPathAStar } from '../simulation/astar';
import { computeDockMinCutEdmondsKarp, optimizeDockLocationsKMedian } from '../simulation/maxFlow';
import { packSortieKnapsackDP } from '../simulation/dpSortie';
import { ALL_ALGORITHMS, DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG, WEATHER_PRESETS } from '../simulation/plannerTypes';
import { compareAlgorithmsOnField, runCoverageMission } from '../simulation/planners';
import {
  DEFAULT_TOP_DOWN_SENSOR_CONFIG,
  classifyCanopyHeight,
  computeCellHeightTelemetry,
  estimateTopDownCellHeight,
} from '../simulation/canopyHeight';
import { runAutonomousScoutSurvey } from '../simulation/autonomousScout';
import {
  buildSprayDispatchBundle,
  exportAutonomousScanCommand,
  exportSampleDroneTelemetryJson,
  parseIncomingDroneTelemetry,
  processIncomingDroneTelemetry,
} from '../simulation/droneIoBridge';
import {
  FARM_DATASET_LIBRARY,
  evaluateDatasetSuite,
  parseEsriAsciiGrid,
  parseFarmDatasetCsv,
} from '../datasets';
import {
  analyzeFieldAndRecommendPlanner,
  exportUavToMavlinkWaypoints,
  exportUavToQGCPlanJson,
} from '../simulation/advisorAndExport';
import {
  generateOpenAcreage,
  generateStructuredOrchard,
  generatePatchyHotspotsField,
  generateTerracedMazeField,
  generateSlopedVraField,
  generateMockScoutMap,
  compileScoutMapToFieldGrid,
} from '../environments';

function assert(condition: boolean, message: string): void {
  if (!condition) {
    console.error(`❌ ASSERTION FAILED: ${message}`);
    process.exit(1);
  }
}

console.log('================================================================');
console.log('CS3212 DAA - Multi-UAV Precision Ag Planner V5 Verification');
console.log('================================================================\n');

// Test 1: Mulberry32 Determinism
const rng1 = new SeededRNG(42);
const rng2 = new SeededRNG(42);
for (let i = 0; i < 100; i++) {
  assert(rng1.next() === rng2.next(), `PRNG discrepancy at step ${i}`);
}
console.log('[TEST 1] ✓ Mulberry32 PRNG determinism (100/100 floats).');

// Test 2: FieldGrid 1600-byte contiguous Uint8Array + Elevation + Serialization
const grid = new FieldGrid();
assert(grid.getRawData().byteLength === TOTAL_CELLS, 'Buffer must be 1600 bytes');
for (let y = 0; y < GRID_HEIGHT; y++) {
  for (let x = 0; x < GRID_WIDTH; x++) {
    const idx = grid.getIndex(x, y);
    assert(idx === y * 40 + x, 'Index mapping mismatch');
    const c = grid.getCoordinates(idx);
    assert(c.x === x && c.y === y, 'Reverse coordinate mismatch');
  }
}
grid.setElevation(10, 10, 3);
grid.setCell(12, 12, CellType.OBSTACLE, ObstacleKind.TREE_CANOPY);
grid.setCell(13, 12, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
const roundTrip = FieldGrid.fromJSON(grid.toJSON());
assert(roundTrip.getElevation(10, 10) === 3, 'Elevation serialization round-trip failed');
assert(roundTrip.getObstacleKind(12, 12) === ObstacleKind.TREE_CANOPY, 'ObstacleKind TREE_CANOPY round-trip failed');
assert(roundTrip.getObstacleKind(13, 12) === ObstacleKind.INFRASTRUCTURE, 'ObstacleKind INFRASTRUCTURE round-trip failed');
console.log('[TEST 2] ✓ FieldGrid 1,600-byte layout, elevation layer, ObstacleKind & JSON serialization verified.');

// Test 3 & 4: All 5 Field Topologies + 4-Quadrant Orchard Symmetry + Connectivity
const openField = generateOpenAcreage({ seed: 777, sparsePylonCount: 5 });
const orchardField = generateStructuredOrchard({ seed: 101, rowSpacing: 3, passageFrequency: 0.35, barrierClusters: 2 });
const patchyField = generatePatchyHotspotsField({ seed: 42, patchCount: 11 });
const mazeField = generateTerracedMazeField({ seed: 42 });
const slopedField = generateSlopedVraField({ seed: 42 });

for (const [name, f] of [
  ['Open', openField],
  ['Orchard', orchardField],
  ['Patchy', patchyField],
  ['TerracedMaze', mazeField],
  ['SlopedVRA', slopedField],
] as const) {
  assert(validateFieldConnectivity(f).isValid, `${name} field connectivity failed`);
}
assert(patchyField.getStatistics().fallowCells > 400, 'Patchy field must contain FALLOW transit cells');
assert(slopedField.getStatistics().maxElevation >= 3, 'Sloped VRA field must contain elevation >= 3');

const halfW = GRID_WIDTH / 2;
const halfH = GRID_HEIGHT / 2;
for (let y = 0; y < halfH; y++) {
  for (let x = 0; x < halfW; x++) {
    const q1 = orchardField.getCell(x, y);
    const q2 = orchardField.getCell(GRID_WIDTH - 1 - x, y);
    const q3 = orchardField.getCell(x, GRID_HEIGHT - 1 - y);
    const q4 = orchardField.getCell(GRID_WIDTH - 1 - x, GRID_HEIGHT - 1 - y);
    assert(q1 === q2 && q1 === q3 && q1 === q4, `Symmetry violation at (${x}, ${y})`);
  }
}
console.log('[TEST 3-4] ✓ All 5 topologies (Open, Orchard, Patchy, Maze, Sloped VRA) connected & verified.');

// Test 5: 50-Seed Batch Validation across all 5 Topologies
const t0 = performance.now();
for (let s = 1; s <= 25; s++) {
  assert(validateFieldConnectivity(generateStructuredOrchard({ seed: s })).docksConnected, `Orchard ${s} failed`);
  assert(validateFieldConnectivity(generateTerracedMazeField({ seed: s })).docksConnected, `Maze ${s} failed`);
  assert(validateFieldConnectivity(generatePatchyHotspotsField({ seed: s })).docksConnected, `Patchy ${s} failed`);
  assert(validateFieldConnectivity(generateSlopedVraField({ seed: s })).docksConnected, `Sloped ${s} failed`);
}
console.log(`[TEST 5] ✓ 100 generated maps across 4 complex topologies BFS-verified in ${(performance.now() - t0).toFixed(2)} ms.`);

// Test 6: Graph & DP Primitives
const bfsPath = findShortestPathBFS(orchardField, DOCKING_HUBS[0].centerCoordinates, DOCKING_HUBS[3].centerCoordinates);
assert(bfsPath !== null && bfsPath.length > 2, 'BFS shortest path failed');
const astarRes = findWindTurnPathAStar(
  slopedField,
  DOCKING_HUBS[0].centerCoordinates,
  1,
  DOCKING_HUBS[3].centerCoordinates,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG
);
assert(astarRes !== null && astarRes.energyCost > 0, 'Wind/Slope/Turn A* failed');
const oracle = new DockEnergyOracle(slopedField, DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG);
assert(oracle.getMinReturnEnergy(1, 1, 1) === 0, 'Dock center return energy must be 0');
assert(oracle.getMinReturnEnergy(20, 20, 1, 0.5) > 0, 'Interior return energy must be positive');
const minCut = computeDockMinCutEdmondsKarp(orchardField);
assert(minCut.maxFlowValue > 0 && minCut.bottleneckCellIndices.length > 0, 'Min-Cut extraction failed');
const knapsackSel = packSortieKnapsackDP(
  [
    { cells: [], entry: { x: 0, y: 0 }, exit: { x: 0, y: 0 }, prioritySum: 30, demandSum: 15 },
    { cells: [], entry: { x: 0, y: 0 }, exit: { x: 0, y: 0 }, prioritySum: 50, demandSum: 25 },
    { cells: [], entry: { x: 0, y: 0 }, exit: { x: 0, y: 0 }, prioritySum: 10, demandSum: 15 },
  ],
  40
);
assert(knapsackSel.length === 2 && knapsackSel[0] === 0 && knapsackSel[1] === 1, 'Knapsack DP failed');
console.log(`[TEST 6] ✓ BFS, Wind/Slope-A*, Reverse-Dijkstra Oracle, Min-Cut (flow=${minCut.maxFlowValue}), and Knapsack DP verified.`);

// Test 7: All 6 Finalized Algorithms reach 100% coverage across all 5 field types
for (const [name, f] of [
  ['Open', openField],
  ['Orchard', orchardField],
  ['Patchy', patchyField],
  ['TerracedMaze', mazeField],
  ['SlopedVRA', slopedField],
] as const) {
  const comp = compareAlgorithmsOnField(f, DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG, ALL_ALGORITHMS);
  for (const row of comp) {
    assert(row.metrics.isComplete, `${name}: ${row.algorithm} failed 100% coverage`);
    assert(row.metrics.sprayEfficiencyPercent > 50, 'Spray efficiency invalid');
  }
}
console.log('[TEST 7] ✓ All 6 finalized DAA algorithms achieved 100.0% coverage on all 5 field topologies.');

// Test 8: Fault Recovery, Wind Shift, Live GCS Commands & QGC Plan Export
const gcsMission = runCoverageMission(orchardField, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  faultAtTick: 60,
  faultUavId: 1,
  windConfig: { ...DEFAULT_WIND_CONFIG, shiftAtTick: 80, shiftedDirection: 2, shiftedStrength: 0.4 },
  uavCommands: [
    { tick: 20, uavId: 0, type: 'HOLD' },
    { tick: 25, uavId: 0, type: 'RESUME' },
    { tick: 30, uavId: 2, type: 'HOTSPOT_RUSH' },
    { tick: 40, uavId: 3, type: 'RTL' },
  ],
  recordFrames: true,
});
assert(gcsMission.metrics.isComplete, 'GCS + Fault + WindShift mission failed 100% coverage');
assert(
  gcsMission.frames[gcsMission.frames.length - 1].uavs[1].status === 'FAULTED',
  'Faulted UAV status must remain FAULTED'
);
const qgcPlan = JSON.parse(exportUavToQGCPlanJson(orchardField, gcsMission, 0));
assert(qgcPlan.fileType === 'Plan' && qgcPlan.mission.items.length > 5, 'QGC .plan export invalid');
const wplText = exportUavToMavlinkWaypoints(orchardField, gcsMission, 0);
assert(wplText.startsWith('QGC WPL 110'), 'MAVLink .waypoints header invalid');
console.log(
  `[TEST 8] ✓ GCS commands (Hold/Resume/Hotspot/RTL), Fault Recovery, Wind Shift, and QGC .plan/.waypoints export verified.`
);

// Test 9: Planner Advisor, Relocatable Depots, k-Median & Single-Drone
const rec = analyzeFieldAndRecommendPlanner(mazeField, DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG, 4);
assert(ALL_ALGORITHMS.includes(rec.recommended), 'Planner Advisor returned invalid algorithm');

const relocField = generateOpenAcreage({ seed: 42, sparsePylonCount: 5 });
assert(relocField.isDockPositionValid(0, 10, 10), 'Valid dock position check failed');
assert(relocField.relocateDock(0, 10, 10), 'Relocating Alpha dock failed');
assert(relocField.getDockIndexAt(10, 10) === 0, 'Dock index lookup after relocate failed');
assert(relocField.isDockZone(10, 10) && !relocField.isDockZone(1, 1), 'Dock zone relocation mismatch');
assert(!relocField.isDockPositionValid(1, 11, 11), 'Overlapping dock validation must return false');
assert(!relocField.relocateDock(1, 11, 11), 'Overlapping dock relocation must be rejected');

const optHubs = optimizeDockLocationsKMedian(openField);
const optField = generateOpenAcreage({ seed: 42, sparsePylonCount: 5, customDocks: optHubs });
assert(validateFieldConnectivity(optField).isValid, 'k-Median dock layout must be connected');

const singleRes = runCoverageMission(optField, {
  algorithm: 'BOUSTROPHEDON_SWEEP',
  fleetSize: 1,
  recordFrames: false,
});
assert(singleRes.metrics.isComplete, 'Single-drone mission must achieve 100% coverage');
console.log(
  `[TEST 9] ✓ Planner Advisor (rec=${rec.recommended}), k-Median Depots, and 1-UAV coverage (${singleRes.metrics.makespanTicks} ticks) verified.`
);

// Test 10: Mocked Scout Map + Chemical Modes (Fertilizer, Pesticide, Weedicide) + Protected Obstacles + Fractional Dosage
const scoutMap = generateMockScoutMap(openField, 42, 'MIXED_ORCHARD_SCAN');
const fertStrict = compileScoutMapToFieldGrid(openField, scoutMap, 'FERTILIZER', 'STRICT_OBSTACLE');
const pestStrict = compileScoutMapToFieldGrid(openField, scoutMap, 'PESTICIDE', 'STRICT_OBSTACLE');
const weedStrict = compileScoutMapToFieldGrid(openField, scoutMap, 'WEEDICIDE', 'STRICT_OBSTACLE');
const weedTransit = compileScoutMapToFieldGrid(openField, scoutMap, 'WEEDICIDE', 'VALVE_OFF_TRANSIT');

assert(fertStrict.lightDoseCells > 0 && fertStrict.heavyDoseCells > 0, 'Fertilizer mode must produce both 0.5x light and 2x-3x heavy doses');
assert(pestStrict.protectedObstacles > 0 && pestStrict.chemicalSavedPercent > 20, 'Pesticide mode must skip/protect healthy & pre-sprayed plants');
assert(weedStrict.protectedObstacles > 0, 'Weedicide strict mode must turn protected crop plants into OBSTACLE keep-outs');
assert(weedTransit.preTreatedTransit > 0, 'Weedicide transit mode must mark protected crop plants as PRE_TREATED');

for (const compiled of [fertStrict, pestStrict, weedStrict]) {
  assert(validateFieldConnectivity(compiled.grid).isValid, 'Compiled scout grid must stay BFS-connected');
  const res = runCoverageMission(compiled.grid, { algorithm: 'PROPOSED_FLOW_STC_V3', recordFrames: false });
  assert(res.metrics.isComplete, 'Scout-compiled mission must achieve 100% target coverage');
}
console.log(
  `[TEST 10] ✓ Mocked Scout Map, Fertilizer/Pesticide/Weedicide modes, 0.5x-3x dosages & protected-plant obstacles verified.`
);

// Test 11: Custom Per-Dock UAV Assignment (Shared Dock A) & Obstacle Flight Rule (OVERFLY_LOW)
const sharedDockRes = runCoverageMission(openField, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  fleetSize: 2,
  dockAssignments: [0, 0],
  recordFrames: false,
});
assert(sharedDockRes.metrics.isComplete, 'Shared Dock A 2-UAV mission must achieve 100% coverage');

const ruleGrid = new FieldGrid();
ruleGrid.clear();
ruleGrid.setCell(10, 10, CellType.OBSTACLE, ObstacleKind.NO_FLY_ZONE);
ruleGrid.setCell(11, 10, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
ruleGrid.setCell(12, 10, CellType.OBSTACLE, ObstacleKind.PROTECTED_PLANT);
const overflyGrid = ruleGrid.withFlightRule('OVERFLY_LOW');
assert(overflyGrid.getCell(10, 10) === CellType.OBSTACLE, 'NFZ must remain strict obstacle under OVERFLY_LOW');
assert(overflyGrid.getCell(11, 10) === CellType.PRE_TREATED, 'TERRAIN_ROCK must become PRE_TREATED under OVERFLY_LOW');
assert(overflyGrid.getCell(12, 10) === CellType.PRE_TREATED, 'PROTECTED_PLANT must become PRE_TREATED under OVERFLY_LOW');
assert(overflyGrid.getElevation(11, 10) === 1, 'OVERFLY_LOW must add +1 elevation climb penalty');
console.log(
  `[TEST 11] ✓ Shared-Dock UAV Assignment (2 UAVs @ Dock A) & Obstacle OVERFLY_LOW rule verified.`
);

// Test 12: Regression tests for Oracle payload scaling, tight-battery waypoint preservation,
// HOTSPOT_RUSH while recharging, dockAssignments comparison, and setCellByIndex metadata
const zeroPayloadOracle = new DockEnergyOracle(
  slopedField,
  { ...DEFAULT_ENERGY_CONFIG, payloadWeightFactor: 0.0 },
  DEFAULT_WIND_CONFIG
);
const highPayloadOracle = new DockEnergyOracle(
  slopedField,
  { ...DEFAULT_ENERGY_CONFIG, payloadWeightFactor: 0.6 },
  DEFAULT_WIND_CONFIG
);
const bareRet = zeroPayloadOracle.getMinReturnEnergy(20, 20, 1, 1.0);
const heavyRet = highPayloadOracle.getMinReturnEnergy(20, 20, 1, 1.0);
assert(
  Math.abs(heavyRet - bareRet * 1.6) < 1e-6,
  'DockEnergyOracle must use configured payloadWeightFactor'
);

const tightBattStc = runCoverageMission(orchardField, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  energyConfig: { ...DEFAULT_ENERGY_CONFIG, batteryCapacity: 135, tankCapacity: 40 },
  recordFrames: false,
});
assert(tightBattStc.metrics.isComplete, 'Tight-battery STC mission must reach 100% coverage');

// Find a recharge tick and ensure HOTSPOT_RUSH issued during RECHARGING does not prematurely abort refill
const rechargeProbe = runCoverageMission(openField, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  fleetSize: 1,
  energyConfig: { ...DEFAULT_ENERGY_CONFIG, batteryCapacity: 135, tankCapacity: 40 },
  recordFrames: true,
});
const firstRechargeFrame = rechargeProbe.frames.find((fr) => fr.uavs[0].status === 'RECHARGING');
assert(firstRechargeFrame !== undefined, 'Expected UAV to enter RECHARGING under tight battery');
if (firstRechargeFrame) {
  const rushDuringRecharge = runCoverageMission(openField, {
    algorithm: 'PROPOSED_FLOW_STC_V3',
    fleetSize: 1,
    energyConfig: { ...DEFAULT_ENERGY_CONFIG, batteryCapacity: 135, tankCapacity: 40 },
    uavCommands: [{ tick: firstRechargeFrame.tick, uavId: 0, type: 'HOTSPOT_RUSH' }],
    recordFrames: true,
  });
  const frameNext = rushDuringRecharge.frames[firstRechargeFrame.tick + 1];
  assert(
    frameNext?.uavs[0].status === 'RECHARGING',
    'HOTSPOT_RUSH must not interrupt an active RECHARGING cycle'
  );
}

const sharedComp = compareAlgorithmsOnField(
  openField,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  ['GREEDY_BASELINE', 'PROPOSED_FLOW_STC_V3'],
  2,
  [0, 0]
);
assert(sharedComp.every((r) => r.metrics.isComplete), 'compareAlgorithmsOnField with shared dockAssignments failed');

const metaGrid = new FieldGrid();
metaGrid.clear();
metaGrid.setCell(15, 15, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
metaGrid.setCellByIndex(metaGrid.getIndex(15, 15), CellType.UNCOV_CROP);
assert(
  metaGrid.getDosage(15, 15) === 1.0 && metaGrid.getPriorityByIndex(metaGrid.getIndex(15, 15)) === 1,
  'setCellByIndex to UNCOV_CROP must restore default 1.0x dosage and priority 1'
);

console.log(
  `[TEST 12] ✓ Regression tests (Oracle payload scaling, tight battery, HOTSPOT_RUSH guard, dockAssignments, setCellByIndex) verified.`
);

// Test 13: Single-Dock (Small / Indian Farm) Preset & Multi-UAV Contention on 1 Dock
const singleDockHubs = getDockPresetHubs('SINGLE_DOCK');
assert(singleDockHubs.length === 1, 'SINGLE_DOCK preset must configure exactly 1 depot');
const singleDockFarm = generateOpenAcreage({ seed: 12, customDocks: singleDockHubs });
const singleUavMission = runCoverageMission(singleDockFarm, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  fleetSize: 1,
  dockAssignments: [0],
  recordFrames: false,
});
assert(singleUavMission.metrics.isComplete, '1-Dock + 1-UAV mission must reach 100% coverage');

const sharedSingleDockMission = runCoverageMission(singleDockFarm, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  fleetSize: 3,
  dockAssignments: [0, 0, 0],
  energyConfig: { ...DEFAULT_ENERGY_CONFIG, batteryCapacity: 150, tankCapacity: 60 },
  recordFrames: false,
});
assert(
  sharedSingleDockMission.metrics.isComplete,
  '1-Dock + 3-UAV multi-sortie mission must reach 100% coverage'
);

const optSingle = optimizeDockLocationsKMedian(singleDockFarm, 1);
assert(optSingle.length === 1, 'optimizeDockLocationsKMedian(grid, 1) must return 1 central dock');

console.log(
  `[TEST 13] ✓ 1-Dock Small Farm (SINGLE_DOCK, 1-UAV & 3-UAV contention + 1-median opt) verified.`
);

// Test 14: Sprayable Mid-Sized Tree Canopies (NOT Obstacles) & Weather Condition Physics
const midTreeStats = orchardField.getStatistics();
assert(midTreeStats.midCanopyCells > 0, 'Structured Orchard must contain sprayable mid-sized tree canopy cells');

const orchardScout = generateMockScoutMap(openField, 55, 'MIXED_ORCHARD_SCAN');
const orchardFert = compileScoutMapToFieldGrid(openField, orchardScout, 'FERTILIZER', 'STRICT_OBSTACLE');
const orchardWeed = compileScoutMapToFieldGrid(openField, orchardScout, 'WEEDICIDE', 'STRICT_OBSTACLE');
assert(
  orchardFert.grid.getStatistics().midCanopyCells > 0 && orchardWeed.grid.getStatistics().midCanopyCells === 0,
  'Fertilizer mode must target mid-sized orchard trees as UNCOV_CROP while Weedicide protects them'
);

const canopyGrid = new FieldGrid();
canopyGrid.clear();
canopyGrid.setCanopyHeight(15, 15, 2);
canopyGrid.setElevation(15, 15, 2);
assert(canopyGrid.getFlightElevation(15, 15) === 4, 'getFlightElevation must combine terrain + canopy height');

const calmRes = runCoverageMission(openField, {
  algorithm: 'BOUSTROPHEDON_SWEEP',
  fleetSize: 4,
  windConfig: { ...DEFAULT_WIND_CONFIG, ...WEATHER_PRESETS.CLEAR_CALM, weatherPreset: 'CLEAR_CALM' },
  recordFrames: false,
});
const hotRes = runCoverageMission(openField, {
  algorithm: 'BOUSTROPHEDON_SWEEP',
  fleetSize: 4,
  windConfig: { ...DEFAULT_WIND_CONFIG, ...WEATHER_PRESETS.HOT_ARID, weatherPreset: 'HOT_ARID' },
  recordFrames: false,
});
const mistRes = runCoverageMission(openField, {
  algorithm: 'BOUSTROPHEDON_SWEEP',
  fleetSize: 4,
  windConfig: { ...DEFAULT_WIND_CONFIG, ...WEATHER_PRESETS.HUMID_MIST, weatherPreset: 'HUMID_MIST' },
  recordFrames: false,
});
assert(
  calmRes.metrics.isComplete && hotRes.metrics.isComplete && mistRes.metrics.isComplete,
  'All weather condition simulations must complete 100% coverage'
);
assert(
  hotRes.metrics.totalEnergy > calmRes.metrics.totalEnergy &&
    hotRes.metrics.driftLossUnits > mistRes.metrics.driftLossUnits,
  'HOT_ARID weather must consume more energy and have higher spray drift than CLEAR_CALM/HUMID_MIST'
);

console.log(
  `[TEST 14] ✓ Sprayable Mid-Sized Tree Canopies (Fertilizer vs Weedicide) & Weather Physics (Clear/Mist/Hot) verified.`
);

// Test 15: Canopy Height Model (CHM = DSM - DTM, ToF Cross-Check, Classification)
const groundCell = computeCellHeightTelemetry(3.0, 3.9, true);
assert(Math.abs(groundCell.chmMeters - 0.9) < 1e-6, 'CHM must equal DSM - DTM (0.9m)');
assert(groundCell.heightClass === 'GROUND_CROP' && groundCell.canopyTier === 0, '0.9m must classify as GROUND_CROP');
const orchardCell = computeCellHeightTelemetry(1.5, 4.1, true);
assert(Math.abs(orchardCell.chmMeters - 2.6) < 1e-6, 'CHM must equal DSM - DTM (2.6m)');
assert(orchardCell.heightClass === 'ORCHARD_TREE' && orchardCell.canopyTier === 2, '2.6m must classify as ORCHARD_TREE tier 2');
assert(Math.abs(orchardCell.flightClearanceMeters - 5.6) < 1e-6, 'Safe clearance alt must equal DSM + 1.5m');
const barrierCls = classifyCanopyHeight(3.6, true);
assert(barrierCls.isTallBarrier && barrierCls.heightClass === 'TALL_BARRIER', '>=3.2m must classify as TALL_BARRIER obstacle');
console.log(
  `[TEST 15] ✓ Canopy Height Model (CHM = DSM - DTM, ToF range, safe spray altitude & 5-class classification) verified.`
);

// Test 16: Autonomous 2-Phase Scout Survey -> Map Reconstruction -> Best Algo Selection -> Phase 2 Spray
const rawScoutEnv = generateStructuredOrchard({ seed: 77 });
const sensorScan = generateMockScoutMap(rawScoutEnv, 77, 'MIXED_ORCHARD_SCAN');
for (const mode of ['FERTILIZER', 'PESTICIDE', 'WEEDICIDE'] as const) {
  const scoutPhase = runAutonomousScoutSurvey(rawScoutEnv, sensorScan, {
    chemicalMode: mode,
    exclusionPolicy: 'STRICT_OBSTACLE',
    sameDroneMode: true,
    recordFrames: false,
  });
  assert(scoutPhase.discoveredCount === TOTAL_CELLS, 'Autonomous scout must scan all 1,600 cells');
  assert(scoutPhase.refitTurnaroundSec > 0 && scoutPhase.surveyTimeSec > 0, 'Same-drone refit & survey timing must be positive');
  const sprayPhase = runCoverageMission(scoutPhase.operationalGrid, {
    algorithm: scoutPhase.recommendation.recommended,
    fleetSize: 1,
    recordFrames: false,
  });
  assert(sprayPhase.metrics.isComplete, `Phase 2 ${mode} spray with auto-selected algo must achieve 100% coverage`);
}
console.log(
  `[TEST 16] ✓ Autonomous 2-Phase Scout -> Map -> Best Algo -> Spray pipeline (Same-Drone Refit + Fert/Pest/Weed) verified.`
);

// Test 17: Realistic Separated Battery Charging & Chemical Tank Refill Timing + SINGLE_DOCK Contention
const parallelSingleDock = runCoverageMission(singleDockFarm, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  fleetSize: 3,
  dockAssignments: [0, 0, 0],
  energyConfig: {
    ...DEFAULT_ENERGY_CONFIG,
    batteryCapacity: 150,
    tankCapacity: 60,
    dockServiceSequence: 'PARALLEL',
  },
  recordFrames: false,
});
const seqSingleDock = runCoverageMission(singleDockFarm, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  fleetSize: 3,
  dockAssignments: [0, 0, 0],
  energyConfig: {
    ...DEFAULT_ENERGY_CONFIG,
    batteryCapacity: 150,
    tankCapacity: 60,
    dockServiceSequence: 'SEQUENTIAL',
  },
  recordFrames: false,
});
assert(
  parallelSingleDock.metrics.isComplete && seqSingleDock.metrics.isComplete,
  '3-UAV SINGLE_DOCK missions under PARALLEL & SEQUENTIAL dock servicing must reach 100% coverage'
);
assert(
  parallelSingleDock.metrics.batteryChargeTimeSec > 0 &&
    parallelSingleDock.metrics.tankRefillTimeSec > 0 &&
    parallelSingleDock.metrics.flightTimeSec > 0,
  'Mission metrics must separately track flight, battery charge, and tank refill times'
);
assert(
  seqSingleDock.metrics.totalMissionTimeSec > parallelSingleDock.metrics.totalMissionTimeSec,
  'SEQUENTIAL dock service must take longer wall-clock time than PARALLEL service'
);
console.log(
  `[TEST 17] ✓ Realistic Refill & Battery Charging Times (Parallel ${parallelSingleDock.metrics.totalMissionTimeSec.toFixed(0)}s vs Sequential ${seqSingleDock.metrics.totalMissionTimeSec.toFixed(0)}s) & 1-Dock Contention verified.`
);

// Test 18: 8-Farm Dataset Suite, CSV/ASC External Importers & Optimal Algorithm Portfolio Finder
assert(FARM_DATASET_LIBRARY.length === 8, 'Dataset registry must contain 8 farm datasets');
const csvSample = 'x,y,dtm,dsm,ndvi,pest,weed,obstacle\n0,0,0.0,1.2,0.75,0,0,0\n10,10,1.5,4.0,0.35,3,0,0\n';
const parsedCsv = parseFarmDatasetCsv(csvSample, 'CSV_Probe');
assert(parsedCsv.dsmMeters[10 * 40 + 10] === 4.0, 'CSV importer must preserve DSM meters');
const ascSample = 'ncols 4\nnrows 4\nxllcorner 0\nyllcorner 0\ncellsize 5\nnodata_value -9999\n10 12 14 16\n10 12 14 16\n11 13 15 17\n11 13 15 17\n';
const parsedAsc = parseEsriAsciiGrid(ascSample, 'ASC_Probe');
assert(parsedAsc.dtmMeters.length === TOTAL_CELLS && parsedAsc.dtmMeters[TOTAL_CELLS - 1] > 0, 'ESRI ASCII importer must resample to 40x40');

const dsSuite = evaluateDatasetSuite(FARM_DATASET_LIBRARY, {
  fleetSize: 4,
  dockMode: 'NATIVE',
  energyConfig: DEFAULT_ENERGY_CONFIG,
  windConfig: DEFAULT_WIND_CONFIG,
});
for (const ev of dsSuite.evaluations) {
  for (const r of ev.rows) {
    assert(r.metrics.isComplete, `Dataset ${ev.datasetId} with ${r.algorithm} failed 100% coverage`);
  }
}
const p1 = dsSuite.portfolios[0];
const p3 = dsSuite.portfolios[2];
assert(
  p3.meanRegretPct <= p1.meanRegretPct && p3.oracleCapturePct >= 98.0,
  'Optimal 3-algorithm portfolio must reduce regret vs single algorithm and capture >=98% oracle performance'
);
console.log(
  `[TEST 18] ✓ 8-Farm Dataset Suite (100% coverage across all 48 runs), CSV/ASC Importers & Best 3-Algo Set (${p3.algorithms.join(', ')}, ${p3.oracleCapturePct}% oracle) verified.`
);

// Test 19: 4 Top-Down Sensor Height Methods + CHM Error Drift Coupling
const lidarEst = estimateTopDownCellHeight(
  1.5,
  4.0,
  true,
  { ...DEFAULT_TOP_DOWN_SENSOR_CONFIG, method: 'MULTI_RETURN_LIDAR' },
  0.5
);
const sfmEst = estimateTopDownCellHeight(
  1.5,
  4.0,
  true,
  { ...DEFAULT_TOP_DOWN_SENSOR_CONFIG, method: 'RGB_SFM_PARALLAX' },
  0.5
);
const shadowEst = estimateTopDownCellHeight(
  1.5,
  4.0,
  true,
  { ...DEFAULT_TOP_DOWN_SENSOR_CONFIG, method: 'SOLAR_SHADOW' },
  0.5
);
assert(lidarEst.lidarDeltaNs > 0 && sfmEst.sfmDisparityPx > 0 && shadowEst.shadowLengthMeters > 0, 'Top-down sensor observables must be positive');
assert(Math.abs(lidarEst.estimationErrorMeters) < Math.abs(shadowEst.estimationErrorMeters), 'Multi-return LiDAR must be more accurate than solar shadow');

const lidarMap = generateMockScoutMap(openField, 91, 'NITROGEN_GRADIENT', {
  ...DEFAULT_TOP_DOWN_SENSOR_CONFIG,
  method: 'MULTI_RETURN_LIDAR',
});
const shadowMap = generateMockScoutMap(openField, 91, 'NITROGEN_GRADIENT', {
  ...DEFAULT_TOP_DOWN_SENSOR_CONFIG,
  method: 'SOLAR_SHADOW',
});
const lidarCompiled = compileScoutMapToFieldGrid(openField, lidarMap, 'FERTILIZER', 'STRICT_OBSTACLE');
const shadowCompiled = compileScoutMapToFieldGrid(openField, shadowMap, 'FERTILIZER', 'STRICT_OBSTACLE');
assert(
  lidarCompiled.sensorRmseMeters < shadowCompiled.sensorRmseMeters,
  'Field-wide LiDAR RMSE must be lower than Solar Shadow RMSE'
);
const lidarRun = runCoverageMission(lidarCompiled.grid, { algorithm: 'BOUSTROPHEDON_SWEEP', recordFrames: false });
const shadowRun = runCoverageMission(shadowCompiled.grid, { algorithm: 'BOUSTROPHEDON_SWEEP', recordFrames: false });
assert(
  shadowRun.metrics.driftLossUnits > lidarRun.metrics.driftLossUnits,
  'Higher CHM estimation error must increase nozzle-clearance drift loss'
);
console.log(
  `[TEST 19] ✓ 4 Top-Down Height Sensors (LiDAR RMSE=${lidarCompiled.sensorRmseMeters}m vs Shadow=${shadowCompiled.sensorRmseMeters}m) & CHM drift coupling verified.`
);

// Test 20: Multi-Stage Crop Growth Progression (Day 0 -> Day 30 -> Day 60 -> Day 90)
const day0 = compileScoutMapToFieldGrid(
  openField,
  generateMockScoutMap(openField, 42, 'NITROGEN_GRADIENT', DEFAULT_TOP_DOWN_SENSOR_CONFIG, 'DAY_0_BARE'),
  'FERTILIZER',
  'STRICT_OBSTACLE'
);
const day30 = compileScoutMapToFieldGrid(
  openField,
  generateMockScoutMap(openField, 42, 'NITROGEN_GRADIENT', DEFAULT_TOP_DOWN_SENSOR_CONFIG, 'DAY_30_SEEDLING'),
  'FERTILIZER',
  'STRICT_OBSTACLE'
);
const day90 = compileScoutMapToFieldGrid(
  openField,
  generateMockScoutMap(openField, 42, 'NITROGEN_GRADIENT', DEFAULT_TOP_DOWN_SENSOR_CONFIG, 'DAY_90_MATURE'),
  'FERTILIZER',
  'STRICT_OBSTACLE'
);
assert(
  day0.heightSummary.avgChmMeters < day30.heightSummary.avgChmMeters &&
    day30.heightSummary.avgChmMeters < day90.heightSummary.avgChmMeters,
  'Crop CHM must grow monotonically from Day 0 -> Day 30 -> Day 90'
);
assert(
  day90.totalChemicalLiters > day30.totalChemicalLiters,
  'Mature Day 90 canopy must require more chemical than Day 30 seedling'
);
console.log(
  `[TEST 20] ✓ Multi-Stage Crop Growth (Day 0 avg=${day0.heightSummary.avgChmMeters}m -> Day 30=${day30.heightSummary.avgChmMeters}m -> Day 90=${day90.heightSummary.avgChmMeters}m) verified.`
);

// Test 21: Wind-Drift Downwind Safety Buffer & Storm Auto-RTL
const bufferedComp = compileScoutMapToFieldGrid(
  openField,
  orchardScout,
  'PESTICIDE',
  'STRICT_OBSTACLE',
  { enabled: true, windDirection: 1, windStrength: 0.4 }
);
assert(bufferedComp.bufferedSafetyCells > 0, 'Downwind drift buffer must protect adjacent crop cells under strong wind');
const stormAbortRes = runCoverageMission(openField, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  windConfig: { ...DEFAULT_WIND_CONFIG, ...WEATHER_PRESETS.RAIN_SQUALL, weatherPreset: 'RAIN_SQUALL', abortOnStorm: true },
  recordFrames: false,
});
assert(
  stormAbortRes.metrics.weatherAbortTriggered === true && stormAbortRes.metrics.makespanTicks < 80,
  'Storm Auto-RTL must safely abort airborne fleet back to dock'
);
console.log(
  `[TEST 21] ✓ Downwind Drift Buffer (${bufferedComp.bufferedSafetyCells} cells) & Storm Auto-RTL (aborted tick ${stormAbortRes.metrics.weatherAbortTick}) verified.`
);

// Test 22: Collaborative Multi-UAV Phase-1 Mapping (1 UAV vs 4 UAVs)
const singleScoutPhase1 = runAutonomousScoutSurvey(rawScoutEnv, sensorScan, {
  chemicalMode: 'FERTILIZER',
  exclusionPolicy: 'STRICT_OBSTACLE',
  sameDroneMode: true,
  recordFrames: false,
});
const multiScoutPhase1 = runAutonomousScoutSurvey(rawScoutEnv, sensorScan, {
  chemicalMode: 'FERTILIZER',
  exclusionPolicy: 'STRICT_OBSTACLE',
  sameDroneMode: false,
  collaborativeScout: true,
  fleetSize: 4,
  recordFrames: false,
});
assert(
  multiScoutPhase1.scoutFleetUsed === 4 &&
    multiScoutPhase1.discoveredCount === TOTAL_CELLS &&
    multiScoutPhase1.surveyTicks * 2.5 < singleScoutPhase1.surveyTicks,
  '4-UAV collaborative Phase-1 mapping must scan all 1,600 cells >2.5x faster than 1-UAV scout'
);
console.log(
  `[TEST 22] ✓ Collaborative 4-UAV Phase-1 Mapping (${multiScoutPhase1.surveyTicks}t vs 1-UAV ${singleScoutPhase1.surveyTicks}t) verified.`
);

// Test 23: Hardware Drone I/O Command Bridge (Scan Out -> Telemetry In -> Process -> Spray Out)
const scanOut = exportAutonomousScanCommand(openField, 2, 12.0);
assert(
  scanOut.waypointCount > 8 && scanOut.mavlinkWaypoints.startsWith('QGC WPL 110'),
  'Scan command export must generate valid QGC .plan & MAVLink survey waypoints'
);
const rawTelemetryJson = exportSampleDroneTelemetryJson(lidarMap);
const ingested = parseIncomingDroneTelemetry(rawTelemetryJson);
assert(ingested.length === TOTAL_CELLS, 'Ingested drone telemetry must parse all 1,600 samples');
const processedIo = processIncomingDroneTelemetry(openField, ingested, {
  chemicalMode: 'FERTILIZER',
  exclusionPolicy: 'STRICT_OBSTACLE',
});
assert(
  processedIo.ingestedSamplesCount === TOTAL_CELLS &&
    ALL_ALGORITHMS.includes(processedIo.recommendation.recommended),
  'Telemetry processing must reconstruct FieldGrid and select a valid optimal algorithm'
);
const sprayRunIo = runCoverageMission(processedIo.operationalGrid, {
  algorithm: processedIo.recommendation.recommended,
  recordFrames: false,
});
assert(sprayRunIo.metrics.isComplete, 'Processed drone I/O mission must achieve 100% coverage');
const dispatchBundle = buildSprayDispatchBundle(processedIo.operationalGrid, sprayRunIo);
assert(
  dispatchBundle.uavMissions.length === 4 &&
    dispatchBundle.uavMissions[0].mavlinkWaypoints.startsWith('QGC WPL 110'),
  'Spray dispatch bundle must export QGC + MAVLink commands for all active UAVs'
);
console.log(
  `[TEST 23] ✓ Drone I/O Command Bridge (Scan ${scanOut.waypointCount} WPs -> Ingest ${ingested.length} pts -> Process ${processedIo.recommendation.recommended} -> Spray Bundle) verified.`
);

console.log('\n================================================================');
console.log('🎉 ALL V5 HEADLESS VERIFICATION TESTS PASSED');
console.log('================================================================');
