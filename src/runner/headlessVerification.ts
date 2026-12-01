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

console.log('\n================================================================');
console.log('🎉 ALL V5 HEADLESS VERIFICATION TESTS PASSED');
console.log('================================================================');
