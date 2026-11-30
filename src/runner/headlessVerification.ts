/**
 * Headless Execution & Academic Verification Suite (V3).
 * Runs in pure Node.js runtime without browser DOM, window, or React.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { DOCKING_HUBS, GRID_WIDTH, GRID_HEIGHT, TOTAL_CELLS, getDockPresetHubs } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';
import { validateFieldConnectivity, findShortestPathBFS } from '../simulation/connectivity';
import { DockEnergyOracle, findWindTurnPathAStar } from '../simulation/astar';
import { computeDockMinCutEdmondsKarp, optimizeDockLocationsKMedian } from '../simulation/maxFlow';
import { packSortieKnapsackDP } from '../simulation/dpSortie';
import { DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG } from '../simulation/plannerTypes';
import { compareAlgorithmsOnField, runCoverageMission } from '../simulation/planners';
import { generateOpenAcreage } from '../environments/openField';
import { generateStructuredOrchard } from '../environments/orchardField';

function assert(condition: boolean, message: string): void {
  if (!condition) {
    console.error(`❌ ASSERTION FAILED: ${message}`);
    process.exit(1);
  }
}

console.log('================================================================');
console.log('CS3212 DAA - Multi-UAV Coverage Path Planning V3 Verification');
console.log('================================================================\n');

// Test 1: Mulberry32 Determinism
console.log('[TEST 1] Verifying Mulberry32 PRNG Determinism...');
const rng1 = new SeededRNG(42);
const rng2 = new SeededRNG(42);
for (let i = 0; i < 100; i++) {
  assert(rng1.next() === rng2.next(), `PRNG discrepancy at step ${i}`);
}
console.log('  ✓ 100/100 deterministic floats match.');

// Test 2: FieldGrid Memory Footprint and Index Mapping
console.log('\n[TEST 2] Verifying FieldGrid 1D Uint8Array Data Structure...');
const grid = new FieldGrid();
const raw = grid.getRawData();
assert(raw instanceof Uint8Array && raw.byteLength === TOTAL_CELLS, 'Buffer must be 1600 bytes');
for (let y = 0; y < GRID_HEIGHT; y++) {
  for (let x = 0; x < GRID_WIDTH; x++) {
    const idx = grid.getIndex(x, y);
    assert(idx === y * 40 + x, 'Index mapping mismatch');
    const c = grid.getCoordinates(idx);
    assert(c.x === x && c.y === y, 'Reverse coordinate mismatch');
  }
}
console.log('  ✓ 1,600-byte contiguous Uint8Array and O(1) mapping verified.');

// Test 3: Docking Hubs
grid.applyDockingHubs();
assert(grid.getStatistics().dockingHubs === 36, 'Expected 36 docking hub cells');
console.log('\n[TEST 3] ✓ 4 corner 3x3 docking hubs verified.');

// Test 4 & 5: Topologies + Symmetry + BFS Connectivity
const openField = generateOpenAcreage({ seed: 777, sparsePylonCount: 8 });
assert(validateFieldConnectivity(openField).isValid, 'Open field connectivity failed');

const orchardField = generateStructuredOrchard({
  seed: 101,
  rowSpacing: 3,
  passageFrequency: 0.35,
  barrierClusters: 2,
});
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
assert(validateFieldConnectivity(orchardField).isValid, 'Orchard connectivity failed');
console.log('[TEST 4-5] ✓ Open Acreage & 4-Quadrant Symmetric Orchard verified.');

// Test 6: 100-Seed Batch Validation
const t0 = performance.now();
for (let s = 1; s <= 100; s++) {
  const f = generateStructuredOrchard({ seed: s });
  assert(validateFieldConnectivity(f).docksConnected, `Seed ${s} failed connectivity`);
}
console.log(`[TEST 6] ✓ 100/100 Orchard seeds generated & BFS-verified in ${(performance.now() - t0).toFixed(2)} ms.`);

// Test 7: Unit I/III BFS, Wind/Turn A*, Reverse-Dijkstra Oracle, Unit V Min-Cut, Unit III Knapsack
const bfsPath = findShortestPathBFS(
  orchardField,
  DOCKING_HUBS[0].centerCoordinates,
  DOCKING_HUBS[3].centerCoordinates
);
assert(bfsPath !== null && bfsPath.length > 2, 'BFS shortest path failed');

const astarRes = findWindTurnPathAStar(
  orchardField,
  DOCKING_HUBS[0].centerCoordinates,
  1,
  DOCKING_HUBS[3].centerCoordinates,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG
);
assert(astarRes !== null && astarRes.energyCost > 0, 'Wind/Turn A* failed');

const oracle = new DockEnergyOracle(orchardField, DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG);
assert(oracle.getMinReturnEnergy(1, 1, 1) === 0, 'Dock center return energy must be 0');
assert(oracle.getMinReturnEnergy(20, 20, 1) > 0, 'Interior return energy must be positive');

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
console.log(
  `[TEST 7] ✓ BFS, Wind-A*, Oracle, Edmonds-Karp Min-Cut (flow=${minCut.maxFlowValue}), and Knapsack DP verified.`
);

// Test 8: All 5 V3 Algorithms (100% Coverage + Fault Recovery)
console.log('\n[TEST 8] Verifying all 5 V3 DAA Algorithms & Mid-Mission Fault Recovery...');
const openComp = compareAlgorithmsOnField(openField);
const orchardComp = compareAlgorithmsOnField(orchardField);
for (const row of [...openComp, ...orchardComp]) {
  assert(row.metrics.isComplete, `${row.algorithm} failed 100% coverage`);
  assert(row.metrics.coveragePercent === 100, `${row.algorithm} coverage was ${row.metrics.coveragePercent}%`);
}

const faultMission = runCoverageMission(orchardField, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  faultAtTick: 60,
  faultUavId: 1,
  recordFrames: true,
});
assert(faultMission.metrics.isComplete, 'Fault recovery failed to reach 100% coverage');
assert(
  faultMission.frames[faultMission.frames.length - 1].uavs[1].status === 'FAULTED',
  'Faulted UAV status must remain FAULTED'
);
console.log(
  `  ✓ All 5 algorithms reached 100.0% coverage; UAV-1 mid-flight fault recovered in ${faultMission.metrics.makespanTicks} ticks.`
);
console.log(
  `  ✓ Orchard Energy Savings (Proposed v3 vs Greedy): ${orchardComp[4].energySavingsVsBaselinePercent.toFixed(1)}%`
);

// Test 9: Relocatable Depots, Graph k-Median Optimizer & Single-Drone Mode (V4)
console.log('\n[TEST 9] Verifying Relocatable Docks, k-Median Optimizer & fleetSize=1...');
const relocField = generateOpenAcreage({ seed: 42, sparsePylonCount: 8 });
assert(relocField.relocateDock(0, 10, 10), 'Relocating Alpha dock to (10,10) must succeed');
assert(relocField.isDockZone(10, 10) && !relocField.isDockZone(1, 1), 'Dock zone must move from (1,1) to (10,10)');
assert(!relocField.relocateDock(1, 11, 11), 'Overlapping 3x3 dock relocation must be rejected');

const midEdgesField = generateOpenAcreage({
  seed: 42,
  sparsePylonCount: 8,
  customDocks: getDockPresetHubs('MID_EDGES'),
});
assert(validateFieldConnectivity(midEdgesField).isValid, 'MID_EDGES dock layout must be connected');

const optHubs = optimizeDockLocationsKMedian(openField);
const optField = generateOpenAcreage({ seed: 42, sparsePylonCount: 8, customDocks: optHubs });
assert(validateFieldConnectivity(optField).isValid, 'k-Median optimized dock layout must be connected');

const singleDroneRes = runCoverageMission(optField, {
  algorithm: 'PROPOSED_FLOW_STC_V3',
  fleetSize: 1,
  recordFrames: false,
});
assert(singleDroneRes.metrics.isComplete, 'Single-drone (fleetSize=1) mission must achieve 100% coverage');
console.log(
  `  ✓ Dock relocation, k-Median optimizer, and 1-drone coverage (${singleDroneRes.metrics.makespanTicks} ticks) verified.`
);

console.log('\n================================================================');
console.log('🎉 ALL V4 HEADLESS VERIFICATION TESTS PASSED');
console.log('================================================================');
