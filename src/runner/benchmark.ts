/**
 * V5 Headless Multi-Seed Research Benchmark & Ablation Suite (CS3212 DAA).
 * Evaluates all 6 finalized DAA paradigms across 5 specialized agricultural topologies
 * under Wind Drift, Terrain Slope, Payload Weight Coupling, and Pest Hotspots.
 */

import { generateOpenAcreage } from '../environments/openField';
import { generateStructuredOrchard } from '../environments/orchardField';
import { generatePatchyHotspotsField } from '../environments/patchyHotspotField';
import { generateTerracedMazeField } from '../environments/terracedMazeField';
import { generateSlopedVraField } from '../environments/slopedVraField';
import { FieldGrid } from '../simulation/FieldGrid';
import { compareAlgorithmsOnField } from '../simulation/planners';
import {
  ALL_ALGORITHMS,
  ALGORITHM_CATALOG,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  PlannerAlgorithm,
  formatMissionDuration,
} from '../simulation/plannerTypes';
import { FARM_DATASET_LIBRARY, evaluateDatasetSuite } from '../datasets';

interface AggStats {
  runs: number;
  sumCoverage: number;
  sumEnergy: number;
  sumTurns: number;
  sumRevisitPct: number;
  sumHover: number;
  sumHotLat: number;
  sumSprayEff: number;
  sumMakespan: number;
  sumComputeMs: number;
}

const algos: PlannerAlgorithm[] = [...ALL_ALGORITHMS];
const csvMode = process.argv.includes('--csv');
const datasetsMode = process.argv.includes('--datasets');
const seeds = Array.from({ length: 15 }, (_, i) => i + 1);

if (datasetsMode) {
  console.log('======================================================================');
  console.log('CS3212 DAA - 8-Farm Dataset Suite & Optimal Algorithm Portfolio Finder');
  console.log('======================================================================');
  const suite = evaluateDatasetSuite(FARM_DATASET_LIBRARY, {
    fleetSize: 4,
    dockMode: 'NATIVE',
    energyConfig: DEFAULT_ENERGY_CONFIG,
    windConfig: DEFAULT_WIND_CONFIG,
  });

  for (const ev of suite.evaluations) {
    console.log(
      `\n[${ev.datasetId}] ${ev.datasetName} (${ev.chemicalMode}, ${ev.dockModeUsed}, CHM avg ${ev.avgChmMeters.toFixed(2)}m)`
    );
    console.log(
      `  Winner(Energy): ${ALGORITHM_CATALOG[ev.winnerByEnergy].shortName} (${ev.bestEnergy.toFixed(1)} E, +${ev.bestSavingsVsGreedyPct.toFixed(1)}% vs Greedy) | Fastest: ${ALGORITHM_CATALOG[ev.winnerByTime].shortName} (${formatMissionDuration(ev.bestTimeSec)})`
    );
  }

  console.log('\n--- Optimal Algorithm Sets (Minimum Energy Regret Across All 8 Farms) ---');
  for (const p of suite.portfolios) {
    const names = p.algorithms.map((a) => ALGORITHM_CATALOG[a].shortName).join(' + ');
    console.log(
      `  k=${p.k}: [${names}] | Oracle Capture: ${p.oracleCapturePct.toFixed(2)}% | Mean Regret: ${p.meanRegretPct.toFixed(2)}% | Max Regret: ${p.maxRegretPct.toFixed(2)}% | Avg Saved vs Greedy: +${p.avgSavingsVsGreedyPct.toFixed(1)}%`
    );
  }
  process.exit(0);
}

if (csvMode) {
  console.log(
    'topology,algorithm,coverage_pct,avg_energy,saved_pct,avg_turns90,revisit_pct,hover_ticks,hotspot_latency,spray_eff_pct,makespan_ticks,avg_cpu_ms'
  );
} else {
  console.log(
    'CS3212 DAA V5 - 6-Algorithm Multi-Field Empirical Benchmark (Wind E 0.30 + Slope + Payload + VRA)'
  );
}

function makeEmptyStats(): AggStats {
  return {
    runs: 0,
    sumCoverage: 0,
    sumEnergy: 0,
    sumTurns: 0,
    sumRevisitPct: 0,
    sumHover: 0,
    sumHotLat: 0,
    sumSprayEff: 0,
    sumMakespan: 0,
    sumComputeMs: 0,
  };
}

function runSuite(label: string, generator: (seed: number) => FieldGrid) {
  const agg: Record<PlannerAlgorithm, AggStats> = {
    GREEDY_BASELINE: makeEmptyStats(),
    BOUSTROPHEDON_SWEEP: makeEmptyStats(),
    ASTAR_BACKTRACK: makeEmptyStats(),
    DP_HELD_KARP: makeEmptyStats(),
    PROPOSED_FLOW_STC_V3: makeEmptyStats(),
    SA_2OPT_VRA: makeEmptyStats(),
  };

  for (const seed of seeds) {
    const field = generator(seed);
    const rows = compareAlgorithmsOnField(field, DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG, algos);
    for (const row of rows) {
      const a = agg[row.algorithm];
      a.runs++;
      a.sumCoverage += row.metrics.coveragePercent;
      a.sumEnergy += row.metrics.totalEnergy;
      a.sumTurns += row.metrics.totalTurns90;
      a.sumRevisitPct += row.metrics.revisitPercent;
      a.sumHover += row.metrics.hoverWaitTicks;
      a.sumHotLat += row.metrics.avgHotspotLatency;
      a.sumSprayEff += row.metrics.sprayEfficiencyPercent;
      a.sumMakespan += row.metrics.makespanTicks;
      a.sumComputeMs += row.metrics.computeTimeMs;
    }
  }

  const baseEnergy = agg.GREEDY_BASELINE.sumEnergy / agg.GREEDY_BASELINE.runs;

  let winnerAlgo: PlannerAlgorithm = 'GREEDY_BASELINE';
  let bestE = Number.POSITIVE_INFINITY;
  for (const algo of algos) {
    const e = agg[algo].sumEnergy / agg[algo].runs;
    if (e < bestE) {
      bestE = e;
      winnerAlgo = algo;
    }
  }

  if (!csvMode) {
    console.log(`\n=== ${label} (${seeds.length} Deterministic Seeds) | Winner: ${winnerAlgo} ===`);
    console.log(
      'Algorithm'.padEnd(22) +
        'Cov%'.padStart(7) +
        'Energy'.padStart(10) +
        'Saved%'.padStart(9) +
        'Turns90'.padStart(9) +
        'Rev%'.padStart(8) +
        'HotLat'.padStart(9) +
        'Eff%'.padStart(7) +
        'Ticks'.padStart(8) +
        'CPU(ms)'.padStart(9)
    );
    console.log('-'.repeat(98));
  }

  for (const algo of algos) {
    const a = agg[algo];
    const avgCov = a.sumCoverage / a.runs;
    const avgE = a.sumEnergy / a.runs;
    const saved = ((baseEnergy - avgE) / baseEnergy) * 100;
    const avgT = a.sumTurns / a.runs;
    const avgRev = a.sumRevisitPct / a.runs;
    const avgHov = a.sumHover / a.runs;
    const avgHot = a.sumHotLat / a.runs;
    const avgEff = a.sumSprayEff / a.runs;
    const avgMake = a.sumMakespan / a.runs;
    const avgCpu = a.sumComputeMs / a.runs;

    if (csvMode) {
      console.log(
        `${label},${algo},${avgCov.toFixed(2)},${avgE.toFixed(2)},${saved.toFixed(2)},${avgT.toFixed(1)},${avgRev.toFixed(2)},${avgHov.toFixed(2)},${avgHot.toFixed(2)},${avgEff.toFixed(2)},${avgMake.toFixed(1)},${avgCpu.toFixed(2)}`
      );
    } else {
      const mark = algo === winnerAlgo ? '* ' : '  ';
      console.log(
        (mark + algo).padEnd(22) +
          avgCov.toFixed(1).padStart(7) +
          avgE.toFixed(1).padStart(10) +
          `${saved >= 0 ? '+' : ''}${saved.toFixed(1)}%`.padStart(9) +
          avgT.toFixed(0).padStart(9) +
          avgRev.toFixed(1).padStart(8) +
          avgHot.toFixed(1).padStart(9) +
          avgEff.toFixed(1).padStart(7) +
          avgMake.toFixed(1).padStart(8) +
          avgCpu.toFixed(2).padStart(9)
      );
    }
  }
}

runSuite('OPEN_ACREAGE', (s) => generateOpenAcreage({ seed: s, sparsePylonCount: 6 }));
runSuite('STRUCTURED_ORCHARD', (s) =>
  generateStructuredOrchard({ seed: s, rowSpacing: 4, passageFrequency: 0.25, barrierClusters: 2 })
);
runSuite('PATCHY_HOTSPOTS', (s) => generatePatchyHotspotsField({ seed: s, patchCount: 15 }));
runSuite('TERRACED_MAZE', (s) => generateTerracedMazeField({ seed: s }));
runSuite('SLOPED_VRA_TERRAIN', (s) => generateSlopedVraField({ seed: s }));
