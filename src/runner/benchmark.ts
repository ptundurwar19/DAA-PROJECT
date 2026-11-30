/**
 * V3 Headless Multi-Seed Research Benchmark & Ablation Suite (CS3212 DAA).
 * Evaluates all 5 DAA paradigms across 20 deterministic seeds under Wind Drift (E 0.30)
 * and Pest Hotspots, with optional --csv output for paper/report plotting.
 */

import { generateOpenAcreage } from '../environments/openField';
import { generateStructuredOrchard } from '../environments/orchardField';
import { compareAlgorithmsOnField } from '../simulation/planners';
import { DEFAULT_ENERGY_CONFIG, DEFAULT_WIND_CONFIG, PlannerAlgorithm } from '../simulation/plannerTypes';

interface AggStats {
  runs: number;
  sumCoverage: number;
  sumEnergy: number;
  sumTurns: number;
  sumRevisitPct: number;
  sumHover: number;
  sumHotLat: number;
  sumMakespan: number;
  sumComputeMs: number;
}

const algos: PlannerAlgorithm[] = [
  'GREEDY_BASELINE',
  'DIJKSTRA_SWEEP',
  'ASTAR_BACKTRACK',
  'DP_HELD_KARP',
  'PROPOSED_FLOW_STC_V3',
];

const csvMode = process.argv.includes('--csv');
const seeds = Array.from({ length: 20 }, (_, i) => i + 1);

if (csvMode) {
  console.log(
    'topology,algorithm,coverage_pct,avg_energy,saved_pct,avg_turns90,revisit_pct,hover_ticks,hotspot_latency,makespan_ticks,avg_cpu_ms'
  );
} else {
  console.log('CS3212 DAA V3 - 5-Algorithm Empirical Benchmark (Wind E 0.30 + Pest Hotspots)');
}

function runSuite(
  label: string,
  generator: (seed: number) => ReturnType<typeof generateOpenAcreage>
) {
  const agg: Record<PlannerAlgorithm, AggStats> = {
    GREEDY_BASELINE: { runs: 0, sumCoverage: 0, sumEnergy: 0, sumTurns: 0, sumRevisitPct: 0, sumHover: 0, sumHotLat: 0, sumMakespan: 0, sumComputeMs: 0 },
    DIJKSTRA_SWEEP: { runs: 0, sumCoverage: 0, sumEnergy: 0, sumTurns: 0, sumRevisitPct: 0, sumHover: 0, sumHotLat: 0, sumMakespan: 0, sumComputeMs: 0 },
    ASTAR_BACKTRACK: { runs: 0, sumCoverage: 0, sumEnergy: 0, sumTurns: 0, sumRevisitPct: 0, sumHover: 0, sumHotLat: 0, sumMakespan: 0, sumComputeMs: 0 },
    DP_HELD_KARP: { runs: 0, sumCoverage: 0, sumEnergy: 0, sumTurns: 0, sumRevisitPct: 0, sumHover: 0, sumHotLat: 0, sumMakespan: 0, sumComputeMs: 0 },
    PROPOSED_FLOW_STC_V3: { runs: 0, sumCoverage: 0, sumEnergy: 0, sumTurns: 0, sumRevisitPct: 0, sumHover: 0, sumHotLat: 0, sumMakespan: 0, sumComputeMs: 0 },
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
      a.sumMakespan += row.metrics.makespanTicks;
      a.sumComputeMs += row.metrics.computeTimeMs;
    }
  }

  const baseEnergy = agg.GREEDY_BASELINE.sumEnergy / agg.GREEDY_BASELINE.runs;

  if (!csvMode) {
    console.log(`\n=== ${label} (${seeds.length} Deterministic Seeds) ===`);
    console.log(
      'Algorithm'.padEnd(22) +
        'Cov%'.padStart(7) +
        'Energy'.padStart(10) +
        'Saved%'.padStart(9) +
        'Turns90'.padStart(9) +
        'Rev%'.padStart(8) +
        'Hover'.padStart(7) +
        'HotLat'.padStart(9) +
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
    const avgMake = a.sumMakespan / a.runs;
    const avgCpu = a.sumComputeMs / a.runs;

    if (csvMode) {
      console.log(
        `${label},${algo},${avgCov.toFixed(2)},${avgE.toFixed(2)},${saved.toFixed(2)},${avgT.toFixed(1)},${avgRev.toFixed(2)},${avgHov.toFixed(2)},${avgHot.toFixed(2)},${avgMake.toFixed(1)},${avgCpu.toFixed(2)}`
      );
    } else {
      console.log(
        algo.padEnd(22) +
          avgCov.toFixed(1).padStart(7) +
          avgE.toFixed(1).padStart(10) +
          `${saved >= 0 ? '+' : ''}${saved.toFixed(1)}%`.padStart(9) +
          avgT.toFixed(0).padStart(9) +
          avgRev.toFixed(1).padStart(8) +
          avgHov.toFixed(1).padStart(7) +
          avgHot.toFixed(1).padStart(9) +
          avgMake.toFixed(1).padStart(8) +
          avgCpu.toFixed(2).padStart(9)
      );
    }
  }
}

runSuite('OPEN_ACREAGE', (s) => generateOpenAcreage({ seed: s, sparsePylonCount: 8 }));
runSuite('STRUCTURED_ORCHARD', (s) =>
  generateStructuredOrchard({ seed: s, rowSpacing: 3, passageFrequency: 0.35, barrierClusters: 2 })
);
