/**
 * Multi-Farm Dataset Benchmark & Optimal Algorithm Portfolio Finder.
 * Evaluates all 6 DAA algorithms across multiple farm datasets and computes
 * both the single winning algorithm per farm and the optimal k-algorithm set (k=1..4)
 * that minimizes energy regret across all diverse farms.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { compareAlgorithmsOnField } from '../simulation/planners';
import {
  ALL_ALGORITHMS,
  BenchmarkComparisonRow,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  EnergyConfig,
  FleetSize,
  PlannerAlgorithm,
  WindConfig,
} from '../simulation/plannerTypes';
import { ChemicalMode, ExclusionPolicy } from '../simulation/types';
import { FarmDatasetRecord, buildFieldGridAndScoutFromDataset } from './datasetTypes';

export type DatasetDockMode = 'NATIVE' | 'SINGLE_DOCK' | 'CORNERS';

export interface DatasetEvaluationRow {
  datasetId: string;
  datasetName: string;
  cropType: string;
  chemicalMode: ChemicalMode;
  dockModeUsed: 'SINGLE_DOCK' | 'CORNERS';
  targetCells: number;
  avgChmMeters: number;
  maxChmMeters: number;
  rows: BenchmarkComparisonRow[];
  winnerByEnergy: PlannerAlgorithm;
  winnerByTime: PlannerAlgorithm;
  bestEnergy: number;
  bestTimeSec: number;
  bestSavingsVsGreedyPct: number;
}

export interface AlgorithmPortfolioSolution {
  k: number;
  algorithms: PlannerAlgorithm[];
  meanRegretPct: number;
  maxRegretPct: number;
  oracleCapturePct: number;
  avgSavingsVsGreedyPct: number;
  winsPerAlgorithm: Record<PlannerAlgorithm, number>;
}

export interface DatasetSuiteSummary {
  evaluations: DatasetEvaluationRow[];
  portfolios: AlgorithmPortfolioSolution[];
  recommendedSet3: AlgorithmPortfolioSolution;
}

export interface EvaluateDatasetSuiteOptions {
  fleetSize?: FleetSize;
  dockMode?: DatasetDockMode;
  chemicalModeOverride?: ChemicalMode;
  exclusionPolicy?: ExclusionPolicy;
  energyConfig?: EnergyConfig;
  windConfig?: WindConfig;
  algorithms?: PlannerAlgorithm[];
}

export function evaluateDatasetSuite(
  datasets: readonly FarmDatasetRecord[],
  options: EvaluateDatasetSuiteOptions = {}
): DatasetSuiteSummary {
  const fleetSize: FleetSize = options.fleetSize ?? 4;
  const dockMode: DatasetDockMode = options.dockMode ?? 'NATIVE';
  const exclusionPolicy: ExclusionPolicy = options.exclusionPolicy ?? 'STRICT_OBSTACLE';
  const energyConfig = options.energyConfig ?? DEFAULT_ENERGY_CONFIG;
  const windConfig = options.windConfig ?? DEFAULT_WIND_CONFIG;
  const algorithms = options.algorithms ?? [...ALL_ALGORITHMS];

  const evaluations: DatasetEvaluationRow[] = datasets.map((ds) => {
    const chemMode = options.chemicalModeOverride ?? ds.recommendedChemicalMode;
    const dockPresetOverride =
      dockMode === 'NATIVE' ? ds.recommendedDockMode : dockMode;
    const compiled = buildFieldGridAndScoutFromDataset(
      ds,
      chemMode,
      exclusionPolicy,
      dockPresetOverride
    );

    const dockAssignments =
      dockPresetOverride === 'SINGLE_DOCK' ? [0, 0, 0, 0] : [0, 1, 2, 3];

    const rows = compareAlgorithmsOnField(
      compiled.operationalGrid,
      energyConfig,
      windConfig,
      algorithms,
      fleetSize,
      dockAssignments
    );

    const byEnergy = [...rows].sort(
      (a, b) => a.metrics.totalEnergy - b.metrics.totalEnergy
    );
    const byTime = [...rows].sort(
      (a, b) => a.metrics.totalMissionTimeSec - b.metrics.totalMissionTimeSec
    );
    const bestE = byEnergy[0];
    const bestT = byTime[0];

    return {
      datasetId: ds.id,
      datasetName: ds.name,
      cropType: ds.cropType,
      chemicalMode: chemMode,
      dockModeUsed: dockPresetOverride,
      targetCells: compiled.compileSummary.targetSprayCells,
      avgChmMeters: compiled.heightSummary.avgChmMeters,
      maxChmMeters: compiled.heightSummary.maxChmMeters,
      rows,
      winnerByEnergy: bestE.algorithm,
      winnerByTime: bestT.algorithm,
      bestEnergy: bestE.metrics.totalEnergy,
      bestTimeSec: bestT.metrics.totalMissionTimeSec,
      bestSavingsVsGreedyPct: bestE.energySavingsVsBaselinePercent,
    };
  });

  const portfolios = [1, 2, 3, 4].map((k) =>
    findOptimalAlgorithmSet(evaluations, k, algorithms)
  );
  const recommendedSet3 = portfolios[2] ?? portfolios[portfolios.length - 1];

  return {
    evaluations,
    portfolios,
    recommendedSet3,
  };
}

function generateCombinations<T>(items: readonly T[], k: number): T[][] {
  const result: T[][] = [];
  const current: T[] = [];
  const backtrack = (start: number) => {
    if (current.length === k) {
      result.push([...current]);
      return;
    }
    for (let i = start; i < items.length; i++) {
      current.push(items[i]);
      backtrack(i + 1);
      current.pop();
    }
  };
  backtrack(0);
  return result;
}

/**
 * Exact combinatorial subset selection over all k-subsets of algorithms to find
 * the portfolio minimizing mean & worst-case energy regret across all farms.
 */
export function findOptimalAlgorithmSet(
  evaluations: readonly DatasetEvaluationRow[],
  k: number,
  candidateAlgorithms: readonly PlannerAlgorithm[] = ALL_ALGORITHMS
): AlgorithmPortfolioSolution {
  const safeK = Math.max(1, Math.min(candidateAlgorithms.length, k));
  const subsets = generateCombinations(candidateAlgorithms, safeK);

  let bestSubset = subsets[0] ?? [candidateAlgorithms[0]];
  let bestMeanRegret = Number.POSITIVE_INFINITY;
  let bestMaxRegret = Number.POSITIVE_INFINITY;
  let bestSavings = 0;

  for (const subset of subsets) {
    let regretSum = 0;
    let maxRegret = 0;
    let savingsSum = 0;

    for (const ev of evaluations) {
      const greedyRow = ev.rows.find((r) => r.algorithm === 'GREEDY_BASELINE');
      const greedyEnergy = greedyRow?.metrics.totalEnergy ?? ev.bestEnergy;
      let subsetBest = Number.POSITIVE_INFINITY;
      for (const algo of subset) {
        const row = ev.rows.find((r) => r.algorithm === algo);
        if (row && row.metrics.totalEnergy < subsetBest) {
          subsetBest = row.metrics.totalEnergy;
        }
      }
      const regretPct =
        ev.bestEnergy > 0
          ? Math.max(0, ((subsetBest - ev.bestEnergy) / ev.bestEnergy) * 100)
          : 0;
      const savingsPct =
        greedyEnergy > 0 ? ((greedyEnergy - subsetBest) / greedyEnergy) * 100 : 0;
      regretSum += regretPct;
      if (regretPct > maxRegret) maxRegret = regretPct;
      savingsSum += savingsPct;
    }

    const meanRegret = evaluations.length > 0 ? regretSum / evaluations.length : 0;
    const avgSavings = evaluations.length > 0 ? savingsSum / evaluations.length : 0;

    if (
      meanRegret < bestMeanRegret - 1e-6 ||
      (Math.abs(meanRegret - bestMeanRegret) <= 1e-6 && maxRegret < bestMaxRegret)
    ) {
      bestSubset = subset;
      bestMeanRegret = meanRegret;
      bestMaxRegret = maxRegret;
      bestSavings = avgSavings;
    }
  }

  const winsPerAlgorithm: Record<PlannerAlgorithm, number> = {
    GREEDY_BASELINE: 0,
    BOUSTROPHEDON_SWEEP: 0,
    ASTAR_BACKTRACK: 0,
    DP_HELD_KARP: 0,
    PROPOSED_FLOW_STC_V3: 0,
    SA_2OPT_VRA: 0,
  };

  for (const ev of evaluations) {
    let winner = bestSubset[0];
    let minE = Number.POSITIVE_INFINITY;
    for (const algo of bestSubset) {
      const row = ev.rows.find((r) => r.algorithm === algo);
      if (row && row.metrics.totalEnergy < minE) {
        minE = row.metrics.totalEnergy;
        winner = algo;
      }
    }
    winsPerAlgorithm[winner]++;
  }

  return {
    k: safeK,
    algorithms: bestSubset,
    meanRegretPct: Number(bestMeanRegret.toFixed(2)),
    maxRegretPct: Number(bestMaxRegret.toFixed(2)),
    oracleCapturePct: Number(Math.max(0, 100 - bestMeanRegret).toFixed(2)),
    avgSavingsVsGreedyPct: Number(bestSavings.toFixed(2)),
    winsPerAlgorithm,
  };
}
