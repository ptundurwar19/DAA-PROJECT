import React, { useRef, useState } from 'react';
import {
  ALGORITHM_CATALOG,
  ALL_ALGORITHMS,
  BenchmarkComparisonRow,
  EnergyConfig,
  FleetSize,
  PlannerAlgorithm,
  SimulationRunRecord,
  WindConfig,
  formatMissionDuration,
} from '../simulation/plannerTypes';
import { ChemicalMode, TopologyType } from '../simulation/types';
import { FieldGrid } from '../simulation/FieldGrid';
import { compareAlgorithmsOnField } from '../simulation/planners';
import { generateOpenAcreage } from '../environments/openField';
import { generateStructuredOrchard } from '../environments/orchardField';
import { generatePatchyHotspotsField } from '../environments/patchyHotspotField';
import { generateTerracedMazeField } from '../environments/terracedMazeField';
import { generateSlopedVraField } from '../environments/slopedVraField';
import {
  DatasetDockMode,
  DatasetSuiteSummary,
  FARM_DATASET_LIBRARY,
  FarmDatasetRecord,
  evaluateDatasetSuite,
  parseExternalDatasetFile,
} from '../datasets';
import { ResultsLedger } from './ResultsLedger';
import {
  BarChart3,
  Cpu,
  Download,
  FlaskConical,
  Trophy,
  BookOpen,
  Layers,
  Database,
  Upload,
} from 'lucide-react';

interface BenchmarkLabProps {
  baseGrid: FieldGrid;
  topology: TopologyType;
  seed: number;
  fleetSize: FleetSize;
  windConfig: WindConfig;
  energyConfig: EnergyConfig;
  selectedCompareAlgos: PlannerAlgorithm[];
  onToggleCompareAlgo: (algo: PlannerAlgorithm) => void;
  comparisonRows: BenchmarkComparisonRow[] | null;
  comparisonSource: 'TS' | 'CPP14' | null;
  isComparingCpp: boolean;
  onRunComparison: (useCpp: boolean) => void;
  onExportCsv: () => void;
  runHistory: SimulationRunRecord[];
  onClearHistory: () => void;
  onExportHistoryCsv: () => void;
  onLoadDatasetToWorkbench?: (dataset: FarmDatasetRecord, dockMode: DatasetDockMode) => void;
}

interface MultiFieldRow {
  topology: string;
  winner: PlannerAlgorithm;
  avgEnergies: Record<PlannerAlgorithm, number>;
  bestSavingsPct: number;
}

export const BenchmarkLab: React.FC<BenchmarkLabProps> = ({
  topology,
  seed,
  fleetSize,
  windConfig,
  energyConfig,
  selectedCompareAlgos,
  onToggleCompareAlgo,
  comparisonRows,
  comparisonSource,
  isComparingCpp,
  onRunComparison,
  onExportCsv,
  runHistory,
  onClearHistory,
  onExportHistoryCsv,
  onLoadDatasetToWorkbench,
}) => {
  const [subTab, setSubTab] = useState<'ACTIVE' | 'DATASETS' | 'MATRIX' | 'LEDGER' | 'RESEARCH'>('ACTIVE');
  const [matrixRows, setMatrixRows] = useState<MultiFieldRow[] | null>(null);
  const [isRunningMatrix, setIsRunningMatrix] = useState(false);

  const [datasetsList, setDatasetsList] = useState<FarmDatasetRecord[]>(() => [
    ...FARM_DATASET_LIBRARY,
  ]);
  const [datasetDockMode, setDatasetDockMode] = useState<DatasetDockMode>('NATIVE');
  const [datasetChemMode, setDatasetChemMode] = useState<'AUTO' | ChemicalMode>('AUTO');
  const [datasetSuite, setDatasetSuite] = useState<DatasetSuiteSummary | null>(null);
  const [isRunningDatasets, setIsRunningDatasets] = useState(false);
  const [importError, setImportError] = useState<string | null>(null);
  const fileInputRef = useRef<HTMLInputElement | null>(null);

  const handleRunDatasetSuite = () => {
    setIsRunningDatasets(true);
    window.setTimeout(() => {
      const res = evaluateDatasetSuite(datasetsList, {
        fleetSize,
        dockMode: datasetDockMode,
        chemicalModeOverride: datasetChemMode === 'AUTO' ? undefined : datasetChemMode,
        energyConfig,
        windConfig,
      });
      setDatasetSuite(res);
      setIsRunningDatasets(false);
    }, 20);
  };

  const handleDatasetUpload = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    if (!file) return;
    setImportError(null);
    try {
      const text = await file.text();
      const parsed = parseExternalDatasetFile(file.name, text);
      setDatasetsList((prev) => [parsed, ...prev]);
      setDatasetSuite(null);
    } catch (err) {
      setImportError(err instanceof Error ? err.message : 'Failed to parse dataset file');
    }
    e.target.value = '';
  };

  const handleRunMultiFieldMatrix = () => {
    setIsRunningMatrix(true);
    window.setTimeout(() => {
      const seeds = [1, 2, 3, 4, 5];
      const suites: { name: string; gen: (s: number) => FieldGrid }[] = [
        { name: 'Row-Crop Commercial Farm', gen: (s) => generateOpenAcreage({ seed: s, sparsePylonCount: 6 }) },
        {
          name: 'Orchard Blocks & Windbreaks',
          gen: (s) => generateStructuredOrchard({ seed: s, rowSpacing: 4, passageFrequency: 0.25, barrierClusters: 2 }),
        },
        { name: 'Spot-Spray Pest Plots', gen: (s) => generatePatchyHotspotsField({ seed: s, patchCount: 15 }) },
        { name: 'Terraced Hillside & Bunds', gen: (s) => generateTerracedMazeField({ seed: s }) },
        { name: 'Sloped Contour Row-Crop', gen: (s) => generateSlopedVraField({ seed: s }) },
      ];

      const out: MultiFieldRow[] = suites.map((suite) => {
        const sums: Record<PlannerAlgorithm, number> = {
          GREEDY_BASELINE: 0,
          BOUSTROPHEDON_SWEEP: 0,
          ASTAR_BACKTRACK: 0,
          DP_HELD_KARP: 0,
          PROPOSED_FLOW_STC_V3: 0,
          SA_2OPT_VRA: 0,
        };
        for (const s of seeds) {
          const g = suite.gen(s);
          const rows = compareAlgorithmsOnField(g, energyConfig, windConfig, ALL_ALGORITHMS, fleetSize);
          for (const r of rows) {
            sums[r.algorithm] += r.metrics.totalEnergy;
          }
        }
        const avgs = { ...sums };
        let winner: PlannerAlgorithm = 'GREEDY_BASELINE';
        let bestE = Number.POSITIVE_INFINITY;
        for (const algo of ALL_ALGORITHMS) {
          avgs[algo] = sums[algo] / seeds.length;
          if (avgs[algo] < bestE) {
            bestE = avgs[algo];
            winner = algo;
          }
        }
        const baseE = avgs.GREEDY_BASELINE;
        const bestSavingsPct = baseE > 0 ? ((baseE - bestE) / baseE) * 100 : 0;
        return { topology: suite.name, winner, avgEnergies: avgs, bestSavingsPct };
      });

      setMatrixRows(out);
      setIsRunningMatrix(false);
    }, 20);
  };

  const bestActiveAlgo = comparisonRows
    ? [...comparisonRows].sort((a, b) => a.metrics.totalEnergy - b.metrics.totalEnergy)[0]?.algorithm
    : null;

  return (
    <div className="max-w-7xl w-full mx-auto px-4 py-5 sm:px-6 flex flex-col gap-5">
      {/* Top Benchmark Lab Header & Sub-Navigation */}
      <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-wrap items-center justify-between gap-3">
        <div>
          <h2 className="text-sm sm:text-base font-bold font-mono text-white flex items-center gap-2">
            <FlaskConical className="w-4 h-4 text-violet-400" />
            <span>DAA Benchmark &amp; Empirical Evaluation Lab</span>
          </h2>
          <p className="text-[11px] font-mono text-slate-400 mt-0.5">
            Separated from live mission sim • Active Config: {topology} (#{seed}) • {fleetSize} UAV(s) • Wind{' '}
            {windConfig.windStrength > 0
              ? `${['N', 'E', 'S', 'W'][windConfig.windDirection]} ${Math.round(windConfig.windStrength * 100)}%`
              : 'Calm'}
          </p>
        </div>

        <div className="flex flex-wrap bg-slate-950 p-1 rounded-xl border border-slate-800 text-[11px] font-mono gap-1">
          {(
            [
              { id: 'ACTIVE', label: 'Active Field Bench' },
              { id: 'DATASETS', label: `Datasets & Algo Set (${datasetsList.length})` },
              { id: 'MATRIX', label: '5-Field Matrix' },
              { id: 'LEDGER', label: `Run Ledger (${runHistory.length})` },
              { id: 'RESEARCH', label: 'DAA & Research Gaps' },
            ] as const
          ).map((t) => (
            <button
              key={t.id}
              type="button"
              onClick={() => setSubTab(t.id)}
              className={`px-3 py-1.5 rounded-lg transition-colors ${
                subTab === t.id
                  ? 'bg-violet-500/20 text-violet-300 border border-violet-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              {t.label}
            </button>
          ))}
        </div>
      </div>

      {/* Subtab 1: Active Field 6-Algorithm Benchmark */}
      {subTab === 'ACTIVE' && (
        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-col gap-4">
          <div className="flex flex-wrap items-center justify-between gap-3">
            <div className="flex items-center gap-2 text-xs font-mono font-semibold text-slate-200">
              <BarChart3 className="w-4 h-4 text-cyan-400" />
              <span>
                Compare Algorithms ({selectedCompareAlgos.length}/6)
                {comparisonSource && (
                  <span className="ml-2 text-[10px] px-1.5 py-0.5 rounded bg-slate-800 text-cyan-300">
                    {comparisonSource === 'CPP14' ? 'Native C++14 Engine' : 'In-Browser TS Engine'}
                  </span>
                )}
              </span>
            </div>

            <div className="flex items-center gap-2">
              <button
                type="button"
                onClick={() => onRunComparison(false)}
                className="px-3 py-1.5 bg-cyan-500/20 hover:bg-cyan-500/30 text-cyan-300 border border-cyan-500/40 rounded-lg text-xs font-mono font-semibold transition-colors"
              >
                Run TS Benchmark
              </button>
              <button
                type="button"
                disabled={isComparingCpp}
                onClick={() => onRunComparison(true)}
                className="flex items-center gap-1.5 px-3 py-1.5 bg-emerald-500/20 hover:bg-emerald-500/30 disabled:opacity-50 text-emerald-300 border border-emerald-500/40 rounded-lg text-xs font-mono font-semibold transition-colors"
                title="Execute native C++14 uav_v3.exe binary via Vite bridge"
              >
                <Cpu className="w-3.5 h-3.5" />
                <span>{isComparingCpp ? 'Running...' : 'Run C++14 Engine'}</span>
              </button>
              {comparisonRows && (
                <button
                  type="button"
                  onClick={onExportCsv}
                  className="flex items-center gap-1 px-2.5 py-1.5 bg-slate-800 hover:bg-slate-700 text-slate-200 border border-slate-700 rounded-lg text-xs font-mono"
                >
                  <Download className="w-3.5 h-3.5" />
                  <span>CSV</span>
                </button>
              )}
            </div>
          </div>

          <div className="flex flex-wrap gap-1.5">
            {ALL_ALGORITHMS.map((id) => {
              const checked = selectedCompareAlgos.includes(id);
              return (
                <button
                  key={id}
                  type="button"
                  onClick={() => onToggleCompareAlgo(id)}
                  className={`px-2.5 py-1 rounded-lg text-[11px] font-mono border transition-colors ${
                    checked
                      ? 'bg-slate-800 text-cyan-300 border-cyan-500/40'
                      : 'bg-slate-950 text-slate-500 border-slate-800 hover:text-slate-300'
                  }`}
                >
                  {checked ? '✓ ' : '+ '}
                  {ALGORITHM_CATALOG[id].shortName}
                </button>
              );
            })}
          </div>

          {comparisonRows ? (
            <div className="overflow-x-auto">
              <table className="w-full text-left border-collapse text-xs font-mono">
                <thead>
                  <tr className="border-b border-slate-800 text-slate-400">
                    <th className="py-2 pr-3">Algorithm</th>
                    <th className="py-2 px-2">DAA Paradigm</th>
                    <th className="py-2 px-2 text-right">Cov%</th>
                    <th className="py-2 px-2 text-right">Energy</th>
                    <th className="py-2 px-2 text-right">Saved</th>
                    <th className="py-2 px-2 text-right">Turns</th>
                    <th className="py-2 px-2 text-right">Rev%</th>
                    <th className="py-2 px-2 text-right">HotLat</th>
                    <th className="py-2 px-2 text-right">SprayEff</th>
                    <th className="py-2 px-2 text-right">Time (Chg/Ref)</th>
                    <th className="py-2 pl-2 text-right">ms</th>
                  </tr>
                </thead>
                <tbody>
                  {comparisonRows.map((row) => {
                    const isWinner = row.algorithm === bestActiveAlgo;
                    const saved = row.energySavingsVsBaselinePercent;
                    const meta = ALGORITHM_CATALOG[row.algorithm];
                    return (
                      <tr
                        key={row.algorithm}
                        className={`border-b border-slate-800/60 ${
                          isWinner ? 'bg-emerald-950/30 text-emerald-200 font-semibold' : 'text-slate-300'
                        }`}
                      >
                        <td className="py-2 pr-3 flex items-center gap-1.5">
                          {isWinner && <Trophy className="w-3.5 h-3.5 text-emerald-400 shrink-0" />}
                          <span>{meta.shortName}</span>
                        </td>
                        <td className="py-2 px-2 text-slate-400 text-[11px]">{meta.syllabusTag}</td>
                        <td className="py-2 px-2 text-right">{row.metrics.coveragePercent.toFixed(1)}%</td>
                        <td className="py-2 px-2 text-right text-amber-300">
                          {row.metrics.totalEnergy.toFixed(1)}
                        </td>
                        <td
                          className={`py-2 px-2 text-right ${
                            saved > 0 ? 'text-emerald-400' : 'text-slate-400'
                          }`}
                        >
                          {row.algorithm === 'GREEDY_BASELINE'
                            ? '—'
                            : `${saved >= 0 ? '+' : ''}${saved.toFixed(1)}%`}
                        </td>
                        <td className="py-2 px-2 text-right">{row.metrics.totalTurns90}</td>
                        <td className="py-2 px-2 text-right">{row.metrics.revisitPercent.toFixed(1)}%</td>
                        <td className="py-2 px-2 text-right">{row.metrics.avgHotspotLatency.toFixed(0)}t</td>
                        <td className="py-2 px-2 text-right">{row.metrics.sprayEfficiencyPercent.toFixed(1)}%</td>
                        <td className="py-2 px-2 text-right text-cyan-300">
                          {formatMissionDuration(row.metrics.totalMissionTimeSec)}
                          <span className="text-[10px] text-slate-500 ml-1">
                            ({Math.round(row.metrics.batteryChargeTimeSec)}s/{Math.round(row.metrics.tankRefillTimeSec)}s)
                          </span>
                        </td>
                        <td className="py-2 pl-2 text-right">{row.metrics.computeTimeMs.toFixed(1)}</td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
            </div>
          ) : (
            <div className="bg-slate-950/70 border border-slate-800 rounded-lg p-5 text-center text-xs font-mono text-slate-400">
              Click <strong className="text-cyan-300">Run TS Benchmark</strong> (supports all custom Field Designer edits) or{' '}
              <strong className="text-emerald-300">Run C++14 Engine</strong> to evaluate all selected paradigms on the active field.
            </div>
          )}
        </div>
      )}

      {/* Subtab 1b: Multi-Farm Dataset Suite & Best Algorithm Portfolio */}
      {subTab === 'DATASETS' && (
        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-col gap-4">
          <div className="flex flex-wrap items-center justify-between gap-3">
            <div>
              <h3 className="text-xs font-mono font-semibold text-slate-200 flex items-center gap-2">
                <Database className="w-4 h-4 text-emerald-400" />
                <span>Multi-Farm Dataset Suite &amp; Best Algorithm Set Finder</span>
              </h3>
              <p className="text-[11px] font-mono text-slate-400 mt-0.5">
                Tests all 6 DAA solvers across {datasetsList.length} farm datasets (with DSM-DTM CHM heights, realistic charge/refill times &amp; 1-Dock contention) to find the optimal set of algorithms.
              </p>
            </div>

            <div className="flex flex-wrap items-center gap-2 text-[11px] font-mono">
              <input
                ref={fileInputRef}
                type="file"
                accept=".json,.csv,.asc,.txt"
                onChange={handleDatasetUpload}
                className="hidden"
              />
              <button
                type="button"
                onClick={() => fileInputRef.current?.click()}
                className="flex items-center gap-1 px-2.5 py-1.5 bg-slate-800 hover:bg-slate-700 text-cyan-300 border border-slate-700 rounded-lg"
                title="Import external .json, .csv, or ESRI .asc farm dataset"
              >
                <Upload className="w-3.5 h-3.5" />
                <span>Import CSV/ASC/JSON</span>
              </button>

              <select
                value={datasetDockMode}
                onChange={(e) => setDatasetDockMode(e.target.value as DatasetDockMode)}
                className="bg-slate-950 border border-slate-700 rounded-lg px-2 py-1.5 text-slate-200"
              >
                <option value="NATIVE">Dock: Dataset Native</option>
                <option value="SINGLE_DOCK">Dock: Force 1-Dock Multi-UAV</option>
                <option value="CORNERS">Dock: Force 4-Dock Corners</option>
              </select>

              <select
                value={datasetChemMode}
                onChange={(e) => setDatasetChemMode(e.target.value as 'AUTO' | ChemicalMode)}
                className="bg-slate-950 border border-slate-700 rounded-lg px-2 py-1.5 text-slate-200"
              >
                <option value="AUTO">Target: Farm Native</option>
                <option value="FERTILIZER">All: Fertilizer</option>
                <option value="PESTICIDE">All: Pesticide</option>
                <option value="WEEDICIDE">All: Weedicide</option>
              </select>

              <button
                type="button"
                disabled={isRunningDatasets}
                onClick={handleRunDatasetSuite}
                className="px-3 py-1.5 bg-emerald-500/20 hover:bg-emerald-500/30 disabled:opacity-50 text-emerald-300 border border-emerald-500/40 rounded-lg font-semibold"
              >
                {isRunningDatasets ? 'Evaluating Farms...' : `Run ${datasetsList.length}-Farm Suite`}
              </button>
            </div>
          </div>

          {importError && (
            <div className="text-[11px] font-mono text-red-300 bg-red-950/30 border border-red-500/40 rounded-lg px-3 py-1.5">
              Import error: {importError}
            </div>
          )}

          {/* Dataset Registry Cards */}
          <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-2 text-[10px] font-mono">
            {datasetsList.map((ds) => (
              <div
                key={ds.id}
                className="bg-slate-950/80 border border-slate-800 rounded-lg p-2.5 flex flex-col justify-between gap-1.5"
              >
                <div>
                  <div className="flex items-center justify-between gap-1">
                    <span className="font-bold text-slate-100 truncate" title={ds.name}>
                      {ds.name}
                    </span>
                    <span className="px-1.5 py-0.5 rounded bg-slate-900 border border-slate-700 text-cyan-300 shrink-0">
                      {ds.recommendedChemicalMode.slice(0, 4)}
                    </span>
                  </div>
                  <div className="text-slate-400 mt-0.5 truncate">{ds.cropType} • {ds.region}</div>
                  <div className="text-slate-500 mt-0.5 line-clamp-2">{ds.sourceReference}</div>
                </div>
                {onLoadDatasetToWorkbench && (
                  <button
                    type="button"
                    onClick={() => onLoadDatasetToWorkbench(ds, datasetDockMode)}
                    className="w-full py-1 rounded bg-slate-900 hover:bg-cyan-500/20 text-cyan-300 border border-slate-800 hover:border-cyan-500/40 font-semibold transition-colors"
                  >
                    Load Farm to Canvas
                  </button>
                )}
              </div>
            ))}
          </div>

          {/* Optimal Algorithm Set (k=1..4) Cards */}
          {datasetSuite && (
            <div className="flex flex-col gap-3">
              <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-2.5 text-[11px] font-mono">
                {datasetSuite.portfolios.map((p) => (
                  <div
                    key={p.k}
                    className={`rounded-lg p-3 border flex flex-col gap-1.5 ${
                      p.k === 3
                        ? 'bg-emerald-950/25 border-emerald-500/50'
                        : 'bg-slate-950/80 border-slate-800'
                    }`}
                  >
                    <div className="flex items-center justify-between">
                      <span className="font-bold text-white">
                        Best Set of {p.k} Algo{p.k > 1 ? 's' : ''}
                      </span>
                      <span className="text-emerald-300 font-bold">
                        {p.oracleCapturePct.toFixed(1)}% Opt
                      </span>
                    </div>
                    <div className="text-[10px] text-cyan-300 font-semibold">
                      {p.algorithms.map((a) => ALGORITHM_CATALOG[a].shortName).join(' + ')}
                    </div>
                    <div className="text-[10px] text-slate-400">
                      Mean Regret: <strong className="text-slate-200">{p.meanRegretPct.toFixed(2)}%</strong> • Max:{' '}
                      <strong className="text-amber-300">{p.maxRegretPct.toFixed(2)}%</strong>
                    </div>
                    <div className="text-[10px] text-emerald-400">
                      Avg Saved vs Greedy: +{p.avgSavingsVsGreedyPct.toFixed(1)}%
                    </div>
                  </div>
                ))}
              </div>

              <div className="overflow-x-auto">
                <table className="w-full text-left border-collapse text-xs font-mono">
                  <thead>
                    <tr className="border-b border-slate-800 text-slate-400">
                      <th className="py-2 pr-3">Farm Dataset</th>
                      <th className="py-2 px-2">Mode / Dock</th>
                      <th className="py-2 px-2 text-right">Avg CHM</th>
                      {ALL_ALGORITHMS.map((a) => (
                        <th key={a} className="py-2 px-2 text-right">
                          {ALGORITHM_CATALOG[a].shortName}
                        </th>
                      ))}
                      <th className="py-2 pl-3 text-right">Best Algo &amp; Time</th>
                    </tr>
                  </thead>
                  <tbody>
                    {datasetSuite.evaluations.map((ev) => (
                      <tr key={ev.datasetId} className="border-b border-slate-800/60 text-slate-300">
                        <td className="py-2 pr-3 font-semibold text-white">{ev.datasetName}</td>
                        <td className="py-2 px-2 text-[10px] text-slate-400">
                          {ev.chemicalMode.slice(0, 4)} • {ev.dockModeUsed === 'SINGLE_DOCK' ? '1-Dock' : '4-Dock'}
                        </td>
                        <td className="py-2 px-2 text-right text-sky-300">
                          {ev.avgChmMeters.toFixed(2)}m
                        </td>
                        {ALL_ALGORITHMS.map((a) => {
                          const r = ev.rows.find((row) => row.algorithm === a);
                          const isWin = a === ev.winnerByEnergy;
                          return (
                            <td
                              key={a}
                              className={`py-2 px-2 text-right ${
                                isWin ? 'text-emerald-300 font-bold bg-emerald-950/30' : 'text-slate-400'
                              }`}
                            >
                              {r ? r.metrics.totalEnergy.toFixed(0) : '—'}
                            </td>
                          );
                        })}
                        <td className="py-2 pl-3 text-right">
                          <span className="inline-flex items-center gap-1 px-2 py-0.5 rounded bg-emerald-500/15 text-emerald-300 border border-emerald-500/30 text-[10px] font-bold">
                            <Trophy className="w-3 h-3" />
                            {ALGORITHM_CATALOG[ev.winnerByEnergy].shortName} (+{ev.bestSavingsVsGreedyPct.toFixed(1)}%) • {formatMissionDuration(ev.bestTimeSec)}
                          </span>
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </div>
          )}
        </div>
      )}

      {/* Subtab 2: 5-Field Winner Matrix */}
      {subTab === 'MATRIX' && (
        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-col gap-4">
          <div className="flex flex-wrap items-center justify-between gap-3">
            <div>
              <h3 className="text-xs font-mono font-semibold text-slate-200 flex items-center gap-2">
                <Layers className="w-4 h-4 text-amber-400" />
                <span>Multi-Topology Winner Matrix (5 Field Types × 5 Seeds)</span>
              </h3>
              <p className="text-[11px] font-mono text-slate-400 mt-0.5">
                Empirically demonstrates how different field structures favor different DAA algorithms.
              </p>
            </div>
            <button
              type="button"
              disabled={isRunningMatrix}
              onClick={handleRunMultiFieldMatrix}
              className="px-3 py-1.5 bg-amber-500/20 hover:bg-amber-500/30 disabled:opacity-50 text-amber-300 border border-amber-500/40 rounded-lg text-xs font-mono font-semibold"
            >
              {isRunningMatrix ? 'Running 25 Missions...' : 'Run 5-Field DAA Matrix'}
            </button>
          </div>

          {matrixRows ? (
            <div className="overflow-x-auto">
              <table className="w-full text-left border-collapse text-xs font-mono">
                <thead>
                  <tr className="border-b border-slate-800 text-slate-400">
                    <th className="py-2 pr-3">Field Topology</th>
                    {ALL_ALGORITHMS.map((a) => (
                      <th key={a} className="py-2 px-2 text-right">
                        {ALGORITHM_CATALOG[a].shortName}
                      </th>
                    ))}
                    <th className="py-2 pl-3 text-right">Winner (Saved%)</th>
                  </tr>
                </thead>
                <tbody>
                  {matrixRows.map((row) => (
                    <tr key={row.topology} className="border-b border-slate-800/60 text-slate-300">
                      <td className="py-2.5 pr-3 font-semibold text-white">{row.topology}</td>
                      {ALL_ALGORITHMS.map((a) => {
                        const isWin = a === row.winner;
                        return (
                          <td
                            key={a}
                            className={`py-2.5 px-2 text-right ${
                              isWin ? 'text-emerald-300 font-bold bg-emerald-950/30' : 'text-slate-400'
                            }`}
                          >
                            {row.avgEnergies[a].toFixed(0)}
                          </td>
                        );
                      })}
                      <td className="py-2.5 pl-3 text-right">
                        <span className="inline-flex items-center gap-1 px-2 py-0.5 rounded bg-emerald-500/15 text-emerald-300 border border-emerald-500/30 text-[11px] font-bold">
                          <Trophy className="w-3 h-3" />
                          {ALGORITHM_CATALOG[row.winner].shortName} (+{row.bestSavingsPct.toFixed(1)}%)
                        </span>
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          ) : (
            <div className="bg-slate-950/70 border border-slate-800 rounded-lg p-5 text-center text-xs font-mono text-slate-400">
              Click <strong className="text-amber-300">Run 5-Field DAA Matrix</strong> to verify why no single algorithm dominates every agricultural terrain.
            </div>
          )}
        </div>
      )}

      {/* Subtab 3: Run Ledger */}
      {subTab === 'LEDGER' && (
        <ResultsLedger
          runs={runHistory}
          onClear={onClearHistory}
          onExportCsv={onExportHistoryCsv}
        />
      )}

      {/* Subtab 4: DAA Paradigms, CS3212 ILP Theory & Literature Citations */}
      {subTab === 'RESEARCH' && (
        <div className="flex flex-col gap-4">
          <div className="grid grid-cols-1 lg:grid-cols-2 gap-4">
            <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-col gap-3">
              <h3 className="text-xs font-mono font-bold text-cyan-300 flex items-center gap-2">
                <BookOpen className="w-4 h-4" />
                <span>CS3212 Units I–VI Algorithm Portfolio</span>
              </h3>
              <div className="text-[11px] text-slate-400 bg-slate-950/80 border border-slate-800 rounded-lg p-2.5">
                <strong className="text-amber-300">CS3212 Textbook-Grounded Innovation:</strong>{' '}
                Integrates <strong>Greedy + BFS</strong> (Baseline),{' '}
                <strong>Divide &amp; Conquer Spatial Bisection + Dijkstra</strong> (Unit II),{' '}
                <strong>Backtracking DFS + Wind/Slope A*</strong> (Unit I/IV),{' '}
                <strong>0/1 Knapsack + Held-Karp TSP DP</strong> (Unit III),{' '}
                <strong>Max-Flow + Prim&apos;s MST + Conflict-Free Dock Scheduling</strong> (Units IV/V, Proposed), and{' '}
                <strong>TSP Approx (Prim&apos;s MST + Matching + 2-Opt)</strong> (Units IV/V/VI) — plus{' '}
                <strong>1-Dock Small/Indian Farm Mode</strong>.
              </div>
              <div className="space-y-2 text-[11px]">
                {ALL_ALGORITHMS.map((id) => {
                  const m = ALGORITHM_CATALOG[id];
                  return (
                    <div key={id} className="bg-slate-950/70 border border-slate-800 rounded-lg p-2.5">
                      <div className="flex flex-wrap items-center justify-between gap-1 font-mono">
                        <span className="font-bold text-slate-100">{m.shortName}</span>
                        <span className="text-cyan-300 text-[10px]">{m.timeComplexity}</span>
                      </div>
                      <div className="text-[10px] font-mono text-emerald-400 mt-0.5">
                        {m.syllabusTag} • Wins: {m.bestForLabel}
                      </div>
                      <p className="text-slate-400 mt-1">{m.description}</p>
                    </div>
                  );
                })}
              </div>
            </div>

            <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-col gap-3">
              <h3 className="text-xs font-mono font-bold text-emerald-300 flex items-center gap-2">
                <FlaskConical className="w-4 h-4" />
                <span>Foundational Papers &amp; Precision-Ag Gaps</span>
              </h3>
              <div className="space-y-2.5 text-[11px] text-slate-300">
                <div className="bg-slate-950/70 border border-slate-800 rounded-lg p-3">
                  <div className="font-mono font-bold text-cyan-300 mb-1.5">
                    Key Academic References
                  </div>
                  <ul className="space-y-1.5 text-slate-400">
                    <li>
                      <strong className="text-slate-200">Choset (2000):</strong>{' '}
                      <em>Coverage of Known Spaces: The Boustrophedon Cellular Decomposition</em> — critical-point obstacle slicing into monotone sub-cells.
                    </li>
                    <li>
                      <strong className="text-slate-200">Gabriely &amp; Rimon (2002) / Hazon &amp; Kaminka (2008):</strong>{' '}
                      <em>Spanning Tree Coverage (STC / MSTC)</em> — O(V) non-backtracking perimeter walk around MST with fault robustness.
                    </li>
                    <li>
                      <strong className="text-slate-200">Kapoutsis, Chatzichristofis &amp; Kosmatopoulos (2017):</strong>{' '}
                      <em>DARP: Divide Areas Algorithm for Optimal Multi-Robot CPP</em> — iterative distance-weight partitioning for equal connected territories.
                    </li>
                    <li>
                      <strong className="text-slate-200">Di Franco &amp; Buttazzo (2016):</strong>{' '}
                      <em>Coverage Path Planning for UAVs with Energy &amp; Resolution Constraints</em> — turn/acceleration energy model &amp; online RTL safety check.
                    </li>
                    <li>
                      <strong className="text-slate-200">Golden &amp; Wong (1981) / EVRP-TSPWR:</strong>{' '}
                      <em>Capacitated Arc Routing &amp; Refueling</em> — finite chemical tank Q, payload mass drain, and depot refill scheduling.
                    </li>
                  </ul>
                </div>

                <div className="bg-slate-950/70 border border-slate-800 rounded-lg p-3">
                  <div className="font-mono font-bold text-amber-300 mb-1">
                    Open Problems &amp; QGC Limitations Addressed Here
                  </div>
                  <ul className="list-disc list-inside space-y-1 text-slate-400">
                    <li>
                      <strong>Multi-UAV Swarm Partitioning:</strong> Automated connected workload partitioning via <strong>DARP + Edmonds-Karp Min-Cut</strong>.
                    </li>
                    <li>
                      <strong>Coupled Payload Mass + Wind + Slope:</strong> Liquid tank depletion weight, anisotropic wind drift, and uphill climb energy.
                    </li>
                    <li>
                      <strong>Variable-Rate (VRA) + Tank-Constrained Sorties:</strong> <strong>0/1 Knapsack DP + MAV_CMD_DO_SET_SERVO</strong> PWM export.
                    </li>
                    <li>
                      <strong>Conflict-Free Dock Scheduling &amp; Faults:</strong> Unit IV interval scheduling minimizes hover wait; faults trigger zero-restart replanning.
                    </li>
                  </ul>
                </div>
              </div>
            </div>
          </div>

          {/* Unit VI: Formal ILP Model & NP-Hardness Reduction */}
          <div className="grid grid-cols-1 lg:grid-cols-2 gap-4">
            <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-col gap-2 text-[11px]">
              <h3 className="text-xs font-mono font-bold text-violet-300">
                Unit VI: Integer Linear Programming (ILP) Formulation
              </h3>
              <div className="bg-slate-950/80 border border-slate-800 rounded-lg p-3 font-mono text-[10px] text-slate-300 space-y-1.5 leading-relaxed">
                <div>
                  <span className="text-cyan-300 font-bold">Variables:</span>{' '}
                  <code>x[u,i,j,t] ∈ &#123;0,1&#125;</code> (flight),{' '}
                  <code>s[u,i,t] ∈ &#123;0,1&#125;</code> (spray),{' '}
                  <code>r[u,d,t] ∈ &#123;0,1&#125;</code> (dock refill),{' '}
                  <code>B[u,t], Q[u,t] ≥ 0</code> (battery &amp; tank)
                </div>
                <div>
                  <span className="text-emerald-300 font-bold">Objective:</span>{' '}
                  <code>min Σ_u,t (E_flight(i,j,Q[u,t],W) + E_turn·Δθ + E_spray·d_i·s[u,i,t] + E_hover·w[u,t]) + λ·T_makespan</code>
                </div>
                <div>
                  <span className="text-amber-300 font-bold">Constraints:</span>
                </div>
                <ul className="list-disc list-inside space-y-0.5 text-slate-400">
                  <li><code>Σ_u,t s[u,i,t] = 1</code> for all crop cells <code>i ∈ C_crop</code> (100% coverage)</li>
                  <li><code>x[u,i,j,t] = 0</code> if <code>i</code> or <code>j ∈ C_obs</code> (NFZ / Tree / Pylon / Strict Protected)</li>
                  <li><code>Q[u,t+1] = Q[u,t] - d_j·s[u,j,t+1]</code> (or <code>Q_max</code> when <code>r[u,d,t]=1</code>)</li>
                  <li><code>B[u,t+1] ≤ B[u,t] - E_step(t)</code>, <code>B[u,t] ≥ E_return(pos, Q[u,t])</code> (Di Franco RTL)</li>
                  <li><code>Σ_u r[u,d,t] ≤ C_pad</code> ∀ dock <code>d</code>, tick <code>t</code> (Conflict-Free Dock Pad Capacity)</li>
                </ul>
              </div>
            </div>

            <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-4 flex flex-col gap-2 text-[11px]">
              <h3 className="text-xs font-mono font-bold text-rose-300">
                Unit VI: NP-Hardness Reduction (HC / TSP &le;_P E-CPP)
              </h3>
              <div className="bg-slate-950/80 border border-slate-800 rounded-lg p-3 text-slate-300 space-y-2 leading-relaxed">
                <p>
                  <strong>Theorem:</strong> Decision version of Energy- &amp; Tank-Constrained Multi-UAV Coverage Path Planning (<strong>E-CPP</strong>) is <strong>NP-complete</strong>.
                </p>
                <p className="text-slate-400">
                  <strong>1. Membership in NP:</strong> Given candidate trajectories for <code>K</code> UAVs of bounded horizon <code>T</code>, simulating energy, tank depletion, obstacle avoidance, and coverage takes polynomial <code>O(K·T)</code> time.
                </p>
                <p className="text-slate-400">
                  <strong>2. Reduction from Grid Hamiltonian Cycle (HC &le;_P E-CPP):</strong> Given any planar grid graph <code>G=(V,E)</code> with <code>|V|=n</code> crop cells and obstacles at non-vertices, set <code>K=1</code>, <code>B_max = Q_max = ∞</code>, zero wind/slope, and unit demand. A tour of total energy <code>n · E_move</code> (zero revisits) exists if and only if <code>G</code> has a Hamiltonian Cycle. Adding finite tank <code>Q_max</code> and hotspot priorities further reduces from <strong>0/1 Knapsack</strong> and <strong>Capacitated VRP</strong>.
                </p>
              </div>
            </div>
          </div>
        </div>
      )}
    </div>
  );
};
