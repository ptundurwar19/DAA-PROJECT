import React, { useState } from 'react';
import { ConnectivityValidationResult } from '../simulation/types';
import {
  ALGORITHM_CATALOG,
  BenchmarkComparisonRow,
  MissionMetrics,
  PlannerAlgorithm,
  SimulationRunRecord,
  UAVSnapshot,
} from '../simulation/plannerTypes';
import { ResultsLedger } from './ResultsLedger';
import {
  BarChart3,
  BatteryCharging,
  CheckCircle2,
  AlertTriangle,
  Zap,
  Clock,
  Cpu,
  Download,
} from 'lucide-react';

interface TelemetryHUDProps {
  coveredCrop: number;
  totalCrop: number;
  currentTick: number;
  currentEnergy: number;
  currentTurns: number;
  hoverWaitTicks: number;
  uavs: UAVSnapshot[];
  finalMetrics: MissionMetrics | null;
  connectivity: ConnectivityValidationResult;
  minCutSize: number;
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
}

const ALL_ALGOS: PlannerAlgorithm[] = [
  'GREEDY_BASELINE',
  'DIJKSTRA_SWEEP',
  'ASTAR_BACKTRACK',
  'DP_HELD_KARP',
  'PROPOSED_FLOW_STC_V3',
];

const STATUS_LABELS: Record<UAVSnapshot['status'], string> = {
  COVERING: 'ACTIVE',
  RETURNING: 'RETURN',
  RECHARGING: 'CHARGE',
  COMPLETED: 'DONE',
  FAULTED: 'FAULT',
};

export const TelemetryHUD: React.FC<TelemetryHUDProps> = ({
  coveredCrop,
  totalCrop,
  currentTick,
  currentEnergy,
  currentTurns,
  hoverWaitTicks,
  uavs,
  finalMetrics,
  connectivity,
  minCutSize,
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
}) => {
  const [panelTab, setPanelTab] = useState<'BENCHMARK' | 'LEDGER'>('BENCHMARK');
  const coveragePct = totalCrop > 0 ? (coveredCrop / totalCrop) * 100 : 100;

  return (
    <div className="flex flex-col gap-4">
      {/* 1. Primary Live KPIs */}
      <div className="grid grid-cols-2 sm:grid-cols-4 gap-2.5">
        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[11px] font-mono text-slate-400">Coverage</div>
          <div className="text-lg font-bold font-mono text-emerald-400">
            {coveragePct.toFixed(1)}%
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            {coveredCrop}/{totalCrop} cells
          </div>
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[11px] font-mono text-slate-400 flex items-center gap-1">
            <Zap className="w-3 h-3 text-amber-400" />
            <span>Energy</span>
          </div>
          <div className="text-lg font-bold font-mono text-amber-300">
            {currentEnergy.toFixed(0)}
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            {currentTurns} turns • {hoverWaitTicks} hover
          </div>
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[11px] font-mono text-slate-400 flex items-center gap-1">
            <Clock className="w-3 h-3 text-cyan-400" />
            <span>Makespan</span>
          </div>
          <div className="text-lg font-bold font-mono text-cyan-300">{currentTick} t</div>
          <div className="text-[10px] font-mono text-slate-500">
            {finalMetrics
              ? `Hotspot: ${finalMetrics.avgHotspotLatency.toFixed(0)}t`
              : `${uavs.length} UAV active`}
          </div>
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[11px] font-mono text-slate-400">Flow / Graph</div>
          <div
            className={`text-sm font-bold font-mono flex items-center gap-1 mt-0.5 ${
              connectivity.isValid ? 'text-emerald-400' : 'text-red-400'
            }`}
          >
            {connectivity.isValid ? (
              <CheckCircle2 className="w-4 h-4 shrink-0" />
            ) : (
              <AlertTriangle className="w-4 h-4 shrink-0" />
            )}
            <span>{connectivity.isValid ? 'Linked' : 'Split'}</span>
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            Min-Cut: {minCutSize} cells
          </div>
        </div>
      </div>

      {/* 2. Fleet Battery & Status Strip */}
      {uavs.length > 0 && (
        <div className="bg-slate-900/80 border border-slate-800 rounded-xl p-3">
          <div className="flex items-center justify-between text-[11px] font-mono text-slate-400 mb-2">
            <span className="flex items-center gap-1.5 text-slate-300 font-semibold">
              <BatteryCharging className="w-3.5 h-3.5 text-emerald-400" />
              <span>Fleet Telemetry (Battery / Tank)</span>
            </span>
            <span className="text-[10px] text-slate-500">
              {finalMetrics ? `${finalMetrics.computeTimeMs.toFixed(1)} ms` : 'Simulating'}
            </span>
          </div>
          <div className="grid grid-cols-2 sm:grid-cols-4 gap-2">
            {uavs.map((uav) => {
              const isFaulted = uav.status === 'FAULTED';
              const batPct = Math.round((uav.battery / Math.max(1, uav.maxBattery)) * 100);
              return (
                <div
                  key={uav.id}
                  className={`border rounded-lg p-2 text-[10px] font-mono ${
                    isFaulted
                      ? 'bg-red-950/30 border-red-500/40'
                      : 'bg-slate-950/70 border-slate-800'
                  }`}
                >
                  <div className="flex items-center justify-between mb-1">
                    <span className="font-bold" style={{ color: isFaulted ? '#f87171' : uav.color }}>
                      {uav.dockId}
                    </span>
                    <span className={isFaulted ? 'text-red-300 font-bold' : 'text-slate-400'}>
                      {STATUS_LABELS[uav.status]}
                    </span>
                  </div>
                  <div className="w-full h-1.5 bg-slate-800 rounded-full overflow-hidden mb-1">
                    <div
                      className="h-full transition-all"
                      style={{
                        width: `${isFaulted ? 0 : batPct}%`,
                        backgroundColor: batPct < 25 ? '#ef4444' : uav.color,
                      }}
                    />
                  </div>
                  <div className="flex justify-between text-slate-500">
                    <span>E:{isFaulted ? '0' : batPct}%</span>
                    <span>T:{uav.tank}</span>
                  </div>
                </div>
              );
            })}
          </div>
        </div>
      )}

      {/* 3. Tab Switch: Instant Benchmark vs Persistent Run Ledger */}
      <div className="grid grid-cols-2 gap-1 bg-slate-900 p-1 rounded-xl border border-slate-800 text-[11px] font-mono">
        <button
          type="button"
          onClick={() => setPanelTab('BENCHMARK')}
          className={`py-1.5 rounded-lg transition-colors ${
            panelTab === 'BENCHMARK'
              ? 'bg-slate-800 text-cyan-300 font-semibold'
              : 'text-slate-400 hover:text-slate-200'
          }`}
        >
          Instant Benchmark ({selectedCompareAlgos.length}/5)
        </button>
        <button
          type="button"
          onClick={() => setPanelTab('LEDGER')}
          className={`py-1.5 rounded-lg transition-colors ${
            panelTab === 'LEDGER'
              ? 'bg-slate-800 text-emerald-300 font-semibold'
              : 'text-slate-400 hover:text-slate-200'
          }`}
        >
          Sim Run Ledger ({runHistory.length})
        </button>
      </div>

      {panelTab === 'LEDGER' ? (
        <ResultsLedger
          runs={runHistory}
          onClear={onClearHistory}
          onExportCsv={onExportHistoryCsv}
        />
      ) : (
        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3.5">
          <div className="flex flex-wrap items-center justify-between gap-2 mb-2.5">
            <div className="flex items-center space-x-2 text-xs font-mono font-semibold text-slate-200">
              <BarChart3 className="w-4 h-4 text-cyan-400" />
              <span>
                Compare ({selectedCompareAlgos.length}/5)
                {comparisonSource && (
                  <span className="ml-1.5 text-[10px] px-1.5 py-0.5 rounded bg-slate-800 text-cyan-300">
                    {comparisonSource === 'CPP14' ? 'Native C++14' : 'In-Browser TS'}
                  </span>
                )}
              </span>
            </div>

            <div className="flex items-center space-x-1.5">
              <button
                type="button"
                onClick={() => onRunComparison(false)}
                className="px-2.5 py-1 bg-cyan-500/20 hover:bg-cyan-500/30 text-cyan-300 border border-cyan-500/40 rounded-lg text-[11px] font-mono font-semibold transition-colors"
              >
                Run TS
              </button>
              <button
                type="button"
                disabled={isComparingCpp}
                onClick={() => onRunComparison(true)}
                className="flex items-center space-x-1 px-2.5 py-1 bg-emerald-500/20 hover:bg-emerald-500/30 disabled:opacity-50 text-emerald-300 border border-emerald-500/40 rounded-lg text-[11px] font-mono font-semibold transition-colors"
                title="Run native C++14 uav_v3.exe binary via Vite dev bridge"
              >
                <Cpu className="w-3 h-3" />
                <span>{isComparingCpp ? '...' : 'Run C++14'}</span>
              </button>
              {comparisonRows && (
                <button
                  type="button"
                  onClick={onExportCsv}
                  className="p-1.5 bg-slate-800 hover:bg-slate-700 text-slate-300 border border-slate-700 rounded-lg transition-colors"
                  title="Export CSV"
                >
                  <Download className="w-3.5 h-3.5" />
                </button>
              )}
            </div>
          </div>

          <div className="flex flex-wrap gap-1.5 mb-3">
            {ALL_ALGOS.map((id) => {
              const checked = selectedCompareAlgos.includes(id);
              return (
                <button
                  key={id}
                  type="button"
                  onClick={() => onToggleCompareAlgo(id)}
                  className={`px-2 py-0.5 rounded text-[10px] font-mono border transition-colors ${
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
              <table className="w-full text-left border-collapse text-[11px] font-mono">
                <thead>
                  <tr className="border-b border-slate-800 text-slate-400">
                    <th className="py-1.5 pr-2">Algorithm</th>
                    <th className="py-1.5 px-1 text-right">Energy</th>
                    <th className="py-1.5 px-1 text-right">Saved</th>
                    <th className="py-1.5 px-1 text-right">Turns</th>
                    <th className="py-1.5 px-1 text-right">Rev%</th>
                    <th className="py-1.5 px-1 text-right">HotLat</th>
                    <th className="py-1.5 pl-1 text-right">ms</th>
                  </tr>
                </thead>
                <tbody>
                  {comparisonRows.map((row) => {
                    const isProposed = row.algorithm === 'PROPOSED_FLOW_STC_V3';
                    const saved = row.energySavingsVsBaselinePercent;
                    return (
                      <tr
                        key={row.algorithm}
                        className={`border-b border-slate-800/50 ${
                          isProposed ? 'bg-cyan-950/30 text-cyan-200 font-semibold' : 'text-slate-300'
                        }`}
                      >
                        <td className="py-1.5 pr-2 truncate max-w-[110px]">
                          {ALGORITHM_CATALOG[row.algorithm].shortName}
                        </td>
                        <td className="py-1.5 px-1 text-right">
                          {row.metrics.totalEnergy.toFixed(0)}
                        </td>
                        <td
                          className={`py-1.5 px-1 text-right ${
                            saved > 0 ? 'text-emerald-400' : 'text-slate-400'
                          }`}
                        >
                          {row.algorithm === 'GREEDY_BASELINE'
                            ? '—'
                            : `${saved >= 0 ? '+' : ''}${saved.toFixed(1)}%`}
                        </td>
                        <td className="py-1.5 px-1 text-right">{row.metrics.totalTurns90}</td>
                        <td className="py-1.5 px-1 text-right">
                          {row.metrics.revisitPercent.toFixed(1)}%
                        </td>
                        <td className="py-1.5 px-1 text-right">
                          {row.metrics.avgHotspotLatency.toFixed(0)}
                        </td>
                        <td className="py-1.5 pl-1 text-right">
                          {row.metrics.computeTimeMs.toFixed(1)}
                        </td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
            </div>
          ) : (
            <p className="text-[11px] font-mono text-slate-400">
              Select any 1–5 algorithms above and click <strong className="text-cyan-300">Run TS</strong> or{' '}
              <strong className="text-emerald-300">Run C++14</strong> to benchmark on the active dock layout &amp; fleet size.
            </p>
          )}
        </div>
      )}
    </div>
  );
};
