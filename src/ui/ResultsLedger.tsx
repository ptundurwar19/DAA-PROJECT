import React from 'react';
import { ALGORITHM_CATALOG, SimulationRunRecord } from '../simulation/plannerTypes';
import { Download, Trash2, History } from 'lucide-react';

interface ResultsLedgerProps {
  runs: SimulationRunRecord[];
  onClear: () => void;
  onExportCsv: () => void;
}

export const ResultsLedger: React.FC<ResultsLedgerProps> = ({
  runs,
  onClear,
  onExportCsv,
}) => {
  const maxEnergy = Math.max(
    1,
    ...runs.map((r) => r.metrics.totalEnergy)
  );

  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3.5 flex flex-col gap-3">
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-2 text-xs font-mono font-semibold text-slate-200">
          <History className="w-4 h-4 text-cyan-400" />
          <span>Simulation Run Ledger ({runs.length})</span>
        </div>

        <div className="flex items-center gap-1.5">
          {runs.length > 0 && (
            <>
              <button
                type="button"
                onClick={onExportCsv}
                className="flex items-center gap-1 px-2 py-1 bg-slate-800 hover:bg-slate-700 text-cyan-300 border border-slate-700 rounded-lg text-[11px] font-mono"
                title="Export Run Ledger CSV"
              >
                <Download className="w-3 h-3" />
                <span>CSV</span>
              </button>
              <button
                type="button"
                onClick={onClear}
                className="p-1.5 bg-slate-800 hover:bg-slate-700 text-slate-400 hover:text-red-300 border border-slate-700 rounded-lg"
                title="Clear Ledger"
              >
                <Trash2 className="w-3 h-3" />
              </button>
            </>
          )}
        </div>
      </div>

      {runs.length === 0 ? (
        <p className="text-[11px] font-mono text-slate-400">
          Run any simulation in Fleet Mode or Multi-Algo Race to automatically record and compare
          results across dock layouts, fleet sizes, and algorithms.
        </p>
      ) : (
        <>
          {/* Compact Inline SVG Energy Comparison Bar Chart */}
          <div className="bg-slate-950/80 border border-slate-800 rounded-lg p-2.5">
            <div className="text-[10px] font-mono text-slate-400 mb-1.5 flex justify-between">
              <span>Energy Comparison (Lower = Better)</span>
              <span>Latest {Math.min(6, runs.length)} runs</span>
            </div>
            <svg
              viewBox={`0 0 360 ${Math.min(6, runs.length) * 20 + 6}`}
              className="w-full h-auto"
            >
              {runs.slice(0, 6).map((r, idx) => {
                const y = idx * 20 + 4;
                const barW = Math.max(8, (r.metrics.totalEnergy / maxEnergy) * 200);
                const isProposed = r.metrics.algorithm === 'PROPOSED_FLOW_STC_V3';
                return (
                  <g key={r.id}>
                    <text
                      x="0"
                      y={y + 11}
                      fill="#94a3b8"
                      fontSize="9"
                      fontFamily="JetBrains Mono, monospace"
                    >
                      #{r.id} {ALGORITHM_CATALOG[r.metrics.algorithm].shortName.slice(0, 10)}
                    </text>
                    <rect
                      x="105"
                      y={y + 2}
                      width={barW}
                      height="11"
                      rx="2"
                      fill={isProposed ? '#06b6d4' : '#f59e0b'}
                      opacity="0.85"
                    />
                    <text
                      x={110 + barW}
                      y={y + 11}
                      fill="#e2e8f0"
                      fontSize="9"
                      fontFamily="JetBrains Mono, monospace"
                    >
                      {r.metrics.totalEnergy.toFixed(0)}E ({r.metrics.makespanTicks}t)
                    </text>
                  </g>
                );
              })}
            </svg>
          </div>

          {/* Ledger Table */}
          <div className="overflow-x-auto max-h-56 overflow-y-auto">
            <table className="w-full text-left border-collapse text-[10px] font-mono">
              <thead className="sticky top-0 bg-slate-900 text-slate-400 border-b border-slate-800">
                <tr>
                  <th className="py-1 pr-1.5">#</th>
                  <th className="py-1 px-1">Algo</th>
                  <th className="py-1 px-1">Fleet</th>
                  <th className="py-1 px-1">Depots</th>
                  <th className="py-1 px-1 text-right">Energy</th>
                  <th className="py-1 px-1 text-right">Turns</th>
                  <th className="py-1 pl-1 text-right">Ticks</th>
                </tr>
              </thead>
              <tbody>
                {runs.map((r) => (
                  <tr
                    key={r.id}
                    className="border-b border-slate-800/50 text-slate-300 hover:bg-slate-800/30"
                  >
                    <td className="py-1.5 pr-1.5 text-slate-500">{r.id}</td>
                    <td className="py-1.5 px-1 truncate max-w-[90px]">
                      {ALGORITHM_CATALOG[r.metrics.algorithm].shortName}
                    </td>
                    <td className="py-1.5 px-1">
                      {r.fleetSize}U{r.faultInjected ? '!' : ''}
                    </td>
                    <td className="py-1.5 px-1 truncate max-w-[68px]">{r.dockPreset}</td>
                    <td className="py-1.5 px-1 text-right text-amber-300">
                      {r.metrics.totalEnergy.toFixed(0)}
                    </td>
                    <td className="py-1.5 px-1 text-right">{r.metrics.totalTurns90}</td>
                    <td className="py-1.5 pl-1 text-right text-cyan-300">
                      {r.metrics.makespanTicks}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </>
      )}
    </div>
  );
};
