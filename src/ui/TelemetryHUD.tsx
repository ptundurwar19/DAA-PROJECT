import React from 'react';
import { ConnectivityValidationResult } from '../simulation/types';
import {
  ALGORITHM_CATALOG,
  EnergyBreakdown,
  MissionMetrics,
  PlannerAlgorithm,
  UAVSnapshot,
  UavCommand,
  UavCommandType,
  WEATHER_PRESETS,
  WindConfig,
  formatMissionDuration,
} from '../simulation/plannerTypes';
import { PlannerRecommendation } from '../simulation/advisorAndExport';
import { GcsControllerCard } from './GcsControllerCard';
import {
  CheckCircle2,
  AlertTriangle,
  Zap,
  Clock,
  Droplets,
  Flame,
  Sparkles,
  ArrowRight,
  Activity,
} from 'lucide-react';

interface TelemetryHUDProps {
  coveredCrop: number;
  totalCrop: number;
  cellSizeMeters?: number;
  hotspotsCovered: number;
  hotspotsTotal: number;
  sprayDispensedUnits: number;
  driftLossUnits: number;
  protectedCount: number;
  chemicalSavedPct: number;
  currentTick: number;
  currentEnergy: number;
  currentTurns: number;
  hoverWaitTicks: number;
  energyBreakdown: EnergyBreakdown;
  windConfig?: WindConfig;
  uavs: UAVSnapshot[];
  activeAlgorithm: PlannerAlgorithm;
  finalMetrics: MissionMetrics | null;
  connectivity: ConnectivityValidationResult;
  minCutSize: number;
  recommendation: PlannerRecommendation;
  onApplyRecommended: (algo: PlannerAlgorithm) => void;
  uavCommands: UavCommand[];
  onIssueUavCommand: (uavId: number, type: UavCommandType) => void;
  onClearCommands: () => void;
  onExportQgcPlan: (uavIndex: number) => void;
  onExportMavlink: (uavIndex: number) => void;
}

export const TelemetryHUD: React.FC<TelemetryHUDProps> = ({
  coveredCrop,
  totalCrop,
  cellSizeMeters = 5,
  hotspotsCovered,
  hotspotsTotal,
  sprayDispensedUnits,
  driftLossUnits,
  protectedCount,
  chemicalSavedPct,
  currentTick,
  currentEnergy,
  currentTurns,
  hoverWaitTicks,
  energyBreakdown,
  windConfig,
  uavs,
  activeAlgorithm,
  finalMetrics,
  connectivity,
  minCutSize,
  recommendation,
  onApplyRecommended,
  uavCommands,
  onIssueUavCommand,
  onClearCommands,
  onExportQgcPlan,
  onExportMavlink,
}) => {
  const coveragePct = totalCrop > 0 ? (coveredCrop / totalCrop) * 100 : 100;
  const cellAreaSqM = cellSizeMeters * cellSizeMeters;
  const hectaresCovered = (coveredCrop * cellAreaSqM) / 10000;
  const totalHectares = (totalCrop * cellAreaSqM) / 10000;
  const sprayEffPct =
    sprayDispensedUnits > 0
      ? Math.max(0, ((sprayDispensedUnits - driftLossUnits) / sprayDispensedUnits) * 100)
      : 100;

  const isUsingRecommended = activeAlgorithm === recommendation.recommended;
  const recMeta = ALGORITHM_CATALOG[recommendation.recommended];

  const breakdownTotal = Math.max(
    1,
    energyBreakdown.move +
      Math.max(0, energyBreakdown.wind) +
      energyBreakdown.turn +
      Math.max(0, energyBreakdown.slope) +
      energyBreakdown.payload +
      energyBreakdown.spray +
      energyBreakdown.hover
  );

  const segments = [
    { label: 'Base Flight', val: energyBreakdown.move, color: '#06b6d4' },
    { label: 'Wind Drag', val: Math.max(0, energyBreakdown.wind), color: '#38bdf8' },
    { label: '90° Turns', val: energyBreakdown.turn, color: '#f59e0b' },
    { label: 'Slope Climb', val: Math.max(0, energyBreakdown.slope), color: '#a855f7' },
    { label: 'Payload Mass', val: energyBreakdown.payload, color: '#10b981' },
    { label: 'Spray/Hover', val: energyBreakdown.spray + energyBreakdown.hover, color: '#f43f5e' },
  ];

  return (
    <div className="flex flex-col gap-3.5">
      {/* 1. Mission Planner Solver Advisor Card */}
      <div className="bg-slate-900/90 border border-cyan-500/30 rounded-xl p-3.5 flex flex-col gap-2">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-2 text-xs font-mono font-bold text-cyan-300">
            <Sparkles className="w-4 h-4 text-amber-400" />
            <span>Mission Planner Solver</span>
          </div>
          <span className="text-[10px] font-mono px-2 py-0.5 rounded bg-slate-950 border border-slate-800 text-slate-300">
            {recommendation.fieldClassification}
          </span>
        </div>

        <div className="flex flex-wrap items-center justify-between gap-2 bg-slate-950/80 border border-slate-800 rounded-lg p-2.5 text-xs font-mono">
          <div>
            <div className="text-[10px] text-slate-400">Optimal Solver for This Field</div>
            <div className="font-bold text-emerald-300 flex items-center gap-1.5">
              <span>{recMeta.name}</span>
              <span className="text-[10px] px-1.5 py-0.5 rounded bg-emerald-500/15 border border-emerald-500/30">
                {recMeta.timeComplexity}
              </span>
            </div>
          </div>

          {!isUsingRecommended ? (
            <button
              type="button"
              onClick={() => onApplyRecommended(recommendation.recommended)}
              className="flex items-center gap-1 px-2.5 py-1.5 bg-emerald-500/20 hover:bg-emerald-500/30 text-emerald-300 border border-emerald-500/40 rounded-lg text-[11px] font-semibold transition-colors"
            >
              <span>Apply {recMeta.shortName}</span>
              <ArrowRight className="w-3 h-3" />
            </button>
          ) : (
            <span className="text-[10px] px-2 py-1 rounded bg-cyan-500/15 text-cyan-300 border border-cyan-500/30 font-semibold">
              Active Solver
            </span>
          )}
        </div>

        <ul className="space-y-0.5 text-[11px] text-slate-300 list-disc list-inside">
          {recommendation.reasons.map((r, i) => (
            <li key={i}>{r}</li>
          ))}
        </ul>

        <div className="flex flex-wrap items-center gap-1.5 pt-1 border-t border-slate-800/80 text-[10px] font-mono text-slate-400">
          <span>Best Algo Set:</span>
          {recommendation.recommendedSet.slice(0, 3).map((algoId, i) => (
            <span
              key={algoId}
              className="px-1.5 py-0.5 rounded bg-slate-950 border border-slate-800 text-cyan-300"
            >
              #{i + 1} {ALGORITHM_CATALOG[algoId].shortName}
            </span>
          ))}
        </div>
      </div>

      {/* 2. Agronomic & Flight Mission Metrics */}
      <div className="grid grid-cols-2 sm:grid-cols-3 gap-2.5">
        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[10px] font-mono text-slate-400">Area Covered</div>
          <div className="text-base font-bold font-mono text-emerald-400">
            {coveragePct.toFixed(1)}%
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            {hectaresCovered.toFixed(2)}/{totalHectares.toFixed(2)} ha ({coveredCrop}c)
          </div>
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[10px] font-mono text-slate-400 flex items-center gap-1">
            <Droplets className="w-3 h-3 text-cyan-400" />
            <span>Chemical &amp; Drift</span>
          </div>
          <div className="text-base font-bold font-mono text-cyan-300">
            {sprayDispensedUnits.toFixed(1)} L
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            Eff: {sprayEffPct.toFixed(1)}% • Drift: {driftLossUnits.toFixed(1)}L • Saved: {chemicalSavedPct.toFixed(0)}%
          </div>
          {windConfig && (
            <div className="text-[10px] font-mono text-sky-300/90 mt-0.5">
              {WEATHER_PRESETS[windConfig.weatherPreset ?? (windConfig.windStrength === 0 ? 'CLEAR_CALM' : 'MODERATE_BREEZE')].shortLabel}{' '}
              • {windConfig.tempCelsius ?? 26}°C / {windConfig.humidityPercent ?? 48}%RH
            </div>
          )}
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[10px] font-mono text-slate-400 flex items-center gap-1">
            <Flame className="w-3 h-3 text-rose-400" />
            <span>Pest Hotspots</span>
          </div>
          <div className="text-base font-bold font-mono text-rose-300">
            {hotspotsCovered}/{hotspotsTotal}
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            {finalMetrics
              ? `Avg SLA: ${finalMetrics.avgHotspotLatency.toFixed(0)}t`
              : `Priority 3x zones`}
          </div>
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[10px] font-mono text-slate-400 flex items-center gap-1">
            <Zap className="w-3 h-3 text-amber-400" />
            <span>Total Energy</span>
          </div>
          <div className="text-base font-bold font-mono text-amber-300">
            {currentEnergy.toFixed(0)} E
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            {currentTurns} turns • {hoverWaitTicks} hover
          </div>
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[10px] font-mono text-slate-400 flex items-center gap-1">
            <Clock className="w-3 h-3 text-sky-400" />
            <span>Mission Time</span>
          </div>
          <div className="text-base font-bold font-mono text-sky-300">
            {finalMetrics
              ? formatMissionDuration(finalMetrics.totalMissionTimeSec)
              : `${currentTick} t`}
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            {finalMetrics
              ? `Chg:${formatMissionDuration(finalMetrics.batteryChargeTimeSec)} • Refill:${formatMissionDuration(finalMetrics.tankRefillTimeSec)} • Wait:${formatMissionDuration(finalMetrics.hoverWaitTimeSec)}`
              : `${uavs.length} active UAV(s)`}
          </div>
        </div>

        <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3">
          <div className="text-[10px] font-mono text-slate-400">Field Graph</div>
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
            <span>{connectivity.isValid ? 'Connected' : 'Split'}</span>
          </div>
          <div className="text-[10px] font-mono text-slate-500">
            Min-Cut: {minCutSize} • Protected: {protectedCount}
          </div>
        </div>
      </div>

      {/* Storm Weather Safety Abort Banner */}
      {finalMetrics?.weatherAbortTriggered && (
        <div className="bg-rose-950/50 border border-rose-500/40 rounded-xl px-3 py-2 flex items-center gap-2 text-[11px] font-mono text-rose-200">
          <AlertTriangle className="w-4 h-4 text-rose-400 shrink-0" />
          <span>
            <strong>Storm Safety RTL Triggered (tick {finalMetrics.weatherAbortTick}):</strong>{' '}
            Excess wind/storm triggered automated fleet return to dock.
          </span>
        </div>
      )}

      {/* 3. Physics Energy Breakdown Bar */}
      <div className="bg-slate-900/80 border border-slate-800 rounded-xl p-3">
        <div className="flex items-center justify-between text-[10px] font-mono text-slate-400 mb-1.5">
          <span className="flex items-center gap-1.5 text-slate-300 font-semibold">
            <Activity className="w-3.5 h-3.5 text-amber-400" />
            <span>Energy Breakdown (Flight / Wind / Turn / Slope / Payload)</span>
          </span>
          <span>{currentEnergy.toFixed(0)} E</span>
        </div>
        <div className="w-full h-2.5 bg-slate-950 rounded-full overflow-hidden flex border border-slate-800">
          {segments.map((seg) => (
            <div
              key={seg.label}
              title={`${seg.label}: ${seg.val.toFixed(1)} E`}
              style={{
                width: `${(seg.val / breakdownTotal) * 100}%`,
                backgroundColor: seg.color,
              }}
            />
          ))}
        </div>
        <div className="flex flex-wrap gap-x-3 gap-y-1 mt-2 text-[10px] font-mono text-slate-400">
          {segments.map((seg) => (
            <span key={seg.label} className="flex items-center gap-1">
              <span className="w-2 h-2 rounded-full" style={{ backgroundColor: seg.color }} />
              <span>
                {seg.label}: <strong className="text-slate-200">{seg.val.toFixed(0)}</strong>
              </span>
            </span>
          ))}
        </div>
      </div>

      {/* 4. UAV Ground Control & Mission Export */}
      {uavs.length > 0 && (
        <GcsControllerCard
          uavs={uavs}
          currentTick={currentTick}
          commands={uavCommands}
          onIssueCommand={onIssueUavCommand}
          onClearCommands={onClearCommands}
          onExportQgcPlan={onExportQgcPlan}
          onExportMavlink={onExportMavlink}
        />
      )}
    </div>
  );
};
