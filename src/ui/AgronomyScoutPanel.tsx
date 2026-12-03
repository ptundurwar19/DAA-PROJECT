import React from 'react';
import {
  ChemicalMode,
  ExclusionPolicy,
  GrowthStage,
  ScoutProfile,
  TopDownSensorConfig,
  TopDownSensorMethod,
} from '../simulation/types';
import {
  GROWTH_STAGE_META,
  TOP_DOWN_SENSOR_META,
} from '../simulation/canopyHeight';
import { ScoutCompileSummary } from '../environments/scoutMock';
import { AutonomousScoutResult } from '../simulation/autonomousScout';
import { DroneIoLogEntry } from '../simulation/droneIoBridge';
import { DroneIoBridgeCard } from './DroneIoBridgeCard';
import { ALGORITHM_CATALOG, PlannerAlgorithm, formatMissionDuration } from '../simulation/plannerTypes';
import {
  Radar,
  ShieldAlert,
  Sprout,
  Bug,
  Scissors,
  RefreshCw,
  ScanLine,
  Ruler,
  Sparkles,
  Wind,
  Layers,
} from 'lucide-react';

interface AgronomyScoutPanelProps {
  scoutEnabled: boolean;
  setScoutEnabled: (v: boolean) => void;
  scoutProfile: ScoutProfile;
  setScoutProfile: (p: ScoutProfile) => void;
  chemicalMode: ChemicalMode;
  setChemicalMode: (m: ChemicalMode) => void;
  exclusionPolicy: ExclusionPolicy;
  setExclusionPolicy: (p: ExclusionPolicy) => void;
  sensorConfig: TopDownSensorConfig;
  setSensorConfig: (c: TopDownSensorConfig) => void;
  growthStage: GrowthStage;
  setGrowthStage: (g: GrowthStage) => void;
  driftBufferEnabled: boolean;
  setDriftBufferEnabled: (v: boolean) => void;
  abortOnStorm: boolean;
  setAbortOnStorm: (v: boolean) => void;
  showTransect: boolean;
  setShowTransect: (v: boolean) => void;
  compileSummary: ScoutCompileSummary | null;
  onRescanMock: () => void;
  sameDroneMode: boolean;
  setSameDroneMode: (v: boolean) => void;
  collaborativeScout: boolean;
  setCollaborativeScout: (v: boolean) => void;
  isSurveying: boolean;
  surveyProgressPct: number;
  scoutSurveyResult: AutonomousScoutResult | null;
  onRunAutonomousScout: (animate: boolean) => void;
  onApplyScoutWinnerAndRun: () => void;
  // Hardware Drone I/O Bridge
  droneEndpointUrl: string;
  setDroneEndpointUrl: (url: string) => void;
  droneIoLogs: DroneIoLogEntry[];
  ingestedTelemetryCount: number | null;
  processedIoAlgo: PlannerAlgorithm | null;
  missionEnergy: number;
  missionTimeSec: number;
  onExportScanCommand: (dispatchHttp: boolean) => void;
  onDownloadSampleTelemetry: () => void;
  onImportTelemetryText: (text: string) => void;
  onProcessTelemetryToMap: () => void;
  onSendSprayCommand: (dispatchHttp: boolean) => void;
}

const CHEMICAL_MODES: { id: ChemicalMode; label: string; hint: string; icon: React.ReactNode }[] = [
  {
    id: 'FERTILIZER',
    label: 'Fertilizer (VRA)',
    hint: '0.5x–3x variable N-P-K dose; skips already-fertilized blocks',
    icon: <Sprout className="w-3 h-3" />,
  },
  {
    id: 'PESTICIDE',
    label: 'Pesticide (Spot)',
    hint: 'Targets infected/blight plants only; healthy & sprayed become obstacles/skips',
    icon: <Bug className="w-3 h-3" />,
  },
  {
    id: 'WEEDICIDE',
    label: 'Weedicide (Inter-Row)',
    hint: 'Sprays weed patches only; crop plants become protected obstacles',
    icon: <Scissors className="w-3 h-3" />,
  },
];

const SCOUT_PROFILES: { id: ScoutProfile; label: string }[] = [
  { id: 'NITROGEN_GRADIENT', label: 'Nitrogen Stress Scan' },
  { id: 'BLIGHT_OUTBREAK', label: 'Pest / Blight Scan' },
  { id: 'INTER_ROW_WEEDS', label: 'Inter-Row Weed Scan' },
  { id: 'MIXED_ORCHARD_SCAN', label: 'Mixed Orchard Scan' },
];

const SENSOR_METHODS: TopDownSensorMethod[] = [
  'MULTI_RETURN_LIDAR',
  'RGB_SFM_PARALLAX',
  'DAY0_DTM_TOF',
  'SOLAR_SHADOW',
];

const GROWTH_STAGES: GrowthStage[] = [
  'DAY_0_BARE',
  'DAY_30_SEEDLING',
  'DAY_60_MID_CANOPY',
  'DAY_90_MATURE',
];

export const AgronomyScoutPanel: React.FC<AgronomyScoutPanelProps> = ({
  scoutEnabled,
  setScoutEnabled,
  scoutProfile,
  setScoutProfile,
  chemicalMode,
  setChemicalMode,
  exclusionPolicy,
  setExclusionPolicy,
  sensorConfig,
  setSensorConfig,
  growthStage,
  setGrowthStage,
  driftBufferEnabled,
  setDriftBufferEnabled,
  abortOnStorm,
  setAbortOnStorm,
  showTransect,
  setShowTransect,
  compileSummary,
  onRescanMock,
  sameDroneMode,
  setSameDroneMode,
  collaborativeScout,
  setCollaborativeScout,
  isSurveying,
  surveyProgressPct,
  scoutSurveyResult,
  onRunAutonomousScout,
  onApplyScoutWinnerAndRun,
  droneEndpointUrl,
  setDroneEndpointUrl,
  droneIoLogs,
  ingestedTelemetryCount,
  processedIoAlgo,
  missionEnergy,
  missionTimeSec,
  onExportScanCommand,
  onDownloadSampleTelemetry,
  onImportTelemetryText,
  onProcessTelemetryToMap,
  onSendSprayCommand,
}) => {
  const activeSensorMeta = TOP_DOWN_SENSOR_META[sensorConfig.method];

  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl px-3 py-2 flex flex-col gap-2.5 text-[11px] font-mono">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex flex-wrap items-center gap-1.5">
          <button
            type="button"
            onClick={() => setScoutEnabled(!scoutEnabled)}
            className={`flex items-center gap-1.5 px-2.5 py-1 rounded-lg border font-semibold transition-colors ${
              scoutEnabled
                ? 'bg-emerald-500/20 text-emerald-300 border-emerald-500/50'
                : 'bg-slate-950 text-slate-300 border-slate-700 hover:border-slate-500'
            }`}
          >
            <Radar className="w-3.5 h-3.5" />
            <span>{scoutEnabled ? 'Sensor Map: ON' : 'Sensor Scout: OFF'}</span>
          </button>

          <button
            type="button"
            disabled={isSurveying}
            onClick={() => onRunAutonomousScout(true)}
            className="flex items-center gap-1.5 px-2.5 py-1 bg-cyan-500/20 hover:bg-cyan-500/30 disabled:opacity-50 text-cyan-200 border border-cyan-500/40 rounded-lg font-semibold transition-colors"
            title="Phase 1: Fly top-down sensor drone to compute CHM = DSM - DTM & build farm map, then pick best spray algo"
          >
            <ScanLine className="w-3.5 h-3.5" />
            <span>
              {isSurveying
                ? `Surveying (${surveyProgressPct.toFixed(0)}%)...`
                : 'Auto Scout → Map → Best Algo'}
            </span>
          </button>

          <button
            type="button"
            onClick={() => setShowTransect(!showTransect)}
            className={`flex items-center gap-1 px-2 py-1 rounded-lg border transition-colors ${
              showTransect
                ? 'bg-sky-500/20 text-sky-300 border-sky-500/40 font-semibold'
                : 'bg-slate-950 text-slate-300 border-slate-800 hover:text-white'
            }`}
            title="Toggle 2D Cross-Section Terrain & Canopy Height Profile (DTM vs DSM vs Z_spray)"
          >
            <Layers className="w-3 h-3" />
            <span>2D Height Slice</span>
          </button>

          {scoutEnabled && (
            <button
              type="button"
              onClick={onRescanMock}
              className="flex items-center gap-1 px-2 py-1 bg-slate-950 hover:bg-slate-800 text-cyan-300 border border-slate-800 rounded-lg"
              title="Regenerate top-down sensor telemetry scan"
            >
              <RefreshCw className="w-3 h-3" />
              <span>Re-Scan</span>
            </button>
          )}
        </div>

        <div className="flex items-center gap-1.5">
          {scoutEnabled && (
            <select
              value={scoutProfile}
              onChange={(e) => setScoutProfile(e.target.value as ScoutProfile)}
              className="bg-slate-950 border border-slate-700 rounded-lg px-2 py-1 text-cyan-300 focus:outline-none"
            >
              {SCOUT_PROFILES.map((p) => (
                <option key={p.id} value={p.id}>
                  {p.label}
                </option>
              ))}
            </select>
          )}
        </div>
      </div>

      {!scoutEnabled && !isSurveying && (
        <div className="text-[10px] text-slate-400 flex flex-wrap items-center justify-between gap-2 bg-slate-950/60 border border-slate-800/80 rounded-lg px-2.5 py-1.5">
          <span>
            <strong className="text-cyan-300">Top-Down Sensing:</strong>{' '}
            <code>{activeSensorMeta.formula}</code> • Click{' '}
            <strong className="text-cyan-200">Auto Scout → Map → Best Algo</strong> or{' '}
            <strong className="text-sky-300">2D Height Slice</strong> to inspect canopy height.
          </span>
        </div>
      )}

      {(scoutEnabled || isSurveying) && (
        <>
          {/* Chemical Mode Selection */}
          <div className="grid grid-cols-1 sm:grid-cols-3 gap-1.5">
            {CHEMICAL_MODES.map((m) => {
              const active = chemicalMode === m.id;
              return (
                <button
                  key={m.id}
                  type="button"
                  onClick={() => setChemicalMode(m.id)}
                  title={m.hint}
                  className={`flex items-center justify-center gap-1.5 px-2 py-1.5 rounded-lg border transition-colors ${
                    active
                      ? 'bg-cyan-500/20 text-cyan-300 border-cyan-500/50 font-semibold'
                      : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200'
                  }`}
                >
                  {m.icon}
                  <span>{m.label}</span>
                </button>
              );
            })}
          </div>

          {/* Top-Down Sensor Mode Selector & Formula */}
          <div className="bg-slate-950/80 border border-slate-800 rounded-lg p-2 flex flex-col gap-1.5">
            <div className="flex flex-wrap items-center justify-between gap-1.5">
              <span className="text-[10px] text-slate-400 font-semibold">
                Top-Down Height Sensor:
              </span>
              <div className="flex flex-wrap gap-1">
                {SENSOR_METHODS.map((sm) => {
                  const meta = TOP_DOWN_SENSOR_META[sm];
                  const active = sensorConfig.method === sm;
                  return (
                    <button
                      key={sm}
                      type="button"
                      onClick={() =>
                        setSensorConfig({
                          ...sensorConfig,
                          method: sm,
                          sensorNoiseMeters: meta.typicalNoiseMeters,
                        })
                      }
                      title={meta.summary}
                      className={`px-2 py-0.5 rounded text-[10px] border transition-colors ${
                        active
                          ? 'bg-sky-500/20 text-sky-300 border-sky-500/40 font-semibold'
                          : 'bg-slate-900 text-slate-400 border-slate-800 hover:text-slate-200'
                      }`}
                    >
                      {meta.shortLabel}
                    </button>
                  );
                })}
              </div>
            </div>
            <div className="text-[10px] text-slate-400 flex flex-wrap items-center justify-between gap-2">
              <span>
                <code className="text-cyan-300">{activeSensorMeta.formula}</code>
              </span>
              {compileSummary && (
                <span className="text-amber-300">
                  Sensor RMSE: ±{compileSummary.sensorRmseMeters.toFixed(2)}m
                </span>
              )}
            </div>
          </div>

          {/* Multi-Stage Crop Growth Progression (Day 0 -> Day 30 -> Day 60 -> Day 90) */}
          <div className="flex flex-wrap items-center justify-between gap-2 bg-slate-950/75 border border-slate-800 rounded-lg px-2 py-1.5">
            <span className="text-[10px] text-slate-400 font-semibold">Growth Stage:</span>
            <div className="flex flex-wrap gap-1">
              {GROWTH_STAGES.map((gs) => {
                const gm = GROWTH_STAGE_META[gs];
                const active = growthStage === gs;
                return (
                  <button
                    key={gs}
                    type="button"
                    onClick={() => setGrowthStage(gs)}
                    title={gm.description}
                    className={`px-2 py-0.5 rounded text-[10px] border transition-colors ${
                      active
                        ? 'bg-emerald-500/20 text-emerald-300 border-emerald-500/40 font-semibold'
                        : 'bg-slate-900 text-slate-400 border-slate-800 hover:text-slate-200'
                    }`}
                  >
                    {gm.shortLabel}
                  </button>
                );
              })}
            </div>
          </div>

          {/* Exclusion, Pipeline Mode & Wind Safety Controls */}
          <div className="flex flex-wrap items-center justify-between gap-2 pt-1 border-t border-slate-800">
            <div className="flex items-center gap-1.5">
              <ShieldAlert className="w-3.5 h-3.5 text-amber-400" />
              <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800">
                <button
                  type="button"
                  onClick={() => setExclusionPolicy('STRICT_OBSTACLE')}
                  className={`px-2 py-0.5 rounded transition-colors ${
                    exclusionPolicy === 'STRICT_OBSTACLE'
                      ? 'bg-rose-500/20 text-rose-300 border border-rose-500/40 font-semibold'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  Keep-Out
                </button>
                <button
                  type="button"
                  onClick={() => setExclusionPolicy('VALVE_OFF_TRANSIT')}
                  className={`px-2 py-0.5 rounded transition-colors ${
                    exclusionPolicy === 'VALVE_OFF_TRANSIT'
                      ? 'bg-sky-500/20 text-sky-300 border border-sky-500/40 font-semibold'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  Valve-Off Overfly
                </button>
              </div>
            </div>

            <div className="flex flex-wrap items-center gap-1.5">
              <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800">
                <button
                  type="button"
                  onClick={() => setSameDroneMode(true)}
                  className={`px-2 py-0.5 rounded transition-colors ${
                    sameDroneMode
                      ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40 font-semibold'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  Same Drone
                </button>
                <button
                  type="button"
                  onClick={() => {
                    setSameDroneMode(false);
                    setCollaborativeScout(false);
                  }}
                  className={`px-2 py-0.5 rounded transition-colors ${
                    !sameDroneMode && !collaborativeScout
                      ? 'bg-violet-500/20 text-violet-300 border border-violet-500/40 font-semibold'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  1 Scout → Fleet
                </button>
                <button
                  type="button"
                  onClick={() => {
                    setSameDroneMode(false);
                    setCollaborativeScout(true);
                  }}
                  className={`px-2 py-0.5 rounded transition-colors ${
                    !sameDroneMode && collaborativeScout
                      ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40 font-semibold'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                  title="Partition Phase-1 survey lanes across all Fleet UAVs simultaneously"
                >
                  Multi-UAV Scout
                </button>
              </div>
            </div>
          </div>

          <div className="flex flex-wrap items-center justify-between gap-2 text-[10px]">
            <div className="flex items-center gap-2">
              <button
                type="button"
                onClick={() => setDriftBufferEnabled(!driftBufferEnabled)}
                className={`flex items-center gap-1 px-2 py-0.5 rounded border ${
                  driftBufferEnabled
                    ? 'bg-amber-500/20 text-amber-300 border-amber-500/40 font-semibold'
                    : 'bg-slate-950 text-slate-400 border-slate-800'
                }`}
                title="Add 1-cell downwind drift buffer next to Protected Plants & NFZs under strong wind"
              >
                <Wind className="w-3 h-3" />
                <span>Downwind Drift Buffer: {driftBufferEnabled ? 'ON' : 'OFF'}</span>
              </button>

              <button
                type="button"
                onClick={() => setAbortOnStorm(!abortOnStorm)}
                className={`px-2 py-0.5 rounded border ${
                  abortOnStorm
                    ? 'bg-rose-500/20 text-rose-300 border-rose-500/40 font-semibold'
                    : 'bg-slate-950 text-slate-400 border-slate-800'
                }`}
                title="Automatically trigger fleet-wide RTL abort if storm wind >= 45%"
              >
                Storm Auto-RTL: {abortOnStorm ? 'ON' : 'OFF'}
              </button>
            </div>

            {compileSummary && compileSummary.bufferedSafetyCells > 0 && (
              <span className="text-amber-300">
                {compileSummary.bufferedSafetyCells} downwind cells buffered
              </span>
            )}
          </div>

          {compileSummary && (
            <div className="grid grid-cols-2 sm:grid-cols-4 gap-1.5 text-[10px] bg-slate-950/75 border border-slate-800 rounded-lg p-2">
              <div>
                <span className="text-slate-500">Target Cells:</span>{' '}
                <strong className="text-emerald-300">{compileSummary.targetSprayCells}</strong>
              </div>
              <div>
                <span className="text-slate-500">0.5x / 2-3x:</span>{' '}
                <strong className="text-cyan-300">
                  {compileSummary.lightDoseCells}/{compileSummary.heavyDoseCells}
                </strong>
              </div>
              <div>
                <span className="text-slate-500">Plant Obs/Skip:</span>{' '}
                <strong className="text-amber-300">
                  {compileSummary.protectedObstacles + compileSummary.preTreatedTransit}
                </strong>
              </div>
              <div>
                <span className="text-slate-500">Chem Saved:</span>{' '}
                <strong className="text-emerald-400">
                  {compileSummary.chemicalSavedPercent.toFixed(1)}%
                </strong>
              </div>
            </div>
          )}

          {compileSummary && (
            <div className="bg-slate-950/80 border border-slate-800 rounded-lg p-2 text-[10px] flex flex-wrap items-center justify-between gap-2">
              <div className="flex items-center gap-1.5 text-slate-300">
                <Ruler className="w-3.5 h-3.5 text-sky-400 shrink-0" />
                <span>
                  <strong className="text-sky-300">CHM = DSM - DTM</strong>:{' '}
                  Avg <strong>{compileSummary.heightSummary.avgChmMeters.toFixed(2)}m</strong> • Max{' '}
                  <strong>{compileSummary.heightSummary.maxChmMeters.toFixed(2)}m</strong> • Ground{' '}
                  <strong>{compileSummary.heightSummary.groundCropCount}</strong> / Mid-Tree{' '}
                  <strong>
                    {compileSummary.heightSummary.midShrubCount +
                      compileSummary.heightSummary.orchardTreeCount}
                  </strong>{' '}
                  / Tall Obs{' '}
                  <strong className="text-rose-300">
                    {compileSummary.heightSummary.tallBarrierCount}
                  </strong>
                </span>
              </div>
            </div>
          )}

          {scoutSurveyResult && !isSurveying && (
            <div className="bg-emerald-950/25 border border-emerald-500/30 rounded-lg p-2 text-[10px] flex flex-wrap items-center justify-between gap-2">
              <div className="flex flex-wrap items-center gap-2 text-slate-200">
                <Sparkles className="w-3.5 h-3.5 text-amber-400 shrink-0" />
                <span>
                  <strong>Phase 1 ({scoutSurveyResult.scoutFleetUsed} UAV{scoutSurveyResult.scoutFleetUsed > 1 ? 's' : ''}):</strong>{' '}
                  {formatMissionDuration(scoutSurveyResult.surveyTimeSec)} ({scoutSurveyResult.surveyEnergy.toFixed(0)} E)
                  {scoutSurveyResult.sameDroneMode &&
                    ` + Refit ${formatMissionDuration(scoutSurveyResult.refitTurnaroundSec)}`}
                </span>
                <span className="text-emerald-300 font-semibold">
                  → Best Algo: {ALGORITHM_CATALOG[scoutSurveyResult.recommendation.recommended].shortName}
                </span>
              </div>

              <button
                type="button"
                onClick={onApplyScoutWinnerAndRun}
                className="px-2.5 py-1 bg-emerald-500/20 hover:bg-emerald-500/30 text-emerald-200 border border-emerald-500/40 rounded font-semibold"
              >
                Launch Phase 2 Spray
              </button>
            </div>
          )}
        </>
      )}

      <DroneIoBridgeCard
        endpointUrl={droneEndpointUrl}
        setEndpointUrl={setDroneEndpointUrl}
        ioLogs={droneIoLogs}
        ingestedCount={ingestedTelemetryCount}
        processedAlgo={processedIoAlgo}
        missionEnergy={missionEnergy}
        missionTimeSec={missionTimeSec}
        onExportScanCommand={onExportScanCommand}
        onDownloadSampleTelemetry={onDownloadSampleTelemetry}
        onImportTelemetryText={onImportTelemetryText}
        onProcessTelemetryToMap={onProcessTelemetryToMap}
        onSendSprayCommand={onSendSprayCommand}
      />
    </div>
  );
};
