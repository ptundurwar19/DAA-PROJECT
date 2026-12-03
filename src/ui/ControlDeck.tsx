import React, { useState, useEffect } from 'react';
import { DockLayoutPreset, TopologyType } from '../simulation/types';
import { GpsExportOptions } from '../simulation/advisorAndExport';
import {
  ALGORITHM_CATALOG,
  ALL_ALGORITHMS,
  BatteryChargeMode,
  DockServiceSequence,
  FleetSize,
  Heading,
  PlannerAlgorithm,
  SimulationMode,
  WEATHER_PRESETS,
  WindConfig,
} from '../simulation/plannerTypes';
import {
  Play,
  Pause,
  SkipForward,
  RotateCcw,
  Shuffle,
  SlidersHorizontal,
  Trees,
  Sprout,
  Gauge,
  AlertOctagon,
  MapPin,
  Flame,
  Mountain,
  LayoutGrid,
  Wind,
} from 'lucide-react';

export type PlaybackSpeed = '1x' | '5x' | 'INSTANT';

interface ControlDeckProps {
  isSingleTab: boolean;
  simMode: SimulationMode;
  setSimMode: (m: SimulationMode) => void;
  fleetSize: FleetSize;
  setFleetSize: (n: FleetSize) => void;
  topology: TopologyType;
  setTopology: (top: TopologyType) => void;
  seed: number;
  setSeed: (seed: number) => void;
  algorithm: PlannerAlgorithm;
  setAlgorithm: (algo: PlannerAlgorithm) => void;
  recommendedAlgo?: PlannerAlgorithm;
  selectedRaceAlgos: PlannerAlgorithm[];
  onToggleRaceAlgo: (algo: PlannerAlgorithm) => void;
  dockPreset: DockLayoutPreset;
  dockCount: number;
  onSelectDockPreset: (preset: Exclude<DockLayoutPreset, 'CUSTOM'>) => void;
  dockAssignments: number[];
  onSetDockAssignments: (next: number[]) => void;
  gpsOptions: GpsExportOptions;
  onChangeGpsOptions: (next: GpsExportOptions) => void;
  windConfig: WindConfig;
  setWindConfig: (w: WindConfig) => void;
  isPlaying: boolean;
  onTogglePlay: () => void;
  onStep: () => void;
  onReset: () => void;
  speed: PlaybackSpeed;
  onCycleSpeed: () => void;
  faultInjected: boolean;
  onToggleFault: () => void;
  // Collapsible constraints
  sparsePylons: number;
  setSparsePylons: (val: number) => void;
  rowSpacing: number;
  setRowSpacing: (val: number) => void;
  passageFreq: number;
  setPassageFreq: (val: number) => void;
  batteryCapacity: number;
  setBatteryCapacity: (val: number) => void;
  tankCapacity: number;
  setTankCapacity: (val: number) => void;
  slopeClimbEnergy: number;
  setSlopeClimbEnergy: (val: number) => void;
  payloadWeightFactor: number;
  setPayloadWeightFactor: (val: number) => void;
  dockPadCapacity: number;
  setDockPadCapacity: (val: number) => void;
  batteryChargeMode: BatteryChargeMode;
  setBatteryChargeMode: (m: BatteryChargeMode) => void;
  dockServiceSequence: DockServiceSequence;
  setDockServiceSequence: (s: DockServiceSequence) => void;
  batteryChargeRate: number;
  setBatteryChargeRate: (val: number) => void;
  tankRefillRate: number;
  setTankRefillRate: (val: number) => void;
}

const TOPOLOGY_OPTIONS: { id: Exclude<TopologyType, 'CUSTOM_FIELD'>; label: string; icon: React.ReactNode }[] = [
  { id: 'OPEN_ACREAGE', label: 'Row-Crop Farm', icon: <Sprout className="w-3 h-3" /> },
  { id: 'STRUCTURED_ORCHARD', label: 'Orchard Alleys', icon: <Trees className="w-3 h-3" /> },
  { id: 'PATCHY_HOTSPOTS', label: 'Spot-Spray Plots', icon: <Flame className="w-3 h-3" /> },
  { id: 'TERRACED_MAZE', label: 'Terrace Hills', icon: <LayoutGrid className="w-3 h-3" /> },
  { id: 'SLOPED_VRA_TERRAIN', label: 'Contour Slope', icon: <Mountain className="w-3 h-3" /> },
];

export const ControlDeck: React.FC<ControlDeckProps> = ({
  isSingleTab,
  simMode,
  setSimMode,
  fleetSize,
  setFleetSize,
  topology,
  setTopology,
  seed,
  setSeed,
  algorithm,
  setAlgorithm,
  recommendedAlgo,
  selectedRaceAlgos,
  onToggleRaceAlgo,
  dockPreset,
  dockCount,
  onSelectDockPreset,
  dockAssignments,
  onSetDockAssignments,
  gpsOptions,
  onChangeGpsOptions,
  windConfig,
  setWindConfig,
  isPlaying,
  onTogglePlay,
  onStep,
  onReset,
  speed,
  onCycleSpeed,
  faultInjected,
  onToggleFault,
  sparsePylons,
  setSparsePylons,
  rowSpacing,
  setRowSpacing,
  passageFreq,
  setPassageFreq,
  batteryCapacity,
  setBatteryCapacity,
  tankCapacity,
  setTankCapacity,
  slopeClimbEnergy,
  setSlopeClimbEnergy,
  payloadWeightFactor,
  setPayloadWeightFactor,
  dockPadCapacity,
  setDockPadCapacity,
  batteryChargeMode,
  setBatteryChargeMode,
  dockServiceSequence,
  setDockServiceSequence,
  batteryChargeRate,
  setBatteryChargeRate,
  tankRefillRate,
  setTankRefillRate,
}) => {
  const [showAdvanced, setShowAdvanced] = useState(false);
  const [seedInput, setSeedInput] = useState(String(seed));

  useEffect(() => {
    setSeedInput(String(seed));
  }, [seed]);

  const commitSeed = (raw: string) => {
    setSeedInput(raw);
    const parsed = parseInt(raw, 10);
    if (!Number.isNaN(parsed) && parsed >= 0) {
      setSeed(parsed);
    }
  };

  const weatherList = Object.values(WEATHER_PRESETS);
  const activeWeatherId =
    windConfig.weatherPreset ?? (windConfig.windStrength === 0 ? 'CLEAR_CALM' : 'MODERATE_BREEZE');
  const windDirs: { label: string; dir: Heading }[] = [
    { label: 'N', dir: 0 },
    { label: 'E', dir: 1 },
    { label: 'S', dir: 2 },
    { label: 'W', dir: 3 },
  ];

  const multiDockPresets: { id: Exclude<DockLayoutPreset, 'CUSTOM'>; label: string }[] = [
    { id: 'CORNERS', label: 'Corners' },
    { id: 'MID_EDGES', label: 'Mid-Edges' },
    { id: 'CENTRAL_CROSS', label: 'Central' },
    { id: 'OPTIMIZED', label: 'k-Median Opt' },
  ];
  const singleDockPresets: { id: Exclude<DockLayoutPreset, 'CUSTOM'>; label: string }[] = [
    { id: 'SINGLE_DOCK', label: 'Center (19,19)' },
    { id: 'OPTIMIZED', label: '1-Median Opt' },
  ];
  const activeDockCount = dockCount;
  const singleDockEnabled = activeDockCount === 1;

  const dockSlotLabels = ['A', 'B', 'C', 'D'];
  const windShiftEnabled = Boolean(windConfig.shiftAtTick && windConfig.shiftAtTick > 0);

  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3.5 shadow-xl flex flex-col gap-3">
      {/* Row 1: 5 Specialized Field Topologies + Seed & Advanced */}
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-1 flex-wrap bg-slate-950 p-1 rounded-lg border border-slate-800">
          {TOPOLOGY_OPTIONS.map((opt) => {
            const active = topology === opt.id;
            return (
              <button
                key={opt.id}
                type="button"
                onClick={() => setTopology(opt.id)}
                className={`flex items-center space-x-1 px-2 py-1 rounded-md text-[11px] font-mono transition-colors ${
                  active
                    ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {opt.icon}
                <span>{opt.label}</span>
              </button>
            );
          })}
          {topology === 'CUSTOM_FIELD' && (
            <span className="px-2 py-1 rounded-md text-[11px] font-mono bg-amber-500/20 text-amber-300 border border-amber-500/40 font-semibold">
              Custom Design
            </span>
          )}
        </div>

        <div className="flex items-center space-x-1.5">
          <span className="text-[11px] font-mono text-slate-400">#</span>
          <input
            type="number"
            min={0}
            value={seedInput}
            onChange={(e) => commitSeed(e.target.value)}
            onBlur={() => setSeedInput(String(seed))}
            className="w-16 bg-slate-950 border border-slate-700 rounded-lg px-2 py-1 text-xs font-mono text-cyan-300 focus:outline-none focus:border-cyan-500"
          />
          <button
            type="button"
            onClick={() => setSeed(Math.floor(Math.random() * 9999) + 1)}
            className="p-1.5 bg-slate-800 hover:bg-slate-700 text-cyan-400 border border-slate-700 rounded-lg transition-colors"
            title="Random Seed"
          >
            <Shuffle className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={() => setShowAdvanced(!showAdvanced)}
            className={`p-1.5 rounded-lg border transition-colors ${
              showAdvanced
                ? 'bg-cyan-500/20 text-cyan-300 border-cyan-500/40'
                : 'bg-slate-800 text-slate-400 border-slate-700 hover:text-slate-200'
            }`}
            title="Configure Physics & Constraints"
          >
            <SlidersHorizontal className="w-3.5 h-3.5" />
          </button>
        </div>
      </div>

      {/* Row 2: Weather Conditions + Wind Direction + Dynamic Shift + Fleet Size */}
      <div className="flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono">
        <div className="flex items-center gap-1.5 flex-wrap">
          <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800 flex-wrap">
            {weatherList.map((wp) => {
              const active = activeWeatherId === wp.id;
              return (
                <button
                  key={wp.id}
                  type="button"
                  onClick={() =>
                    setWindConfig({
                      ...windConfig,
                      weatherPreset: wp.id,
                      tempCelsius: wp.tempCelsius,
                      humidityPercent: wp.humidityPercent,
                      windStrength: wp.windStrength,
                      batteryDrainMult: wp.batteryDrainMult,
                      driftMult: wp.driftMult,
                      hoverMult: wp.hoverMult,
                    })
                  }
                  className={`px-2 py-1 rounded-md transition-colors ${
                    active
                      ? 'bg-sky-500/20 text-sky-300 border border-sky-500/40 font-semibold'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                  title={wp.advisory}
                >
                  {wp.shortLabel}
                </button>
              );
            })}
          </div>

          {windConfig.windStrength > 0 && (
            <div className="flex items-center bg-slate-950 p-0.5 rounded-lg border border-slate-800">
              <span className="px-1.5 text-[10px] text-slate-500">Dir:</span>
              {windDirs.map((d) => (
                <button
                  key={d.dir}
                  type="button"
                  onClick={() => setWindConfig({ ...windConfig, windDirection: d.dir })}
                  className={`px-1.5 py-0.5 rounded text-[10px] transition-colors ${
                    windConfig.windDirection === d.dir
                      ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40 font-bold'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  {d.label}
                </button>
              ))}
            </div>
          )}

          <button
            type="button"
            onClick={() =>
              setWindConfig({
                ...windConfig,
                shiftAtTick: windShiftEnabled ? undefined : 80,
                shiftedDirection: (((windConfig.windDirection + 1) & 3) as Heading),
                shiftedStrength: 0.42,
              })
            }
            className={`flex items-center gap-1 px-2 py-1 rounded-lg border transition-colors ${
              windShiftEnabled
                ? 'bg-sky-500/20 text-sky-300 border-sky-500/40'
                : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200'
            }`}
            title="Simulate sudden 90° wind shift mid-mission (tick 80)"
          >
            <Wind className="w-3 h-3" />
            <span>{windShiftEnabled ? 'Wind Shift @80t' : '+ Wind Shift'}</span>
          </button>
        </div>

        {isSingleTab ? (
          <div className="flex items-center gap-1 bg-slate-950 p-0.5 rounded-lg border border-slate-800">
            <button
              type="button"
              onClick={() => setSimMode('FLEET')}
              className={`px-2.5 py-0.5 rounded transition-colors ${
                simMode === 'FLEET'
                  ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              Solver View (1 UAV)
            </button>
            <button
              type="button"
              onClick={() => setSimMode('RACE')}
              className={`px-2.5 py-0.5 rounded transition-colors ${
                simMode === 'RACE'
                  ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              Side-by-Side Race
            </button>
          </div>
        ) : (
          <div className="flex items-center gap-1 bg-slate-950 p-0.5 rounded-lg border border-slate-800">
            <span className="px-1.5 text-slate-400">Fleet UAVs:</span>
            {([2, 3, 4] as FleetSize[]).map((n) => (
              <button
                key={n}
                type="button"
                onClick={() => setFleetSize(n)}
                className={`px-2 py-0.5 rounded transition-colors ${
                  fleetSize === n
                    ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40 font-bold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {n}
              </button>
            ))}
          </div>
        )}
      </div>

      {/* Row 3: Depot Presets & Direct Move */}
      <div className="flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono">
        <div className="flex items-center gap-1.5 flex-wrap">
          <span className="text-slate-400 flex items-center gap-1">
            <MapPin className="w-3 h-3 text-cyan-400" />
            <span>Depots:</span>
          </span>
          <button
            type="button"
            onClick={() => onSelectDockPreset(singleDockEnabled ? 'CORNERS' : 'SINGLE_DOCK')}
            className={`px-2 py-1 rounded-lg border transition-colors font-semibold ${
              singleDockEnabled
                ? 'bg-emerald-500/20 text-emerald-300 border-emerald-500/40'
                : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200'
            }`}
            title="Enable or disable 1-Dock mode for Single UAV or Multi-UAV Fleet"
          >
            Single Dock: {singleDockEnabled ? 'ON (1 Hub)' : 'OFF (4 Hubs)'}
          </button>
          <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800">
            {(singleDockEnabled ? singleDockPresets : multiDockPresets).map((dp) => (
              <button
                key={dp.id}
                type="button"
                onClick={() => onSelectDockPreset(dp.id)}
                className={`px-2 py-1 rounded-md transition-colors ${
                  dockPreset === dp.id
                    ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {dp.label}
              </button>
            ))}
          </div>

          {simMode === 'FLEET' && !singleDockEnabled && (
            <div className="flex items-center gap-1 bg-slate-950 p-0.5 rounded-lg border border-slate-800">
              <span className="px-1.5 text-slate-500">Launch:</span>
              {Array.from({ length: isSingleTab ? 1 : fleetSize }, (_, uIdx) => {
                const assignedDock = (dockAssignments[uIdx] ?? uIdx) % activeDockCount;
                return (
                  <button
                    key={uIdx}
                    type="button"
                    onClick={() => {
                      const next = [...dockAssignments];
                      next[uIdx] = (assignedDock + 1) % activeDockCount;
                      onSetDockAssignments(next);
                    }}
                    className="px-1.5 py-0.5 rounded bg-slate-900 hover:bg-slate-800 text-cyan-300 border border-slate-800 transition-colors"
                    title={`Click to change UAV-${uIdx + 1} home dock`}
                  >
                    U{uIdx + 1}&rarr;{dockSlotLabels[assignedDock]}
                  </button>
                );
              })}
              {!isSingleTab && fleetSize > 1 && (
                <button
                  type="button"
                  onClick={() => {
                    const allSameA = dockAssignments.slice(0, fleetSize).every((d) => d === 0);
                    onSetDockAssignments(allSameA ? [0, 1, 2, 3] : [0, 0, 0, 0]);
                  }}
                  className="px-1.5 py-0.5 rounded text-[10px] text-amber-300 hover:bg-slate-800"
                  title="Toggle launching all UAVs from Dock A vs spread across docks"
                >
                  {dockAssignments.slice(0, fleetSize).every((d) => d === 0) ? 'Spread' : 'All A'}
                </button>
              )}
            </div>
          )}
          {singleDockEnabled && (
            <span className="px-2 py-0.5 rounded bg-emerald-500/15 text-emerald-300 border border-emerald-500/30">
              {isSingleTab
                ? 'Single UAV @ Dock A'
                : `1-Dock Multi-UAV (${dockPadCapacity} Pad${dockPadCapacity > 1 ? 's' : ''} • ${dockServiceSequence === 'PARALLEL' ? 'Parallel' : 'Seq'} Charge+Refill)`}
            </span>
          )}
        </div>
        {dockPreset === 'CUSTOM' && (
          <span className="text-[10px] px-2 py-0.5 rounded bg-amber-500/15 text-amber-300 border border-amber-500/30">
            Custom Docks
          </span>
        )}
      </div>

      {/* Row 4: 6 Finalized Planner Algorithms */}
      <div className="grid grid-cols-3 sm:grid-cols-6 gap-1 bg-slate-950 p-1 rounded-lg border border-slate-800">
        {ALL_ALGORITHMS.map((id) => {
          const meta = ALGORITHM_CATALOG[id];
          const active =
            simMode === 'FLEET' ? algorithm === id : selectedRaceAlgos.includes(id);
          const isRec = recommendedAlgo === id;
          return (
            <button
              key={id}
              type="button"
              onClick={() =>
                simMode === 'FLEET' ? setAlgorithm(id) : onToggleRaceAlgo(id)
              }
              className={`px-1.5 py-1.5 rounded-md text-[10px] font-mono font-medium transition-colors text-center truncate ${
                active
                  ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40 font-semibold'
                  : isRec
                  ? 'text-emerald-300 border border-emerald-500/30 bg-emerald-950/20'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
              title={`${meta.name} (${meta.syllabusTag}) • Best on: ${meta.bestForLabel}`}
            >
              {simMode === 'RACE' ? (active ? '✓ ' : '+ ') : isRec ? '★ ' : ''}
              {meta.shortName}
            </button>
          );
        })}
      </div>

      {/* Row 5: Playback Transport & Fault Trigger */}
      <div className="flex flex-wrap items-center justify-between gap-2 pt-1">
        <div className="flex items-center space-x-1.5">
          <button
            type="button"
            onClick={onTogglePlay}
            className="flex items-center space-x-1.5 px-3 py-1.5 bg-emerald-600 hover:bg-emerald-500 text-slate-950 font-semibold rounded-lg text-xs transition-colors"
          >
            {isPlaying ? <Pause className="w-3.5 h-3.5" /> : <Play className="w-3.5 h-3.5" />}
            <span>{isPlaying ? 'Pause' : 'Run Mission'}</span>
          </button>

          <button
            type="button"
            onClick={onStep}
            disabled={isPlaying}
            className="p-1.5 bg-slate-800 hover:bg-slate-700 disabled:opacity-40 text-slate-200 border border-slate-700 rounded-lg transition-colors"
            title="Step 1 Tick"
          >
            <SkipForward className="w-3.5 h-3.5" />
          </button>

          <button
            type="button"
            onClick={onCycleSpeed}
            className="flex items-center space-x-1 px-2 py-1.5 bg-slate-800 hover:bg-slate-700 text-amber-300 border border-slate-700 rounded-lg text-[11px] font-mono transition-colors"
            title="Cycle Playback Speed"
          >
            <Gauge className="w-3 h-3" />
            <span>{speed}</span>
          </button>

          <button
            type="button"
            onClick={onReset}
            className="p-1.5 bg-slate-800 hover:bg-slate-700 text-slate-300 border border-slate-700 rounded-lg transition-colors"
            title="Reset Mission"
          >
            <RotateCcw className="w-3.5 h-3.5" />
          </button>
        </div>

        {simMode === 'FLEET' && !isSingleTab && fleetSize > 1 && (
          <button
            type="button"
            onClick={onToggleFault}
            className={`flex items-center space-x-1.5 px-2.5 py-1.5 rounded-lg text-[11px] font-mono border transition-colors ${
              faultInjected
                ? 'bg-red-500/20 text-red-300 border-red-500/40'
                : 'bg-slate-800 text-slate-300 border-slate-700 hover:text-red-300'
            }`}
            title="Disable UAV-Bravo at tick 60 to test dynamic swarm re-partitioning"
          >
            <AlertOctagon className="w-3.5 h-3.5" />
            <span>{faultInjected ? 'Fault Active (UAV-B)' : 'Inject UAV Fault'}</span>
          </button>
        )}
      </div>

      {/* Collapsible Physics & Field Parameters */}
      {showAdvanced && (
        <div className="pt-3 border-t border-slate-800 grid grid-cols-1 sm:grid-cols-2 gap-3 text-[11px] font-mono text-slate-300">
          {topology === 'OPEN_ACREAGE' && (
            <div>
              <div className="flex justify-between mb-1">
                <span>Obstacles (Pylons):</span>
                <span className="text-cyan-400">{sparsePylons}</span>
              </div>
              <input
                type="range"
                min={0}
                max={20}
                step={1}
                value={sparsePylons}
                onChange={(e) => setSparsePylons(parseInt(e.target.value, 10))}
                className="w-full accent-cyan-500"
              />
            </div>
          )}

          {topology === 'STRUCTURED_ORCHARD' && (
            <>
              <div>
                <div className="flex justify-between mb-1">
                  <span>Tree Row Spacing:</span>
                  <span className="text-amber-400">{rowSpacing} cells</span>
                </div>
                <input
                  type="range"
                  min={2}
                  max={3}
                  step={1}
                  value={rowSpacing}
                  onChange={(e) => setRowSpacing(parseInt(e.target.value, 10))}
                  className="w-full accent-amber-500"
                />
              </div>
              <div>
                <div className="flex justify-between mb-1">
                  <span>Cross-Alley Gaps:</span>
                  <span className="text-amber-400">{Math.round(passageFreq * 100)}%</span>
                </div>
                <input
                  type="range"
                  min={0.2}
                  max={0.55}
                  step={0.05}
                  value={passageFreq}
                  onChange={(e) => setPassageFreq(parseFloat(e.target.value))}
                  className="w-full accent-amber-500"
                />
              </div>
            </>
          )}

          <div>
            <div className="flex justify-between mb-1">
              <span>UAV Battery Capacity:</span>
              <span className="text-emerald-400">{batteryCapacity} E</span>
            </div>
            <input
              type="range"
              min={110}
              max={260}
              step={10}
              value={batteryCapacity}
              onChange={(e) => setBatteryCapacity(parseInt(e.target.value, 10))}
              className="w-full accent-emerald-500"
            />
          </div>

          <div>
            <div className="flex justify-between mb-1">
              <span>Spray Tank Capacity:</span>
              <span className="text-emerald-400">{tankCapacity} L</span>
            </div>
            <input
              type="range"
              min={40}
              max={140}
              step={10}
              value={tankCapacity}
              onChange={(e) => setTankCapacity(parseInt(e.target.value, 10))}
              className="w-full accent-emerald-500"
            />
          </div>

          <div>
            <div className="flex justify-between mb-1">
              <span>Slope Climb Penalty:</span>
              <span className="text-sky-400">{slopeClimbEnergy.toFixed(1)} E/lvl</span>
            </div>
            <input
              type="range"
              min={0}
              max={2.0}
              step={0.1}
              value={slopeClimbEnergy}
              onChange={(e) => setSlopeClimbEnergy(parseFloat(e.target.value))}
              className="w-full accent-sky-500"
            />
          </div>

          <div>
            <div className="flex justify-between mb-1">
              <span>Payload Mass Coupling:</span>
              <span className="text-sky-400">{Math.round(payloadWeightFactor * 100)}%</span>
            </div>
            <input
              type="range"
              min={0}
              max={0.6}
              step={0.05}
              value={payloadWeightFactor}
              onChange={(e) => setPayloadWeightFactor(parseFloat(e.target.value))}
              className="w-full accent-sky-500"
            />
          </div>

          <div>
            <div className="flex justify-between mb-1">
              <span>Battery Charge Rate ({batteryChargeMode === 'SWAP' ? 'Hot-Swap 6t' : 'Fast Charge'}):</span>
              <span className="text-emerald-400">{batteryChargeRate} E/tick</span>
            </div>
            <input
              type="range"
              min={6}
              max={30}
              step={2}
              disabled={batteryChargeMode === 'SWAP'}
              value={batteryChargeRate}
              onChange={(e) => setBatteryChargeRate(parseInt(e.target.value, 10))}
              className="w-full accent-emerald-500 disabled:opacity-40"
            />
          </div>

          <div>
            <div className="flex justify-between mb-1">
              <span>Tank Refill Pump Rate:</span>
              <span className="text-cyan-400">{tankRefillRate} L/tick (+2t prime)</span>
            </div>
            <input
              type="range"
              min={4}
              max={20}
              step={2}
              value={tankRefillRate}
              onChange={(e) => setTankRefillRate(parseInt(e.target.value, 10))}
              className="w-full accent-cyan-500"
            />
          </div>

          <div className="sm:col-span-2 flex flex-wrap items-center justify-between gap-2 pt-1 border-t border-slate-800/80">
            <div className="flex items-center gap-1.5">
              <span className="text-slate-400">Dock Pads:</span>
              {[1, 2].map((cap) => (
                <button
                  key={cap}
                  type="button"
                  onClick={() => setDockPadCapacity(cap)}
                  className={`px-2 py-0.5 rounded border ${
                    dockPadCapacity === cap
                      ? 'bg-cyan-500/20 text-cyan-300 border-cyan-500/40 font-bold'
                      : 'bg-slate-950 text-slate-400 border-slate-800'
                  }`}
                >
                  {cap} Pad{cap > 1 ? 's' : ''}
                </button>
              ))}
            </div>

            <div className="flex items-center gap-1.5">
              <span className="text-slate-400">Battery:</span>
              {(['FAST_CHARGE', 'SWAP'] as BatteryChargeMode[]).map((bm) => (
                <button
                  key={bm}
                  type="button"
                  onClick={() => setBatteryChargeMode(bm)}
                  className={`px-2 py-0.5 rounded border ${
                    batteryChargeMode === bm
                      ? 'bg-emerald-500/20 text-emerald-300 border-emerald-500/40 font-bold'
                      : 'bg-slate-950 text-slate-400 border-slate-800'
                  }`}
                >
                  {bm === 'FAST_CHARGE' ? 'Fast Charge' : 'Hot-Swap (12s)'}
                </button>
              ))}
            </div>

            <div className="flex items-center gap-1.5">
              <span className="text-slate-400">Dock Service:</span>
              {(['PARALLEL', 'SEQUENTIAL'] as DockServiceSequence[]).map((seq) => (
                <button
                  key={seq}
                  type="button"
                  onClick={() => setDockServiceSequence(seq)}
                  className={`px-2 py-0.5 rounded border ${
                    dockServiceSequence === seq
                      ? 'bg-amber-500/20 text-amber-300 border-amber-500/40 font-bold'
                      : 'bg-slate-950 text-slate-400 border-slate-800'
                  }`}
                >
                  {seq === 'PARALLEL' ? 'Parallel (Auto)' : 'Sequential'}
                </button>
              ))}
            </div>
          </div>

          {/* Field Scale & GPS Map Anchor */}
          <div className="sm:col-span-2 pt-2 border-t border-slate-800 flex flex-col gap-2">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <span className="text-slate-300 font-semibold">
                Field Scale &amp; GPS Anchor ({40 * gpsOptions.cellSizeMeters}m ×{' '}
                {40 * gpsOptions.cellSizeMeters}m ={' '}
                {((1600 * gpsOptions.cellSizeMeters * gpsOptions.cellSizeMeters) / 10000).toFixed(2)} ha)
              </span>
              <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800">
                {[2, 5, 10].map((m) => (
                  <button
                    key={m}
                    type="button"
                    onClick={() => onChangeGpsOptions({ ...gpsOptions, cellSizeMeters: m })}
                    className={`px-2 py-0.5 rounded transition-colors ${
                      gpsOptions.cellSizeMeters === m
                        ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40 font-bold'
                        : 'text-slate-400 hover:text-slate-200'
                    }`}
                  >
                    {m}m/cell
                  </button>
                ))}
              </div>
            </div>

            <div className="grid grid-cols-2 sm:grid-cols-4 gap-2">
              <label className="flex flex-col gap-0.5 text-[10px] text-slate-400">
                <span>Origin Lat</span>
                <input
                  type="number"
                  step={0.0001}
                  value={gpsOptions.originLat}
                  onChange={(e) => {
                    const v = parseFloat(e.target.value);
                    if (!Number.isNaN(v)) onChangeGpsOptions({ ...gpsOptions, originLat: v });
                  }}
                  className="bg-slate-950 border border-slate-700 rounded px-2 py-1 text-cyan-300 font-mono"
                />
              </label>
              <label className="flex flex-col gap-0.5 text-[10px] text-slate-400">
                <span>Origin Lon</span>
                <input
                  type="number"
                  step={0.0001}
                  value={gpsOptions.originLon}
                  onChange={(e) => {
                    const v = parseFloat(e.target.value);
                    if (!Number.isNaN(v)) onChangeGpsOptions({ ...gpsOptions, originLon: v });
                  }}
                  className="bg-slate-950 border border-slate-700 rounded px-2 py-1 text-cyan-300 font-mono"
                />
              </label>
              <label className="flex flex-col gap-0.5 text-[10px] text-slate-400">
                <span>Cruise Alt (m)</span>
                <input
                  type="number"
                  min={1}
                  max={50}
                  step={0.5}
                  value={gpsOptions.cruiseAltitudeMeters}
                  onChange={(e) => {
                    const v = parseFloat(e.target.value);
                    if (!Number.isNaN(v) && v > 0) {
                      onChangeGpsOptions({ ...gpsOptions, cruiseAltitudeMeters: v });
                    }
                  }}
                  className="bg-slate-950 border border-slate-700 rounded px-2 py-1 text-emerald-300 font-mono"
                />
              </label>
              <label className="flex flex-col gap-0.5 text-[10px] text-slate-400">
                <span>Cruise Speed (m/s)</span>
                <input
                  type="number"
                  min={1}
                  max={25}
                  step={0.5}
                  value={gpsOptions.cruiseSpeedMs}
                  onChange={(e) => {
                    const v = parseFloat(e.target.value);
                    if (!Number.isNaN(v) && v > 0) {
                      onChangeGpsOptions({ ...gpsOptions, cruiseSpeedMs: v });
                    }
                  }}
                  className="bg-slate-950 border border-slate-700 rounded px-2 py-1 text-emerald-300 font-mono"
                />
              </label>
            </div>
          </div>
        </div>
      )}
    </div>
  );
};
