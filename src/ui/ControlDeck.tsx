import React, { useState, useEffect } from 'react';
import { DockLayoutPreset, TopologyType } from '../simulation/types';
import {
  ALGORITHM_CATALOG,
  FleetSize,
  Heading,
  PlannerAlgorithm,
  SimulationMode,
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
} from 'lucide-react';

export type PlaybackSpeed = '1x' | '5x' | 'INSTANT';

interface ControlDeckProps {
  simMode: SimulationMode;
  fleetSize: FleetSize;
  setFleetSize: (n: FleetSize) => void;
  topology: TopologyType;
  setTopology: (top: TopologyType) => void;
  seed: number;
  setSeed: (seed: number) => void;
  algorithm: PlannerAlgorithm;
  setAlgorithm: (algo: PlannerAlgorithm) => void;
  selectedRaceAlgos: PlannerAlgorithm[];
  onToggleRaceAlgo: (algo: PlannerAlgorithm) => void;
  dockPreset: DockLayoutPreset;
  onSelectDockPreset: (preset: Exclude<DockLayoutPreset, 'CUSTOM'>) => void;
  moveDockIndex: number | null;
  setMoveDockIndex: (idx: number | null) => void;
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
}

export const ControlDeck: React.FC<ControlDeckProps> = ({
  simMode,
  fleetSize,
  setFleetSize,
  topology,
  setTopology,
  seed,
  setSeed,
  algorithm,
  setAlgorithm,
  selectedRaceAlgos,
  onToggleRaceAlgo,
  dockPreset,
  onSelectDockPreset,
  moveDockIndex,
  setMoveDockIndex,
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

  const algos: PlannerAlgorithm[] = [
    'GREEDY_BASELINE',
    'DIJKSTRA_SWEEP',
    'ASTAR_BACKTRACK',
    'DP_HELD_KARP',
    'PROPOSED_FLOW_STC_V3',
  ];

  const windPresets: { label: string; dir: Heading; str: number }[] = [
    { label: 'Calm', dir: 1, str: 0 },
    { label: 'Wind E', dir: 1, str: 0.3 },
    { label: 'Wind N', dir: 0, str: 0.3 },
  ];

  const dockPresets: { id: Exclude<DockLayoutPreset, 'CUSTOM'>; label: string }[] = [
    { id: 'CORNERS', label: 'Corners' },
    { id: 'MID_EDGES', label: 'Mid-Edges' },
    { id: 'CENTRAL_CROSS', label: 'Central' },
    { id: 'OPTIMIZED', label: 'Auto-Opt (k-Med)' },
  ];

  const dockSlotLabels = ['A', 'B', 'C', 'D'];

  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3.5 shadow-xl flex flex-col gap-3">
      {/* Row 1: Topology + Wind + Seed + Config */}
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2 flex-wrap">
          <div className="flex bg-slate-950 p-1 rounded-lg border border-slate-800">
            <button
              type="button"
              onClick={() => setTopology('OPEN_ACREAGE')}
              className={`flex items-center space-x-1 px-2.5 py-1 rounded-md text-xs font-medium transition-colors ${
                topology === 'OPEN_ACREAGE'
                  ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <Sprout className="w-3.5 h-3.5" />
              <span>Open</span>
            </button>
            <button
              type="button"
              onClick={() => setTopology('STRUCTURED_ORCHARD')}
              className={`flex items-center space-x-1 px-2.5 py-1 rounded-md text-xs font-medium transition-colors ${
                topology === 'STRUCTURED_ORCHARD'
                  ? 'bg-amber-500/20 text-amber-300 border border-amber-500/40'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <Trees className="w-3.5 h-3.5" />
              <span>Orchard</span>
            </button>
          </div>

          <div className="flex bg-slate-950 p-1 rounded-lg border border-slate-800">
            {windPresets.map((wp) => {
              const active =
                windConfig.windStrength === wp.str &&
                (wp.str === 0 || windConfig.windDirection === wp.dir);
              return (
                <button
                  key={wp.label}
                  type="button"
                  onClick={() =>
                    setWindConfig({ windDirection: wp.dir, windStrength: wp.str })
                  }
                  className={`px-2 py-1 rounded-md text-[11px] font-mono transition-colors ${
                    active
                      ? 'bg-sky-500/20 text-sky-300 border border-sky-500/40'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  {wp.label}
                </button>
              );
            })}
          </div>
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
            title="Configure Constraints"
          >
            <SlidersHorizontal className="w-3.5 h-3.5" />
          </button>
        </div>
      </div>

      {/* Row 2: Charging / Refill Station Placement + Fleet Count */}
      <div className="flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono">
        <div className="flex items-center gap-1.5 flex-wrap">
          <span className="text-slate-400 flex items-center gap-1">
            <MapPin className="w-3 h-3 text-cyan-400" />
            <span>Depots:</span>
          </span>
          <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800">
            {dockPresets.map((dp) => (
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

          {simMode === 'FLEET' && (
            <div className="flex items-center gap-0.5 bg-slate-950 p-0.5 rounded-lg border border-slate-800">
              <span className="px-1.5 text-slate-500">Move:</span>
              {dockSlotLabels.map((lbl, idx) => (
                <button
                  key={lbl}
                  type="button"
                  onClick={() => setMoveDockIndex(moveDockIndex === idx ? null : idx)}
                  className={`px-1.5 py-0.5 rounded transition-colors ${
                    moveDockIndex === idx
                      ? 'bg-amber-500/25 text-amber-300 border border-amber-500/50'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                  title={`Click to relocate Dock ${lbl} on canvas`}
                >
                  {lbl}
                </button>
              ))}
            </div>
          )}
        </div>

        {simMode === 'FLEET' && (
          <div className="flex items-center gap-1 bg-slate-950 p-0.5 rounded-lg border border-slate-800">
            <span className="px-1.5 text-slate-400">Drones:</span>
            {([1, 2, 3, 4] as FleetSize[]).map((n) => (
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

      {/* Row 3: Algorithm Selector (Single in Fleet Mode, Multi-Check in Race Mode) */}
      <div className="grid grid-cols-5 gap-1 bg-slate-950 p-1 rounded-lg border border-slate-800">
        {algos.map((id) => {
          const meta = ALGORITHM_CATALOG[id];
          const active =
            simMode === 'FLEET' ? algorithm === id : selectedRaceAlgos.includes(id);
          return (
            <button
              key={id}
              type="button"
              onClick={() =>
                simMode === 'FLEET' ? setAlgorithm(id) : onToggleRaceAlgo(id)
              }
              className={`px-1.5 py-1.5 rounded-md text-[10px] sm:text-[11px] font-mono font-medium transition-colors text-center truncate ${
                active
                  ? id === 'PROPOSED_FLOW_STC_V3'
                    ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40'
                    : 'bg-slate-800 text-white border border-slate-600'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
              title={`${meta.name} (${meta.syllabusTag})`}
            >
              {simMode === 'RACE' ? (active ? '✓ ' : '+ ') : ''}
              {meta.shortName}
            </button>
          );
        })}
      </div>

      {/* Row 4: Playback Transport & Mid-Flight Fault Trigger */}
      <div className="flex flex-wrap items-center justify-between gap-2 pt-1">
        <div className="flex items-center space-x-1.5">
          <button
            type="button"
            onClick={onTogglePlay}
            className="flex items-center space-x-1.5 px-3 py-1.5 bg-emerald-600 hover:bg-emerald-500 text-slate-950 font-semibold rounded-lg text-xs transition-colors"
          >
            {isPlaying ? <Pause className="w-3.5 h-3.5" /> : <Play className="w-3.5 h-3.5" />}
            <span>{isPlaying ? 'Pause' : 'Run'}</span>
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

        {simMode === 'FLEET' && fleetSize > 1 && (
          <button
            type="button"
            onClick={onToggleFault}
            className={`flex items-center space-x-1.5 px-2.5 py-1.5 rounded-lg text-[11px] font-mono border transition-colors ${
              faultInjected
                ? 'bg-red-500/20 text-red-300 border-red-500/40'
                : 'bg-slate-800 text-slate-300 border-slate-700 hover:text-red-300'
            }`}
            title="Disable UAV-Bravo at tick 60 to test dynamic fault recovery"
          >
            <AlertOctagon className="w-3.5 h-3.5" />
            <span>{faultInjected ? 'Fault Active (UAV-B)' : 'Inject UAV Fault'}</span>
          </button>
        )}
      </div>

      {/* Collapsible Constraints */}
      {showAdvanced && (
        <div className="pt-3 border-t border-slate-800 grid grid-cols-1 sm:grid-cols-2 gap-3 text-[11px] font-mono text-slate-300">
          {topology === 'OPEN_ACREAGE' ? (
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
          ) : (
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
              <span className="text-emerald-400">{tankCapacity} units</span>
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
        </div>
      )}
    </div>
  );
};
