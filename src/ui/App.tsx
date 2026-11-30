import React, { useState, useEffect, useMemo, useCallback, useRef } from 'react';
import { FieldGrid } from '../simulation/FieldGrid';
import {
  TopologyType,
  CellType,
  Coordinates,
  ConnectivityValidationResult,
  DockLayoutPreset,
  DockingHubConfig,
  getDockPresetHubs,
} from '../simulation/types';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { optimizeDockLocationsKMedian } from '../simulation/maxFlow';
import {
  BenchmarkComparisonRow,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  EnergyConfig,
  FleetSize,
  MissionResult,
  PlannerAlgorithm,
  SimulationMode,
  SimulationRunRecord,
  WindConfig,
} from '../simulation/plannerTypes';
import { compareAlgorithmsOnField, runCoverageMission } from '../simulation/planners';
import { generateOpenAcreage } from '../environments/openField';
import { generateStructuredOrchard } from '../environments/orchardField';
import { CanvasField } from './CanvasField';
import { RaceGrid } from './RaceGrid';
import { ControlDeck, PlaybackSpeed } from './ControlDeck';
import { TelemetryHUD } from './TelemetryHUD';
import { GraduationCap, Users, Swords } from 'lucide-react';

type BriefTab = 'PHYSICS' | 'ALGOS' | 'CPP';

export const App: React.FC = () => {
  const [simMode, setSimMode] = useState<SimulationMode>('FLEET');
  const [fleetSize, setFleetSize] = useState<FleetSize>(4);

  const [topology, setTopology] = useState<TopologyType>('STRUCTURED_ORCHARD');
  const [seed, setSeed] = useState<number>(42);
  const [sparsePylons, setSparsePylons] = useState<number>(8);
  const [rowSpacing, setRowSpacing] = useState<number>(3);
  const [passageFreq, setPassageFreq] = useState<number>(0.35);

  const [dockPreset, setDockPreset] = useState<DockLayoutPreset>('CORNERS');
  const [customDocks, setCustomDocks] = useState<DockingHubConfig[]>(() =>
    getDockPresetHubs('CORNERS')
  );
  const [moveDockIndex, setMoveDockIndex] = useState<number | null>(null);

  const [algorithm, setAlgorithm] = useState<PlannerAlgorithm>('PROPOSED_FLOW_STC_V3');
  const [selectedRaceAlgos, setSelectedRaceAlgos] = useState<PlannerAlgorithm[]>([
    'GREEDY_BASELINE',
    'PROPOSED_FLOW_STC_V3',
  ]);
  const [windConfig, setWindConfig] = useState<WindConfig>(DEFAULT_WIND_CONFIG);
  const [batteryCapacity, setBatteryCapacity] = useState<number>(
    DEFAULT_ENERGY_CONFIG.batteryCapacity
  );
  const [tankCapacity, setTankCapacity] = useState<number>(DEFAULT_ENERGY_CONFIG.tankCapacity);

  const [isPlaying, setIsPlaying] = useState<boolean>(false);
  const [speed, setSpeed] = useState<PlaybackSpeed>('5x');
  const [frameIndex, setFrameIndex] = useState<number>(0);
  const [faultInjected, setFaultInjected] = useState<boolean>(false);
  const [dynamicNfz, setDynamicNfz] = useState<{ tick: number; cells: Coordinates[] } | undefined>(
    undefined
  );

  const [selectedCompareAlgos, setSelectedCompareAlgos] = useState<PlannerAlgorithm[]>([
    'GREEDY_BASELINE',
    'DIJKSTRA_SWEEP',
    'ASTAR_BACKTRACK',
    'DP_HELD_KARP',
    'PROPOSED_FLOW_STC_V3',
  ]);
  const [comparisonRows, setComparisonRows] = useState<BenchmarkComparisonRow[] | null>(null);
  const [comparisonSource, setComparisonSource] = useState<'TS' | 'CPP14' | null>(null);
  const [isComparingCpp, setIsComparingCpp] = useState<boolean>(false);
  const [briefTab, setBriefTab] = useState<BriefTab>('PHYSICS');

  const [runHistory, setRunHistory] = useState<SimulationRunRecord[]>([]);
  const nextRunIdRef = useRef<number>(1);
  const loggedMissionKeyRef = useRef<string>('');

  const [baseGrid, setBaseGrid] = useState<FieldGrid>(() =>
    generateStructuredOrchard({ seed: 42, rowSpacing: 3, passageFrequency: 0.35, barrierClusters: 2 })
  );

  // Rebuild field whenever topology, seed, or dock configuration changes
  useEffect(() => {
    const docksToApply = dockPreset === 'CORNERS' ? undefined : customDocks;
    const next =
      topology === 'OPEN_ACREAGE'
        ? generateOpenAcreage({
            seed,
            sparsePylonCount: sparsePylons,
            customDocks: docksToApply,
          })
        : generateStructuredOrchard({
            seed,
            rowSpacing,
            passageFrequency: passageFreq,
            barrierClusters: 2,
            customDocks: docksToApply,
          });
    setBaseGrid(next);
    setFrameIndex(0);
    setIsPlaying(false);
    setDynamicNfz(undefined);
    setComparisonRows(null);
  }, [topology, seed, sparsePylons, rowSpacing, passageFreq, dockPreset, customDocks]);

  const energyConfig: EnergyConfig = useMemo(
    () => ({
      ...DEFAULT_ENERGY_CONFIG,
      batteryCapacity,
      tankCapacity,
    }),
    [batteryCapacity, tankCapacity]
  );

  const connectivity: ConnectivityValidationResult = useMemo(
    () => validateFieldConnectivity(baseGrid),
    [baseGrid]
  );

  // Fleet Mode mission
  const fleetMission: MissionResult = useMemo(() => {
    return runCoverageMission(baseGrid, {
      algorithm,
      fleetSize,
      energyConfig,
      windConfig,
      recordFrames: true,
      faultAtTick: faultInjected && fleetSize > 1 ? 60 : undefined,
      faultUavId: 1,
      dynamicNfz,
    });
  }, [baseGrid, algorithm, fleetSize, energyConfig, windConfig, faultInjected, dynamicNfz]);

  // Multi-Algo Race Mode missions (1 Drone per selected algorithm)
  const raceMissions: Record<PlannerAlgorithm, MissionResult | undefined> = useMemo(() => {
    const map: Record<PlannerAlgorithm, MissionResult | undefined> = {
      GREEDY_BASELINE: undefined,
      DIJKSTRA_SWEEP: undefined,
      ASTAR_BACKTRACK: undefined,
      DP_HELD_KARP: undefined,
      PROPOSED_FLOW_STC_V3: undefined,
    };
    if (simMode !== 'RACE') return map;
    for (const algo of selectedRaceAlgos) {
      map[algo] = runCoverageMission(baseGrid, {
        algorithm: algo,
        fleetSize: 1,
        energyConfig,
        windConfig,
        recordFrames: true,
      });
    }
    return map;
  }, [simMode, selectedRaceAlgos, baseGrid, energyConfig, windConfig]);

  const maxFrameIndex = useMemo(() => {
    if (simMode === 'FLEET') {
      return Math.max(0, fleetMission.frames.length - 1);
    }
    let m = 0;
    for (const algo of selectedRaceAlgos) {
      const res = raceMissions[algo];
      if (res) m = Math.max(m, res.frames.length - 1);
    }
    return m;
  }, [simMode, fleetMission, raceMissions, selectedRaceAlgos]);

  useEffect(() => {
    setFrameIndex((prev) => Math.min(prev, maxFrameIndex));
  }, [maxFrameIndex]);

  // Automatically record simulation run results into persistent Ledger upon completion
  useEffect(() => {
    if (maxFrameIndex === 0 || frameIndex < maxFrameIndex) return;
    const windLabel =
      windConfig.windStrength > 0
        ? `${['N', 'E', 'S', 'W'][windConfig.windDirection]} ${Math.round(windConfig.windStrength * 100)}%`
        : 'Calm';
    const dockSig = customDocks
      .map((h) => `${h.centerCoordinates.x},${h.centerCoordinates.y}`)
      .join(';');

    if (simMode === 'FLEET') {
      const key = `FLEET|${fleetSize}|${dockPreset}|${dockSig}|${topology}|${seed}|${algorithm}|${windLabel}|${faultInjected}`;
      if (loggedMissionKeyRef.current === key) return;
      loggedMissionKeyRef.current = key;
      const rec: SimulationRunRecord = {
        id: nextRunIdRef.current++,
        mode: 'FLEET',
        fleetSize,
        dockPreset,
        topology,
        seed,
        windLabel,
        faultInjected: faultInjected && fleetSize > 1,
        metrics: fleetMission.metrics,
      };
      setRunHistory((prev) => [rec, ...prev].slice(0, 40));
    } else {
      const key = `RACE|${selectedRaceAlgos.join(',')}|${dockPreset}|${dockSig}|${topology}|${seed}|${windLabel}`;
      if (loggedMissionKeyRef.current === key) return;
      loggedMissionKeyRef.current = key;
      const newRecords: SimulationRunRecord[] = [];
      for (const algo of selectedRaceAlgos) {
        const res = raceMissions[algo];
        if (!res) continue;
        newRecords.push({
          id: nextRunIdRef.current++,
          mode: 'RACE',
          fleetSize: 1,
          dockPreset,
          topology,
          seed,
          windLabel,
          faultInjected: false,
          metrics: res.metrics,
        });
      }
      if (newRecords.length > 0) {
        setRunHistory((prev) => [...newRecords.reverse(), ...prev].slice(0, 40));
      }
    }
  }, [
    frameIndex,
    maxFrameIndex,
    simMode,
    fleetSize,
    dockPreset,
    customDocks,
    topology,
    seed,
    algorithm,
    windConfig,
    faultInjected,
    fleetMission,
    raceMissions,
    selectedRaceAlgos,
  ]);

  // Playback loop
  useEffect(() => {
    if (!isPlaying) return;
    if (frameIndex >= maxFrameIndex) {
      setIsPlaying(false);
      return;
    }

    if (speed === 'INSTANT') {
      setFrameIndex(maxFrameIndex);
      setIsPlaying(false);
      return;
    }

    const intervalMs = speed === '1x' ? 45 : 10;
    const timer = window.setInterval(() => {
      setFrameIndex((prev) => {
        if (prev >= maxFrameIndex) {
          setIsPlaying(false);
          return maxFrameIndex;
        }
        return prev + 1;
      });
    }, intervalMs);

    return () => window.clearInterval(timer);
  }, [isPlaying, speed, frameIndex, maxFrameIndex]);

  const { displayGrid, partialTrails, activeFrame } = useMemo(() => {
    const g = baseGrid.clone();
    const clampedIdx = Math.min(frameIndex, Math.max(0, fleetMission.frames.length - 1));
    const frame = fleetMission.frames[clampedIdx];

    if (dynamicNfz && clampedIdx >= dynamicNfz.tick) {
      for (const pt of dynamicNfz.cells) {
        if (!g.isDockZone(pt.x, pt.y) && g.isInBounds(pt.x, pt.y)) {
          g.setCell(pt.x, pt.y, CellType.OBSTACLE);
        }
      }
    }

    for (let f = 0; f <= clampedIdx; f++) {
      const fr = fleetMission.frames[f];
      if (!fr) continue;
      for (const cellIdx of fr.newlyTreatedIndices) {
        g.setCellByIndex(cellIdx, CellType.TREATED_CROP);
      }
    }

    const trails = fleetMission.fullTrails.map((trail, uIdx) => {
      const steps = frame?.uavs[uIdx]?.stepsTaken ?? 0;
      return trail.slice(0, steps + 1);
    });

    return {
      displayGrid: g,
      partialTrails: trails,
      activeFrame: frame,
    };
  }, [baseGrid, fleetMission, frameIndex, dynamicNfz]);

  const handleCellClick = useCallback(
    (coords: Coordinates, currentType: CellType) => {
      if (moveDockIndex !== null) {
        const cloned = baseGrid.clone();
        if (cloned.relocateDock(moveDockIndex, coords.x, coords.y)) {
          const updatedHubs = cloned.getDockHubs().map((h) => ({
            ...h,
            centerCoordinates: { ...h.centerCoordinates },
          }));
          setCustomDocks(updatedHubs);
          setDockPreset('CUSTOM');
          setMoveDockIndex(null);
          setFrameIndex(0);
          setIsPlaying(false);
        }
        return;
      }

      if (baseGrid.isDockZone(coords.x, coords.y)) return;

      if (frameIndex > 0) {
        setDynamicNfz((prev) => ({
          tick: frameIndex + 1,
          cells: [...(prev?.cells ?? []), coords],
        }));
        return;
      }

      const next = baseGrid.clone();
      if (currentType === CellType.OBSTACLE) {
        next.setCell(coords.x, coords.y, CellType.UNCOV_CROP);
      } else {
        next.setCell(coords.x, coords.y, CellType.OBSTACLE);
      }
      setBaseGrid(next);
      setComparisonRows(null);
    },
    [baseGrid, frameIndex, moveDockIndex]
  );

  const handleSelectDockPreset = (preset: Exclude<DockLayoutPreset, 'CUSTOM'>) => {
    setMoveDockIndex(null);
    if (preset === 'OPTIMIZED') {
      const rawField =
        topology === 'OPEN_ACREAGE'
          ? generateOpenAcreage({ seed, sparsePylonCount: sparsePylons })
          : generateStructuredOrchard({
              seed,
              rowSpacing,
              passageFrequency: passageFreq,
              barrierClusters: 2,
            });
      const optHubs = optimizeDockLocationsKMedian(rawField);
      setCustomDocks(optHubs);
      setDockPreset('OPTIMIZED');
    } else {
      setCustomDocks(getDockPresetHubs(preset));
      setDockPreset(preset);
    }
    setFrameIndex(0);
    setIsPlaying(false);
  };

  const handleTogglePlay = () => {
    if (frameIndex >= maxFrameIndex) setFrameIndex(0);
    if (speed === 'INSTANT') {
      setFrameIndex(maxFrameIndex);
      setIsPlaying(false);
      return;
    }
    setIsPlaying((p) => !p);
  };

  const handleReset = () => {
    setIsPlaying(false);
    setFrameIndex(0);
    setDynamicNfz(undefined);
    loggedMissionKeyRef.current = '';
  };

  const handleToggleCompareAlgo = (algo: PlannerAlgorithm) => {
    setSelectedCompareAlgos((prev) => {
      if (prev.includes(algo)) {
        return prev.length > 1 ? prev.filter((a) => a !== algo) : prev;
      }
      return [...prev, algo];
    });
  };

  const handleToggleRaceAlgo = (algo: PlannerAlgorithm) => {
    setSelectedRaceAlgos((prev) => {
      if (prev.includes(algo)) {
        return prev.length > 1 ? prev.filter((a) => a !== algo) : prev;
      }
      return [...prev, algo];
    });
    setFrameIndex(0);
    setIsPlaying(false);
  };

  const handleRunComparison = async (useCpp: boolean) => {
    const activeFleet: FleetSize = simMode === 'RACE' ? 1 : fleetSize;
    if (useCpp) {
      setIsComparingCpp(true);
      try {
        const docksParam =
          dockPreset === 'CORNERS' || dockPreset === 'MID_EDGES' || dockPreset === 'CENTRAL_CROSS'
            ? dockPreset
            : customDocks
                .map((h) => `${h.centerCoordinates.x},${h.centerCoordinates.y}`)
                .join(',');
        const params = new URLSearchParams({
          topology,
          seed: String(seed),
          windDir: String(windConfig.windDirection),
          windStrength: String(windConfig.windStrength),
          battery: String(batteryCapacity),
          tank: String(tankCapacity),
          fleet: String(activeFleet),
          docks: docksParam,
        });
        const resp = await fetch(`/api/cpp-compare?${params.toString()}`);
        if (resp.ok) {
          const allRows: BenchmarkComparisonRow[] = await resp.json();
          setComparisonRows(
            allRows.filter((r) => selectedCompareAlgos.includes(r.algorithm))
          );
          setComparisonSource('CPP14');
          setIsComparingCpp(false);
          return;
        }
      } catch {
        // Fallback smoothly to parity-verified TypeScript engine
      }
      setIsComparingCpp(false);
    }

    const rows = compareAlgorithmsOnField(
      baseGrid,
      energyConfig,
      windConfig,
      selectedCompareAlgos,
      activeFleet
    );
    setComparisonRows(rows);
    setComparisonSource('TS');
  };

  const downloadCsv = (filename: string, content: string) => {
    const blob = new Blob([content], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleExportCsv = () => {
    if (!comparisonRows) return;
    const header =
      'algorithm,coverage_pct,total_energy,saved_pct,turns90,revisit_pct,hover_ticks,hotspot_latency,makespan_ticks,compute_ms\n';
    const body = comparisonRows
      .map(
        (r) =>
          `${r.algorithm},${r.metrics.coveragePercent.toFixed(2)},${r.metrics.totalEnergy.toFixed(2)},${r.energySavingsVsBaselinePercent.toFixed(2)},${r.metrics.totalTurns90},${r.metrics.revisitPercent.toFixed(2)},${r.metrics.hoverWaitTicks},${r.metrics.avgHotspotLatency.toFixed(2)},${r.metrics.makespanTicks},${r.metrics.computeTimeMs.toFixed(2)}`
      )
      .join('\n');
    downloadCsv(`uav_v4_benchmark_${topology}_seed${seed}.csv`, header + body);
  };

  const handleExportHistoryCsv = () => {
    if (runHistory.length === 0) return;
    const header =
      'run_id,mode,fleet_size,dock_preset,topology,seed,wind,fault,algorithm,coverage_pct,total_energy,turns90,revisit_pct,hover_ticks,hotspot_latency,makespan_ticks\n';
    const body = runHistory
      .map(
        (r) =>
          `${r.id},${r.mode},${r.fleetSize},${r.dockPreset},${r.topology},${r.seed},${r.windLabel},${r.faultInjected},${r.metrics.algorithm},${r.metrics.coveragePercent.toFixed(2)},${r.metrics.totalEnergy.toFixed(2)},${r.metrics.totalTurns90},${r.metrics.revisitPercent.toFixed(2)},${r.metrics.hoverWaitTicks},${r.metrics.avgHotspotLatency.toFixed(2)},${r.metrics.makespanTicks}`
      )
      .join('\n');
    downloadCsv('uav_v4_simulation_ledger.csv', header + body);
  };

  const summarySourceFrame =
    simMode === 'FLEET'
      ? activeFrame
      : raceMissions[selectedRaceAlgos[0]]?.frames[
          Math.min(
            frameIndex,
            Math.max(0, (raceMissions[selectedRaceAlgos[0]]?.frames.length ?? 1) - 1)
          )
        ];

  return (
    <div className="min-h-screen bg-slate-950 text-slate-100 flex flex-col">
      {/* Header with Top Mode Switch */}
      <header className="border-b border-slate-800 bg-slate-900/80 backdrop-blur-md sticky top-0 z-50">
        <div className="max-w-7xl mx-auto px-4 py-2.5 sm:px-6 flex flex-wrap items-center justify-between gap-3">
          <div className="flex items-center space-x-3">
            <div className="w-9 h-9 rounded-xl bg-gradient-to-br from-emerald-500 to-cyan-600 flex items-center justify-center shadow-lg shadow-emerald-500/20">
              <GraduationCap className="w-5 h-5 text-slate-950" />
            </div>
            <div>
              <h1 className="text-sm sm:text-base font-bold tracking-tight text-white font-mono">
                Multi-UAV Coverage Path Planning (V4 Workbench)
              </h1>
              <p className="text-[11px] text-slate-400">
                CS3212 DAA • Relocatable Depots • Fleet vs Multi-Algo Race • C++14 & TS
              </p>
            </div>
          </div>

          {/* Top Mode Switch */}
          <div className="flex bg-slate-950 p-1 rounded-xl border border-slate-800 font-mono text-xs">
            <button
              type="button"
              onClick={() => {
                setSimMode('FLEET');
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              className={`flex items-center space-x-1.5 px-3 py-1.5 rounded-lg transition-colors ${
                simMode === 'FLEET'
                  ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <Users className="w-3.5 h-3.5" />
              <span>Fleet (1–4 Drones)</span>
            </button>
            <button
              type="button"
              onClick={() => {
                setSimMode('RACE');
                setMoveDockIndex(null);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              className={`flex items-center space-x-1.5 px-3 py-1.5 rounded-lg transition-colors ${
                simMode === 'RACE'
                  ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <Swords className="w-3.5 h-3.5" />
              <span>Multi-Algo Race (1 Drone)</span>
            </button>
          </div>
        </div>
      </header>

      <main className="flex-1 max-w-7xl w-full mx-auto px-4 py-5 sm:px-6 grid grid-cols-1 lg:grid-cols-12 gap-5 items-start">
        <div className="lg:col-span-7 flex flex-col gap-3">
          {simMode === 'FLEET' ? (
            <CanvasField
              grid={displayGrid}
              onCellClick={handleCellClick}
              uavs={activeFrame?.uavs ?? []}
              trails={partialTrails}
              sectorOwner={fleetMission.sectorOwner}
              bottleneckIndices={fleetMission.bottleneckIndices}
              windConfig={windConfig}
              isMidFlight={frameIndex > 0}
              moveDockIndex={moveDockIndex}
            />
          ) : (
            <RaceGrid
              baseGrid={baseGrid}
              missions={raceMissions}
              selectedAlgos={selectedRaceAlgos}
              frameIndex={frameIndex}
              windConfig={windConfig}
            />
          )}

          <ControlDeck
            simMode={simMode}
            fleetSize={fleetSize}
            setFleetSize={(n) => {
              setFleetSize(n);
              setFrameIndex(0);
              setIsPlaying(false);
            }}
            topology={topology}
            setTopology={setTopology}
            seed={seed}
            setSeed={setSeed}
            algorithm={algorithm}
            setAlgorithm={(a) => {
              setAlgorithm(a);
              setFrameIndex(0);
              setIsPlaying(false);
            }}
            selectedRaceAlgos={selectedRaceAlgos}
            onToggleRaceAlgo={handleToggleRaceAlgo}
            dockPreset={dockPreset}
            onSelectDockPreset={handleSelectDockPreset}
            moveDockIndex={moveDockIndex}
            setMoveDockIndex={setMoveDockIndex}
            windConfig={windConfig}
            setWindConfig={setWindConfig}
            isPlaying={isPlaying}
            onTogglePlay={handleTogglePlay}
            onStep={() => setFrameIndex((p) => Math.min(maxFrameIndex, p + 1))}
            onReset={handleReset}
            speed={speed}
            onCycleSpeed={() =>
              setSpeed((s) => (s === '1x' ? '5x' : s === '5x' ? 'INSTANT' : '1x'))
            }
            faultInjected={faultInjected}
            onToggleFault={() => {
              setFaultInjected((f) => !f);
              setFrameIndex(0);
              setIsPlaying(false);
            }}
            sparsePylons={sparsePylons}
            setSparsePylons={setSparsePylons}
            rowSpacing={rowSpacing}
            setRowSpacing={setRowSpacing}
            passageFreq={passageFreq}
            setPassageFreq={setPassageFreq}
            batteryCapacity={batteryCapacity}
            setBatteryCapacity={setBatteryCapacity}
            tankCapacity={tankCapacity}
            setTankCapacity={setTankCapacity}
          />
        </div>

        <div className="lg:col-span-5 flex flex-col gap-4">
          <TelemetryHUD
            coveredCrop={summarySourceFrame?.coveredCropCells ?? 0}
            totalCrop={fleetMission.metrics.totalCropCells}
            currentTick={summarySourceFrame?.tick ?? 0}
            currentEnergy={summarySourceFrame?.totalEnergy ?? 0}
            currentTurns={summarySourceFrame?.totalTurns90 ?? 0}
            hoverWaitTicks={summarySourceFrame?.hoverWaitTicks ?? 0}
            uavs={summarySourceFrame?.uavs ?? []}
            finalMetrics={
              simMode === 'FLEET' && frameIndex >= maxFrameIndex ? fleetMission.metrics : null
            }
            connectivity={connectivity}
            minCutSize={fleetMission.bottleneckIndices.length}
            selectedCompareAlgos={selectedCompareAlgos}
            onToggleCompareAlgo={handleToggleCompareAlgo}
            comparisonRows={comparisonRows}
            comparisonSource={comparisonSource}
            isComparingCpp={isComparingCpp}
            onRunComparison={handleRunComparison}
            onExportCsv={handleExportCsv}
            runHistory={runHistory}
            onClearHistory={() => {
              setRunHistory([]);
              loggedMissionKeyRef.current = '';
            }}
            onExportHistoryCsv={handleExportHistoryCsv}
          />

          <div className="bg-slate-900/80 border border-slate-800 rounded-xl p-3.5 text-xs">
            <div className="grid grid-cols-3 gap-1 bg-slate-950 p-1 rounded-lg border border-slate-800 mb-3 font-mono text-[11px]">
              <button
                type="button"
                onClick={() => setBriefTab('PHYSICS')}
                className={`py-1 rounded-md transition-colors ${
                  briefTab === 'PHYSICS'
                    ? 'bg-slate-800 text-amber-300 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                V4 Features
              </button>
              <button
                type="button"
                onClick={() => setBriefTab('ALGOS')}
                className={`py-1 rounded-md transition-colors ${
                  briefTab === 'ALGOS'
                    ? 'bg-slate-800 text-cyan-300 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                5 DAA Methods
              </button>
              <button
                type="button"
                onClick={() => setBriefTab('CPP')}
                className={`py-1 rounded-md transition-colors ${
                  briefTab === 'CPP'
                    ? 'bg-slate-800 text-emerald-300 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                C++14 Engine
              </button>
            </div>

            {briefTab === 'PHYSICS' && (
              <ul className="space-y-1 text-[11px] text-slate-300 list-disc list-inside">
                <li>
                  <strong>Relocatable Depots + k-Median:</strong> Move any 3×3 station manually or click <code>Auto-Opt (k-Med)</code> to minimize graph return distance.
                </li>
                <li>
                  <strong>Fleet vs Multi-Algo Race:</strong> Test 1–4 drones cooperatively or race 2–5 algorithms side-by-side with 1 drone.
                </li>
                <li>
                  <strong>Persistent Sim Ledger:</strong> Every completed run logs to the Run Ledger with inline SVG charts &amp; CSV export.
                </li>
              </ul>
            )}

            {briefTab === 'ALGOS' && (
              <ul className="space-y-1 text-[11px] text-slate-300 list-disc list-inside">
                <li>
                  <strong>Greedy &amp; Dijkstra Sweep (Units I, IV):</strong> Uncoordinated frontier vs fixed lawnmower baselines.
                </li>
                <li>
                  <strong>Wind/Turn A* + Backtrack &amp; Held-Karp DP (Units I, III, VI):</strong> State-space (x,y,h) A* and exact O(K²·2^K) bitmask TSP DP.
                </li>
                <li>
                  <strong>Proposed Flow-STC v3 (Units I–VI):</strong> Edmonds-Karp flow balancing, Min-Cut analysis, crosswind strips, and O(1) Dijkstra energy guard.
                </li>
              </ul>
            )}

            {briefTab === 'CPP' && (
              <div className="space-y-1.5 text-[11px] text-slate-300 font-mono">
                <p className="text-slate-400 font-sans">
                  ISO C++14 core supports custom depot coordinates &amp; fleet sizes 1–4:
                </p>
                <div className="bg-slate-950 border border-slate-800 rounded p-2 text-[10px] text-emerald-300">
                  npm run cpp:test
                  <br />
                  npm run cpp:benchmark
                </div>
              </div>
            )}
          </div>
        </div>
      </main>
    </div>
  );
};

export default App;
