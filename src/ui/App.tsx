import React, { useState, useEffect, useMemo, useCallback, useRef } from 'react';
import { FieldGrid, SerializedField } from '../simulation/FieldGrid';
import {
  TopologyType,
  CellType,
  ObstacleKind,
  ObstacleFlightRule,
  Coordinates,
  ConnectivityValidationResult,
  DockLayoutPreset,
  DockingHubConfig,
  getDockPresetHubs,
  ChemicalMode,
  ExclusionPolicy,
  GrowthStage,
  ScoutProfile,
  FieldScoutMap,
  TopDownSensorConfig,
} from '../simulation/types';
import { DEFAULT_TOP_DOWN_SENSOR_CONFIG } from '../simulation/canopyHeight';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { optimizeDockLocationsKMedian } from '../simulation/maxFlow';
import {
  ALL_ALGORITHMS,
  AppTopTab,
  BatteryChargeMode,
  BenchmarkComparisonRow,
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  DockServiceSequence,
  EnergyConfig,
  FleetSize,
  MissionResult,
  PlannerAlgorithm,
  SimulationMode,
  SimulationRunRecord,
  UavCommand,
  UavCommandType,
  WindConfig,
} from '../simulation/plannerTypes';
import { compareAlgorithmsOnField, runCoverageMission } from '../simulation/planners';
import { AutonomousScoutResult, runAutonomousScoutSurvey } from '../simulation/autonomousScout';
import {
  DroneIoLogEntry,
  DroneRawTelemetrySample,
  buildSprayDispatchBundle,
  exportAutonomousScanCommand,
  exportSampleDroneTelemetryJson,
  parseIncomingDroneTelemetry,
  processIncomingDroneTelemetry,
} from '../simulation/droneIoBridge';
import {
  DatasetDockMode,
  FarmDatasetRecord,
  buildFieldGridAndScoutFromDataset,
} from '../datasets';
import {
  DEFAULT_GPS_EXPORT_OPTIONS,
  GpsExportOptions,
  analyzeFieldAndRecommendPlanner,
  exportUavToMavlinkWaypoints,
  exportUavToQGCPlanJson,
} from '../simulation/advisorAndExport';
import { generateOpenAcreage } from '../environments/openField';
import { generateStructuredOrchard } from '../environments/orchardField';
import { generatePatchyHotspotsField } from '../environments/patchyHotspotField';
import { generateTerracedMazeField } from '../environments/terracedMazeField';
import { generateSlopedVraField } from '../environments/slopedVraField';
import {
  compileScoutMapToFieldGrid,
  generateMockScoutMap,
  ScoutCompileSummary,
} from '../environments/scoutMock';
import { CanvasField } from './CanvasField';
import { RaceGrid } from './RaceGrid';
import { ControlDeck, PlaybackSpeed } from './ControlDeck';
import { TelemetryHUD } from './TelemetryHUD';
import {
  FieldDesignerBar,
  DesignerBrush,
  BrushShape,
  ToolMode,
} from './FieldDesignerBar';
import { AgronomyScoutPanel } from './AgronomyScoutPanel';
import { CanopyTransectProfile } from './CanopyTransectProfile';
import { BenchmarkLab } from './BenchmarkLab';
import { PlaybackTimeline, TimelineEventMarker } from './PlaybackTimeline';
import {
  SavedFieldPreset,
  STARTER_TEMPLATES,
  deleteSavedPreset,
  listSavedPresets,
  loadAutosaveField,
  saveAutosaveField,
  saveNamedPreset,
} from './fieldPresets';
import { Plane, Users, FlaskConical, Tractor, AlertTriangle, Wrench } from 'lucide-react';

export const App: React.FC = () => {
  const [topTab, setTopTab] = useState<AppTopTab>('FLEET');
  const [singleSubMode, setSingleSubMode] = useState<SimulationMode>('FLEET');
  const [fleetSize, setFleetSize] = useState<FleetSize>(4);

  const [topology, setTopology] = useState<TopologyType>('STRUCTURED_ORCHARD');
  const [seed, setSeed] = useState<number>(42);
  const [sparsePylons, setSparsePylons] = useState<number>(6);
  const [rowSpacing, setRowSpacing] = useState<number>(4);
  const [passageFreq, setPassageFreq] = useState<number>(0.25);

  const [dockPreset, setDockPreset] = useState<DockLayoutPreset>('CORNERS');
  const [customDocks, setCustomDocks] = useState<DockingHubConfig[]>(() =>
    getDockPresetHubs('CORNERS')
  );
  const [moveDockIndex, setMoveDockIndex] = useState<number | null>(null);
  const [dockAssignments, setDockAssignments] = useState<number[]>([0, 1, 2, 3]);

  // Field Designer + Undo/Redo + Area Selection + Dock Move + Presets + Flight Rules
  const [toolMode, setToolMode] = useState<ToolMode>('PAINT');
  const [activeBrush, setActiveBrush] = useState<DesignerBrush>('OBS_NFZ');
  const [brushShape, setBrushShape] = useState<BrushShape>('1x1');
  const [selectedCells, setSelectedCells] = useState<Coordinates[]>([]);
  const [undoStack, setUndoStack] = useState<FieldGrid[]>([]);
  const [redoStack, setRedoStack] = useState<FieldGrid[]>([]);
  const [showElevationOverlay, setShowElevationOverlay] = useState<boolean>(true);
  const [obstacleFlightRule, setObstacleFlightRule] = useState<ObstacleFlightRule>('STRICT');
  const [savedPresets, setSavedPresets] = useState<SavedFieldPreset[]>(() => listSavedPresets());
  const [hasAutosave, setHasAutosave] = useState<boolean>(() => loadAutosaveField() !== null);
  const [gpsOptions, setGpsOptions] = useState<GpsExportOptions>(DEFAULT_GPS_EXPORT_OPTIONS);

  // Mocked Aerial Scout Mapping & Chemical Mission Mode
  const [scoutEnabled, setScoutEnabled] = useState<boolean>(false);
  const [scoutProfile, setScoutProfile] = useState<ScoutProfile>('NITROGEN_GRADIENT');
  const [chemicalMode, setChemicalMode] = useState<ChemicalMode>('FERTILIZER');
  const [exclusionPolicy, setExclusionPolicy] = useState<ExclusionPolicy>('STRICT_OBSTACLE');
  const [scoutScanVersion, setScoutScanVersion] = useState<number>(0);
  const [sameDroneMode, setSameDroneMode] = useState<boolean>(true);
  const [collaborativeScout, setCollaborativeScout] = useState<boolean>(false);
  const [sensorConfig, setSensorConfig] = useState<TopDownSensorConfig>(
    DEFAULT_TOP_DOWN_SENSOR_CONFIG
  );
  const [growthStage, setGrowthStage] = useState<GrowthStage>('DAY_60_MID_CANOPY');
  const [driftBufferEnabled, setDriftBufferEnabled] = useState<boolean>(false);
  const [abortOnStorm, setAbortOnStorm] = useState<boolean>(false);
  const [showTransect, setShowTransect] = useState<boolean>(false);
  const [transectRowY, setTransectRowY] = useState<number>(15);
  const [isSurveying, setIsSurveying] = useState<boolean>(false);
  const [surveyFrameIdx, setSurveyFrameIdx] = useState<number>(0);
  const [scoutSurveyResult, setScoutSurveyResult] = useState<AutonomousScoutResult | null>(null);
  const surveyTimerRef = useRef<number | null>(null);
  // Hardware Drone I/O Bridge state
  const [droneEndpointUrl, setDroneEndpointUrl] = useState<string>('http://localhost:8000/api/drone');
  const [droneIoLogs, setDroneIoLogs] = useState<DroneIoLogEntry[]>([]);
  const [ingestedSamples, setIngestedSamples] = useState<DroneRawTelemetrySample[] | null>(null);
  const [customIngestedScoutMap, setCustomIngestedScoutMap] = useState<FieldScoutMap | null>(null);
  const [processedIoAlgo, setProcessedIoAlgo] = useState<PlannerAlgorithm | null>(null);

  const [algorithm, setAlgorithm] = useState<PlannerAlgorithm>('PROPOSED_FLOW_STC_V3');
  const [selectedRaceAlgos, setSelectedRaceAlgos] = useState<PlannerAlgorithm[]>([
    'GREEDY_BASELINE',
    'BOUSTROPHEDON_SWEEP',
    'DP_HELD_KARP',
    'PROPOSED_FLOW_STC_V3',
  ]);

  const [windConfig, setWindConfig] = useState<WindConfig>(DEFAULT_WIND_CONFIG);
  const [batteryCapacity, setBatteryCapacity] = useState<number>(
    DEFAULT_ENERGY_CONFIG.batteryCapacity
  );
  const [tankCapacity, setTankCapacity] = useState<number>(DEFAULT_ENERGY_CONFIG.tankCapacity);
  const [slopeClimbEnergy, setSlopeClimbEnergy] = useState<number>(
    DEFAULT_ENERGY_CONFIG.slopeClimbEnergy
  );
  const [payloadWeightFactor, setPayloadWeightFactor] = useState<number>(
    DEFAULT_ENERGY_CONFIG.payloadWeightFactor
  );
  const [dockPadCapacity, setDockPadCapacity] = useState<number>(
    DEFAULT_ENERGY_CONFIG.dockPadCapacity
  );
  const [batteryChargeMode, setBatteryChargeMode] = useState<BatteryChargeMode>(
    DEFAULT_ENERGY_CONFIG.batteryChargeMode ?? 'FAST_CHARGE'
  );
  const [dockServiceSequence, setDockServiceSequence] = useState<DockServiceSequence>(
    DEFAULT_ENERGY_CONFIG.dockServiceSequence ?? 'PARALLEL'
  );
  const [batteryChargeRate, setBatteryChargeRate] = useState<number>(
    DEFAULT_ENERGY_CONFIG.batteryChargeRatePerTick ?? 14
  );
  const [tankRefillRate, setTankRefillRate] = useState<number>(
    DEFAULT_ENERGY_CONFIG.tankRefillRatePerTick ?? 8
  );

  const [isPlaying, setIsPlaying] = useState<boolean>(false);
  const [speed, setSpeed] = useState<PlaybackSpeed>('5x');
  const [frameIndex, setFrameIndex] = useState<number>(0);
  const [faultInjected, setFaultInjected] = useState<boolean>(false);
  const [dynamicNfz, setDynamicNfz] = useState<{ tick: number; cells: Coordinates[] } | undefined>(
    undefined
  );
  const [scheduleNfzMode, setScheduleNfzMode] = useState<boolean>(false);
  const [nfzTargetTick, setNfzTargetTick] = useState<number>(50);
  const [uavCommands, setUavCommands] = useState<UavCommand[]>([]);

  const [selectedCompareAlgos, setSelectedCompareAlgos] = useState<PlannerAlgorithm[]>([
    ...ALL_ALGORITHMS,
  ]);
  const [comparisonRows, setComparisonRows] = useState<BenchmarkComparisonRow[] | null>(null);
  const [comparisonSource, setComparisonSource] = useState<'TS' | 'CPP14' | null>(null);
  const [isComparingCpp, setIsComparingCpp] = useState<boolean>(false);

  const [runHistory, setRunHistory] = useState<SimulationRunRecord[]>([]);
  const nextRunIdRef = useRef<number>(1);
  const loggedMissionKeyRef = useRef<string>('');

  const buildTopologyGrid = useCallback(
    (
      topo: Exclude<TopologyType, 'CUSTOM_FIELD'>,
      s: number,
      docks?: readonly DockingHubConfig[]
    ): FieldGrid => {
      switch (topo) {
        case 'OPEN_ACREAGE':
          return generateOpenAcreage({ seed: s, sparsePylonCount: sparsePylons, customDocks: docks });
        case 'STRUCTURED_ORCHARD':
          return generateStructuredOrchard({
            seed: s,
            rowSpacing,
            passageFrequency: passageFreq,
            barrierClusters: 2,
            customDocks: docks,
          });
        case 'PATCHY_HOTSPOTS':
          return generatePatchyHotspotsField({ seed: s, patchCount: 15, customDocks: docks });
        case 'TERRACED_MAZE':
          return generateTerracedMazeField({ seed: s, customDocks: docks });
        case 'SLOPED_VRA_TERRAIN':
          return generateSlopedVraField({ seed: s, customDocks: docks });
      }
    },
    [sparsePylons, rowSpacing, passageFreq]
  );

  const [rawBaseGrid, setRawBaseGrid] = useState<FieldGrid>(() =>
    generateStructuredOrchard({ seed: 42, rowSpacing: 4, passageFrequency: 0.25, barrierClusters: 2 })
  );

  const customDocksRef = useRef<DockingHubConfig[]>(customDocks);
  customDocksRef.current = customDocks;
  const dockPresetRef = useRef<DockLayoutPreset>(dockPreset);
  dockPresetRef.current = dockPreset;
  const singleModeDockPrefRef = useRef<{ preset: Exclude<DockLayoutPreset, 'CUSTOM'>; singleDock: boolean }>({
    preset: 'SINGLE_DOCK',
    singleDock: true,
  });
  const fleetModeDockPrefRef = useRef<{ preset: Exclude<DockLayoutPreset, 'CUSTOM'>; singleDock: boolean }>({
    preset: 'CORNERS',
    singleDock: false,
  });

  useEffect(() => {
    if (topology === 'CUSTOM_FIELD') return;
    const docksToApply =
      dockPresetRef.current === 'CORNERS' || dockPresetRef.current === 'OPTIMIZED'
        ? customDocksRef.current.length === 1
          ? customDocksRef.current
          : undefined
        : customDocksRef.current;
    let nextGrid = buildTopologyGrid(topology, seed, docksToApply);
    if (dockPresetRef.current === 'OPTIMIZED') {
      const targetK = customDocksRef.current.length === 1 ? 1 : 4;
      const optHubs = optimizeDockLocationsKMedian(nextGrid, targetK);
      nextGrid = buildTopologyGrid(topology, seed, optHubs);
      setCustomDocks(
        optHubs.map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
      );
    }
    setRawBaseGrid(nextGrid);
    setSelectedCells([]);
    setFrameIndex(0);
    setIsPlaying(false);
    setDynamicNfz(undefined);
    setUavCommands([]);
    setComparisonRows(null);
  }, [topology, seed, buildTopologyGrid]);

  // Generate Mocked Aerial Scout Scan & Compile Prescription Field + Obstacle Flight Rule
  const { activeScoutMap, compileSummary, preRuleGrid, operationalGrid } = useMemo<{
    activeScoutMap: FieldScoutMap | null;
    compileSummary: ScoutCompileSummary | null;
    preRuleGrid: FieldGrid;
    operationalGrid: FieldGrid;
  }>(() => {
    if (!scoutEnabled) {
      return {
        activeScoutMap: null,
        compileSummary: null,
        preRuleGrid: rawBaseGrid,
        operationalGrid: rawBaseGrid.withFlightRule(obstacleFlightRule),
      };
    }
    const scoutMap =
      customIngestedScoutMap ??
      generateMockScoutMap(
        rawBaseGrid,
        seed + scoutScanVersion * 131,
        scoutProfile,
        sensorConfig,
        growthStage
      );
    const compiled = compileScoutMapToFieldGrid(
      rawBaseGrid,
      scoutMap,
      chemicalMode,
      exclusionPolicy,
      driftBufferEnabled
        ? {
            enabled: true,
            windDirection: windConfig.windDirection,
            windStrength: windConfig.windStrength,
          }
        : undefined
    );
    return {
      activeScoutMap: scoutMap,
      compileSummary: compiled,
      preRuleGrid: compiled.grid,
      operationalGrid: compiled.grid.withFlightRule(obstacleFlightRule),
    };
  }, [
    scoutEnabled,
    rawBaseGrid,
    seed,
    scoutScanVersion,
    scoutProfile,
    sensorConfig,
    growthStage,
    chemicalMode,
    exclusionPolicy,
    driftBufferEnabled,
    windConfig.windDirection,
    windConfig.windStrength,
    obstacleFlightRule,
    customIngestedScoutMap,
  ]);

  useEffect(() => {
    if (topology === 'CUSTOM_FIELD') {
      saveAutosaveField(rawBaseGrid);
      setHasAutosave(true);
    }
  }, [topology, rawBaseGrid]);

  // User manual obstacle edits when scoutEnabled is ON still apply cleanly onto rawBaseGrid
  const effectiveFleetSize: FleetSize = topTab === 'SINGLE' ? 1 : fleetSize;
  const activeSimMode: SimulationMode = topTab === 'SINGLE' ? singleSubMode : 'FLEET';

  const energyConfig: EnergyConfig = useMemo(
    () => ({
      ...DEFAULT_ENERGY_CONFIG,
      batteryCapacity,
      tankCapacity,
      slopeClimbEnergy,
      payloadWeightFactor,
      dockPadCapacity,
      batteryChargeMode,
      dockServiceSequence,
      batteryChargeRatePerTick: batteryChargeRate,
      tankRefillRatePerTick: tankRefillRate,
      cellSizeMeters: gpsOptions.cellSizeMeters,
    }),
    [
      batteryCapacity,
      tankCapacity,
      slopeClimbEnergy,
      payloadWeightFactor,
      dockPadCapacity,
      batteryChargeMode,
      dockServiceSequence,
      batteryChargeRate,
      tankRefillRate,
      gpsOptions.cellSizeMeters,
    ]
  );

  const connectivity: ConnectivityValidationResult = useMemo(
    () => validateFieldConnectivity(operationalGrid),
    [operationalGrid]
  );

  const effectiveWindConfig: WindConfig = useMemo(
    () => ({ ...windConfig, abortOnStorm }),
    [windConfig, abortOnStorm]
  );

  const recommendation = useMemo(
    () =>
      analyzeFieldAndRecommendPlanner(
        operationalGrid,
        energyConfig,
        effectiveWindConfig,
        effectiveFleetSize,
        dockAssignments
      ),
    [operationalGrid, energyConfig, effectiveWindConfig, effectiveFleetSize, dockAssignments]
  );

  useEffect(() => {
    setComparisonRows(null);
  }, [operationalGrid, energyConfig, effectiveWindConfig, effectiveFleetSize, dockAssignments]);

  const fleetMission: MissionResult = useMemo(() => {
    return runCoverageMission(operationalGrid, {
      algorithm,
      fleetSize: effectiveFleetSize,
      dockAssignments,
      energyConfig,
      windConfig: effectiveWindConfig,
      recordFrames: true,
      faultAtTick: faultInjected && effectiveFleetSize > 1 ? 60 : undefined,
      faultUavId: 1,
      dynamicNfz,
      uavCommands,
    });
  }, [
    operationalGrid,
    algorithm,
    effectiveFleetSize,
    dockAssignments,
    energyConfig,
    effectiveWindConfig,
    faultInjected,
    dynamicNfz,
    uavCommands,
  ]);

  const raceMissions: Record<PlannerAlgorithm, MissionResult | undefined> = useMemo(() => {
    const map: Record<PlannerAlgorithm, MissionResult | undefined> = {
      GREEDY_BASELINE: undefined,
      BOUSTROPHEDON_SWEEP: undefined,
      ASTAR_BACKTRACK: undefined,
      DP_HELD_KARP: undefined,
      PROPOSED_FLOW_STC_V3: undefined,
      SA_2OPT_VRA: undefined,
    };
    if (topTab !== 'SINGLE' || singleSubMode !== 'RACE') return map;
    for (const algo of selectedRaceAlgos) {
      map[algo] = runCoverageMission(operationalGrid, {
        algorithm: algo,
        fleetSize: 1,
        dockAssignments,
        energyConfig,
        windConfig,
        recordFrames: true,
      });
    }
    return map;
  }, [topTab, singleSubMode, selectedRaceAlgos, operationalGrid, dockAssignments, energyConfig, windConfig]);

  const maxFrameIndex = useMemo(() => {
    if (activeSimMode === 'FLEET') {
      return Math.max(0, fleetMission.frames.length - 1);
    }
    let m = 0;
    for (const algo of selectedRaceAlgos) {
      const res = raceMissions[algo];
      if (res) m = Math.max(m, res.frames.length - 1);
    }
    return m;
  }, [activeSimMode, fleetMission, raceMissions, selectedRaceAlgos]);

  useEffect(() => {
    setFrameIndex((prev) => Math.min(prev, maxFrameIndex));
  }, [maxFrameIndex]);

  useEffect(() => {
    if (maxFrameIndex === 0 || frameIndex < maxFrameIndex) return;
    const weatherTag = windConfig.weatherPreset ?? (windConfig.windStrength > 0 ? 'BREEZE' : 'CLEAR');
    const windLabel =
      windConfig.windStrength > 0
        ? `${weatherTag} ${['N', 'E', 'S', 'W'][windConfig.windDirection]} ${Math.round(windConfig.windStrength * 100)}%`
        : weatherTag;
    const dockSig = customDocks
      .map((h) => `${h.centerCoordinates.x},${h.centerCoordinates.y}`)
      .join(';');
    const dockAssignSig = dockAssignments.slice(0, effectiveFleetSize).join(',');
    const physicsSig = `${batteryCapacity}|${tankCapacity}|${slopeClimbEnergy}|${payloadWeightFactor}|${obstacleFlightRule}|${windConfig.shiftAtTick ?? 0}|${windConfig.batteryDrainMult ?? 1}|${windConfig.driftMult ?? 1}`;

    if (activeSimMode === 'FLEET') {
      const nfzSig = dynamicNfz ? `${dynamicNfz.tick}:${dynamicNfz.cells.length}` : '0';
      const cmdSig = uavCommands.map((c) => `${c.tick}:${c.uavId}:${c.type}`).join(',');
      const scoutSig = scoutEnabled ? `${scoutProfile}:${chemicalMode}:${exclusionPolicy}` : 'OFF';
      const key = `FLEET|${effectiveFleetSize}|${dockPreset}|${dockSig}|${dockAssignSig}|${topology}|${seed}|${algorithm}|${windLabel}|${physicsSig}|${faultInjected}|${nfzSig}|${cmdSig}|${scoutSig}`;
      if (loggedMissionKeyRef.current === key) return;
      loggedMissionKeyRef.current = key;
      const rec: SimulationRunRecord = {
        id: nextRunIdRef.current++,
        mode: 'FLEET',
        fleetSize: effectiveFleetSize,
        dockPreset,
        topology: scoutEnabled ? `${topology}(${chemicalMode})` : topology,
        seed,
        windLabel,
        faultInjected: faultInjected && effectiveFleetSize > 1,
        metrics: fleetMission.metrics,
      };
      setRunHistory((prev) => [rec, ...prev].slice(0, 40));
    } else {
      const key = `RACE|${selectedRaceAlgos.join(',')}|${dockPreset}|${dockSig}|${dockAssignSig}|${topology}|${seed}|${windLabel}|${physicsSig}`;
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
    activeSimMode,
    effectiveFleetSize,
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
    scoutEnabled,
    chemicalMode,
  ]);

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
    const g = operationalGrid.clone();
    const clampedIdx = Math.min(frameIndex, Math.max(0, fleetMission.frames.length - 1));
    const frame = fleetMission.frames[clampedIdx];

    for (let f = 0; f <= clampedIdx; f++) {
      const fr = fleetMission.frames[f];
      if (!fr) continue;
      for (const cellIdx of fr.newlyTreatedIndices) {
        g.setCellByIndex(cellIdx, CellType.TREATED_CROP);
      }
    }

    if (dynamicNfz && clampedIdx >= dynamicNfz.tick) {
      for (const pt of dynamicNfz.cells) {
        if (!g.isDockZone(pt.x, pt.y) && g.isInBounds(pt.x, pt.y)) {
          g.setCell(pt.x, pt.y, CellType.OBSTACLE, ObstacleKind.NO_FLY_ZONE);
        }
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
  }, [operationalGrid, fleetMission, frameIndex, dynamicNfz]);

  const applyBrushCells = useCallback(
    (grid: FieldGrid, cells: Coordinates[], brush: DesignerBrush) => {
      for (const pt of cells) {
        const { x, y } = pt;
        if (!grid.isInBounds(x, y) || grid.isDockZone(x, y)) continue;
        const idx = grid.getIndex(x, y);

        switch (brush) {
          case 'CROP_LOW':
            grid.setCell(x, y, CellType.UNCOV_CROP);
            grid.setPriorityByIndex(idx, 1);
            grid.setDosageByIndex(idx, 0.5);
            grid.setPreTreatedMaskByIndex(idx, false);
            grid.setCanopyHeightByIndex(idx, 0);
            break;
          case 'CROP':
            grid.setCell(x, y, CellType.UNCOV_CROP);
            grid.setPriorityByIndex(idx, 1);
            grid.setDosageByIndex(idx, 1.0);
            grid.setPreTreatedMaskByIndex(idx, false);
            grid.setCanopyHeightByIndex(idx, 0);
            break;
          case 'MID_TREE':
            grid.setCell(x, y, CellType.UNCOV_CROP);
            grid.setPriorityByIndex(idx, 2);
            grid.setDosageByIndex(idx, 2.0);
            grid.setPreTreatedMaskByIndex(idx, false);
            grid.setCanopyHeightByIndex(idx, 2);
            break;
          case 'DENSE_VRA':
            grid.setCell(x, y, CellType.UNCOV_CROP);
            grid.setPriorityByIndex(idx, 2);
            grid.setDosageByIndex(idx, 2.0);
            grid.setPreTreatedMaskByIndex(idx, false);
            break;
          case 'HOTSPOT':
            grid.setCell(x, y, CellType.UNCOV_CROP);
            grid.setPriorityByIndex(idx, 3);
            grid.setDosageByIndex(idx, 3.0);
            grid.setPreTreatedMaskByIndex(idx, false);
            break;
          case 'PRE_TREATED':
            if (exclusionPolicy === 'STRICT_OBSTACLE') {
              grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.PROTECTED_PLANT);
            } else {
              grid.setCell(x, y, CellType.PRE_TREATED);
            }
            break;
          case 'FALLOW':
            grid.setCell(x, y, CellType.FALLOW);
            break;
          case 'OBS_NFZ':
            grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.NO_FLY_ZONE);
            break;
          case 'OBS_TREE':
            grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.TREE_CANOPY);
            break;
          case 'OBS_PYLON':
            grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
            break;
          case 'OBS_ROCK':
            grid.setCell(x, y, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
            break;
          case 'CLEAR_ALL':
            grid.setCell(x, y, CellType.UNCOV_CROP);
            grid.setPriorityByIndex(idx, 1);
            grid.setDosageByIndex(idx, 1.0);
            grid.setPreTreatedMaskByIndex(idx, false);
            grid.setCanopyHeightByIndex(idx, 0);
            break;
          case 'ELEV_UP':
            grid.setElevation(x, y, grid.getElevation(x, y) + 1);
            break;
          case 'ELEV_DOWN':
            grid.setElevation(x, y, grid.getElevation(x, y) - 1);
            break;
        }
      }
    },
    [exclusionPolicy]
  );

  const timelineEvents = useMemo<TimelineEventMarker[]>(() => {
    if (activeSimMode !== 'FLEET') return [];
    const list: TimelineEventMarker[] = [];

    if (windConfig.shiftAtTick && windConfig.shiftAtTick > 0 && windConfig.shiftAtTick <= maxFrameIndex) {
      list.push({
        id: `wind-${windConfig.shiftAtTick}`,
        tick: windConfig.shiftAtTick,
        kind: 'WIND',
        label: `Wind Shift @${windConfig.shiftAtTick}t`,
      });
    }

    if (faultInjected && effectiveFleetSize > 1 && maxFrameIndex >= 60) {
      list.push({
        id: 'fault-60',
        tick: 60,
        kind: 'FAULT',
        label: 'UAV-B Fault @60t',
      });
    }

    if (dynamicNfz && dynamicNfz.cells.length > 0) {
      const clampedTick = Math.max(1, Math.min(maxFrameIndex, dynamicNfz.tick));
      list.push({
        id: `nfz-${dynamicNfz.tick}`,
        tick: clampedTick,
        kind: 'NFZ',
        label: `NFZ (${dynamicNfz.cells.length}c) @${dynamicNfz.tick}t`,
      });
    }

    for (let i = 0; i < uavCommands.length; i++) {
      const cmd = uavCommands[i];
      if (cmd.tick <= maxFrameIndex) {
        list.push({
          id: `cmd-${i}-${cmd.tick}`,
          tick: cmd.tick,
          kind: 'CMD',
          label: `${cmd.type} U${cmd.uavId + 1} @${cmd.tick}t`,
        });
      }
    }

    const frames = fleetMission.frames;
    for (let f = 1; f < frames.length; f++) {
      const prev = frames[f - 1];
      const curr = frames[f];
      for (let u = 0; u < curr.uavs.length; u++) {
        if (curr.uavs[u].status === 'RECHARGING' && prev.uavs[u]?.status !== 'RECHARGING') {
          list.push({
            id: `refill-${f}-${u}`,
            tick: f,
            kind: 'REFILL',
            label: `${curr.uavs[u].name} Refill @${f}t`,
          });
        }
      }
    }

    return list.sort((a, b) => a.tick - b.tick);
  }, [activeSimMode, windConfig, faultInjected, effectiveFleetSize, dynamicNfz, uavCommands, fleetMission.frames, maxFrameIndex]);

  const handleApplyEditCells = useCallback(
    (cells: Coordinates[], brush: DesignerBrush) => {
      if (cells.length === 0) return;

      if (scheduleNfzMode && activeSimMode === 'FLEET') {
        const targetTick = Math.max(1, nfzTargetTick);
        setDynamicNfz((prev) => {
          const map = new Map<number, Coordinates>();
          if (prev && prev.tick === targetTick) {
            for (const c of prev.cells) map.set(c.y * operationalGrid.width + c.x, c);
          }
          for (const c of cells) {
            if (operationalGrid.isInBounds(c.x, c.y) && !operationalGrid.isDockZone(c.x, c.y)) {
              map.set(c.y * operationalGrid.width + c.x, c);
            }
          }
          return { tick: targetTick, cells: Array.from(map.values()) };
        });
        setIsPlaying(false);
        setFrameIndex((prev) => (prev < targetTick ? targetTick : prev));
        return;
      }

      // Snapshot current pre-rule grid into Undo stack (preserving scouted cells without baking OVERFLY_LOW)
      const baseSnapshot = preRuleGrid.clone();
      setUndoStack((prev) => [...prev.slice(-29), baseSnapshot]);
      setRedoStack([]);

      const next = baseSnapshot.clone();
      applyBrushCells(next, cells, brush);
      setRawBaseGrid(next);
      if (scoutEnabled) setScoutEnabled(false);
      setTopology('CUSTOM_FIELD');
      setDynamicNfz(undefined);
      setFrameIndex(0);
      setIsPlaying(false);
      setComparisonRows(null);
    },
    [scheduleNfzMode, activeSimMode, nfzTargetTick, operationalGrid, preRuleGrid, applyBrushCells, scoutEnabled]
  );

  const handleUndo = useCallback(() => {
    setUndoStack((prev) => {
      if (prev.length === 0) return prev;
      const last = prev[prev.length - 1];
      setRedoStack((r) => [...r.slice(-29), preRuleGrid.clone()]);
      setRawBaseGrid(last);
      setCustomDocks(
        last.getDockHubs().map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
      );
      setScoutEnabled(false);
      setTopology('CUSTOM_FIELD');
      setFrameIndex(0);
      setIsPlaying(false);
      setComparisonRows(null);
      return prev.slice(0, -1);
    });
  }, [preRuleGrid]);

  const handleRedo = useCallback(() => {
    setRedoStack((prev) => {
      if (prev.length === 0) return prev;
      const nextGrid = prev[prev.length - 1];
      setUndoStack((u) => [...u.slice(-29), preRuleGrid.clone()]);
      setRawBaseGrid(nextGrid);
      setCustomDocks(
        nextGrid.getDockHubs().map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
      );
      setScoutEnabled(false);
      setTopology('CUSTOM_FIELD');
      setFrameIndex(0);
      setIsPlaying(false);
      setComparisonRows(null);
      return prev.slice(0, -1);
    });
  }, [preRuleGrid]);

  const handleAutoRepairConnectivity = useCallback(() => {
    const baseSnapshot = preRuleGrid.clone();
    setUndoStack((prev) => [...prev.slice(-29), baseSnapshot]);
    setRedoStack([]);
    const repaired = baseSnapshot.clone();
    // Clear 1-cell ring around docks and convert unreachable protected/obstacle pockets if needed
    for (const h of repaired.getDockHubs()) {
      for (let dy = -2; dy <= 2; dy++) {
        for (let dx = -2; dx <= 2; dx++) {
          const cx = h.centerCoordinates.x + dx;
          const cy = h.centerCoordinates.y + dy;
          if (
            repaired.isInBounds(cx, cy) &&
            !repaired.isDockZone(cx, cy) &&
            repaired.getCell(cx, cy) === CellType.OBSTACLE
          ) {
            repaired.setCell(cx, cy, CellType.UNCOV_CROP);
          }
        }
      }
    }
    if (!validateFieldConnectivity(repaired).isValid) {
      const midX = Math.floor(repaired.width / 2);
      const midY = Math.floor(repaired.height / 2);
      for (let i = 0; i < repaired.width; i++) {
        if (repaired.getCell(i, midY) === CellType.OBSTACLE) repaired.setCell(i, midY, CellType.FALLOW);
        if (repaired.getCell(midX, i) === CellType.OBSTACLE) repaired.setCell(midX, i, CellType.FALLOW);
      }
    }
    setRawBaseGrid(repaired);
    setScoutEnabled(false);
    setTopology('CUSTOM_FIELD');
    setFrameIndex(0);
    setIsPlaying(false);
  }, [preRuleGrid]);

  const handleRelocateDock = useCallback(
    (dockIndex: number, cx: number, cy: number): boolean => {
      const baseSnapshot = preRuleGrid.clone();
      if (!baseSnapshot.isDockPositionValid(dockIndex, cx, cy)) return false;

      const next = baseSnapshot.clone();
      if (!next.relocateDock(dockIndex, cx, cy)) return false;

      setUndoStack((prev) => [...prev.slice(-29), baseSnapshot]);
      setRedoStack([]);
      setRawBaseGrid(next);
      setCustomDocks(
        next.getDockHubs().map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
      );
      setDockPreset('CUSTOM');
      setMoveDockIndex(null);
      if (scoutEnabled) setScoutEnabled(false);
      setFrameIndex(0);
      setIsPlaying(false);
      setComparisonRows(null);
      return true;
    },
    [preRuleGrid, scoutEnabled]
  );

  const applyDockPreset = (
    preset: Exclude<DockLayoutPreset, 'CUSTOM'>,
    saveToTab?: 'SINGLE' | 'FLEET',
    forceOptSingleDock?: boolean
  ) => {
    setMoveDockIndex(null);
    const useSingleOpt =
      preset === 'OPTIMIZED' ? (forceOptSingleDock ?? customDocks.length === 1) : preset === 'SINGLE_DOCK';
    const targetOptK = useSingleOpt ? 1 : 4;
    const nextHubs =
      preset === 'OPTIMIZED'
        ? optimizeDockLocationsKMedian(preRuleGrid, targetOptK)
        : getDockPresetHubs(preset);

    const baseSnapshot = preRuleGrid.clone();
    setUndoStack((prev) => [...prev.slice(-29), baseSnapshot]);
    setRedoStack([]);
    const next =
      topology === 'CUSTOM_FIELD'
        ? (() => {
            const c = rawBaseGrid.clone();
            c.setDockHubs(nextHubs);
            return c;
          })()
        : buildTopologyGrid(topology, seed, nextHubs);
    setRawBaseGrid(next);
    setCustomDocks(nextHubs.map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } })));
    if (nextHubs.length === 1) {
      setDockAssignments([0, 0, 0, 0]);
    } else if (customDocks.length === 1) {
      setDockAssignments([0, 1, 2, 3]);
    }
    setDockPreset(preset);
    const pref = { preset, singleDock: nextHubs.length === 1 };
    if (saveToTab === 'SINGLE' || (!saveToTab && topTab === 'SINGLE')) {
      singleModeDockPrefRef.current = pref;
    } else if (saveToTab === 'FLEET' || (!saveToTab && topTab === 'FLEET')) {
      fleetModeDockPrefRef.current = pref;
    }
    setFrameIndex(0);
    setIsPlaying(false);
    setComparisonRows(null);
  };

  const handleSelectDockPreset = (preset: Exclude<DockLayoutPreset, 'CUSTOM'>) => {
    applyDockPreset(preset);
  };

  const handleSwitchUavModeTab = (nextTab: 'SINGLE' | 'FLEET') => {
    if (topTab === 'SINGLE' || topTab === 'FLEET') {
      const fallbackPreset: Exclude<DockLayoutPreset, 'CUSTOM'> =
        dockPreset === 'CUSTOM' ? (customDocks.length === 1 ? 'SINGLE_DOCK' : 'CORNERS') : dockPreset;
      const pref = { preset: fallbackPreset, singleDock: customDocks.length === 1 };
      if (topTab === 'SINGLE') {
        singleModeDockPrefRef.current = pref;
      } else {
        fleetModeDockPrefRef.current = pref;
      }
    }
    setTopTab(nextTab);
    setMoveDockIndex(null);
    const savedPref =
      nextTab === 'SINGLE' ? singleModeDockPrefRef.current : fleetModeDockPrefRef.current;
    const expectedDockCount = savedPref.singleDock ? 1 : 4;
    if (savedPref.preset !== dockPreset || expectedDockCount !== customDocks.length) {
      applyDockPreset(savedPref.preset, nextTab, savedPref.singleDock);
    } else {
      setFrameIndex(0);
      setIsPlaying(false);
    }
  };

  const handleClearToOpenCrop = () => {
    const fresh = new FieldGrid();
    fresh.setDockHubs(customDocks);
    fresh.clear();
    setRawBaseGrid(fresh);
    setScoutEnabled(false);
    setTopology('CUSTOM_FIELD');
    setFrameIndex(0);
    setIsPlaying(false);
    setComparisonRows(null);
  };

  const downloadFile = (filename: string, content: string, mime = 'text/plain;charset=utf-8;') => {
    const blob = new Blob([content], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleExportFieldJson = () => {
    downloadFile(
      `farmer_field_${topology}_seed${seed}.json`,
      JSON.stringify(operationalGrid.toJSON(), null, 2),
      'application/json'
    );
  };

  const handleImportFieldJson = (jsonText: string) => {
    try {
      const parsed = JSON.parse(jsonText) as SerializedField;
      const loaded = FieldGrid.fromJSON(parsed);
      setRawBaseGrid(loaded);
      setScoutEnabled(false);
      setCustomDocks(
        loaded.getDockHubs().map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
      );
      setDockPreset('CUSTOM');
      setTopology('CUSTOM_FIELD');
      setFrameIndex(0);
      setIsPlaying(false);
      setComparisonRows(null);
    } catch {
      // Ignore malformed JSON files safely
    }
  };

  const handleIssueUavCommand = (uavId: number, type: UavCommandType) => {
    const cmdTick = Math.max(1, frameIndex + 1);
    setUavCommands((prev) => [...prev, { tick: cmdTick, uavId, type }]);
    setIsPlaying(true);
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
    setScheduleNfzMode(false);
    setUavCommands([]);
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
    const usesDefaultDocks =
      customDocks.length === 1 ||
      dockAssignments.slice(0, effectiveFleetSize).every((d, i) => d === i);
    if (
      useCpp &&
      topology !== 'CUSTOM_FIELD' &&
      !scoutEnabled &&
      obstacleFlightRule === 'STRICT' &&
      usesDefaultDocks
    ) {
      setIsComparingCpp(true);
      try {
        const docksParam =
          dockPreset === 'CORNERS' ||
          dockPreset === 'MID_EDGES' ||
          dockPreset === 'CENTRAL_CROSS' ||
          dockPreset === 'SINGLE_DOCK'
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
          fleet: String(effectiveFleetSize),
          docks: docksParam,
          slope: String(slopeClimbEnergy),
          payload: String(payloadWeightFactor),
          pylons: String(sparsePylons),
          rowSpacing: String(rowSpacing),
          passageFreq: String(passageFreq),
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
        // Fallback smoothly to TS engine
      }
      setIsComparingCpp(false);
    }

    const rows = compareAlgorithmsOnField(
      operationalGrid,
      energyConfig,
      windConfig,
      selectedCompareAlgos,
      effectiveFleetSize,
      dockAssignments
    );
    setComparisonRows(rows);
    setComparisonSource('TS');
  };

  const handleExportCsv = () => {
    if (!comparisonRows) return;
    const header =
      'algorithm,coverage_pct,total_energy,saved_pct,turns90,revisit_pct,hover_ticks,hotspot_latency,spray_eff_pct,makespan_ticks,compute_ms\n';
    const body = comparisonRows
      .map(
        (r) =>
          `${r.algorithm},${r.metrics.coveragePercent.toFixed(2)},${r.metrics.totalEnergy.toFixed(2)},${r.energySavingsVsBaselinePercent.toFixed(2)},${r.metrics.totalTurns90},${r.metrics.revisitPercent.toFixed(2)},${r.metrics.hoverWaitTicks},${r.metrics.avgHotspotLatency.toFixed(2)},${r.metrics.sprayEfficiencyPercent.toFixed(2)},${r.metrics.makespanTicks},${r.metrics.computeTimeMs.toFixed(2)}`
      )
      .join('\n');
    downloadFile(`uav_v5_benchmark_${topology}_seed${seed}.csv`, header + body, 'text/csv;charset=utf-8;');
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
    downloadFile('uav_v5_simulation_ledger.csv', header + body, 'text/csv;charset=utf-8;');
  };

  useEffect(() => {
    return () => {
      if (surveyTimerRef.current !== null) {
        window.clearInterval(surveyTimerRef.current);
      }
    };
  }, []);

  const appendIoLog = (entry: Omit<DroneIoLogEntry, 'timestampIso'>) => {
    setDroneIoLogs((prev) => [{ timestampIso: new Date().toISOString(), ...entry }, ...prev.slice(0, 19)]);
  };

  const tryHttpDispatch = async (stage: DroneIoLogEntry['stage'], payload: unknown, fallbackLabel: string) => {
    try {
      const resp = await fetch(droneEndpointUrl, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      if (resp.ok) {
        appendIoLog({ stage, status: 'OK', summary: `POST ${resp.status} to ${droneEndpointUrl}` });
        return;
      }
      appendIoLog({ stage, status: 'STAGED_OFFLINE', summary: `${fallbackLabel} (HTTP ${resp.status})` });
    } catch {
      appendIoLog({ stage, status: 'STAGED_OFFLINE', summary: `${fallbackLabel} (endpoint offline; staged locally)` });
    }
  };

  const handleExportScanCommand = (dispatchHttp: boolean) => {
    const scanCmd = exportAutonomousScanCommand(rawBaseGrid, 2, sensorConfig.surveyAltMeters, gpsOptions);
    if (dispatchHttp) {
      void tryHttpDispatch(
        'SCAN_CMD_OUT',
        { command: 'START_SURVEY_SCAN', ...scanCmd },
        `Survey ${scanCmd.waypointCount} WPs`
      );
    } else {
      downloadFile(`drone_scan_survey_${topology}.plan`, scanCmd.qgcPlanJson, 'application/json');
      appendIoLog({
        stage: 'SCAN_CMD_OUT',
        status: 'OK',
        summary: `Exported QGC scan mission (${scanCmd.waypointCount} survey WPs @ ${sensorConfig.surveyAltMeters}m)`,
      });
    }
  };

  const handleDownloadSampleTelemetry = () => {
    const sampleMap =
      activeScoutMap ??
      generateMockScoutMap(rawBaseGrid, seed + scoutScanVersion * 131, scoutProfile, sensorConfig, growthStage);
    const json = exportSampleDroneTelemetryJson(sampleMap, gpsOptions);
    downloadFile(`sample_drone_telemetry_${topology}.json`, json, 'application/json');
    appendIoLog({
      stage: 'TELEMETRY_IN',
      status: 'OK',
      summary: `Generated sample GPS/DTM/DSM/NDVI telemetry (1,600 pts)`,
    });
  };

  const handleImportTelemetryText = (text: string) => {
    try {
      const parsed = parseIncomingDroneTelemetry(text);
      setIngestedSamples(parsed);
      appendIoLog({
        stage: 'TELEMETRY_IN',
        status: 'OK',
        summary: `Ingested ${parsed.length} raw drone telemetry samples`,
      });
    } catch (err) {
      appendIoLog({
        stage: 'TELEMETRY_IN',
        status: 'ERROR',
        summary: err instanceof Error ? err.message : 'Invalid telemetry payload',
      });
    }
  };

  const handleProcessTelemetryToMap = () => {
    const samplesToProcess =
      ingestedSamples ??
      parseIncomingDroneTelemetry(
        exportSampleDroneTelemetryJson(
          activeScoutMap ??
            generateMockScoutMap(rawBaseGrid, seed + scoutScanVersion * 131, scoutProfile, sensorConfig, growthStage),
          gpsOptions
        )
      );
    if (!ingestedSamples) setIngestedSamples(samplesToProcess);
    const processed = processIncomingDroneTelemetry(rawBaseGrid, samplesToProcess, {
      chemicalMode,
      exclusionPolicy,
      obstacleFlightRule,
      sensorConfig,
      gpsOptions,
      energyConfig,
      windConfig: effectiveWindConfig,
      fleetSize: effectiveFleetSize,
      dockAssignments,
      driftBufferEnabled,
    });
    setCustomIngestedScoutMap(processed.scoutMap);
    setScoutEnabled(true);
    setAlgorithm(processed.recommendation.recommended);
    setProcessedIoAlgo(processed.recommendation.recommended);
    setFrameIndex(0);
    setIsPlaying(false);
    appendIoLog({
      stage: 'MAP_PROCESSED',
      status: 'OK',
      summary: `Mapped ${processed.ingestedSamplesCount} pts → ${processed.compileSummary.targetSprayCells} targets → Best: ${processed.recommendation.recommended}`,
    });
  };

  const handleSendSprayCommand = (dispatchHttp: boolean) => {
    const bundle = buildSprayDispatchBundle(operationalGrid, fleetMission, gpsOptions);
    if (dispatchHttp) {
      void tryHttpDispatch(
        'SPRAY_CMD_OUT',
        bundle,
        `Dispatched ${bundle.uavMissions.length} UAV mission(s) (${bundle.algorithm})`
      );
    } else {
      downloadFile(
        `spray_dispatch_bundle_${bundle.algorithm}.json`,
        JSON.stringify(bundle, null, 2),
        'application/json'
      );
      appendIoLog({
        stage: 'SPRAY_CMD_OUT',
        status: 'OK',
        summary: `Exported ${bundle.uavMissions.length}-UAV spray bundle (${bundle.algorithm}, ${bundle.totalEnergy} E)`,
      });
    }
  };

  const handleRunAutonomousScout = (animate: boolean) => {
    if (surveyTimerRef.current !== null) {
      window.clearInterval(surveyTimerRef.current);
      surveyTimerRef.current = null;
    }
    setIsPlaying(false);
    setFrameIndex(0);
    setScoutEnabled(true);

    const nextScoutMap = generateMockScoutMap(
      rawBaseGrid,
      seed + scoutScanVersion * 131,
      scoutProfile,
      sensorConfig,
      growthStage
    );
    const res = runAutonomousScoutSurvey(rawBaseGrid, nextScoutMap, {
      chemicalMode,
      exclusionPolicy,
      obstacleFlightRule,
      sameDroneMode,
      collaborativeScout,
      fleetSize: effectiveFleetSize,
      dockAssignments,
      energyConfig,
      windConfig: effectiveWindConfig,
      swathRadius: 2,
      driftBufferEnabled,
      recordFrames: true,
    });
    setScoutSurveyResult(res);
    setAlgorithm(res.recommendation.recommended);
    if (sameDroneMode && topTab === 'FLEET') {
      setTopTab('SINGLE');
    }

    if (!animate || res.frames.length <= 1) {
      setIsSurveying(false);
      setSurveyFrameIdx(res.frames.length - 1);
      return;
    }

    setIsSurveying(true);
    setSurveyFrameIdx(0);
    let cursor = 0;
    const stride = Math.max(1, Math.floor(res.frames.length / 90));
    surveyTimerRef.current = window.setInterval(() => {
      cursor += stride;
      if (cursor >= res.frames.length - 1) {
        if (surveyTimerRef.current !== null) {
          window.clearInterval(surveyTimerRef.current);
          surveyTimerRef.current = null;
        }
        setSurveyFrameIdx(res.frames.length - 1);
        setIsSurveying(false);
      } else {
        setSurveyFrameIdx(cursor);
      }
    }, 28);
  };

  const handleLoadDatasetToWorkbench = (dataset: FarmDatasetRecord, dockMode: DatasetDockMode) => {
    const dockOverride = dockMode === 'NATIVE' ? dataset.recommendedDockMode : dockMode;
    const compiled = buildFieldGridAndScoutFromDataset(
      dataset,
      dataset.recommendedChemicalMode,
      exclusionPolicy,
      dockOverride
    );
    setRawBaseGrid(compiled.baseGrid);
    const hubs = compiled.baseGrid.getDockHubs();
    setCustomDocks(hubs.map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } })));
    setDockPreset(hubs.length === 1 ? 'SINGLE_DOCK' : 'CORNERS');
    setDockAssignments(hubs.length === 1 ? [0, 0, 0, 0] : [0, 1, 2, 3]);
    setChemicalMode(dataset.recommendedChemicalMode);
    setGpsOptions((prev) => ({ ...prev, cellSizeMeters: dataset.cellSizeMeters }));
    setScoutEnabled(false);
    setScoutSurveyResult(null);
    setTopology('CUSTOM_FIELD');
    setFrameIndex(0);
    setIsPlaying(false);
    setComparisonRows(null);
    setTopTab('FLEET');
  };

  const scoutSurveyOverlay = useMemo(() => {
    if (!isSurveying || !scoutSurveyResult) return null;
    const mask = new Uint8Array(1600);
    const limit = Math.min(surveyFrameIdx, scoutSurveyResult.frames.length - 1);
    for (let f = 0; f <= limit; f++) {
      for (const idx of scoutSurveyResult.frames[f].newlySensedIndices) {
        mask[idx] = 1;
      }
    }
    const curFrame = scoutSurveyResult.frames[limit];
    return curFrame
      ? {
          position: curFrame.position,
          heading: curFrame.heading,
          uavPositions: curFrame.uavPositions,
          swathRadius: 2,
          discoveredMask: mask,
        }
      : null;
  }, [isSurveying, scoutSurveyResult, surveyFrameIdx]);

  const surveyProgressPct =
    scoutSurveyResult && scoutSurveyResult.frames.length > 0
      ? ((Math.min(surveyFrameIdx, scoutSurveyResult.frames.length - 1) + 1) /
          scoutSurveyResult.frames.length) *
        100
      : 0;

  const raceLeadAlgo = selectedRaceAlgos[0] ?? algorithm;
  const raceLeadMission = raceMissions[raceLeadAlgo];
  const summarySourceFrame =
    activeSimMode === 'FLEET'
      ? activeFrame
      : raceLeadMission?.frames[
          Math.min(
            frameIndex,
            Math.max(0, (raceLeadMission?.frames.length ?? 1) - 1)
          )
        ];

  const protectedCount = compileSummary
    ? compileSummary.protectedObstacles + compileSummary.preTreatedTransit
    : operationalGrid.getStatistics().protectedPlantObstacles +
      operationalGrid.getStatistics().preTreatedCells;
  const chemicalSavedPct = compileSummary ? compileSummary.chemicalSavedPercent : 0;

  return (
    <div className="min-h-screen bg-slate-950 text-slate-100 flex flex-col">
      {/* Header with 3 Top Navigation Pills */}
      <header className="border-b border-slate-800 bg-slate-900/80 backdrop-blur-md sticky top-0 z-50">
        <div className="max-w-7xl mx-auto px-4 py-2.5 sm:px-6 flex flex-wrap items-center justify-between gap-3">
          <div className="flex items-center space-x-3">
            <div className="w-9 h-9 rounded-xl bg-gradient-to-br from-emerald-500 to-cyan-600 flex items-center justify-center shadow-lg shadow-emerald-500/20">
              <Tractor className="w-5 h-5 text-slate-950" />
            </div>
            <div>
              <h1 className="text-sm sm:text-base font-bold tracking-tight text-white font-mono">
                Energy Aware Multi-UAV Area Coverage and Route Optimization for Agriculture
              </h1>
              <p className="text-[11px] text-slate-400">
                Design Field &amp; Docks • Color-Coded Obstacles • Multi-UAV DAA Coverage
              </p>
            </div>
          </div>

          <div className="flex bg-slate-950 p-1 rounded-xl border border-slate-800 font-mono text-xs gap-1">
            <button
              type="button"
              onClick={() => handleSwitchUavModeTab('SINGLE')}
              className={`flex items-center space-x-1.5 px-3 py-1.5 rounded-lg transition-colors ${
                topTab === 'SINGLE'
                  ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <Plane className="w-3.5 h-3.5" />
              <span>Single UAV</span>
            </button>

            <button
              type="button"
              onClick={() => handleSwitchUavModeTab('FLEET')}
              className={`flex items-center space-x-1.5 px-3 py-1.5 rounded-lg transition-colors ${
                topTab === 'FLEET'
                  ? 'bg-cyan-500/20 text-cyan-300 border border-cyan-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <Users className="w-3.5 h-3.5" />
              <span>Multi-UAV Fleet</span>
            </button>

            <button
              type="button"
              onClick={() => {
                setTopTab('BENCHMARK');
                setIsPlaying(false);
              }}
              className={`flex items-center space-x-1.5 px-3 py-1.5 rounded-lg transition-colors ${
                topTab === 'BENCHMARK'
                  ? 'bg-violet-500/20 text-violet-300 border border-violet-500/40 font-semibold'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <FlaskConical className="w-3.5 h-3.5" />
              <span>DAA Benchmark</span>
            </button>
          </div>
        </div>
      </header>

      {topTab === 'BENCHMARK' ? (
        <BenchmarkLab
          baseGrid={operationalGrid}
          topology={topology}
          seed={seed}
          fleetSize={effectiveFleetSize}
          windConfig={windConfig}
          energyConfig={energyConfig}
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
          onLoadDatasetToWorkbench={handleLoadDatasetToWorkbench}
        />
      ) : (
        <main className="flex-1 max-w-7xl w-full mx-auto px-4 py-5 sm:px-6 grid grid-cols-1 lg:grid-cols-12 gap-5 items-start">
          <div className="lg:col-span-7 flex flex-col gap-3">
            {activeSimMode === 'FLEET' && (
              <>
                <AgronomyScoutPanel
                  scoutEnabled={scoutEnabled}
                  setScoutEnabled={(v) => {
                    setScoutEnabled(v);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  scoutProfile={scoutProfile}
                  setScoutProfile={(p) => {
                    setScoutProfile(p);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  chemicalMode={chemicalMode}
                  setChemicalMode={(m) => {
                    setChemicalMode(m);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  exclusionPolicy={exclusionPolicy}
                  setExclusionPolicy={(p) => {
                    setExclusionPolicy(p);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  sensorConfig={sensorConfig}
                  setSensorConfig={(c) => {
                    setSensorConfig(c);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  growthStage={growthStage}
                  setGrowthStage={(g) => {
                    setGrowthStage(g);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  driftBufferEnabled={driftBufferEnabled}
                  setDriftBufferEnabled={(v) => {
                    setDriftBufferEnabled(v);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  abortOnStorm={abortOnStorm}
                  setAbortOnStorm={(v) => {
                    setAbortOnStorm(v);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  showTransect={showTransect}
                  setShowTransect={setShowTransect}
                  compileSummary={compileSummary}
                  onRescanMock={() => {
                    setScoutScanVersion((v) => v + 1);
                    setScoutSurveyResult(null);
                  }}
                  sameDroneMode={sameDroneMode}
                  setSameDroneMode={setSameDroneMode}
                  collaborativeScout={collaborativeScout}
                  setCollaborativeScout={setCollaborativeScout}
                  isSurveying={isSurveying}
                  surveyProgressPct={surveyProgressPct}
                  scoutSurveyResult={scoutSurveyResult}
                  onRunAutonomousScout={handleRunAutonomousScout}
                  onApplyScoutWinnerAndRun={() => {
                    if (!scoutSurveyResult) return;
                    setAlgorithm(scoutSurveyResult.recommendation.recommended);
                    setFrameIndex(0);
                    setIsPlaying(true);
                  }}
                  droneEndpointUrl={droneEndpointUrl}
                  setDroneEndpointUrl={setDroneEndpointUrl}
                  droneIoLogs={droneIoLogs}
                  ingestedTelemetryCount={ingestedSamples ? ingestedSamples.length : null}
                  processedIoAlgo={processedIoAlgo}
                  missionEnergy={fleetMission.metrics.totalEnergy}
                  missionTimeSec={fleetMission.metrics.totalMissionTimeSec}
                  onExportScanCommand={handleExportScanCommand}
                  onDownloadSampleTelemetry={handleDownloadSampleTelemetry}
                  onImportTelemetryText={handleImportTelemetryText}
                  onProcessTelemetryToMap={handleProcessTelemetryToMap}
                  onSendSprayCommand={handleSendSprayCommand}
                />

                <FieldDesignerBar
                  toolMode={toolMode}
                  setToolMode={(m) => {
                    setToolMode(m);
                    if (m === 'PAINT') setMoveDockIndex(null);
                    if (m === 'SELECT') setScheduleNfzMode(false);
                  }}
                  activeBrush={activeBrush}
                  onSelectBrush={(b) => {
                    setActiveBrush(b);
                    setToolMode('PAINT');
                    setMoveDockIndex(null);
                    if (b !== 'OBS_NFZ') setScheduleNfzMode(false);
                  }}
                  brushShape={brushShape}
                  onSelectBrushShape={(s) => {
                    setBrushShape(s);
                    setToolMode('PAINT');
                    setMoveDockIndex(null);
                  }}
                  selectedAreaCount={selectedCells.length}
                  onApplyToSelectedArea={(brush) => handleApplyEditCells(selectedCells, brush)}
                  onClearSelectedArea={() => setSelectedCells([])}
                  moveDockIndex={moveDockIndex}
                  setMoveDockIndex={(idx) => {
                    setMoveDockIndex(idx);
                    if (idx !== null) {
                      setToolMode('SELECT');
                      setScheduleNfzMode(false);
                    }
                  }}
                  canUndo={undoStack.length > 0}
                  canRedo={redoStack.length > 0}
                  onUndo={handleUndo}
                  onRedo={handleRedo}
                  showElevationOverlay={showElevationOverlay}
                  setShowElevationOverlay={setShowElevationOverlay}
                  obstacleFlightRule={obstacleFlightRule}
                  setObstacleFlightRule={(r) => {
                    setObstacleFlightRule(r);
                    setFrameIndex(0);
                    setIsPlaying(false);
                  }}
                  savedPresets={savedPresets}
                  hasAutosave={hasAutosave}
                  onApplyStarterTemplate={(templateId) => {
                    const tpl = STARTER_TEMPLATES.find((t) => t.id === templateId);
                    if (!tpl) return;
                    const baseSnapshot = preRuleGrid.clone();
                    setUndoStack((prev) => [...prev.slice(-29), baseSnapshot]);
                    setRedoStack([]);
                    const built = tpl.build();
                    setRawBaseGrid(built);
                    setCustomDocks(
                      built.getDockHubs().map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
                    );
                    setDockPreset('CORNERS');
                    setScoutEnabled(false);
                    setTopology('CUSTOM_FIELD');
                    setSelectedCells([]);
                    setDynamicNfz(undefined);
                    setFrameIndex(0);
                    setIsPlaying(false);
                    setComparisonRows(null);
                  }}
                  onSaveNamedPreset={(name) => {
                    setSavedPresets(saveNamedPreset(name, preRuleGrid));
                  }}
                  onLoadSavedPreset={(preset) => {
                    try {
                      const loaded = FieldGrid.fromJSON(preset.payload);
                      const baseSnapshot = preRuleGrid.clone();
                      setUndoStack((prev) => [...prev.slice(-29), baseSnapshot]);
                      setRedoStack([]);
                      setRawBaseGrid(loaded);
                      setCustomDocks(
                        loaded.getDockHubs().map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
                      );
                      setDockPreset('CUSTOM');
                      setScoutEnabled(false);
                      setTopology('CUSTOM_FIELD');
                      setSelectedCells([]);
                      setDynamicNfz(undefined);
                      setFrameIndex(0);
                      setIsPlaying(false);
                      setComparisonRows(null);
                    } catch {
                      // Ignore malformed saved payload
                    }
                  }}
                  onDeleteSavedPreset={(id) => {
                    setSavedPresets(deleteSavedPreset(id));
                  }}
                  onRestoreAutosave={() => {
                    const loaded = loadAutosaveField();
                    if (!loaded) return;
                    const baseSnapshot = preRuleGrid.clone();
                    setUndoStack((prev) => [...prev.slice(-29), baseSnapshot]);
                    setRedoStack([]);
                    setRawBaseGrid(loaded);
                    setCustomDocks(
                      loaded.getDockHubs().map((h) => ({ ...h, centerCoordinates: { ...h.centerCoordinates } }))
                    );
                    setDockPreset('CUSTOM');
                    setScoutEnabled(false);
                    setTopology('CUSTOM_FIELD');
                    setSelectedCells([]);
                    setDynamicNfz(undefined);
                    setFrameIndex(0);
                    setIsPlaying(false);
                    setComparisonRows(null);
                  }}
                  onClearToOpenCrop={() => {
                    setSelectedCells([]);
                    handleClearToOpenCrop();
                  }}
                  onExportFieldJson={handleExportFieldJson}
                  onImportFieldJson={handleImportFieldJson}
                />

                {!connectivity.isValid && (
                  <div className="bg-red-950/50 border border-red-500/40 rounded-xl px-3 py-2 flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono text-red-200">
                    <span className="flex items-center gap-1.5">
                      <AlertTriangle className="w-3.5 h-3.5 text-red-400 shrink-0" />
                      <span>{connectivity.message}</span>
                    </span>
                    <div className="flex items-center gap-1.5">
                      {undoStack.length > 0 && (
                        <button
                          type="button"
                          onClick={handleUndo}
                          className="px-2 py-0.5 rounded bg-slate-900 text-slate-200 border border-slate-700"
                        >
                          Undo
                        </button>
                      )}
                      <button
                        type="button"
                        onClick={handleAutoRepairConnectivity}
                        className="flex items-center gap-1 px-2 py-0.5 rounded bg-emerald-500/20 text-emerald-300 border border-emerald-500/40 font-semibold"
                      >
                        <Wrench className="w-3 h-3" />
                        <span>Auto-Repair Path</span>
                      </button>
                    </div>
                  </div>
                )}
              </>
            )}

            {activeSimMode === 'FLEET' ? (
              <CanvasField
                grid={displayGrid}
                onApplyEditCells={handleApplyEditCells}
                selectedCells={selectedCells}
                onSelectArea={setSelectedCells}
                onUndo={handleUndo}
                onRedo={handleRedo}
                toolMode={toolMode}
                activeBrush={activeBrush}
                brushShape={brushShape}
                showElevationOverlay={showElevationOverlay}
                scoutMap={activeScoutMap}
                scoutSurveyOverlay={scoutSurveyOverlay}
                transectRowY={showTransect ? transectRowY : null}
                uavs={activeFrame?.uavs ?? []}
                trails={partialTrails}
                fullTrails={fleetMission.fullTrails}
                energyConfig={energyConfig}
                sectorOwner={fleetMission.sectorOwner}
                bottleneckIndices={fleetMission.bottleneckIndices}
                windConfig={summarySourceFrame?.activeWind ?? windConfig}
                moveDockIndex={moveDockIndex}
                onSelectDock={(idx) => {
                  setMoveDockIndex(idx);
                  if (idx !== null) {
                    setToolMode('SELECT');
                    setScheduleNfzMode(false);
                  }
                }}
                onRelocateDock={handleRelocateDock}
                activeFleetSize={effectiveFleetSize}
                dockAssignments={dockAssignments}
              />
            ) : (
              <RaceGrid
                baseGrid={operationalGrid}
                missions={raceMissions}
                selectedAlgos={selectedRaceAlgos}
                frameIndex={frameIndex}
                windConfig={windConfig}
              />
            )}

            {activeSimMode === 'FLEET' && showTransect && (
              <CanopyTransectProfile
                grid={displayGrid}
                scoutMap={activeScoutMap}
                sliceRowY={transectRowY}
                onChangeSliceRowY={setTransectRowY}
                sensorConfig={sensorConfig}
                onClose={() => setShowTransect(false)}
              />
            )}

            <PlaybackTimeline
              frameIndex={frameIndex}
              maxFrameIndex={maxFrameIndex}
              onSeek={(tick) => {
                setIsPlaying(false);
                setFrameIndex(Math.max(0, Math.min(maxFrameIndex, tick)));
              }}
              events={timelineEvents}
              canScheduleNfz={activeSimMode === 'FLEET'}
              scheduleNfzMode={scheduleNfzMode}
              onToggleScheduleNfzMode={() => {
                setScheduleNfzMode((prev) => {
                  const next = !prev;
                  if (next) {
                    const defaultTick =
                      frameIndex > 0 ? frameIndex : Math.max(1, Math.min(maxFrameIndex, 50));
                    setNfzTargetTick(defaultTick);
                    setToolMode('PAINT');
                    setActiveBrush('OBS_NFZ');
                    setMoveDockIndex(null);
                  }
                  return next;
                });
              }}
              nfzTargetTick={nfzTargetTick}
              onChangeNfzTargetTick={setNfzTargetTick}
              hasDynamicNfz={Boolean(dynamicNfz && dynamicNfz.cells.length > 0)}
              dynamicNfzCellCount={dynamicNfz?.cells.length ?? 0}
              dynamicNfzTick={dynamicNfz?.tick}
              onClearDynamicNfz={() => {
                setDynamicNfz(undefined);
                setScheduleNfzMode(false);
              }}
            />

            <ControlDeck
              isSingleTab={topTab === 'SINGLE'}
              simMode={activeSimMode}
              setSimMode={(m) => {
                setSingleSubMode(m);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              fleetSize={fleetSize}
              setFleetSize={(n) => {
                setFleetSize(n);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              topology={topology}
              setTopology={(t) => {
                setTopology(t);
              }}
              seed={seed}
              setSeed={setSeed}
              algorithm={algorithm}
              setAlgorithm={(a) => {
                setAlgorithm(a);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              recommendedAlgo={recommendation.recommended}
              selectedRaceAlgos={selectedRaceAlgos}
              onToggleRaceAlgo={handleToggleRaceAlgo}
              dockPreset={dockPreset}
              dockCount={customDocks.length}
              onSelectDockPreset={handleSelectDockPreset}
              dockAssignments={dockAssignments}
              onSetDockAssignments={(next) => {
                setDockAssignments(next);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              gpsOptions={gpsOptions}
              onChangeGpsOptions={setGpsOptions}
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
              slopeClimbEnergy={slopeClimbEnergy}
              setSlopeClimbEnergy={setSlopeClimbEnergy}
              payloadWeightFactor={payloadWeightFactor}
              setPayloadWeightFactor={setPayloadWeightFactor}
              dockPadCapacity={dockPadCapacity}
              setDockPadCapacity={(v) => {
                setDockPadCapacity(v);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              batteryChargeMode={batteryChargeMode}
              setBatteryChargeMode={(m) => {
                setBatteryChargeMode(m);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              dockServiceSequence={dockServiceSequence}
              setDockServiceSequence={(s) => {
                setDockServiceSequence(s);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              batteryChargeRate={batteryChargeRate}
              setBatteryChargeRate={(v) => {
                setBatteryChargeRate(v);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              tankRefillRate={tankRefillRate}
              setTankRefillRate={(v) => {
                setTankRefillRate(v);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
            />
          </div>

          <div className="lg:col-span-5 flex flex-col gap-4">
            <TelemetryHUD
              coveredCrop={summarySourceFrame?.coveredCropCells ?? 0}
              totalCrop={fleetMission.metrics.totalCropCells}
              cellSizeMeters={gpsOptions.cellSizeMeters}
              hotspotsCovered={summarySourceFrame?.hotspotsCovered ?? 0}
              hotspotsTotal={fleetMission.metrics.hotspotsTotal}
              sprayDispensedUnits={summarySourceFrame?.sprayDispensedUnits ?? 0}
              driftLossUnits={summarySourceFrame?.driftLossUnits ?? 0}
              protectedCount={protectedCount}
              chemicalSavedPct={chemicalSavedPct}
              currentTick={summarySourceFrame?.tick ?? 0}
              currentEnergy={summarySourceFrame?.totalEnergy ?? 0}
              currentTurns={summarySourceFrame?.totalTurns90 ?? 0}
              hoverWaitTicks={summarySourceFrame?.hoverWaitTicks ?? 0}
              energyBreakdown={
                summarySourceFrame?.energyBreakdown ?? {
                  move: 0,
                  wind: 0,
                  turn: 0,
                  slope: 0,
                  payload: 0,
                  spray: 0,
                  hover: 0,
                }
              }
              windConfig={windConfig}
              uavs={summarySourceFrame?.uavs ?? []}
              activeAlgorithm={activeSimMode === 'FLEET' ? algorithm : raceLeadAlgo}
              finalMetrics={
                activeSimMode === 'FLEET'
                  ? frameIndex >= maxFrameIndex
                    ? fleetMission.metrics
                    : null
                  : raceLeadMission && frameIndex >= Math.max(0, raceLeadMission.frames.length - 1)
                  ? raceLeadMission.metrics
                  : null
              }
              connectivity={connectivity}
              minCutSize={
                activeSimMode === 'FLEET'
                  ? fleetMission.bottleneckIndices.length
                  : raceLeadMission?.bottleneckIndices.length ?? fleetMission.bottleneckIndices.length
              }
              recommendation={recommendation}
              onApplyRecommended={(algo) => {
                setAlgorithm(algo);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              uavCommands={uavCommands}
              onIssueUavCommand={handleIssueUavCommand}
              onClearCommands={() => {
                setUavCommands([]);
                setFrameIndex(0);
                setIsPlaying(false);
              }}
              onExportQgcPlan={(uIdx) => {
                const json = exportUavToQGCPlanJson(operationalGrid, fleetMission, uIdx, gpsOptions);
                downloadFile(`uav_${uIdx + 1}_${algorithm}.plan`, json, 'application/json');
              }}
              onExportMavlink={(uIdx) => {
                const wpl = exportUavToMavlinkWaypoints(operationalGrid, fleetMission, uIdx, gpsOptions);
                downloadFile(`uav_${uIdx + 1}_${algorithm}.waypoints`, wpl);
              }}
            />
          </div>
        </main>
      )}
    </div>
  );
};

export default App;
