/**
 * Hardware-Ready Drone I/O Command Bridge:
 *   1. Output Scan Command (QGC .plan + MAVLink WPL 110 survey mission with camera/LiDAR trigger)
 *   2. Input Raw Drone Sensor Telemetry (JSON/CSV with GPS lat/lon or grid x,y + DTM/DSM/ToF/NDVI/Pest/Weed)
 *   3. Process Telemetry -> FieldScoutMap -> FieldGrid -> Best Algorithm Recommendation
 *   4. Output Spray Command Envelope (Per-UAV QGC .plan + MAVLink .waypoints + optional HTTP/MAVSDK POST)
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import {
  DEFAULT_GPS_EXPORT_OPTIONS,
  GpsExportOptions,
  PlannerRecommendation,
  analyzeFieldAndRecommendPlanner,
  exportUavToMavlinkWaypoints,
  exportUavToQGCPlanJson,
} from './advisorAndExport';
import {
  DEFAULT_TOP_DOWN_SENSOR_CONFIG,
  computeSensorFieldRmse,
  estimateTopDownCellHeight,
} from './canopyHeight';
import {
  CellType,
  ChemicalMode,
  Coordinates,
  ExclusionPolicy,
  FieldScoutMap,
  GRID_HEIGHT,
  GRID_WIDTH,
  ObstacleFlightRule,
  ScoutCellTelemetry,
  TOTAL_CELLS,
  TopDownSensorConfig,
} from './types';
import {
  DEFAULT_ENERGY_CONFIG,
  DEFAULT_WIND_CONFIG,
  EnergyConfig,
  FleetSize,
  MissionResult,
  WindConfig,
} from './plannerTypes';
import { compileScoutMapToFieldGrid, ScoutCompileSummary } from '../environments/scoutMock';

export interface DroneRawTelemetrySample {
  x?: number;
  y?: number;
  lat?: number;
  lon?: number;
  dtmMeters: number;
  dsmMeters?: number;
  tofRangeMeters?: number;
  surveyAltMeters?: number;
  ndvi?: number;
  nitrogenDeficit?: number;
  pestSeverity?: number;
  weedDensity?: number;
  alreadySprayed?: boolean;
  isCropPlant?: boolean;
}

export interface DroneIoLogEntry {
  timestampIso: string;
  stage: 'SCAN_CMD_OUT' | 'TELEMETRY_IN' | 'MAP_PROCESSED' | 'SPRAY_CMD_OUT';
  status: 'OK' | 'STAGED_OFFLINE' | 'ERROR';
  summary: string;
}

export interface ProcessedDroneTelemetryResult {
  scoutMap: FieldScoutMap;
  compileSummary: ScoutCompileSummary;
  operationalGrid: FieldGrid;
  recommendation: PlannerRecommendation;
  ingestedSamplesCount: number;
}

function gridCoordToLatLon(pt: Coordinates, opts: GpsExportOptions): { lat: number; lon: number } {
  const metersPerDegLat = 111320;
  const metersPerDegLon = 111320 * Math.cos((opts.originLat * Math.PI) / 180);
  const northMeters = (GRID_HEIGHT - 1 - pt.y) * opts.cellSizeMeters;
  const eastMeters = pt.x * opts.cellSizeMeters;
  return {
    lat: Number((opts.originLat + northMeters / metersPerDegLat).toFixed(7)),
    lon: Number((opts.originLon + eastMeters / metersPerDegLon).toFixed(7)),
  };
}

function latLonToGridCoord(lat: number, lon: number, opts: GpsExportOptions): Coordinates {
  const metersPerDegLat = 111320;
  const metersPerDegLon = 111320 * Math.cos((opts.originLat * Math.PI) / 180);
  const northMeters = (lat - opts.originLat) * metersPerDegLat;
  const eastMeters = (lon - opts.originLon) * metersPerDegLon;
  const x = Math.max(0, Math.min(GRID_WIDTH - 1, Math.round(eastMeters / opts.cellSizeMeters)));
  const y = Math.max(0, Math.min(GRID_HEIGHT - 1, Math.round(GRID_HEIGHT - 1 - northMeters / opts.cellSizeMeters)));
  return { x, y };
}

/**
 * Step 1 (OUT): Generates an autonomous high-altitude survey scan mission
 * (QGroundControl `.plan` JSON and MAVLink `QGC WPL 110` `.waypoints`) with
 * MAV_CMD_DO_SET_CAM_TRIGG_DIST (206) for top-down LiDAR / RGB capture.
 */
export function exportAutonomousScanCommand(
  grid: FieldGrid,
  swathRadius = 2,
  surveyAltMeters = 12.0,
  opts: GpsExportOptions = DEFAULT_GPS_EXPORT_OPTIONS
): { qgcPlanJson: string; mavlinkWaypoints: string; waypointCount: number } {
  const hubs = grid.getDockHubs();
  const home = hubs[0]?.centerCoordinates ?? { x: 1, y: 1 };
  const homeGps = gridCoordToLatLon(home, opts);

  const stride = Math.max(1, swathRadius) * 2 + 1;
  const laneYs: number[] = [];
  for (let y = swathRadius; y < GRID_HEIGHT; y += stride) laneYs.push(y);
  if ((laneYs[laneYs.length - 1] ?? 0) + swathRadius < GRID_HEIGHT - 1) {
    laneYs.push(Math.max(0, GRID_HEIGHT - 1 - swathRadius));
  }

  const scanPts: Coordinates[] = [];
  let ltr = true;
  for (const ly of laneYs) {
    if (ltr) {
      scanPts.push({ x: swathRadius, y: ly }, { x: GRID_WIDTH - 1 - swathRadius, y: ly });
    } else {
      scanPts.push({ x: GRID_WIDTH - 1 - swathRadius, y: ly }, { x: swathRadius, y: ly });
    }
    ltr = !ltr;
  }

  const items: Record<string, unknown>[] = [];
  const wplLines: string[] = [
    'QGC WPL 110',
    `0\t1\t0\t16\t0\t0\t0\t0\t${homeGps.lat}\t${homeGps.lon}\t${surveyAltMeters}\t1`,
    `1\t0\t3\t22\t0\t0\t0\t0\t${homeGps.lat}\t${homeGps.lon}\t${surveyAltMeters}\t1`,
    `2\t0\t3\t206\t${opts.cellSizeMeters}\t0\t0\t0\t0\t0\t0\t1`,
  ];

  let seq = 1;
  items.push({
    AMSLAltAboveTerrain: null,
    Altitude: surveyAltMeters,
    AltitudeMode: 1,
    autoContinue: true,
    command: 22, // MAV_CMD_NAV_TAKEOFF
    doJumpId: seq++,
    frame: 3,
    params: [0, 0, 0, null, homeGps.lat, homeGps.lon, surveyAltMeters],
    type: 'SimpleItem',
  });
  items.push({
    autoContinue: true,
    command: 206, // MAV_CMD_DO_SET_CAM_TRIGG_DIST
    doJumpId: seq++,
    frame: 2,
    params: [opts.cellSizeMeters, 0, 1, 0, 0, 0, 0],
    type: 'SimpleItem',
  });

  let wplSeq = 3;
  for (const pt of scanPts) {
    const gps = gridCoordToLatLon(pt, opts);
    items.push({
      AMSLAltAboveTerrain: null,
      Altitude: surveyAltMeters,
      AltitudeMode: 1,
      autoContinue: true,
      command: 16, // MAV_CMD_NAV_WAYPOINT
      doJumpId: seq++,
      frame: 3,
      params: [0, 0, 0, null, gps.lat, gps.lon, surveyAltMeters],
      type: 'SimpleItem',
    });
    wplLines.push(`${wplSeq++}\t0\t3\t16\t0\t0\t0\t0\t${gps.lat}\t${gps.lon}\t${surveyAltMeters}\t1`);
  }

  items.push({
    autoContinue: true,
    command: 206,
    doJumpId: seq++,
    frame: 2,
    params: [0, 0, 0, 0, 0, 0, 0],
    type: 'SimpleItem',
  });
  items.push({
    autoContinue: true,
    command: 20, // MAV_CMD_NAV_RETURN_TO_LAUNCH
    doJumpId: seq++,
    frame: 2,
    params: [0, 0, 0, 0, 0, 0, 0],
    type: 'SimpleItem',
  });
  wplLines.push(`${wplSeq++}\t0\t3\t206\t0\t0\t0\t0\t0\t0\t0\t1`);
  wplLines.push(`${wplSeq}\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1`);

  const qgcPlanJson = JSON.stringify(
    {
      fileType: 'Plan',
      geoFence: { circles: [], polygons: [], version: 2 },
      groundStation: 'QGroundControl',
      mission: {
        cruiseSpeed: Math.max(opts.cruiseSpeedMs, 7.5),
        firmwareType: 12,
        globalPlanAltitudeMode: 1,
        hoverSpeed: 3,
        items,
        plannedHomePosition: [homeGps.lat, homeGps.lon, surveyAltMeters],
        vehicleType: 2,
        version: 2,
      },
      rallyPoints: { points: [], version: 2 },
      version: 1,
    },
    null,
    2
  );

  return {
    qgcPlanJson,
    mavlinkWaypoints: wplLines.join('\n'),
    waypointCount: scanPts.length,
  };
}

/**
 * Exports sample raw drone sensor telemetry (JSON) from a scout map so external
 * companion-computer / hardware telemetry pipelines can be tested offline.
 */
export function exportSampleDroneTelemetryJson(
  scoutMap: FieldScoutMap,
  opts: GpsExportOptions = DEFAULT_GPS_EXPORT_OPTIONS
): string {
  const samples: DroneRawTelemetrySample[] = scoutMap.cells.map((c, idx) => {
    const x = idx % GRID_WIDTH;
    const y = Math.floor(idx / GRID_WIDTH);
    const gps = gridCoordToLatLon({ x, y }, opts);
    return {
      x,
      y,
      lat: gps.lat,
      lon: gps.lon,
      dtmMeters: c.dtmMeters,
      dsmMeters: c.dsmMeters,
      tofRangeMeters: c.tofRangeMeters,
      ndvi: c.ndvi,
      nitrogenDeficit: c.nitrogenDeficit,
      pestSeverity: c.pestSeverity,
      weedDensity: c.weedDensity,
      alreadySprayed: c.alreadySprayed,
      isCropPlant: c.isCropPlant,
    };
  });
  return JSON.stringify({ protocol: 'AGRI_UAV_TELEMETRY_V1', samples }, null, 2);
}

/**
 * Step 2 (IN): Parses incoming raw sensor telemetry from a drone (JSON array/envelope or CSV).
 */
export function parseIncomingDroneTelemetry(rawText: string): DroneRawTelemetrySample[] {
  const trimmed = rawText.trim();
  if (!trimmed) throw new Error('Empty telemetry payload');

  if (trimmed.startsWith('{') || trimmed.startsWith('[')) {
    const parsed = JSON.parse(trimmed) as unknown;
    const list = Array.isArray(parsed)
      ? parsed
      : (parsed as { samples?: unknown[] }).samples;
    if (!Array.isArray(list) || list.length === 0) {
      throw new Error('Telemetry JSON must contain a non-empty array or { samples: [...] }');
    }
    return list.map((item) => {
      const r = item as Record<string, unknown>;
      return {
        x: r.x !== undefined ? Number(r.x) : undefined,
        y: r.y !== undefined ? Number(r.y) : undefined,
        lat: r.lat !== undefined ? Number(r.lat) : undefined,
        lon: r.lon !== undefined ? Number(r.lon) : undefined,
        dtmMeters: Number(r.dtmMeters ?? r.dtm ?? 0),
        dsmMeters: r.dsmMeters !== undefined || r.dsm !== undefined ? Number(r.dsmMeters ?? r.dsm) : undefined,
        tofRangeMeters: r.tofRangeMeters !== undefined ? Number(r.tofRangeMeters) : undefined,
        surveyAltMeters: r.surveyAltMeters !== undefined ? Number(r.surveyAltMeters) : undefined,
        ndvi: r.ndvi !== undefined ? Number(r.ndvi) : 0.65,
        nitrogenDeficit: r.nitrogenDeficit !== undefined ? Number(r.nitrogenDeficit) : 1,
        pestSeverity: r.pestSeverity !== undefined ? Number(r.pestSeverity) : 0,
        weedDensity: r.weedDensity !== undefined ? Number(r.weedDensity) : 0,
        alreadySprayed: Boolean(r.alreadySprayed),
        isCropPlant: r.isCropPlant !== undefined ? Boolean(r.isCropPlant) : true,
      };
    });
  }

  // CSV: x,y,dtm,dsm,ndvi,nitrogenDeficit,pestSeverity,weedDensity (or lat,lon,...)
  const lines = trimmed
    .split(/\r?\n/)
    .map((l) => l.trim())
    .filter((l) => l.length > 0 && !l.startsWith('#'));
  if (lines.length < 2) throw new Error('Telemetry CSV must contain header and rows');
  const cols = lines[0].split(',').map((c) => c.trim().toLowerCase());
  const findCol = (names: string[]) => cols.findIndex((c) => names.some((n) => c === n || c.includes(n)));

  const ix = findCol(['x', 'col']);
  const iy = findCol(['y', 'row']);
  const ilat = findCol(['lat']);
  const ilon = findCol(['lon', 'lng']);
  const idtm = findCol(['dtm', 'elev']);
  const idsm = findCol(['dsm', 'surface']);
  const itof = findCol(['tof', 'range']);
  const indvi = findCol(['ndvi']);
  const init = findCol(['nitrogen', 'ndef']);
  const ipest = findCol(['pest', 'blight']);
  const iweed = findCol(['weed']);

  const samples: DroneRawTelemetrySample[] = [];
  for (let i = 1; i < lines.length; i++) {
    const p = lines[i].split(',').map((s) => s.trim());
    samples.push({
      x: ix >= 0 ? Number(p[ix]) : undefined,
      y: iy >= 0 ? Number(p[iy]) : undefined,
      lat: ilat >= 0 ? Number(p[ilat]) : undefined,
      lon: ilon >= 0 ? Number(p[ilon]) : undefined,
      dtmMeters: idtm >= 0 ? Number(p[idtm]) : 0,
      dsmMeters: idsm >= 0 ? Number(p[idsm]) : undefined,
      tofRangeMeters: itof >= 0 ? Number(p[itof]) : undefined,
      ndvi: indvi >= 0 ? Number(p[indvi]) : 0.65,
      nitrogenDeficit: init >= 0 ? Number(p[init]) : 1,
      pestSeverity: ipest >= 0 ? Number(p[ipest]) : 0,
      weedDensity: iweed >= 0 ? Number(p[iweed]) : 0,
      isCropPlant: true,
    });
  }
  return samples;
}

/**
 * Step 3 (PROCESS): Converts ingested drone telemetry into a 40x40 FieldScoutMap,
 * compiles the operational FieldGrid, and selects the optimal spray algorithm(s).
 */
export function processIncomingDroneTelemetry(
  baseGrid: FieldGrid,
  samples: readonly DroneRawTelemetrySample[],
  options: {
    chemicalMode: ChemicalMode;
    exclusionPolicy: ExclusionPolicy;
    obstacleFlightRule?: ObstacleFlightRule;
    sensorConfig?: TopDownSensorConfig;
    gpsOptions?: GpsExportOptions;
    energyConfig?: EnergyConfig;
    windConfig?: WindConfig;
    fleetSize?: FleetSize;
    dockAssignments?: number[];
    driftBufferEnabled?: boolean;
  }
): ProcessedDroneTelemetryResult {
  const gpsOpts = options.gpsOptions ?? DEFAULT_GPS_EXPORT_OPTIONS;
  const sensorCfg = options.sensorConfig ?? DEFAULT_TOP_DOWN_SENSOR_CONFIG;
  const energyCfg = options.energyConfig ?? DEFAULT_ENERGY_CONFIG;
  const windCfg = options.windConfig ?? DEFAULT_WIND_CONFIG;
  const fleetSize: FleetSize = options.fleetSize ?? 4;

  const cells: ScoutCellTelemetry[] = Array.from({ length: TOTAL_CELLS }, (_, idx) => {
    const dtm = baseGrid.getElevationByIndex(idx) * 1.5;
    const isCrop = baseGrid.getCellByIndex(idx) === CellType.UNCOV_CROP;
    const ht = estimateTopDownCellHeight(dtm, dtm + (isCrop ? 0.9 : 0), isCrop, {
      ...sensorCfg,
      sensorNoiseMeters: 0,
    });
    return {
      ndvi: isCrop ? 0.65 : 0.15,
      nitrogenDeficit: isCrop ? 1 : 0,
      pestSeverity: 0,
      weedDensity: 0,
      dtmMeters: ht.dtmMeters,
      dsmMeters: ht.dsmMeters,
      chmMeters: ht.chmMeters,
      tofRangeMeters: ht.tofRangeMeters,
      flightClearanceMeters: ht.flightClearanceMeters,
      heightClass: ht.heightClass,
      canopyHeight: ht.chmMeters,
      groundTruthChmMeters: ht.groundTruthChmMeters,
      estimationErrorMeters: ht.estimationErrorMeters,
      sensorMethod: sensorCfg.method,
      lidarDeltaNs: ht.lidarDeltaNs,
      sfmDisparityPx: ht.sfmDisparityPx,
      shadowLengthMeters: ht.shadowLengthMeters,
      alreadySprayed: false,
      isCropPlant: isCrop,
    };
  });

  let ingestedSamplesCount = 0;
  for (const s of samples) {
    let pt: Coordinates | null = null;
    if (s.x !== undefined && s.y !== undefined && Number.isFinite(s.x) && Number.isFinite(s.y)) {
      pt = {
        x: Math.max(0, Math.min(GRID_WIDTH - 1, Math.round(s.x))),
        y: Math.max(0, Math.min(GRID_HEIGHT - 1, Math.round(s.y))),
      };
    } else if (s.lat !== undefined && s.lon !== undefined && Number.isFinite(s.lat) && Number.isFinite(s.lon)) {
      pt = latLonToGridCoord(s.lat, s.lon, gpsOpts);
    }
    if (!pt) continue;

    const idx = pt.y * GRID_WIDTH + pt.x;
    const dtm = Math.max(0, s.dtmMeters);
    const surveyAlt = s.surveyAltMeters ?? sensorCfg.surveyAltMeters;
    const dsm =
      s.dsmMeters !== undefined
        ? Math.max(dtm, s.dsmMeters)
        : s.tofRangeMeters !== undefined
        ? Math.max(dtm, dtm + surveyAlt - s.tofRangeMeters)
        : dtm + 0.9;

    const isCrop = s.isCropPlant ?? true;
    const ht = estimateTopDownCellHeight(dtm, dsm, isCrop, {
      ...sensorCfg,
      sensorNoiseMeters: 0,
    });
    cells[idx] = {
      ndvi: Number((s.ndvi ?? 0.65).toFixed(2)),
      nitrogenDeficit: Math.max(0, Math.min(2, Math.round(s.nitrogenDeficit ?? 1))),
      pestSeverity: Math.max(0, Math.min(3, Math.round(s.pestSeverity ?? 0))),
      weedDensity: Math.max(0, Math.min(2, Math.round(s.weedDensity ?? 0))),
      dtmMeters: ht.dtmMeters,
      dsmMeters: ht.dsmMeters,
      chmMeters: ht.chmMeters,
      tofRangeMeters: ht.tofRangeMeters,
      flightClearanceMeters: ht.flightClearanceMeters,
      heightClass: ht.heightClass,
      canopyHeight: ht.chmMeters,
      groundTruthChmMeters: ht.groundTruthChmMeters,
      estimationErrorMeters: ht.estimationErrorMeters,
      sensorMethod: sensorCfg.method,
      lidarDeltaNs: ht.lidarDeltaNs,
      sfmDisparityPx: ht.sfmDisparityPx,
      shadowLengthMeters: ht.shadowLengthMeters,
      alreadySprayed: Boolean(s.alreadySprayed),
      isCropPlant: isCrop,
    };
    ingestedSamplesCount++;
  }

  const scoutMap: FieldScoutMap = {
    profile: 'MIXED_ORCHARD_SCAN',
    seed: 1,
    sensorMethod: sensorCfg.method,
    sensorRmseMeters: computeSensorFieldRmse(cells),
    cells,
  };

  const compileSummary = compileScoutMapToFieldGrid(
    baseGrid,
    scoutMap,
    options.chemicalMode,
    options.exclusionPolicy,
    options.driftBufferEnabled
      ? {
          enabled: true,
          windDirection: windCfg.windDirection,
          windStrength: windCfg.windStrength,
        }
      : undefined
  );
  const operationalGrid = compileSummary.grid.withFlightRule(options.obstacleFlightRule ?? 'STRICT');
  const recommendation = analyzeFieldAndRecommendPlanner(
    operationalGrid,
    energyCfg,
    windCfg,
    fleetSize,
    options.dockAssignments
  );

  return {
    scoutMap,
    compileSummary,
    operationalGrid,
    recommendation,
    ingestedSamplesCount,
  };
}

/**
 * Step 4 (OUT): Builds the multi-UAV spray dispatch command bundle (.plan + .waypoints).
 */
export function buildSprayDispatchBundle(
  grid: FieldGrid,
  missionResult: MissionResult,
  gpsOptions: GpsExportOptions = DEFAULT_GPS_EXPORT_OPTIONS
): {
  protocol: 'AGRI_UAV_SPRAY_CMD_V1';
  algorithm: string;
  totalEnergy: number;
  totalMissionTimeSec: number;
  uavMissions: { uavIndex: number; qgcPlanJson: string; mavlinkWaypoints: string }[];
} {
  const uavMissions = missionResult.fullTrails.map((_, uavIndex) => ({
    uavIndex,
    qgcPlanJson: exportUavToQGCPlanJson(grid, missionResult, uavIndex, gpsOptions),
    mavlinkWaypoints: exportUavToMavlinkWaypoints(grid, missionResult, uavIndex, gpsOptions),
  }));

  return {
    protocol: 'AGRI_UAV_SPRAY_CMD_V1',
    algorithm: missionResult.metrics.algorithm,
    totalEnergy: Number(missionResult.metrics.totalEnergy.toFixed(1)),
    totalMissionTimeSec: missionResult.metrics.totalMissionTimeSec,
    uavMissions,
  };
}
