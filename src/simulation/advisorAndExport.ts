/**
 * Field Planner Solver Advisor & Real-World UAV Flight Plan Exporter
 * (QGroundControl .plan JSON & MAVLink WPL 110 .waypoints).
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from './FieldGrid';
import { CellType, Coordinates } from './types';
import {
  ALGORITHM_CATALOG,
  EnergyConfig,
  FleetSize,
  MissionResult,
  PlannerAlgorithm,
  WindConfig,
} from './plannerTypes';
import { compareAlgorithmsOnField } from './planners';

export interface PlannerRecommendation {
  recommended: PlannerAlgorithm;
  runnerUp: PlannerAlgorithm;
  fastestTimeAlgo: PlannerAlgorithm;
  lowestHotspotAlgo: PlannerAlgorithm;
  recommendedSet: PlannerAlgorithm[];
  fieldClassification: string;
  reasons: string[];
  estimatedSavingsPct: number;
  evaluatedEnergy: number;
  evaluatedMissionTimeSec: number;
}

/**
 * Analyzes field geometry, elevation slope, fallow patch fragmentation, hotspot clusters,
 * wind, and fleet size—and runs a rapid headless solver check across the 6 DAA algorithms
 * to guarantee an empirically verified best recommendation for any custom-designed field!
 */
export function analyzeFieldAndRecommendPlanner(
  grid: FieldGrid,
  energyConfig: EnergyConfig,
  windConfig: WindConfig,
  fleetSize: FleetSize,
  dockAssignments?: number[]
): PlannerRecommendation {
  const stats = grid.getStatistics();
  const rows = compareAlgorithmsOnField(grid, energyConfig, windConfig, undefined, fleetSize, dockAssignments);

  const nonBaseline = rows.filter((r) => r.algorithm !== 'GREEDY_BASELINE');
  // Score primarily on total energy, breaking ties by lower hotspot latency & lower turns
  const sorted = [...nonBaseline].sort(
    (a, b) =>
      a.metrics.totalEnergy - b.metrics.totalEnergy ||
      a.metrics.avgHotspotLatency - b.metrics.avgHotspotLatency ||
      a.metrics.totalTurns90 - b.metrics.totalTurns90
  );

  const best = sorted[0] ?? rows[0];
  const second = sorted[1] ?? best;
  const fastest = [...nonBaseline].sort(
    (a, b) => a.metrics.totalMissionTimeSec - b.metrics.totalMissionTimeSec
  )[0] ?? best;
  const lowestHotspot = [...nonBaseline].sort(
    (a, b) => a.metrics.avgHotspotLatency - b.metrics.avgHotspotLatency
  )[0] ?? best;
  const recommendedSet = Array.from(
    new Set<PlannerAlgorithm>([best.algorithm, second.algorithm, fastest.algorithm, lowestHotspot.algorithm])
  );

  const fallowRatio = (stats.fallowCells + stats.preTreatedCells) / stats.totalCells;
  const obstacleRatio = stats.obstacles / stats.totalCells;
  const hotspotRatio = stats.hotspotCells / Math.max(1, stats.uncoveredCrop);

  let fieldClassification = 'Uniform Open Commercial Acreage';
  const reasons: string[] = [];

  if (stats.maxElevation >= 2 && stats.avgElevation >= 0.8) {
    fieldClassification = 'Sloped Contour Row-Crop / Variable-Rate Terrain';
    reasons.push(
      `Terrain rises up to level ${stats.maxElevation} (${stats.maxElevation * 3}m) with ${stats.denseCanopyCells + stats.hotspotCells} heavy VRA and ${stats.lightDoseCells} light-dose cells.`
    );
  } else if (fallowRatio >= 0.65) {
    fieldClassification = 'Selective Spot-Spray Pest Plots';
    reasons.push(
      `${Math.round(fallowRatio * 100)}% bare soil/tracks separate ${stats.uncoveredCrop} active spray cells (${stats.totalSprayDemand.toFixed(1)} L prescription).`
    );
  } else if (obstacleRatio >= 0.12 && stats.maxElevation >= 1) {
    fieldClassification = 'Terraced Hillside & Stone Bunds';
    reasons.push(
      `${Math.round(obstacleRatio * 100)}% stone bund/barrier density creates winding terraced alcoves.`
    );
  } else if (obstacleRatio >= 0.10) {
    fieldClassification = 'Orchard Blocks & Shelterbelt Windbreaks';
    reasons.push(
      `Structured orchard rows (${stats.protectedPlantObstacles} protected plants, ${Math.round(obstacleRatio * 100)}% tree/canopy barriers) require corridor-aware routing.`
    );
  } else {
    fieldClassification = 'Row-Crop Commercial Farm';
    reasons.push(
      `Planted crop rows with ${Math.round(obstacleRatio * 100)}% sparse pylons allow long uninterrupted passes (${stats.totalSprayDemand.toFixed(1)} L total chemical).`
    );
  }

  if (windConfig.windStrength > 0) {
    reasons.push(
      `Wind ${['N', 'E', 'S', 'W'][windConfig.windDirection]} (${Math.round(windConfig.windStrength * 100)}%) penalizes upwind transit & spray drift.`
    );
  }
  if (hotspotRatio > 0.1) {
    reasons.push(
      `High pest hotspot share (${Math.round(hotspotRatio * 100)}% of crop) rewards low-latency priority ordering.`
    );
  }

  reasons.push(
    `${ALGORITHM_CATALOG[best.algorithm].shortName} solved the field in ${best.metrics.totalEnergy.toFixed(0)} E (${best.energySavingsVsBaselinePercent >= 0 ? '+' : ''}${best.energySavingsVsBaselinePercent.toFixed(1)}% vs Greedy, ${best.metrics.totalTurns90} turns).`
  );

  return {
    recommended: best.algorithm,
    runnerUp: second.algorithm,
    fastestTimeAlgo: fastest.algorithm,
    lowestHotspotAlgo: lowestHotspot.algorithm,
    recommendedSet,
    fieldClassification,
    reasons,
    estimatedSavingsPct: best.energySavingsVsBaselinePercent,
    evaluatedEnergy: best.metrics.totalEnergy,
    evaluatedMissionTimeSec: best.metrics.totalMissionTimeSec,
  };
}

export interface GpsExportOptions {
  originLat: number;
  originLon: number;
  cellSizeMeters: number;
  cruiseAltitudeMeters: number;
  cruiseSpeedMs: number;
}

export const DEFAULT_GPS_EXPORT_OPTIONS: GpsExportOptions = {
  originLat: 28.6139,
  originLon: 77.209,
  cellSizeMeters: 5,
  cruiseAltitudeMeters: 3.5,
  cruiseSpeedMs: 5.0,
};

function gridToLatLon(
  pt: Coordinates,
  opts: GpsExportOptions
): { lat: number; lon: number } {
  const metersPerDegLat = 111320;
  const metersPerDegLon = 111320 * Math.cos((opts.originLat * Math.PI) / 180);
  const northMeters = (39 - pt.y) * opts.cellSizeMeters;
  const eastMeters = pt.x * opts.cellSizeMeters;
  return {
    lat: Number((opts.originLat + northMeters / metersPerDegLat).toFixed(7)),
    lon: Number((opts.originLon + eastMeters / metersPerDegLon).toFixed(7)),
  };
}

/**
 * Exports a specific UAV's full planned sortie trail to a real QGroundControl `.plan` JSON
 * including MAV_CMD_NAV_TAKEOFF (22), MAV_CMD_NAV_WAYPOINT (16),
 * MAV_CMD_DO_SET_SERVO (183) variable-rate spray valve PWM (1100=OFF, 1500=1x, 1900=2x/Hotspot),
 * and MAV_CMD_NAV_RETURN_TO_LAUNCH (20).
 */
export function exportUavToQGCPlanJson(
  grid: FieldGrid,
  result: MissionResult,
  uavIndex: number,
  opts: GpsExportOptions = DEFAULT_GPS_EXPORT_OPTIONS
): string {
  const trail = result.fullTrails[uavIndex] ?? [];
  const homePt = trail[0] ?? grid.getDockHubs()[uavIndex]?.centerCoordinates ?? { x: 1, y: 1 };
  const homeGps = gridToLatLon(homePt, opts);

  const items: Record<string, unknown>[] = [];
  let seq = 1;

  // 1. Takeoff
  items.push({
    AMSLAltAboveTerrain: null,
    Altitude: opts.cruiseAltitudeMeters,
    AltitudeMode: 1,
    autoContinue: true,
    command: 22, // MAV_CMD_NAV_TAKEOFF
    doJumpId: seq++,
    frame: 3,
    params: [0, 0, 0, null, homeGps.lat, homeGps.lon, opts.cruiseAltitudeMeters],
    type: 'SimpleItem',
  });

  let lastSprayPwm = 1100;
  for (let i = 1; i < trail.length; i++) {
    const pt = trail[i];
    const gps = gridToLatLon(pt, opts);
    const elevMeters = grid.getElevation(pt.x, pt.y) * 1.5;
    const alt = Number((opts.cruiseAltitudeMeters + elevMeters).toFixed(2));
    const idx = grid.getIndex(pt.x, pt.y);
    const cell = grid.getCellByIndex(idx);
    const dosage = grid.getDosageByIndex(idx);
    const desiredPwm =
      cell === CellType.UNCOV_CROP || cell === CellType.TREATED_CROP
        ? dosage >= 2.5
          ? 1950
          : dosage >= 1.5
          ? 1750
          : dosage <= 0.6
          ? 1350
          : 1550
        : 1100;

    items.push({
      AMSLAltAboveTerrain: null,
      Altitude: alt,
      AltitudeMode: 1,
      autoContinue: true,
      command: 16, // MAV_CMD_NAV_WAYPOINT
      doJumpId: seq++,
      frame: 3,
      params: [0, 0, 0, null, gps.lat, gps.lon, alt],
      type: 'SimpleItem',
    });

    if (desiredPwm !== lastSprayPwm) {
      items.push({
        autoContinue: true,
        command: 183, // MAV_CMD_DO_SET_SERVO (Channel 9 = Fertilizer Pump Valve)
        doJumpId: seq++,
        frame: 2,
        params: [9, desiredPwm, 0, 0, 0, 0, 0],
        type: 'SimpleItem',
      });
      lastSprayPwm = desiredPwm;
    }
  }

  // Shut off pump & Return to Launch
  items.push({
    autoContinue: true,
    command: 183,
    doJumpId: seq++,
    frame: 2,
    params: [9, 1100, 0, 0, 0, 0, 0],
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

  const planObj = {
    fileType: 'Plan',
    geoFence: { circles: [], polygons: [], version: 2 },
    groundStation: 'QGroundControl',
    mission: {
      cruiseSpeed: opts.cruiseSpeedMs,
      firmwareType: 12, // PX4 Pro
      globalPlanAltitudeMode: 1,
      hoverSpeed: 3,
      items,
      plannedHomePosition: [homeGps.lat, homeGps.lon, opts.cruiseAltitudeMeters],
      vehicleType: 2, // Multi-rotor
      version: 2,
    },
    rallyPoints: { points: [], version: 2 },
    version: 1,
  };

  return JSON.stringify(planObj, null, 2);
}

/**
 * Exports MAVLink QGC WPL 110 text format (.waypoints) for Mission Planner / ArduPilot.
 */
export function exportUavToMavlinkWaypoints(
  grid: FieldGrid,
  result: MissionResult,
  uavIndex: number,
  opts: GpsExportOptions = DEFAULT_GPS_EXPORT_OPTIONS
): string {
  const trail = result.fullTrails[uavIndex] ?? [];
  const homePt = trail[0] ?? grid.getDockHubs()[uavIndex]?.centerCoordinates ?? { x: 1, y: 1 };
  const homeGps = gridToLatLon(homePt, opts);

  const lines: string[] = ['QGC WPL 110'];
  lines.push(`0\t1\t0\t16\t0\t0\t0\t0\t${homeGps.lat}\t${homeGps.lon}\t${opts.cruiseAltitudeMeters}\t1`);
  lines.push(`1\t0\t3\t22\t0\t0\t0\t0\t${homeGps.lat}\t${homeGps.lon}\t${opts.cruiseAltitudeMeters}\t1`);

  let seq = 2;
  for (let i = 1; i < trail.length; i++) {
    const pt = trail[i];
    const gps = gridToLatLon(pt, opts);
    const alt = Number((opts.cruiseAltitudeMeters + grid.getElevation(pt.x, pt.y) * 1.5).toFixed(2));
    lines.push(`${seq++}\t0\t3\t16\t0\t0\t0\t0\t${gps.lat}\t${gps.lon}\t${alt}\t1`);
  }
  lines.push(`${seq}\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1`);
  return lines.join('\n');
}
