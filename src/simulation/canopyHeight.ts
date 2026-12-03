/**
 * Top-Down Canopy & Crop Height Model (CHM = DSM - DTM) and Multi-Sensor Estimators.
 * Models 4 top-down UAV height measurement methods (since side views fail inside dense crops):
 *   1. MULTI_RETURN_LIDAR : First-return (DSM) - Last-return ground penetration (DTM)
 *   2. RGB_SFM_PARALLAX   : Top-down overlapping photo stereo disparity d = (B*f)/Z
 *   3. DAY0_DTM_TOF       : Pre-sowing bare-soil DTM_0 + downward ToF/radar rangefinder
 *   4. SOLAR_SHADOW       : Single nadir photo shadow inversion h = L_shadow * tan(alpha_sun)
 * Plus Multi-Stage Crop Growth progression (Day 0 -> Day 30 -> Day 60 -> Day 90).
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import {
  CanopyHeightClass,
  GrowthStage,
  ScoutCellTelemetry,
  TopDownSensorConfig,
  TopDownSensorMethod,
} from './types';

export const DEFAULT_SURVEY_ALTITUDE_METERS = 12.0;
export const DEFAULT_NOZZLE_CLEARANCE_METERS = 1.5;
export const ELEVATION_LEVEL_METERS = 1.5;
const SPEED_OF_LIGHT_M_PER_NS = 0.299792458;

export const DEFAULT_TOP_DOWN_SENSOR_CONFIG: TopDownSensorConfig = {
  method: 'MULTI_RETURN_LIDAR',
  surveyAltMeters: 12.0,
  overlapPercent: 80,
  focalLengthMm: 24,
  baselineMeters: 2.8,
  solarElevationDeg: 42,
  sensorNoiseMeters: 0.04,
};

export const TOP_DOWN_SENSOR_META: Record<
  TopDownSensorMethod,
  {
    id: TopDownSensorMethod;
    label: string;
    shortLabel: string;
    formula: string;
    typicalNoiseMeters: number;
    summary: string;
  }
> = {
  MULTI_RETURN_LIDAR: {
    id: 'MULTI_RETURN_LIDAR',
    label: 'Multi-Return Top-Down LiDAR',
    shortLabel: 'LiDAR (1st-Last)',
    formula: 'CHM = DSM_1st - DTM_last = c·(t_last - t_first)/2',
    typicalNoiseMeters: 0.03,
    summary:
      'Top-down laser pulses penetrate leaf gaps: 1st return gives canopy top (DSM), last return gives ground (DTM).',
  },
  RGB_SFM_PARALLAX: {
    id: 'RGB_SFM_PARALLAX',
    label: 'Top-Down RGB SfM Overlap Parallax',
    shortLabel: 'RGB SfM (80% Ov)',
    formula: 'Z = (B·f)/Δpx  ⇒  CHM = (H_rtk - Z) - DTM',
    typicalNoiseMeters: 0.09,
    summary:
      'Standard top-down RGB camera with 75-85% overlap reconstructs 3D canopy point cloud via stereo parallax.',
  },
  DAY0_DTM_TOF: {
    id: 'DAY0_DTM_TOF',
    label: 'Pre-Sowing DTM₀ + Downward ToF/Radar',
    shortLabel: 'Day-0 DTM₀ + ToF',
    formula: 'CHM = (H_rtk - d_ToF) - DTM₀',
    typicalNoiseMeters: 0.06,
    summary:
      'Low-cost RTK + single downward ToF/radar compared against pre-sowing Day-0 bare-earth elevation DTM₀.',
  },
  SOLAR_SHADOW: {
    id: 'SOLAR_SHADOW',
    label: 'Top-Down Solar Shadow Inversion',
    shortLabel: 'Solar Shadow',
    formula: 'h = L_shadow · tan(α_sun)',
    typicalNoiseMeters: 0.18,
    summary:
      'Estimates isolated tree/row height from single top-down frame using cast shadow length & solar elevation.',
  },
};

export const GROWTH_STAGE_META: Record<
  GrowthStage,
  {
    id: GrowthStage;
    label: string;
    shortLabel: string;
    heightScale: number;
    doseScale: number;
    ndviOffset: number;
    description: string;
  }
> = {
  DAY_0_BARE: {
    id: 'DAY_0_BARE',
    label: 'Day 0 (Bare-Soil DTM₀ Calibration)',
    shortLabel: 'Day 0 Bare',
    heightScale: 0.04,
    doseScale: 0.5,
    ndviOffset: -0.35,
    description: 'Pre-sowing bare-earth survey establishing baseline DTM₀ (CHM ≈ 0.05m).',
  },
  DAY_30_SEEDLING: {
    id: 'DAY_30_SEEDLING',
    label: 'Day 30 (Early Seedling)',
    shortLabel: 'Day 30 Seed',
    heightScale: 0.45,
    doseScale: 0.75,
    ndviOffset: -0.1,
    description: 'Low seedling canopy (~0.3–0.6m); low wind exposure & reduced foliar demand.',
  },
  DAY_60_MID_CANOPY: {
    id: 'DAY_60_MID_CANOPY',
    label: 'Day 60 (Mid-Canopy Vegetative)',
    shortLabel: 'Day 60 Mid',
    heightScale: 0.85,
    doseScale: 1.0,
    ndviOffset: 0.0,
    description: 'Standard closed-row canopy (~0.7–1.8m) requiring nominal VRA spray passes.',
  },
  DAY_90_MATURE: {
    id: 'DAY_90_MATURE',
    label: 'Day 90 (Dense Mature Canopy)',
    shortLabel: 'Day 90 Dense',
    heightScale: 1.22,
    doseScale: 1.25,
    ndviOffset: 0.06,
    description: 'Tall dense foliage (~1.1–3.0m) increasing climb energy, drift exposure & tank refills.',
  },
};

export interface CellHeightTelemetry {
  dtmMeters: number;
  dsmMeters: number;
  chmMeters: number;
  tofRangeMeters: number;
  flightClearanceMeters: number;
  canopyTier: 0 | 1 | 2;
  heightClass: CanopyHeightClass;
  isTallBarrier: boolean;
  groundTruthChmMeters: number;
  estimationErrorMeters: number;
  lidarDeltaNs: number;
  sfmDisparityPx: number;
  shadowLengthMeters: number;
}

export interface CanopyClassification {
  heightClass: CanopyHeightClass;
  canopyTier: 0 | 1 | 2;
  isTallBarrier: boolean;
}

export interface FieldHeightSummary {
  bareSoilCount: number;
  groundCropCount: number;
  midShrubCount: number;
  orchardTreeCount: number;
  tallBarrierCount: number;
  avgChmMeters: number;
  maxChmMeters: number;
  sensorRmseMeters: number;
}

/**
 * Classifies computed CHM height (in meters) into agricultural canopy tiers:
 * - < 0.35 m (when not a crop signal): Bare Soil / Tractor Furrow
 * - 0.35..1.44 m: Ground / Row Crop (tier 0)
 * - 1.45..2.29 m: Mid-Sized Shrub / Young Tree (tier 1, 1.5x foliar dose)
 * - 2.30..3.19 m: Mature Sprayable Orchard Tree (tier 2, 2.0x foliar dose)
 * - >= 3.20 m: Tall Windbreak / Keep-Out Barrier Obstacle
 */
export function classifyCanopyHeight(
  chmMeters: number,
  isCropSignal = true
): CanopyClassification {
  if (chmMeters >= 3.2) {
    return { heightClass: 'TALL_BARRIER', canopyTier: 2, isTallBarrier: true };
  }
  if (chmMeters >= 2.3) {
    return { heightClass: 'ORCHARD_TREE', canopyTier: 2, isTallBarrier: false };
  }
  if (chmMeters >= 1.45) {
    return { heightClass: 'MID_SHRUB', canopyTier: 1, isTallBarrier: false };
  }
  if (!isCropSignal && chmMeters < 0.35) {
    return { heightClass: 'BARE_SOIL', canopyTier: 0, isTallBarrier: false };
  }
  return { heightClass: 'GROUND_CROP', canopyTier: 0, isTallBarrier: false };
}

/**
 * Simulates top-down UAV height measurement for a single cell using the selected
 * top-down sensing physics (LiDAR, RGB SfM Parallax, Day-0 DTM + ToF, or Solar Shadow).
 * `signedNoiseUnit` should be in [-1, 1].
 */
export function estimateTopDownCellHeight(
  trueDtmMeters: number,
  trueDsmMeters: number,
  isCropSignal = true,
  sensorConfig: TopDownSensorConfig = DEFAULT_TOP_DOWN_SENSOR_CONFIG,
  signedNoiseUnit = 0,
  nozzleClearanceMeters = DEFAULT_NOZZLE_CLEARANCE_METERS
): CellHeightTelemetry {
  const safeTrueDtm = Math.max(0, trueDtmMeters);
  const safeTrueDsm = Math.max(safeTrueDtm, trueDsmMeters);
  const groundTruthChmMeters = Number(Math.max(0, safeTrueDsm - safeTrueDtm).toFixed(3));

  const methodMeta = TOP_DOWN_SENSOR_META[sensorConfig.method];
  let noiseScale = Math.max(methodMeta.typicalNoiseMeters, sensorConfig.sensorNoiseMeters);

  // Higher survey altitude or lower SfM overlap increases photogrammetry parallax error;
  // dense tall canopies slightly obscure solar shadow edges
  if (sensorConfig.method === 'RGB_SFM_PARALLAX') {
    const overlapFactor = Math.max(0.5, (100 - Math.min(95, sensorConfig.overlapPercent)) / 20);
    const altFactor = Math.max(0.6, sensorConfig.surveyAltMeters / 12.0);
    noiseScale *= overlapFactor * altFactor;
  } else if (sensorConfig.method === 'SOLAR_SHADOW') {
    noiseScale *= 1 + groundTruthChmMeters * 0.2;
  }

  const dtmJitter = signedNoiseUnit * noiseScale * 0.35;
  const chmNoise = signedNoiseUnit * noiseScale;
  const measuredDtm = Number(Math.max(0, safeTrueDtm + dtmJitter).toFixed(2));
  const measuredChm = Number(Math.max(0, groundTruthChmMeters + chmNoise).toFixed(2));
  const measuredDsm = Number((measuredDtm + measuredChm).toFixed(2));
  const estimationErrorMeters = Number((measuredChm - groundTruthChmMeters).toFixed(3));

  const surveyMsl = measuredDtm + sensorConfig.surveyAltMeters;
  const tofRangeMeters = Number(Math.max(0.5, surveyMsl - measuredDsm).toFixed(2));
  const flightClearanceMeters = Number((measuredDsm + nozzleClearanceMeters).toFixed(2));
  const cls = classifyCanopyHeight(measuredChm, isCropSignal);

  // Method-specific raw physical observables from top-down sensing
  const lidarDeltaNs = Number(((2 * measuredChm) / SPEED_OF_LIGHT_M_PER_NS).toFixed(2));
  const effBaseline = Math.max(
    0.5,
    sensorConfig.baselineMeters * ((100 - Math.min(90, sensorConfig.overlapPercent)) / 20)
  );
  // Assuming 1500 px sensor equivalent focal length scaled by focalLengthMm / 24
  const fPx = 1500 * (sensorConfig.focalLengthMm / 24);
  const sfmDisparityPx = Number(((effBaseline * fPx) / Math.max(1.0, tofRangeMeters)).toFixed(1));
  const tanAlpha = Math.tan((Math.max(10, Math.min(80, sensorConfig.solarElevationDeg)) * Math.PI) / 180);
  const shadowLengthMeters = Number((measuredChm / Math.max(0.15, tanAlpha)).toFixed(2));

  return {
    dtmMeters: measuredDtm,
    dsmMeters: measuredDsm,
    chmMeters: measuredChm,
    tofRangeMeters,
    flightClearanceMeters,
    canopyTier: cls.canopyTier,
    heightClass: cls.heightClass,
    isTallBarrier: cls.isTallBarrier,
    groundTruthChmMeters,
    estimationErrorMeters,
    lidarDeltaNs,
    sfmDisparityPx,
    shadowLengthMeters,
  };
}

/**
 * Backward-compatible helper wrapping `estimateTopDownCellHeight` with zero noise.
 */
export function computeCellHeightTelemetry(
  dtmMeters: number,
  dsmMeters: number,
  isCropSignal = true,
  surveyAltAglMeters = DEFAULT_SURVEY_ALTITUDE_METERS,
  nozzleClearanceMeters = DEFAULT_NOZZLE_CLEARANCE_METERS
): CellHeightTelemetry {
  return estimateTopDownCellHeight(
    dtmMeters,
    dsmMeters,
    isCropSignal,
    { ...DEFAULT_TOP_DOWN_SENSOR_CONFIG, surveyAltMeters: surveyAltAglMeters, sensorNoiseMeters: 0 },
    0,
    nozzleClearanceMeters
  );
}

export function computeSensorFieldRmse(cells: readonly ScoutCellTelemetry[]): number {
  if (cells.length === 0) return 0;
  let sqSum = 0;
  let count = 0;
  for (const c of cells) {
    if (c.estimationErrorMeters !== undefined) {
      sqSum += c.estimationErrorMeters * c.estimationErrorMeters;
      count++;
    }
  }
  return count > 0 ? Number(Math.sqrt(sqSum / count).toFixed(3)) : 0;
}

/**
 * Summarizes canopy height classes across a scanned FieldScoutMap.
 */
export function summarizeFieldHeights(cells: readonly ScoutCellTelemetry[]): FieldHeightSummary {
  let bareSoilCount = 0;
  let groundCropCount = 0;
  let midShrubCount = 0;
  let orchardTreeCount = 0;
  let tallBarrierCount = 0;
  let chmSum = 0;
  let maxChmMeters = 0;

  for (const c of cells) {
    chmSum += c.chmMeters;
    if (c.chmMeters > maxChmMeters) maxChmMeters = c.chmMeters;
    switch (c.heightClass) {
      case 'BARE_SOIL':
        bareSoilCount++;
        break;
      case 'GROUND_CROP':
        groundCropCount++;
        break;
      case 'MID_SHRUB':
        midShrubCount++;
        break;
      case 'ORCHARD_TREE':
        orchardTreeCount++;
        break;
      case 'TALL_BARRIER':
        tallBarrierCount++;
        break;
    }
  }

  return {
    bareSoilCount,
    groundCropCount,
    midShrubCount,
    orchardTreeCount,
    tallBarrierCount,
    avgChmMeters: cells.length > 0 ? Number((chmSum / cells.length).toFixed(2)) : 0,
    maxChmMeters: Number(maxChmMeters.toFixed(2)),
    sensorRmseMeters: computeSensorFieldRmse(cells),
  };
}
