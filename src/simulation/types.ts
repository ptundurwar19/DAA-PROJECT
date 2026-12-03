/**
 * Pure TypeScript types and constants for the UAV Precision Agriculture simulation.
 * STRICT CONSTRAINT: ZERO imports from React and ZERO DOM references.
 * Must run headless in Node.js.
 */

export const GRID_WIDTH = 40;
export const GRID_HEIGHT = 40;
export const TOTAL_CELLS = GRID_WIDTH * GRID_HEIGHT; // 1600
export const DOCK_SIZE = 3; // 3x3 hubs in all 4 corners

export enum CellType {
  UNCOV_CROP = 0,   // Untreated, unvisited crop canopy (Demand = 0.5..3.0)
  OBSTACLE = 1,     // Static physical barrier / No-Fly Zone / Protected Exclusion Plant (Cost = Inf)
  DOCKING_HUB = 2,  // Launch, recharging, chemical refill depot (3x3 blocks)
  FLIGHT_TRAIL = 3, // Dynamic outbound path of active UAV sortie
  TREATED_CROP = 4, // Enclosed, fully treated crop zone (Demand = 0)
  FALLOW = 5,       // Traversable bare soil / farm track / buffer zone (no spray needed)
  PRE_TREATED = 6,  // Already sprayed or healthy non-target crop (valve-off transit when allowed)
}

export enum ObstacleKind {
  NONE = 0,
  TREE_CANOPY = 1,     // Orchard hedgerows, windbreaks, tall mature trees
  INFRASTRUCTURE = 2,  // Irrigation pylons, towers, farm buildings
  TERRAIN_ROCK = 3,    // Retaining walls, boulders, ridge outcrops
  NO_FLY_ZONE = 4,     // User-drawn / dynamic keep-out No-Fly Zone
  PROTECTED_PLANT = 5, // Protected / already-sprayed crop exclusion
}

export const OBSTACLE_KIND_META: Record<
  Exclude<ObstacleKind, ObstacleKind.NONE>,
  { label: string; shortLabel: string; color: string; accent: string }
> = {
  [ObstacleKind.NO_FLY_ZONE]: {
    label: 'No-Fly Zone (NFZ)',
    shortLabel: 'NFZ',
    color: '#991b1b',
    accent: '#ef4444',
  },
  [ObstacleKind.TREE_CANOPY]: {
    label: 'Tree / Hedgerow',
    shortLabel: 'Tree',
    color: '#15803d',
    accent: '#a16207',
  },
  [ObstacleKind.INFRASTRUCTURE]: {
    label: 'Pylon / Building',
    shortLabel: 'Pylon',
    color: '#475569',
    accent: '#cbd5e1',
  },
  [ObstacleKind.TERRAIN_ROCK]: {
    label: 'Boulder / Wall',
    shortLabel: 'Rock',
    color: '#57534e',
    accent: '#d6d3d1',
  },
  [ObstacleKind.PROTECTED_PLANT]: {
    label: 'Protected / Sprayed Plant',
    shortLabel: 'Protected',
    color: '#075985',
    accent: '#38bdf8',
  },
};

export type CellValue = 0 | 1 | 2 | 3 | 4 | 5 | 6;

export type ChemicalMode = 'FERTILIZER' | 'PESTICIDE' | 'WEEDICIDE';
export type ExclusionPolicy = 'STRICT_OBSTACLE' | 'VALVE_OFF_TRANSIT';
export type ObstacleFlightRule = 'STRICT' | 'OVERFLY_LOW';
export type ScoutProfile =
  | 'NITROGEN_GRADIENT'
  | 'BLIGHT_OUTBREAK'
  | 'INTER_ROW_WEEDS'
  | 'MIXED_ORCHARD_SCAN';

export type CanopyHeightClass =
  | 'BARE_SOIL'
  | 'GROUND_CROP'
  | 'MID_SHRUB'
  | 'ORCHARD_TREE'
  | 'TALL_BARRIER';

export type TopDownSensorMethod =
  | 'MULTI_RETURN_LIDAR'
  | 'RGB_SFM_PARALLAX'
  | 'DAY0_DTM_TOF'
  | 'SOLAR_SHADOW';

export type GrowthStage =
  | 'DAY_0_BARE'
  | 'DAY_30_SEEDLING'
  | 'DAY_60_MID_CANOPY'
  | 'DAY_90_MATURE';

export interface TopDownSensorConfig {
  method: TopDownSensorMethod;
  surveyAltMeters: number;   // Top-down flight AGL (e.g., 12 m)
  overlapPercent: number;    // For RGB SfM photogrammetry (60..90%)
  focalLengthMm: number;     // Camera focal length (e.g., 24 mm)
  baselineMeters: number;    // Stereo camera baseline B between overlapping frames
  solarElevationDeg: number; // Sun elevation angle for shadow fallback (15..75 deg)
  sensorNoiseMeters: number; // Nominal measurement noise std-dev (m)
}

export interface ScoutCellTelemetry {
  ndvi: number;              // 0.15 .. 0.95 (crop vigor)
  nitrogenDeficit: number;   // 0 = sufficient, 1 = mild, 2 = severe
  pestSeverity: number;      // 0 = healthy, 1 = mild, 2 = moderate, 3 = severe blight
  weedDensity: number;       // 0 = clean, 1 = light weeds, 2 = dense weeds
  dtmMeters: number;         // Bare-earth terrain elevation (m)
  dsmMeters: number;         // Top-of-canopy surface elevation (m)
  chmMeters: number;         // Canopy Height Model = DSM - DTM (m)
  tofRangeMeters: number;    // Survey downward ToF distance to surface (m)
  flightClearanceMeters: number; // Safe spray altitude = DSM + nozzle clearance (m)
  heightClass: CanopyHeightClass;
  canopyHeight: number;      // meters (alias of chmMeters; >= 3.2m tall tree/barrier)
  groundTruthChmMeters?: number;
  estimationErrorMeters?: number;
  sensorMethod?: TopDownSensorMethod;
  lidarDeltaNs?: number;
  sfmDisparityPx?: number;
  shadowLengthMeters?: number;
  alreadySprayed: boolean;   // previously sprayed within re-entry interval
  isCropPlant: boolean;      // true = cultivated crop plant, false = track/weed/open soil
}

export interface FieldScoutMap {
  profile: ScoutProfile;
  seed: number;
  sensorMethod?: TopDownSensorMethod;
  growthStage?: GrowthStage;
  sensorRmseMeters?: number;
  cells: ScoutCellTelemetry[]; // length 1600 (y * 40 + x)
}

export interface Coordinates {
  x: number;
  y: number;
}

export type TopologyType =
  | 'OPEN_ACREAGE'
  | 'STRUCTURED_ORCHARD'
  | 'PATCHY_HOTSPOTS'
  | 'TERRACED_MAZE'
  | 'SLOPED_VRA_TERRAIN'
  | 'CUSTOM_FIELD';

export type DockLayoutPreset =
  | 'SINGLE_DOCK'
  | 'CORNERS'
  | 'MID_EDGES'
  | 'CENTRAL_CROSS'
  | 'OPTIMIZED'
  | 'CUSTOM';

export interface DockingHubConfig {
  id: 'TL' | 'TR' | 'BL' | 'BR';
  name: string;
  startX: number;
  startY: number;
  width: number;
  height: number;
  centerCoordinates: Coordinates;
}

export function createHubFromCenter(
  id: 'TL' | 'TR' | 'BL' | 'BR',
  name: string,
  cx: number,
  cy: number
): DockingHubConfig {
  const clampedX = Math.max(1, Math.min(GRID_WIDTH - 2, Math.round(cx)));
  const clampedY = Math.max(1, Math.min(GRID_HEIGHT - 2, Math.round(cy)));
  return {
    id,
    name,
    startX: clampedX - 1,
    startY: clampedY - 1,
    width: DOCK_SIZE,
    height: DOCK_SIZE,
    centerCoordinates: { x: clampedX, y: clampedY },
  };
}

export const DOCKING_HUBS: DockingHubConfig[] = [
  createHubFromCenter('TL', 'Alpha Dock', 1, 1),
  createHubFromCenter('TR', 'Bravo Dock', GRID_WIDTH - 2, 1),
  createHubFromCenter('BL', 'Charlie Dock', 1, GRID_HEIGHT - 2),
  createHubFromCenter('BR', 'Delta Dock', GRID_WIDTH - 2, GRID_HEIGHT - 2),
];

export function getDockPresetHubs(preset: Exclude<DockLayoutPreset, 'CUSTOM' | 'OPTIMIZED'>): DockingHubConfig[] {
  if (preset === 'SINGLE_DOCK') {
    return [createHubFromCenter('TL', 'Farm Depot A (Center)', Math.floor(GRID_WIDTH / 2) - 1, Math.floor(GRID_HEIGHT / 2) - 1)];
  }
  if (preset === 'MID_EDGES') {
    return [
      createHubFromCenter('TL', 'Alpha Dock', Math.floor(GRID_WIDTH / 2), 1),
      createHubFromCenter('TR', 'Bravo Dock', GRID_WIDTH - 2, Math.floor(GRID_HEIGHT / 2)),
      createHubFromCenter('BL', 'Charlie Dock', 1, Math.floor(GRID_HEIGHT / 2)),
      createHubFromCenter('BR', 'Delta Dock', Math.floor(GRID_WIDTH / 2), GRID_HEIGHT - 2),
    ];
  }
  if (preset === 'CENTRAL_CROSS') {
    return [
      createHubFromCenter('TL', 'Alpha Dock', 13, 13),
      createHubFromCenter('TR', 'Bravo Dock', 26, 13),
      createHubFromCenter('BL', 'Charlie Dock', 13, 26),
      createHubFromCenter('BR', 'Delta Dock', 26, 26),
    ];
  }
  return DOCKING_HUBS.map((h) => ({
    ...h,
    centerCoordinates: { ...h.centerCoordinates },
  }));
}

export interface FieldStatistics {
  totalCells: number;
  uncoveredCrop: number;
  uncoveredCropPercent: number;
  fallowCells: number;
  preTreatedCells: number;
  protectedPlantObstacles: number;
  obstacles: number;
  obstaclePercent: number;
  dockingHubs: number;
  dockingHubsPercent: number;
  treatedCrop: number;
  flightTrails: number;
  traversableCells: number;
  hotspotCells: number;
  denseCanopyCells: number;
  midCanopyCells: number;
  lightDoseCells: number;
  totalSprayDemand: number;
  maxElevation: number;
  avgElevation: number;
}

export interface ConnectivityValidationResult {
  isValid: boolean;
  docksConnected: boolean;
  unreachableTraversableCount: number;
  connectedComponentCount: number;
  dockReachability: Record<'TL' | 'TR' | 'BL' | 'BR', boolean>;
  message: string;
}
