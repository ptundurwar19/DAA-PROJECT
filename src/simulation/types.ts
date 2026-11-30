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
  UNCOV_CROP = 0,   // Untreated, unvisited crop canopy (Demand = 1)
  OBSTACLE = 1,     // Static physical barrier: tree trunk, irrigation tower, pylon (Cost = Inf)
  DOCKING_HUB = 2,  // Launch, recharging, chemical refill depot (3x3 blocks in all 4 corners)
  FLIGHT_TRAIL = 3, // Dynamic outbound path of active UAV sortie
  TREATED_CROP = 4, // Enclosed, fully treated crop zone (Demand = 0)
}

export type CellValue = 0 | 1 | 2 | 3 | 4;

export interface Coordinates {
  x: number;
  y: number;
}

export type TopologyType = 'OPEN_ACREAGE' | 'STRUCTURED_ORCHARD';

export type DockLayoutPreset =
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
  obstacles: number;
  obstaclePercent: number;
  dockingHubs: number;
  dockingHubsPercent: number;
  treatedCrop: number;
  flightTrails: number;
  traversableCells: number;
}

export interface ConnectivityValidationResult {
  isValid: boolean;
  docksConnected: boolean;
  unreachableTraversableCount: number;
  connectedComponentCount: number;
  dockReachability: Record<'TL' | 'TR' | 'BL' | 'BR', boolean>;
  message: string;
}
