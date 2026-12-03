/**
 * Multi-Farm Dataset Schema & Compiler into FieldGrid + FieldScoutMap.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import {
  ELEVATION_LEVEL_METERS,
  computeCellHeightTelemetry,
  summarizeFieldHeights,
  FieldHeightSummary,
} from '../simulation/canopyHeight';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { compileScoutMapToFieldGrid, ScoutCompileSummary } from '../environments/scoutMock';
import {
  CellType,
  ChemicalMode,
  DockingHubConfig,
  ExclusionPolicy,
  FieldScoutMap,
  GRID_HEIGHT,
  GRID_WIDTH,
  ObstacleKind,
  ScoutCellTelemetry,
  TOTAL_CELLS,
  createHubFromCenter,
  getDockPresetHubs,
} from '../simulation/types';

export interface FarmDatasetDockDef {
  id: 'TL' | 'TR' | 'BL' | 'BR';
  name: string;
  cx: number;
  cy: number;
}

export interface FarmDatasetRecord {
  version: 1;
  id: string;
  name: string;
  region: string;
  cropType: string;
  sourceReference: string;
  description: string;
  recommendedChemicalMode: ChemicalMode;
  recommendedDockMode: 'SINGLE_DOCK' | 'CORNERS';
  cellSizeMeters: number;
  docks: FarmDatasetDockDef[];
  cellTypes: number[];       // length 1600 (CellType enum)
  obstacleKinds: number[];   // length 1600 (ObstacleKind enum)
  dtmMeters: number[];       // length 1600 (bare-earth elevation in meters)
  dsmMeters: number[];       // length 1600 (surface/canopy elevation in meters)
  ndvi: number[];            // length 1600 (0.05..0.95)
  nitrogenDeficit: number[]; // length 1600 (0..2)
  pestSeverity: number[];    // length 1600 (0..3)
  weedDensity: number[];     // length 1600 (0..2)
}

export interface CompiledDatasetResult {
  dataset: FarmDatasetRecord;
  baseGrid: FieldGrid;
  scoutMap: FieldScoutMap;
  compileSummary: ScoutCompileSummary;
  operationalGrid: FieldGrid;
  heightSummary: FieldHeightSummary;
}

export function buildFieldGridAndScoutFromDataset(
  dataset: FarmDatasetRecord,
  chemicalMode?: ChemicalMode,
  exclusionPolicy: ExclusionPolicy = 'STRICT_OBSTACLE',
  dockPresetOverride?: 'SINGLE_DOCK' | 'CORNERS'
): CompiledDatasetResult {
  if (
    dataset.cellTypes.length !== TOTAL_CELLS ||
    dataset.dtmMeters.length !== TOTAL_CELLS ||
    dataset.dsmMeters.length !== TOTAL_CELLS
  ) {
    throw new Error(`Dataset ${dataset.id} must have exactly ${TOTAL_CELLS} cells`);
  }

  const hubs: DockingHubConfig[] =
    dockPresetOverride === 'SINGLE_DOCK'
      ? getDockPresetHubs('SINGLE_DOCK')
      : dockPresetOverride === 'CORNERS'
      ? getDockPresetHubs('CORNERS')
      : dataset.docks.map((d) => createHubFromCenter(d.id, d.name, d.cx, d.cy));

  const baseGrid = new FieldGrid();
  baseGrid.setDockHubs(hubs);
  baseGrid.clear();

  const scoutCells: ScoutCellTelemetry[] = new Array(TOTAL_CELLS);

  for (let i = 0; i < TOTAL_CELLS; i++) {
    const { x, y } = baseGrid.getCoordinates(i);
    if (baseGrid.isDockZone(x, y)) {
      const dtm = dataset.dtmMeters[i] ?? 0;
      const ht = computeCellHeightTelemetry(dtm, dtm, false);
      scoutCells[i] = {
        ndvi: 0.1,
        nitrogenDeficit: 0,
        pestSeverity: 0,
        weedDensity: 0,
        dtmMeters: ht.dtmMeters,
        dsmMeters: ht.dsmMeters,
        chmMeters: ht.chmMeters,
        tofRangeMeters: ht.tofRangeMeters,
        flightClearanceMeters: ht.flightClearanceMeters,
        heightClass: ht.heightClass,
        canopyHeight: ht.chmMeters,
        alreadySprayed: false,
        isCropPlant: false,
      };
      continue;
    }

    const rawCell = dataset.cellTypes[i] as CellType;
    const obsKind = (dataset.obstacleKinds[i] ?? ObstacleKind.NONE) as ObstacleKind;
    const dtm = dataset.dtmMeters[i] ?? 0;
    const dsm = dataset.dsmMeters[i] ?? dtm;
    const isCrop = rawCell === CellType.UNCOV_CROP || rawCell === CellType.PRE_TREATED;
    const ht = computeCellHeightTelemetry(dtm, dsm, isCrop);

    const elevLevel = Math.max(0, Math.min(6, Math.round(ht.dtmMeters / ELEVATION_LEVEL_METERS)));
    baseGrid.setElevationByIndex(i, elevLevel);

    if (rawCell === CellType.OBSTACLE || ht.isTallBarrier) {
      baseGrid.setCell(
        x,
        y,
        CellType.OBSTACLE,
        obsKind !== ObstacleKind.NONE ? obsKind : ObstacleKind.TREE_CANOPY
      );
    } else if (rawCell === CellType.FALLOW) {
      baseGrid.setCell(x, y, CellType.FALLOW);
    } else if (rawCell === CellType.PRE_TREATED) {
      baseGrid.setCell(x, y, CellType.PRE_TREATED);
    } else {
      baseGrid.setCell(x, y, CellType.UNCOV_CROP);
      baseGrid.setCanopyHeightByIndex(i, ht.canopyTier);
    }

    scoutCells[i] = {
      ndvi: Number((dataset.ndvi[i] ?? 0.65).toFixed(2)),
      nitrogenDeficit: dataset.nitrogenDeficit[i] ?? 1,
      pestSeverity: dataset.pestSeverity[i] ?? 0,
      weedDensity: dataset.weedDensity[i] ?? 0,
      dtmMeters: ht.dtmMeters,
      dsmMeters: ht.dsmMeters,
      chmMeters: ht.chmMeters,
      tofRangeMeters: ht.tofRangeMeters,
      flightClearanceMeters: ht.flightClearanceMeters,
      heightClass: ht.heightClass,
      canopyHeight: ht.chmMeters,
      alreadySprayed: rawCell === CellType.PRE_TREATED,
      isCropPlant: isCrop,
    };
  }

  baseGrid.applyDockingHubs();
  if (!validateFieldConnectivity(baseGrid).isValid) {
    const midX = Math.floor(GRID_WIDTH / 2);
    const midY = Math.floor(GRID_HEIGHT / 2);
    for (let k = 0; k < GRID_WIDTH; k++) {
      if (baseGrid.getCell(k, midY) === CellType.OBSTACLE) baseGrid.setCell(k, midY, CellType.FALLOW);
      if (baseGrid.getCell(midX, k) === CellType.OBSTACLE) baseGrid.setCell(midX, k, CellType.FALLOW);
    }
    baseGrid.applyDockingHubs();
  }

  const scoutMap: FieldScoutMap = {
    profile: 'MIXED_ORCHARD_SCAN',
    seed: 1,
    cells: scoutCells,
  };

  const mode = chemicalMode ?? dataset.recommendedChemicalMode;
  const compileSummary = compileScoutMapToFieldGrid(baseGrid, scoutMap, mode, exclusionPolicy);
  const heightSummary = summarizeFieldHeights(scoutCells);

  return {
    dataset,
    baseGrid,
    scoutMap,
    compileSummary,
    operationalGrid: compileSummary.grid,
    heightSummary,
  };
}
