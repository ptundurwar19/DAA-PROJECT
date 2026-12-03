/**
 * External Farm Dataset Importer (JSON, CSV Telemetry Grid, ESRI ASCII Raster .asc).
 * Normalizes and resamples arbitrary spatial agricultural datasets onto the 40x40 simulation grid.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM dependencies.
 */

import { FieldGrid, SerializedField } from '../simulation/FieldGrid';
import { ELEVATION_LEVEL_METERS } from '../simulation/canopyHeight';
import {
  CellType,
  GRID_HEIGHT,
  GRID_WIDTH,
  ObstacleKind,
  TOTAL_CELLS,
  getDockPresetHubs,
} from '../simulation/types';
import { FarmDatasetRecord } from './datasetTypes';

function makeDefaultArrays() {
  return {
    cellTypes: new Array<number>(TOTAL_CELLS).fill(CellType.UNCOV_CROP),
    obstacleKinds: new Array<number>(TOTAL_CELLS).fill(ObstacleKind.NONE),
    dtmMeters: new Array<number>(TOTAL_CELLS).fill(0),
    dsmMeters: new Array<number>(TOTAL_CELLS).fill(0.95),
    ndvi: new Array<number>(TOTAL_CELLS).fill(0.65),
    nitrogenDeficit: new Array<number>(TOTAL_CELLS).fill(1),
    pestSeverity: new Array<number>(TOTAL_CELLS).fill(0),
    weedDensity: new Array<number>(TOTAL_CELLS).fill(0),
  };
}

function defaultDocks() {
  return getDockPresetHubs('CORNERS').map((h) => ({
    id: h.id,
    name: h.name,
    cx: h.centerCoordinates.x,
    cy: h.centerCoordinates.y,
  }));
}

/**
 * Parses either a FarmDatasetRecord JSON or an exported FieldGrid SerializedField JSON.
 */
export function parseFarmDatasetJson(
  jsonText: string,
  fallbackName = 'Imported JSON Farm'
): FarmDatasetRecord {
  const parsed = JSON.parse(jsonText) as Record<string, unknown>;
  const asDataset = parsed as Partial<FarmDatasetRecord>;
  const asSerialized = parsed as Partial<SerializedField>;

  if (
    Array.isArray(asDataset.cellTypes) &&
    Array.isArray(asDataset.dtmMeters) &&
    Array.isArray(asDataset.dsmMeters)
  ) {
    return {
      version: 1,
      id: asDataset.id ?? `imported-${Date.now()}`,
      name: asDataset.name ?? fallbackName,
      region: asDataset.region ?? 'Custom External Farm',
      cropType: asDataset.cropType ?? 'Mixed Crop',
      sourceReference: asDataset.sourceReference ?? 'User Imported JSON Dataset',
      description: asDataset.description ?? 'Imported multi-layer farm dataset.',
      recommendedChemicalMode: asDataset.recommendedChemicalMode ?? 'FERTILIZER',
      recommendedDockMode: asDataset.recommendedDockMode ?? 'CORNERS',
      cellSizeMeters: asDataset.cellSizeMeters ?? 5,
      docks: asDataset.docks && asDataset.docks.length > 0 ? asDataset.docks : defaultDocks(),
      cellTypes: asDataset.cellTypes,
      obstacleKinds: asDataset.obstacleKinds ?? new Array<number>(TOTAL_CELLS).fill(ObstacleKind.NONE),
      dtmMeters: asDataset.dtmMeters,
      dsmMeters: asDataset.dsmMeters,
      ndvi: asDataset.ndvi ?? new Array<number>(TOTAL_CELLS).fill(0.65),
      nitrogenDeficit: asDataset.nitrogenDeficit ?? new Array<number>(TOTAL_CELLS).fill(1),
      pestSeverity: asDataset.pestSeverity ?? new Array<number>(TOTAL_CELLS).fill(0),
      weedDensity: asDataset.weedDensity ?? new Array<number>(TOTAL_CELLS).fill(0),
    };
  }

  if (Array.isArray(asSerialized.data)) {
    const grid = FieldGrid.fromJSON(asSerialized as SerializedField);
    const arrays = makeDefaultArrays();
    for (let i = 0; i < TOTAL_CELLS; i++) {
      const c = grid.getCellByIndex(i);
      const dtm = grid.getElevationByIndex(i) * ELEVATION_LEVEL_METERS;
      const tier = grid.getCanopyHeightByIndex(i);
      const obsKind = grid.getObstacleKindByIndex(i);
      arrays.cellTypes[i] = c;
      arrays.obstacleKinds[i] = obsKind;
      arrays.dtmMeters[i] = dtm;
      arrays.dsmMeters[i] =
        c === CellType.OBSTACLE
          ? dtm + 3.6
          : c === CellType.FALLOW || c === CellType.DOCKING_HUB
          ? dtm
          : dtm + (tier === 2 ? 2.5 : tier === 1 ? 1.75 : 0.9);
      const prio = grid.getPriorityByIndex(i);
      const dose = grid.getDosageByIndex(i);
      arrays.pestSeverity[i] = prio >= 3 ? 3 : prio === 2 ? 2 : 0;
      arrays.nitrogenDeficit[i] = dose >= 2.0 ? 2 : dose <= 0.6 ? 0 : 1;
      arrays.ndvi[i] = prio >= 3 ? 0.34 : dose <= 0.6 ? 0.8 : 0.62;
    }
    return {
      version: 1,
      id: `imported-grid-${Date.now()}`,
      name: fallbackName,
      region: 'Imported FieldGrid JSON',
      cropType: 'Custom Crop',
      sourceReference: 'Imported SerializedField JSON',
      description: 'Converted from saved FieldGrid JSON.',
      recommendedChemicalMode: 'FERTILIZER',
      recommendedDockMode: grid.getDockHubs().length === 1 ? 'SINGLE_DOCK' : 'CORNERS',
      cellSizeMeters: 5,
      docks: grid.getDockHubs().map((h) => ({
        id: h.id,
        name: h.name,
        cx: h.centerCoordinates.x,
        cy: h.centerCoordinates.y,
      })),
      ...arrays,
    };
  }

  throw new Error('Unrecognized JSON dataset format.');
}

/**
 * Parses CSV farm sensor table with columns:
 * x,y,dtm,dsm,ndvi,nitrogen_deficit,pest_severity,weed_density,obstacle
 * (or headerless dense numeric matrix of elevation/CHM values).
 */
export function parseFarmDatasetCsv(
  csvText: string,
  name = 'Imported CSV Farm'
): FarmDatasetRecord {
  const lines = csvText
    .split(/\r?\n/)
    .map((l) => l.trim())
    .filter((l) => l.length > 0 && !l.startsWith('#'));
  if (lines.length === 0) throw new Error('Empty CSV file');

  const arrays = makeDefaultArrays();
  const firstCols = lines[0].split(',').map((s) => s.trim().toLowerCase());
  const hasHeader = firstCols.some((c) => /[a-z]/.test(c));

  if (hasHeader) {
    const colIdx = (aliases: string[]) =>
      firstCols.findIndex((c) => aliases.some((a) => c === a || c.includes(a)));
    const ix = colIdx(['x', 'col']);
    const iy = colIdx(['y', 'row']);
    const idtm = colIdx(['dtm', 'elev', 'terrain']);
    const idsm = colIdx(['dsm', 'surface']);
    const ichm = colIdx(['chm', 'height', 'canopy']);
    const indvi = colIdx(['ndvi']);
    const initro = colIdx(['nitrogen', 'ndef']);
    const ipest = colIdx(['pest', 'blight']);
    const iweed = colIdx(['weed']);
    const iobs = colIdx(['obs', 'obstacle', 'cell']);

    for (let r = 1; r < lines.length; r++) {
      const parts = lines[r].split(',').map((s) => s.trim());
      const x = ix >= 0 ? Math.round(Number(parts[ix])) : (r - 1) % GRID_WIDTH;
      const y = iy >= 0 ? Math.round(Number(parts[iy])) : Math.floor((r - 1) / GRID_WIDTH);
      if (x < 0 || x >= GRID_WIDTH || y < 0 || y >= GRID_HEIGHT) continue;
      const idx = y * GRID_WIDTH + x;
      const dtm = idtm >= 0 && Number.isFinite(Number(parts[idtm])) ? Number(parts[idtm]) : 0;
      const chm = ichm >= 0 && Number.isFinite(Number(parts[ichm])) ? Number(parts[ichm]) : 0.9;
      const dsm = idsm >= 0 && Number.isFinite(Number(parts[idsm])) ? Number(parts[idsm]) : dtm + chm;
      arrays.dtmMeters[idx] = dtm;
      arrays.dsmMeters[idx] = Math.max(dtm, dsm);
      if (indvi >= 0 && Number.isFinite(Number(parts[indvi]))) arrays.ndvi[idx] = Number(parts[indvi]);
      if (initro >= 0 && Number.isFinite(Number(parts[initro]))) arrays.nitrogenDeficit[idx] = Number(parts[initro]);
      if (ipest >= 0 && Number.isFinite(Number(parts[ipest]))) arrays.pestSeverity[idx] = Number(parts[ipest]);
      if (iweed >= 0 && Number.isFinite(Number(parts[iweed]))) arrays.weedDensity[idx] = Number(parts[iweed]);
      if (iobs >= 0) {
        const v = Number(parts[iobs]);
        if (v === 1) {
          arrays.cellTypes[idx] = CellType.OBSTACLE;
          arrays.obstacleKinds[idx] = ObstacleKind.INFRASTRUCTURE;
        } else if (v === 5 || v === -1) {
          arrays.cellTypes[idx] = CellType.FALLOW;
        }
      }
    }
  } else {
    // Dense numeric elevation/height matrix resampled onto 40x40
    const rows = lines.map((l) => l.split(/[,\s]+/).map(Number));
    const srcH = rows.length;
    const srcW = rows[0]?.length ?? 1;
    let minV = Number.POSITIVE_INFINITY;
    for (const row of rows) {
      for (const v of row) {
        if (Number.isFinite(v) && v < minV) minV = v;
      }
    }
    if (!Number.isFinite(minV)) minV = 0;

    for (let y = 0; y < GRID_HEIGHT; y++) {
      const sy = Math.min(srcH - 1, Math.floor((y / GRID_HEIGHT) * srcH));
      for (let x = 0; x < GRID_WIDTH; x++) {
        const sx = Math.min(srcW - 1, Math.floor((x / GRID_WIDTH) * srcW));
        const val = rows[sy]?.[sx];
        const rel = Number.isFinite(val) ? Math.max(0, val - minV) : 0;
        const idx = y * GRID_WIDTH + x;
        arrays.dtmMeters[idx] = Number(Math.min(9.0, rel).toFixed(2));
        arrays.dsmMeters[idx] = Number((arrays.dtmMeters[idx] + 0.95).toFixed(2));
      }
    }
  }

  return {
    version: 1,
    id: `csv-${Date.now()}`,
    name,
    region: 'Imported CSV Raster',
    cropType: 'CSV Crop Telemetry',
    sourceReference: 'Imported CSV Dataset',
    description: 'Parsed from external CSV spatial telemetry table.',
    recommendedChemicalMode: 'FERTILIZER',
    recommendedDockMode: 'CORNERS',
    cellSizeMeters: 5,
    docks: defaultDocks(),
    ...arrays,
  };
}

/**
 * Parses ESRI ASCII Grid (.asc) DEM/CHM raster and resamples it to 40x40.
 */
export function parseEsriAsciiGrid(
  ascText: string,
  name = 'Imported ASCII DEM Farm'
): FarmDatasetRecord {
  const tokens = ascText.trim().split(/\s+/);
  let ncols = 40;
  let nrows = 40;
  let nodata = -9999;
  let cursor = 0;

  while (cursor + 1 < tokens.length && /^[a-zA-Z_]+$/.test(tokens[cursor])) {
    const key = tokens[cursor].toLowerCase();
    const val = Number(tokens[cursor + 1]);
    if (key === 'ncols') ncols = Math.max(1, Math.round(val));
    else if (key === 'nrows') nrows = Math.max(1, Math.round(val));
    else if (key === 'nodata_value') nodata = val;
    cursor += 2;
  }

  const values: number[] = [];
  for (let i = cursor; i < tokens.length; i++) {
    const n = Number(tokens[i]);
    if (Number.isFinite(n)) values.push(n);
  }
  if (values.length === 0) throw new Error('No raster cell values found in ASCII grid');

  let minVal = Number.POSITIVE_INFINITY;
  let maxVal = Number.NEGATIVE_INFINITY;
  for (const v of values) {
    if (v === nodata) continue;
    if (v < minVal) minVal = v;
    if (v > maxVal) maxVal = v;
  }
  if (!Number.isFinite(minVal)) {
    minVal = 0;
    maxVal = 1;
  }
  const span = Math.max(1e-6, maxVal - minVal);
  const arrays = makeDefaultArrays();

  for (let y = 0; y < GRID_HEIGHT; y++) {
    const sy = Math.min(nrows - 1, Math.floor((y / GRID_HEIGHT) * nrows));
    for (let x = 0; x < GRID_WIDTH; x++) {
      const sx = Math.min(ncols - 1, Math.floor((x / GRID_WIDTH) * ncols));
      const raw = values[sy * ncols + sx] ?? minVal;
      const idx = y * GRID_WIDTH + x;
      if (raw === nodata) {
        arrays.cellTypes[idx] = CellType.FALLOW;
        arrays.dtmMeters[idx] = 0;
        arrays.dsmMeters[idx] = 0;
      } else {
        const normElev = ((raw - minVal) / span) * 7.5;
        arrays.dtmMeters[idx] = Number(normElev.toFixed(2));
        arrays.dsmMeters[idx] = Number((normElev + 0.9 + ((x + y) % 3) * 0.15).toFixed(2));
        arrays.nitrogenDeficit[idx] = normElev > 4.5 ? 2 : normElev < 1.5 ? 0 : 1;
      }
    }
  }

  return {
    version: 1,
    id: `asc-${Date.now()}`,
    name,
    region: 'Imported ESRI ASCII DEM',
    cropType: 'Terrain-Resampled Crop',
    sourceReference: 'Imported ESRI .asc Raster',
    description: `Resampled from ${ncols}×${nrows} ASCII DEM elevation raster.`,
    recommendedChemicalMode: 'FERTILIZER',
    recommendedDockMode: 'CORNERS',
    cellSizeMeters: 5,
    docks: defaultDocks(),
    ...arrays,
  };
}

export function parseExternalDatasetFile(filename: string, content: string): FarmDatasetRecord {
  const lower = filename.toLowerCase();
  const baseName = filename.replace(/\.[^.]+$/, '');
  if (lower.endsWith('.asc') || lower.endsWith('.grd')) {
    return parseEsriAsciiGrid(content, baseName);
  }
  if (lower.endsWith('.csv') || lower.endsWith('.txt')) {
    return parseFarmDatasetCsv(content, baseName);
  }
  return parseFarmDatasetJson(content, baseName);
}
