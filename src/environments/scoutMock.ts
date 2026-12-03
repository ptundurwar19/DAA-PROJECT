/**
 * Mocked Aerial Scout Mapping Pipeline & Agronomic Prescription Compiler.
 * Simulates pre-flight multispectral/NDVI + canopy/pest/weed scouting data
 * (used when no live mapping drone is connected) and compiles it into an
 * operational FieldGrid for FERTILIZER, PESTICIDE, or WEEDICIDE missions.
 * STRICT CONSTRAINT: Pure TypeScript; ZERO React/DOM.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import {
  DEFAULT_TOP_DOWN_SENSOR_CONFIG,
  ELEVATION_LEVEL_METERS,
  FieldHeightSummary,
  GROWTH_STAGE_META,
  computeSensorFieldRmse,
  estimateTopDownCellHeight,
  summarizeFieldHeights,
} from '../simulation/canopyHeight';
import { validateFieldConnectivity } from '../simulation/connectivity';
import { SeededRNG } from '../simulation/rng';
import { Heading } from '../simulation/plannerTypes';
import {
  CellType,
  ChemicalMode,
  ExclusionPolicy,
  FieldScoutMap,
  GRID_HEIGHT,
  GRID_WIDTH,
  GrowthStage,
  ObstacleKind,
  ScoutCellTelemetry,
  ScoutProfile,
  TOTAL_CELLS,
  TopDownSensorConfig,
} from '../simulation/types';

export interface ScoutCompileSummary {
  grid: FieldGrid;
  targetSprayCells: number;
  lightDoseCells: number;
  standardDoseCells: number;
  heavyDoseCells: number;
  protectedObstacles: number;
  preTreatedTransit: number;
  bufferedSafetyCells: number;
  totalChemicalLiters: number;
  uniformBaselineLiters: number;
  chemicalSavedPercent: number;
  heightSummary: FieldHeightSummary;
  sensorRmseMeters: number;
}

/**
 * Generates deterministic top-down aerial scout telemetry for a 40x40 field,
 * modeling LiDAR / RGB SfM Parallax / Day-0 DTM+ToF / Solar Shadow height measurement
 * and multi-stage crop growth progression (Day 0 -> Day 30 -> Day 60 -> Day 90).
 */
export function generateMockScoutMap(
  baseGrid: FieldGrid,
  seed: number,
  profile: ScoutProfile = 'NITROGEN_GRADIENT',
  sensorConfig: TopDownSensorConfig = DEFAULT_TOP_DOWN_SENSOR_CONFIG,
  growthStage: GrowthStage = 'DAY_60_MID_CANOPY'
): FieldScoutMap {
  const rng = new SeededRNG((seed ^ 0x517cc1b7) >>> 0);
  const cells: ScoutCellTelemetry[] = new Array(TOTAL_CELLS);
  const stageMeta = GROWTH_STAGE_META[growthStage];

  // Deterministic outbreak / weed / pre-sprayed cluster centers
  const clusterA = { x: rng.nextInt(8, 16), y: rng.nextInt(8, 16) };
  const clusterB = { x: rng.nextInt(22, 32), y: rng.nextInt(20, 32) };
  const clusterC = { x: rng.nextInt(10, 30), y: rng.nextInt(8, 30) };

  for (let y = 0; y < GRID_HEIGHT; y++) {
    for (let x = 0; x < GRID_WIDTH; x++) {
      const idx = y * GRID_WIDTH + x;
      const cell = baseGrid.getCellByIndex(idx);
      const isDock = baseGrid.isDockZone(x, y);
      const isPhysicalObs = cell === CellType.OBSTACLE && !baseGrid.isPreTreatedPlant(idx);
      const isFallow = cell === CellType.FALLOW;

      const dtmMeters = baseGrid.getElevationByIndex(idx) * ELEVATION_LEVEL_METERS;
      const existingCanopyTier = baseGrid.getCanopyHeightByIndex(idx);
      const signedNoise = (rng.next() - 0.5) * 2.0;

      if (isDock || isPhysicalObs) {
        const obsKind = baseGrid.getObstacleKindByIndex(idx);
        const obsRawHeight = isDock
          ? 0.0
          : obsKind === ObstacleKind.TERRAIN_ROCK
          ? 1.9
          : obsKind === ObstacleKind.INFRASTRUCTURE
          ? 4.2
          : 3.8;
        const ht = estimateTopDownCellHeight(
          dtmMeters,
          dtmMeters + obsRawHeight,
          false,
          sensorConfig,
          signedNoise * 0.5
        );
        cells[idx] = {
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
          groundTruthChmMeters: ht.groundTruthChmMeters,
          estimationErrorMeters: ht.estimationErrorMeters,
          sensorMethod: sensorConfig.method,
          lidarDeltaNs: ht.lidarDeltaNs,
          sfmDisparityPx: ht.sfmDisparityPx,
          shadowLengthMeters: ht.shadowLengthMeters,
          alreadySprayed: false,
          isCropPlant: false,
        };
        continue;
      }

      const dA = Math.hypot(x - clusterA.x, y - clusterA.y);
      const dB = Math.hypot(x - clusterB.x, y - clusterB.y);
      const dC = Math.hypot(x - clusterC.x, y - clusterC.y);
      const noise = rng.next();

      // Default healthy crop baseline
      let ndvi = 0.62 + (noise - 0.5) * 0.24;
      let nitrogenDeficit = 1;
      let pestSeverity = 0;
      let weedDensity = 0;
      let rawCanopyHeight = isFallow
        ? 0.12 + noise * 0.14
        : existingCanopyTier === 2
        ? 2.4 + noise * 0.5
        : existingCanopyTier === 1
        ? 1.65 + noise * 0.45
        : 0.8 + noise * 0.55;
      let alreadySprayed = false;
      let isCropPlant = !isFallow;

      if (profile === 'NITROGEN_GRADIENT') {
        // East-west soil fertility gradient + high-vigor healthy zone + pre-fertilized SW strip
        const grad = x / GRID_WIDTH;
        if (grad < 0.28 && y > 22) {
          alreadySprayed = true;
          ndvi = 0.84;
          nitrogenDeficit = 0;
        } else if (dA < 5.5 || dB < 5.0 || grad > 0.72) {
          ndvi = 0.34 + noise * 0.12;
          nitrogenDeficit = 2; // Severe N deficiency -> needs MORE fertilizer (2x/3x)
        } else if (dC < 6.0 || grad < 0.32) {
          ndvi = 0.76 + noise * 0.12;
          nitrogenDeficit = 0; // Vigorous -> needs LESS fertilizer (0.5x)
        }
        if (dA < 2.6) pestSeverity = 2;
      } else if (profile === 'BLIGHT_OUTBREAK') {
        // Most plants healthy; localized pest/blight outbreaks + previously sprayed buffer
        if (x >= 5 && x <= 11 && y >= 24 && y <= 33) {
          alreadySprayed = true;
          ndvi = 0.78;
        } else if (dA < 3.6 || dB < 3.8) {
          pestSeverity = 3;
          ndvi = 0.28 + noise * 0.1;
          nitrogenDeficit = 2;
        } else if (dA < 6.2 || dB < 6.2 || dC < 4.5) {
          pestSeverity = noise > 0.35 ? 2 : 1;
          ndvi = 0.45 + noise * 0.15;
        } else {
          nitrogenDeficit = noise > 0.6 ? 0 : 1;
        }
      } else if (profile === 'INTER_ROW_WEEDS') {
        // Alternating crop rows (even x) vs weed-prone inter-row tracks (odd x)
        const inFurrow = x % 2 === 1 && x > 3 && x < GRID_WIDTH - 4;
        if (inFurrow) {
          isCropPlant = false;
          rawCanopyHeight = 0.25;
          if (dA < 8.5 || dB < 8.5 || noise > 0.48) {
            weedDensity = dA < 4.5 || dB < 4.5 ? 2 : 1;
          }
          if (y >= 26 && y <= 34 && x <= 14) {
            alreadySprayed = true;
            weedDensity = 0;
          }
        } else {
          isCropPlant = !isFallow;
          ndvi = 0.74 + noise * 0.14;
          nitrogenDeficit = noise > 0.65 ? 0 : 1;
        }
      } else {
        // MIXED_ORCHARD_SCAN: tall mature windbreaks, mid-sized sprayable trees, pests, weeds, & N stress
        if (x >= 26 && x <= 34 && y >= 5 && y <= 13) {
          alreadySprayed = true;
          ndvi = 0.82;
          nitrogenDeficit = 0;
          rawCanopyHeight = 2.1;
        } else if (dA < 4.2) {
          pestSeverity = 3;
          nitrogenDeficit = 2;
          ndvi = 0.32;
          rawCanopyHeight = 2.0;
        } else if (dB < 5.0) {
          weedDensity = 2;
          isCropPlant = false;
          rawCanopyHeight = 0.28;
        } else if (noise > 0.92 && !baseGrid.isDockZone(x, y)) {
          rawCanopyHeight = 3.6; // Tall mature tree obstacle (>= 3.2m)
        } else if (noise > 0.65 && !isFallow) {
          rawCanopyHeight = 1.9 + noise * 0.7; // Mid-sized sprayable fruit tree (1.9..2.6m)
          nitrogenDeficit = 1;
        } else {
          nitrogenDeficit = noise > 0.6 ? 0 : 1;
        }
      }

      const scaledCanopyHeight = isFallow
        ? rawCanopyHeight
        : rawCanopyHeight >= 3.2
        ? rawCanopyHeight
        : Math.max(0.05, rawCanopyHeight * stageMeta.heightScale);
      const scaledNdvi = Math.max(0.12, Math.min(0.95, ndvi + stageMeta.ndviOffset));
      const ht = estimateTopDownCellHeight(
        dtmMeters,
        dtmMeters + scaledCanopyHeight,
        isCropPlant,
        sensorConfig,
        signedNoise
      );

      cells[idx] = {
        ndvi: Number(scaledNdvi.toFixed(2)),
        nitrogenDeficit,
        pestSeverity,
        weedDensity,
        dtmMeters: ht.dtmMeters,
        dsmMeters: ht.dsmMeters,
        chmMeters: ht.chmMeters,
        tofRangeMeters: ht.tofRangeMeters,
        flightClearanceMeters: ht.flightClearanceMeters,
        heightClass: ht.heightClass,
        canopyHeight: ht.chmMeters,
        groundTruthChmMeters: ht.groundTruthChmMeters,
        estimationErrorMeters: ht.estimationErrorMeters,
        sensorMethod: sensorConfig.method,
        lidarDeltaNs: ht.lidarDeltaNs,
        sfmDisparityPx: ht.sfmDisparityPx,
        shadowLengthMeters: ht.shadowLengthMeters,
        alreadySprayed,
        isCropPlant,
      };
    }
  }

  return {
    profile,
    seed,
    sensorMethod: sensorConfig.method,
    growthStage,
    sensorRmseMeters: computeSensorFieldRmse(cells),
    cells,
  };
}

/**
 * Compiles mocked scout scan data + chemical operation mode into an executable FieldGrid.
 * Protected crops (in weedicide), healthy non-targets (in pesticide), and already-sprayed plants
 * become OBSTACLE keep-out zones under STRICT_OBSTACLE, or PRE_TREATED under VALVE_OFF_TRANSIT.
 */
export function compileScoutMapToFieldGrid(
  baseGrid: FieldGrid,
  scoutMap: FieldScoutMap,
  chemicalMode: ChemicalMode,
  exclusionPolicy: ExclusionPolicy,
  driftBuffer?: { enabled: boolean; windDirection: Heading; windStrength: number }
): ScoutCompileSummary {
  const out = baseGrid.clone();
  const stageDoseScale = scoutMap.growthStage
    ? GROWTH_STAGE_META[scoutMap.growthStage].doseScale
    : 1.0;

  let targetSprayCells = 0;
  let lightDoseCells = 0;
  let standardDoseCells = 0;
  let heavyDoseCells = 0;
  let protectedObstacles = 0;
  let preTreatedTransit = 0;
  let bufferedSafetyCells = 0;
  let totalChemicalLiters = 0;
  let totalCandidatePlants = 0;

  for (let y = 0; y < GRID_HEIGHT; y++) {
    for (let x = 0; x < GRID_WIDTH; x++) {
      const idx = y * GRID_WIDTH + x;
      if (out.isDockZone(x, y)) continue;

      const s = scoutMap.cells[idx];
      out.setChmMetersByIndex(idx, s.chmMeters);
      out.setChmErrorByIndex(idx, s.estimationErrorMeters ?? 0);
      const wasPhysicalObstacle =
        baseGrid.getCellByIndex(idx) === CellType.OBSTACLE && !baseGrid.isPreTreatedPlant(idx);

      if (wasPhysicalObstacle || s.canopyHeight >= 3.2) {
        const obsKind = wasPhysicalObstacle
          ? baseGrid.getObstacleKindByIndex(idx)
          : ObstacleKind.TREE_CANOPY;
        out.setCell(x, y, CellType.OBSTACLE, obsKind);
        out.setPreTreatedMaskByIndex(idx, false);
        continue;
      }

      if (baseGrid.getCellByIndex(idx) === CellType.FALLOW && chemicalMode !== 'WEEDICIDE') {
        out.setCell(x, y, CellType.FALLOW);
        continue;
      }

      totalCandidatePlants++;

      const markProtectedOrSprayed = () => {
        if (exclusionPolicy === 'STRICT_OBSTACLE') {
          out.setCell(x, y, CellType.OBSTACLE, ObstacleKind.PROTECTED_PLANT);
          out.setPreTreatedMaskByIndex(idx, true);
          protectedObstacles++;
        } else {
          out.setCell(x, y, CellType.PRE_TREATED);
          out.setPreTreatedMaskByIndex(idx, true);
          preTreatedTransit++;
        }
      };

      if (s.alreadySprayed) {
        markProtectedOrSprayed();
        continue;
      }

      const canopyTier = s.canopyHeight >= 2.3 ? 2 : s.canopyHeight >= 1.45 ? 1 : 0;

      if (chemicalMode === 'FERTILIZER') {
        if (!s.isCropPlant) {
          out.setCell(x, y, CellType.FALLOW);
          continue;
        }
        if (s.nitrogenDeficit === 0 && s.ndvi >= 0.82) {
          markProtectedOrSprayed();
          continue;
        }
        out.setCell(x, y, CellType.UNCOV_CROP);
        out.setPreTreatedMaskByIndex(idx, false);
        out.setCanopyHeightByIndex(idx, canopyTier);
        let dose = canopyTier >= 2 ? 2.0 : canopyTier === 1 ? 1.5 : 1.0;
        let prio = canopyTier >= 1 ? 2 : 1;
        if (s.nitrogenDeficit >= 2) {
          dose = s.pestSeverity >= 2 ? 3.0 : Math.max(dose, 2.0);
          prio = s.pestSeverity >= 2 ? 3 : 2;
          heavyDoseCells++;
        } else if (s.nitrogenDeficit === 0 && canopyTier === 0) {
          dose = 0.5; // Healthy vigor -> needs less fertilizer
          prio = 1;
          lightDoseCells++;
        } else if (dose >= 1.8) {
          heavyDoseCells++;
        } else {
          standardDoseCells++;
        }
        out.setDosageByIndex(idx, Number(Math.max(0.5, Math.min(3.0, dose * stageDoseScale)).toFixed(1)));
        out.setPriorityByIndex(idx, prio);
        targetSprayCells++;
        totalChemicalLiters += out.getDosageByIndex(idx);
      } else if (chemicalMode === 'PESTICIDE') {
        if (!s.isCropPlant) {
          out.setCell(x, y, CellType.FALLOW);
          continue;
        }
        if (s.pestSeverity <= 0) {
          // Healthy plant does not need pesticide -> treat as obstacle or skip transit
          markProtectedOrSprayed();
          continue;
        }
        out.setCell(x, y, CellType.UNCOV_CROP);
        out.setPreTreatedMaskByIndex(idx, false);
        out.setCanopyHeightByIndex(idx, canopyTier);
        const baseDose = s.pestSeverity >= 3 ? 3.0 : s.pestSeverity === 2 ? 2.0 : 1.0;
        const dose = canopyTier >= 1 ? Math.max(baseDose, 1.5 + canopyTier * 0.5) : baseDose;
        const prio = s.pestSeverity >= 3 ? 3 : s.pestSeverity === 2 || canopyTier >= 1 ? 2 : 1;
        if (dose >= 2.0) heavyDoseCells++;
        else standardDoseCells++;
        out.setDosageByIndex(idx, Number(Math.max(0.5, Math.min(3.0, dose * stageDoseScale)).toFixed(1)));
        out.setPriorityByIndex(idx, prio);
        targetSprayCells++;
        totalChemicalLiters += out.getDosageByIndex(idx);
      } else {
        // WEEDICIDE: Spray ground weeds; both short crop plants and mid-sized trees become protected overfly/obstacles!
        if (s.isCropPlant && (s.weedDensity === 0 || canopyTier >= 1)) {
          markProtectedOrSprayed();
          continue;
        }
        if (s.weedDensity <= 0) {
          out.setCell(x, y, CellType.FALLOW);
          continue;
        }
        out.setCell(x, y, CellType.UNCOV_CROP);
        out.setPreTreatedMaskByIndex(idx, false);
        out.setCanopyHeightByIndex(idx, 0);
        const dose = s.weedDensity >= 2 ? 2.0 : 1.0;
        const prio = s.weedDensity >= 2 ? 3 : 2;
        if (dose >= 2.0) heavyDoseCells++;
        else standardDoseCells++;
        out.setDosageByIndex(idx, Number(Math.max(0.5, Math.min(3.0, dose * stageDoseScale)).toFixed(1)));
        out.setPriorityByIndex(idx, prio);
        targetSprayCells++;
        totalChemicalLiters += out.getDosageByIndex(idx);
      }
    }
  }

  // Protect 1-cell clearance ring around all 4 docks and repair graph connectivity if
  // protected-plant obstacles sealed off any dock or target cell.
  for (const h of out.getDockHubs()) {
    for (let dy = -2; dy <= 2; dy++) {
      for (let dx = -2; dx <= 2; dx++) {
        const cx = h.centerCoordinates.x + dx;
        const cy = h.centerCoordinates.y + dy;
        if (out.isInBounds(cx, cy) && !out.isDockZone(cx, cy)) {
          const cIdx = out.getIndex(cx, cy);
          if (out.getCellByIndex(cIdx) === CellType.OBSTACLE && out.isPreTreatedPlant(cIdx)) {
            out.setCell(cx, cy, CellType.PRE_TREATED);
          }
        }
      }
    }
  }
  out.applyDockingHubs();

  if (!validateFieldConnectivity(out).isValid) {
    // Open protected-plant obstacle corridors along main cross-axes / border tracks as high-alt transit
    const midX = Math.floor(GRID_WIDTH / 2);
    const midY = Math.floor(GRID_HEIGHT / 2);
    for (let i = 0; i < GRID_WIDTH; i++) {
      for (const [px, py] of [
        [i, midY],
        [midX, i],
        [i, 3],
        [i, GRID_HEIGHT - 4],
        [3, i],
        [GRID_WIDTH - 4, i],
      ]) {
        const idx = out.getIndex(px, py);
        if (out.getCellByIndex(idx) === CellType.OBSTACLE && out.isPreTreatedPlant(idx)) {
          out.setCell(px, py, CellType.PRE_TREATED);
        }
      }
    }
    // Fallback: convert any remaining unreachable protected-plant obstacle to PRE_TREATED
    if (!validateFieldConnectivity(out).isValid) {
      for (let i = 0; i < TOTAL_CELLS; i++) {
        if (out.getCellByIndex(i) === CellType.OBSTACLE && out.isPreTreatedPlant(i)) {
          const { x, y } = out.getCoordinates(i);
          out.setCell(x, y, CellType.PRE_TREATED);
        }
      }
    }
    out.applyDockingHubs();
  }

  // Optional Wind-Drift Safety Buffer: skip 1 cell downwind of NFZ / PROTECTED_PLANT / PRE_TREATED under strong wind
  if (driftBuffer?.enabled && driftBuffer.windStrength >= 0.28) {
    const deltas: [number, number][] = [
      [0, -1],
      [1, 0],
      [0, 1],
      [-1, 0],
    ];
    const [dx, dy] = deltas[driftBuffer.windDirection] ?? [1, 0];
    const toBuffer: number[] = [];
    for (let y = 0; y < GRID_HEIGHT; y++) {
      for (let x = 0; x < GRID_WIDTH; x++) {
        const idx = y * GRID_WIDTH + x;
        const cell = out.getCellByIndex(idx);
        const kind = out.getObstacleKindByIndex(idx);
        const isProtectedSource =
          (cell === CellType.OBSTACLE &&
            (kind === ObstacleKind.PROTECTED_PLANT || kind === ObstacleKind.NO_FLY_ZONE)) ||
          (cell === CellType.PRE_TREATED && out.isPreTreatedPlant(idx));
        if (isProtectedSource) {
          const bx = x + dx;
          const by = y + dy;
          if (out.isInBounds(bx, by) && !out.isDockZone(bx, by)) {
            const bIdx = out.getIndex(bx, by);
            if (out.getCellByIndex(bIdx) === CellType.UNCOV_CROP) {
              toBuffer.push(bIdx);
            }
          }
        }
      }
    }
    for (const bIdx of toBuffer) {
      if (out.getCellByIndex(bIdx) === CellType.UNCOV_CROP) {
        const prevDose = out.getDosageByIndex(bIdx);
        out.setCellByIndex(bIdx, CellType.PRE_TREATED);
        out.setPreTreatedMaskByIndex(bIdx, true);
        bufferedSafetyCells++;
        targetSprayCells = Math.max(0, targetSprayCells - 1);
        totalChemicalLiters = Math.max(0, totalChemicalLiters - prevDose);
      }
    }
  }

  const uniformBaselineLiters = Math.max(totalChemicalLiters, totalCandidatePlants * 1.0);
  const chemicalSavedPercent =
    uniformBaselineLiters > 0
      ? Math.max(0, ((uniformBaselineLiters - totalChemicalLiters) / uniformBaselineLiters) * 100)
      : 0;

  return {
    grid: out,
    targetSprayCells,
    lightDoseCells,
    standardDoseCells,
    heavyDoseCells,
    protectedObstacles,
    preTreatedTransit,
    bufferedSafetyCells,
    totalChemicalLiters: Number(totalChemicalLiters.toFixed(1)),
    uniformBaselineLiters,
    chemicalSavedPercent,
    heightSummary: summarizeFieldHeights(scoutMap.cells),
    sensorRmseMeters: scoutMap.sensorRmseMeters ?? computeSensorFieldRmse(scoutMap.cells),
  };
}
