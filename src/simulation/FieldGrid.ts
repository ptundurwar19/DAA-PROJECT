/**
 * Flat 1D Uint8Array 40x40 spatial agricultural grid.
 * Strict O(1) coordinate-to-index translation.
 * Stores crop/obstacle/pre-treated state, priority, fractional dosage (in tenths: 5=0.5x, 10=1x, 20=2x, 30=3x),
 * elevation (0..4), and pre-treated/protected-plant mask.
 * ZERO React or DOM dependencies.
 */

import {
  GRID_WIDTH,
  GRID_HEIGHT,
  TOTAL_CELLS,
  CellType,
  ObstacleKind,
  Coordinates,
  DockingHubConfig,
  FieldStatistics,
  DOCKING_HUBS,
  createHubFromCenter,
} from './types';

export interface SerializedField {
  version: 2 | 3;
  width: number;
  height: number;
  data: number[];
  priority: number[];
  demand: number[];
  dosageTenths?: number[];
  preTreatedMask?: number[];
  obstacleKinds?: number[];
  elevation: number[];
  canopyHeight?: number[];
  docks: { id: 'TL' | 'TR' | 'BL' | 'BR'; name: string; cx: number; cy: number }[];
}

export class FieldGrid {
  public readonly width: number = GRID_WIDTH;
  public readonly height: number = GRID_HEIGHT;
  public readonly totalCells: number = TOTAL_CELLS;
  private readonly data: Uint8Array;
  private readonly priorityData: Uint8Array;
  private readonly demandData: Uint8Array;
  private readonly dosageTenthsData: Uint8Array; // 5=0.5x, 10=1.0x, 20=2.0x, 30=3.0x
  private readonly preTreatedMaskData: Uint8Array; // 1 = already sprayed or protected plant (even if OBSTACLE)
  private readonly obstacleKindData: Uint8Array; // ObstacleKind enum per cell
  private readonly elevationData: Uint8Array;
  private readonly canopyHeightData: Uint8Array; // 0 = ground crop, 1 = mid shrub/sapling (~2m), 2 = mid orchard tree (~3m)
  private readonly chmMetersData: Float32Array;  // Continuous CHM = DSM - DTM in meters
  private readonly chmErrorData: Float32Array;   // Signed sensor error (measured - truth) in meters
  private dockHubs: DockingHubConfig[];

  constructor(
    existingBuffer?: Uint8Array,
    existingPriority?: Uint8Array,
    existingDemand?: Uint8Array,
    existingDocks?: readonly DockingHubConfig[],
    existingElevation?: Uint8Array,
    existingDosageTenths?: Uint8Array,
    existingPreTreatedMask?: Uint8Array,
    existingObstacleKinds?: Uint8Array,
    existingCanopyHeight?: Uint8Array,
    existingChmMeters?: Float32Array,
    existingChmError?: Float32Array
  ) {
    this.dockHubs = (existingDocks ?? DOCKING_HUBS).map((h) => ({
      ...h,
      centerCoordinates: { ...h.centerCoordinates },
    }));
    if (existingBuffer) {
      if (existingBuffer.length !== TOTAL_CELLS) {
        throw new Error(`Buffer length mismatch: expected ${TOTAL_CELLS}, got ${existingBuffer.length}`);
      }
      this.data = new Uint8Array(existingBuffer);
      this.priorityData = existingPriority
        ? new Uint8Array(existingPriority)
        : new Uint8Array(TOTAL_CELLS).fill(1);
      this.demandData = existingDemand
        ? new Uint8Array(existingDemand)
        : new Uint8Array(TOTAL_CELLS).fill(1);
      this.elevationData = existingElevation
        ? new Uint8Array(existingElevation)
        : new Uint8Array(TOTAL_CELLS).fill(0);
      this.canopyHeightData = existingCanopyHeight
        ? new Uint8Array(existingCanopyHeight)
        : new Uint8Array(TOTAL_CELLS).fill(0);
      this.chmMetersData = existingChmMeters
        ? new Float32Array(existingChmMeters)
        : new Float32Array(TOTAL_CELLS);
      if (!existingChmMeters) {
        for (let i = 0; i < TOTAL_CELLS; i++) {
          const t = this.canopyHeightData[i];
          this.chmMetersData[i] = t === 2 ? 2.5 : t === 1 ? 1.75 : this.data[i] === CellType.UNCOV_CROP ? 0.9 : 0;
        }
      }
      this.chmErrorData = existingChmError
        ? new Float32Array(existingChmError)
        : new Float32Array(TOTAL_CELLS);
      if (existingDosageTenths) {
        this.dosageTenthsData = new Uint8Array(existingDosageTenths);
      } else {
        this.dosageTenthsData = new Uint8Array(TOTAL_CELLS);
        for (let i = 0; i < TOTAL_CELLS; i++) {
          this.dosageTenthsData[i] = this.demandData[i] * 10;
        }
      }
      this.preTreatedMaskData = existingPreTreatedMask
        ? new Uint8Array(existingPreTreatedMask)
        : new Uint8Array(TOTAL_CELLS);
      if (existingObstacleKinds) {
        this.obstacleKindData = new Uint8Array(existingObstacleKinds);
      } else {
        this.obstacleKindData = new Uint8Array(TOTAL_CELLS);
        for (let i = 0; i < TOTAL_CELLS; i++) {
          if (this.data[i] === CellType.OBSTACLE) {
            this.obstacleKindData[i] =
              this.preTreatedMaskData[i] === 1
                ? ObstacleKind.PROTECTED_PLANT
                : ObstacleKind.INFRASTRUCTURE;
          }
        }
      }
    } else {
      this.data = new Uint8Array(TOTAL_CELLS);
      this.priorityData = new Uint8Array(TOTAL_CELLS).fill(1);
      this.demandData = new Uint8Array(TOTAL_CELLS).fill(1);
      this.dosageTenthsData = new Uint8Array(TOTAL_CELLS).fill(10);
      this.preTreatedMaskData = new Uint8Array(TOTAL_CELLS);
      this.obstacleKindData = new Uint8Array(TOTAL_CELLS);
      this.elevationData = new Uint8Array(TOTAL_CELLS).fill(0);
      this.canopyHeightData = new Uint8Array(TOTAL_CELLS).fill(0);
      this.chmMetersData = new Float32Array(TOTAL_CELLS);
      this.chmErrorData = new Float32Array(TOTAL_CELLS);
    }
  }

  public getIndex(x: number, y: number): number {
    return y * this.width + x;
  }

  public getCoordinates(index: number): Coordinates {
    const x = index % this.width;
    const y = Math.floor(index / this.width);
    return { x, y };
  }

  public isInBounds(x: number, y: number): boolean {
    return x >= 0 && x < this.width && y >= 0 && y < this.height;
  }

  public getDockHubs(): readonly DockingHubConfig[] {
    return this.dockHubs;
  }

  public setDockHubs(hubs: readonly DockingHubConfig[]): void {
    for (const oldHub of this.dockHubs) {
      for (let dy = 0; dy < oldHub.height; dy++) {
        for (let dx = 0; dx < oldHub.width; dx++) {
          const x = oldHub.startX + dx;
          const y = oldHub.startY + dy;
          if (this.getCell(x, y) === CellType.DOCKING_HUB) {
            this.setCell(x, y, CellType.UNCOV_CROP);
            const idx = this.getIndex(x, y);
            this.priorityData[idx] = 1;
            this.demandData[idx] = 1;
            this.dosageTenthsData[idx] = 10;
            this.preTreatedMaskData[idx] = 0;
            this.obstacleKindData[idx] = ObstacleKind.NONE;
          }
        }
      }
    }
    this.dockHubs = hubs.map((h) => ({
      ...h,
      centerCoordinates: { ...h.centerCoordinates },
    }));
    this.applyDockingHubs();
  }

  public isDockPositionValid(dockIndex: number, cx: number, cy: number): boolean {
    if (dockIndex < 0 || dockIndex >= this.dockHubs.length) return false;
    const clampedX = Math.max(1, Math.min(this.width - 2, Math.round(cx)));
    const clampedY = Math.max(1, Math.min(this.height - 2, Math.round(cy)));
    for (let i = 0; i < this.dockHubs.length; i++) {
      if (i === dockIndex) continue;
      const other = this.dockHubs[i].centerCoordinates;
      if (Math.abs(other.x - clampedX) <= 2 && Math.abs(other.y - clampedY) <= 2) {
        return false;
      }
    }
    return true;
  }

  public relocateDock(dockIndex: number, cx: number, cy: number): boolean {
    if (!this.isDockPositionValid(dockIndex, cx, cy)) return false;
    const clampedX = Math.max(1, Math.min(this.width - 2, Math.round(cx)));
    const clampedY = Math.max(1, Math.min(this.height - 2, Math.round(cy)));

    const old = this.dockHubs[dockIndex];
    const nextHub = createHubFromCenter(old.id, old.name, clampedX, clampedY);
    const updated = this.dockHubs.map((h, idx) => (idx === dockIndex ? nextHub : h));
    this.setDockHubs(updated);
    return true;
  }

  public getDockIndexAt(x: number, y: number): number {
    for (let i = 0; i < this.dockHubs.length; i++) {
      const hub = this.dockHubs[i];
      if (
        x >= hub.startX &&
        x < hub.startX + hub.width &&
        y >= hub.startY &&
        y < hub.startY + hub.height
      ) {
        return i;
      }
    }
    return -1;
  }

  public isDockZone(x: number, y: number): boolean {
    return this.getDockIndexAt(x, y) !== -1;
  }

  public getCell(x: number, y: number): CellType {
    if (!this.isInBounds(x, y)) {
      return CellType.OBSTACLE;
    }
    return this.data[this.getIndex(x, y)] as CellType;
  }

  public getCellByIndex(index: number): CellType {
    if (index < 0 || index >= this.totalCells) {
      throw new RangeError(`Index ${index} out of bounds for FieldGrid`);
    }
    return this.data[index] as CellType;
  }

  public setCell(x: number, y: number, value: CellType, obstacleKind?: ObstacleKind): void {
    if (this.isInBounds(x, y)) {
      const idx = this.getIndex(x, y);
      this.data[idx] = value;
      if (
        value === CellType.FALLOW ||
        value === CellType.OBSTACLE ||
        value === CellType.DOCKING_HUB ||
        value === CellType.PRE_TREATED
      ) {
        this.priorityData[idx] = 0;
        this.demandData[idx] = 0;
        this.dosageTenthsData[idx] = 0;
        this.canopyHeightData[idx] = 0;
        if (value === CellType.OBSTACLE) {
          if (obstacleKind !== undefined) {
            this.obstacleKindData[idx] = obstacleKind;
            this.preTreatedMaskData[idx] = obstacleKind === ObstacleKind.PROTECTED_PLANT ? 1 : 0;
          } else if (this.obstacleKindData[idx] === ObstacleKind.NONE) {
            this.obstacleKindData[idx] =
              this.preTreatedMaskData[idx] === 1
                ? ObstacleKind.PROTECTED_PLANT
                : ObstacleKind.NO_FLY_ZONE;
          }
        } else {
          this.obstacleKindData[idx] = ObstacleKind.NONE;
          if (value === CellType.PRE_TREATED) {
            this.preTreatedMaskData[idx] = 1;
          } else {
            this.preTreatedMaskData[idx] = 0;
          }
        }
      } else if (value === CellType.UNCOV_CROP) {
        this.preTreatedMaskData[idx] = 0;
        this.obstacleKindData[idx] = ObstacleKind.NONE;
        if (this.dosageTenthsData[idx] === 0) {
          this.priorityData[idx] = 1;
          this.demandData[idx] = 1;
          this.dosageTenthsData[idx] = 10;
        }
      } else {
        this.obstacleKindData[idx] = ObstacleKind.NONE;
      }
    }
  }

  public setCellByIndex(index: number, value: CellType): void {
    if (index >= 0 && index < this.totalCells) {
      this.data[index] = value;
      if (value !== CellType.OBSTACLE) {
        this.obstacleKindData[index] = ObstacleKind.NONE;
      }
      if (
        value === CellType.FALLOW ||
        value === CellType.DOCKING_HUB ||
        value === CellType.PRE_TREATED
      ) {
        this.priorityData[index] = 0;
        this.demandData[index] = 0;
        this.dosageTenthsData[index] = 0;
        this.canopyHeightData[index] = 0;
        this.preTreatedMaskData[index] = value === CellType.PRE_TREATED ? 1 : 0;
      } else if (value === CellType.OBSTACLE) {
        this.canopyHeightData[index] = 0;
      } else if (value === CellType.UNCOV_CROP) {
        this.preTreatedMaskData[index] = 0;
        if (this.dosageTenthsData[index] === 0) {
          this.priorityData[index] = 1;
          this.demandData[index] = 1;
          this.dosageTenthsData[index] = 10;
        }
      }
    }
  }

  public isTraversable(x: number, y: number): boolean {
    if (!this.isInBounds(x, y)) return false;
    return this.getCell(x, y) !== CellType.OBSTACLE;
  }

  public applyDockingHubs(): void {
    for (const hub of this.dockHubs) {
      for (let dy = 0; dy < hub.height; dy++) {
        for (let dx = 0; dx < hub.width; dx++) {
          const x = hub.startX + dx;
          const y = hub.startY + dy;
          const idx = this.getIndex(x, y);
          this.data[idx] = CellType.DOCKING_HUB;
          this.priorityData[idx] = 0;
          this.demandData[idx] = 0;
          this.dosageTenthsData[idx] = 0;
          this.preTreatedMaskData[idx] = 0;
          this.obstacleKindData[idx] = ObstacleKind.NONE;
          this.canopyHeightData[idx] = 0;
        }
      }
    }
  }

  public getNeighbors(x: number, y: number): Coordinates[] {
    const neighbors: Coordinates[] = [];
    const deltas: [number, number][] = [
      [0, -1],
      [1, 0],
      [0, 1],
      [-1, 0],
    ];

    for (const [dx, dy] of deltas) {
      const nx = x + dx;
      const ny = y + dy;
      if (this.isInBounds(nx, ny)) {
        neighbors.push({ x: nx, y: ny });
      }
    }

    return neighbors;
  }

  public getStatistics(): FieldStatistics {
    let uncoveredCrop = 0;
    let fallowCells = 0;
    let preTreatedCells = 0;
    let protectedPlantObstacles = 0;
    let obstacles = 0;
    let dockingHubs = 0;
    let treatedCrop = 0;
    let flightTrails = 0;
    let hotspotCells = 0;
    let denseCanopyCells = 0;
    let midCanopyCells = 0;
    let lightDoseCells = 0;
    let totalSprayDemand = 0;
    let maxElevation = 0;
    let elevSum = 0;

    for (let i = 0; i < this.totalCells; i++) {
      const val = this.data[i];
      const elev = this.elevationData[i];
      if (elev > maxElevation) maxElevation = elev;
      elevSum += elev;

      switch (val) {
        case CellType.UNCOV_CROP: {
          uncoveredCrop++;
          const dose = this.getDosageByIndex(i);
          totalSprayDemand += dose;
          if (this.canopyHeightData[i] > 0) midCanopyCells++;
          if (this.priorityData[i] >= 3 || dose >= 2.5) hotspotCells++;
          else if (dose >= 1.5) denseCanopyCells++;
          else if (dose < 0.9) lightDoseCells++;
          break;
        }
        case CellType.FALLOW:
          fallowCells++;
          break;
        case CellType.PRE_TREATED:
          preTreatedCells++;
          break;
        case CellType.OBSTACLE:
          obstacles++;
          if (this.preTreatedMaskData[i] === 1) protectedPlantObstacles++;
          break;
        case CellType.DOCKING_HUB:
          dockingHubs++;
          break;
        case CellType.TREATED_CROP:
          treatedCrop++;
          break;
        case CellType.FLIGHT_TRAIL:
          flightTrails++;
          break;
      }
    }

    const total = this.totalCells;
    const traversable = total - obstacles;

    return {
      totalCells: total,
      uncoveredCrop,
      uncoveredCropPercent: (uncoveredCrop / total) * 100,
      fallowCells,
      preTreatedCells,
      protectedPlantObstacles,
      obstacles,
      obstaclePercent: (obstacles / total) * 100,
      dockingHubs,
      dockingHubsPercent: (dockingHubs / total) * 100,
      treatedCrop,
      flightTrails,
      traversableCells: traversable,
      hotspotCells,
      denseCanopyCells,
      midCanopyCells,
      lightDoseCells,
      totalSprayDemand,
      maxElevation,
      avgElevation: elevSum / total,
    };
  }

  public getPriorityByIndex(index: number): number {
    return this.priorityData[index] ?? 1;
  }

  public setPriorityByIndex(index: number, val: number): void {
    if (index >= 0 && index < this.totalCells) {
      this.priorityData[index] = val;
    }
  }

  public getDemandByIndex(index: number): number {
    return this.getDosageByIndex(index);
  }

  public setDemandByIndex(index: number, val: number): void {
    if (index >= 0 && index < this.totalCells) {
      this.demandData[index] = Math.max(0, Math.round(val));
      this.dosageTenthsData[index] = Math.max(0, Math.min(255, Math.round(val * 10)));
    }
  }

  public getDosage(x: number, y: number): number {
    if (!this.isInBounds(x, y)) return 0;
    return this.getDosageByIndex(this.getIndex(x, y));
  }

  public getDosageByIndex(index: number): number {
    const tenths = this.dosageTenthsData[index];
    if (tenths !== undefined && tenths > 0) return tenths / 10;
    return this.demandData[index] ?? 1;
  }

  public getDosageTenthsByIndex(index: number): number {
    return this.dosageTenthsData[index] ?? 10;
  }

  public setDosage(x: number, y: number, rate: number): void {
    if (this.isInBounds(x, y)) {
      this.setDosageByIndex(this.getIndex(x, y), rate);
    }
  }

  public setDosageByIndex(index: number, rate: number): void {
    if (index >= 0 && index < this.totalCells) {
      const clampedTenths = Math.max(0, Math.min(50, Math.round(rate * 10)));
      this.dosageTenthsData[index] = clampedTenths;
      this.demandData[index] = Math.max(0, Math.round(clampedTenths / 10));
    }
  }

  public isPreTreatedPlant(index: number): boolean {
    return this.preTreatedMaskData[index] === 1;
  }

  public setPreTreatedMaskByIndex(index: number, flag: boolean): void {
    if (index >= 0 && index < this.totalCells) {
      this.preTreatedMaskData[index] = flag ? 1 : 0;
      if (flag && this.data[index] === CellType.OBSTACLE) {
        this.obstacleKindData[index] = ObstacleKind.PROTECTED_PLANT;
      } else if (!flag && this.obstacleKindData[index] === ObstacleKind.PROTECTED_PLANT) {
        this.obstacleKindData[index] =
          this.data[index] === CellType.OBSTACLE ? ObstacleKind.NO_FLY_ZONE : ObstacleKind.NONE;
      }
    }
  }

  public getObstacleKind(x: number, y: number): ObstacleKind {
    if (!this.isInBounds(x, y)) return ObstacleKind.NONE;
    return this.getObstacleKindByIndex(this.getIndex(x, y));
  }

  public getObstacleKindByIndex(index: number): ObstacleKind {
    if (this.data[index] !== CellType.OBSTACLE) return ObstacleKind.NONE;
    if (this.preTreatedMaskData[index] === 1) return ObstacleKind.PROTECTED_PLANT;
    const raw = this.obstacleKindData[index] as ObstacleKind;
    return raw === ObstacleKind.NONE ? ObstacleKind.NO_FLY_ZONE : raw;
  }

  public setObstacleKindByIndex(index: number, kind: ObstacleKind): void {
    if (index >= 0 && index < this.totalCells) {
      this.obstacleKindData[index] = kind;
      if (kind === ObstacleKind.PROTECTED_PLANT) {
        this.preTreatedMaskData[index] = 1;
      } else {
        this.preTreatedMaskData[index] = 0;
      }
    }
  }

  public getElevation(x: number, y: number): number {
    if (!this.isInBounds(x, y)) return 0;
    return this.elevationData[this.getIndex(x, y)] ?? 0;
  }

  public getElevationByIndex(index: number): number {
    return this.elevationData[index] ?? 0;
  }

  public setElevation(x: number, y: number, elev: number): void {
    if (this.isInBounds(x, y)) {
      this.elevationData[this.getIndex(x, y)] = Math.max(0, Math.min(4, Math.round(elev)));
    }
  }

  public setElevationByIndex(index: number, elev: number): void {
    if (index >= 0 && index < this.totalCells) {
      this.elevationData[index] = Math.max(0, Math.min(4, Math.round(elev)));
    }
  }

  /** Sprayable mid-sized canopy tier: 0 = ground crop, 1 = shrub/sapling (~2m), 2 = mid-sized tree (~3m) */
  public getCanopyHeight(x: number, y: number): number {
    if (!this.isInBounds(x, y)) return 0;
    return this.canopyHeightData[this.getIndex(x, y)] ?? 0;
  }

  public getCanopyHeightByIndex(index: number): number {
    return this.canopyHeightData[index] ?? 0;
  }

  public setCanopyHeight(x: number, y: number, tier: number): void {
    if (this.isInBounds(x, y)) {
      this.setCanopyHeightByIndex(this.getIndex(x, y), tier);
    }
  }

  public setCanopyHeightByIndex(index: number, tier: number): void {
    if (index >= 0 && index < this.totalCells) {
      this.canopyHeightData[index] = Math.max(0, Math.min(2, Math.round(tier)));
      if (this.chmMetersData[index] === 0 && tier > 0) {
        this.chmMetersData[index] = tier === 2 ? 2.5 : 1.75;
      }
    }
  }

  public getChmMetersByIndex(index: number): number {
    return this.chmMetersData[index] ?? 0;
  }

  public setChmMetersByIndex(index: number, meters: number): void {
    if (index >= 0 && index < this.totalCells) {
      this.chmMetersData[index] = Math.max(0, meters);
    }
  }

  public getChmErrorByIndex(index: number): number {
    return this.chmErrorData[index] ?? 0;
  }

  public setChmErrorByIndex(index: number, errMeters: number): void {
    if (index >= 0 && index < this.totalCells) {
      this.chmErrorData[index] = errMeters;
    }
  }

  /** Effective UAV flight altitude level combining ground terrain + sprayable canopy height */
  public getFlightElevation(x: number, y: number): number {
    if (!this.isInBounds(x, y)) return 0;
    const idx = this.getIndex(x, y);
    return (this.elevationData[idx] ?? 0) + (this.canopyHeightData[idx] ?? 0);
  }

  public getFlightElevationByIndex(index: number): number {
    return (this.elevationData[index] ?? 0) + (this.canopyHeightData[index] ?? 0);
  }

  public getRawData(): Uint8Array {
    return this.data;
  }

  public cloneRawData(): Uint8Array {
    return new Uint8Array(this.data);
  }

  public clone(): FieldGrid {
    return new FieldGrid(
      this.data,
      this.priorityData,
      this.demandData,
      this.dockHubs,
      this.elevationData,
      this.dosageTenthsData,
      this.preTreatedMaskData,
      this.obstacleKindData,
      this.canopyHeightData,
      this.chmMetersData,
      this.chmErrorData
    );
  }

  /**
   * Returns a mission-ready grid applying height-clearance overfly rules:
   * - STRICT: all OBSTACLE cells remain hard keep-outs.
   * - OVERFLY_LOW: PROTECTED_PLANT and TERRAIN_ROCK become PRE_TREATED high-altitude
   *   valve-off transit cells with +1 elevation climb penalty, while NFZ/Tree/Pylon stay keep-outs.
   */
  public withFlightRule(rule: 'STRICT' | 'OVERFLY_LOW'): FieldGrid {
    if (rule === 'STRICT') return this;
    const out = this.clone();
    for (let i = 0; i < this.totalCells; i++) {
      if (out.data[i] === CellType.OBSTACLE) {
        const kind = out.getObstacleKindByIndex(i);
        if (kind === ObstacleKind.PROTECTED_PLANT || kind === ObstacleKind.TERRAIN_ROCK) {
          out.data[i] = CellType.PRE_TREATED;
          out.obstacleKindData[i] = ObstacleKind.NONE;
          out.preTreatedMaskData[i] = 1;
          out.elevationData[i] = Math.min(4, out.elevationData[i] + 1);
        }
      }
    }
    return out;
  }

  public clear(): void {
    this.data.fill(CellType.UNCOV_CROP);
    this.priorityData.fill(1);
    this.demandData.fill(1);
    this.dosageTenthsData.fill(10);
    this.preTreatedMaskData.fill(0);
    this.obstacleKindData.fill(ObstacleKind.NONE);
    this.elevationData.fill(0);
    this.canopyHeightData.fill(0);
    this.chmMetersData.fill(0);
    this.chmErrorData.fill(0);
    this.applyDockingHubs();
  }

  public toJSON(): SerializedField {
    return {
      version: 3,
      width: this.width,
      height: this.height,
      data: Array.from(this.data),
      priority: Array.from(this.priorityData),
      demand: Array.from(this.demandData),
      dosageTenths: Array.from(this.dosageTenthsData),
      preTreatedMask: Array.from(this.preTreatedMaskData),
      obstacleKinds: Array.from(this.obstacleKindData),
      elevation: Array.from(this.elevationData),
      canopyHeight: Array.from(this.canopyHeightData),
      docks: this.dockHubs.map((h) => ({
        id: h.id,
        name: h.name,
        cx: h.centerCoordinates.x,
        cy: h.centerCoordinates.y,
      })),
    };
  }

  public static fromJSON(obj: SerializedField): FieldGrid {
    if (
      !obj ||
      obj.width !== GRID_WIDTH ||
      obj.height !== GRID_HEIGHT ||
      !Array.isArray(obj.data) ||
      obj.data.length !== TOTAL_CELLS
    ) {
      throw new Error('Invalid serialized 40x40 FieldGrid payload');
    }
    const docks =
      Array.isArray(obj.docks) && obj.docks.length >= 1 && obj.docks.length <= 4
        ? obj.docks.map((d) => createHubFromCenter(d.id, d.name, d.cx, d.cy))
        : undefined;
    return new FieldGrid(
      Uint8Array.from(obj.data),
      Array.isArray(obj.priority) ? Uint8Array.from(obj.priority) : undefined,
      Array.isArray(obj.demand) ? Uint8Array.from(obj.demand) : undefined,
      docks,
      Array.isArray(obj.elevation) ? Uint8Array.from(obj.elevation) : undefined,
      Array.isArray(obj.dosageTenths) ? Uint8Array.from(obj.dosageTenths) : undefined,
      Array.isArray(obj.preTreatedMask) ? Uint8Array.from(obj.preTreatedMask) : undefined,
      Array.isArray(obj.obstacleKinds) ? Uint8Array.from(obj.obstacleKinds) : undefined,
      Array.isArray(obj.canopyHeight) ? Uint8Array.from(obj.canopyHeight) : undefined
    );
  }
}
