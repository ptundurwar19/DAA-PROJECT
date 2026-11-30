/**
 * Flat 1D Uint8Array 40x40 spatial agricultural grid.
 * Strict O(1) coordinate-to-index translation.
 * Memory efficiency: 1600 bytes contiguous allocation.
 * ZERO React or DOM dependencies.
 */

import {
  GRID_WIDTH,
  GRID_HEIGHT,
  TOTAL_CELLS,
  CellType,
  Coordinates,
  DockingHubConfig,
  FieldStatistics,
  DOCKING_HUBS,
  createHubFromCenter,
} from './types';

export class FieldGrid {
  public readonly width: number = GRID_WIDTH;
  public readonly height: number = GRID_HEIGHT;
  public readonly totalCells: number = TOTAL_CELLS;
  private readonly data: Uint8Array;
  private readonly priorityData: Uint8Array;
  private readonly demandData: Uint8Array;
  private dockHubs: DockingHubConfig[];

  constructor(
    existingBuffer?: Uint8Array,
    existingPriority?: Uint8Array,
    existingDemand?: Uint8Array,
    existingDocks?: readonly DockingHubConfig[]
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
      this.priorityData = existingPriority ? new Uint8Array(existingPriority) : new Uint8Array(TOTAL_CELLS).fill(1);
      this.demandData = existingDemand ? new Uint8Array(existingDemand) : new Uint8Array(TOTAL_CELLS).fill(1);
    } else {
      this.data = new Uint8Array(TOTAL_CELLS);
      this.priorityData = new Uint8Array(TOTAL_CELLS).fill(1);
      this.demandData = new Uint8Array(TOTAL_CELLS).fill(1);
    }
  }

  /**
   * Fast inline index translation: index = y * 40 + x
   */
  public getIndex(x: number, y: number): number {
    return y * this.width + x;
  }

  /**
   * Translates 1D index back to 2D coordinates
   */
  public getCoordinates(index: number): Coordinates {
    const x = index % this.width;
    const y = Math.floor(index / this.width);
    return { x, y };
  }

  /**
   * Bounded coordinate verification
   */
  public isInBounds(x: number, y: number): boolean {
    return x >= 0 && x < this.width && y >= 0 && y < this.height;
  }

  /**
   * Returns active 3x3 docking hubs on this grid
   */
  public getDockHubs(): readonly DockingHubConfig[] {
    return this.dockHubs;
  }

  /**
   * Replaces docking hub positions cleanly, restoring old pads to UNCOV_CROP and stamping new ones
   */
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

  /**
   * Relocates a single 3x3 docking hub to center (cx, cy) if it does not overlap another hub
   */
  public relocateDock(dockIndex: number, cx: number, cy: number): boolean {
    if (dockIndex < 0 || dockIndex >= this.dockHubs.length) return false;
    const clampedX = Math.max(1, Math.min(this.width - 2, Math.round(cx)));
    const clampedY = Math.max(1, Math.min(this.height - 2, Math.round(cy)));

    for (let i = 0; i < this.dockHubs.length; i++) {
      if (i === dockIndex) continue;
      const other = this.dockHubs[i].centerCoordinates;
      if (Math.abs(other.x - clampedX) <= 2 && Math.abs(other.y - clampedY) <= 2) {
        return false; // Prevent overlapping 3x3 pads
      }
    }

    const old = this.dockHubs[dockIndex];
    const nextHub = createHubFromCenter(old.id, old.name, clampedX, clampedY);
    const updated = this.dockHubs.map((h, idx) => (idx === dockIndex ? nextHub : h));
    this.setDockHubs(updated);
    return true;
  }

  /**
   * Checks whether the coordinate falls within any active 3x3 docking hub
   */
  public isDockZone(x: number, y: number): boolean {
    for (const hub of this.dockHubs) {
      if (
        x >= hub.startX &&
        x < hub.startX + hub.width &&
        y >= hub.startY &&
        y < hub.startY + hub.height
      ) {
        return true;
      }
    }
    return false;
  }

  /**
   * Reads cell type at (x, y). Returns OBSTACLE if out of bounds.
   */
  public getCell(x: number, y: number): CellType {
    if (!this.isInBounds(x, y)) {
      return CellType.OBSTACLE;
    }
    return this.data[this.getIndex(x, y)] as CellType;
  }

  /**
   * Reads cell type by 1D index
   */
  public getCellByIndex(index: number): CellType {
    if (index < 0 || index >= this.totalCells) {
      throw new RangeError(`Index ${index} out of bounds for FieldGrid`);
    }
    return this.data[index] as CellType;
  }

  /**
   * Writes cell type at (x, y) with bounds guarding
   */
  public setCell(x: number, y: number, value: CellType): void {
    if (this.isInBounds(x, y)) {
      this.data[this.getIndex(x, y)] = value;
    }
  }

  /**
   * Writes cell type by 1D index
   */
  public setCellByIndex(index: number, value: CellType): void {
    if (index >= 0 && index < this.totalCells) {
      this.data[index] = value;
    }
  }

  /**
   * Checks whether cell can be traversed by UAV (all cells except OBSTACLE)
   */
  public isTraversable(x: number, y: number): boolean {
    if (!this.isInBounds(x, y)) return false;
    return this.getCell(x, y) !== CellType.OBSTACLE;
  }

  /**
   * Stencils the four 3x3 Docking Hubs into the grid corners
   */
  public applyDockingHubs(): void {
    for (const hub of this.dockHubs) {
      for (let dy = 0; dy < hub.height; dy++) {
        for (let dx = 0; dx < hub.width; dx++) {
          const x = hub.startX + dx;
          const y = hub.startY + dy;
          this.setCell(x, y, CellType.DOCKING_HUB);
          const idx = this.getIndex(x, y);
          this.priorityData[idx] = 0;
          this.demandData[idx] = 0;
        }
      }
    }
  }

  /**
   * Returns valid 4-directional adjacent neighbors
   */
  public getNeighbors(x: number, y: number): Coordinates[] {
    const neighbors: Coordinates[] = [];
    const deltas: [number, number][] = [
      [0, -1], // North
      [1, 0],  // East
      [0, 1],  // South
      [-1, 0], // West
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

  /**
   * Computes comprehensive operational statistics across the 1600 cells
   */
  public getStatistics(): FieldStatistics {
    let uncoveredCrop = 0;
    let obstacles = 0;
    let dockingHubs = 0;
    let treatedCrop = 0;
    let flightTrails = 0;

    for (let i = 0; i < this.totalCells; i++) {
      const val = this.data[i];
      switch (val) {
        case CellType.UNCOV_CROP:
          uncoveredCrop++;
          break;
        case CellType.OBSTACLE:
          obstacles++;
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
      obstacles,
      obstaclePercent: (obstacles / total) * 100,
      dockingHubs,
      dockingHubsPercent: (dockingHubs / total) * 100,
      treatedCrop,
      flightTrails,
      traversableCells: traversable,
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
    return this.demandData[index] ?? 1;
  }

  public setDemandByIndex(index: number, val: number): void {
    if (index >= 0 && index < this.totalCells) {
      this.demandData[index] = val;
    }
  }

  /**
   * Direct access to underlying 1D Uint8Array (for zero-copy read/benchmarking)
   */
  public getRawData(): Uint8Array {
    return this.data;
  }

  /**
   * Returns an isolated copy of the underlying 1D Uint8Array
   */
  public cloneRawData(): Uint8Array {
    return new Uint8Array(this.data);
  }

  /**
   * Deep copy of the field grid
   */
  public clone(): FieldGrid {
    return new FieldGrid(this.data, this.priorityData, this.demandData, this.dockHubs);
  }

  /**
   * Resets entire field to UNCOV_CROP and re-applies docking hubs
   */
  public clear(): void {
    this.data.fill(CellType.UNCOV_CROP);
    this.priorityData.fill(1);
    this.demandData.fill(1);
    this.applyDockingHubs();
  }
}
