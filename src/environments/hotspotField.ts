/**
 * Deterministic Pest / Blight Hotspot Overlay Generator.
 * Matches cpp/include/grid.hpp stampHotspots bit-for-bit.
 */

import { FieldGrid } from '../simulation/FieldGrid';
import { CellType } from '../simulation/types';
import { SeededRNG } from '../simulation/rng';

export function stampPestHotspots(
  grid: FieldGrid,
  seed: number,
  clusterCount = 4
): void {
  const rng = new SeededRNG((seed ^ 0x9e3779b9) >>> 0);
  for (let c = 0; c < clusterCount; c++) {
    const cx = rng.nextInt(6, grid.width - 7);
    const cy = rng.nextInt(6, grid.height - 7);
    for (let dy = -2; dy <= 2; dy++) {
      for (let dx = -2; dx <= 2; dx++) {
        if (dx * dx + dy * dy <= 5) {
          const x = cx + dx;
          const y = cy + dy;
          if (grid.isInBounds(x, y) && grid.getCell(x, y) === CellType.UNCOV_CROP) {
            const idx = grid.getIndex(x, y);
            grid.setPriorityByIndex(idx, 3);
            grid.setDemandByIndex(idx, 2);
          }
        }
      }
    }
  }
}
