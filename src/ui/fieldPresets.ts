import { FieldGrid, SerializedField } from '../simulation/FieldGrid';
import { CellType, GRID_HEIGHT, GRID_WIDTH, ObstacleKind } from '../simulation/types';

export interface SavedFieldPreset {
  id: string;
  name: string;
  updatedAt: number;
  payload: SerializedField;
}

export interface StarterFieldTemplate {
  id: string;
  name: string;
  description: string;
  build: () => FieldGrid;
}

const AUTOSAVE_KEY = 'agriswarm_autosave_field_v1';
const SAVED_PRESETS_KEY = 'agriswarm_saved_presets_v1';

export const STARTER_TEMPLATES: StarterFieldTemplate[] = [
  {
    id: 'SOLAR_FARM',
    name: 'Solar Farm',
    description: 'Solar panel arrays (Pylons) + inverter pad (NFZ) between crop alleys',
    build: () => {
      const g = new FieldGrid();
      g.clear();
      // Solar panel rows (Pylons)
      for (let y = 7; y <= 31; y += 6) {
        for (let x = 6; x <= 16; x++) {
          g.setCell(x, y, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
          g.setCell(x, y + 1, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
        }
        for (let x = 23; x <= 33; x++) {
          g.setCell(x, y, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
          g.setCell(x, y + 1, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
        }
      }
      // Central substation NFZ
      for (let y = 18; y <= 21; y++) {
        for (let x = 18; x <= 21; x++) {
          g.setCell(x, y, CellType.OBSTACLE, ObstacleKind.NO_FLY_ZONE);
        }
      }
      // Hotspots around perimeter
      for (let x = 8; x <= 14; x++) {
        const idx = g.getIndex(x, 10);
        g.setPriorityByIndex(idx, 3);
        g.setDosageByIndex(idx, 3.0);
      }
      g.applyDockingHubs();
      return g;
    },
  },
  {
    id: 'RIVER_BUFFER',
    name: 'River Buffer',
    description: 'Winding water no-fly channel + protected riparian plants & hotspots',
    build: () => {
      const g = new FieldGrid();
      g.clear();
      for (let x = 0; x < GRID_WIDTH; x++) {
        const cy = Math.round(20 + Math.sin(x * 0.22) * 5);
        // Leave crossing bridge gaps at x=10..11 and x=29..30
        const isBridge = (x >= 10 && x <= 11) || (x >= 29 && x <= 30);
        if (!isBridge && !g.isDockZone(x, cy)) {
          g.setCell(x, cy, CellType.OBSTACLE, ObstacleKind.NO_FLY_ZONE);
        }
        if (g.isInBounds(x, cy - 1) && !g.isDockZone(x, cy - 1) && !isBridge) {
          g.setCell(x, cy - 1, CellType.OBSTACLE, ObstacleKind.PROTECTED_PLANT);
        }
        if (g.isInBounds(x, cy + 1) && !g.isDockZone(x, cy + 1)) {
          g.setCell(x, cy + 1, CellType.FALLOW);
        }
      }
      for (let y = 8; y <= 13; y++) {
        for (let x = 22; x <= 27; x++) {
          const idx = g.getIndex(x, y);
          g.setPriorityByIndex(idx, 3);
          g.setDosageByIndex(idx, 3.0);
        }
      }
      g.applyDockingHubs();
      return g;
    },
  },
  {
    id: 'GREENHOUSE_BAYS',
    name: 'Greenhouse',
    description: 'Glasshouse bays (Pylons), shelterbelt trees & farm tracks',
    build: () => {
      const g = new FieldGrid();
      g.clear();
      // North-South tree shelterbelt on west & east flanks
      for (let y = 6; y <= 33; y++) {
        if (y % 7 !== 0) {
          g.setCell(5, y, CellType.OBSTACLE, ObstacleKind.TREE_CANOPY);
          g.setCell(34, y, CellType.OBSTACLE, ObstacleKind.TREE_CANOPY);
        }
      }
      // Greenhouse structure walls with service tracks
      for (let x = 9; x <= 30; x++) {
        if (x !== 19 && x !== 20) {
          g.setCell(x, 11, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
          g.setCell(x, 28, CellType.OBSTACLE, ObstacleKind.INFRASTRUCTURE);
        }
        g.setCell(x, 19, CellType.FALLOW);
      }
      for (let y = 14; y <= 17; y++) {
        for (let x = 12; x <= 16; x++) {
          const idx = g.getIndex(x, y);
          g.setPriorityByIndex(idx, 3);
          g.setDosageByIndex(idx, 2.5);
        }
      }
      g.applyDockingHubs();
      return g;
    },
  },
  {
    id: 'WINDBREAK_TERRACE',
    name: 'Windbreak Hill',
    description: 'Tree windbreaks, stone retaining walls & sloped high-dosage ridge',
    build: () => {
      const g = new FieldGrid();
      g.clear();
      for (let y = 0; y < GRID_HEIGHT; y++) {
        for (let x = 0; x < GRID_WIDTH; x++) {
          const d = Math.hypot(x - 20, y - 20);
          g.setElevation(x, y, Math.max(0, Math.min(4, Math.round(4 - d / 5))));
        }
      }
      for (let x = 6; x <= 33; x += 9) {
        for (let y = 6; y <= 33; y++) {
          if (y % 5 !== 0 && !g.isDockZone(x, y)) {
            g.setCell(x, y, CellType.OBSTACLE, ObstacleKind.TREE_CANOPY);
          }
        }
      }
      for (let x = 9; x <= 30; x++) {
        if (x % 6 !== 0) {
          g.setCell(x, 15, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
          g.setCell(x, 25, CellType.OBSTACLE, ObstacleKind.TERRAIN_ROCK);
        }
      }
      g.applyDockingHubs();
      return g;
    },
  },
];

export function saveAutosaveField(grid: FieldGrid): void {
  try {
    window.localStorage.setItem(AUTOSAVE_KEY, JSON.stringify(grid.toJSON()));
  } catch {
    // Ignore storage quota or SSR restrictions
  }
}

export function loadAutosaveField(): FieldGrid | null {
  try {
    const raw = window.localStorage.getItem(AUTOSAVE_KEY);
    if (!raw) return null;
    return FieldGrid.fromJSON(JSON.parse(raw) as SerializedField);
  } catch {
    return null;
  }
}

export function listSavedPresets(): SavedFieldPreset[] {
  try {
    const raw = window.localStorage.getItem(SAVED_PRESETS_KEY);
    if (!raw) return [];
    const parsed = JSON.parse(raw) as SavedFieldPreset[];
    return Array.isArray(parsed) ? parsed : [];
  } catch {
    return [];
  }
}

export function saveNamedPreset(name: string, grid: FieldGrid): SavedFieldPreset[] {
  const cleanName = name.trim() || `Field ${new Date().toLocaleTimeString()}`;
  const current = listSavedPresets();
  const next: SavedFieldPreset[] = [
    {
      id: `preset-${Date.now()}`,
      name: cleanName,
      updatedAt: Date.now(),
      payload: grid.toJSON(),
    },
    ...current.filter((p) => p.name !== cleanName),
  ].slice(0, 12);
  try {
    window.localStorage.setItem(SAVED_PRESETS_KEY, JSON.stringify(next));
  } catch {
    // Ignore quota errors
  }
  return next;
}

export function deleteSavedPreset(id: string): SavedFieldPreset[] {
  const next = listSavedPresets().filter((p) => p.id !== id);
  try {
    window.localStorage.setItem(SAVED_PRESETS_KEY, JSON.stringify(next));
  } catch {
    // Ignore quota errors
  }
  return next;
}
