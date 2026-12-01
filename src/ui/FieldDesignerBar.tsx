import React, { useRef, useState } from 'react';
import { ObstacleFlightRule } from '../simulation/types';
import { SavedFieldPreset, STARTER_TEMPLATES } from './fieldPresets';
import {
  Sprout,
  Flame,
  Ban,
  Mountain,
  ArrowDownToLine,
  Route,
  Layers,
  Eraser,
  Download,
  Upload,
  ShieldCheck,
  Trash2,
  Undo2,
  Redo2,
  MousePointer,
  Minus,
  Square,
  Grid2x2,
  BoxSelect,
  Trees,
  RadioTower,
  Hexagon,
  MapPin,
  Bookmark,
  Save,
  PlaneTakeoff,
  X,
} from 'lucide-react';

export type ToolMode = 'SELECT' | 'PAINT';

export type DesignerBrush =
  | 'OBS_NFZ'
  | 'OBS_TREE'
  | 'OBS_PYLON'
  | 'OBS_ROCK'
  | 'PRE_TREATED'
  | 'CLEAR_ALL'
  | 'CROP_LOW'
  | 'CROP'
  | 'MID_TREE'
  | 'DENSE_VRA'
  | 'HOTSPOT'
  | 'FALLOW'
  | 'ELEV_UP'
  | 'ELEV_DOWN';

export type BrushShape = '1x1' | '3x3' | '5x5' | 'LINE' | 'BOX';

export interface BrushMeta {
  id: DesignerBrush;
  group: 'OBSTACLE' | 'CROP';
  label: string;
  hotkey?: string;
  dotColor?: string;
  hint: string;
  activeClass: string;
  icon: React.ReactNode;
}

export const DESIGNER_BRUSHES: BrushMeta[] = [
  // Obstacles (distinct colors)
  {
    id: 'OBS_NFZ',
    group: 'OBSTACLE',
    label: 'NFZ',
    hotkey: 'A',
    dotColor: '#ef4444',
    hint: 'No-Fly Zone (Red hazard keep-out) — Hotkey: A',
    activeClass: 'text-red-200 border-red-500/70 bg-red-500/25',
    icon: <Ban className="w-3 h-3 text-red-400" />,
  },
  {
    id: 'OBS_TREE',
    group: 'OBSTACLE',
    label: 'Tree',
    hotkey: 'T',
    dotColor: '#22c55e',
    hint: 'Tree / Hedgerow obstacle (Forest green + bark) — Hotkey: T',
    activeClass: 'text-emerald-200 border-emerald-500/70 bg-emerald-600/25',
    icon: <Trees className="w-3 h-3 text-emerald-400" />,
  },
  {
    id: 'OBS_PYLON',
    group: 'OBSTACLE',
    label: 'Pylon',
    hotkey: 'P',
    dotColor: '#94a3b8',
    hint: 'Pylon / Building / Pole (Slate steel) — Hotkey: P',
    activeClass: 'text-slate-100 border-slate-400/70 bg-slate-500/30',
    icon: <RadioTower className="w-3 h-3 text-slate-300" />,
  },
  {
    id: 'OBS_ROCK',
    group: 'OBSTACLE',
    label: 'Rock',
    hotkey: 'K',
    dotColor: '#d6d3d1',
    hint: 'Boulder / Retaining Wall (Stone gray) — Hotkey: K',
    activeClass: 'text-stone-200 border-stone-400/70 bg-stone-500/30',
    icon: <Hexagon className="w-3 h-3 text-stone-300" />,
  },
  {
    id: 'PRE_TREATED',
    group: 'OBSTACLE',
    label: 'Protected',
    hotkey: 'S',
    dotColor: '#38bdf8',
    hint: 'Protected / Already Sprayed Plant (Sky cyan) — Hotkey: S',
    activeClass: 'text-sky-200 border-sky-500/70 bg-sky-500/25',
    icon: <ShieldCheck className="w-3 h-3 text-sky-400" />,
  },

  // Crops, tracks, elevation, erase
  {
    id: 'CROP',
    group: 'CROP',
    label: 'Crop 1x',
    hint: 'Standard ground crop (1.0x spray dose)',
    activeClass: 'text-emerald-200 border-emerald-500/60 bg-emerald-500/20',
    icon: <Sprout className="w-3 h-3 text-emerald-400" />,
  },
  {
    id: 'MID_TREE',
    group: 'CROP',
    label: 'Mid Tree',
    hotkey: 'M',
    hint: 'Sprayable mid-sized tree (~3m canopy, +2 alt clearance, 2.0x foliar dose; NOT an obstacle) — Hotkey: M',
    activeClass: 'text-emerald-100 border-green-400/70 bg-green-600/25',
    icon: <Trees className="w-3 h-3 text-green-300" />,
  },
  {
    id: 'CROP_LOW',
    group: 'CROP',
    label: 'Low 0.5x',
    hotkey: 'L',
    hint: 'Healthy plant needing less spray (0.5x dose) — Hotkey: L',
    activeClass: 'text-lime-200 border-lime-500/60 bg-lime-500/20',
    icon: <Sprout className="w-3 h-3 text-lime-400" />,
  },
  {
    id: 'DENSE_VRA',
    group: 'CROP',
    label: 'High 2x',
    hotkey: 'D',
    hint: 'Dense canopy needing 2.0x spray — Hotkey: D',
    activeClass: 'text-teal-200 border-teal-500/60 bg-teal-500/20',
    icon: <Layers className="w-3 h-3 text-teal-400" />,
  },
  {
    id: 'HOTSPOT',
    group: 'CROP',
    label: 'Hotspot 3x',
    hotkey: 'H',
    hint: 'Severe pest / blight hotspot (3.0x dose, priority 3) — Hotkey: H',
    activeClass: 'text-rose-200 border-rose-500/60 bg-rose-500/25',
    icon: <Flame className="w-3 h-3 text-rose-400" />,
  },
  {
    id: 'FALLOW',
    group: 'CROP',
    label: 'Track',
    hotkey: 'F',
    hint: 'Fallow soil / farm track (traversable, no spray) — Hotkey: F',
    activeClass: 'text-amber-200 border-amber-500/60 bg-amber-500/20',
    icon: <Route className="w-3 h-3 text-amber-400" />,
  },
  {
    id: 'ELEV_UP',
    group: 'CROP',
    label: 'Hill +',
    hint: 'Raise terrain elevation (+3m)',
    activeClass: 'text-sky-200 border-sky-500/60 bg-sky-500/20',
    icon: <Mountain className="w-3 h-3 text-sky-400" />,
  },
  {
    id: 'ELEV_DOWN',
    group: 'CROP',
    label: 'Hill -',
    hint: 'Lower terrain elevation (-3m)',
    activeClass: 'text-indigo-200 border-indigo-500/60 bg-indigo-500/20',
    icon: <ArrowDownToLine className="w-3 h-3 text-indigo-400" />,
  },
  {
    id: 'CLEAR_ALL',
    group: 'CROP',
    label: 'Erase',
    hotkey: 'R',
    hint: 'Reset cell back to standard 1x crop (Hotkey: R or Right-Click)',
    activeClass: 'text-emerald-200 border-emerald-500/60 bg-emerald-500/20',
    icon: <Eraser className="w-3 h-3 text-emerald-300" />,
  },
];

const SHAPES: { id: BrushShape; label: string; hint: string; icon?: React.ReactNode }[] = [
  { id: '1x1', label: '1×1', hint: 'Single cell brush' },
  { id: '3x3', label: '3×3', hint: '3×3 brush' },
  { id: '5x5', label: '5×5', hint: '5×5 brush', icon: <Grid2x2 className="w-3 h-3" /> },
  { id: 'LINE', label: 'Line', hint: 'Drag straight line / row', icon: <Minus className="w-3 h-3" /> },
  { id: 'BOX', label: 'Box', hint: 'Drag rectangular fill', icon: <Square className="w-3 h-3" /> },
];

interface FieldDesignerBarProps {
  toolMode: ToolMode;
  setToolMode: (m: ToolMode) => void;
  activeBrush: DesignerBrush;
  onSelectBrush: (b: DesignerBrush) => void;
  brushShape: BrushShape;
  onSelectBrushShape: (s: BrushShape) => void;
  selectedAreaCount: number;
  onApplyToSelectedArea: (brush: DesignerBrush) => void;
  onClearSelectedArea: () => void;
  moveDockIndex: number | null;
  setMoveDockIndex: (idx: number | null) => void;
  canUndo: boolean;
  canRedo: boolean;
  onUndo: () => void;
  onRedo: () => void;
  showElevationOverlay: boolean;
  setShowElevationOverlay: (v: boolean) => void;
  obstacleFlightRule: ObstacleFlightRule;
  setObstacleFlightRule: (r: ObstacleFlightRule) => void;
  savedPresets: SavedFieldPreset[];
  hasAutosave: boolean;
  onApplyStarterTemplate: (templateId: string) => void;
  onSaveNamedPreset: (name: string) => void;
  onLoadSavedPreset: (preset: SavedFieldPreset) => void;
  onDeleteSavedPreset: (id: string) => void;
  onRestoreAutosave: () => void;
  onClearToOpenCrop: () => void;
  onExportFieldJson: () => void;
  onImportFieldJson: (jsonText: string) => void;
}

export const FieldDesignerBar: React.FC<FieldDesignerBarProps> = ({
  toolMode,
  setToolMode,
  activeBrush,
  onSelectBrush,
  brushShape,
  onSelectBrushShape,
  selectedAreaCount,
  onApplyToSelectedArea,
  onClearSelectedArea,
  moveDockIndex,
  setMoveDockIndex,
  canUndo,
  canRedo,
  onUndo,
  onRedo,
  showElevationOverlay,
  setShowElevationOverlay,
  obstacleFlightRule,
  setObstacleFlightRule,
  savedPresets,
  hasAutosave,
  onApplyStarterTemplate,
  onSaveNamedPreset,
  onLoadSavedPreset,
  onDeleteSavedPreset,
  onRestoreAutosave,
  onClearToOpenCrop,
  onExportFieldJson,
  onImportFieldJson,
}) => {
  const fileRef = useRef<HTMLInputElement | null>(null);
  const [showPresetsDrawer, setShowPresetsDrawer] = useState(false);
  const [presetNameInput, setPresetNameInput] = useState('');
  const obstacleBrushes = DESIGNER_BRUSHES.filter((b) => b.group === 'OBSTACLE');
  const cropBrushes = DESIGNER_BRUSHES.filter((b) => b.group === 'CROP');
  const dockLabels = ['A', 'B', 'C', 'D'];

  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-2.5 flex flex-col gap-2 text-[11px] font-mono">
      {/* Row 1: Mode + Dock Selector + Brush Size + Undo/File Actions */}
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-1.5 flex-wrap">
          {/* Select & Move Dock Tool */}
          <button
            type="button"
            onClick={() => setToolMode('SELECT')}
            title="Select cells by dragging, click/drag any Dock (A-D) to move it, or Shift+Click for BFS path"
            className={`flex items-center gap-1.5 px-2.5 py-1 rounded-lg border transition-colors ${
              toolMode === 'SELECT'
                ? 'bg-cyan-500/20 text-cyan-200 border-cyan-500/60 font-semibold'
                : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200'
            }`}
          >
            <MousePointer className="w-3 h-3" />
            <span>Select / Dock</span>
          </button>

          {/* Direct Dock Quick-Select */}
          <div className="flex items-center gap-0.5 bg-slate-950 p-0.5 rounded-lg border border-slate-800">
            <span className="flex items-center gap-1 px-1.5 text-slate-400" title="Click a dock here or directly on the canvas to move it">
              <MapPin className="w-3 h-3 text-cyan-400" />
              <span className="hidden sm:inline">Dock:</span>
            </span>
            {dockLabels.map((lbl, idx) => (
              <button
                key={lbl}
                type="button"
                onClick={() => setMoveDockIndex(moveDockIndex === idx ? null : idx)}
                className={`px-1.5 py-0.5 rounded transition-colors ${
                  moveDockIndex === idx
                    ? 'bg-amber-500/25 text-amber-200 border border-amber-500/60 font-bold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
                title={`Select Dock ${lbl} to move on canvas (or drag Dock ${lbl} directly on the field)`}
              >
                {lbl}
              </button>
            ))}
          </div>

          {/* Paint Shape Selector */}
          <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800">
            {SHAPES.map((s) => (
              <button
                key={s.id}
                type="button"
                onClick={() => onSelectBrushShape(s.id)}
                title={s.hint}
                className={`flex items-center gap-1 px-1.5 py-0.5 rounded transition-colors ${
                  toolMode === 'PAINT' && brushShape === s.id
                    ? 'bg-slate-800 text-cyan-300 font-bold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {s.icon}
                <span>{s.label}</span>
              </button>
            ))}
          </div>
        </div>

        {/* Undo / Redo / Elevation / Blank / Export / Import */}
        <div className="flex items-center gap-1">
          <button
            type="button"
            disabled={!canUndo}
            onClick={onUndo}
            className="flex items-center gap-1 px-2 py-1 bg-slate-950 hover:bg-slate-800 disabled:opacity-35 text-slate-300 border border-slate-800 rounded-lg"
            title="Undo (Ctrl+Z)"
          >
            <Undo2 className="w-3 h-3" />
          </button>
          <button
            type="button"
            disabled={!canRedo}
            onClick={onRedo}
            className="flex items-center gap-1 px-2 py-1 bg-slate-950 hover:bg-slate-800 disabled:opacity-35 text-slate-300 border border-slate-800 rounded-lg"
            title="Redo (Ctrl+Y)"
          >
            <Redo2 className="w-3 h-3" />
          </button>
          <button
            type="button"
            onClick={() => setShowElevationOverlay(!showElevationOverlay)}
            className={`flex items-center gap-1 px-2 py-1 rounded-lg border transition-colors ${
              showElevationOverlay
                ? 'bg-sky-500/20 text-sky-300 border-sky-500/40'
                : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200'
            }`}
            title="Toggle elevation shading"
          >
            <Mountain className="w-3 h-3" />
            <span className="hidden sm:inline">Elev</span>
          </button>
          <button
            type="button"
            onClick={() =>
              setObstacleFlightRule(obstacleFlightRule === 'STRICT' ? 'OVERFLY_LOW' : 'STRICT')
            }
            className={`flex items-center gap-1 px-2 py-1 rounded-lg border transition-colors ${
              obstacleFlightRule === 'OVERFLY_LOW'
                ? 'bg-amber-500/20 text-amber-200 border-amber-500/50 font-semibold'
                : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200'
            }`}
            title="Height-clearance rule: Strict blocks all obstacles; Low Overfly lets UAVs fly high (valve-off + climb energy) over Protected plants & low Rocks"
          >
            <PlaneTakeoff className="w-3 h-3" />
            <span className="hidden sm:inline">
              {obstacleFlightRule === 'OVERFLY_LOW' ? 'Overfly: Low' : 'Overfly: Off'}
            </span>
          </button>
          <button
            type="button"
            onClick={() => setShowPresetsDrawer((v) => !v)}
            className={`flex items-center gap-1 px-2 py-1 rounded-lg border transition-colors ${
              showPresetsDrawer
                ? 'bg-violet-500/20 text-violet-200 border-violet-500/50 font-semibold'
                : 'bg-slate-950 text-slate-300 border-slate-800 hover:text-white'
            }`}
            title="Starter farm templates & browser-saved custom layouts"
          >
            <Bookmark className="w-3 h-3 text-violet-400" />
            <span className="hidden sm:inline">Presets</span>
          </button>
          <button
            type="button"
            onClick={onClearToOpenCrop}
            className="flex items-center gap-1 px-2 py-1 bg-slate-950 hover:bg-slate-800 text-slate-300 border border-slate-800 rounded-lg"
            title="Clear field to flat 1x crop"
          >
            <Trash2 className="w-3 h-3" />
            <span className="hidden sm:inline">Clear</span>
          </button>
          <button
            type="button"
            onClick={onExportFieldJson}
            className="p-1.5 bg-slate-950 hover:bg-slate-800 text-cyan-300 border border-slate-800 rounded-lg"
            title="Export Field JSON"
          >
            <Download className="w-3 h-3" />
          </button>
          <button
            type="button"
            onClick={() => fileRef.current?.click()}
            className="p-1.5 bg-slate-950 hover:bg-slate-800 text-emerald-300 border border-slate-800 rounded-lg"
            title="Import Field JSON"
          >
            <Upload className="w-3 h-3" />
          </button>
          <input
            ref={fileRef}
            type="file"
            accept=".json,application/json"
            className="hidden"
            onChange={(e) => {
              const file = e.target.files?.[0];
              if (!file) return;
              const reader = new FileReader();
              reader.onload = () => {
                if (typeof reader.result === 'string') onImportFieldJson(reader.result);
              };
              reader.readAsText(file);
              e.target.value = '';
            }}
          />
        </div>
      </div>

      {/* Row 2: Obstacles (Distinct Colors) + Crops & Terrain Brushes */}
      <div className="flex flex-wrap items-center gap-1.5 pt-1.5 border-t border-slate-800">
        <span className="text-[10px] text-slate-500 uppercase tracking-wider mr-0.5">Obstacles:</span>
        {obstacleBrushes.map((b) => {
          const active = toolMode === 'PAINT' && activeBrush === b.id;
          return (
            <button
              key={b.id}
              type="button"
              onClick={() => onSelectBrush(b.id)}
              title={b.hint}
              className={`flex items-center gap-1 px-2 py-1 rounded-lg border transition-colors ${
                active
                  ? b.activeClass + ' font-semibold shadow-sm'
                  : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200 hover:border-slate-700'
              }`}
            >
              {b.dotColor && (
                <span
                  className="w-2 h-2 rounded-full shrink-0"
                  style={{ backgroundColor: b.dotColor }}
                />
              )}
              {b.icon}
              <span>{b.label}</span>
            </button>
          );
        })}

        <span className="text-slate-700 mx-0.5">|</span>
        <span className="text-[10px] text-slate-500 uppercase tracking-wider mr-0.5">Field:</span>
        {cropBrushes.map((b) => {
          const active = toolMode === 'PAINT' && activeBrush === b.id;
          return (
            <button
              key={b.id}
              type="button"
              onClick={() => onSelectBrush(b.id)}
              title={b.hint}
              className={`flex items-center gap-1 px-2 py-1 rounded-lg border transition-colors ${
                active
                  ? b.activeClass + ' font-semibold shadow-sm'
                  : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200 hover:border-slate-700'
              }`}
            >
              {b.icon}
              <span>{b.label}</span>
            </button>
          );
        })}
      </div>

      {/* Collapsible Starter Templates & Saved Custom Presets Drawer */}
      {showPresetsDrawer && (
        <div className="pt-2 border-t border-violet-500/30 bg-slate-950/80 -mx-1 px-2.5 py-2 rounded-lg flex flex-col gap-2">
          <div className="flex flex-wrap items-center justify-between gap-2">
            <div className="flex flex-wrap items-center gap-1.5">
              <span className="text-[10px] text-slate-400 uppercase tracking-wider">Templates:</span>
              {STARTER_TEMPLATES.map((tpl) => (
                <button
                  key={tpl.id}
                  type="button"
                  onClick={() => {
                    onApplyStarterTemplate(tpl.id);
                    setShowPresetsDrawer(false);
                  }}
                  title={tpl.description}
                  className="px-2 py-0.5 rounded bg-slate-900 hover:bg-violet-500/20 text-slate-200 hover:text-violet-200 border border-slate-700 hover:border-violet-500/40 text-[10px] transition-colors"
                >
                  {tpl.name}
                </button>
              ))}
              {hasAutosave && (
                <button
                  type="button"
                  onClick={() => {
                    onRestoreAutosave();
                    setShowPresetsDrawer(false);
                  }}
                  title="Restore last auto-saved custom field edit"
                  className="px-2 py-0.5 rounded bg-emerald-500/15 hover:bg-emerald-500/25 text-emerald-300 border border-emerald-500/40 text-[10px]"
                >
                  Restore Last Edit
                </button>
              )}
            </div>

            <div className="flex items-center gap-1">
              <input
                type="text"
                value={presetNameInput}
                onChange={(e) => setPresetNameInput(e.target.value)}
                placeholder="Save layout name..."
                className="w-32 bg-slate-900 border border-slate-700 rounded px-2 py-0.5 text-[10px] text-slate-200 focus:outline-none focus:border-violet-500"
              />
              <button
                type="button"
                onClick={() => {
                  onSaveNamedPreset(presetNameInput);
                  setPresetNameInput('');
                }}
                className="flex items-center gap-1 px-2 py-0.5 rounded bg-violet-500/20 hover:bg-violet-500/30 text-violet-200 border border-violet-500/40 text-[10px] font-semibold"
              >
                <Save className="w-3 h-3" />
                <span>Save</span>
              </button>
            </div>
          </div>

          {savedPresets.length > 0 && (
            <div className="flex flex-wrap items-center gap-1.5 pt-1 border-t border-slate-800/80">
              <span className="text-[10px] text-slate-500">Saved:</span>
              {savedPresets.map((p) => (
                <div
                  key={p.id}
                  className="flex items-center bg-slate-900 border border-slate-700 rounded overflow-hidden text-[10px]"
                >
                  <button
                    type="button"
                    onClick={() => {
                      onLoadSavedPreset(p);
                      setShowPresetsDrawer(false);
                    }}
                    className="px-2 py-0.5 text-cyan-300 hover:bg-slate-800"
                    title={`Load "${p.name}"`}
                  >
                    {p.name}
                  </button>
                  <button
                    type="button"
                    onClick={() => onDeleteSavedPreset(p.id)}
                    className="px-1 py-0.5 text-slate-500 hover:text-red-400 hover:bg-slate-800 border-l border-slate-800"
                    title={`Delete "${p.name}"`}
                  >
                    <X className="w-2.5 h-2.5" />
                  </button>
                </div>
              ))}
            </div>
          )}
        </div>
      )}

      {/* Contextual Banner: Active Dock Relocation */}
      {moveDockIndex !== null && (
        <div className="pt-1.5 border-t border-amber-500/40 bg-amber-950/30 -mx-1 px-2.5 py-1.5 rounded-lg flex items-center justify-between gap-2 text-amber-200">
          <div className="flex items-center gap-1.5">
            <MapPin className="w-3.5 h-3.5 text-amber-400" />
            <span>
              <strong>Dock {dockLabels[moveDockIndex]} selected</strong> — click or drag anywhere on the field to place it
            </span>
          </div>
          <button
            type="button"
            onClick={() => setMoveDockIndex(null)}
            className="flex items-center gap-1 px-2 py-0.5 rounded bg-slate-900 text-slate-200 border border-slate-700 hover:text-white text-[10px]"
          >
            <X className="w-3 h-3" />
            <span>Done</span>
          </button>
        </div>
      )}

      {/* Contextual Banner: Selected Area Bulk Action Strip */}
      {selectedAreaCount > 0 && (
        <div className="pt-1.5 border-t border-cyan-500/30 bg-cyan-950/25 -mx-1 px-2 py-1.5 rounded-lg flex flex-wrap items-center justify-between gap-1.5">
          <div className="flex items-center gap-1.5 text-cyan-300 font-semibold">
            <BoxSelect className="w-3.5 h-3.5" />
            <span>{selectedAreaCount} cells selected:</span>
          </div>
          <div className="flex flex-wrap items-center gap-1">
            {DESIGNER_BRUSHES.map((b) => (
              <button
                key={b.id}
                type="button"
                onClick={() => onApplyToSelectedArea(b.id)}
                className={`flex items-center gap-1 px-1.5 py-0.5 rounded border text-[10px] ${b.activeClass} hover:brightness-110`}
                title={`Apply ${b.label} to ${selectedAreaCount} selected cells`}
              >
                {b.icon}
                <span>{b.label}</span>
              </button>
            ))}
            <button
              type="button"
              onClick={onClearSelectedArea}
              className="flex items-center gap-0.5 px-1.5 py-0.5 rounded bg-slate-900 text-slate-300 border border-slate-700 hover:text-white text-[10px]"
              title="Clear selection (Esc)"
            >
              <X className="w-3 h-3" />
              <span>Esc</span>
            </button>
          </div>
        </div>
      )}
    </div>
  );
};
