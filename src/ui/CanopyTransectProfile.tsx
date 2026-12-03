import React from 'react';
import { FieldGrid } from '../simulation/FieldGrid';
import {
  ELEVATION_LEVEL_METERS,
  TOP_DOWN_SENSOR_META,
} from '../simulation/canopyHeight';
import {
  CellType,
  FieldScoutMap,
  GRID_HEIGHT,
  GRID_WIDTH,
  TopDownSensorConfig,
} from '../simulation/types';
import { Layers, X } from 'lucide-react';

interface CanopyTransectProfileProps {
  grid: FieldGrid;
  scoutMap: FieldScoutMap | null;
  sliceRowY: number;
  onChangeSliceRowY: (y: number) => void;
  sensorConfig: TopDownSensorConfig;
  onClose: () => void;
}

export const CanopyTransectProfile: React.FC<CanopyTransectProfileProps> = ({
  grid,
  scoutMap,
  sliceRowY,
  onChangeSliceRowY,
  sensorConfig,
  onClose,
}) => {
  const safeY = Math.max(0, Math.min(GRID_HEIGHT - 1, sliceRowY));
  const width = 640;
  const height = 156;
  const padL = 32;
  const padR = 12;
  const padT = 18;
  const padB = 22;
  const plotW = width - padL - padR;
  const plotH = height - padT - padB;

  const samples = Array.from({ length: GRID_WIDTH }, (_, x) => {
    const idx = safeY * GRID_WIDTH + x;
    const cell = grid.getCellByIndex(idx);
    const scout = scoutMap?.cells[idx];
    const dtm = scout ? scout.dtmMeters : grid.getElevationByIndex(idx) * ELEVATION_LEVEL_METERS;
    const fallbackChm =
      cell === CellType.OBSTACLE
        ? 3.6
        : cell === CellType.FALLOW || cell === CellType.DOCKING_HUB
        ? 0
        : grid.getChmMetersByIndex(idx) || (grid.getCanopyHeightByIndex(idx) === 2 ? 2.5 : grid.getCanopyHeightByIndex(idx) === 1 ? 1.75 : 0.9);
    const dsm = scout ? scout.dsmMeters : dtm + fallbackChm;
    const chm = Math.max(0, dsm - dtm);
    const zSpray = dsm + 1.5;
    return { x, cell, dtm, dsm, chm, zSpray };
  });

  const maxZ = Math.max(
    10,
    ...samples.map((s) => s.zSpray + 1.0)
  );
  const xPos = (x: number) => padL + (x / (GRID_WIDTH - 1)) * plotW;
  const yPos = (z: number) => padT + plotH - (Math.min(maxZ, Math.max(0, z)) / maxZ) * plotH;

  const dtmPoints = samples.map((s) => `${xPos(s.x).toFixed(1)},${yPos(s.dtm).toFixed(1)}`).join(' ');
  const dtmArea = `${xPos(0).toFixed(1)},${yPos(0).toFixed(1)} ${dtmPoints} ${xPos(GRID_WIDTH - 1).toFixed(1)},${yPos(0).toFixed(1)}`;

  const dsmTopPoints = samples.map((s) => `${xPos(s.x).toFixed(1)},${yPos(s.dsm).toFixed(1)}`);
  const dtmRevPoints = [...samples].reverse().map((s) => `${xPos(s.x).toFixed(1)},${yPos(s.dtm).toFixed(1)}`);
  const canopyBandPoints = [...dsmTopPoints, ...dtmRevPoints].join(' ');

  const sprayLinePoints = samples
    .map((s) => `${xPos(s.x).toFixed(1)},${yPos(s.zSpray).toFixed(1)}`)
    .join(' ');

  const avgChm = samples.reduce((sum, s) => sum + s.chm, 0) / samples.length;
  const maxChm = Math.max(...samples.map((s) => s.chm));

  return (
    <div className="bg-slate-900/95 border border-cyan-500/35 rounded-xl p-3 flex flex-col gap-2 text-[11px] font-mono">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          <Layers className="w-3.5 h-3.5 text-cyan-400" />
          <span className="font-bold text-cyan-200">
            2D Top-Down Cross-Section Profile (Row y={safeY})
          </span>
          <span className="text-[10px] px-1.5 py-0.5 rounded bg-slate-950 border border-slate-800 text-slate-300">
            {TOP_DOWN_SENSOR_META[sensorConfig.method].shortLabel}
          </span>
        </div>

        <div className="flex items-center gap-2">
          <span className="text-[10px] text-slate-400">
            Slice Avg CHM: <strong className="text-emerald-300">{avgChm.toFixed(2)}m</strong> • Max:{' '}
            <strong className="text-amber-300">{maxChm.toFixed(2)}m</strong>
          </span>
          <input
            type="range"
            min={0}
            max={GRID_HEIGHT - 1}
            value={safeY}
            onChange={(e) => onChangeSliceRowY(parseInt(e.target.value, 10))}
            className="w-24 accent-cyan-400"
            title="Move cross-section slice row Y"
          />
          <button
            type="button"
            onClick={onClose}
            className="p-0.5 text-slate-400 hover:text-white"
            title="Close cross-section profile"
          >
            <X className="w-3.5 h-3.5" />
          </button>
        </div>
      </div>

      <svg
        viewBox={`0 0 ${width} ${height}`}
        className="w-full h-36 bg-slate-950 rounded-lg border border-slate-800"
      >
        {/* Horizontal elevation grid lines */}
        {[0, 3, 6, 9].map((z) => {
          if (z > maxZ) return null;
          const yp = yPos(z);
          return (
            <g key={z}>
              <line x1={padL} y1={yp} x2={width - padR} y2={yp} stroke="#1e293b" strokeWidth={1} />
              <text x={padL - 4} y={yp + 3} textAnchor="end" fontSize="9" fill="#64748b">
                {z}m
              </text>
            </g>
          );
        })}

        {/* Top-down survey sensor rays from H_survey */}
        {[4, 12, 20, 28, 36].map((rx) => {
          const s = samples[rx];
          return (
            <line
              key={rx}
              x1={xPos(rx)}
              y1={4}
              x2={xPos(rx)}
              y2={yPos(s.dsm)}
              stroke="rgba(56, 189, 248, 0.22)"
              strokeDasharray="2 3"
              strokeWidth={1}
            />
          );
        })}

        {/* CHM Canopy Band (DSM - DTM) */}
        <polygon points={canopyBandPoints} fill="rgba(16, 185, 129, 0.42)" stroke="#34d399" strokeWidth={1.2} />

        {/* Bare-Earth Terrain (DTM) */}
        <polygon points={dtmArea} fill="rgba(180, 83, 9, 0.45)" stroke="#f59e0b" strokeWidth={1.3} />

        {/* Tall Obstacle spikes */}
        {samples.map((s) =>
          s.cell === CellType.OBSTACLE ? (
            <rect
              key={s.x}
              x={xPos(s.x) - 3}
              y={yPos(s.dsm)}
              width={6}
              height={Math.max(2, yPos(s.dtm) - yPos(s.dsm))}
              fill="rgba(244, 63, 94, 0.75)"
            />
          ) : null
        )}

        {/* Terrain-Following Spray Flight Altitude Z_spray = DSM + 1.5m */}
        <polyline
          points={sprayLinePoints}
          fill="none"
          stroke="#22d3ee"
          strokeWidth={1.6}
          strokeDasharray="4 3"
        />

        {/* X axis labels */}
        {[0, 10, 20, 30, 39].map((tx) => (
          <text key={tx} x={xPos(tx)} y={height - 6} textAnchor="middle" fontSize="9" fill="#64748b">
            x={tx}
          </text>
        ))}
      </svg>

      <div className="flex flex-wrap items-center justify-between gap-2 text-[10px] text-slate-400">
        <div className="flex flex-wrap items-center gap-3">
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2 rounded-sm bg-amber-600/80 border border-amber-400" />
            <span>DTM (Bare Soil)</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2 rounded-sm bg-emerald-500/60 border border-emerald-400" />
            <span>CHM = DSM - DTM (Crop/Tree Height)</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-3 h-0.5 border-t-2 border-dashed border-cyan-400" />
            <span>Spray Flight Z_spray = DSM + 1.5m</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2 rounded-sm bg-rose-500/80" />
            <span>Tall Obstacle (≥3.2m)</span>
          </span>
        </div>
        <span className="text-slate-500">Top-down rays compute CHM without side view</span>
      </div>
    </div>
  );
};
