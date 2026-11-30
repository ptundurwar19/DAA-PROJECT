import React, { useRef, useEffect, useState, useCallback } from 'react';
import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, Coordinates } from '../simulation/types';
import { findShortestPathBFS } from '../simulation/connectivity';
import {
  HEADING_DELTAS,
  UAVSnapshot,
  UAV_COLORS,
  WindConfig,
} from '../simulation/plannerTypes';
import { Grid as GridIcon, Compass, Route, Waypoints, Layers, Wind } from 'lucide-react';

interface CanvasFieldProps {
  grid: FieldGrid;
  onCellClick?: (coords: Coordinates, cellType: CellType) => void;
  highlightPath?: Coordinates[] | null;
  uavs?: UAVSnapshot[];
  trails?: Coordinates[][];
  sectorOwner?: Int8Array | null;
  bottleneckIndices?: number[];
  windConfig?: WindConfig;
  isMidFlight?: boolean;
  moveDockIndex?: number | null;
  compact?: boolean;
}

const WIND_LABELS = ['N', 'E', 'S', 'W'];

export const CanvasField: React.FC<CanvasFieldProps> = ({
  grid,
  onCellClick,
  highlightPath,
  uavs = [],
  trails = [],
  sectorOwner = null,
  bottleneckIndices = [],
  windConfig,
  isMidFlight = false,
  moveDockIndex = null,
  compact = false,
}) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  const [hoveredCoords, setHoveredCoords] = useState<Coordinates | null>(null);
  const [showGridLines, setShowGridLines] = useState<boolean>(!compact);
  const [showTrails, setShowTrails] = useState<boolean>(true);
  const [showSectorsAndCut, setShowSectorsAndCut] = useState<boolean>(false);
  const [testPathTarget, setTestPathTarget] = useState<Coordinates | null>(null);
  const [activeTestPath, setActiveTestPath] = useState<Coordinates[] | null>(null);

  useEffect(() => {
    if (testPathTarget) {
      const start = grid.getDockHubs()[0].centerCoordinates;
      const path = findShortestPathBFS(grid, start, testPathTarget);
      setActiveTestPath(path);
    } else {
      setActiveTestPath(null);
    }
  }, [grid, testPathTarget]);

  const effectivePath = highlightPath || activeTestPath;

  const renderField = useCallback(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const W = grid.width;
    const H = grid.height;

    const dpr = window.devicePixelRatio || 1;
    const displaySize = canvas.clientWidth;
    if (displaySize === 0) return;

    canvas.width = Math.round(displaySize * dpr);
    canvas.height = Math.round(displaySize * dpr);

    ctx.resetTransform?.();
    ctx.scale(dpr, dpr);

    const cellSize = displaySize / W;

    ctx.fillStyle = '#090d16';
    ctx.fillRect(0, 0, displaySize, displaySize);

    const dockPalette = [UAV_COLORS.TL, UAV_COLORS.TR, UAV_COLORS.BL, UAV_COLORS.BR];
    const bottleneckSet = showSectorsAndCut ? new Set(bottleneckIndices) : null;

    // 1. Base Cells + Hotspots + Optional Sector Overlay
    for (let y = 0; y < H; y++) {
      for (let x = 0; x < W; x++) {
        const idx = y * W + x;
        const cell = grid.getCellByIndex(idx);
        const prio = grid.getPriorityByIndex(idx);
        const px = x * cellSize;
        const py = y * cellSize;

        switch (cell) {
          case CellType.UNCOV_CROP: {
            const isAlt = (x + y) % 2 === 0;
            ctx.fillStyle = isAlt ? '#14532d' : '#166534';
            ctx.fillRect(px, py, cellSize, cellSize);

            if (prio > 1) {
              // Pest / Blight Hotspot marker
              ctx.fillStyle = 'rgba(244, 63, 94, 0.35)';
              ctx.fillRect(px, py, cellSize, cellSize);
              ctx.fillStyle = '#fb7185';
              ctx.beginPath();
              ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.24, 0, Math.PI * 2);
              ctx.fill();
            } else {
              ctx.fillStyle = '#22c55e';
              ctx.beginPath();
              ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.11, 0, Math.PI * 2);
              ctx.fill();
            }
            break;
          }

          case CellType.OBSTACLE: {
            ctx.fillStyle = '#1c1917';
            ctx.fillRect(px, py, cellSize, cellSize);

            ctx.fillStyle = '#78350f';
            if (typeof ctx.roundRect === 'function') {
              ctx.beginPath();
              ctx.roundRect(
                px + cellSize * 0.15,
                py + cellSize * 0.15,
                cellSize * 0.7,
                cellSize * 0.7,
                cellSize * 0.2
              );
              ctx.fill();
            } else {
              ctx.fillRect(
                px + cellSize * 0.15,
                py + cellSize * 0.15,
                cellSize * 0.7,
                cellSize * 0.7
              );
            }

            ctx.fillStyle = '#b45309';
            ctx.beginPath();
            ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.16, 0, Math.PI * 2);
            ctx.fill();
            break;
          }

          case CellType.DOCKING_HUB: {
            ctx.fillStyle = '#0f172a';
            ctx.fillRect(px, py, cellSize, cellSize);
            ctx.fillStyle = '#1e293b';
            ctx.fillRect(
              px + cellSize * 0.08,
              py + cellSize * 0.08,
              cellSize * 0.84,
              cellSize * 0.84
            );
            ctx.fillStyle = '#06b6d4';
            ctx.beginPath();
            ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.13, 0, Math.PI * 2);
            ctx.fill();
            break;
          }

          case CellType.FLIGHT_TRAIL: {
            ctx.fillStyle = '#78350f';
            ctx.fillRect(px, py, cellSize, cellSize);
            ctx.fillStyle = '#f59e0b';
            ctx.beginPath();
            ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.3, 0, Math.PI * 2);
            ctx.fill();
            break;
          }

          case CellType.TREATED_CROP: {
            ctx.fillStyle = '#064e3b';
            ctx.fillRect(px, py, cellSize, cellSize);
            ctx.fillStyle = prio > 1 ? '#67e8f9' : '#34d399';
            ctx.beginPath();
            ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.22, 0, Math.PI * 2);
            ctx.fill();
            break;
          }
        }

        // Sector territory tint overlay
        if (showSectorsAndCut && sectorOwner && cell !== CellType.OBSTACLE) {
          const ownerId = sectorOwner[idx];
          if (ownerId >= 0 && ownerId < 4) {
            ctx.fillStyle = dockPalette[ownerId];
            ctx.globalAlpha = 0.2;
            ctx.fillRect(px, py, cellSize, cellSize);
            ctx.globalAlpha = 1.0;
          }
        }

        // Unit V Min-Cut Bottleneck highlight
        if (bottleneckSet && bottleneckSet.has(idx)) {
          ctx.strokeStyle = '#f43f5e';
          ctx.lineWidth = 1.6;
          ctx.strokeRect(px + 1, py + 1, cellSize - 2, cellSize - 2);
        }
      }
    }

    // 2. Docking Hub Borders (dynamic positions)
    for (const hub of grid.getDockHubs()) {
      const hx = hub.startX * cellSize;
      const hy = hub.startY * cellSize;
      const hw = hub.width * cellSize;
      const hh = hub.height * cellSize;

      ctx.strokeStyle = 'rgba(6, 182, 212, 0.75)';
      ctx.lineWidth = 1.5;
      ctx.strokeRect(hx + 1, hy + 1, hw - 2, hh - 2);

      const cx = (hub.startX + 1.5) * cellSize;
      const cy = (hub.startY + 1.5) * cellSize;
      ctx.fillStyle = 'rgba(186, 230, 253, 0.85)';
      ctx.font = `bold ${Math.max(9, Math.round(cellSize * 0.55))}px 'JetBrains Mono', monospace`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(hub.id, cx, cy);
    }

    // 3. Grid Lines
    if (showGridLines) {
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.06)';
      ctx.lineWidth = 0.5;
      for (let i = 0; i <= W; i++) {
        const pos = i * cellSize;
        ctx.beginPath();
        ctx.moveTo(pos, 0);
        ctx.lineTo(pos, displaySize);
        ctx.stroke();

        ctx.beginPath();
        ctx.moveTo(0, pos);
        ctx.lineTo(displaySize, pos);
        ctx.stroke();
      }
    }

    // 4. Multi-UAV Flight Trails
    if (showTrails && trails.length > 0) {
      trails.forEach((trail, idx) => {
        if (trail.length < 2) return;
        const uavColor = uavs[idx]?.color ?? '#38bdf8';
        ctx.strokeStyle = uavColor;
        ctx.globalAlpha = 0.65;
        ctx.lineWidth = Math.max(1.5, cellSize * 0.16);
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.beginPath();
        trail.forEach((pt, pIdx) => {
          const px = (pt.x + 0.5) * cellSize;
          const py = (pt.y + 0.5) * cellSize;
          if (pIdx === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.globalAlpha = 1.0;
      });
    }

    // 5. Active Planned Return Paths
    for (const uav of uavs) {
      if (uav.status === 'RETURNING' && uav.plannedPath.length > 0) {
        ctx.strokeStyle = '#fbbf24';
        ctx.lineWidth = 1.8;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        ctx.moveTo((uav.position.x + 0.5) * cellSize, (uav.position.y + 0.5) * cellSize);
        for (const pt of uav.plannedPath) {
          ctx.lineTo((pt.x + 0.5) * cellSize, (pt.y + 0.5) * cellSize);
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // 6. Active UAV Markers
    for (const uav of uavs) {
      const cx = (uav.position.x + 0.5) * cellSize;
      const cy = (uav.position.y + 0.5) * cellSize;
      const radius = cellSize * 0.44;
      const isFaulted = uav.status === 'FAULTED';

      const batRatio = Math.max(0, Math.min(1, uav.battery / Math.max(1, uav.maxBattery)));
      ctx.strokeStyle = 'rgba(15, 23, 42, 0.9)';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.arc(cx, cy, radius + 2, 0, Math.PI * 2);
      ctx.stroke();

      ctx.strokeStyle = isFaulted ? '#ef4444' : batRatio < 0.25 ? '#f97316' : uav.color;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(
        cx,
        cy,
        radius + 2,
        -Math.PI / 2,
        -Math.PI / 2 + Math.PI * 2 * (isFaulted ? 1 : batRatio)
      );
      ctx.stroke();

      ctx.fillStyle = isFaulted ? '#7f1d1d' : '#0f172a';
      ctx.beginPath();
      ctx.arc(cx, cy, radius, 0, Math.PI * 2);
      ctx.fill();

      if (!isFaulted) {
        const [dx, dy] = HEADING_DELTAS[uav.heading];
        ctx.fillStyle = uav.status === 'RETURNING' ? '#fbbf24' : uav.color;
        ctx.beginPath();
        ctx.arc(cx + dx * radius * 0.4, cy + dy * radius * 0.4, radius * 0.5, 0, Math.PI * 2);
        ctx.fill();
      }

      ctx.fillStyle = '#ffffff';
      ctx.font = `bold ${Math.max(8, Math.round(cellSize * 0.42))}px 'JetBrains Mono', monospace`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(isFaulted ? '!' : uav.dockId[0], cx, cy);
    }

    // 7. Shift+Click BFS Path Overlay
    if (effectivePath && effectivePath.length > 1) {
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2.5;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      effectivePath.forEach((pt, idx) => {
        const px = (pt.x + 0.5) * cellSize;
        const py = (pt.y + 0.5) * cellSize;
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 8. Hover / Dock Relocation 3x3 Preview Box
    if (hoveredCoords && grid.isInBounds(hoveredCoords.x, hoveredCoords.y)) {
      if (moveDockIndex !== null && moveDockIndex !== undefined) {
        const cx = Math.max(1, Math.min(W - 2, hoveredCoords.x));
        const cy = Math.max(1, Math.min(H - 2, hoveredCoords.y));
        ctx.strokeStyle = '#22d3ee';
        ctx.fillStyle = 'rgba(34, 211, 238, 0.25)';
        ctx.lineWidth = 2;
        ctx.fillRect((cx - 1) * cellSize, (cy - 1) * cellSize, cellSize * 3, cellSize * 3);
        ctx.strokeRect((cx - 1) * cellSize + 1, (cy - 1) * cellSize + 1, cellSize * 3 - 2, cellSize * 3 - 2);
      } else if (!compact) {
        const hx = hoveredCoords.x * cellSize;
        const hy = hoveredCoords.y * cellSize;
        ctx.strokeStyle = '#facc15';
        ctx.lineWidth = 2;
        ctx.strokeRect(hx + 1, hy + 1, cellSize - 2, cellSize - 2);
      }
    }
  }, [
    grid,
    showGridLines,
    showTrails,
    showSectorsAndCut,
    effectivePath,
    hoveredCoords,
    uavs,
    trails,
    sectorOwner,
    bottleneckIndices,
    moveDockIndex,
    compact,
  ]);

  useEffect(() => {
    renderField();
    const handleResize = () => renderField();
    window.addEventListener('resize', handleResize);
    return () => window.removeEventListener('resize', handleResize);
  }, [renderField]);

  const handleMouseMove = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const rect = canvas.getBoundingClientRect();
    const x = Math.floor(((e.clientX - rect.left) / rect.width) * grid.width);
    const y = Math.floor(((e.clientY - rect.top) / rect.height) * grid.height);
    if (grid.isInBounds(x, y)) {
      setHoveredCoords({ x, y });
    } else {
      setHoveredCoords(null);
    }
  };

  const handleClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (!hoveredCoords) return;
    const cellType = grid.getCell(hoveredCoords.x, hoveredCoords.y);
    if (e.shiftKey) {
      if (testPathTarget?.x === hoveredCoords.x && testPathTarget?.y === hoveredCoords.y) {
        setTestPathTarget(null);
      } else {
        setTestPathTarget(hoveredCoords);
      }
    } else {
      onCellClick?.(hoveredCoords, cellType);
    }
  };

  const hoveredCellType = hoveredCoords ? grid.getCell(hoveredCoords.x, hoveredCoords.y) : null;
  const hoveredPrio =
    hoveredCoords ? grid.getPriorityByIndex(grid.getIndex(hoveredCoords.x, hoveredCoords.y)) : 1;
  const startPt = effectivePath?.[0];
  const endPt = effectivePath?.[effectivePath.length - 1];

  return (
    <div className="flex flex-col items-center w-full">
      {/* Minimal Canvas Header (hidden in compact RaceGrid panels) */}
      {!compact && (
        <div className="flex items-center justify-between w-full px-3 py-2 bg-slate-900/90 border border-slate-800 rounded-t-xl">
          <div className="flex items-center space-x-2 text-xs font-mono text-slate-300">
            <Compass className="w-3.5 h-3.5 text-emerald-400" />
            <span className="font-semibold text-slate-200">40×40 Grid</span>
            <span className="text-slate-600">•</span>
            <span className="text-slate-400 text-[11px] hidden sm:inline">
              {moveDockIndex !== null
                ? `Click grid to move ${grid.getDockHubs()[moveDockIndex]?.id ?? 'Dock'}`
                : isMidFlight
                ? 'Click to drop live NFZ'
                : 'Click obstacle • Shift+Click BFS'}
            </span>
          </div>

          <div className="flex items-center space-x-1.5">
            <button
              type="button"
              onClick={() => setShowTrails(!showTrails)}
              className={`flex items-center space-x-1 px-2 py-1 text-[11px] font-mono rounded transition-colors ${
                showTrails
                  ? 'bg-slate-800 text-cyan-300 border border-cyan-500/30'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <Waypoints className="w-3 h-3" />
              <span>Trails</span>
            </button>

            <button
              type="button"
              onClick={() => setShowSectorsAndCut(!showSectorsAndCut)}
              className={`flex items-center space-x-1 px-2 py-1 text-[11px] font-mono rounded transition-colors ${
                showSectorsAndCut
                  ? 'bg-slate-800 text-rose-300 border border-rose-500/30'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
              title="Show balanced territories & Edmonds-Karp Min-Cut bottlenecks"
            >
              <Layers className="w-3 h-3" />
              <span>Sectors & Cut</span>
            </button>

            <button
              type="button"
              onClick={() => setShowGridLines(!showGridLines)}
              className={`flex items-center space-x-1 px-2 py-1 text-[11px] font-mono rounded transition-colors ${
                showGridLines
                  ? 'bg-slate-800 text-cyan-300 border border-cyan-500/30'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              <GridIcon className="w-3 h-3" />
              <span>Grid</span>
            </button>

            {testPathTarget && (
              <button
                type="button"
                onClick={() => setTestPathTarget(null)}
                className="flex items-center space-x-1 px-2 py-1 text-[11px] font-mono text-amber-300 bg-amber-950/60 border border-amber-500/40 rounded"
              >
                <Route className="w-3 h-3" />
                <span>Clear</span>
              </button>
            )}
          </div>
        </div>
      )}

      {/* Canvas Container */}
      <div
        className={`relative w-full aspect-square bg-slate-950 border border-slate-800 shadow-2xl overflow-hidden ${
          compact ? 'rounded-lg' : 'border-t-0 rounded-b-xl cursor-crosshair'
        }`}
      >
        <canvas
          ref={canvasRef}
          onMouseMove={handleMouseMove}
          onMouseLeave={() => setHoveredCoords(null)}
          onClick={handleClick}
          className="w-full h-full block"
        />

        {/* Wind Vector Badge */}
        {!compact && windConfig && (
          <div className="absolute top-2 right-2 px-2.5 py-1 bg-slate-900/90 border border-slate-700/80 rounded-lg text-[11px] font-mono text-sky-300 flex items-center gap-1.5 pointer-events-none">
            <Wind className="w-3 h-3" />
            <span>
              {windConfig.windStrength > 0
                ? `Wind ${WIND_LABELS[windConfig.windDirection]} ${Math.round(windConfig.windStrength * 100)}%`
                : 'Calm'}
            </span>
          </div>
        )}

        {!compact && hoveredCoords && (
          <div className="absolute bottom-2 left-2 px-2.5 py-1 bg-slate-900/95 border border-slate-700/80 rounded-lg text-[11px] font-mono pointer-events-none text-slate-200 flex items-center gap-3">
            <span className="text-cyan-300 font-semibold">
              ({hoveredCoords.x}, {hoveredCoords.y})
            </span>
            <span className="text-slate-400">
              {hoveredCellType === CellType.UNCOV_CROP &&
                (hoveredPrio > 1 ? 'Pest Hotspot (3x Prio)' : 'Uncovered Crop')}
              {hoveredCellType === CellType.OBSTACLE && 'Obstacle / NFZ'}
              {hoveredCellType === CellType.DOCKING_HUB && 'Docking Hub'}
              {hoveredCellType === CellType.TREATED_CROP && 'Sprayed Crop'}
            </span>
          </div>
        )}
      </div>

      {effectivePath && startPt && endPt && (
        <div className="mt-2 w-full px-3 py-1.5 bg-cyan-950/40 border border-cyan-800/50 rounded-lg text-xs font-mono text-cyan-200 flex items-center justify-between">
          <span>
            BFS Shortest Path: ({startPt.x},{startPt.y}) &rarr; ({endPt.x},{endPt.y})
          </span>
          <span className="font-bold text-cyan-300">{effectivePath.length - 1} steps</span>
        </div>
      )}

      {testPathTarget && !activeTestPath && !highlightPath && (
        <div className="mt-2 w-full px-3 py-1.5 bg-red-950/40 border border-red-800/50 rounded-lg text-xs font-mono text-red-200">
          Target ({testPathTarget.x},{testPathTarget.y}) is an obstacle or unreachable from Alpha Dock.
        </div>
      )}
    </div>
  );
};
