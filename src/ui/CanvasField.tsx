import React, { useRef, useEffect, useState, useCallback, useMemo } from 'react';
import { FieldGrid } from '../simulation/FieldGrid';
import {
  CellType,
  Coordinates,
  FieldScoutMap,
  OBSTACLE_KIND_META,
  ObstacleKind,
} from '../simulation/types';
import { findShortestPathBFS } from '../simulation/connectivity';
import { findBestDockPathAStar } from '../simulation/astar';
import {
  EnergyConfig,
  HEADING_DELTAS,
  Heading,
  UAVSnapshot,
  UAV_COLORS,
  WEATHER_PRESETS,
  WindConfig,
} from '../simulation/plannerTypes';
import { BrushShape, DesignerBrush, ToolMode } from './FieldDesignerBar';
import { Grid as GridIcon, Compass, Route, Waypoints, Layers, Wind, Eye, X } from 'lucide-react';

export type CanvasViewLayer = 'OPERATIONAL' | 'NDVI' | 'PEST_WEED';

interface CanvasFieldProps {
  grid: FieldGrid;
  onApplyEditCells?: (cells: Coordinates[], brush: DesignerBrush) => void;
  selectedCells?: Coordinates[];
  onSelectArea?: (cells: Coordinates[]) => void;
  onUndo?: () => void;
  onRedo?: () => void;
  toolMode?: ToolMode;
  activeBrush?: DesignerBrush;
  brushShape?: BrushShape;
  showElevationOverlay?: boolean;
  scoutMap?: FieldScoutMap | null;
  scoutSurveyOverlay?: {
    position: Coordinates;
    heading: Heading;
    uavPositions?: { id: number; position: Coordinates; heading: Heading }[];
    swathRadius: number;
    discoveredMask: Uint8Array;
  } | null;
  transectRowY?: number | null;
  highlightPath?: Coordinates[] | null;
  uavs?: UAVSnapshot[];
  trails?: Coordinates[][];
  fullTrails?: Coordinates[][];
  energyConfig?: EnergyConfig;
  sectorOwner?: Int8Array | null;
  bottleneckIndices?: number[];
  windConfig?: WindConfig;
  moveDockIndex?: number | null;
  onSelectDock?: (dockIndex: number | null) => void;
  onRelocateDock?: (dockIndex: number, cx: number, cy: number) => boolean;
  activeFleetSize?: number;
  dockAssignments?: number[];
  compact?: boolean;
}

const WIND_LABELS = ['N', 'E', 'S', 'W'];
const DOCK_LABELS = ['A', 'B', 'C', 'D'];

const HOTKEY_TO_BRUSH: Record<string, DesignerBrush> = {
  a: 'OBS_NFZ',
  t: 'OBS_TREE',
  p: 'OBS_PYLON',
  k: 'OBS_ROCK',
  s: 'PRE_TREATED',
  r: 'CLEAR_ALL',
  m: 'MID_TREE',
  h: 'HOTSPOT',
  d: 'DENSE_VRA',
  l: 'CROP_LOW',
  f: 'FALLOW',
};

function getBrushFootprint(
  center: Coordinates,
  shape: BrushShape,
  grid: FieldGrid
): Coordinates[] {
  const radius = shape === '5x5' ? 2 : shape === '3x3' ? 1 : 0;
  const cells: Coordinates[] = [];
  for (let dy = -radius; dy <= radius; dy++) {
    for (let dx = -radius; dx <= radius; dx++) {
      const x = center.x + dx;
      const y = center.y + dy;
      if (grid.isInBounds(x, y)) cells.push({ x, y });
    }
  }
  return cells;
}

function getLineCells(a: Coordinates, b: Coordinates): Coordinates[] {
  const pts: Coordinates[] = [];
  let x0 = a.x;
  let y0 = a.y;
  const x1 = b.x;
  const y1 = b.y;
  const dx = Math.abs(x1 - x0);
  const dy = Math.abs(y1 - y0);
  const sx = x0 < x1 ? 1 : -1;
  const sy = y0 < y1 ? 1 : -1;
  let err = dx - dy;

  while (true) {
    pts.push({ x: x0, y: y0 });
    if (x0 === x1 && y0 === y1) break;
    const e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
  }
  return pts;
}

function getBoxCells(a: Coordinates, b: Coordinates): Coordinates[] {
  const minX = Math.min(a.x, b.x);
  const maxX = Math.max(a.x, b.x);
  const minY = Math.min(a.y, b.y);
  const maxY = Math.max(a.y, b.y);
  const pts: Coordinates[] = [];
  for (let y = minY; y <= maxY; y++) {
    for (let x = minX; x <= maxX; x++) {
      pts.push({ x, y });
    }
  }
  return pts;
}

function drawObstacleCell(
  ctx: CanvasRenderingContext2D,
  kind: ObstacleKind,
  px: number,
  py: number,
  cellSize: number
): void {
  switch (kind) {
    case ObstacleKind.TREE_CANOPY: {
      ctx.fillStyle = '#0f2419';
      ctx.fillRect(px, py, cellSize, cellSize);
      ctx.fillStyle = '#15803d';
      ctx.beginPath();
      ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.39, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#22c55e';
      ctx.lineWidth = 0.9;
      ctx.stroke();
      ctx.fillStyle = '#92400e';
      ctx.beginPath();
      ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.14, 0, Math.PI * 2);
      ctx.fill();
      break;
    }

    case ObstacleKind.INFRASTRUCTURE: {
      ctx.fillStyle = '#1e293b';
      ctx.fillRect(px, py, cellSize, cellSize);
      ctx.fillStyle = '#475569';
      ctx.fillRect(px + cellSize * 0.14, py + cellSize * 0.14, cellSize * 0.72, cellSize * 0.72);
      ctx.strokeStyle = '#cbd5e1';
      ctx.lineWidth = 1.1;
      ctx.strokeRect(px + cellSize * 0.16, py + cellSize * 0.16, cellSize * 0.68, cellSize * 0.68);
      ctx.beginPath();
      ctx.moveTo(px + cellSize * 0.25, py + cellSize * 0.25);
      ctx.lineTo(px + cellSize * 0.75, py + cellSize * 0.75);
      ctx.moveTo(px + cellSize * 0.75, py + cellSize * 0.25);
      ctx.lineTo(px + cellSize * 0.25, py + cellSize * 0.75);
      ctx.stroke();
      break;
    }

    case ObstacleKind.TERRAIN_ROCK: {
      ctx.fillStyle = '#1c1917';
      ctx.fillRect(px, py, cellSize, cellSize);
      ctx.fillStyle = '#57534e';
      ctx.beginPath();
      ctx.moveTo(px + cellSize * 0.2, py + cellSize * 0.82);
      ctx.lineTo(px + cellSize * 0.14, py + cellSize * 0.42);
      ctx.lineTo(px + cellSize * 0.45, py + cellSize * 0.16);
      ctx.lineTo(px + cellSize * 0.84, py + cellSize * 0.34);
      ctx.lineTo(px + cellSize * 0.82, py + cellSize * 0.82);
      ctx.closePath();
      ctx.fill();
      ctx.strokeStyle = '#d6d3d1';
      ctx.lineWidth = 1;
      ctx.stroke();
      break;
    }

    case ObstacleKind.PROTECTED_PLANT: {
      ctx.fillStyle = '#082f49';
      ctx.fillRect(px, py, cellSize, cellSize);
      ctx.fillStyle = 'rgba(56, 189, 248, 0.32)';
      ctx.fillRect(px + cellSize * 0.12, py + cellSize * 0.12, cellSize * 0.76, cellSize * 0.76);
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 1.1;
      ctx.strokeRect(px + cellSize * 0.16, py + cellSize * 0.16, cellSize * 0.68, cellSize * 0.68);
      ctx.fillStyle = '#bae6fd';
      ctx.beginPath();
      ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.13, 0, Math.PI * 2);
      ctx.fill();
      break;
    }

    case ObstacleKind.NO_FLY_ZONE:
    default: {
      ctx.fillStyle = '#450a0a';
      ctx.fillRect(px, py, cellSize, cellSize);
      ctx.fillStyle = '#991b1b';
      ctx.fillRect(px + cellSize * 0.1, py + cellSize * 0.1, cellSize * 0.8, cellSize * 0.8);
      ctx.strokeStyle = '#ef4444';
      ctx.lineWidth = 1.2;
      ctx.strokeRect(px + cellSize * 0.12, py + cellSize * 0.12, cellSize * 0.76, cellSize * 0.76);
      ctx.beginPath();
      ctx.moveTo(px + cellSize * 0.2, py + cellSize * 0.8);
      ctx.lineTo(px + cellSize * 0.8, py + cellSize * 0.2);
      ctx.stroke();
      break;
    }
  }
}

export const CanvasField: React.FC<CanvasFieldProps> = ({
  grid,
  onApplyEditCells,
  selectedCells = [],
  onSelectArea,
  onUndo,
  onRedo,
  toolMode = 'PAINT',
  activeBrush = 'OBS_NFZ',
  brushShape = '1x1',
  showElevationOverlay = false,
  scoutMap = null,
  scoutSurveyOverlay = null,
  transectRowY = null,
  highlightPath,
  uavs = [],
  trails = [],
  fullTrails = [],
  energyConfig,
  sectorOwner = null,
  bottleneckIndices = [],
  windConfig,
  moveDockIndex = null,
  onSelectDock,
  onRelocateDock,
  activeFleetSize = 4,
  dockAssignments,
  compact = false,
}) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const dragModeRef = useRef<'NONE' | 'PAINT_LEFT' | 'PAINT_RIGHT' | 'AREA_SELECT' | 'DOCK_DRAG'>('NONE');
  const dragAnchorRef = useRef<Coordinates | null>(null);
  const draggingDockIdxRef = useRef<number | null>(null);
  const didDockDragMoveRef = useRef<boolean>(false);
  const strokeCellsMapRef = useRef<Map<number, Coordinates>>(new Map());
  const hoveredRef = useRef<Coordinates | null>(null);

  const [hoveredCoords, setHoveredCoords] = useState<Coordinates | null>(null);
  const [dragAnchor, setDragAnchor] = useState<Coordinates | null>(null);
  const [activeDragDockIdx, setActiveDragDockIdx] = useState<number | null>(null);
  const [strokePreviewVersion, setStrokePreviewVersion] = useState<number>(0);
  const [isRightDragging, setIsRightDragging] = useState<boolean>(false);
  const [viewLayer, setViewLayer] = useState<CanvasViewLayer>('OPERATIONAL');
  const [showGridLines, setShowGridLines] = useState<boolean>(!compact);
  const [showTrails, setShowTrails] = useState<boolean>(true);
  const [showSectorsAndCut, setShowSectorsAndCut] = useState<boolean>(false);
  const [showWindVectors, setShowWindVectors] = useState<boolean>(false);
  const [inspectedUavId, setInspectedUavId] = useState<number | null>(null);
  const [testPathTarget, setTestPathTarget] = useState<Coordinates | null>(null);
  const [activeTestPath, setActiveTestPath] = useState<Coordinates[] | null>(null);

  const effectiveBrush: DesignerBrush = isRightDragging ? 'CLEAR_ALL' : activeBrush;

  useEffect(() => {
    hoveredRef.current = hoveredCoords;
  }, [hoveredCoords]);

  // Keyboard shortcuts
  useEffect(() => {
    if (compact) return;

    const isInputFocused = (target: EventTarget | null) => {
      if (!(target instanceof HTMLElement)) return false;
      const tag = target.tagName;
      return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT';
    };

    const onKeyDown = (e: KeyboardEvent) => {
      if (isInputFocused(e.target)) return;
      const k = e.key.toLowerCase();

      if ((e.ctrlKey || e.metaKey) && k === 'z') {
        e.preventDefault();
        if (e.shiftKey) onRedo?.();
        else onUndo?.();
        return;
      }
      if ((e.ctrlKey || e.metaKey) && k === 'y') {
        e.preventDefault();
        onRedo?.();
        return;
      }
      if (k === 'escape') {
        if (moveDockIndex !== null) onSelectDock?.(null);
        if (selectedCells.length > 0) onSelectArea?.([]);
        if (inspectedUavId !== null) setInspectedUavId(null);
        return;
      }

      const mappedBrush = HOTKEY_TO_BRUSH[k];
      if (mappedBrush && !e.ctrlKey && !e.metaKey && !e.altKey && !e.repeat && onApplyEditCells) {
        if (selectedCells.length > 0) {
          onApplyEditCells(selectedCells, mappedBrush);
        } else if (hoveredRef.current) {
          const shapeForKey: BrushShape =
            brushShape === 'LINE' || brushShape === 'BOX' ? '1x1' : brushShape;
          onApplyEditCells(getBrushFootprint(hoveredRef.current, shapeForKey, grid), mappedBrush);
        }
      }
    };

    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [
    compact,
    brushShape,
    grid,
    selectedCells,
    moveDockIndex,
    inspectedUavId,
    onSelectDock,
    onSelectArea,
    onApplyEditCells,
    onUndo,
    onRedo,
  ]);

  const inspectedUav = useMemo(
    () => (inspectedUavId !== null ? uavs.find((u) => u.id === inspectedUavId) ?? null : null),
    [inspectedUavId, uavs]
  );

  const inspectedRemainingPath = useMemo(() => {
    if (!inspectedUav) return null;
    const full = fullTrails[inspectedUav.id];
    if (!full || full.length <= inspectedUav.stepsTaken + 1) return null;
    return full.slice(inspectedUav.stepsTaken);
  }, [inspectedUav, fullTrails]);

  const inspectedReturnPath = useMemo(() => {
    if (!inspectedUav || !energyConfig || !windConfig) return null;
    if (inspectedUav.status === 'FAULTED' || inspectedUav.status === 'COMPLETED') return null;
    const tankRatio = inspectedUav.tank / Math.max(1, inspectedUav.maxTank);
    const best = findBestDockPathAStar(
      grid,
      inspectedUav.position,
      inspectedUav.heading,
      energyConfig,
      windConfig,
      undefined,
      tankRatio
    );
    return best?.path ?? null;
  }, [inspectedUav, energyConfig, windConfig, grid]);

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

  const previewCells: Coordinates[] = useMemo(() => {
    if (compact || !hoveredCoords) return [];
    if (moveDockIndex !== null || activeDragDockIdx !== null) return [];

    if (dragAnchor) {
      if (dragModeRef.current === 'AREA_SELECT') {
        return getBoxCells(dragAnchor, hoveredCoords);
      }
      if (brushShape === 'LINE') return getLineCells(dragAnchor, hoveredCoords);
      if (brushShape === 'BOX') return getBoxCells(dragAnchor, hoveredCoords);
    }

    if (strokeCellsMapRef.current.size > 0) {
      return Array.from(strokeCellsMapRef.current.values());
    }

    if (toolMode === 'SELECT' && !isRightDragging) {
      return [hoveredCoords];
    }

    return getBrushFootprint(hoveredCoords, brushShape, grid);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [
    compact,
    hoveredCoords,
    moveDockIndex,
    activeDragDockIdx,
    dragAnchor,
    brushShape,
    toolMode,
    isRightDragging,
    grid,
    strokePreviewVersion,
  ]);

  const activeDockPreviewIdx = activeDragDockIdx ?? moveDockIndex;
  const dockPreviewCenter = useMemo(() => {
    if (activeDockPreviewIdx === null || !hoveredCoords) return null;
    const cx = Math.max(1, Math.min(grid.width - 2, hoveredCoords.x));
    const cy = Math.max(1, Math.min(grid.height - 2, hoveredCoords.y));
    const valid = grid.isDockPositionValid(activeDockPreviewIdx, cx, cy);
    return { dockIdx: activeDockPreviewIdx, cx, cy, valid };
  }, [activeDockPreviewIdx, hoveredCoords, grid]);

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

    // 1. Base Cells + Color-Coded Obstacles + Variable Dosage + Scout Overlays
    for (let y = 0; y < H; y++) {
      for (let x = 0; x < W; x++) {
        const idx = y * W + x;
        const cell = grid.getCellByIndex(idx);
        const prio = grid.getPriorityByIndex(idx);
        const dosage = grid.getDosageByIndex(idx);
        const obsKind = grid.getObstacleKindByIndex(idx);
        const elev = grid.getElevationByIndex(idx);
        const px = x * cellSize;
        const py = y * cellSize;

        if (
          scoutMap &&
          viewLayer !== 'OPERATIONAL' &&
          cell !== CellType.DOCKING_HUB &&
          cell !== CellType.OBSTACLE
        ) {
          const s = scoutMap.cells[idx];
          if (viewLayer === 'NDVI') {
            const r = Math.round(220 * (1 - s.ndvi));
            const g = Math.round(40 + 185 * s.ndvi);
            ctx.fillStyle = `rgb(${r}, ${g}, 65)`;
            ctx.fillRect(px, py, cellSize, cellSize);
          } else {
            ctx.fillStyle = '#0f172a';
            ctx.fillRect(px, py, cellSize, cellSize);
            if (s.pestSeverity > 0) {
              ctx.fillStyle = `rgba(244, 63, 94, ${0.25 + s.pestSeverity * 0.25})`;
              ctx.fillRect(px, py, cellSize, cellSize);
            } else if (s.weedDensity > 0) {
              ctx.fillStyle = `rgba(234, 179, 8, ${0.25 + s.weedDensity * 0.28})`;
              ctx.fillRect(px, py, cellSize, cellSize);
            } else if (s.alreadySprayed) {
              ctx.fillStyle = 'rgba(56, 189, 248, 0.3)';
              ctx.fillRect(px, py, cellSize, cellSize);
            }
          }
        } else {
          switch (cell) {
            case CellType.UNCOV_CROP: {
              const isAlt = (x + y) % 2 === 0;
              const canopyTier = grid.getCanopyHeightByIndex(idx);
              if (dosage >= 1.5 && dosage < 2.5) {
                ctx.fillStyle = isAlt ? '#115e59' : '#0f766e';
              } else if (dosage <= 0.6) {
                ctx.fillStyle = isAlt ? '#1a4731' : '#1e5238';
              } else {
                ctx.fillStyle = isAlt ? '#14532d' : '#166534';
              }
              ctx.fillRect(px, py, cellSize, cellSize);
              if (canopyTier > 0) {
                // Mid-sized sprayable orchard/shrub crown ring (overfly & spray target)
                ctx.fillStyle = canopyTier >= 2 ? 'rgba(34, 197, 94, 0.28)' : 'rgba(34, 197, 94, 0.16)';
                ctx.beginPath();
                ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.39, 0, Math.PI * 2);
                ctx.fill();
                ctx.strokeStyle = canopyTier >= 2 ? '#86efac' : '#4ade80';
                ctx.lineWidth = 1.25;
                ctx.beginPath();
                ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.37, 0, Math.PI * 2);
                ctx.stroke();
              } else {
                // Subtle planted crop-row canopy strip highlight
                ctx.fillStyle = 'rgba(74, 222, 128, 0.13)';
                ctx.fillRect(px + cellSize * 0.08, py + cellSize * 0.28, cellSize * 0.84, cellSize * 0.44);
              }

              if (dosage >= 2.5 || prio >= 3) {
                ctx.fillStyle = 'rgba(244, 63, 94, 0.38)';
                ctx.fillRect(px, py, cellSize, cellSize);
                ctx.fillStyle = '#fb7185';
                ctx.beginPath();
                ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.24, 0, Math.PI * 2);
                ctx.fill();
              } else if (dosage >= 1.5) {
                ctx.fillStyle = '#2dd4bf';
                ctx.beginPath();
                ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.17, 0, Math.PI * 2);
                ctx.fill();
              } else if (dosage <= 0.6) {
                ctx.fillStyle = '#a3e635';
                ctx.beginPath();
                ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.08, 0, Math.PI * 2);
                ctx.fill();
              } else {
                ctx.fillStyle = '#22c55e';
                ctx.beginPath();
                ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.11, 0, Math.PI * 2);
                ctx.fill();
              }
              break;
            }

            case CellType.FALLOW: {
              const isAlt = (x + y) % 2 === 0;
              ctx.fillStyle = isAlt ? '#2c231c' : '#241c16';
              ctx.fillRect(px, py, cellSize, cellSize);
              // Faint tractor-track furrow stripe so farm alleys are clearly visible
              ctx.fillStyle = 'rgba(180, 145, 108, 0.22)';
              ctx.fillRect(px + cellSize * 0.1, py + cellSize * 0.44, cellSize * 0.8, cellSize * 0.12);
              break;
            }

            case CellType.PRE_TREATED: {
              ctx.fillStyle = '#0c4a6e';
              ctx.fillRect(px, py, cellSize, cellSize);
              ctx.fillStyle = '#38bdf8';
              ctx.beginPath();
              ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.14, 0, Math.PI * 2);
              ctx.fill();
              break;
            }

            case CellType.OBSTACLE: {
              drawObstacleCell(ctx, obsKind, px, py, cellSize);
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
              ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.12, 0, Math.PI * 2);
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
              ctx.fillStyle = prio >= 3 ? '#67e8f9' : '#34d399';
              ctx.beginPath();
              ctx.arc(px + cellSize * 0.5, py + cellSize * 0.5, cellSize * 0.22, 0, Math.PI * 2);
              ctx.fill();
              break;
            }
          }
        }

        if (showElevationOverlay && elev > 0 && cell !== CellType.OBSTACLE) {
          ctx.fillStyle = `rgba(56, 189, 248, ${Math.min(0.42, elev * 0.1)})`;
          ctx.fillRect(px, py, cellSize, cellSize);
        }

        if ((showSectorsAndCut || inspectedUavId !== null) && sectorOwner && cell !== CellType.OBSTACLE) {
          const ownerId = sectorOwner[idx];
          if (inspectedUavId !== null) {
            if (ownerId === inspectedUavId) {
              ctx.fillStyle = dockPalette[ownerId % 4];
              ctx.globalAlpha = 0.24;
              ctx.fillRect(px, py, cellSize, cellSize);
              ctx.globalAlpha = 1.0;
            }
          } else if (ownerId >= 0 && ownerId < 4) {
            ctx.fillStyle = dockPalette[ownerId];
            ctx.globalAlpha = 0.2;
            ctx.fillRect(px, py, cellSize, cellSize);
            ctx.globalAlpha = 1.0;
          }
        }

        if (bottleneckSet && bottleneckSet.has(idx)) {
          ctx.strokeStyle = '#f43f5e';
          ctx.lineWidth = 1.6;
          ctx.strokeRect(px + 1, py + 1, cellSize - 2, cellSize - 2);
        }
      }
    }

    // 2. Docking Hub Borders & Active Selection Ring
    const hubs = grid.getDockHubs();
    for (let i = 0; i < hubs.length; i++) {
      const hub = hubs[i];
      const hx = hub.startX * cellSize;
      const hy = hub.startY * cellSize;
      const hw = hub.width * cellSize;
      const hh = hub.height * cellSize;
      const isSelectedDock = !compact && activeDockPreviewIdx === i;
      const isActiveForFleet = dockAssignments
        ? dockAssignments.slice(0, activeFleetSize).includes(i)
        : i < activeFleetSize;

      ctx.strokeStyle = isSelectedDock
        ? '#fbbf24'
        : isActiveForFleet
        ? 'rgba(6, 182, 212, 0.85)'
        : 'rgba(100, 116, 139, 0.55)';
      ctx.lineWidth = isSelectedDock ? 2.5 : 1.5;
      ctx.strokeRect(hx + 1, hy + 1, hw - 2, hh - 2);

      const cx = (hub.startX + 1.5) * cellSize;
      const cy = (hub.startY + 1.5) * cellSize;
      ctx.fillStyle = isSelectedDock
        ? '#fde68a'
        : isActiveForFleet
        ? 'rgba(186, 230, 253, 0.92)'
        : 'rgba(148, 163, 184, 0.65)';
      ctx.font = `bold ${Math.max(9, Math.round(cellSize * 0.58))}px 'JetBrains Mono', monospace`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(DOCK_LABELS[i] ?? hub.id, cx, cy);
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

    // 5. Active Planned Return / Rush Paths & Inspected UAV Future/Return Overlay
    for (const uav of uavs) {
      if (uav.plannedPath.length > 0) {
        ctx.strokeStyle = uav.status === 'RETURNING' ? '#fbbf24' : '#f43f5e';
        ctx.lineWidth = 1.6;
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

    if (!compact && inspectedRemainingPath && inspectedRemainingPath.length > 1) {
      ctx.strokeStyle = '#f8fafc';
      ctx.globalAlpha = 0.78;
      ctx.lineWidth = Math.max(1.6, cellSize * 0.14);
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      inspectedRemainingPath.forEach((pt, idx) => {
        const px = (pt.x + 0.5) * cellSize;
        const py = (pt.y + 0.5) * cellSize;
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1.0;
    }

    if (!compact && inspectedReturnPath && inspectedReturnPath.length > 1) {
      ctx.strokeStyle = '#fbbf24';
      ctx.globalAlpha = 0.85;
      ctx.lineWidth = 1.8;
      ctx.setLineDash([5, 3]);
      ctx.beginPath();
      inspectedReturnPath.forEach((pt, idx) => {
        const px = (pt.x + 0.5) * cellSize;
        const py = (pt.y + 0.5) * cellSize;
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1.0;
    }

    // 5b. Wind-Flow Vector Overlay
    if (!compact && showWindVectors && windConfig && windConfig.windStrength > 0) {
      const [wx, wy] = HEADING_DELTAS[windConfig.windDirection];
      const arrowLen = cellSize * (0.9 + windConfig.windStrength * 1.1);
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.52)';
      ctx.fillStyle = 'rgba(56, 189, 248, 0.65)';
      ctx.lineWidth = 1.3;
      for (let gy = 4; gy < H; gy += 6) {
        for (let gx = 4; gx < W; gx += 6) {
          const cx = (gx + 0.5) * cellSize;
          const cy = (gy + 0.5) * cellSize;
          const x0 = cx - wx * arrowLen * 0.5;
          const y0 = cy - wy * arrowLen * 0.5;
          const x1 = cx + wx * arrowLen * 0.5;
          const y1 = cy + wy * arrowLen * 0.5;
          ctx.beginPath();
          ctx.moveTo(x0, y0);
          ctx.lineTo(x1, y1);
          ctx.stroke();
          // Arrowhead
          const pxPerp = -wy * cellSize * 0.24;
          const pyPerp = wx * cellSize * 0.24;
          ctx.beginPath();
          ctx.moveTo(x1, y1);
          ctx.lineTo(x1 - wx * cellSize * 0.34 + pxPerp, y1 - wy * cellSize * 0.34 + pyPerp);
          ctx.lineTo(x1 - wx * cellSize * 0.34 - pxPerp, y1 - wy * cellSize * 0.34 - pyPerp);
          ctx.closePath();
          ctx.fill();
        }
      }
    }

    // 6. Active UAV Markers
    for (const uav of uavs) {
      const cx = (uav.position.x + 0.5) * cellSize;
      const cy = (uav.position.y + 0.5) * cellSize;
      const radius = cellSize * 0.44;
      const isFaulted = uav.status === 'FAULTED';
      const isInspected = !compact && inspectedUavId === uav.id;

      if (isInspected) {
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(cx, cy, radius + 5, 0, Math.PI * 2);
        ctx.stroke();
      }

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
      ctx.fillText(isFaulted ? '!' : DOCK_LABELS[uav.id] ?? uav.dockId[0], cx, cy);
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

    // 8. Persistent Multi-Cell Area Selection Marquee
    if (!compact && selectedCells.length > 0) {
      ctx.fillStyle = 'rgba(34, 211, 238, 0.24)';
      ctx.strokeStyle = '#22d3ee';
      ctx.lineWidth = 1.4;
      for (const p of selectedCells) {
        ctx.fillRect(p.x * cellSize, p.y * cellSize, cellSize, cellSize);
        ctx.strokeRect(p.x * cellSize + 0.5, p.y * cellSize + 0.5, cellSize - 1, cellSize - 1);
      }
    }

    // 8b. Phase 1 Autonomous Scout LiDAR Swath & Progressive Map Discovery (1-4 Scout UAVs)
    if (scoutSurveyOverlay) {
      const { position, uavPositions, swathRadius, discoveredMask } = scoutSurveyOverlay;
      ctx.fillStyle = 'rgba(2, 6, 23, 0.56)';
      for (let y = 0; y < grid.height; y++) {
        for (let x = 0; x < grid.width; x++) {
          if (discoveredMask[y * grid.width + x] === 0) {
            ctx.fillRect(x * cellSize, y * cellSize, cellSize, cellSize);
          }
        }
      }
      const scouts = uavPositions && uavPositions.length > 0
        ? uavPositions
        : [{ id: 0, position, heading: scoutSurveyOverlay.heading }];
      const swSize = (swathRadius * 2 + 1) * cellSize;
      for (const sc of scouts) {
        const swX = (sc.position.x - swathRadius) * cellSize;
        const swY = (sc.position.y - swathRadius) * cellSize;
        ctx.fillStyle = 'rgba(34, 211, 238, 0.20)';
        ctx.strokeStyle = '#22d3ee';
        ctx.lineWidth = 2;
        ctx.fillRect(swX, swY, swSize, swSize);
        ctx.strokeRect(swX + 1, swY + 1, swSize - 2, swSize - 2);

        const scx = (sc.position.x + 0.5) * cellSize;
        const scy = (sc.position.y + 0.5) * cellSize;
        ctx.fillStyle = '#0f172a';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.arc(scx, scy, cellSize * 0.44, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = '#e0f2fe';
        ctx.font = `bold ${Math.max(8, Math.round(cellSize * 0.38))}px 'JetBrains Mono', monospace`;
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(`S${sc.id + 1}`, scx, scy);
      }
    }

    // 8c. 2D Cross-Section Slice Indicator Line
    if (!compact && transectRowY !== null && transectRowY >= 0 && transectRowY < grid.height) {
      const sy = (transectRowY + 0.5) * cellSize;
      ctx.save();
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      ctx.moveTo(0, sy);
      ctx.lineTo(grid.width * cellSize, sy);
      ctx.stroke();
      ctx.restore();
    }

    // 9. Hover / Dock Relocation / Brush Footprint / Stroke Preview
    if (!compact && dockPreviewCenter) {
      const { cx, cy, valid, dockIdx } = dockPreviewCenter;
      ctx.strokeStyle = valid ? '#22d3ee' : '#ef4444';
      ctx.fillStyle = valid ? 'rgba(34, 211, 238, 0.28)' : 'rgba(239, 68, 68, 0.32)';
      ctx.lineWidth = 2.2;
      ctx.fillRect((cx - 1) * cellSize, (cy - 1) * cellSize, cellSize * 3, cellSize * 3);
      ctx.strokeRect(
        (cx - 1) * cellSize + 1,
        (cy - 1) * cellSize + 1,
        cellSize * 3 - 2,
        cellSize * 3 - 2
      );
      ctx.fillStyle = valid ? '#cffafe' : '#fecaca';
      ctx.font = `bold ${Math.max(9, Math.round(cellSize * 0.55))}px 'JetBrains Mono', monospace`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(DOCK_LABELS[dockIdx] ?? 'D', (cx + 0.5) * cellSize, (cy + 0.5) * cellSize);
    } else if (!compact && hoveredCoords && previewCells.length > 0) {
      const isAreaSelect = dragModeRef.current === 'AREA_SELECT' || (toolMode === 'SELECT' && !isRightDragging);
      const isRemove = effectiveBrush === 'CLEAR_ALL';
      const isObs =
        effectiveBrush === 'OBS_NFZ' ||
        effectiveBrush === 'OBS_TREE' ||
        effectiveBrush === 'OBS_PYLON' ||
        effectiveBrush === 'OBS_ROCK';
      const isSprayed = effectiveBrush === 'PRE_TREATED';
      const fillCol = isAreaSelect
        ? 'rgba(34, 211, 238, 0.25)'
        : isRemove
        ? 'rgba(16, 185, 129, 0.35)'
        : isObs
        ? 'rgba(244, 63, 94, 0.35)'
        : isSprayed
        ? 'rgba(56, 189, 248, 0.35)'
        : 'rgba(250, 204, 21, 0.28)';
      const strokeCol = isAreaSelect
        ? '#22d3ee'
        : isRemove
        ? '#34d399'
        : isObs
        ? '#fb7185'
        : isSprayed
        ? '#38bdf8'
        : '#facc15';

      ctx.fillStyle = fillCol;
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = 1.6;
      for (const p of previewCells) {
        ctx.fillRect(p.x * cellSize, p.y * cellSize, cellSize, cellSize);
        ctx.strokeRect(p.x * cellSize + 0.5, p.y * cellSize + 0.5, cellSize - 1, cellSize - 1);
      }
    }
  }, [
    grid,
    scoutMap,
    viewLayer,
    showGridLines,
    showTrails,
    showSectorsAndCut,
    showWindVectors,
    showElevationOverlay,
    effectivePath,
    inspectedUavId,
    inspectedRemainingPath,
    inspectedReturnPath,
    windConfig,
    dockAssignments,
    hoveredCoords,
    previewCells,
    selectedCells,
    dockPreviewCenter,
    activeDockPreviewIdx,
    activeFleetSize,
    toolMode,
    isRightDragging,
    effectiveBrush,
    uavs,
    trails,
    sectorOwner,
    bottleneckIndices,
    compact,
    scoutSurveyOverlay,
    transectRowY,
  ]);

  useEffect(() => {
    renderField();
    const handleResize = () => renderField();
    window.addEventListener('resize', handleResize);
    return () => window.removeEventListener('resize', handleResize);
  }, [renderField]);

  const getCoordsFromClient = useCallback(
    (clientX: number, clientY: number, clamp = false): Coordinates | null => {
      const canvas = canvasRef.current;
      if (!canvas) return null;
      const rect = canvas.getBoundingClientRect();
      if (rect.width === 0 || rect.height === 0) return null;
      let x = Math.floor(((clientX - rect.left) / rect.width) * grid.width);
      let y = Math.floor(((clientY - rect.top) / rect.height) * grid.height);
      if (clamp) {
        x = Math.max(0, Math.min(grid.width - 1, x));
        y = Math.max(0, Math.min(grid.height - 1, y));
        return { x, y };
      }
      return grid.isInBounds(x, y) ? { x, y } : null;
    },
    [grid]
  );

  const addStrokeCells = useCallback((cells: Coordinates[]) => {
    for (const c of cells) {
      strokeCellsMapRef.current.set(c.y * grid.width + c.x, c);
    }
    setStrokePreviewVersion((v) => v + 1);
  }, [grid]);

  const commitDrag = useCallback(
    (endCoords: Coordinates | null, shiftKey = false) => {
      const mode = dragModeRef.current;
      if (mode === 'NONE') return;

      const anchor = dragAnchorRef.current;
      const endPt = endCoords ?? hoveredRef.current ?? anchor;

      if (mode === 'DOCK_DRAG') {
        const dockIdx = draggingDockIdxRef.current;
        if (dockIdx !== null && endPt) {
          if (didDockDragMoveRef.current) {
            onRelocateDock?.(dockIdx, endPt.x, endPt.y);
          } else {
            onSelectDock?.(moveDockIndex === dockIdx ? null : dockIdx);
          }
        }
      } else if (mode === 'AREA_SELECT' && anchor && endPt) {
        if (anchor.x !== endPt.x || anchor.y !== endPt.y) {
          const box = getBoxCells(anchor, endPt);
          if (shiftKey && selectedCells.length > 0) {
            const map = new Map<number, Coordinates>();
            for (const c of selectedCells) map.set(c.y * grid.width + c.x, c);
            for (const c of box) map.set(c.y * grid.width + c.x, c);
            onSelectArea?.(Array.from(map.values()));
          } else {
            onSelectArea?.(box);
          }
        } else if (!shiftKey && selectedCells.length > 0) {
          onSelectArea?.([]);
        }
      } else if ((mode === 'PAINT_LEFT' || mode === 'PAINT_RIGHT') && anchor && endPt) {
        const brushToUse: DesignerBrush = mode === 'PAINT_RIGHT' ? 'CLEAR_ALL' : activeBrush;
        let cells: Coordinates[] = [];
        if (brushShape === 'LINE') {
          cells = getLineCells(anchor, endPt);
        } else if (brushShape === 'BOX') {
          cells = getBoxCells(anchor, endPt);
        } else {
          cells = Array.from(strokeCellsMapRef.current.values());
        }
        if (cells.length > 0) {
          onApplyEditCells?.(cells, brushToUse);
        }
      }

      dragModeRef.current = 'NONE';
      dragAnchorRef.current = null;
      draggingDockIdxRef.current = null;
      didDockDragMoveRef.current = false;
      strokeCellsMapRef.current.clear();
      setActiveDragDockIdx(null);
      setDragAnchor(null);
      setIsRightDragging(false);
      setStrokePreviewVersion((v) => v + 1);
    },
    [
      activeBrush,
      brushShape,
      grid,
      moveDockIndex,
      onApplyEditCells,
      onRelocateDock,
      onSelectArea,
      onSelectDock,
      selectedCells,
    ]
  );

  // Finish active drag cleanly even if pointer leaves canvas before mouseup
  useEffect(() => {
    if (compact) return;
    const onWindowMouseUp = (e: MouseEvent) => {
      if (dragModeRef.current === 'NONE') return;
      const pt = getCoordsFromClient(e.clientX, e.clientY, true);
      commitDrag(pt, e.shiftKey);
    };
    window.addEventListener('mouseup', onWindowMouseUp);
    return () => window.removeEventListener('mouseup', onWindowMouseUp);
  }, [compact, commitDrag, getCoordsFromClient]);

  const handleMouseDown = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (compact) return;
    const pt = getCoordsFromClient(e.clientX, e.clientY);
    if (!pt) return;

    // Right-click always cancels dock move or erases cells
    if (e.button === 2) {
      if (moveDockIndex !== null) {
        onSelectDock?.(null);
        return;
      }
      dragModeRef.current = 'PAINT_RIGHT';
      dragAnchorRef.current = pt;
      setIsRightDragging(true);
      if (brushShape === 'LINE' || brushShape === 'BOX') {
        setDragAnchor(pt);
      } else {
        strokeCellsMapRef.current.clear();
        addStrokeCells(getBrushFootprint(pt, brushShape, grid));
      }
      return;
    }

    if (e.button !== 0) return;

    // Shift+Click tests BFS path from Alpha Dock
    if (e.shiftKey && toolMode === 'SELECT' && moveDockIndex === null) {
      if (testPathTarget?.x === pt.x && testPathTarget?.y === pt.y) {
        setTestPathTarget(null);
      } else {
        setTestPathTarget(pt);
      }
      return;
    }

    // If a dock is already selected for relocation, clicking places it (or dragging moves it)
    if (moveDockIndex !== null) {
      dragModeRef.current = 'DOCK_DRAG';
      draggingDockIdxRef.current = moveDockIndex;
      didDockDragMoveRef.current = true;
      setActiveDragDockIdx(moveDockIndex);
      return;
    }

    // In SELECT mode, clicking a UAV inspects its trajectory; clicking/dragging any 3x3 dock moves it
    if (toolMode === 'SELECT') {
      const hitUav = uavs.find(
        (u) => Math.abs(u.position.x - pt.x) <= 1 && Math.abs(u.position.y - pt.y) <= 1
      );
      if (hitUav && grid.getDockIndexAt(pt.x, pt.y) === -1) {
        setInspectedUavId((prev) => (prev === hitUav.id ? null : hitUav.id));
        return;
      }

      const hitDock = grid.getDockIndexAt(pt.x, pt.y);
      if (hitDock !== -1) {
        dragModeRef.current = 'DOCK_DRAG';
        dragAnchorRef.current = pt;
        draggingDockIdxRef.current = hitDock;
        didDockDragMoveRef.current = false;
        setActiveDragDockIdx(hitDock);
        return;
      }

      dragModeRef.current = 'AREA_SELECT';
      dragAnchorRef.current = pt;
      setDragAnchor(pt);
      return;
    }

    // PAINT mode
    dragModeRef.current = 'PAINT_LEFT';
    dragAnchorRef.current = pt;
    if (brushShape === 'LINE' || brushShape === 'BOX') {
      setDragAnchor(pt);
    } else {
      strokeCellsMapRef.current.clear();
      addStrokeCells(getBrushFootprint(pt, brushShape, grid));
    }
  };

  const handleMouseMove = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (compact) return;
    const pt = getCoordsFromClient(e.clientX, e.clientY);
    setHoveredCoords(pt);
    if (!pt) return;

    if (dragModeRef.current === 'DOCK_DRAG' && dragAnchorRef.current) {
      if (pt.x !== dragAnchorRef.current.x || pt.y !== dragAnchorRef.current.y) {
        didDockDragMoveRef.current = true;
      }
      return;
    }

    if (
      (dragModeRef.current === 'PAINT_LEFT' || dragModeRef.current === 'PAINT_RIGHT') &&
      brushShape !== 'LINE' &&
      brushShape !== 'BOX'
    ) {
      addStrokeCells(getBrushFootprint(pt, brushShape, grid));
    }
  };

  const hoveredCellType = hoveredCoords ? grid.getCell(hoveredCoords.x, hoveredCoords.y) : null;
  const hoveredIdx = hoveredCoords ? grid.getIndex(hoveredCoords.x, hoveredCoords.y) : 0;
  const hoveredPrio = hoveredCoords ? grid.getPriorityByIndex(hoveredIdx) : 1;
  const hoveredDosage = hoveredCoords ? grid.getDosageByIndex(hoveredIdx) : 1;
  const hoveredElev = hoveredCoords ? grid.getElevationByIndex(hoveredIdx) : 0;
  const hoveredCanopy = hoveredCoords ? grid.getCanopyHeightByIndex(hoveredIdx) : 0;
  const hoveredObsKind = hoveredCoords ? grid.getObstacleKindByIndex(hoveredIdx) : ObstacleKind.NONE;
  const hoveredDockIdx = hoveredCoords ? grid.getDockIndexAt(hoveredCoords.x, hoveredCoords.y) : -1;
  const hoveredScout = hoveredCoords && scoutMap ? scoutMap.cells[hoveredIdx] : null;
  const startPt = effectivePath?.[0];
  const endPt = effectivePath?.[effectivePath.length - 1];

  const getStatusHint = () => {
    if (moveDockIndex !== null) {
      return `Click or drag anywhere to move Dock ${DOCK_LABELS[moveDockIndex]} (Esc to cancel)`;
    }
    if (toolMode === 'SELECT') {
      return 'Click/drag a Dock to move • Drag grid to select area • Right-drag erases';
    }
    return 'Left-click/drag to paint • Right-click/drag erases • Keys: A/T/P/K/S/H/R';
  };

  return (
    <div className="flex flex-col items-center w-full">
      {!compact && (
        <div className="flex flex-wrap items-center justify-between gap-2 w-full px-3 py-2 bg-slate-900/90 border border-slate-800 rounded-t-xl">
          <div className="flex items-center space-x-2 text-xs font-mono text-slate-300">
            <Compass className="w-3.5 h-3.5 text-emerald-400" />
            <span className="font-semibold text-slate-200">40×40 Field</span>
            <span className="text-slate-600">•</span>
            <span className="text-slate-400 text-[11px] hidden sm:inline">{getStatusHint()}</span>
          </div>

          <div className="flex items-center space-x-1.5 flex-wrap">
            {scoutMap && (
              <button
                type="button"
                onClick={() =>
                  setViewLayer((v) =>
                    v === 'OPERATIONAL' ? 'NDVI' : v === 'NDVI' ? 'PEST_WEED' : 'OPERATIONAL'
                  )
                }
                className={`flex items-center space-x-1 px-2 py-1 text-[11px] font-mono rounded transition-colors ${
                  viewLayer !== 'OPERATIONAL'
                    ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40'
                    : 'bg-slate-800 text-slate-300 border border-slate-700'
                }`}
                title="Cycle Scout Telemetry Layer (Spray Map / NDVI / Pest & Weed)"
              >
                <Eye className="w-3 h-3" />
                <span>
                  {viewLayer === 'OPERATIONAL'
                    ? 'Spray Map'
                    : viewLayer === 'NDVI'
                    ? 'NDVI Scan'
                    : 'Pest/Weed'}
                </span>
              </button>
            )}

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
              title="Show flow-balanced sectors & Min-Cut bottlenecks"
            >
              <Layers className="w-3 h-3" />
              <span>Sectors</span>
            </button>

            <button
              type="button"
              onClick={() => setShowWindVectors(!showWindVectors)}
              className={`flex items-center space-x-1 px-2 py-1 text-[11px] font-mono rounded transition-colors ${
                showWindVectors
                  ? 'bg-slate-800 text-sky-300 border border-sky-500/30'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
              title="Show directional wind vectors across the field"
            >
              <Wind className="w-3 h-3" />
              <span>Wind</span>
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
                <span>Clear Path</span>
              </button>
            )}
          </div>
        </div>
      )}

      <div
        className={`relative w-full aspect-square bg-slate-950 border border-slate-800 shadow-2xl overflow-hidden ${
          compact
            ? 'rounded-lg'
            : moveDockIndex !== null || activeDragDockIdx !== null
            ? 'border-t-0 cursor-move'
            : toolMode === 'SELECT'
            ? 'border-t-0 cursor-pointer'
            : 'border-t-0 cursor-crosshair'
        }`}
      >
        <canvas
          ref={canvasRef}
          onContextMenu={(e) => e.preventDefault()}
          onMouseDown={handleMouseDown}
          onMouseMove={handleMouseMove}
          onMouseLeave={() => {
            if (dragModeRef.current === 'NONE') {
              setHoveredCoords(null);
            }
          }}
          className="w-full h-full block"
        />

        {!compact && inspectedUav && (
          <div className="absolute top-2 left-2 px-2.5 py-1.5 bg-slate-900/95 border border-cyan-500/50 rounded-lg text-[10px] font-mono text-slate-200 flex items-center gap-2 shadow-lg">
            <span
              className="w-2 h-2 rounded-full shrink-0"
              style={{ backgroundColor: inspectedUav.color }}
            />
            <span className="font-bold text-white">{inspectedUav.name}</span>
            <span className="text-emerald-300">
              Batt {Math.round((inspectedUav.battery / Math.max(1, inspectedUav.maxBattery)) * 100)}%
            </span>
            <span className="text-cyan-300">Tank {inspectedUav.tank.toFixed(1)}L</span>
            <span className="text-amber-300">
              {inspectedRemainingPath ? `${inspectedRemainingPath.length - 1} steps left` : 'At end'}
            </span>
            <button
              type="button"
              onClick={() => setInspectedUavId(null)}
              className="p-0.5 text-slate-400 hover:text-white"
              title="Close UAV Inspector (Esc)"
            >
              <X className="w-3 h-3" />
            </button>
          </div>
        )}

        {!compact && windConfig && (() => {
          const wPreset = WEATHER_PRESETS[windConfig.weatherPreset ?? (windConfig.windStrength === 0 ? 'CLEAR_CALM' : 'MODERATE_BREEZE')];
          const tempC = windConfig.tempCelsius ?? wPreset.tempCelsius;
          const rh = windConfig.humidityPercent ?? wPreset.humidityPercent;
          return (
            <div className="absolute top-2 right-2 px-2.5 py-1 bg-slate-900/90 border border-slate-700/80 rounded-lg text-[11px] font-mono text-sky-300 flex items-center gap-1.5 pointer-events-none">
              <Wind className="w-3 h-3" />
              <span>
                {wPreset.shortLabel} • {tempC}°C {rh}%RH •{' '}
                {windConfig.windStrength > 0
                  ? `${WIND_LABELS[windConfig.windDirection]} ${Math.round(windConfig.windStrength * 100)}%`
                  : 'Calm'}
              </span>
            </div>
          );
        })()}

        {!compact && hoveredCoords && (
          <div className="absolute bottom-2 left-2 px-2.5 py-1 bg-slate-900/95 border border-slate-700/80 rounded-lg text-[11px] font-mono pointer-events-none text-slate-200 flex flex-wrap items-center gap-2.5">
            <span className="text-cyan-300 font-semibold">
              ({hoveredCoords.x},{hoveredCoords.y})
            </span>

            {dockPreviewCenter && (
              <span
                className={`font-semibold ${
                  dockPreviewCenter.valid ? 'text-cyan-300' : 'text-red-400'
                }`}
              >
                {dockPreviewCenter.valid
                  ? `Place Dock ${DOCK_LABELS[dockPreviewCenter.dockIdx]} at (${dockPreviewCenter.cx},${dockPreviewCenter.cy})`
                  : 'Overlap! Move away from other docks'}
              </span>
            )}

            {!dockPreviewCenter && dragAnchor && (
              <span className="text-amber-300 font-semibold">
                {brushShape === 'LINE' && dragModeRef.current !== 'AREA_SELECT'
                  ? `Line ${previewCells.length}c`
                  : `${Math.abs(hoveredCoords.x - dragAnchor.x) + 1}×${Math.abs(hoveredCoords.y - dragAnchor.y) + 1} (${previewCells.length}c)`}
              </span>
            )}

            {!dockPreviewCenter && (
              <span className="text-slate-300">
                {hoveredCellType === CellType.UNCOV_CROP &&
                  (hoveredCanopy > 0
                    ? `Mid Tree (~${hoveredCanopy >= 2 ? 3 : 2}m, ${hoveredDosage.toFixed(1)}x spray${hoveredPrio >= 3 ? ', Prio 3' : ''})`
                    : hoveredDosage >= 2.5 || hoveredPrio >= 3
                    ? `Hotspot (${hoveredDosage.toFixed(1)}x dose, Prio 3)`
                    : hoveredDosage >= 1.5
                    ? `High Need (${hoveredDosage.toFixed(1)}x dose)`
                    : hoveredDosage <= 0.6
                    ? `Low Need (${hoveredDosage.toFixed(1)}x dose)`
                    : 'Standard Crop (1.0x)')}
                {hoveredCellType === CellType.FALLOW && 'Fallow / Track'}
                {hoveredCellType === CellType.PRE_TREATED && 'Already Sprayed / Protected (Transit)'}
                {hoveredCellType === CellType.OBSTACLE &&
                  (hoveredObsKind !== ObstacleKind.NONE
                    ? OBSTACLE_KIND_META[hoveredObsKind].label
                    : 'Obstacle')}
                {hoveredCellType === CellType.DOCKING_HUB &&
                  `Dock ${hoveredDockIdx >= 0 ? DOCK_LABELS[hoveredDockIdx] : ''} (Click/Drag to move)`}
                {hoveredCellType === CellType.TREATED_CROP && 'Sprayed Crop'}
              </span>
            )}

            {hoveredScout && (
              <>
                <span className="text-emerald-300">NDVI:{hoveredScout.ndvi.toFixed(2)}</span>
                <span className="text-cyan-300">
                  CHM:{hoveredScout.chmMeters.toFixed(2)}m (DSM {hoveredScout.dsmMeters.toFixed(1)} - DTM {hoveredScout.dtmMeters.toFixed(1)})
                </span>
                <span className="text-amber-300">
                  Z_spray:{hoveredScout.flightClearanceMeters.toFixed(1)}m
                </span>
                {hoveredScout.sensorMethod === 'MULTI_RETURN_LIDAR' && hoveredScout.lidarDeltaNs !== undefined && (
                  <span className="text-sky-200">Δt:{hoveredScout.lidarDeltaNs.toFixed(1)}ns</span>
                )}
                {hoveredScout.sensorMethod === 'RGB_SFM_PARALLAX' && hoveredScout.sfmDisparityPx !== undefined && (
                  <span className="text-sky-200">Δpx:{hoveredScout.sfmDisparityPx.toFixed(0)}px</span>
                )}
                {hoveredScout.sensorMethod === 'DAY0_DTM_TOF' && (
                  <span className="text-sky-200">ToF:{hoveredScout.tofRangeMeters.toFixed(1)}m</span>
                )}
                {hoveredScout.sensorMethod === 'SOLAR_SHADOW' && hoveredScout.shadowLengthMeters !== undefined && (
                  <span className="text-sky-200">L_shad:{hoveredScout.shadowLengthMeters.toFixed(2)}m</span>
                )}
              </>
            )}
            <span className="text-sky-300">
              DTM:{(hoveredElev * 1.5).toFixed(1)}m{hoveredCanopy > 0 ? ` (Tier ${hoveredCanopy})` : ''}
            </span>
          </div>
        )}
      </div>

      {/* Compact Color Legend */}
      {!compact && (
        <div className="w-full px-3 py-1.5 bg-slate-900/90 border border-t-0 border-slate-800 rounded-b-xl flex flex-wrap items-center gap-x-3 gap-y-1 text-[10px] font-mono text-slate-400">
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#991b1b] border border-[#ef4444]" />
            <span>NFZ</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-full bg-[#15803d] border border-[#22c55e]" />
            <span>Tree</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#475569] border border-[#cbd5e1]" />
            <span>Pylon</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#57534e] border border-[#d6d3d1]" />
            <span>Rock/Wall</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#075985] border border-[#38bdf8]" />
            <span>Protected</span>
          </span>
          <span className="text-slate-700">|</span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#166534]" />
            <span>Crop</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-full bg-[#0f766e] border border-[#86efac]" />
            <span>Mid Tree (Spray)</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-full bg-[#fb7185]" />
            <span>Hotspot 3x</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#292524] border border-slate-600" />
            <span>Track</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#064e3b] border border-[#34d399]" />
            <span>Sprayed</span>
          </span>
          <span className="flex items-center gap-1">
            <span className="w-2.5 h-2.5 rounded-sm bg-[#1e293b] border border-[#06b6d4]" />
            <span>Dock</span>
          </span>
        </div>
      )}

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
          Target ({testPathTarget.x},{testPathTarget.y}) is an obstacle or unreachable from Dock A.
        </div>
      )}
    </div>
  );
};
