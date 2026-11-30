import React, { useMemo } from 'react';
import { FieldGrid } from '../simulation/FieldGrid';
import { CellType, Coordinates } from '../simulation/types';
import {
  ALGORITHM_CATALOG,
  MissionResult,
  PlannerAlgorithm,
  WindConfig,
} from '../simulation/plannerTypes';
import { CanvasField } from './CanvasField';
import { Trophy } from 'lucide-react';

interface RaceGridProps {
  baseGrid: FieldGrid;
  missions: Record<PlannerAlgorithm, MissionResult | undefined>;
  selectedAlgos: PlannerAlgorithm[];
  frameIndex: number;
  windConfig: WindConfig;
}

export const RaceGrid: React.FC<RaceGridProps> = ({
  baseGrid,
  missions,
  selectedAlgos,
  frameIndex,
  windConfig,
}) => {
  // Rank finished algorithms by lowest total energy (then makespan)
  const ranks = useMemo(() => {
    const completed = selectedAlgos
      .map((algo) => {
        const m = missions[algo];
        if (!m) return null;
        const finished = frameIndex >= Math.max(0, m.frames.length - 1);
        return finished
          ? { algo, energy: m.metrics.totalEnergy, ticks: m.metrics.makespanTicks }
          : null;
      })
      .filter((x): x is { algo: PlannerAlgorithm; energy: number; ticks: number } => x !== null)
      .sort((a, b) => a.energy - b.energy || a.ticks - b.ticks);

    const map = new Map<PlannerAlgorithm, number>();
    completed.forEach((item, idx) => map.set(item.algo, idx + 1));
    return map;
  }, [missions, selectedAlgos, frameIndex]);

  return (
    <div
      className={`grid gap-3 w-full ${
        selectedAlgos.length === 1
          ? 'grid-cols-1'
          : 'grid-cols-1 md:grid-cols-2'
      }`}
    >
      {selectedAlgos.map((algo) => {
        const mission = missions[algo];
        if (!mission) return null;

        const maxIdx = Math.max(0, mission.frames.length - 1);
        const clampedIdx = Math.min(frameIndex, maxIdx);
        const frame = mission.frames[clampedIdx];
        const finished = frameIndex >= maxIdx;
        const rank = ranks.get(algo);

        // Reconstruct sprayed cells up to clampedIdx
        const g = baseGrid.clone();
        for (let f = 0; f <= clampedIdx; f++) {
          const fr = mission.frames[f];
          if (!fr) continue;
          for (const idx of fr.newlyTreatedIndices) {
            g.setCellByIndex(idx, CellType.TREATED_CROP);
          }
        }

        const trails: Coordinates[][] = mission.fullTrails.map((trail, uIdx) => {
          const steps = frame?.uavs[uIdx]?.stepsTaken ?? 0;
          return trail.slice(0, steps + 1);
        });

        const covPct =
          mission.metrics.totalCropCells > 0
            ? ((frame?.coveredCropCells ?? 0) / mission.metrics.totalCropCells) * 100
            : 100;

        return (
          <div
            key={algo}
            className={`bg-slate-900/90 border rounded-xl p-2.5 flex flex-col gap-2 ${
              rank === 1
                ? 'border-emerald-500/60 shadow-[0_0_20px_rgba(16,185,129,0.15)]'
                : 'border-slate-800'
            }`}
          >
            <div className="flex items-center justify-between text-xs font-mono px-1">
              <div className="flex items-center gap-2">
                <span className="font-bold text-slate-100">
                  {ALGORITHM_CATALOG[algo].shortName}
                </span>
                {rank !== undefined && (
                  <span
                    className={`inline-flex items-center gap-1 px-1.5 py-0.5 rounded text-[10px] font-bold ${
                      rank === 1
                        ? 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40'
                        : 'bg-slate-800 text-slate-300'
                    }`}
                  >
                    {rank === 1 && <Trophy className="w-3 h-3" />}#{rank}
                  </span>
                )}
              </div>
              <div className="flex items-center gap-2 text-[11px]">
                <span className="text-emerald-400">{covPct.toFixed(0)}%</span>
                <span className="text-amber-300">
                  {(frame?.totalEnergy ?? 0).toFixed(0)}E
                </span>
                <span className="text-slate-400">
                  {frame?.totalTurns90 ?? 0}T
                </span>
                <span className="text-cyan-300">
                  {finished ? `${mission.metrics.makespanTicks}t` : `${frame?.tick ?? 0}t`}
                </span>
              </div>
            </div>

            <CanvasField
              grid={g}
              uavs={frame?.uavs ?? []}
              trails={trails}
              windConfig={windConfig}
              compact
            />
          </div>
        );
      })}
    </div>
  );
};
