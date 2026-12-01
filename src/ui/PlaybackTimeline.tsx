import React from 'react';
import { Wind, AlertOctagon, Ban, BatteryCharging, Radio, X } from 'lucide-react';

export interface TimelineEventMarker {
  id: string;
  tick: number;
  kind: 'WIND' | 'FAULT' | 'NFZ' | 'REFILL' | 'CMD';
  label: string;
}

interface PlaybackTimelineProps {
  frameIndex: number;
  maxFrameIndex: number;
  onSeek: (tick: number) => void;
  events: TimelineEventMarker[];
  canScheduleNfz: boolean;
  scheduleNfzMode: boolean;
  onToggleScheduleNfzMode: () => void;
  nfzTargetTick: number;
  onChangeNfzTargetTick: (tick: number) => void;
  hasDynamicNfz: boolean;
  dynamicNfzCellCount: number;
  dynamicNfzTick?: number;
  onClearDynamicNfz: () => void;
}

const KIND_STYLE: Record<
  TimelineEventMarker['kind'],
  { color: string; pillCls: string; icon: React.ReactNode }
> = {
  WIND: {
    color: '#38bdf8',
    pillCls: 'bg-sky-500/15 text-sky-300 border-sky-500/40 hover:bg-sky-500/25',
    icon: <Wind className="w-3 h-3" />,
  },
  FAULT: {
    color: '#ef4444',
    pillCls: 'bg-red-500/15 text-red-300 border-red-500/40 hover:bg-red-500/25',
    icon: <AlertOctagon className="w-3 h-3" />,
  },
  NFZ: {
    color: '#fb7185',
    pillCls: 'bg-rose-500/20 text-rose-200 border-rose-500/50 hover:bg-rose-500/30',
    icon: <Ban className="w-3 h-3" />,
  },
  REFILL: {
    color: '#22d3ee',
    pillCls: 'bg-cyan-500/15 text-cyan-300 border-cyan-500/40 hover:bg-cyan-500/25',
    icon: <BatteryCharging className="w-3 h-3" />,
  },
  CMD: {
    color: '#fbbf24',
    pillCls: 'bg-amber-500/15 text-amber-300 border-amber-500/40 hover:bg-amber-500/25',
    icon: <Radio className="w-3 h-3" />,
  },
};

export const PlaybackTimeline: React.FC<PlaybackTimelineProps> = ({
  frameIndex,
  maxFrameIndex,
  onSeek,
  events,
  canScheduleNfz,
  scheduleNfzMode,
  onToggleScheduleNfzMode,
  nfzTargetTick,
  onChangeNfzTargetTick,
  hasDynamicNfz,
  dynamicNfzCellCount,
  dynamicNfzTick,
  onClearDynamicNfz,
}) => {
  const safeMax = Math.max(1, maxFrameIndex);
  const progressPct = Math.max(0, Math.min(100, (frameIndex / safeMax) * 100));

  const majorEvents = events.filter((ev) => ev.kind !== 'REFILL');
  const refillEvents = events.filter((ev) => ev.kind === 'REFILL');

  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3 flex flex-col gap-2.5 text-[11px] font-mono">
      {/* Top Row: Tick Counter + Schedule Mid-Flight NFZ Action */}
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          <span className="text-slate-400">Timeline:</span>
          <span className="px-2 py-0.5 rounded bg-slate-950 border border-slate-800 text-cyan-300 font-bold">
            Tick {frameIndex} / {maxFrameIndex}
          </span>
          <span className="text-slate-500">({progressPct.toFixed(0)}%)</span>
        </div>

        {canScheduleNfz && (
          <div className="flex items-center gap-1.5 flex-wrap">
            <button
              type="button"
              onClick={onToggleScheduleNfzMode}
              className={`flex items-center gap-1.5 px-2.5 py-1 rounded-lg border transition-colors ${
                scheduleNfzMode
                  ? 'bg-rose-500/25 text-rose-200 border-rose-500/60 font-semibold'
                  : 'bg-slate-950 text-slate-300 border-slate-800 hover:border-rose-500/40 hover:text-rose-200'
              }`}
              title="Schedule dynamic mid-flight No-Fly Zone obstacles at a specific tick"
            >
              <Ban className="w-3 h-3 text-rose-400" />
              <span>{scheduleNfzMode ? 'Drawing Mid-Flight NFZ' : '+ Mid-Flight NFZ'}</span>
            </button>

            {hasDynamicNfz && (
              <button
                type="button"
                onClick={onClearDynamicNfz}
                className="flex items-center gap-1 px-2 py-1 rounded-lg bg-rose-950/50 hover:bg-rose-900/60 text-rose-200 border border-rose-500/40"
                title={`Remove ${dynamicNfzCellCount} scheduled NFZ cell(s) at tick ${dynamicNfzTick}`}
              >
                <X className="w-3 h-3" />
                <span>
                  Clear NFZ ({dynamicNfzCellCount}c @{dynamicNfzTick}t)
                </span>
              </button>
            )}
          </div>
        )}
      </div>

      {/* Scrubber Track + Event Pins */}
      <div className="relative pt-1 pb-2">
        <div className="relative h-6 flex items-center">
          {/* Background track */}
          <div className="absolute inset-x-0 h-2 bg-slate-950 border border-slate-800 rounded-full overflow-hidden pointer-events-none">
            <div
              className="h-full bg-gradient-to-r from-cyan-500/70 to-emerald-400/80"
              style={{ width: `${progressPct}%` }}
            />
          </div>

          {/* Event markers */}
          {events.map((ev) => {
            const leftPct = Math.max(0, Math.min(100, (ev.tick / safeMax) * 100));
            const st = KIND_STYLE[ev.kind];
            const isRefill = ev.kind === 'REFILL';
            return (
              <button
                key={ev.id}
                type="button"
                onClick={() => onSeek(ev.tick)}
                title={`${ev.label} — click to jump to tick ${ev.tick}`}
                style={{ left: `${leftPct}%`, backgroundColor: st.color }}
                className={`absolute -translate-x-1/2 z-30 rounded-full transition-transform hover:scale-125 ${
                  isRefill
                    ? 'w-2 h-2 top-2 opacity-80 ring-1 ring-slate-950'
                    : 'w-3 h-3 top-1.5 ring-2 ring-slate-950 shadow'
                }`}
              />
            );
          })}

          {/* Range input on top for smooth dragging */}
          <input
            type="range"
            min={0}
            max={maxFrameIndex}
            step={1}
            value={frameIndex}
            onChange={(e) => onSeek(parseInt(e.target.value, 10))}
            aria-label="Mission playback tick scrubber"
            className="relative z-20 w-full h-5 appearance-none bg-transparent cursor-pointer accent-cyan-400"
          />
        </div>
      </div>

      {/* Explicit Schedule Mid-Flight NFZ Bar */}
      {canScheduleNfz && scheduleNfzMode && (
        <div className="bg-rose-950/35 border border-rose-500/40 rounded-lg px-2.5 py-2 flex flex-wrap items-center justify-between gap-2 text-rose-200">
          <div className="flex items-center gap-2 flex-wrap">
            <Ban className="w-3.5 h-3.5 text-rose-400 shrink-0" />
            <span>
              Click or drag on the field to inject dynamic NFZ at Tick:
            </span>
            <input
              type="number"
              min={1}
              max={Math.max(1, maxFrameIndex)}
              value={nfzTargetTick}
              onChange={(e) => {
                const v = parseInt(e.target.value, 10);
                if (!Number.isNaN(v)) {
                  onChangeNfzTargetTick(Math.max(1, Math.min(Math.max(1, maxFrameIndex), v)));
                }
              }}
              className="w-16 bg-slate-950 border border-rose-500/50 rounded px-1.5 py-0.5 text-rose-200 focus:outline-none"
            />
            {frameIndex > 0 && frameIndex !== nfzTargetTick && (
              <button
                type="button"
                onClick={() => onChangeNfzTargetTick(frameIndex)}
                className="px-2 py-0.5 rounded bg-slate-900 border border-slate-700 text-cyan-300 hover:text-white text-[10px]"
              >
                Use Current ({frameIndex}t)
              </button>
            )}
          </div>
          <button
            type="button"
            onClick={onToggleScheduleNfzMode}
            className="px-2 py-0.5 rounded bg-slate-900 border border-slate-700 text-slate-200 hover:text-white text-[10px]"
          >
            Done
          </button>
        </div>
      )}

      {/* Clickable Event Legend & Jump Chips */}
      {(majorEvents.length > 0 || refillEvents.length > 0) && (
        <div className="flex flex-wrap items-center gap-1.5 text-[10px]">
          {majorEvents.map((ev) => {
            const st = KIND_STYLE[ev.kind];
            return (
              <button
                key={ev.id}
                type="button"
                onClick={() => onSeek(ev.tick)}
                className={`flex items-center gap-1 px-2 py-0.5 rounded-md border transition-colors ${st.pillCls}`}
                title={`Jump to tick ${ev.tick}`}
              >
                {st.icon}
                <span>{ev.label}</span>
              </button>
            );
          })}

          {refillEvents.length > 0 && (
            <button
              type="button"
              onClick={() => {
                const nextRefill =
                  refillEvents.find((r) => r.tick > frameIndex) ?? refillEvents[0];
                if (nextRefill) onSeek(nextRefill.tick);
              }}
              className={`flex items-center gap-1 px-2 py-0.5 rounded-md border transition-colors ${KIND_STYLE.REFILL.pillCls}`}
              title="Click to cycle through dock refill/recharge stops"
            >
              {KIND_STYLE.REFILL.icon}
              <span>{refillEvents.length} Refill Stop(s)</span>
            </button>
          )}
        </div>
      )}
    </div>
  );
};
