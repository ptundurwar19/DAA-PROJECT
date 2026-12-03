import React, { useState } from 'react';
import { UAVSnapshot, UavCommand, UavCommandType } from '../simulation/plannerTypes';
import {
  Radio,
  Home,
  PauseCircle,
  PlayCircle,
  Flame,
  AlertOctagon,
  Download,
  Navigation,
} from 'lucide-react';

interface GcsControllerCardProps {
  uavs: UAVSnapshot[];
  currentTick: number;
  commands: UavCommand[];
  onIssueCommand: (uavId: number, type: UavCommandType) => void;
  onClearCommands: () => void;
  onExportQgcPlan: (uavIndex: number) => void;
  onExportMavlink: (uavIndex: number) => void;
}

const STATUS_BADGE: Record<UAVSnapshot['status'], { label: string; cls: string }> = {
  COVERING: { label: 'SPRAYING', cls: 'text-emerald-300 bg-emerald-500/15 border-emerald-500/30' },
  RETURNING: { label: 'RTL', cls: 'text-amber-300 bg-amber-500/15 border-amber-500/30' },
  RECHARGING: { label: 'DOCK SVC', cls: 'text-cyan-300 bg-cyan-500/15 border-cyan-500/30' },
  HOLDING: { label: 'HOLD', cls: 'text-sky-300 bg-sky-500/15 border-sky-500/30' },
  COMPLETED: { label: 'DONE', cls: 'text-slate-300 bg-slate-800 border-slate-700' },
  FAULTED: { label: 'FAULT', cls: 'text-red-300 bg-red-500/20 border-red-500/40' },
};

const PHASE_LABEL: Record<UAVSnapshot['dockServicePhase'], string> = {
  NONE: 'SPRAYING',
  WAITING_PAD: 'PAD QUEUE',
  CHARGING_BATTERY: 'CHARGING BATT',
  REFILLING_TANK: 'REFILLING TANK',
  TURNAROUND: 'HOSE PRIME',
};

export const GcsControllerCard: React.FC<GcsControllerCardProps> = ({
  uavs,
  currentTick,
  commands,
  onIssueCommand,
  onClearCommands,
  onExportQgcPlan,
  onExportMavlink,
}) => {
  const [selectedExportUav, setSelectedExportUav] = useState<number>(0);

  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl p-3.5 flex flex-col gap-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2 text-xs font-mono font-semibold text-slate-200">
          <Radio className="w-4 h-4 text-emerald-400" />
          <span>UAV Ground Control &amp; Mission Export</span>
        </div>

        <div className="flex items-center gap-1.5 text-[10px] font-mono">
          {commands.length > 0 && (
            <button
              type="button"
              onClick={onClearCommands}
              className="px-2 py-0.5 rounded bg-amber-950/50 text-amber-300 border border-amber-500/30 hover:bg-amber-900/50"
            >
              Clear {commands.length} Cmd(s)
            </button>
          )}
          <span className="text-slate-500">Tick {currentTick}</span>
        </div>
      </div>

      {/* Per-Drone Telemetry & Live Commands */}
      <div className="grid grid-cols-1 sm:grid-cols-2 gap-2">
        {uavs.map((uav) => {
          const isFaulted = uav.status === 'FAULTED';
          const isHolding = uav.status === 'HOLDING';
          const isDone = uav.status === 'COMPLETED';
          const isRecharging = uav.status === 'RECHARGING';
          const isCmdDisabled = isFaulted || isDone || isRecharging;
          const batPct = Math.round((uav.battery / Math.max(1, uav.maxBattery)) * 100);
          const tankPct = Math.round((uav.tank / Math.max(1, uav.maxTank)) * 100);
          const badge = STATUS_BADGE[uav.status];
          const liveBadgeLabel =
            uav.status === 'RECHARGING'
              ? `${PHASE_LABEL[uav.dockServicePhase]} (${uav.rechargeTicksLeft}t)`
              : uav.dockServicePhase === 'WAITING_PAD'
              ? 'PAD QUEUE'
              : badge.label;

          return (
            <div
              key={uav.id}
              className={`border rounded-lg p-2.5 text-[10px] font-mono flex flex-col gap-2 ${
                isFaulted ? 'bg-red-950/25 border-red-500/40' : 'bg-slate-950/75 border-slate-800'
              }`}
            >
              <div className="flex items-center justify-between">
                <div className="flex items-center gap-1.5">
                  <span
                    className="w-2 h-2 rounded-full"
                    style={{ backgroundColor: isFaulted ? '#ef4444' : uav.color }}
                  />
                  <span className="font-bold text-slate-100">{uav.name}</span>
                  <span className="text-slate-500">
                    ({uav.position.x},{uav.position.y}) z{uav.elevation}
                  </span>
                </div>
                <span className={`px-1.5 py-0.5 rounded border text-[9px] font-bold ${badge.cls}`}>
                  {liveBadgeLabel}
                </span>
              </div>

              {/* Battery + Tank Bars */}
              <div className="grid grid-cols-2 gap-2">
                <div>
                  <div className="flex justify-between text-slate-400 mb-0.5">
                    <span>Batt</span>
                    <span className={batPct < 25 ? 'text-red-400 font-bold' : 'text-emerald-300'}>
                      {isFaulted ? '0%' : `${batPct}%`}
                    </span>
                  </div>
                  <div className="w-full h-1.5 bg-slate-800 rounded-full overflow-hidden">
                    <div
                      className="h-full transition-all"
                      style={{
                        width: `${isFaulted ? 0 : batPct}%`,
                        backgroundColor: batPct < 25 ? '#ef4444' : '#10b981',
                      }}
                    />
                  </div>
                </div>

                <div>
                  <div className="flex justify-between text-slate-400 mb-0.5">
                    <span>Tank</span>
                    <span className="text-cyan-300">{uav.tank.toFixed(1)}L</span>
                  </div>
                  <div className="w-full h-1.5 bg-slate-800 rounded-full overflow-hidden">
                    <div
                      className="h-full transition-all bg-cyan-400"
                      style={{ width: `${tankPct}%` }}
                    />
                  </div>
                </div>
              </div>

              {/* Live GCS Override Controls */}
              <div className="flex items-center gap-1 pt-0.5">
                <button
                  type="button"
                  disabled={isCmdDisabled}
                  onClick={() => onIssueCommand(uav.id, 'RTL')}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-slate-900 hover:bg-amber-500/20 disabled:opacity-40 text-amber-300 border border-slate-800 hover:border-amber-500/40 transition-colors"
                  title="Command UAV to Return to Launch & Refill now"
                >
                  <Home className="w-2.5 h-2.5" />
                  <span>RTL</span>
                </button>

                <button
                  type="button"
                  disabled={isCmdDisabled}
                  onClick={() => onIssueCommand(uav.id, isHolding ? 'RESUME' : 'HOLD')}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-slate-900 hover:bg-sky-500/20 disabled:opacity-40 text-sky-300 border border-slate-800 hover:border-sky-500/40 transition-colors"
                  title={isHolding ? 'Resume spraying mission' : 'Hold / Hover in place'}
                >
                  {isHolding ? (
                    <>
                      <PlayCircle className="w-2.5 h-2.5" />
                      <span>Resume</span>
                    </>
                  ) : (
                    <>
                      <PauseCircle className="w-2.5 h-2.5" />
                      <span>Hold</span>
                    </>
                  )}
                </button>

                <button
                  type="button"
                  disabled={isCmdDisabled || uav.tank <= 0.05}
                  onClick={() => onIssueCommand(uav.id, 'HOTSPOT_RUSH')}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-slate-900 hover:bg-rose-500/20 disabled:opacity-40 text-rose-300 border border-slate-800 hover:border-rose-500/40 transition-colors"
                  title="Reroute immediately to nearest untreated Pest Hotspot"
                >
                  <Flame className="w-2.5 h-2.5" />
                  <span>Blight</span>
                </button>

                <button
                  type="button"
                  disabled={isFaulted || uavs.length <= 1}
                  onClick={() => onIssueCommand(uav.id, 'FAULT')}
                  className="px-1.5 py-1 rounded bg-slate-900 hover:bg-red-500/20 disabled:opacity-35 text-red-400 border border-slate-800 hover:border-red-500/40 transition-colors"
                  title="Trigger emergency motor fault on this UAV"
                >
                  <AlertOctagon className="w-2.5 h-2.5" />
                </button>
              </div>
            </div>
          );
        })}
      </div>

      {/* Real-World GCS Mission Export Bar */}
      <div className="pt-2 border-t border-slate-800 flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono">
        <div className="flex items-center gap-1.5 text-slate-400">
          <Navigation className="w-3.5 h-3.5 text-cyan-400" />
          <span>Autopilot Export:</span>
          <select
            value={Math.min(selectedExportUav, Math.max(0, uavs.length - 1))}
            onChange={(e) => setSelectedExportUav(parseInt(e.target.value, 10))}
            className="bg-slate-950 border border-slate-700 rounded px-1.5 py-0.5 text-cyan-300 focus:outline-none"
          >
            {uavs.map((u) => (
              <option key={u.id} value={u.id}>
                {u.name}
              </option>
            ))}
          </select>
        </div>

        <div className="flex items-center gap-1.5">
          <button
            type="button"
            onClick={() => onExportQgcPlan(Math.min(selectedExportUav, Math.max(0, uavs.length - 1)))}
            className="flex items-center gap-1 px-2 py-1 bg-cyan-500/15 hover:bg-cyan-500/25 text-cyan-300 border border-cyan-500/40 rounded-lg text-[10px] font-semibold transition-colors"
            title="Download QGroundControl .plan JSON with VRA pump servo triggers"
          >
            <Download className="w-3 h-3" />
            <span>QGC .plan</span>
          </button>
          <button
            type="button"
            onClick={() => onExportMavlink(Math.min(selectedExportUav, Math.max(0, uavs.length - 1)))}
            className="flex items-center gap-1 px-2 py-1 bg-emerald-500/15 hover:bg-emerald-500/25 text-emerald-300 border border-emerald-500/40 rounded-lg text-[10px] font-semibold transition-colors"
            title="Download MAVLink QGC WPL 110 .waypoints for ArduPilot / Mission Planner"
          >
            <Download className="w-3 h-3" />
            <span>.waypoints</span>
          </button>
        </div>
      </div>
    </div>
  );
};
