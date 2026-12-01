import React from 'react';
import {
  ChemicalMode,
  ExclusionPolicy,
  ScoutProfile,
} from '../simulation/types';
import { ScoutCompileSummary } from '../environments/scoutMock';
import {
  Radar,
  ShieldAlert,
  Sprout,
  Bug,
  Scissors,
  RefreshCw,
} from 'lucide-react';

interface AgronomyScoutPanelProps {
  scoutEnabled: boolean;
  setScoutEnabled: (v: boolean) => void;
  scoutProfile: ScoutProfile;
  setScoutProfile: (p: ScoutProfile) => void;
  chemicalMode: ChemicalMode;
  setChemicalMode: (m: ChemicalMode) => void;
  exclusionPolicy: ExclusionPolicy;
  setExclusionPolicy: (p: ExclusionPolicy) => void;
  compileSummary: ScoutCompileSummary | null;
  onRescanMock: () => void;
}

const CHEMICAL_MODES: { id: ChemicalMode; label: string; hint: string; icon: React.ReactNode }[] = [
  {
    id: 'FERTILIZER',
    label: 'Fertilizer (VRA)',
    hint: '0.5x–3x variable N-P-K dose; skips already-fertilized blocks',
    icon: <Sprout className="w-3 h-3" />,
  },
  {
    id: 'PESTICIDE',
    label: 'Pesticide (Spot)',
    hint: 'Targets infected/blight plants only; healthy & sprayed become obstacles/skips',
    icon: <Bug className="w-3 h-3" />,
  },
  {
    id: 'WEEDICIDE',
    label: 'Weedicide (Inter-Row)',
    hint: 'Sprays weed patches only; crop plants become protected obstacles',
    icon: <Scissors className="w-3 h-3" />,
  },
];

const SCOUT_PROFILES: { id: ScoutProfile; label: string }[] = [
  { id: 'NITROGEN_GRADIENT', label: 'Nitrogen Stress Scan' },
  { id: 'BLIGHT_OUTBREAK', label: 'Pest / Blight Scan' },
  { id: 'INTER_ROW_WEEDS', label: 'Inter-Row Weed Scan' },
  { id: 'MIXED_ORCHARD_SCAN', label: 'Mixed Orchard Scan' },
];

export const AgronomyScoutPanel: React.FC<AgronomyScoutPanelProps> = ({
  scoutEnabled,
  setScoutEnabled,
  scoutProfile,
  setScoutProfile,
  chemicalMode,
  setChemicalMode,
  exclusionPolicy,
  setExclusionPolicy,
  compileSummary,
  onRescanMock,
}) => {
  return (
    <div className="bg-slate-900/90 border border-slate-800 rounded-xl px-3 py-2 flex flex-col gap-2.5 text-[11px] font-mono">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          <button
            type="button"
            onClick={() => setScoutEnabled(!scoutEnabled)}
            className={`flex items-center gap-1.5 px-2.5 py-1 rounded-lg border font-semibold transition-colors ${
              scoutEnabled
                ? 'bg-emerald-500/20 text-emerald-300 border-emerald-500/50'
                : 'bg-slate-950 text-slate-300 border-slate-700 hover:border-slate-500'
            }`}
          >
            <Radar className="w-3.5 h-3.5" />
            <span>{scoutEnabled ? 'Scout Prescription Active' : 'Scout Prescription Map: Off'}</span>
          </button>

          {!scoutEnabled && (
            <span className="text-[10px] text-slate-500 hidden sm:inline">
              Optional NDVI / Pest / Weed auto-prescription overlay
            </span>
          )}

          {scoutEnabled && (
            <button
              type="button"
              onClick={onRescanMock}
              className="flex items-center gap-1 px-2 py-1 bg-slate-950 hover:bg-slate-800 text-cyan-300 border border-slate-800 rounded-lg"
              title="Regenerate mocked multispectral scout scan"
            >
              <RefreshCw className="w-3 h-3" />
              <span>Re-Scan</span>
            </button>
          )}
        </div>

        {scoutEnabled && (
          <select
            value={scoutProfile}
            onChange={(e) => setScoutProfile(e.target.value as ScoutProfile)}
            className="bg-slate-950 border border-slate-700 rounded-lg px-2 py-1 text-cyan-300 focus:outline-none"
          >
            {SCOUT_PROFILES.map((p) => (
              <option key={p.id} value={p.id}>
                {p.label}
              </option>
            ))}
          </select>
        )}
      </div>

      {scoutEnabled && (
        <>
          <div className="grid grid-cols-1 sm:grid-cols-3 gap-1.5">
            {CHEMICAL_MODES.map((m) => {
              const active = chemicalMode === m.id;
              return (
                <button
                  key={m.id}
                  type="button"
                  onClick={() => setChemicalMode(m.id)}
                  title={m.hint}
                  className={`flex items-center justify-center gap-1.5 px-2 py-1.5 rounded-lg border transition-colors ${
                    active
                      ? 'bg-cyan-500/20 text-cyan-300 border-cyan-500/50 font-semibold'
                      : 'bg-slate-950 text-slate-400 border-slate-800 hover:text-slate-200'
                  }`}
                >
                  {m.icon}
                  <span>{m.label}</span>
                </button>
              );
            })}
          </div>

          <div className="flex flex-wrap items-center justify-between gap-2 pt-1 border-t border-slate-800">
            <span className="flex items-center gap-1.5 text-slate-400">
              <ShieldAlert className="w-3.5 h-3.5 text-amber-400" />
              <span>Sprayed / Protected Plants:</span>
            </span>
            <div className="flex bg-slate-950 p-0.5 rounded-lg border border-slate-800">
              <button
                type="button"
                onClick={() => setExclusionPolicy('STRICT_OBSTACLE')}
                className={`px-2 py-0.5 rounded transition-colors ${
                  exclusionPolicy === 'STRICT_OBSTACLE'
                    ? 'bg-rose-500/20 text-rose-300 border border-rose-500/40 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
                title="Protected & already-sprayed plants become OBSTACLES (no overfly / no downwash drift)"
              >
                Treat as Obstacle
              </button>
              <button
                type="button"
                onClick={() => setExclusionPolicy('VALVE_OFF_TRANSIT')}
                className={`px-2 py-0.5 rounded transition-colors ${
                  exclusionPolicy === 'VALVE_OFF_TRANSIT'
                    ? 'bg-sky-500/20 text-sky-300 border border-sky-500/40 font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
                title="UAV can fly over high with spray valve shut off"
              >
                Valve-Off Overfly
              </button>
            </div>
          </div>

          {compileSummary && (
            <div className="grid grid-cols-2 sm:grid-cols-4 gap-1.5 text-[10px] bg-slate-950/75 border border-slate-800 rounded-lg p-2">
              <div>
                <span className="text-slate-500">Target Cells:</span>{' '}
                <strong className="text-emerald-300">{compileSummary.targetSprayCells}</strong>
              </div>
              <div>
                <span className="text-slate-500">0.5x / 2-3x:</span>{' '}
                <strong className="text-cyan-300">
                  {compileSummary.lightDoseCells}/{compileSummary.heavyDoseCells}
                </strong>
              </div>
              <div>
                <span className="text-slate-500">Plant Obs/Skip:</span>{' '}
                <strong className="text-amber-300">
                  {compileSummary.protectedObstacles + compileSummary.preTreatedTransit}
                </strong>
              </div>
              <div>
                <span className="text-slate-500">Chem Saved:</span>{' '}
                <strong className="text-emerald-400">
                  {compileSummary.chemicalSavedPercent.toFixed(1)}%
                </strong>
              </div>
            </div>
          )}
        </>
      )}
    </div>
  );
};
