import React, { useRef, useState } from 'react';
import { DroneIoLogEntry } from '../simulation/droneIoBridge';
import { ALGORITHM_CATALOG, PlannerAlgorithm, formatMissionDuration } from '../simulation/plannerTypes';
import {
  Send,
  Upload,
  Cpu,
  Download,
  Terminal,
  ChevronDown,
  ChevronUp,
  Radio,
} from 'lucide-react';

interface DroneIoBridgeCardProps {
  endpointUrl: string;
  setEndpointUrl: (url: string) => void;
  ioLogs: DroneIoLogEntry[];
  ingestedCount: number | null;
  processedAlgo: PlannerAlgorithm | null;
  missionEnergy: number;
  missionTimeSec: number;
  onExportScanCommand: (dispatchHttp: boolean) => void;
  onDownloadSampleTelemetry: () => void;
  onImportTelemetryText: (text: string) => void;
  onProcessTelemetryToMap: () => void;
  onSendSprayCommand: (dispatchHttp: boolean) => void;
}

export const DroneIoBridgeCard: React.FC<DroneIoBridgeCardProps> = ({
  endpointUrl,
  setEndpointUrl,
  ioLogs,
  ingestedCount,
  processedAlgo,
  missionEnergy,
  missionTimeSec,
  onExportScanCommand,
  onDownloadSampleTelemetry,
  onImportTelemetryText,
  onProcessTelemetryToMap,
  onSendSprayCommand,
}) => {
  const [expanded, setExpanded] = useState(false);
  const fileRef = useRef<HTMLInputElement | null>(null);

  const handleFileChange = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    if (!file) return;
    const text = await file.text();
    onImportTelemetryText(text);
    e.target.value = '';
  };

  return (
    <div className="bg-slate-950/90 border border-slate-800 rounded-lg p-2 flex flex-col gap-2 text-[10px] font-mono">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <button
          type="button"
          onClick={() => setExpanded(!expanded)}
          className="flex items-center gap-1.5 text-cyan-300 font-semibold hover:text-cyan-200"
        >
          <Radio className="w-3.5 h-3.5 text-emerald-400" />
          <span>Drone Hardware I/O Bridge (Scan Cmd → Ingest Telemetry → Process → Send Spray)</span>
          {expanded ? <ChevronUp className="w-3.5 h-3.5" /> : <ChevronDown className="w-3.5 h-3.5" />}
        </button>

        {ingestedCount !== null && (
          <span className="px-1.5 py-0.5 rounded bg-emerald-500/15 text-emerald-300 border border-emerald-500/30">
            Ingested {ingestedCount} pts
            {processedAlgo ? ` → ${ALGORITHM_CATALOG[processedAlgo].shortName}` : ''}
          </span>
        )}
      </div>

      {expanded && (
        <div className="flex flex-col gap-2 pt-1.5 border-t border-slate-800/80">
          <div className="flex flex-wrap items-center gap-2">
            <span className="text-slate-400 shrink-0">Companion / MAVSDK Endpoint:</span>
            <input
              type="text"
              value={endpointUrl}
              onChange={(e) => setEndpointUrl(e.target.value)}
              placeholder="http://localhost:8000/api/drone"
              className="flex-1 min-w-44 bg-slate-900 border border-slate-700 rounded px-2 py-1 text-cyan-300 focus:outline-none focus:border-cyan-500"
            />
          </div>

          <div className="grid grid-cols-2 sm:grid-cols-4 gap-1.5">
            {/* Step 1: Output Scan Command */}
            <div className="bg-slate-900/90 border border-slate-800 rounded p-2 flex flex-col justify-between gap-1.5">
              <div className="font-bold text-cyan-300">1. Send Scan Cmd</div>
              <div className="text-slate-400">Export/POST survey `.plan` + `.waypoints` (`CAM_TRIGG_DIST`).</div>
              <div className="flex gap-1">
                <button
                  type="button"
                  onClick={() => onExportScanCommand(false)}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-slate-950 hover:bg-slate-800 text-cyan-200 border border-slate-700"
                >
                  <Download className="w-3 h-3" />
                  <span>.plan</span>
                </button>
                <button
                  type="button"
                  onClick={() => onExportScanCommand(true)}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-cyan-500/20 hover:bg-cyan-500/30 text-cyan-200 border border-cyan-500/40"
                >
                  <Send className="w-3 h-3" />
                  <span>POST</span>
                </button>
              </div>
            </div>

            {/* Step 2: Input Drone Sensor Telemetry */}
            <div className="bg-slate-900/90 border border-slate-800 rounded p-2 flex flex-col justify-between gap-1.5">
              <div className="font-bold text-amber-300">2. Ingest Telemetry</div>
              <div className="text-slate-400">Load raw GPS/DTM/DSM/NDVI JSON or CSV from drone.</div>
              <input
                ref={fileRef}
                type="file"
                accept=".json,.csv,.txt"
                onChange={handleFileChange}
                className="hidden"
              />
              <div className="flex gap-1">
                <button
                  type="button"
                  onClick={() => fileRef.current?.click()}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-amber-500/20 hover:bg-amber-500/30 text-amber-200 border border-amber-500/40"
                >
                  <Upload className="w-3 h-3" />
                  <span>Upload</span>
                </button>
                <button
                  type="button"
                  onClick={onDownloadSampleTelemetry}
                  className="px-1.5 py-1 rounded bg-slate-950 hover:bg-slate-800 text-slate-300 border border-slate-700"
                  title="Download sample raw GPS+LiDAR+NDVI JSON payload from current field"
                >
                  Sample
                </button>
              </div>
            </div>

            {/* Step 3: Process Map & Best Algo */}
            <div className="bg-slate-900/90 border border-slate-800 rounded p-2 flex flex-col justify-between gap-1.5">
              <div className="font-bold text-emerald-300">3. Process &amp; Select</div>
              <div className="text-slate-400">Compute CHM, build FieldGrid &amp; rank 6 DAA solvers.</div>
              <button
                type="button"
                onClick={onProcessTelemetryToMap}
                className="w-full flex items-center justify-center gap-1 py-1 rounded bg-emerald-500/20 hover:bg-emerald-500/30 text-emerald-200 border border-emerald-500/40 font-semibold"
              >
                <Cpu className="w-3 h-3" />
                <span>Process Map</span>
              </button>
            </div>

            {/* Step 4: Output Spray Command */}
            <div className="bg-slate-900/90 border border-slate-800 rounded p-2 flex flex-col justify-between gap-1.5">
              <div className="font-bold text-violet-300">4. Send Spray Cmd</div>
              <div className="text-slate-400">
                {missionEnergy.toFixed(0)} E • {formatMissionDuration(missionTimeSec)}
              </div>
              <div className="flex gap-1">
                <button
                  type="button"
                  onClick={() => onSendSprayCommand(false)}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-slate-950 hover:bg-slate-800 text-violet-200 border border-slate-700"
                >
                  <Download className="w-3 h-3" />
                  <span>Bundle</span>
                </button>
                <button
                  type="button"
                  onClick={() => onSendSprayCommand(true)}
                  className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-violet-500/20 hover:bg-violet-500/30 text-violet-200 border border-violet-500/40"
                >
                  <Send className="w-3 h-3" />
                  <span>Dispatch</span>
                </button>
              </div>
            </div>
          </div>

          {ioLogs.length > 0 && (
            <div className="bg-slate-900/80 border border-slate-800 rounded p-1.5 max-h-24 overflow-y-auto space-y-0.5">
              {ioLogs.slice(0, 5).map((log, i) => (
                <div key={i} className="flex items-center gap-1.5 text-[9px]">
                  <Terminal className="w-2.5 h-2.5 text-slate-500 shrink-0" />
                  <span className="text-slate-500">{log.timestampIso.slice(11, 19)}</span>
                  <span
                    className={
                      log.status === 'OK'
                        ? 'text-emerald-300 font-semibold'
                        : log.status === 'STAGED_OFFLINE'
                        ? 'text-amber-300 font-semibold'
                        : 'text-red-300 font-semibold'
                    }
                  >
                    [{log.stage}]
                  </span>
                  <span className="text-slate-300 truncate">{log.summary}</span>
                </div>
              ))}
            </div>
          )}
        </div>
      )}
    </div>
  );
};
