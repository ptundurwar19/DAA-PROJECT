import { defineConfig, type Plugin } from 'vite';
import react from '@vitejs/plugin-react';
import tailwindcss from '@tailwindcss/vite';
import { execFile } from 'node:child_process';
import { existsSync } from 'node:fs';
import path from 'node:path';

function cppEngineBridgePlugin(): Plugin {
  return {
    name: 'cpp14-engine-bridge',
    configureServer(server) {
      server.middlewares.use('/api/cpp-compare', (req, res) => {
        const exePath = path.resolve(process.cwd(), 'cpp', 'uav_v3.exe');
        if (!existsSync(exePath)) {
          res.statusCode = 404;
          res.setHeader('Content-Type', 'application/json');
          res.end(JSON.stringify({ available: false, error: 'cpp/uav_v3.exe not built' }));
          return;
        }

        const url = new URL(req.url || '/', 'http://localhost');
        const parseIntParam = (key: string, fallback: number): string => {
          const raw = url.searchParams.get(key);
          if (raw === null) return String(fallback);
          const n = parseInt(raw, 10);
          return String(Number.isFinite(n) ? n : fallback);
        };
        const parseFloatParam = (key: string, fallback: number): string => {
          const raw = url.searchParams.get(key);
          if (raw === null) return String(fallback);
          const n = parseFloat(raw);
          return String(Number.isFinite(n) ? n : fallback);
        };

        const topology = url.searchParams.get('topology') || 'STRUCTURED_ORCHARD';
        const seed = parseIntParam('seed', 42);
        const windDir = parseIntParam('windDir', 1);
        const windStrength = parseFloatParam('windStrength', 0.3);
        const battery = parseFloatParam('battery', 170);
        const tank = parseIntParam('tank', 80);
        const fleet = parseIntParam('fleet', 4);
        const docks = url.searchParams.get('docks') || 'CORNERS';
        const slope = parseFloatParam('slope', 0.9);
        const payload = parseFloatParam('payload', 0.28);
        const pylons = parseIntParam('pylons', 5);
        const rowSpacing = parseIntParam('rowSpacing', 3);
        const passageFreq = parseFloatParam('passageFreq', 0.35);

        execFile(
          exePath,
          [
            '--compare-json',
            topology,
            seed,
            windDir,
            windStrength,
            battery,
            tank,
            fleet,
            docks,
            slope,
            payload,
            pylons,
            rowSpacing,
            passageFreq,
          ],
          { timeout: 10000 },
          (err, stdout) => {
            res.setHeader('Content-Type', 'application/json');
            if (err) {
              res.statusCode = 500;
              res.end(JSON.stringify({ available: false, error: err.message }));
              return;
            }
            res.statusCode = 200;
            res.end(stdout);
          }
        );
      });
    },
  };
}

export default defineConfig({
  plugins: [react(), tailwindcss(), cppEngineBridgePlugin()],
});
