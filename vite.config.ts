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
        const topology = url.searchParams.get('topology') || 'STRUCTURED_ORCHARD';
        const seed = String(parseInt(url.searchParams.get('seed') || '42', 10) || 42);
        const windDir = String(parseInt(url.searchParams.get('windDir') || '1', 10) || 0);
        const windStrength = String(parseFloat(url.searchParams.get('windStrength') || '0.3') || 0);
        const battery = String(parseFloat(url.searchParams.get('battery') || '160') || 160);
        const tank = String(parseInt(url.searchParams.get('tank') || '80', 10) || 80);
        const fleet = String(parseInt(url.searchParams.get('fleet') || '4', 10) || 4);
        const docks = url.searchParams.get('docks') || 'CORNERS';

        execFile(
          exePath,
          ['--compare-json', topology, seed, windDir, windStrength, battery, tank, fleet, docks],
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
