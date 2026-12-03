# 🛰️ Energy Aware Multi-UAV Area Coverage and Route Optimization for Agriculture

A dual-runtime (**Native ISO C++14** + **Headless TypeScript / React 19**) simulation and benchmarking engine for **Energy-Aware, Wind-Adaptive, Fault-Tolerant Multi-UAV Precision Agriculture**, built for **CS3212: Design and Analysis of Algorithms (DAA)**.

---

## 🎯 Realistic Research Problem Solved

Standard grid coverage demos treat every step as equal cost. Real multi-rotor agricultural UAV fleets face four coupled operational constraints:

1. **Anisotropic Wind Drift:** Flying upwind burns significantly more energy than crosswind or tailwind flight.
2. **90° Yaw Turn Penalty:** Frequent turns drain multi-rotor battery via deceleration/re-acceleration.
3. **Pest / Blight Hotspots:** High-urgency infection clusters carry $3\times$ priority and $2\times$ spray tank demand, requiring low hotspot response latency.
4. **Dock Contention & Mid-Mission Failures:** Single-pad charging depots cause hover-wait penalties under concurrent returns, and drone failures/No-Fly Zones require zero-restart dynamic re-partitioning.

---

## 🧠 5 DAA Paradigms Compared (Units I–VI)

| Algorithm | DAA Units | Core Mechanism |
| :--- | :--- | :--- |
| **`GREEDY_BASELINE`** | Units I & IV | Uncoordinated nearest-frontier + unweighted BFS dock return |
| **`DIJKSTRA_SWEEP`** | Units I & IV | Fixed lawnmower sweep over Voronoi sectors + unweighted bypass |
| **`ASTAR_BACKTRACK`** | Units I & IV | `(x, y, heading)` Wind/Turn-Penalized A* + straight-first DFS backtracking |
| **`DP_HELD_KARP`** | Units III & VI | Exact $O(K^2 \cdot 2^K)$ Held-Karp Bitmask TSP DP + 0/1 Knapsack sortie packing |
| **`PROPOSED_FLOW_STC_V3`** | Units I–VI | Edmonds-Karp flow balancing & Min-Cut analysis + crosswind outward-inward strips + $O(1)$ Reverse-Dijkstra energy oracle + contention-aware docking + live fault recovery |

---

## ⚙️ Project Architecture

```
DAA PROJECT/
├── cpp/
│   ├── include/
│   │   ├── types.hpp          # Bit-exact Mulberry32, wind & energy physics
│   │   ├── grid.hpp           # 1600-byte FieldGrid, BFS validator, Open/Orchard/Hotspots
│   │   ├── graph_algos.hpp    # Reverse Dijkstra Oracle, Wind-A*, Edmonds-Karp Min-Cut, Held-Karp DP
│   │   └── planners.hpp       # All 5 planners + contention & mid-flight fault recovery
│   └── src/main.cpp           # Native C++14 CLI (--verify, --benchmark, --compare-json)
├── src/
│   ├── environments/          # Open Acreage, Structured Orchard, Pest Hotspots
│   ├── simulation/            # Zero-DOM TS mirror (maxFlow, dpSortie, astar, stc, planners)
│   ├── runner/                # Headless Node.js verification & multi-seed CSV benchmark
│   └── ui/                    # Minimal React 19 workbench + live C++14 bridge
└── vite.config.ts             # /api/cpp-compare middleware bridge to cpp/uav_v3.exe
```

---

## 🚀 Build, Verification & Benchmarking

### Native C++14 Engine (`MinGW g++ -O3 -std=c++14`)
```bash
npm run cpp:test        # Compile C++14 binary and run verification suite
npm run cpp:benchmark   # Run 30-seed 5-algorithm native C++14 benchmark
```

### TypeScript Verification, Benchmark & Interactive UI
```bash
npm install
npm run test:headless   # Run pure Node.js Milestone 1-3 verification suite
npm run benchmark       # Run 20-seed TS benchmark (add -- --csv for CSV output)
npm run build           # TypeScript strict check + Vite production build
npm run dev             # Launch interactive demo (with live C++14 bridge)
```
