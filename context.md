# Project Context: Multi-UAV Precision Agriculture Coverage Path Planning (CS3212 DAA)

## 1. Overview
This project is a dual-runtime (**Native ISO C++14** + **Headless TypeScript / React 19 + Vite**) research workbench for **Energy-Aware, Wind-Adaptive, Tank-Constrained, Fault-Tolerant Multi-UAV Coverage Path Planning (E-CPP)** in Precision Agriculture, built for **CS3212: Design and Analysis of Algorithms (Units I–VI)**.

- **Problem Solved:** Route `1–4` agricultural UAVs over a `40×40` (`1,600`-cell) heterogeneous farm field to achieve **100% crop coverage** while respecting finite battery energy, finite chemical spray tank capacity (`refilling` at shared/relocatable docking hubs), dock pad contention, heterogeneous obstacles, variable-rate crop prescriptions, wind drift anisotropy, terrain elevation slope, and dynamic mid-flight faults/NFZs/wind shifts.

---

## 2. Physics, Operational & Environmental Model

| Dimension | Model Details |
| :--- | :--- |
| **Grid Representation** | `40×40` (`1600` cells) flat typed arrays (`Uint8Array` in TS, `std::array<uint8_t, 1600>` in C++14). |
| **Cell Types** | `UNCOV_CROP`, `TREATED_CROP`, `FALLOW` (traversable farm tracks, 0 spray), `PRE_TREATED` (valve-off transit), `DOCKING_HUB` (four `3×3` depots), `OBSTACLE`. |
| **Obstacle Types** | `NO_FLY_ZONE` (hard keep-out), `TREE_CANOPY`, `INFRASTRUCTURE` (pylons/buildings), `TERRAIN_ROCK`, `PROTECTED_PLANT` (already-sprayed or non-target crops). |
| **Flight & Exclusion Rules** | `STRICT` vs `OVERFLY_LOW` (flies over `TERRAIN_ROCK` & `PROTECTED_PLANT` with valve off and `+1` elevation climb); `STRICT_OBSTACLE` vs `VALVE_OFF_TRANSIT` in Scout mode. |
| **Variable-Rate (VRA) Crops** | Fractional dosages in tenths (`0.5x`, `1.0x`, `2.0x` dense canopy, `3.0x` severe pest hotspot with priority `3`). |
| **Coupled Energy Physics** | Step cost combines base movement (`1.0 E`), anisotropic wind multiplier (headwind `+1.25*str`, crosswind `+0.10*str`, tailwind `-0.65*str`), elevation climb (`slopeClimbEnergy * dz`), 90° yaw turn penalty (`1.5 E`), dynamic payload mass (`payloadWeightFactor * tankRatio`, default `0.28`), spray pump (`0.25 E * dose`), and dock hover wait (`0.8 E/tick`). |
| **Refilling & Safety RTL** | Multi-source Reverse-Dijkstra oracle (`DockEnergyOracle` / `WindTurnOracle`) over `(cell, heading)` triggers safe Return-to-Launch (`RTL`) before battery or tank exhaustion (`170 E` / `80 L` defaults), with configurable `dockPadCapacity` and `3`-tick recharge cycles. |
| **Field Topologies** | `OPEN_ACREAGE`, `STRUCTURED_ORCHARD` (4-quadrant mirrored rows), `PATCHY_HOTSPOTS`, `TERRACED_MAZE`, `SLOPED_VRA_TERRAIN`, plus `CUSTOM_FIELD` interactive designer & mocked multispectral Scout map (`NITROGEN_GRADIENT`, `BLIGHT_OUTBREAK`, `INTER_ROW_WEEDS`, `MIXED_ORCHARD_SCAN`). |
| **Dynamic Events & GCS** | Mid-mission UAV motor fault (`FAULT`) with zero-restart re-partitioning, mid-flight `NFZ` injection, wind shift, live `HOLD`/`RESUME`/`RTL`/`HOTSPOT_RUSH` commands, and **QGroundControl `.plan`** + **MAVLink WPL 110 `.waypoints`** export. |

---

## 3. Six DAA Algorithms & CS3212 Syllabus Mapping

1. **`GREEDY_BASELINE` (Units I & IV):** Uncoordinated nearest-uncovered neighbor + unweighted BFS (`O(V + E)`) return to home dock. Reference baseline.
2. **`BOUSTROPHEDON_SWEEP` — Choset BCD (Unit II: Divide & Conquer):** Implements Choset (2000) sweep-line critical-point Boustrophedon Cellular Decomposition splitting non-convex obstacle regions into monotone sub-cells, evaluated against crosswind serpentine sweeps (`O(V log V)`). Best on open acreage.
3. **`ASTAR_BACKTRACK` (Units I & IV):** Degree-aware wall-hugging Warnsdorff DFS paired with `(x, y, heading)` wind/slope/turn-penalized A\* (`O(4V log 4V)`) frontier jumps. Best on `TERRACED_MAZE` and `STRUCTURED_ORCHARD`.
4. **`DP_HELD_KARP` (Unit III: Dynamic Programming):** Extracts obstacle-aware crop patches via Choset monotone slicing, packs high-priority hotspots per tank sortie via **0/1 Knapsack DP** (`O(K · W)`), and orders batches via exact **Held-Karp Bitmask TSP DP** (`O(K^2 · 2^K)`). Designed for `PATCHY_HOTSPOTS`.
5. **`PROPOSED_FLOW_STC_V3` (Units IV & V: Greedy MST, Interval Scheduling & Network Flows):**
   - **Kapoutsis et al. (2017) DARP-inspired** multiplicative distance-weight sector balancing with 3×3 local articulation preservation (connected workloads).
   - **Gabriely & Rimon (2002) MST-STC** over optimal $2\times 2$ mega-cell parity + outward-inward crosswind strip chaining.
   - **Edmonds-Karp Max-Flow / Min-Cut** bottleneck extraction.
   - **Unit IV Conflict-Free Dock Pad Interval Scheduling** (`computeDockPadWaitTicks`) to minimize hover queue delays. Lowest hotspot response latency (`238–246 ticks`).
6. **`SA_2OPT_VRA` (Unit VI: NP-Hardness & Metaheuristics):** Simulated Annealing 2-Opt local search optimizing strip order and orientation over coupled elevation climb, payload depletion weight, wind drift, and VRA priorities. Best on `SLOPED_VRA_TERRAIN` and `OPEN_ACREAGE`.

---

## 4. Literature Foundation
- **Choset (2000):** *Coverage of Known Spaces: The Boustrophedon Cellular Decomposition* (sweep-line critical-point splitting).
- **Gabriely & Rimon (2002) / Hazon & Kaminka (2008):** *Spanning Tree Coverage (STC / MSTC)* ($O(V)$ non-backtracking MST perimeter walk + multi-robot robustness).
- **Kapoutsis, Chatzichristofis & Kosmatopoulos (2017):** *DARP: Divide Areas Algorithm for Optimal Multi-Robot CPP* (connected equal-workload partitioning).
- **Di Franco & Buttazzo (2016):** *Coverage Path Planning for UAVs with Energy & Resolution Constraints* (turn/acceleration physics & online RTL safety trigger).
- **Golden & Wong (1981) / EVRP-TSPWR:** *Capacitated Arc Routing & Electric Vehicle Refueling* (finite tank $Q$, payload mass coupling, and depot refill scheduling).

---

## 5. Repository Structure
```text
DAA PROJECT/
├── cpp/
│   ├── include/
│   │   ├── types.hpp          # Bit-exact Mulberry32 PRNG, dock presets, wind & energy structs
│   │   ├── grid.hpp           # 1600-cell FieldGrid, BFS validator, 5 topology generators
│   │   ├── graph_algos.hpp    # WindTurnOracle, Wind-A*, Edmonds-Karp Min-Cut, DARP, Dock Scheduler, Held-Karp DP
│   │   └── planners.hpp       # Choset BCD, Gabriely-Rimon MST-STC, SA 2-Opt & multi-UAV mission loop
│   └── src/main.cpp           # C++14 CLI (--verify, --benchmark, --compare-json)
├── src/
│   ├── environments/          # Open, Orchard, Patchy, Terraced Maze, Sloped VRA, Hotspots, Scout Mock
│   ├── simulation/            # Pure TS engine (FieldGrid, connectivity, astar, maxFlow, dpSortie, stc, planners, advisorAndExport)
│   ├── runner/                # Headless Node.js verification (12 tests) & 15-seed benchmark
│   └── ui/                    # React 19 workbench (CanvasField, ControlDeck, FieldDesignerBar, TelemetryHUD, BenchmarkLab, RaceGrid)
└── vite.config.ts             # /api/cpp-compare middleware bridge to cpp/uav_v3.exe
```

---

## 6. Verification & Build Commands
- `npx tsc --noEmit` — Strict TypeScript check
- `npm run build` — Production Vite bundle (`dist/`)
- `npm run test:headless` — 12 pure Node.js verification suites (determinism, connectivity, graph/DP primitives, 100% coverage across 5 topologies, GCS/fault/wind-shift/NFZ, QGC export, Scout pipeline, regression checks)
- `npm run cpp:test` — Compile C++14 (`g++ -O3 -std=c++14 -Wall -Wextra`) and run verification suite
- `npm run benchmark` / `npm run cpp:benchmark` — Multi-seed empirical evaluation across all 6 algorithms & 5 topologies
- `npm run dev` — Launch interactive React UI with live `/api/cpp-compare` C++14 bridge
