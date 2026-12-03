# Project Context: Energy Aware Multi-UAV Area Coverage and Route Optimization for Agriculture

## 1. Overview
This project is a dual-runtime (**Headless TypeScript / React 19 + Vite** + **ISO C++14 engine**) research workbench for **Energy-Aware, Wind-Adaptive, Tank-Constrained, Fault-Tolerant Multi-UAV Coverage Path Planning (E-CPP)** in Precision Agriculture, developed for **CS3212: Design and Analysis of Algorithms (Units I–VI)**.

- **Problem Solved:** Route `1–4` agricultural UAVs over a `40×40` (`1,600`-cell) heterogeneous farm field to achieve **100% crop coverage** while respecting finite battery energy (`170 E`), finite chemical spray tank capacity (`80 L`), dock pad contention (`dockPadCapacity`), diverse obstacle types, variable-rate (`0.5x–3.0x`) crop prescriptions, wind drift anisotropy, terrain elevation slope, and dynamic mid-flight faults/NFZs/wind shifts.
- **Smallholder / Indian Farm Mode (`SINGLE_DOCK`):** In addition to 4-corner and central 4-dock presets, the engine supports a **1-Dock (`SINGLE_DOCK`)** shared-depot configuration centered at `(19, 19)` for `1–4` UAVs, modeling small/fragmented Indian farms under shared pad contention (`dockPadCapacity`) and Conflict-Free Dock Pad Interval Scheduling.

---

## 2. Physics, Realistic Row-Crop Layouts & Operational Model

| Dimension | Model Details |
| :--- | :--- |
| **Grid Representation** | `40×40` (`1,600` cells) flat typed arrays (`Uint8Array` / `Float64Array` in TS; `std::array` in C++14). |
| **Realistic Farm Cells** | `UNCOV_CROP` (planted crop rows), `TREATED_CROP`, `FALLOW` (traversable tractor furrows, headlands, and turning alleys with `0` spray/dosage), `PRE_TREATED` (valve-off transit), `DOCKING_HUB` (`3×3` hubs: `1` central dock in `SINGLE_DOCK`, or `4` hubs in multi-dock presets), `OBSTACLE`. |
| **Obstacle Types** | `NO_FLY_ZONE`, `TREE_CANOPY` (tall windbreaks `>= 3.2 m`), `INFRASTRUCTURE` (pylons/sheds), `TERRAIN_ROCK`, `PROTECTED_PLANT`. |
| **Mid-Sized Sprayable Trees** | Non-obstacle `UNCOV_CROP` canopy height tiers (`canopyHeight = 0 / 1 / 2`, ~`2–3 m` orchard fruit trees): targeted for **Fertilizer / Pesticide** (`getFlightElevation = terrain + canopyHeight`, `1.5x–2.0x` foliar dose, wind exposure), while automatically protected in **Weedicide** mode. |
| **Current Weather Conditions** | `6` live presets (`Clear 22°C`, `Breeze 26°C`, `Humid Mist 18°C`, `Hot Thermal 38°C`, `Gusty Wind`, `Monsoon Storm`) coupling temperature/humidity/wind into battery thermal drain (`+8%..+20%`), droplet drift (`0.65x..1.55x`), and hover strain. |
| **Flight & Exclusion Rules** | `STRICT` vs `OVERFLY_LOW` (flies over `TERRAIN_ROCK` & `PROTECTED_PLANT` with valve off and `+1` elevation climb); `STRICT_OBSTACLE` vs `VALVE_OFF_TRANSIT` in Scout mode. |
| **Variable-Rate (VRA) Crops** | Fractional dosages in tenths (`0.5x`, `1.0x`, `2.0x` dense canopy, `3.0x` severe pest hotspot with priority `3`). |
| **Coupled Energy Physics** | Step cost combines base movement (`1.0 E`), anisotropic wind multiplier (headwind `+1.25·str`, crosswind `+0.10·str`, tailwind `-0.65·str`), elevation climb (`0.9 · dz`), 90° yaw turn penalty (`1.5 E`), dynamic payload mass (`0.28 · tankRatio`), spray pump (`0.25 · dose`), and dock hover wait (`0.8 E/tick`). |
| **Refilling & Safety RTL** | Multi-source Reverse-Dijkstra oracle (`DockEnergyOracle`) over `(cell, heading)` triggers safe Return-to-Launch (`RTL`) before battery or tank exhaustion, with `3`-tick recharge cycles and Conflict-Free Dock Scheduling. |
| **5 Farm Field Topologies** | 1. **Row-Crop Commercial Farm (`OPEN_ACREAGE`)**: 2-row horizontal `UNCOV_CROP` beds separated by `1`-row `FALLOW` tractor furrows, outer headlands, central farm road (`x=19..20`), and `6` sparse power pylons.<br>2. **Structured Orchard (`STRUCTURED_ORCHARD`)**: `[Tree Hedgerow | 2-wide Crop Bed | Fallow Pruning Aisle]` bays (`x=4..18`, `y=2..17`) with cross-breezeways and dense `2x` central orchard canopy.<br>3. **Spot-Spray Pest Patches (`PATCHY_HOTSPOTS`)**: `15` isolated `3×3`/`5×5` planted plots separated by `FALLOW` tracks with `55%` pest hotspots (`3x` priority, `2x` demand).<br>4. **Terraced Hillside Maze (`TERRACED_MAZE`)**: Stepped hillside elevations (`0..3`) bounded by dry-stone retaining walls, staggered bench openings, and `FALLOW` perimeter tracks.<br>5. **Sloped Contour Row-Crops (`SLOPED_VRA_TERRAIN`)**: Concentric hillside elevation plateaus (`0..6`), `FALLOW` contour bunds every `6` rings (`5`-cell benches), `5` boulders, and heavy VRA prescriptions (`2x–3x`). |
| **Interactive Workbench & GCS** | Custom Field Designer, Scout Map agronomic modes (`Fertilizer`, `Pesticide`, `Weedicide`), **k-Median Depot Optimization** (`k=1` or `k=4`), mid-flight `FAULT`/`HOLD`/`RESUME`/`RTL`/`HOTSPOT_RUSH`, NFZ/wind-shift injection, Planner Advisor, Side-by-Side Race Grid, Benchmark Lab, and **QGroundControl `.plan`** + **MAVLink WPL 110 `.waypoints`** export. |

---

## 3. Six Finalized CS3212 DAA Algorithms & Syllabus Mapping

1. **`GREEDY_BASELINE` — Greedy Nearest-Neighbor + BFS Return (Units I & IV):**
   Uncoordinated nearest-uncovered neighbor heuristic with unweighted `O(V + E)` BFS dock return (`Greedy + BFS`). Baseline reference.
2. **`BOUSTROPHEDON_SWEEP` — Divide & Conquer Spatial Bisection + Dijkstra (Units II & IV):**
   Recursively bisects crop blocks around internal obstacles/fallow divides (Divide & Conquer `O(V log V)`), compares row/vertical monotone decompositions to minimize upwind turns, and transits gaps via shortest-path search (`D&C + Dijkstra`). **Winner on `OPEN_ACREAGE` (`1844.3 E`, `+22.9%` saved, `151` turns).**
3. **`ASTAR_BACKTRACK` — Backtracking DFS + Wind/Slope A\* Search (Units I & IV):**
   Degree-aware wall-hugging Backtracking DFS (Warnsdorff heuristic) paired with `(x, y, heading)` Wind/Slope A\* (`O(4V log 4V)`) for alcove escapes and returns (`Backtrack + A*`). **Winner on `TERRACED_MAZE` (`2769.7 E`, `+9.6%` saved, `378` turns).**
4. **`DP_HELD_KARP` — 0/1 Knapsack Sortie + Held-Karp TSP DP (Unit III):**
   Slices patchy plots cleanly, packs high-priority clusters per tank sortie via **0/1 Knapsack DP** (`O(K · W)`), and solves exact minimum-energy cluster ordering via **Held-Karp Bitmask TSP DP** (`O(K^2 · 2^K)`) (`Knapsack + TSP DP`). **Winner on `PATCHY_HOTSPOTS` (`956.1 E`, `+3.7%` saved, `54.1` lowest hotspot latency).**
5. **`PROPOSED_FLOW_STC_V3` — Max-Flow + Prim's MST + Conflict-Free Dock Scheduler (Units IV & V, Proposed):**
   - **Edmonds-Karp Max-Flow / Min-Cut** (`O(V · E²)`) bottleneck extraction + **DARP** connected multi-UAV sector balancing (`O(V)` per iteration).
   - **Prim's MST** perimeter walk over $2\times2$ blocks + BFS-chained orchard bays with dock-anchored sortie re-planning after every recharge.
   - **Conflict-Free Dock Pad Interval Scheduling** (`Greedy Interval Scheduling`) reducing shared-pad hover waits on central/single-dock operations.
   - **Winner on `STRUCTURED_ORCHARD` (`1573.1 E`, `+3.3%` saved, `159` lowest turns, `9.6%` lowest revisit, `96.8%` highest spray efficiency).**
6. **`SA_2OPT_VRA` — TSP Approximation: Prim's MST + Matching + 2-Opt (Units IV–VI):**
   Christofides-style TSP Approximation (**Prim's MST + Odd-Endpoint Matching + Eulerian Shortcut**) over vertical, horizontal, and iso-elevation contour strips, refined by deterministic **2-Opt** under coupled uphill climb, liquid payload depletion mass, and sortie return penalties (`TSP Approx 2-Opt`). **Winner on `SLOPED_VRA_TERRAIN` (`2996.5 E`, `+3.3%` saved).**

---

## 4. Empirical Verification & 15-Seed Benchmark Summary (`npm run benchmark`)
All 6 algorithms achieved **100.0% crop coverage** across all **5 topologies × 15 deterministic seeds** (`450` simulation runs):

| Field Topology | Winning Algorithm | Avg Energy (Saved vs Greedy) | Turns90 | Revisit% |
| :--- | :--- | :--- | :---: | :---: |
| **`OPEN_ACREAGE`** (Row-Crop Commercial Farm) | **`BOUSTROPHEDON_SWEEP`** (`D&C + Dijkstra`) | **`1844.3 E`** (**`+22.9%`**) | `151` | `13.2%` |
| **`STRUCTURED_ORCHARD`** (Orchard Alleys) | **`PROPOSED_FLOW_STC_V3`** (`Flow+MST+Sched`) | **`1573.1 E`** (**`+3.3%`**) | `159` | `9.6%` |
| **`PATCHY_HOTSPOTS`** (Spot-Spray Pest Patches) | **`DP_HELD_KARP`** (`Knapsack + TSP DP`) | **`956.1 E`** (**`+3.7%`**) | `116` | `6.5%` |
| **`TERRACED_MAZE`** (Terraced Hillside Maze) | **`ASTAR_BACKTRACK`** (`Backtrack + A*`) | **`2769.7 E`** (**`+9.6%`**) | `378` | `26.0%` |
| **`SLOPED_VRA_TERRAIN`** (Sloped Contour Crops) | **`SA_2OPT_VRA`** (`TSP Approx 2-Opt`) | **`2996.5 E`** (**`+3.3%`**) | `252` | `18.5%` |

---

## 5. Verification & Build Commands
- `npx tsc --noEmit` — Strict TypeScript type-check (`0` errors)
- `npm run build` — Production Vite bundle (`dist/`)
- `npm run test:headless` — **14/14** pure Node.js verification suites (Mulberry32 PRNG determinism, grid schema, 5-topology connectivity & 100-map stress test, BFS/Wind-A\*/Reverse-Dijkstra/Min-Cut/Knapsack DP, 100% coverage across all 6 algorithms × 5 topologies, GCS Fault/Wind-Shift/NFZ & QGC/MAVLink export, Advisor & k-Median depots, Scout agronomic modes, Shared-Dock & `OVERFLY_LOW`, regressions, **`SINGLE_DOCK` 1-Dock Indian Smallholder 1-UAV & 3-UAV contention**, and **Sprayable Mid-Sized Tree Canopies + Live Weather Condition physics**)
- `npm run benchmark` — 15-seed empirical evaluation across all 6 algorithms & 5 field topologies
- `npm run dev` — Launch interactive React workbench
