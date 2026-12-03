# Presentation Deck (10 Slides) — Energy Aware Multi-UAV Area Coverage and Route Optimization for Agriculture

---

## Slide 1: Title Slide
**Energy Aware Multi-UAV Area Coverage and Route Optimization for Agriculture**
- **Team:** Krishna Tapdiya (1), Chetan Thakur (9), Paras Tundurwar (23), Riddhesh Ture (24)
- **Focus:** Multi-Drone Field Coverage under Battery, Tank Refilling, Row-Crop Layouts & Shared-Dock Contention
- **Platform:** React 19 / TypeScript Workbench + Native C++14 Solver Engine
- **Goal:** Guarantee **100% crop coverage** while minimizing **Energy**, **90° Turns**, **Mission Time**, and **Dock Delays**

---

## Slide 2: Problem Statement & Motivation
- **Gap in Classical Planners:** Assume infinite battery/tank, flat empty grids, and ignore **1 shared depot (`1-Dock`)** used on smallholder/Indian farms.
- **Our Problem:** Route `1–4` UAVs over a `40×40` (`1,600`-cell) farm (`UNCOV_CROP` + `FALLOW` paths) with **`1` or `4` docks** for **100% coverage** under:
  1. **Finite Battery (`170 E`) & Tank (`80 L`):** Multi-sortie refilling without dock queue hover waste.
  2. **Canopy & Obstacles:** Sprayable mid-sized trees (`~2–3m`) vs. keep-out barriers (NFZ, windbreaks, pylons, boulders).
  3. **Live Conditions:** `6` weather modes, terrain slopes (`0–6`), VRA dosages (`0.5x–3x`), and mid-flight faults.

---

## Slide 3: Field Scenarios & Physical Energy Model
- **Coupled Energy Model:** Accounts for base distance, wind direction, weather drag, elevation climb, spray payload weight, 90° turn penalties, spraying cost, and dock hover-wait delays.
- **5 Realistic Farm Topologies (`1-Dock` & `4-Dock` Modes):**
  1. **Row-Crop Commercial (`OPEN_ACREAGE`):** Crop beds, `FALLOW` tractor furrows & `6` pylons.
  2. **Structured Orchard (`STRUCTURED_ORCHARD`):** Sprayable fruit tree rows (`2x` dose), pruning aisles & windbreaks.
  3. **Spot-Spray Pest Patches (`PATCHY_HOTSPOTS`):** `15` isolated plots with `55%` urgent blight hotspots (`3x` priority).
  4. **Terraced Hillside Maze (`TERRACED_MAZE`):** Stepped stone retaining walls (`elev 0..3`) with staggered gates.
  5. **Sloped Contour Row-Crops (`SLOPED_VRA_TERRAIN`):** Concentric terraces (`elev 0..6`), bunds & `2x–3x` VRA zones.

---

## Slide 4: Literature Review
1. **Choset (2000) — *Boustrophedon Cellular Decomposition*:** Splits obstacle regions into monotone sweep cells to cut turns.
2. **Gabriely & Rimon (2002) & Hazon & Kaminka (2008) — *STC / MSTC*:** Spanning Tree traversal over 2×2 blocks for fault-tolerant coverage.
3. **Kapoutsis et al. (2017) — *DARP*:** Iterative distance-weight partitioning into balanced, connected robot sectors.
4. **Di Franco & Buttazzo (2016) — *Energy-Aware UAV CPP*:** Turn/velocity energy modeling and safe online Return-to-Launch (`RTL`).
5. **Golden & Wong (1981) / *EVRP-TSPWR*:** Finite spray payload, mass-dependent drain, and capacitated depot refilling (NP-hard).

---

## Slide 5: Algorithms Implemented & Core Innovation
- **Six Implemented Solvers:**
  1. **Greedy Nearest-Neighbor + BFS:** Uncoordinated local baseline.
  2. **Divide & Conquer + Dijkstra:** Splits fields into monotone row-crop blocks (`OPEN_ACREAGE`).
  3. **Backtracking DFS + Wind/Slope A\*:** Wall-hugging DFS with Wind/Slope A\* escapes (`TERRACED_MAZE`).
  4. **0/1 Knapsack + Held-Karp TSP DP:** Tank-bounded sortie packing + exact Bitmask TSP (`PATCHY_HOTSPOTS`).
  5. **Max-Flow + Prim's MST + Dock Scheduler (Proposed):** DARP sectors, Edmonds-Karp Min-Cut, Prim's MST-STC, and online re-anchoring (`STRUCTURED_ORCHARD`).
  6. **TSP Approx (Prim's MST + Matching + 2-Opt):** Slope, payload & refill-aware tour (`SLOPED_VRA_TERRAIN`).
- **Key Innovations:**
  - **Reverse-Dijkstra Safety Oracle:** Constant-time lookup for minimum `(cell, heading)` RTL energy to nearest dock.
  - **Conflict-Free Dock Scheduler:** Reserves `[ETA, ETA + recharge]` pad slots to eliminate airborne hover queues.

---

## Slide 6: Complexity & Problem Formulation
- **NP-Hard Complexity:** Zero-revisit grid coverage with obstacles reduces from **Grid Hamiltonian Cycle**; finite tank and VRA demands generalize **0/1 Knapsack** and **Capacitated VRP**.
- **Optimization Goal:**
  - **Tracked State:** UAV movement steps, spray actions, dock refills, remaining battery, and remaining tank volume.
  - **Objective:** Minimize total flight, wind, turn, climb, payload, spray, and dock hover-wait energy + makespan.
  - **Constraints:** `100%` crop coverage, obstacle avoidance, battery/tank limits, and depot pad concurrency (`1-Dock` contention).

---

## Slide 7: System Architecture & Interactive Features
- **Engine & Verification:** Deterministic `Mulberry32` PRNG, BFS connectivity auto-repair, and **13/13** headless verification tests (`100%` coverage invariant).
- **Workbench Capabilities:**
  - **1-Dock (`SINGLE_DOCK`) Toggle & k-Median Optimization:** Interactive `1-Dock ON/OFF` for Single & Multi-UAV fleets plus optimal depot placement.
  - **Canopy, Weather & Scout Modes:** Paint mid-sized trees, pick `6` weather presets, and switch Fertilizer/Pesticide/Weedicide maps.
  - **Live Race, Advisor & Autopilot Export:** Real-time solver race, **Planner Advisor**, mid-flight `FAULT / HOLD / RTL` events, and **QGroundControl `.plan`** / **MAVLink `.waypoints`** export.

---

## Slide 8: Empirical Results (15 Seeds × 5 Topologies = 450 Runs)
All solvers achieved **100.0% crop coverage**, with **each topology crowning its specialized algorithm**:

| Farm Scenario | Winning Algorithm | Avg Energy | Saved vs Greedy | Turns90 | Revisit% |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Row-Crop Commercial** (`OPEN_ACREAGE`) | **D&C + Dijkstra** | `1844.3 E` | **`+22.9%`** | `151` *(min)* | `13.2%` |
| **Structured Orchard** (`STRUCTURED_ORCHARD`) | **Flow + MST + Dock Sched** *(Proposed)* | `1573.1 E` | **`+3.3%`** | `159` *(min)* | `9.6%` *(min)* |
| **Spot-Spray Pest Patches** (`PATCHY_HOTSPOTS`) | **0/1 Knapsack + Held-Karp DP** | `956.1 E` | **`+3.7%`** | `116` *(min)* | `6.5%` *(min)* |
| **Terraced Hillside Maze** (`TERRACED_MAZE`) | **Backtrack DFS + Wind-A\*** | `2769.7 E` | **`+9.6%`** | `378` *(min)* | `26.0%` *(min)* |
| **Sloped Contour Row-Crops** (`SLOPED_VRA_TERRAIN`) | **TSP Approx + 2-Opt** | `2996.5 E` | **`+3.3%`** | `252` | `18.5%` |

---

## Slide 9: Conclusion & Future Scope
- **Conclusion:**
  - Unified **realistic row-crop farms**, **1-Dock smallholder contention**, **coupled UAV physics**, and **6 DAA paradigms**.
  - Proved across `450` runs that terrain dictates the optimal solver (`+3.3%` to `+22.9%` energy savings).
  - Ready for field deployment via **QGroundControl `.plan`** and **MAVLink `.waypoints`** export.
- **Future Scope:**
  - Mobile ground refill rover + multi-UAV routing for oversized farms.
  - Hardware-in-the-loop (PX4 SITL / ROS 2) validation with live multispectral cameras.

---

## Slide 10: UN Sustainable Development Goals (SDGs)
- **SDG 2 — Zero Hunger:** Protects crop yields through 100% precision coverage and rapid pest hotspot response.
- **SDG 9 — Industry, Innovation & Infrastructure:** Advances autonomous agri-tech via energy-aware routing and standard MAVLink autopilot integration.
- **SDG 12 — Responsible Consumption & Production:** Cuts chemical overuse, water waste, and battery energy using Variable-Rate Application (VRA) and optimized flight paths.
