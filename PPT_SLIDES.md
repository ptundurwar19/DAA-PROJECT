# Presentation Deck (9 Slides) — Multi-UAV Precision Agriculture Coverage Path Planning

---

## Slide 1: Title Slide
**Energy-Aware, Refill-Constrained Multi-UAV Coverage Path Planning for Precision Agriculture**
- **Focus:** Multi-Drone Field Coverage under Battery, Tank Refilling, Real Row-Crop Layouts & Shared-Dock Contention
- **Platform:** Interactive React 19 / TypeScript Workbench + Native C++14 Solver Engine
- **Goal:** Guarantee **100% crop coverage** while minimizing **Energy**, **90° Turns**, **Mission Time**, and **Dock Queue Delays**

---

## Slide 2: Problem Statement & Motivation
- **Why Standard Grid Coverage Fails on Real Farms:**
  - Classical planners assume infinite battery/tank capacity, empty flat squares, and single fixed flight costs.
  - Smallholder & Indian farms often operate **1 shared central depot (`1-Dock`)** rather than multi-corner stations.
- **Our Problem Statement:**
  - Route `1–4` agricultural UAVs over a `40×40` (`1,600`-cell) realistic farm (`UNCOV_CROP` beds + `FALLOW` tractor furrows & headlands) with **`1` or `4` docking hubs** to achieve **100% coverage** under:
    1. **Finite Battery (`170 E`) & Tank (`80 L`):** Multi-sortie refilling without pad queue hover delays.
    2. **Plant Canopy Heights & Obstacles:** Distinguish ground crops (`0m`) from **sprayable mid-sized trees** (`~2–3m` fruit canopy, non-obstacle) and hard keep-out tall barriers (NFZ, windbreaks `>= 3.2m`, pylons, boulders).
    3. **Live Weather & Field Conditions:** Temperature/humidity/wind regimes (`Clear`, `Breeze`, `Humid Mist`, `Hot 38°C`, `Gusty`, `Storm`), terrain slopes (`0–6`), VRA dosages (`0.5x–3x`), and mid-flight faults/NFZs.

---

## Slide 3: Field Scenarios & Physical Energy Model
- **Coupled Step Energy Model (Ground Slope + Canopy Clearance + Weather Drag):**
  $$\text{Energy} = (\text{Base} \times \text{Wind} \times \text{WeatherDrag} + \text{AltClimb}) \times (1 + 0.28 \cdot \text{TankRatio}) + \text{90° Turn} + \text{Spray} + \text{HoverWait}$$
- **5 Realistic Row-Crop Farm Topologies + 1-Dock (Smallholder) & Multi-Dock Modes:**
  1. **Row-Crop Commercial Farm (`OPEN_ACREAGE`)**: Horizontal crop beds + `FALLOW` tractor furrows + `6` pylons.
  2. **Structured Orchard (`STRUCTURED_ORCHARD`)**: Sprayable **mid-sized fruit tree rows (`canopy +1`, `2x` dose)** beside `FALLOW` pruning aisles and tall windbreak barriers.
  3. **Spot-Spray Pest Patches (`PATCHY_HOTSPOTS`)**: `15` isolated planted plots with `55%` urgent blight hotspots (`3x` priority).
  4. **Terraced Hillside Maze (`TERRACED_MAZE`)**: Stepped stone retaining walls (`elev 0..3`) with staggered gates.
  5. **Sloped Contour Row-Crops (`SLOPED_VRA_TERRAIN`)**: Concentric hillside terraces (`elev 0..6`), `FALLOW` contour bunds & `2x–3x` VRA zones.

---

## Slide 4: Literature Review
1. **Choset (2000) — *Boustrophedon Cellular Decomposition*:**
   - Splits non-convex obstacle regions into monotone sweep cells to avoid wasted turns.
2. **Gabriely & Rimon (2002) & Hazon & Kaminka (2008) — *STC / MSTC*:**
   - Uses Spanning Tree perimeter traversal over $2\times2$ blocks for linear-time fault-tolerant coverage.
3. **Kapoutsis et al. (2017) — *DARP (Divide Areas Algorithm)*:**
   - Iteratively adjusts distance weights to partition complex obstacle grids into balanced, connected robot sectors.
4. **Di Franco & Buttazzo (2016) — *Energy-Aware UAV CPP*:**
   - Captures turn/velocity energy costs and safe online Return-to-Launch (`RTL`) triggers.
5. **Golden & Wong (1981) / *EVRP-TSPWR*:**
   - Models finite spray payload, payload-dependent energy drain, and capacitated depot refilling (NP-hard).

---

## Slide 5: Algorithms Implemented & Core Innovation
- **Six Implemented Solvers:**
  1. **Greedy Nearest-Neighbor + BFS:** Simple uncoordinated local baseline.
  2. **Divide & Conquer Spatial Bisection + Dijkstra:** Recursively splits obstacle regions into clean monotone row-crop blocks (`OPEN_ACREAGE`).
  3. **Backtracking DFS + Wind/Slope A\*:** Wall-hugging DFS with heading-aware Wind/Slope A\* escapes (`TERRACED_MAZE`).
  4. **0/1 Knapsack + Held-Karp TSP DP:** Tank-bounded Knapsack sortie packing + exact Bitmask TSP (`PATCHY_HOTSPOTS`).
  5. **Max-Flow + Prim's MST + Conflict-Free Dock Scheduler (Proposed):** Connects DARP sectors, Edmonds-Karp Min-Cut bottlenecks, Prim's MST-STC bays, and online sortie re-anchoring (`STRUCTURED_ORCHARD`).
  6. **TSP Approximation (Prim's MST + Matching + 2-Opt):** Christofides-style MST + odd-endpoint matching + 2-Opt over slope climb, payload mass & refill cost (`SLOPED_VRA_TERRAIN`).
- **Key Algorithmic Innovations:**
  - **$O(1)$ Reverse-Dijkstra Safety Oracle:** Precomputes exact minimum `(cell, heading)` RTL energy back to nearest dock with payload coupling.
  - **Conflict-Free Dock Interval Scheduler:** Reserves future pad `[ETA, ETA + recharge]` intervals across shared/`1-Dock` hubs to curb airborne hover waste.

---

## Slide 6: Complexity & Mathematical Formulation
- **Computational Intractability (NP-Hard):**
  - Exact zero-revisit grid coverage with obstacles reduces from **Grid Hamiltonian Cycle**; finite tank capacity and variable VRA demands generalize **0/1 Knapsack** and **Capacitated VRP**.
- **Optimization Formulation (ILP):**
  - **Decision Variables:** UAV step edges $x_{u,i,j,t}$, spray actions $s_{u,i,t}$, dock refills $r_{u,d,t}$, battery state $B_{u,t}$, spray tank $Q_{u,t}$.
  - **Objective:** Minimize total flight, wind, turn, slope climb, payload mass, spray, and dock hover-wait energy + makespan.
  - **Constraints:** `100%` crop coverage, obstacle exclusion, payload-coupled battery SoC, tank refill resets, and pad concurrency $\le C_{\text{pad}}$ (critical under `1-Dock` contention).

---

## Slide 7: System Architecture & Interactive Features
- **Engine & Verification:**
  - Deterministic `Mulberry32` PRNG, BFS connectivity auto-repair, and **13/13** headless verification suites (`100%` coverage invariant).
- **Workbench Capabilities:**
  - **1-Dock (`SINGLE_DOCK`) Default for Single UAV + ON/OFF Toggle:** Defaults Single UAV to `1` depot with interactive `1-Dock ON/OFF` switching across Single & Multi-UAV Fleet, plus **k-Median Depot Optimization**.
  - **Mid-Sized Canopy, Weather & Scout Modes:** Paint sprayable **Mid-Sized Trees**, select **6 Weather Conditions** (`Temp/RH/Wind`), and switch **Fertilizer / Pesticide / Weedicide** Scout maps.
  - **Live Race, Advisor & Real Autopilot Export:** Real-time multi-algorithm race, automated **Planner Advisor**, mid-mission `FAULT / HOLD / RESUME / RTL / HOTSPOT_RUSH` injection, and **QGroundControl `.plan`** / **MAVLink `.waypoints`** export.

---

## Slide 8: Empirical Results (15 Seeds × 5 Farm Topologies = 450 Runs)
Every solver achieved **100.0% crop coverage**, and **each farm scenario crowned its specialized algorithm**:

| Farm Scenario | Winning Algorithm | Avg Energy | Saved vs Greedy | Turns90 | Revisit% |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Row-Crop Commercial Farm** (`OPEN_ACREAGE`) | **D&C + Dijkstra** | `1844.3 E` | **`+22.9%`** | `151` *(min)* | `13.2%` |
| **Structured Orchard** (`STRUCTURED_ORCHARD`) | **Flow + MST + Dock Sched** *(Proposed)* | `1573.1 E` | **`+3.3%`** | `159` *(min)* | `9.6%` *(min)* |
| **Spot-Spray Pest Patches** (`PATCHY_HOTSPOTS`) | **0/1 Knapsack + Held-Karp DP** | `956.1 E` | **`+3.7%`** | `116` *(min)* | `6.5%` *(min)* |
| **Terraced Hillside Maze** (`TERRACED_MAZE`) | **Backtrack DFS + Wind-A\*** | `2769.7 E` | **`+9.6%`** | `378` *(min)* | `26.0%` *(min)* |
| **Sloped Contour Row-Crops** (`SLOPED_VRA_TERRAIN`) | **TSP Approx + 2-Opt** | `2996.5 E` | **`+3.3%`** | `252` | `18.5%` |

---

## Slide 9: Conclusion & Future Scope
- **Conclusion:**
  - Designed a multi-UAV agricultural mission planner unifying **realistic row-crop fields**, **1-Dock smallholder contention**, **coupled drone physics**, and **6 distinct algorithmic paradigms**.
  - Proved empirically across `450` runs that terrain & farm geometry dictate the optimal solver (`+3.3%` to `+22.9%` energy savings, zero single-algorithm dominance).
  - Bridged theory to field readiness via **QGroundControl `.plan`** and **MAVLink `.waypoints`** export.
- **Future Scope:**
  - Synchronized mobile ground refill rover + multi-UAV routing for oversized fields.
  - Hardware-in-the-loop (PX4 SITL / ROS 2) flight validation with live multispectral camera streams.
