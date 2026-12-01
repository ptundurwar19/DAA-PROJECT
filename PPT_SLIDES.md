# Presentation Deck (9 Slides) — Multi-UAV Precision Agriculture Coverage Path Planning

---

## Slide 1: Title Slide
**Energy-Aware, Refill-Constrained Multi-UAV Coverage Path Planning for Precision Agriculture**
- **Focus:** Optimal Multi-Drone Field Coverage under Battery, Tank Refilling, Obstacles & Environmental Constraints
- **Platform:** Native C++14 Solver Engine + Interactive React / TypeScript Workbench
- **Objective:** Guarantee **100% crop coverage** while minimizing **Energy**, **90° Turns**, **Mission Time**, and **Dock Queue Delays**

---

## Slide 2: Problem Statement & Motivation
- **Why Standard Grid Coverage Fails in Real Farming:**
  - Classic planners treat every move as equal cost and assume infinite battery and chemical capacity.
- **Our Problem Statement:**
  - Route `1–4` agricultural UAVs over a `40×40` (`1,600`-cell) heterogeneous farm with `4` docking hubs to achieve **100% coverage** while handling:
    1. **Battery & Tank Refilling:** Finite battery (`170 E`) and spray tank (`80 L`) requiring safe multi-sortie dock returns without pad congestion.
    2. **Diverse Obstacles:** No-Fly Zones (NFZ), Trees, Pylons, Terrain Rocks, and Protected/Pre-Sprayed Plants.
    3. **Crops & Field Conditions:** Variable dosages (`0.5x–3.0x`), priority pest hotspots, terrain slopes, wind drift, and mid-flight UAV faults.

---

## Slide 3: Physical Constraints & Field Model
- **Coupled Step Energy Model:**
  $$\text{Energy} = (\text{Base Move} \times \text{Wind} + \text{Slope Climb}) \times (1 + 0.28 \cdot \text{TankRatio}) + \text{90° Turn} + \text{Spray}$$
- **5 Specialized Field Topologies + Interactive Designer:**
  - Open Acreage • Structured Orchard • Patchy Spot-Spray • Terraced Maze • Sloped VRA Terrain
- **Agronomic Modes & Flight Rules:**
  - Fertilizer (`0.5x–3x` VRA), Pesticide (blight spots), Weedicide (inter-row), plus `STRICT` vs `OVERFLY_LOW` obstacle rules.

---

## Slide 4: Literature Review
1. **Choset (2000) — *Boustrophedon Cellular Decomposition (BCD)*:**
   - Uses sweep-line critical points to split non-convex obstacle areas into clean monotone sub-cells.
2. **Gabriely & Rimon (2002) & Hazon & Kaminka (2008) — *STC / MSTC*:**
   - Builds a Minimum Spanning Tree over $2\times2$ cells and walks its perimeter in $O(V)$ with zero backtracking and multi-drone fault tolerance.
3. **Kapoutsis et al. (2017) — *DARP (Divide Areas Algorithm)*:**
   - Iteratively adjusts distance weights to partition obstacle grids into balanced, connected multi-UAV sectors.
4. **Di Franco & Buttazzo (2016) — *Energy-Aware UAV CPP*:**
   - Models turn/acceleration energy drain and triggers online Return-to-Launch (`RTL`) before battery depletion.
5. **Golden & Wong (1981) / *EVRP-TSPWR*:**
   - Formulates finite chemical tank, payload weight drain, and depot refilling as Capacitated Routing (NP-hard).

---

## Slide 5: Algorithms Implemented & Compared
1. **Greedy Nearest-Frontier + BFS:** Baseline nearest-cell heuristic with unweighted BFS dock return.
2. **Choset BCD Sweep:** Critical-point cellular decomposition + crosswind passes (excels on *Open Acreage*).
3. **Wall-Follow DFS + Wind/Slope A\*:** Warnsdorff degree-aware DFS + `(x, y, heading)` A\* jumps (excels on *Terraced Maze & Orchard*).
4. **0/1 Knapsack + Held-Karp DP:** Tank-bounded Knapsack sortie packing + exact Bitmask TSP (tailored for *Patchy Spot-Spray*).
5. **DARP + MST-STC + Flow Scheduler (Proposed):** Connected DARP sectors + Prim MST-STC + Edmonds-Karp Min-Cut bottlenecks + Conflict-Free Dock Interval Scheduling (lowest *Hotspot Latency*).
6. **Simulated Annealing 2-Opt VRA:** Local search optimizing strip order & direction under slope, payload weight & VRA (excels on *Sloped VRA Terrain*).

---

## Slide 6: Problem Complexity & Mathematical Model
- **Why Exact Optimization Doesn't Scale Alone (NP-Hard):**
  - Even single-UAV zero-revisit coverage with obstacles reduces from **Grid Hamiltonian Cycle**; adding tank limits and hotspots generalizes **0/1 Knapsack** and **Capacitated VRP**.
- **Integer Linear Programming (ILP) Formulation:**
  - **Variables:** Flight edges $x_{u,i,j,t}$, spray actions $s_{u,i,t}$, dock refills $r_{u,d,t}$, battery $B_{u,t}$, tank $Q_{u,t}$.
  - **Objective:** Minimize total flight, wind, turn, slope, payload, spray, and hover-wait energy + makespan.
  - **Constraints:** 100% crop coverage, obstacle exclusion, payload-coupled battery SoC, tank refill resets, and dock pad capacity ($\le C_{\text{pad}}$).

---

## Slide 7: System Architecture & Features Built
- **Dual-Runtime Engine (TypeScript + C++14 Parity):**
  - `1,600`-cell typed grids, deterministic `Mulberry32` PRNG, BFS connectivity validator, and Reverse-Dijkstra Safety Oracle (`O(1)` RTL energy lookup).
- **Interactive Workbench:**
  - **Field & Dock Designer:** Paint 5 obstacle types, elevation & VRA dosages; drag/relocate docks or run **k-Median Depot Optimization**.
  - **Side-by-Side Race & Benchmark Lab:** Real-time multi-algorithm race + automated **Planner Advisor** recommending the best solver for any custom map.
- **Live GCS & Real Autopilot Export:**
  - Issue `HOLD / RESUME / RTL / Blight Rush`, inject mid-flight faults, NFZs & wind shifts, and export **QGroundControl `.plan`** & **MAVLink `.waypoints`**.

---

## Slide 8: Empirical Results & Verification
- **Verification:** `12/12` headless TS tests, C++14 `--verify` suite, and **100.0% coverage** across all **6 algorithms × 5 topologies** (15 TS seeds & 10 C++ seeds).
- **Key Findings (No Single Solver Wins Every Field):**
  - **Open Acreage:** SA 2-Opt (`+9.4%` energy) & Choset BCD (`+9.2%`, `261` vs `375` turns).
  - **Terraced Maze & Orchard:** Wind-A\* + DFS (`+16.0%` & `+9.4%` energy saved); Choset BCD & Held-Karp upgrades cut Maze energy by `360–2,386 E`.
  - **Patchy Hotspots:** 0/1 Knapsack + Held-Karp DP (`+2.2%` energy, `149` vs `186` turns).
  - **Sloped VRA Terrain:** SA 2-Opt VRA (`+4.0%` energy, `288` vs `392` turns).
  - **Fastest Pest Response:** DARP + MST-STC achieves lowest hotspot latency (`238–246` ticks).

---

## Slide 9: Conclusion & Future Scope
- **Conclusion:**
  - Built an end-to-end **Multi-UAV Precision Agriculture Mission Planner** handling battery limits, tank refilling, dock contention, heterogeneous obstacles, VRA dosages, wind, and slope.
  - Demonstrated both theoretically and empirically why terrain and operational constraints determine the winning algorithm.
  - Bridged simulation to real drones via **Native C++14 execution** and **QGC / MAVLink autopilot export**.
- **Future Scope:**
  - Mobile ground refill/battery-swapping rovers (synchronized truck–UAV routing).
  - Live multispectral drone feed integration & PX4 SITL / ROS 2 hardware-in-the-loop testing.
