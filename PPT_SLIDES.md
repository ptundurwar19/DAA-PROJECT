# Presentation Deck (9 Slides) — CS3212 DAA Course Project

---

## Slide 1: Title Slide
**Energy-Aware, Refill-Constrained Multi-UAV Coverage Path Planning for Precision Agriculture**
- **Course:** CS3212 — Design and Analysis of Algorithms (Units I–VI)
- **Dual-Runtime System:** Native C++14 Engine + Interactive React 19 / TypeScript Workbench
- **Core Goal:** 100% crop coverage minimizing **Energy**, **Turns**, **Makespan**, and **Dock Refill Delays**

---

## Slide 2: Problem Statement & Motivation
- **Real-World Gap:** Standard grid demos treat every step equally, ignoring real agricultural UAV limits.
- **Our Problem Statement:** Given a `40×40` heterogeneous farm field, `1–4` UAVs, and `4` docking hubs, plan collision-free routes that guarantee **100% coverage** under:
  1. **Battery & Refilling Limits:** Finite battery (`170 E`) & chemical tank (`80 L`) requiring multi-sortie dock returns without pad congestion.
  2. **Heterogeneous Obstacles:** No-Fly Zones (NFZ), Trees, Pylons, Terrain Rocks, and Protected/Pre-Sprayed Plants.
  3. **Variable Crops & Conditions:** `0.5x–3.0x` variable-rate dosages, `3x`-priority pest hotspots, terrain slope (`0–4`), anisotropic wind drift, and dynamic faults.

---

## Slide 3: Operational Physics & Field Model
- **Coupled Energy Model (per step):**
  $$\text{Energy} = (\text{Base Move} \times \text{Wind} + \text{Slope Climb}) \times (1 + 0.28 \cdot \text{TankRatio}) + \text{90° Turn} + \text{Spray}$$
- **5 Specialized Field Topologies + Custom Designer:**
  - *Open Acreage* • *Structured Orchard* • *Patchy Spot-Spray* • *Terraced Maze* • *Sloped VRA Terrain*
- **Agronomic Modes:** Fertilizer (`0.5x–3x`), Pesticide (spot blight), Weedicide (inter-row), with `STRICT` vs `OVERFLY_LOW` obstacle clearance.

---

## Slide 4: Literature Review (5 Foundational Papers)
1. **Choset (2000) — *Boustrophedon Cellular Decomposition (BCD)*:** Sweep-line critical points split non-convex obstacle spaces into monotone sub-cells.
2. **Gabriely & Rimon (2002) & Hazon & Kaminka (2008) — *STC / MSTC*:** Builds an MST over $2\times2$ mega-cells and walks its perimeter in $O(V)$ with zero backtracking & multi-robot fault tolerance.
3. **Kapoutsis et al. (2017) — *DARP*:** Iteratively balances distance weights to partition obstacle grids into equal, connected territories.
4. **Di Franco & Buttazzo (2016) — *Energy-Aware UAV CPP*:** Models turn/acceleration power drain and online safety **Return-to-Launch (RTL)** triggers.
5. **Golden & Wong (1981) / *EVRP-TSPWR*:** Models finite tank/battery capacity, payload mass drain, and depot refilling as NP-hard Capacitated Routing.

---

## Slide 5: System Architecture (What We Built)
- **Zero-DOM Simulation Core (TypeScript & C++14 Parity):**
  - `1,600`-byte flat typed grids, bit-exact `Mulberry32` PRNG, BFS connectivity validator, and Reverse-Dijkstra Safety Oracle (`O(1)` RTL energy lookup).
- **Interactive Workbench & Live GCS:**
  - **Field & Dock Designer:** Paint 5 obstacle types, elevation, VRA doses; relocate docks or run **k-Median Depot Optimization**.
  - **Mid-Flight Dynamics:** Live `HOLD / RESUME / RTL / Blight Rush`, UAV motor fault recovery, mid-flight NFZ drops, and wind shifts.
  - **Real Autopilot Export:** Generates **QGroundControl `.plan`** (with `MAV_CMD_DO_SET_SERVO` spray PWM) and **MAVLink `.waypoints`**.

---

## Slide 6: 6 Algorithms Mapped to CS3212 Syllabus (Units I–VI)
| Algorithm | CS3212 Unit | Core Mechanism | Best Terrain |
| :--- | :--- | :--- | :--- |
| **Greedy Nearest-Frontier** | Units I & IV | Nearest cell + unweighted BFS dock return | Baseline reference |
| **Choset BCD Sweep** | Unit II (D&C) | Critical-point cellular decomposition + crosswind passes | Open Flat Acreage |
| **Wall-Follow DFS + Wind A\*** | Units I & IV | Warnsdorff DFS + `(x, y, heading)` Wind/Slope A\* | Terraced Maze & Orchard |
| **0/1 Knapsack + Held-Karp DP** | Unit III (DP) | Tank-capacity Knapsack + $O(K^2 2^K)$ Bitmask TSP | Patchy Spot-Spray |
| **DARP + MST-STC + Max-Flow** | Units IV & V | DARP connected sectors + Prim MST-STC + Edmonds-Karp Min-Cut + Conflict-Free Dock Scheduling | Multi-UAV Orchard / Low Hotspot SLA |
| **SA 2-Opt VRA Solver** | Unit VI | Simulated Annealing 2-Opt over slope, payload & VRA | Sloped VRA Terrain |

---

## Slide 7: Theoretical Analysis — NP-Hardness & Unit VI ILP
- **NP-Completeness Proof ($\text{HC} \le_P \text{E-CPP}$):**
  - **In NP:** Verifying $K$ UAV paths over $T$ ticks takes polynomial $O(K \cdot T)$ time.
  - **Reduction:** Setting $K=1$, $B_{\max}=Q_{\max}=\infty$, zero wind/slope, and unit demand reduces **Grid Hamiltonian Cycle** directly to zero-revisit coverage ($n \cdot E_{\text{move}}$). Finite tank $Q_{\max}$ & hotspot priorities extend from **0/1 Knapsack** & **Capacitated VRP**.
- **Unit VI ILP Model:**
  - Binary flight $x_{u,i,j,t}$, spray $s_{u,i,t}$, refill $r_{u,d,t}$; continuous battery $B_{u,t}$ & tank $Q_{u,t}$.
  - Enforces 100% coverage ($\sum s = 1$), obstacle exclusion, payload-coupled SoC drain, tank refill resets, and dock pad capacity ($\sum_u r_{u,d,t} \le C_{\text{pad}}$).

---

## Slide 8: Empirical Results & Verification
- **100.0% Coverage Verified** across all **6 algorithms × 5 topologies** in both TS (`15` seeds) and Native C++14 (`10` seeds), plus **12/12 headless tests** & mid-flight fault recovery.
- **No Single Algorithm Wins Everywhere (Validates DAA Paradigm Trade-offs):**
  - *Open Acreage:* **SA 2-Opt** (`+9.4%` energy saved) & **Choset BCD** (`+9.2%`, `261` vs `375` turns).
  - *Terraced Maze & Orchard:* **Wind-A\* + DFS** (`+16.0%` & `+9.4%` energy saved); Choset BCD & Held-Karp upgrades cut Maze energy by **360–2,386 E**.
  - *Patchy Hotspots:* **0/1 Knapsack + Held-Karp DP** (`+2.2%` energy saved, `149` vs `186` turns).
  - *Sloped VRA:* **SA 2-Opt VRA** (`+4.0%` energy saved, `288` vs `392` turns).
  - *Hotspot SLA:* **DARP + MST-STC** achieves lowest pest response latency (`238–246` ticks).

---

## Slide 9: Conclusion & Future Scope
- **Key Takeaways:**
  - Unified **CS3212 Units I–VI** into a working precision-agriculture multi-UAV mission planner.
  - Demonstrated why terrain structure, wind, payload weight, and tank limits dictate algorithm choice—guided by an automated **Planner Advisor**.
  - Bridged theory to practice with **Native C++14 acceleration** and **QGC / MAVLink autopilot export**.
- **Future Scope:**
  - Mobile ground charging/refill rovers (synchronized truck–UAV routing).
  - Real-time multi-spectral camera ingestion & ROS 2 / PX4 SITL flight-in-the-loop testing.
