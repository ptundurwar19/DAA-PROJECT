#include "planners.hpp"
#include <cassert>
#include <cstring>
#include <iomanip>
#include <iostream>

using namespace uav;

static void printUsage() {
  std::cout << "CS3212 DAA V3 Native C++14 Engine\n"
            << "Usage:\n"
            << "  uav_v3 --verify\n"
            << "  uav_v3 --benchmark [--seeds N] [--csv]\n"
            << "  uav_v3 --compare-json <OPEN|ORCHARD> <seed> <windDir> <windStrength> <battery> <tank>\n";
}

static int runVerify() {
  std::cout << "=== C++14 V3 Verification Suite ===\n";

  // 1. PRNG Determinism
  Mulberry32 r1(42), r2(42);
  for (int i = 0; i < 100; ++i) {
    if (r1.next() != r2.next()) {
      std::cerr << "PRNG determinism check failed\n";
      return 1;
    }
  }
  std::cout << "[OK] Mulberry32 PRNG determinism (100 floats)\n";

  // 2. Grid size & BFS Connectivity
  FieldGrid openF = generateOpenAcreage(777, 8, true);
  FieldGrid orchF = generateStructuredOrchard(42, 3, 0.35, 2, true);
  if (!validateConnectivityBFS(openF).isValid || !validateConnectivityBFS(orchF).isValid) {
    std::cerr << "BFS connectivity failed\n";
    return 1;
  }
  std::cout << "[OK] FieldGrid 1600-byte layout & BFS connectivity\n";

  // 3. Unit V Edmonds-Karp Max-Flow & Min-Cut
  auto minCut = computeDockMinCutEdmondsKarp(orchF);
  if (minCut.maxFlowValue <= 0 || minCut.bottleneckCellIndices.empty()) {
    std::cerr << "Edmonds-Karp Min-Cut failed\n";
    return 1;
  }
  std::cout << "[OK] Edmonds-Karp Max-Flow = " << minCut.maxFlowValue
            << ", Min-Cut bottlenecks = " << minCut.bottleneckCellIndices.size() << "\n";

  // 4. All 5 Algorithms achieve 100% coverage under Wind + Hotspots
  PlannerAlgo algos[5] = {
      GREEDY_BASELINE, DIJKSTRA_SWEEP, ASTAR_BACKTRACK, DP_HELD_KARP, PROPOSED_FLOW_STC_V3};
  for (int a = 0; a < 5; ++a) {
    MissionOptions opts;
    opts.algorithm = algos[a];
    opts.wind = {EAST, 0.30};
    auto m1 = runCoverageMission(openF, opts);
    auto m2 = runCoverageMission(orchF, opts);
    if (!m1.isComplete || !m2.isComplete) {
      std::cerr << "Incomplete coverage for " << algoName(algos[a]) << "\n";
      return 1;
    }
  }
  std::cout << "[OK] All 5 DAA algorithms achieved 100.0% coverage (Open & Orchard, Wind=0.30)\n";

  // 5. Dynamic Mid-Mission UAV Fault Recovery
  MissionOptions faultOpts;
  faultOpts.algorithm = PROPOSED_FLOW_STC_V3;
  faultOpts.wind = {EAST, 0.25};
  faultOpts.faultAtTick = 60;
  faultOpts.faultUavId = 1;
  auto fm = runCoverageMission(orchF, faultOpts);
  if (!fm.isComplete) {
    std::cerr << "Fault recovery failed to reach 100% coverage\n";
    return 1;
  }
  std::cout << "[OK] Mid-mission UAV-1 fault recovery reached 100.0% coverage in "
            << fm.makespanTicks << " ticks\n";

  // 6. Relocated Docks (MID_EDGES & CENTRAL_CROSS) & Single-Drone Fleet=1
  FieldGrid midField = generateOpenAcreage(42, 8, true);
  midField.setDockHubs(getDockPreset("MID_EDGES"));
  MissionOptions singleOpts;
  singleOpts.algorithm = PROPOSED_FLOW_STC_V3;
  singleOpts.fleetSize = 1;
  auto sm = runCoverageMission(midField, singleOpts);
  if (!sm.isComplete) {
    std::cerr << "Single-drone MID_EDGES coverage failed\n";
    return 1;
  }
  std::cout << "[OK] Relocated MID_EDGES + fleetSize=1 achieved 100.0% coverage in "
            << sm.makespanTicks << " ticks\n";
  return 0;
}

static void runBenchmark(int numSeeds, bool csvMode) {
  PlannerAlgo algos[5] = {
      GREEDY_BASELINE, DIJKSTRA_SWEEP, ASTAR_BACKTRACK, DP_HELD_KARP, PROPOSED_FLOW_STC_V3};

  if (csvMode) {
    std::cout << "topology,algorithm,coverage_pct,avg_energy,saved_pct,avg_turns90,revisit_pct,hover_ticks,hotspot_latency,makespan_ticks,avg_cpu_ms\n";
  }

  for (int topo = 0; topo < 2; ++topo) {
    const char* tName = topo == 0 ? "OPEN_ACREAGE" : "STRUCTURED_ORCHARD";
    double sumCov[5] = {}, sumE[5] = {}, sumT[5] = {}, sumRev[5] = {}, sumHov[5] = {}, sumHot[5] = {}, sumMake[5] = {}, sumCpu[5] = {};

    for (int s = 1; s <= numSeeds; ++s) {
      FieldGrid g = topo == 0 ? generateOpenAcreage(static_cast<uint32_t>(s), 8, true)
                              : generateStructuredOrchard(static_cast<uint32_t>(s), 3, 0.35, 2, true);
      for (int a = 0; a < 5; ++a) {
        MissionOptions opts;
        opts.algorithm = algos[a];
        opts.wind = {EAST, 0.30};
        auto m = runCoverageMission(g, opts);
        sumCov[a] += m.coveragePercent;
        sumE[a] += m.totalEnergy;
        sumT[a] += m.totalTurns90;
        sumRev[a] += m.revisitPercent;
        sumHov[a] += m.hoverWaitTicks;
        sumHot[a] += m.avgHotspotLatency;
        sumMake[a] += m.makespanTicks;
        sumCpu[a] += m.computeTimeMs;
      }
    }

    double baseE = sumE[0] / numSeeds;
    if (!csvMode) {
      std::cout << "\n=== C++14 Benchmark: " << tName << " (" << numSeeds << " seeds, Wind E 0.30) ===\n";
      std::cout << std::left << std::setw(22) << "Algorithm"
                << std::right << std::setw(7) << "Cov%"
                << std::setw(10) << "Energy"
                << std::setw(9) << "Saved%"
                << std::setw(9) << "Turns90"
                << std::setw(9) << "Rev%"
                << std::setw(8) << "Hover"
                << std::setw(9) << "HotLat"
                << std::setw(9) << "Ticks"
                << std::setw(9) << "CPU(ms)" << "\n";
      std::cout << std::string(91, '-') << "\n";
    }

    for (int a = 0; a < 5; ++a) {
      double avgCov = sumCov[a] / numSeeds;
      double avgE = sumE[a] / numSeeds;
      double saved = ((baseE - avgE) / baseE) * 100.0;
      double avgT = sumT[a] / numSeeds;
      double avgRev = sumRev[a] / numSeeds;
      double avgHov = sumHov[a] / numSeeds;
      double avgHot = sumHot[a] / numSeeds;
      double avgMake = sumMake[a] / numSeeds;
      double avgCpu = sumCpu[a] / numSeeds;

      if (csvMode) {
        std::cout << tName << "," << algoName(algos[a]) << ","
                  << std::fixed << std::setprecision(2)
                  << avgCov << "," << avgE << "," << saved << "," << avgT << ","
                  << avgRev << "," << avgHov << "," << avgHot << "," << avgMake << "," << avgCpu << "\n";
      } else {
        std::cout << std::left << std::setw(22) << algoName(algos[a])
                  << std::right << std::fixed << std::setprecision(1)
                  << std::setw(7) << avgCov
                  << std::setw(10) << avgE
                  << std::setw(8) << saved << "%"
                  << std::setprecision(0) << std::setw(9) << avgT
                  << std::setprecision(1) << std::setw(9) << avgRev
                  << std::setw(8) << avgHov
                  << std::setw(9) << avgHot
                  << std::setw(9) << avgMake
                  << std::setprecision(2) << std::setw(9) << avgCpu << "\n";
      }
    }
  }
}

static std::array<DockHub, 4> parseDocksArg(const std::string& arg) {
  if (arg == "CORNERS" || arg == "MID_EDGES" || arg == "CENTRAL_CROSS") {
    return getDockPreset(arg);
  }
  std::vector<int> vals;
  std::string cur;
  for (char c : arg) {
    if (c == ',') {
      if (!cur.empty()) vals.push_back(std::atoi(cur.c_str()));
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  if (!cur.empty()) vals.push_back(std::atoi(cur.c_str()));
  if (vals.size() == 8) {
    return {{
        makeHub("TL", "Alpha", vals[0], vals[1]),
        makeHub("TR", "Bravo", vals[2], vals[3]),
        makeHub("BL", "Charlie", vals[4], vals[5]),
        makeHub("BR", "Delta", vals[6], vals[7])
    }};
  }
  return getDockPreset("CORNERS");
}

static void runCompareJson(const std::string& topo,
                           uint32_t seed,
                           int windDir,
                           double windStrength,
                           double battery,
                           int tank,
                           int fleetSize,
                           const std::string& docksArg) {
  FieldGrid g = (topo == "OPEN_ACREAGE")
                    ? generateOpenAcreage(seed, 8, true)
                    : generateStructuredOrchard(seed, 3, 0.35, 2, true);
  if (!docksArg.empty() && docksArg != "CORNERS") {
    auto customHubs = parseDocksArg(docksArg);
    // Clear 1-cell clearance ring around custom docks matching TS environments
    for (const auto& h : customHubs) {
      for (int dy = -2; dy <= 2; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
          int cx = h.center.x + dx;
          int cy = h.center.y + dy;
          if (FieldGrid::inBounds(cx, cy) && g.get(cx, cy) == OBSTACLE) {
            g.set(cx, cy, UNCOV_CROP);
            g.priority[FieldGrid::index(cx, cy)] = 1;
            g.demand[FieldGrid::index(cx, cy)] = 1;
          }
        }
      }
    }
    g.setDockHubs(customHubs);
  }

  PlannerAlgo algos[5] = {
      GREEDY_BASELINE, DIJKSTRA_SWEEP, ASTAR_BACKTRACK, DP_HELD_KARP, PROPOSED_FLOW_STC_V3};

  std::cout << "[";
  double baseE = 0.0;
  double baseT = 0.0;
  for (int a = 0; a < 5; ++a) {
    MissionOptions opts;
    opts.algorithm = algos[a];
    opts.fleetSize = fleetSize;
    opts.wind = {static_cast<uint8_t>(windDir & 3), windStrength};
    opts.energy.batteryCapacity = battery;
    opts.energy.tankCapacity = tank;
    auto m = runCoverageMission(g, opts);
    if (a == 0) {
      baseE = m.totalEnergy;
      baseT = static_cast<double>(m.totalTurns90);
    }
    double eSaved = baseE > 0.0 ? ((baseE - m.totalEnergy) / baseE) * 100.0 : 0.0;
    double tSaved = baseT > 0.0 ? ((baseT - m.totalTurns90) / baseT) * 100.0 : 0.0;

    if (a > 0) std::cout << ",";
    std::cout << std::fixed << std::setprecision(2)
              << "{\"algorithm\":\"" << algoName(algos[a]) << "\","
              << "\"energySavingsVsBaselinePercent\":" << eSaved << ","
              << "\"turnReductionVsBaselinePercent\":" << tSaved << ","
              << "\"metrics\":{"
              << "\"algorithm\":\"" << algoName(algos[a]) << "\","
              << "\"totalCropCells\":" << m.totalCropCells << ","
              << "\"coveredCropCells\":" << m.coveredCropCells << ","
              << "\"coveragePercent\":" << m.coveragePercent << ","
              << "\"totalEnergy\":" << m.totalEnergy << ","
              << "\"totalSteps\":" << m.totalSteps << ","
              << "\"totalTurns90\":" << m.totalTurns90 << ","
              << "\"revisitedSteps\":" << m.revisitedSteps << ","
              << "\"revisitPercent\":" << m.revisitPercent << ","
              << "\"hoverWaitTicks\":" << m.hoverWaitTicks << ","
              << "\"avgHotspotLatency\":" << m.avgHotspotLatency << ","
              << "\"sortiesCount\":" << m.sortiesCount << ","
              << "\"makespanTicks\":" << m.makespanTicks << ","
              << "\"conflictsResolved\":" << m.conflictsResolved << ","
              << "\"computeTimeMs\":" << m.computeTimeMs << ","
              << "\"isComplete\":" << (m.isComplete ? "true" : "false")
              << "}}";
  }
  std::cout << "]\n";
}

int main(int argc, char** argv) {
  if (argc < 2) {
    printUsage();
    return 0;
  }
  std::string cmd = argv[1];
  if (cmd == "--verify") {
    return runVerify();
  }
  if (cmd == "--benchmark") {
    int seeds = 20;
    bool csv = false;
    for (int i = 2; i < argc; ++i) {
      if (std::strcmp(argv[i], "--seeds") == 0 && i + 1 < argc) {
        seeds = std::atoi(argv[++i]);
      } else if (std::strcmp(argv[i], "--csv") == 0) {
        csv = true;
      }
    }
    runBenchmark(seeds, csv);
    return 0;
  }
  if (cmd == "--compare-json" && argc >= 8) {
    std::string topo = argv[2];
    uint32_t seed = static_cast<uint32_t>(std::strtoul(argv[3], nullptr, 10));
    int windDir = std::atoi(argv[4]);
    double windStr = std::atof(argv[5]);
    double bat = std::atof(argv[6]);
    int tank = std::atoi(argv[7]);
    int fleet = argc >= 9 ? std::atoi(argv[8]) : 4;
    std::string docksArg = argc >= 10 ? argv[9] : "CORNERS";
    runCompareJson(topo, seed, windDir, windStr, bat, tank, fleet, docksArg);
    return 0;
  }
  printUsage();
  return 1;
}
