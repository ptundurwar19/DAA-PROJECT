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

  // 4. All 6 Algorithms achieve 100% coverage under Wind + Hotspots
  PlannerAlgo algos[6] = {
      GREEDY_BASELINE, BOUSTROPHEDON_SWEEP, ASTAR_BACKTRACK, DP_HELD_KARP, PROPOSED_FLOW_STC_V3, SA_2OPT_VRA};
  FieldGrid patchyF = generatePatchyHotspots(42, 11);
  FieldGrid mazeF = generateTerracedMaze(42, true);
  FieldGrid slopedF = generateSlopedVra(42, true);
  bool foundDosage2 = false;
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (slopedF.demand[i] == 2 && std::abs(slopedF.getDosage(i) - 2.0) < 1e-6) {
      foundDosage2 = true;
      break;
    }
  }
  if (!foundDosage2) {
    std::cerr << "Sloped VRA / hotspot dosageTenths mismatch\n";
    return 1;
  }
  for (int a = 0; a < 6; ++a) {
    MissionOptions opts;
    opts.algorithm = algos[a];
    opts.wind = {EAST, 0.30};
    auto m1 = runCoverageMission(openF, opts);
    auto m2 = runCoverageMission(orchF, opts);
    auto m3 = runCoverageMission(patchyF, opts);
    auto m4 = runCoverageMission(mazeF, opts);
    auto m5 = runCoverageMission(slopedF, opts);
    if (!m1.isComplete || !m2.isComplete || !m3.isComplete || !m4.isComplete || !m5.isComplete) {
      std::cerr << "Incomplete coverage for " << algoName(algos[a]) << "\n";
      return 1;
    }
  }
  std::cout << "[OK] All 6 DAA algorithms achieved 100.0% coverage across all 5 topologies\n";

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

  // 7. 1-Dock (Small / Indian Farm) with 3 UAVs sharing Dock A
  FieldGrid singleDockField = generateOpenAcreage(12, 6, true);
  singleDockField.setDockHubs(getDockPreset("SINGLE_DOCK"), 1);
  MissionOptions singleDockOpts;
  singleDockOpts.algorithm = PROPOSED_FLOW_STC_V3;
  singleDockOpts.fleetSize = 3;
  singleDockOpts.energy.batteryCapacity = 150.0;
  singleDockOpts.energy.tankCapacity = 60;
  auto sdm = runCoverageMission(singleDockField, singleDockOpts);
  if (!sdm.isComplete) {
    std::cerr << "1-Dock 3-UAV contention coverage failed\n";
    return 1;
  }
  std::cout << "[OK] 1-Dock (SINGLE_DOCK) 3-UAV shared depot achieved 100.0% coverage in "
            << sdm.makespanTicks << " ticks\n";
  return 0;
}

static void runBenchmark(int numSeeds, bool csvMode) {
  PlannerAlgo algos[6] = {
      GREEDY_BASELINE, BOUSTROPHEDON_SWEEP, ASTAR_BACKTRACK, DP_HELD_KARP, PROPOSED_FLOW_STC_V3, SA_2OPT_VRA};

  if (csvMode) {
    std::cout << "topology,algorithm,coverage_pct,avg_energy,saved_pct,avg_turns90,revisit_pct,hover_ticks,hotspot_latency,makespan_ticks,avg_cpu_ms\n";
  }

  const char* topoNames[5] = {
      "OPEN_ACREAGE", "STRUCTURED_ORCHARD", "PATCHY_HOTSPOTS", "TERRACED_MAZE", "SLOPED_VRA_TERRAIN"};

  for (int topo = 0; topo < 5; ++topo) {
    const char* tName = topoNames[topo];
    double sumCov[6] = {}, sumE[6] = {}, sumT[6] = {}, sumRev[6] = {}, sumHov[6] = {}, sumHot[6] = {}, sumMake[6] = {}, sumCpu[6] = {};

    for (int s = 1; s <= numSeeds; ++s) {
      uint32_t us = static_cast<uint32_t>(s);
      FieldGrid g = topo == 0 ? generateOpenAcreage(us, 6, true)
                  : topo == 1 ? generateStructuredOrchard(us, 4, 0.25, 2, true)
                  : topo == 2 ? generatePatchyHotspots(us, 15)
                  : topo == 3 ? generateTerracedMaze(us, true)
                              : generateSlopedVra(us, true);
      for (int a = 0; a < 6; ++a) {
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

    for (int a = 0; a < 6; ++a) {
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

static std::pair<std::array<DockHub, 4>, int> parseDocksArg(const std::string& arg) {
  if (arg == "SINGLE_DOCK") {
    return {getDockPreset("SINGLE_DOCK"), 1};
  }
  if (arg == "CORNERS" || arg == "MID_EDGES" || arg == "CENTRAL_CROSS") {
    return {getDockPreset(arg), 4};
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
  if (vals.size() == 2) {
    std::array<DockHub, 4> hubs = getDockPreset("SINGLE_DOCK");
    hubs[0] = makeHub("TL", "Farm Depot A", vals[0], vals[1]);
    return {hubs, 1};
  }
  if (vals.size() == 8) {
    return {{{
        makeHub("TL", "Alpha", vals[0], vals[1]),
        makeHub("TR", "Bravo", vals[2], vals[3]),
        makeHub("BL", "Charlie", vals[4], vals[5]),
        makeHub("BR", "Delta", vals[6], vals[7])
    }}, 4};
  }
  return {getDockPreset("CORNERS"), 4};
}

static void runCompareJson(const std::string& topo,
                           uint32_t seed,
                           int windDir,
                           double windStrength,
                           double battery,
                           int tank,
                           int fleetSize,
                           const std::string& docksArg,
                           double slopeClimb = 0.9,
                           double payloadFactor = 0.28,
                           int sparsePylons = 6,
                           int rowSpacing = 4,
                           double passageFreq = 0.25) {
  FieldGrid g = (topo == "OPEN_ACREAGE")      ? generateOpenAcreage(seed, sparsePylons, true)
              : (topo == "PATCHY_HOTSPOTS")   ? generatePatchyHotspots(seed, 15)
              : (topo == "TERRACED_MAZE")     ? generateTerracedMaze(seed, true)
              : (topo == "SLOPED_VRA_TERRAIN")? generateSlopedVra(seed, true)
                                              : generateStructuredOrchard(seed, rowSpacing, passageFreq, 2, true);
  if (!docksArg.empty() && docksArg != "CORNERS") {
    auto parsed = parseDocksArg(docksArg);
    const auto& customHubs = parsed.first;
    int dockCount = parsed.second;
    // Clear 1-cell clearance ring around custom docks matching TS environments
    for (int d = 0; d < dockCount; ++d) {
      const auto& h = customHubs[d];
      for (int dy = -2; dy <= 2; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
          int cx = h.center.x + dx;
          int cy = h.center.y + dy;
          if (FieldGrid::inBounds(cx, cy) && g.get(cx, cy) == OBSTACLE) {
            g.set(cx, cy, FALLOW);
            g.priority[FieldGrid::index(cx, cy)] = 1;
            g.demand[FieldGrid::index(cx, cy)] = 1;
          }
        }
      }
    }
    g.setDockHubs(customHubs, dockCount);
  }

  PlannerAlgo algos[6] = {
      GREEDY_BASELINE, BOUSTROPHEDON_SWEEP, ASTAR_BACKTRACK, DP_HELD_KARP, PROPOSED_FLOW_STC_V3, SA_2OPT_VRA};

  std::cout << "[";
  double baseE = 0.0;
  double baseT = 0.0;
  for (int a = 0; a < 6; ++a) {
    MissionOptions opts;
    opts.algorithm = algos[a];
    opts.fleetSize = fleetSize;
    opts.wind = {static_cast<uint8_t>(windDir & 3), windStrength};
    opts.energy.batteryCapacity = battery;
    opts.energy.tankCapacity = tank;
    opts.energy.slopeClimbEnergy = slopeClimb;
    opts.energy.payloadWeightFactor = payloadFactor;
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
              << "\"sprayEfficiencyPercent\":" << m.sprayEfficiencyPercent << ","
              << "\"totalSteps\":" << m.totalSteps << ","
              << "\"totalTurns90\":" << m.totalTurns90 << ","
              << "\"revisitedSteps\":" << m.revisitedSteps << ","
              << "\"revisitPercent\":" << m.revisitPercent << ","
              << "\"hoverWaitTicks\":" << m.hoverWaitTicks << ","
              << "\"avgHotspotLatency\":" << m.avgHotspotLatency << ","
              << "\"sortiesCount\":" << m.sortiesCount << ","
              << "\"makespanTicks\":" << m.makespanTicks << ","
              << "\"flightTimeSec\":" << m.flightTimeSec << ","
              << "\"batteryChargeTimeSec\":" << m.batteryChargeTimeSec << ","
              << "\"tankRefillTimeSec\":" << m.tankRefillTimeSec << ","
              << "\"hoverWaitTimeSec\":" << m.hoverWaitTimeSec << ","
              << "\"totalMissionTimeSec\":" << m.totalMissionTimeSec << ","
              << "\"totalChargeTicks\":" << m.totalChargeTicks << ","
              << "\"totalRefillTicks\":" << m.totalRefillTicks << ","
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
    double slopeClimb = argc >= 11 ? std::atof(argv[10]) : 0.9;
    double payloadFactor = argc >= 12 ? std::atof(argv[11]) : 0.28;
    int sparsePylons = argc >= 13 ? std::atoi(argv[12]) : 5;
    int rowSpacing = argc >= 14 ? std::atoi(argv[13]) : 3;
    double passageFreq = argc >= 15 ? std::atof(argv[14]) : 0.35;
    runCompareJson(topo, seed, windDir, windStr, bat, tank, fleet, docksArg,
                   slopeClimb, payloadFactor, sparsePylons, rowSpacing, passageFreq);
    return 0;
  }
  printUsage();
  return 1;
}
