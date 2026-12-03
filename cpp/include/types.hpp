#ifndef UAV_V3_TYPES_HPP
#define UAV_V3_TYPES_HPP

#include <array>
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>

namespace uav {

constexpr int GRID_W = 40;
constexpr int GRID_H = 40;
constexpr int TOTAL_CELLS = GRID_W * GRID_H; // 1600
constexpr int DOCK_SIZE = 3;

enum CellType : uint8_t {
  UNCOV_CROP = 0,
  OBSTACLE = 1,
  DOCKING_HUB = 2,
  FLIGHT_TRAIL = 3,
  TREATED_CROP = 4,
  FALLOW = 5,
  PRE_TREATED = 6
};

enum Heading : uint8_t {
  NORTH = 0,
  EAST = 1,
  SOUTH = 2,
  WEST = 3
};

constexpr int DX[4] = {0, 1, 0, -1};
constexpr int DY[4] = {-1, 0, 1, 0};

struct Coord {
  int x;
  int y;
};

struct DockHub {
  const char* id;
  const char* name;
  int startX;
  int startY;
  Coord center;
};

inline DockHub makeHub(const char* id, const char* name, int cx, int cy) {
  int x = std::max(1, std::min(GRID_W - 2, cx));
  int y = std::max(1, std::min(GRID_H - 2, cy));
  return {id, name, x - 1, y - 1, {x, y}};
}

inline int getDockPresetCount(const std::string& preset) {
  return preset == "SINGLE_DOCK" ? 1 : 4;
}

inline std::array<DockHub, 4> getDockPreset(const std::string& preset) {
  if (preset == "SINGLE_DOCK") {
    int cx = GRID_W / 2 - 1;
    int cy = GRID_H / 2 - 1;
    return {{
        makeHub("TL", "Alpha", cx, cy),
        makeHub("TL", "Alpha", cx, cy),
        makeHub("TL", "Alpha", cx, cy),
        makeHub("TL", "Alpha", cx, cy)
    }};
  }
  if (preset == "MID_EDGES") {
    return {{
        makeHub("TL", "Alpha", GRID_W / 2, 1),
        makeHub("TR", "Bravo", GRID_W - 2, GRID_H / 2),
        makeHub("BL", "Charlie", 1, GRID_H / 2),
        makeHub("BR", "Delta", GRID_W / 2, GRID_H - 2)
    }};
  }
  if (preset == "CENTRAL_CROSS") {
    return {{
        makeHub("TL", "Alpha", 13, 13),
        makeHub("TR", "Bravo", 26, 13),
        makeHub("BL", "Charlie", 13, 26),
        makeHub("BR", "Delta", 26, 26)
    }};
  }
  return {{
      makeHub("TL", "Alpha", 1, 1),
      makeHub("TR", "Bravo", GRID_W - 2, 1),
      makeHub("BL", "Charlie", 1, GRID_H - 2),
      makeHub("BR", "Delta", GRID_W - 2, GRID_H - 2)
  }};
}

inline const std::array<DockHub, 4>& getDockHubs() {
  static const std::array<DockHub, 4> hubs = getDockPreset("CORNERS");
  return hubs;
}

inline int countTurns90(uint8_t fromH, uint8_t toH) {
  int diff = std::abs(static_cast<int>(fromH) - static_cast<int>(toH));
  return diff == 3 ? 1 : diff;
}

struct WindConfig {
  // Direction the wind blows TOWARD (0=N,1=E,2=S,3=W); flying INTO wind opposes this
  uint8_t windDirection;
  // 0.0 = calm, 0.35 = moderate headwind/tailwind asymmetry
  double windStrength;
};

inline double windMoveMultiplier(uint8_t moveHeading, const WindConfig& wind) {
  if (wind.windStrength <= 0.0) return 1.0;
  int diff = std::abs(static_cast<int>(moveHeading) - static_cast<int>(wind.windDirection));
  if (diff == 3) diff = 1;
  // diff==0 => tailwind (-0.65 * strength), diff==2 => headwind (+1.25 * strength), diff==1 => crosswind (+0.1 * strength)
  if (diff == 0) return std::max(0.5, 1.0 - 0.65 * wind.windStrength);
  if (diff == 2) return 1.0 + 1.25 * wind.windStrength;
  return 1.0 + 0.10 * wind.windStrength;
}

struct EnergyConfig {
  double moveEnergy = 1.0;
  double turnEnergy = 1.5;
  double sprayEnergy = 0.25;
  double hoverEnergy = 0.8;
  double slopeClimbEnergy = 0.9;
  double payloadWeightFactor = 0.28;
  double batteryCapacity = 170.0;
  int tankCapacity = 80;
  int rechargeTicks = 14;
  int dockPadCapacity = 1;
  double secondsPerTick = 2.0;
  bool batterySwapMode = false;
  double batteryChargeRatePerTick = 14.0;
  int batterySwapTicks = 6;
  double tankRefillRatePerTick = 8.0;
  int hosePrimeTicks = 2;
  bool sequentialDockService = false;
};

struct DockServiceBreakdown {
  int batteryTicks = 0;
  int refillTicks = 0;
  int primeTicks = 0;
  int totalServiceTicks = 1;
};

inline DockServiceBreakdown computeDockServiceBreakdown(
    double batteryUsed, double tankUsed, const EnergyConfig& cfg) {
  int batteryTicks = 0;
  if (batteryUsed > 0.05) {
    batteryTicks = cfg.batterySwapMode
        ? std::max(1, cfg.batterySwapTicks)
        : std::max(1, static_cast<int>(std::ceil(batteryUsed / std::max(1.0, cfg.batteryChargeRatePerTick))));
  }
  int refillTicks = 0;
  if (tankUsed > 0.05) {
    refillTicks = std::max(1, static_cast<int>(std::ceil(tankUsed / std::max(1.0, cfg.tankRefillRatePerTick))));
  }
  int activePrime = (batteryTicks > 0 || refillTicks > 0) ? std::max(0, cfg.hosePrimeTicks) : 0;
  int core = cfg.sequentialDockService ? (batteryTicks + refillTicks) : std::max(batteryTicks, refillTicks);
  return {batteryTicks, refillTicks, activePrime, std::max(1, core + activePrime)};
}

inline int computeExpectedDockServiceTicks(const EnergyConfig& cfg) {
  return computeDockServiceBreakdown(cfg.batteryCapacity * 0.78, cfg.tankCapacity * 0.85, cfg).totalServiceTicks;
}

enum PlannerAlgo : uint8_t {
  GREEDY_BASELINE = 0,
  BOUSTROPHEDON_SWEEP = 1,
  ASTAR_BACKTRACK = 2,
  DP_HELD_KARP = 3,
  PROPOSED_FLOW_STC_V3 = 4,
  SA_2OPT_VRA = 5
};

inline const char* algoName(PlannerAlgo a) {
  switch (a) {
    case GREEDY_BASELINE: return "GREEDY_BASELINE";
    case BOUSTROPHEDON_SWEEP: return "BOUSTROPHEDON_SWEEP";
    case ASTAR_BACKTRACK: return "ASTAR_BACKTRACK";
    case DP_HELD_KARP: return "DP_HELD_KARP";
    case PROPOSED_FLOW_STC_V3: return "PROPOSED_FLOW_STC_V3";
    case SA_2OPT_VRA: return "SA_2OPT_VRA";
  }
  return "UNKNOWN";
}

struct MissionMetrics {
  PlannerAlgo algorithm = GREEDY_BASELINE;
  int totalCropCells = 0;
  int coveredCropCells = 0;
  double coveragePercent = 0.0;
  double totalEnergy = 0.0;
  double sprayEfficiencyPercent = 100.0;
  int totalSteps = 0;
  int totalTurns90 = 0;
  int revisitedSteps = 0;
  double revisitPercent = 0.0;
  int hoverWaitTicks = 0;
  int sortiesCount = 0;
  int makespanTicks = 0;
  double flightTimeSec = 0.0;
  double batteryChargeTimeSec = 0.0;
  double tankRefillTimeSec = 0.0;
  double hoverWaitTimeSec = 0.0;
  double totalMissionTimeSec = 0.0;
  int totalChargeTicks = 0;
  int totalRefillTicks = 0;
  int conflictsResolved = 0;
  double avgHotspotLatency = 0.0;
  double computeTimeMs = 0.0;
  bool isComplete = false;
};

// Bit-exact Mulberry32 matching src/simulation/rng.ts
class Mulberry32 {
 public:
  explicit Mulberry32(uint32_t seed) : state_(seed) {}

  double next() {
    uint32_t t = (state_ += 0x6d2b79f5u);
    t = (t ^ (t >> 15)) * (t | 1u);
    t ^= t + ((t ^ (t >> 7)) * (t | 61u));
    uint32_t res = t ^ (t >> 14);
    return static_cast<double>(res) / 4294967296.0;
  }

  int nextInt(int minVal, int maxVal) {
    return static_cast<int>(std::floor(next() * static_cast<double>(maxVal - minVal + 1))) + minVal;
  }

  bool chance(double prob) {
    return next() < prob;
  }

  template <typename T>
  void shuffle(std::vector<T>& arr) {
    for (int i = static_cast<int>(arr.size()) - 1; i > 0; --i) {
      int j = static_cast<int>(std::floor(next() * static_cast<double>(i + 1)));
      std::swap(arr[i], arr[j]);
    }
  }

 private:
  uint32_t state_;
};

} // namespace uav

#endif
