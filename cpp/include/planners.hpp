#ifndef UAV_V3_PLANNERS_HPP
#define UAV_V3_PLANNERS_HPP

#include "graph_algos.hpp"
#include <chrono>
#include <set>

namespace uav {

struct CropStrip {
  std::vector<Coord> cells;
  Coord start;
  Coord end;
};

// Wind-aware & Alley-aligned Strip Tour (Units II, IV, VI)
inline std::vector<Coord> buildWindAlignedStripTour(const FieldGrid& grid,
                                                    const std::array<int8_t, TOTAL_CELLS>& owner,
                                                    int uavIdx,
                                                    Coord dockCenter,
                                                    const WindConfig& wind) {
  int vertContig = 0, horizContig = 0;
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      int idx = FieldGrid::index(x, y);
      if (owner[idx] != uavIdx || grid.cells[idx] != UNCOV_CROP) continue;
      if (y + 1 < GRID_H && owner[FieldGrid::index(x, y + 1)] == uavIdx && grid.get(x, y + 1) == UNCOV_CROP) {
        vertContig++;
      }
      if (x + 1 < GRID_W && owner[FieldGrid::index(x + 1, y)] == uavIdx && grid.get(x + 1, y) == UNCOV_CROP) {
        horizContig++;
      }
    }
  }

  // Prefer crosswind strips when corridor structure allows (reduces upwind energy asymmetry)
  double vertScore = static_cast<double>(vertContig);
  double horizScore = static_cast<double>(horizContig);
  if (wind.windStrength > 0.0) {
    if (wind.windDirection == EAST || wind.windDirection == WEST) {
      vertScore *= (1.0 + 0.35 * wind.windStrength);
    } else {
      horizScore *= (1.0 + 0.35 * wind.windStrength);
    }
  }

  bool useVertical = vertScore >= horizScore;
  std::vector<CropStrip> strips;

  if (useVertical) {
    for (int x = 0; x < GRID_W; ++x) {
      int y = 0;
      while (y < GRID_H) {
        int idx = FieldGrid::index(x, y);
        if (owner[idx] == uavIdx && grid.cells[idx] == UNCOV_CROP) {
          CropStrip s;
          while (y < GRID_H && owner[FieldGrid::index(x, y)] == uavIdx && grid.get(x, y) == UNCOV_CROP) {
            s.cells.push_back({x, y});
            y++;
          }
          s.start = s.cells.front();
          s.end = s.cells.back();
          strips.push_back(std::move(s));
        } else {
          y++;
        }
      }
    }
  } else {
    for (int y = 0; y < GRID_H; ++y) {
      int x = 0;
      while (x < GRID_W) {
        int idx = FieldGrid::index(x, y);
        if (owner[idx] == uavIdx && grid.cells[idx] == UNCOV_CROP) {
          CropStrip s;
          while (x < GRID_W && owner[FieldGrid::index(x, y)] == uavIdx && grid.get(x, y) == UNCOV_CROP) {
            s.cells.push_back({x, y});
            x++;
          }
          s.start = s.cells.front();
          s.end = s.cells.back();
          strips.push_back(std::move(s));
        } else {
          x++;
        }
      }
    }
  }

  if (strips.empty()) return {};

  // Outward-Inward Chaining with BFS wall-avoidance
  std::vector<uint8_t> used(strips.size(), 0);
  int firstIdx = 0;
  bool firstRev = false;
  int maxDockDist = -1;
  for (size_t i = 0; i < strips.size(); ++i) {
    int d1 = std::abs(strips[i].start.x - dockCenter.x) + std::abs(strips[i].start.y - dockCenter.y);
    int d2 = std::abs(strips[i].end.x - dockCenter.x) + std::abs(strips[i].end.y - dockCenter.y);
    if (d1 > maxDockDist) { maxDockDist = d1; firstIdx = static_cast<int>(i); firstRev = false; }
    if (d2 > maxDockDist) { maxDockDist = d2; firstIdx = static_cast<int>(i); firstRev = true; }
  }

  std::vector<Coord> waypoints;
  used[firstIdx] = 1;
  if (firstRev) std::reverse(strips[firstIdx].cells.begin(), strips[firstIdx].cells.end());
  waypoints.insert(waypoints.end(), strips[firstIdx].cells.begin(), strips[firstIdx].cells.end());
  Coord cur = waypoints.back();

  std::vector<std::vector<std::pair<int, bool>>> endpointMap(TOTAL_CELLS);
  for (size_t i = 0; i < strips.size(); ++i) {
    endpointMap[FieldGrid::index(strips[i].start.x, strips[i].start.y)].push_back({static_cast<int>(i), false});
    endpointMap[FieldGrid::index(strips[i].end.x, strips[i].end.y)].push_back({static_cast<int>(i), true});
  }

  std::array<uint8_t, TOTAL_CELLS> bfsVis;
  std::array<int16_t, TOTAL_CELLS * 2> bfsQ;

  for (size_t step = 1; step < strips.size(); ++step) {
    int bestIdx = -1;
    bool bestRev = false;
    int bestScore = 1000000;
    for (size_t i = 0; i < strips.size(); ++i) {
      if (used[i]) continue;
      int d1 = std::abs(strips[i].start.x - cur.x) + std::abs(strips[i].start.y - cur.y);
      int d2 = std::abs(strips[i].end.x - cur.x) + std::abs(strips[i].end.y - cur.y);
      if (d1 < bestScore) { bestScore = d1; bestIdx = static_cast<int>(i); bestRev = false; }
      if (d2 < bestScore) { bestScore = d2; bestIdx = static_cast<int>(i); bestRev = true; }
    }

    if (bestScore > 2) {
      bfsVis.fill(0);
      int h = 0, t = 0;
      bfsVis[FieldGrid::index(cur.x, cur.y)] = 1;
      bfsQ[t++] = static_cast<int16_t>(cur.x);
      bfsQ[t++] = static_cast<int16_t>(cur.y);
      bool found = false;
      while (h < t && !found) {
        int cx = bfsQ[h++], cy = bfsQ[h++];
        const auto& cands = endpointMap[FieldGrid::index(cx, cy)];
        for (const auto& c : cands) {
          if (!used[c.first]) {
            bestIdx = c.first;
            bestRev = c.second;
            found = true;
            break;
          }
        }
        if (found) break;
        for (int d = 0; d < 4; ++d) {
          int nx = cx + DX[d], ny = cy + DY[d];
          if (grid.isTraversable(nx, ny)) {
            int nIdx = FieldGrid::index(nx, ny);
            if (!bfsVis[nIdx]) {
              bfsVis[nIdx] = 1;
              bfsQ[t++] = static_cast<int16_t>(nx);
              bfsQ[t++] = static_cast<int16_t>(ny);
            }
          }
        }
      }
    }

    if (bestIdx == -1) break;
    used[bestIdx] = 1;
    if (bestRev) std::reverse(strips[bestIdx].cells.begin(), strips[bestIdx].cells.end());
    waypoints.insert(waypoints.end(), strips[bestIdx].cells.begin(), strips[bestIdx].cells.end());
    cur = waypoints.back();
  }
  return waypoints;
}

inline std::vector<Coord> buildSimpleBoustrophedonTour(const FieldGrid& grid,
                                                       const std::array<int8_t, TOTAL_CELLS>& owner,
                                                       int uavIdx,
                                                       Coord dockCenter,
                                                       const WindConfig& wind = {EAST, 0.3}) {
  int vertContig = 0, horizContig = 0, vertRuns = 0, horizRuns = 0;
  int minX = GRID_W, maxX = -1, minY = GRID_H, maxY = -1;
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      int idx = FieldGrid::index(x, y);
      if (owner[idx] != uavIdx || grid.cells[idx] != UNCOV_CROP) continue;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (y > 0 && owner[FieldGrid::index(x, y - 1)] == uavIdx && grid.get(x, y - 1) == UNCOV_CROP) vertContig++;
      else vertRuns++;
      if (x > 0 && owner[FieldGrid::index(x - 1, y)] == uavIdx && grid.get(x - 1, y) == UNCOV_CROP) horizContig++;
      else horizRuns++;
    }
  }
  if (maxX < minX) return {};
  double vScore = vertContig - vertRuns * 1.5;
  double hScore = horizContig - horizRuns * 1.5;
  if (wind.windStrength > 0.0) {
    if (wind.windDirection == EAST || wind.windDirection == WEST) vScore += std::abs(vertContig) * 0.25 * wind.windStrength;
    else hScore += std::abs(horizContig) * 0.25 * wind.windStrength;
  }
  bool useVert = vScore >= hScore;
  std::vector<Coord> pts;
  if (useVert) {
    bool startR = std::abs(dockCenter.x - maxX) < std::abs(dockCenter.x - minX);
    bool startB = std::abs(dockCenter.y - maxY) < std::abs(dockCenter.y - minY);
    for (int step = 0; step <= maxX - minX; ++step) {
      int col = startR ? (maxX - step) : (minX + step);
      bool rev = startB ? (step % 2 == 0) : (step % 2 == 1);
      for (int dy = 0; dy <= maxY - minY; ++dy) {
        int row = rev ? (maxY - dy) : (minY + dy);
        int idx = FieldGrid::index(col, row);
        if (owner[idx] == uavIdx && grid.cells[idx] == UNCOV_CROP) pts.push_back({col, row});
      }
    }
  } else {
    bool startB = std::abs(dockCenter.y - maxY) < std::abs(dockCenter.y - minY);
    bool startR = std::abs(dockCenter.x - maxX) < std::abs(dockCenter.x - minX);
    for (int step = 0; step <= maxY - minY; ++step) {
      int row = startB ? (maxY - step) : (minY + step);
      bool rev = startR ? (step % 2 == 0) : (step % 2 == 1);
      for (int dx = 0; dx <= maxX - minX; ++dx) {
        int col = rev ? (maxX - dx) : (minX + dx);
        int idx = FieldGrid::index(col, row);
        if (owner[idx] == uavIdx && grid.cells[idx] == UNCOV_CROP) pts.push_back({col, row});
      }
    }
  }
  return pts;
}

inline std::vector<Coord> buildSA2OptVRATour(const FieldGrid& grid,
                                             const std::array<int8_t, TOTAL_CELLS>& owner,
                                             int uavIdx,
                                             Coord dockCenter,
                                             const EnergyConfig& cfg,
                                             const WindConfig& wind) {
  auto candBoust = buildSimpleBoustrophedonTour(grid, owner, uavIdx, dockCenter, wind);
  auto candStc = buildWindAlignedStripTour(grid, owner, uavIdx, dockCenter, wind);
  if (candBoust.empty()) return candStc;
  if (candStc.empty()) return candBoust;

  auto evalPts = [&](const std::vector<Coord>& pts) {
    double cost = 0.0;
    Coord prev = dockCenter;
    uint8_t prevH = EAST;
    double tank = cfg.tankCapacity;
    double maxT = std::max(1, cfg.tankCapacity);
    for (const auto& p : pts) {
      int dist = std::abs(p.x - prev.x) + std::abs(p.y - prev.y);
      int dx = (p.x > prev.x) ? 1 : (p.x < prev.x ? -1 : 0);
      int dy = (p.y > prev.y) ? 1 : (p.y < prev.y ? -1 : 0);
      uint8_t nh = (dx == 1) ? EAST : (dx == -1 ? WEST : (dy == 1 ? SOUTH : NORTH));
      int turns = countTurns90(prevH, nh);
      double tr = std::max(0.0, tank / maxT);
      int pIdx = FieldGrid::index(p.x, p.y);
      double step = edgeFlightCost(grid.elevation[FieldGrid::index(prev.x, prev.y)],
                                   grid.elevation[pIdx], prevH, nh, cfg, wind, tr);
      cost += dist * (step - turns * cfg.turnEnergy) + turns * cfg.turnEnergy;
      tank -= std::max(1, static_cast<int>(grid.demand[pIdx]));
      if (tank <= 0) tank = maxT;
      prev = p;
      prevH = nh;
    }
    return cost;
  };
  return evalPts(candBoust) <= evalPts(candStc) ? candBoust : candStc;
}

inline Coord findClosestUncoveredBFS(const FieldGrid& grid,
                                     Coord start,
                                     const std::array<int8_t, TOTAL_CELLS>* owner = nullptr,
                                     int uavIdx = -1) {
  std::array<uint8_t, TOTAL_CELLS> vis;
  vis.fill(0);
  std::array<int16_t, TOTAL_CELLS * 2> q;
  int h = 0, t = 0;
  vis[FieldGrid::index(start.x, start.y)] = 1;
  q[t++] = static_cast<int16_t>(start.x);
  q[t++] = static_cast<int16_t>(start.y);

  while (h < t) {
    int cx = q[h++], cy = q[h++];
    int cIdx = FieldGrid::index(cx, cy);
    if (grid.cells[cIdx] == UNCOV_CROP) {
      if (!owner || (*owner)[cIdx] == uavIdx) return {cx, cy};
    }
    for (int d = 0; d < 4; ++d) {
      int nx = cx + DX[d], ny = cy + DY[d];
      if (grid.isTraversable(nx, ny)) {
        int nIdx = FieldGrid::index(nx, ny);
        if (!vis[nIdx]) {
          vis[nIdx] = 1;
          q[t++] = static_cast<int16_t>(nx);
          q[t++] = static_cast<int16_t>(ny);
        }
      }
    }
  }
  return {-1, -1};
}

struct MissionOptions {
  PlannerAlgo algorithm = PROPOSED_FLOW_STC_V3;
  int fleetSize = 4;
  EnergyConfig energy;
  WindConfig wind = {EAST, 0.25};
  int faultAtTick = -1;
  int faultUavId = 1; // Bravo by default
  int maxTicks = 0;
};

inline MissionMetrics runCoverageMission(const FieldGrid& sourceGrid, const MissionOptions& opts) {
  auto t0 = std::chrono::high_resolution_clock::now();
  FieldGrid grid = sourceGrid;
  const auto& cfg = opts.energy;
  const auto& wind = opts.wind;
  const auto& hubs = grid.hubs;
  int fleetSize = std::max(1, std::min(4, opts.fleetSize));
  int maxTicks = opts.maxTicks > 0 ? opts.maxTicks : (fleetSize == 1 ? 6500 : 3000);

  int totalCrop = 0;
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (grid.cells[i] == UNCOV_CROP) totalCrop++;
  }

  WindTurnOracle oracle(grid, cfg, wind);
  std::array<bool, 4> activeUavs = {{
      0 < fleetSize, 1 < fleetSize, 2 < fleetSize, 3 < fleetSize}};

  std::array<int8_t, TOTAL_CELLS> owner;
  if (opts.algorithm == PROPOSED_FLOW_STC_V3 ||
      opts.algorithm == SA_2OPT_VRA ||
      opts.algorithm == BOUSTROPHEDON_SWEEP) {
    owner = assignFlowBalancedSectors(grid, activeUavs);
  } else {
    owner = assignVoronoiSectors(grid, activeUavs);
  }

  enum Status : uint8_t { COVERING = 0, RETURNING = 1, RECHARGING = 2, COMPLETED = 3, FAULTED = 4 };
  struct UAV {
    int id;
    int x, y;
    uint8_t heading;
    double battery;
    double tank;
    Status status;
    int rechargeLeft = 0;
    int targetDock = 0;
    int steps = 0;
    int turns = 0;
    double energy = 0.0;
    int sorties = 1;
    int hoverTicks = 0;
    std::vector<Coord> plannedPath;
    std::vector<Coord> waypoints;
    size_t cursor = 0;
    std::vector<int> dfsStack;
  };

  const uint8_t initHeadings[4] = {EAST, SOUTH, NORTH, WEST};
  std::vector<UAV> uavs(fleetSize);
  for (int i = 0; i < fleetSize; ++i) {
    uavs[i].id = i;
    uavs[i].x = hubs[i].center.x;
    uavs[i].y = hubs[i].center.y;
    uavs[i].heading = initHeadings[i];
    uavs[i].battery = cfg.batteryCapacity;
    uavs[i].tank = cfg.tankCapacity;
    uavs[i].status = totalCrop == 0 ? COMPLETED : COVERING;
    uavs[i].targetDock = i;
    uavs[i].dfsStack.push_back(FieldGrid::index(uavs[i].x, uavs[i].y));

    if (opts.algorithm == PROPOSED_FLOW_STC_V3) {
      uavs[i].waypoints = buildWindAlignedStripTour(grid, owner, i, hubs[i].center, wind);
    } else if (opts.algorithm == BOUSTROPHEDON_SWEEP) {
      uavs[i].waypoints = buildSimpleBoustrophedonTour(grid, owner, i, hubs[i].center, wind);
    } else if (opts.algorithm == DP_HELD_KARP) {
      uavs[i].waypoints = buildHeldKarpClusterTour(grid, owner, i, hubs[i].center, cfg, wind);
    } else if (opts.algorithm == SA_2OPT_VRA) {
      uavs[i].waypoints = buildSA2OptVRATour(grid, owner, i, hubs[i].center, cfg, wind);
    }
  }

  std::array<uint8_t, TOTAL_CELLS> dfsVis;
  dfsVis.fill(0);
  for (const auto& u : uavs) dfsVis[FieldGrid::index(u.x, u.y)] = 1;

  int covered = 0, revisits = 0, conflicts = 0, tick = 0;
  double hotspotLatencySum = 0.0;
  int hotspotCount = 0;
  double safetyMargin = cfg.moveEnergy * 2.5 + cfg.turnEnergy * 2.0;

  auto headingBetween = [](int fx, int fy, int tx, int ty, uint8_t fb) -> uint8_t {
    int dx = tx - fx, dy = ty - fy;
    if (dx == 0 && dy == -1) return NORTH;
    if (dx == 1 && dy == 0) return EAST;
    if (dx == 0 && dy == 1) return SOUTH;
    if (dx == -1 && dy == 0) return WEST;
    return fb;
  };

  double sprayDispensed = 0.0, driftLoss = 0.0;
  auto stepUav = [&](UAV& u, Coord nxt) {
    uint8_t nh = headingBetween(u.x, u.y, nxt.x, nxt.y, u.heading);
    int t90 = countTurns90(u.heading, nh);
    int prevIdx = FieldGrid::index(u.x, u.y);
    int idx = FieldGrid::index(nxt.x, nxt.y);
    bool sprayed = (grid.cells[idx] == UNCOV_CROP);
    bool rev = (grid.cells[idx] == TREATED_CROP);
    int demTenths = sprayed ? std::max(5, static_cast<int>(std::round(grid.getDosage(idx) * 10.0))) : 0;
    double dem = static_cast<double>(demTenths) / 10.0;
    double tankRatio = u.tank / std::max(1, cfg.tankCapacity);
    double cost = edgeFlightCost(grid.elevation[prevIdx], grid.elevation[idx], u.heading, nh, cfg, wind, tankRatio) +
                  (sprayed ? cfg.sprayEnergy * dem : 0.0);

    u.x = nxt.x;
    u.y = nxt.y;
    u.heading = nh;
    u.steps++;
    u.turns += t90;
    u.energy += cost;
    u.battery = std::max(0.0, u.battery - cost);
    dfsVis[idx] = 1;

    if (sprayed) {
      grid.cells[idx] = TREATED_CROP;
      covered++;
      sprayDispensed += dem;
      bool isCross = wind.windStrength > 0.0 && ((nh & 1) != (wind.windDirection & 1));
      driftLoss += dem * wind.windStrength * (isCross ? 0.08 : 0.24);
      u.tank = std::max(0.0, u.tank - dem);
      if (grid.priority[idx] > 1) {
        hotspotLatencySum += static_cast<double>(tick);
        hotspotCount++;
      }
    } else if (rev) {
      revisits++;
    }
  };

  auto computeReturn = [&](UAV& u, const std::array<int, 4>& dockLoad) -> std::vector<Coord> {
    if (opts.algorithm == GREEDY_BASELINE) {
      auto p = findShortestPathBFS(grid, {u.x, u.y}, hubs[u.id].center);
      u.targetDock = u.id;
      return p.path;
    }
    PathResult best;
    double bestScore = 1e12;
    for (int d = 0; d < 4; ++d) {
      auto p = findWindTurnPathAStar(grid, {u.x, u.y}, u.heading, hubs[d].center, cfg, wind);
      if (p.path.empty()) continue;
      // Proposed v3 factors dock pad contention (both recharging & returning UAVs) into dock selection (Unit V)
      double queuePenalty = (opts.algorithm == PROPOSED_FLOW_STC_V3)
                                ? static_cast<double>(dockLoad[d]) * cfg.rechargeTicks * cfg.hoverEnergy * 2.5
                                : 0.0;
      if (p.energyCost + queuePenalty < bestScore) {
        bestScore = p.energyCost + queuePenalty;
        best = std::move(p);
        best.dockId = d;
      }
    }
    if (best.dockId >= 0) u.targetDock = best.dockId;
    return best.path;
  };

  auto tryEnterDockRecharge = [&](UAV& u, std::array<int, 4>& dockPadOccupied) {
    int dockedAt = grid.getDockIndexAt(u.x, u.y);
    if (dockedAt >= 0) u.targetDock = dockedAt;
    if (dockPadOccupied[u.targetDock] >= cfg.dockPadCapacity) {
      u.hoverTicks++;
      u.energy += cfg.hoverEnergy;
      u.battery = std::max(0.0, u.battery - cfg.hoverEnergy);
    } else {
      dockPadOccupied[u.targetDock]++;
      u.status = RECHARGING;
      u.rechargeLeft = cfg.rechargeTicks;
    }
  };

  while (covered < totalCrop && tick < maxTicks) {
    tick++;

    // Dynamic mid-mission UAV fault injection & zero-restart flow re-partitioning
    if (opts.faultAtTick > 0 && tick == opts.faultAtTick && fleetSize > 1 &&
        opts.faultUavId >= 0 && opts.faultUavId < fleetSize && activeUavs[opts.faultUavId]) {
      activeUavs[opts.faultUavId] = false;
      uavs[opts.faultUavId].status = FAULTED;
      uavs[opts.faultUavId].plannedPath.clear();
      if (opts.algorithm == PROPOSED_FLOW_STC_V3 ||
          opts.algorithm == BOUSTROPHEDON_SWEEP ||
          opts.algorithm == SA_2OPT_VRA) {
        owner = assignFlowBalancedSectors(grid, activeUavs);
      } else {
        owner = assignVoronoiSectors(grid, activeUavs);
      }
      for (int i = 0; i < fleetSize; ++i) {
        if (!activeUavs[i]) continue;
        if (opts.algorithm == PROPOSED_FLOW_STC_V3) {
          uavs[i].waypoints = buildWindAlignedStripTour(grid, owner, i, {uavs[i].x, uavs[i].y}, wind);
        } else if (opts.algorithm == BOUSTROPHEDON_SWEEP) {
          uavs[i].waypoints = buildSimpleBoustrophedonTour(grid, owner, i, {uavs[i].x, uavs[i].y}, wind);
        } else if (opts.algorithm == DP_HELD_KARP) {
          uavs[i].waypoints = buildHeldKarpClusterTour(grid, owner, i, {uavs[i].x, uavs[i].y}, cfg, wind);
        } else if (opts.algorithm == SA_2OPT_VRA) {
          uavs[i].waypoints = buildSA2OptVRATour(grid, owner, i, {uavs[i].x, uavs[i].y}, cfg, wind);
        }
        uavs[i].cursor = 0;
        uavs[i].plannedPath.clear();
        if (uavs[i].status == COMPLETED) uavs[i].status = COVERING;
      }
    }

    std::array<int, 4> dockPadOccupied = {{0, 0, 0, 0}};
    std::array<int, 4> dockLoad = {{0, 0, 0, 0}};
    for (const auto& u : uavs) {
      if (u.status == RECHARGING) {
        dockPadOccupied[u.targetDock]++;
        dockLoad[u.targetDock]++;
      } else if (u.status == RETURNING) {
        dockLoad[u.targetDock]++;
      }
    }

    std::set<int> reservedNext;
    for (const auto& u : uavs) {
      if (u.status == COMPLETED && !grid.isDockZone(u.x, u.y)) {
        reservedNext.insert(FieldGrid::index(u.x, u.y));
      }
    }

    for (auto& u : uavs) {
      if (u.status == COMPLETED || u.status == FAULTED) continue;

      if (u.status == RECHARGING) {
        u.rechargeLeft--;
        if (u.rechargeLeft <= 0) {
          u.battery = cfg.batteryCapacity;
          u.tank = cfg.tankCapacity;
          u.sorties++;
          u.status = COVERING;
          u.plannedPath.clear();
        }
        continue;
      }

      if (u.status == RETURNING) {
        if (u.plannedPath.empty()) {
          if (grid.get(u.x, u.y) == DOCKING_HUB) {
            tryEnterDockRecharge(u, dockPadOccupied);
            continue;
          }
          auto rp = computeReturn(u, dockLoad);
          if (rp.size() > 1) {
            u.plannedPath.assign(rp.begin() + 1, rp.end());
          } else {
            u.status = COMPLETED;
            if (!grid.isDockZone(u.x, u.y)) reservedNext.insert(FieldGrid::index(u.x, u.y));
            continue;
          }
        }

        Coord nxt = u.plannedPath.front();
        int nIdx = FieldGrid::index(nxt.x, nxt.y);
        if (!grid.isDockZone(nxt.x, nxt.y) && reservedNext.count(nIdx)) {
          conflicts++;
          if (!grid.isDockZone(u.x, u.y)) reservedNext.insert(FieldGrid::index(u.x, u.y));
          continue;
        }
        u.plannedPath.erase(u.plannedPath.begin());
        if (!grid.isDockZone(nxt.x, nxt.y)) reservedNext.insert(nIdx);
        stepUav(u, nxt);

        if (u.plannedPath.empty() || grid.get(u.x, u.y) == DOCKING_HUB) {
          u.plannedPath.clear();
          tryEnterDockRecharge(u, dockPadOccupied);
        }
        continue;
      }

      // COVERING state: check energy & chemical tank safety guard
      double trNow = u.tank / std::max(1, cfg.tankCapacity);
      double minRet = oracle.getMinReturnEnergy(u.x, u.y, u.heading, trNow);
      if (u.tank <= 0.05 || u.battery <= minRet + safetyMargin) {
        if (grid.get(u.x, u.y) == DOCKING_HUB) {
          tryEnterDockRecharge(u, dockPadOccupied);
          continue;
        }
        auto rp = computeReturn(u, dockLoad);
        if (rp.size() > 1) {
          u.status = RETURNING;
          dockLoad[u.targetDock]++;
          u.plannedPath.assign(rp.begin() + 1, rp.end());
          Coord f = u.plannedPath.front();
          int fIdx = FieldGrid::index(f.x, f.y);
          if (!grid.isDockZone(f.x, f.y) && reservedNext.count(fIdx)) {
            conflicts++;
            if (!grid.isDockZone(u.x, u.y)) reservedNext.insert(FieldGrid::index(u.x, u.y));
            continue;
          }
          u.plannedPath.erase(u.plannedPath.begin());
          if (!grid.isDockZone(f.x, f.y)) reservedNext.insert(fIdx);
          stepUav(u, f);
          if (grid.get(u.x, u.y) == DOCKING_HUB) {
            u.plannedPath.clear();
            tryEnterDockRecharge(u, dockPadOccupied);
          }
          continue;
        }
      }

      size_t prevCursor = u.cursor;
      size_t prevDfsLen = u.dfsStack.size();
      std::vector<Coord> prevPlannedPath = u.plannedPath;

      // Select next coverage step
      Coord nextStep = {-1, -1};
      while (!u.plannedPath.empty()) {
        Coord cand = u.plannedPath.front();
        u.plannedPath.erase(u.plannedPath.begin());
        if (grid.isTraversable(cand.x, cand.y)) {
          nextStep = cand;
          break;
        }
      }

      if (nextStep.x == -1) {
        if (opts.algorithm == PROPOSED_FLOW_STC_V3 ||
            opts.algorithm == BOUSTROPHEDON_SWEEP ||
            opts.algorithm == DP_HELD_KARP ||
            opts.algorithm == SA_2OPT_VRA) {
          while (u.cursor < u.waypoints.size()) {
            Coord tgt = u.waypoints[u.cursor];
            if (grid.get(tgt.x, tgt.y) == UNCOV_CROP) {
              int dist = std::abs(tgt.x - u.x) + std::abs(tgt.y - u.y);
              if (dist == 1) {
                u.cursor++;
                nextStep = tgt;
                break;
              }
              auto transit = findWindTurnPathAStar(grid, {u.x, u.y}, u.heading, tgt, cfg, wind);
              if (transit.path.size() > 1) {
                u.cursor++;
                u.plannedPath.assign(transit.path.begin() + 2, transit.path.end());
                nextStep = transit.path[1];
                break;
              }
            }
            u.cursor++;
          }
          if (nextStep.x == -1) {
            Coord stolen = findClosestUncoveredBFS(grid, {u.x, u.y});
            if (stolen.x != -1) {
              auto transit = findWindTurnPathAStar(grid, {u.x, u.y}, u.heading, stolen, cfg, wind);
              if (transit.path.size() > 1) {
                u.plannedPath.assign(transit.path.begin() + 2, transit.path.end());
                nextStep = transit.path[1];
              }
            }
          }
        } else if (opts.algorithm == ASTAR_BACKTRACK) {
          struct Cand { Coord pt; double sc; };
          std::vector<Cand> cands;
          int curE = grid.elevation[FieldGrid::index(u.x, u.y)];
          for (uint8_t nh = 0; nh < 4; ++nh) {
            int nx = u.x + DX[nh], ny = u.y + DY[nh];
            if (!grid.isTraversable(nx, ny)) continue;
            int idx = FieldGrid::index(nx, ny);
            if (grid.cells[idx] == UNCOV_CROP && owner[idx] == u.id) {
              int deg = 0;
              for (int d = 0; d < 4; ++d) {
                int ax = nx + DX[d], ay = ny + DY[d];
                if (grid.isTraversable(ax, ay)) {
                  int aIdx = FieldGrid::index(ax, ay);
                  if (grid.cells[aIdx] == UNCOV_CROP && owner[aIdx] == u.id) deg++;
                }
              }
              int turns = countTurns90(u.heading, nh);
              int dz = std::max(0, static_cast<int>(grid.elevation[idx]) - curE);
              double sc = turns * 2.4 + deg * 0.7 + windMoveMultiplier(nh, wind) * 0.35 + dz * 0.3;
              cands.push_back({{nx, ny}, sc});
            }
          }
          if (!cands.empty()) {
            std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.sc < b.sc; });
            nextStep = cands[0].pt;
            u.dfsStack.push_back(FieldGrid::index(nextStep.x, nextStep.y));
          }
          if (nextStep.x == -1) {
            Coord tgt = findClosestUncoveredBFS(grid, {u.x, u.y}, &owner, u.id);
            if (tgt.x == -1) tgt = findClosestUncoveredBFS(grid, {u.x, u.y});
            if (tgt.x != -1) {
              auto tr = findWindTurnPathAStar(grid, {u.x, u.y}, u.heading, tgt, cfg, wind);
              if (tr.path.size() > 1) {
                u.dfsStack.push_back(FieldGrid::index(tgt.x, tgt.y));
                u.plannedPath.assign(tr.path.begin() + 2, tr.path.end());
                nextStep = tr.path[1];
              }
            }
          }
        } else { // GREEDY_BASELINE
          for (int d = 0; d < 4; ++d) {
            int nx = u.x + DX[d], ny = u.y + DY[d];
            if (grid.isTraversable(nx, ny)) {
              int idx = FieldGrid::index(nx, ny);
              if (grid.cells[idx] == UNCOV_CROP && !dfsVis[idx]) {
                nextStep = {nx, ny};
                break;
              }
            }
          }
          if (nextStep.x == -1) {
            Coord tgt = findClosestUncoveredBFS(grid, {u.x, u.y});
            if (tgt.x != -1) {
              auto bp = findShortestPathBFS(grid, {u.x, u.y}, tgt);
              if (bp.path.size() > 1) {
                u.plannedPath.assign(bp.path.begin() + 2, bp.path.end());
                nextStep = bp.path[1];
              }
            }
          }
        }
      }

      if (nextStep.x == -1) {
        u.status = COMPLETED;
        if (!grid.isDockZone(u.x, u.y)) reservedNext.insert(FieldGrid::index(u.x, u.y));
        continue;
      }

      int curIdx = FieldGrid::index(u.x, u.y);
      int nIdx = FieldGrid::index(nextStep.x, nextStep.y);
      uint8_t nh = headingBetween(u.x, u.y, nextStep.x, nextStep.y, u.heading);
      bool isUncov = (grid.cells[nIdx] == UNCOV_CROP);
      double dem = isUncov
                       ? static_cast<double>(std::max(5, static_cast<int>(std::round(grid.getDosage(nIdx) * 10.0)))) / 10.0
                       : 0.0;
      double stepCost = edgeFlightCost(grid.elevation[curIdx], grid.elevation[nIdx], u.heading, nh, cfg, wind, trNow) +
                        (isUncov ? cfg.sprayEnergy * dem : 0.0);
      double postTankRatio = std::max(0.0, (u.tank - dem) / std::max(1, cfg.tankCapacity));
      double postRet = oracle.getMinReturnEnergy(nextStep.x, nextStep.y, nh, postTankRatio);

      if (grid.get(u.x, u.y) != DOCKING_HUB && u.battery - stepCost < postRet + cfg.turnEnergy) {
        if (u.cursor > prevCursor) {
          u.cursor = prevCursor;
        } else if (!prevPlannedPath.empty() && u.cursor > 0 && u.cursor <= u.waypoints.size()) {
          const Coord& lastQ = u.waypoints[u.cursor - 1];
          const Coord& prevTail = prevPlannedPath.back();
          if (lastQ.x == prevTail.x && lastQ.y == prevTail.y) {
            u.cursor--;
          }
        }
        u.dfsStack.resize(prevDfsLen);

        auto rp = computeReturn(u, dockLoad);
        if (rp.size() > 1) {
          u.status = RETURNING;
          dockLoad[u.targetDock]++;
          u.plannedPath.assign(rp.begin() + 1, rp.end());
          if (!grid.isDockZone(u.x, u.y)) reservedNext.insert(curIdx);
          continue;
        }
      }

      if (!grid.isDockZone(nextStep.x, nextStep.y) && reservedNext.count(nIdx)) {
        conflicts++;
        u.plannedPath.insert(u.plannedPath.begin(), nextStep);
        if (!grid.isDockZone(u.x, u.y)) reservedNext.insert(curIdx);
        continue;
      }
      if (!grid.isDockZone(nextStep.x, nextStep.y)) reservedNext.insert(nIdx);
      stepUav(u, nextStep);
    }

    bool allStopped = true;
    for (const auto& u : uavs) {
      if (u.status != COMPLETED && u.status != FAULTED) {
        allStopped = false;
        break;
      }
    }
    if (allStopped) break;
  }

  auto t1 = std::chrono::high_resolution_clock::now();
  double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  MissionMetrics m;
  m.algorithm = opts.algorithm;
  m.totalCropCells = totalCrop;
  m.coveredCropCells = covered;
  m.coveragePercent = totalCrop > 0 ? (100.0 * covered / totalCrop) : 100.0;
  m.revisitedSteps = revisits;
  m.makespanTicks = tick;
  m.conflictsResolved = conflicts;
  m.avgHotspotLatency = hotspotCount > 0 ? (hotspotLatencySum / hotspotCount) : 0.0;
  m.computeTimeMs = ms;
  m.isComplete = (covered >= totalCrop);
  m.sprayEfficiencyPercent = sprayDispensed > 0.0
                                 ? std::max(0.0, 100.0 * (sprayDispensed - driftLoss) / sprayDispensed)
                                 : 100.0;
  for (const auto& u : uavs) {
    m.totalEnergy += u.energy;
    m.totalSteps += u.steps;
    m.totalTurns90 += u.turns;
    m.sortiesCount += u.sorties;
    m.hoverWaitTicks += u.hoverTicks;
  }
  m.revisitPercent = m.totalSteps > 0 ? (100.0 * revisits / m.totalSteps) : 0.0;
  return m;
}

} // namespace uav

#endif
