#ifndef UAV_V3_GRAPH_ALGOS_HPP
#define UAV_V3_GRAPH_ALGOS_HPP

#include "grid.hpp"
#include <limits>
#include <queue>

namespace uav {

struct PathResult {
  std::vector<Coord> path;
  double energyCost = 0.0;
  int steps = 0;
  int turns90 = 0;
  int dockId = -1;
};

class StateMinHeap {
 public:
  void clear() { heap_.clear(); }
  bool empty() const { return heap_.empty(); }

  void push(int state, double prio) {
    heap_.push_back({state, prio});
    size_t idx = heap_.size() - 1;
    while (idx > 0) {
      size_t p = (idx - 1) >> 1;
      if (heap_[p].prio <= heap_[idx].prio) break;
      std::swap(heap_[p], heap_[idx]);
      idx = p;
    }
  }

  std::pair<int, double> pop() {
    auto top = heap_[0];
    heap_[0] = heap_.back();
    heap_.pop_back();
    size_t n = heap_.size();
    size_t idx = 0;
    while (true) {
      size_t l = (idx << 1) + 1;
      size_t r = l + 1;
      size_t s = idx;
      if (l < n && heap_[l].prio < heap_[s].prio) s = l;
      if (r < n && heap_[r].prio < heap_[s].prio) s = r;
      if (s == idx) break;
      std::swap(heap_[idx], heap_[s]);
      idx = s;
    }
    return {top.state, top.prio};
  }

 private:
  struct Node {
    int state;
    double prio;
  };
  std::vector<Node> heap_;
};

inline double edgeFlightCost(int fromElev,
                             int toElev,
                             uint8_t fromH,
                             uint8_t toH,
                             const EnergyConfig& cfg,
                             const WindConfig& wind,
                             double tankRatio) {
  int turns = countTurns90(fromH, toH);
  double moveMult = windMoveMultiplier(toH, wind);
  int dz = toElev - fromElev;
  double slope = dz > 0 ? cfg.slopeClimbEnergy * dz : (dz < 0 ? -0.15 * cfg.slopeClimbEnergy * (-dz) : 0.0);
  double baseFlight = std::max(0.35 * cfg.moveEnergy, cfg.moveEnergy * moveMult + slope);
  double payload = baseFlight * cfg.payloadWeightFactor * tankRatio;
  return baseFlight + payload + turns * cfg.turnEnergy;
}

// Multi-source Reverse Dijkstra Oracle over (cell, heading) with wind anisotropy, slope & turn penalties
class WindTurnOracle {
 public:
  WindTurnOracle(const FieldGrid& grid, const EnergyConfig& cfg, const WindConfig& wind)
      : payloadWeightFactor_(cfg.payloadWeightFactor) {
    minEnergy_.fill(std::numeric_limits<double>::infinity());
    nearestDock_.fill(-1);

    StateMinHeap heap;
    const auto& hubs = grid.hubs;
    int dockCount = std::max(1, std::min(4, grid.activeDockCount));
    for (int d = 0; d < dockCount; ++d) {
      Coord c = hubs[d].center;
      if (!grid.isTraversable(c.x, c.y)) continue;
      int cIdx = FieldGrid::index(c.x, c.y);
      for (int h = 0; h < 4; ++h) {
        int s = cIdx * 4 + h;
        minEnergy_[s] = 0.0;
        nearestDock_[s] = d;
        heap.push(s, 0.0);
      }
    }

    while (!heap.empty()) {
      auto top = heap.pop();
      int state = top.first;
      double cost = top.second;
      if (cost > minEnergy_[state]) continue;

      int cIdx = state >> 2;
      uint8_t nh = static_cast<uint8_t>(state & 3);
      int cx = cIdx % GRID_W;
      int cy = cIdx / GRID_W;

      int px = cx - DX[nh];
      int py = cy - DY[nh];
      if (!grid.isTraversable(px, py)) continue;
      int pIdx = FieldGrid::index(px, py);

      int fromElev = grid.elevation[pIdx];
      int toElev = grid.elevation[cIdx];
      for (int ph = 0; ph < 4; ++ph) {
        double stepCost = edgeFlightCost(fromElev, toElev, static_cast<uint8_t>(ph), nh, cfg, wind, 0.0);
        double nextCost = cost + stepCost;
        int pState = pIdx * 4 + ph;
        if (nextCost < minEnergy_[pState]) {
          minEnergy_[pState] = nextCost;
          nearestDock_[pState] = nearestDock_[state];
          heap.push(pState, nextCost);
        }
      }
    }
  }

  inline double getMinReturnEnergy(int x, int y, uint8_t h, double tankRatio = 0.0) const {
    double bare = minEnergy_[FieldGrid::index(x, y) * 4 + h];
    if (std::isinf(bare)) return bare;
    return bare * (1.0 + payloadWeightFactor_ * std::max(0.0, std::min(1.0, tankRatio)));
  }

  inline int getNearestDock(int x, int y, uint8_t h) const {
    return nearestDock_[FieldGrid::index(x, y) * 4 + h];
  }

 private:
  double payloadWeightFactor_;
  std::array<double, TOTAL_CELLS * 4> minEnergy_;
  std::array<int8_t, TOTAL_CELLS * 4> nearestDock_;
};

inline PathResult findShortestPathBFS(const FieldGrid& grid, Coord start, Coord goal) {
  PathResult res;
  if (!grid.isTraversable(start.x, start.y) || !grid.isTraversable(goal.x, goal.y)) return res;
  if (start.x == goal.x && start.y == goal.y) {
    res.path.push_back(start);
    return res;
  }

  std::array<int32_t, TOTAL_CELLS> parent;
  parent.fill(-1);
  std::array<uint8_t, TOTAL_CELLS> visited;
  visited.fill(0);
  std::array<int16_t, TOTAL_CELLS * 2> queue;
  int head = 0, tail = 0;

  int startIdx = FieldGrid::index(start.x, start.y);
  int goalIdx = FieldGrid::index(goal.x, goal.y);
  visited[startIdx] = 1;
  queue[tail++] = static_cast<int16_t>(start.x);
  queue[tail++] = static_cast<int16_t>(start.y);

  bool found = false;
  while (head < tail) {
    int cx = queue[head++], cy = queue[head++];
    int cIdx = FieldGrid::index(cx, cy);
    if (cIdx == goalIdx) {
      found = true;
      break;
    }
    for (int d = 0; d < 4; ++d) {
      int nx = cx + DX[d], ny = cy + DY[d];
      if (grid.isTraversable(nx, ny)) {
        int nIdx = FieldGrid::index(nx, ny);
        if (!visited[nIdx]) {
          visited[nIdx] = 1;
          parent[nIdx] = cIdx;
          queue[tail++] = static_cast<int16_t>(nx);
          queue[tail++] = static_cast<int16_t>(ny);
        }
      }
    }
  }

  if (!found) return res;
  int curr = goalIdx;
  while (curr != -1) {
    res.path.push_back({curr % GRID_W, curr / GRID_W});
    if (curr == startIdx) break;
    curr = parent[curr];
  }
  std::reverse(res.path.begin(), res.path.end());
  res.steps = static_cast<int>(res.path.size()) - 1;
  return res;
}

inline PathResult findWindTurnPathAStar(const FieldGrid& grid,
                                        Coord start,
                                        uint8_t startHeading,
                                        Coord goal,
                                        const EnergyConfig& cfg,
                                        const WindConfig& wind) {
  PathResult res;
  if (!grid.isTraversable(start.x, start.y) || !grid.isTraversable(goal.x, goal.y)) return res;
  if (start.x == goal.x && start.y == goal.y) {
    res.path.push_back(start);
    return res;
  }

  constexpr int NUM_STATES = TOTAL_CELLS * 4;
  std::array<double, NUM_STATES> gScore;
  gScore.fill(std::numeric_limits<double>::infinity());
  std::array<int32_t, NUM_STATES> parent;
  parent.fill(-1);

  int startIdx = FieldGrid::index(start.x, start.y);
  int goalIdx = FieldGrid::index(goal.x, goal.y);
  int startState = startIdx * 4 + startHeading;

  // Admissible wind & slope lower-bound heuristic
  double minStepFloor = 0.35 * cfg.moveEnergy;
  double minWindMult = std::max(minStepFloor, cfg.moveEnergy * std::max(0.5, 1.0 - 0.65 * wind.windStrength));
  auto heuristic = [&](int x, int y) {
    int dx = std::abs(x - goal.x);
    int dy = std::abs(y - goal.y);
    double manhattan = static_cast<double>(dx + dy) * std::min(minStepFloor, minWindMult * 0.7);
    double turnLB = (dx > 0 && dy > 0) ? cfg.turnEnergy : 0.0;
    return manhattan + turnLB;
  };

  StateMinHeap heap;
  gScore[startState] = 0.0;
  heap.push(startState, heuristic(start.x, start.y));
  int goalState = -1;

  while (!heap.empty()) {
    auto popped = heap.pop();
    int state = popped.first;
    int cIdx = state >> 2;
    if (cIdx == goalIdx) {
      goalState = state;
      break;
    }

    double currG = gScore[state];
    uint8_t ch = static_cast<uint8_t>(state & 3);
    int cx = cIdx % GRID_W;
    int cy = cIdx / GRID_W;
    if (popped.second - heuristic(cx, cy) > currG + 1e-9) continue;
    int fromElev = grid.elevation[cIdx];

    for (uint8_t nh = 0; nh < 4; ++nh) {
      int nx = cx + DX[nh];
      int ny = cy + DY[nh];
      if (!grid.isTraversable(nx, ny)) continue;

      int nIdx = FieldGrid::index(nx, ny);
      double stepCost = edgeFlightCost(fromElev, grid.elevation[nIdx], ch, nh, cfg, wind, 0.5);
      double tentG = currG + stepCost;
      int nState = nIdx * 4 + nh;

      if (tentG < gScore[nState]) {
        gScore[nState] = tentG;
        parent[nState] = state;
        heap.push(nState, tentG + heuristic(nx, ny));
      }
    }
  }

  if (goalState == -1) return res;

  std::vector<uint8_t> headings;
  int curr = goalState;
  while (curr != -1) {
    int cIdx = curr >> 2;
    res.path.push_back({cIdx % GRID_W, cIdx / GRID_W});
    headings.push_back(static_cast<uint8_t>(curr & 3));
    if (curr == startState) break;
    curr = parent[curr];
  }
  std::reverse(res.path.begin(), res.path.end());
  std::reverse(headings.begin(), headings.end());

  res.energyCost = gScore[goalState];
  res.steps = static_cast<int>(res.path.size()) - 1;
  for (size_t i = 1; i < headings.size(); ++i) {
    res.turns90 += countTurns90(headings[i - 1], headings[i]);
  }
  return res;
}

// Unit V: Edmonds-Karp Max-Flow & Min-Cut Bottleneck Extraction
struct MinCutResult {
  int maxFlowValue = 0;
  std::vector<int> bottleneckCellIndices;
};

inline MinCutResult computeDockMinCutEdmondsKarp(const FieldGrid& grid) {
  // Node split graph for vertex-disjoint bottleneck capacity:
  // For each traversable cell i: inNode = 2*i, outNode = 2*i + 1 (cap 1 for non-dock crop, INF for docks/center)
  // Plus SuperSource = 2*TOTAL_CELLS, SuperSink = 2*TOTAL_CELLS + 1
  constexpr int SRC = TOTAL_CELLS * 2;
  constexpr int SNK = TOTAL_CELLS * 2 + 1;
  constexpr int NUM_NODES = TOTAL_CELLS * 2 + 2;
  constexpr int INF = 1000000;

  struct Edge {
    int to;
    int rev;
    int cap;
  };
  std::vector<std::vector<Edge>> adj(NUM_NODES);
  auto addEdge = [&](int u, int v, int cap) {
    Edge a{v, static_cast<int>(adj[v].size()), cap};
    Edge b{u, static_cast<int>(adj[u].size()), 0};
    adj[u].push_back(a);
    adj[v].push_back(b);
  };

  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      if (!grid.isTraversable(x, y)) continue;
      int idx = FieldGrid::index(x, y);
      bool isCenter = (x >= 18 && x <= 21 && y >= 18 && y <= 21);
      bool isDock = grid.isDockZone(x, y);
      int vCap = (isDock || isCenter) ? INF : 1;
      addEdge(2 * idx, 2 * idx + 1, vCap);

      for (int d = 0; d < 4; ++d) {
        int nx = x + DX[d], ny = y + DY[d];
        if (grid.isTraversable(nx, ny)) {
          int nIdx = FieldGrid::index(nx, ny);
          addEdge(2 * idx + 1, 2 * nIdx, INF);
        }
      }
      if (isCenter) {
        addEdge(2 * idx + 1, SNK, INF);
      }
    }
  }

  int dockCount = std::max(1, std::min(4, grid.activeDockCount));
  for (int d = 0; d < dockCount; ++d) {
    const auto& h = grid.hubs[d];
    int dIdx = FieldGrid::index(h.center.x, h.center.y);
    if (grid.isTraversable(h.center.x, h.center.y)) {
      addEdge(SRC, 2 * dIdx, INF);
    }
  }

  int flow = 0;
  std::vector<int> parentNode(NUM_NODES);
  std::vector<int> parentEdge(NUM_NODES);

  while (true) {
    std::fill(parentNode.begin(), parentNode.end(), -1);
    std::queue<int> q;
    q.push(SRC);
    parentNode[SRC] = SRC;

    while (!q.empty() && parentNode[SNK] == -1) {
      int u = q.front();
      q.pop();
      for (int ei = 0; ei < static_cast<int>(adj[u].size()); ++ei) {
        const Edge& e = adj[u][ei];
        if (parentNode[e.to] == -1 && e.cap > 0) {
          parentNode[e.to] = u;
          parentEdge[e.to] = ei;
          q.push(e.to);
          if (e.to == SNK) break;
        }
      }
    }

    if (parentNode[SNK] == -1) break;
    int push = INF;
    for (int v = SNK; v != SRC; v = parentNode[v]) {
      int u = parentNode[v];
      push = std::min(push, adj[u][parentEdge[v]].cap);
    }
    for (int v = SNK; v != SRC; v = parentNode[v]) {
      int u = parentNode[v];
      int ei = parentEdge[v];
      adj[u][ei].cap -= push;
      int rev = adj[u][ei].rev;
      adj[v][rev].cap += push;
    }
    flow += push;
  }

  // Residual BFS from SRC to extract saturated vertex-split Min-Cut bottlenecks
  std::vector<uint8_t> reachable(NUM_NODES, 0);
  std::queue<int> rq;
  rq.push(SRC);
  reachable[SRC] = 1;
  while (!rq.empty()) {
    int u = rq.front();
    rq.pop();
    for (const Edge& e : adj[u]) {
      if (!reachable[e.to] && e.cap > 0) {
        reachable[e.to] = 1;
        rq.push(e.to);
      }
    }
  }

  MinCutResult res;
  res.maxFlowValue = flow;
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (reachable[2 * i] && !reachable[2 * i + 1]) {
      res.bottleneckCellIndices.push_back(i);
    }
  }
  return res;
}

inline std::array<int8_t, TOTAL_CELLS> assignVoronoiSectors(
    const FieldGrid& grid, const std::array<bool, 4>& activeUavs = {{true, true, true, true}}) {
  std::array<int8_t, TOTAL_CELLS> owner;
  owner.fill(-1);
  std::array<int16_t, TOTAL_CELLS * 2> queue;
  int head = 0, tail = 0;

  const auto& hubs = grid.hubs;
  int dockCount = std::max(1, std::min(4, grid.activeDockCount));
  static const int seedOffsets[9][2] = {
      {0, 0}, {1, 0}, {0, 1}, {-1, 0}, {0, -1}, {1, 1}, {-1, -1}, {1, -1}, {-1, 1}};
  int dockUseCount[4] = {0, 0, 0, 0};

  for (int u = 0; u < 4; ++u) {
    if (!activeUavs[u]) continue;
    int dockIdx = u % dockCount;
    Coord c = hubs[dockIdx].center;
    if (!grid.isTraversable(c.x, c.y)) continue;
    int occ = dockUseCount[dockIdx]++;
    int sx = c.x, sy = c.y;
    for (int k = occ; k < 9; ++k) {
      int cx = c.x + seedOffsets[k][0];
      int cy = c.y + seedOffsets[k][1];
      if (grid.isTraversable(cx, cy) && owner[FieldGrid::index(cx, cy)] == -1) {
        sx = cx;
        sy = cy;
        break;
      }
    }
    int sIdx = FieldGrid::index(sx, sy);
    if (owner[sIdx] == -1) {
      owner[sIdx] = static_cast<int8_t>(u);
      queue[tail++] = static_cast<int16_t>(sx);
      queue[tail++] = static_cast<int16_t>(sy);
    }
  }

  while (head < tail) {
    int cx = queue[head++], cy = queue[head++];
    int8_t cOwner = owner[FieldGrid::index(cx, cy)];
    for (int d = 0; d < 4; ++d) {
      int nx = cx + DX[d], ny = cy + DY[d];
      if (grid.isTraversable(nx, ny)) {
        int nIdx = FieldGrid::index(nx, ny);
        if (owner[nIdx] == -1) {
          owner[nIdx] = cOwner;
          queue[tail++] = static_cast<int16_t>(nx);
          queue[tail++] = static_cast<int16_t>(ny);
        }
      }
    }
  }
  return owner;
}

inline std::array<int8_t, TOTAL_CELLS> assignFlowBalancedSectors(
    const FieldGrid& grid, const std::array<bool, 4>& activeUavs = {{true, true, true, true}}) {
  auto baseOwner = assignVoronoiSectors(grid, activeUavs);
  std::vector<int> activeIds;
  for (int u = 0; u < 4; ++u) {
    if (activeUavs[u]) activeIds.push_back(u);
  }
  if (activeIds.size() <= 1) return baseOwner;

  const auto& hubs = grid.hubs;
  int dockCount = std::max(1, std::min(4, grid.activeDockCount));
  static const int seedOffsets[9][2] = {
      {0, 0}, {1, 0}, {0, 1}, {-1, 0}, {0, -1}, {1, 1}, {-1, -1}, {1, -1}, {-1, 1}};
  int dockUseCount[4] = {0, 0, 0, 0};
  std::array<Coord, 4> seedCoords{};
  std::vector<std::array<int16_t, TOTAL_CELLS>> distFields(4);
  std::array<int16_t, TOTAL_CELLS * 2> bfsQ;
  for (int u : activeIds) {
    distFields[u].fill(10000);
    int dockIdx = u % dockCount;
    Coord c = hubs[dockIdx].center;
    if (!grid.isTraversable(c.x, c.y)) {
      seedCoords[u] = {-1, -1};
      continue;
    }
    int occ = dockUseCount[dockIdx]++;
    int sx = c.x, sy = c.y;
    for (int k = occ; k < 9; ++k) {
      int cx = c.x + seedOffsets[k][0];
      int cy = c.y + seedOffsets[k][1];
      if (grid.isTraversable(cx, cy)) {
        sx = cx;
        sy = cy;
        break;
      }
    }
    seedCoords[u] = {sx, sy};
    int h = 0, t = 0;
    distFields[u][FieldGrid::index(sx, sy)] = 0;
    bfsQ[t++] = static_cast<int16_t>(sx);
    bfsQ[t++] = static_cast<int16_t>(sy);
    while (h < t) {
      int cx = bfsQ[h++], cy = bfsQ[h++];
      int16_t nd = distFields[u][FieldGrid::index(cx, cy)] + 1;
      for (int d = 0; d < 4; ++d) {
        int nx = cx + DX[d], ny = cy + DY[d];
        if (grid.isTraversable(nx, ny)) {
          int nIdx = FieldGrid::index(nx, ny);
          if (distFields[u][nIdx] > nd) {
            distFields[u][nIdx] = nd;
            bfsQ[t++] = static_cast<int16_t>(nx);
            bfsQ[t++] = static_cast<int16_t>(ny);
          }
        }
      }
    }
  }

  std::array<double, TOTAL_CELLS> cellLoad;
  cellLoad.fill(0.0);
  double totalLoad = 0.0;
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (grid.cells[i] == UNCOV_CROP) {
      double w = 1.0 + 0.06 * std::max(0.0, grid.getDosage(i) - 1.0);
      cellLoad[i] = w;
      totalLoad += w;
    }
  }
  if (totalLoad <= 0.0) return baseOwner;

  std::array<int8_t, TOTAL_CELLS> owner;
  owner.fill(-1);
  std::array<double, 4> weights = {{1.0, 1.0, 1.0, 1.0}};
  std::array<double, 4> loads = {{0.0, 0.0, 0.0, 0.0}};
  double avgLoad = totalLoad / static_cast<double>(activeIds.size());

  for (int iter = 0; iter < 24; ++iter) {
    loads.fill(0.0);
    for (int i = 0; i < TOTAL_CELLS; ++i) {
      if (grid.cells[i] == OBSTACLE) {
        owner[i] = -1;
        continue;
      }
      int bestU = -1;
      double bestVal = 1e12;
      for (int u : activeIds) {
        int16_t d = distFields[u][i];
        if (d >= 10000) continue;
        double val = static_cast<double>(d) * weights[u];
        if (val < bestVal) {
          bestVal = val;
          bestU = u;
        }
      }
      owner[i] = static_cast<int8_t>(bestU);
      if (bestU >= 0) loads[bestU] += cellLoad[i];
    }

    double minL = 1e12, maxL = 0.0;
    for (int u : activeIds) {
      minL = std::min(minL, loads[u]);
      maxL = std::max(maxL, loads[u]);
    }
    if (maxL - minL <= 0.05 * avgLoad) break;

    for (int u : activeIds) {
      double ratio = (loads[u] - avgLoad) / std::max(1.0, avgLoad);
      weights[u] = std::max(0.80, std::min(1.25, weights[u] * (1.0 + 0.25 * ratio)));
    }
  }

  std::array<uint8_t, TOTAL_CELLS> vis;
  vis.fill(0);
  for (int u : activeIds) {
    Coord c = seedCoords[u];
    if (c.x < 0 || !grid.isTraversable(c.x, c.y)) continue;
    int sIdx = FieldGrid::index(c.x, c.y);
    owner[sIdx] = static_cast<int8_t>(u);
    vis[sIdx] = 1;
    int h = 0, t = 0;
    bfsQ[t++] = static_cast<int16_t>(c.x);
    bfsQ[t++] = static_cast<int16_t>(c.y);
    while (h < t) {
      int cx = bfsQ[h++], cy = bfsQ[h++];
      for (int d = 0; d < 4; ++d) {
        int nx = cx + DX[d], ny = cy + DY[d];
        if (grid.isTraversable(nx, ny)) {
          int nIdx = FieldGrid::index(nx, ny);
          if (!vis[nIdx] && owner[nIdx] == u) {
            vis[nIdx] = 1;
            bfsQ[t++] = static_cast<int16_t>(nx);
            bfsQ[t++] = static_cast<int16_t>(ny);
          }
        }
      }
    }
  }

  for (int pass = 0; pass < 8; ++pass) {
    bool fixedAny = false;
    for (int y = 0; y < GRID_H; ++y) {
      for (int x = 0; x < GRID_W; ++x) {
        int idx = FieldGrid::index(x, y);
        if (!grid.isTraversable(x, y) || vis[idx]) continue;
        for (int d = 0; d < 4; ++d) {
          int nx = x + DX[d], ny = y + DY[d];
          if (grid.inBounds(nx, ny)) {
            int nIdx = FieldGrid::index(nx, ny);
            if (vis[nIdx] && owner[nIdx] >= 0) {
              owner[idx] = owner[nIdx];
              vis[idx] = 1;
              fixedAny = true;
              break;
            }
          }
        }
      }
    }
    if (!fixedAny) break;
  }

  auto canFlipWithoutSplit = [&](int x, int y, int u) -> bool {
    std::vector<Coord> nbrs;
    for (int d = 0; d < 4; ++d) {
      int nx = x + DX[d], ny = y + DY[d];
      if (grid.inBounds(nx, ny) && owner[FieldGrid::index(nx, ny)] == u) {
        nbrs.push_back({nx, ny});
      }
    }
    if (nbrs.size() <= 1) return true;
    std::array<uint8_t, 9> rVis;
    rVis.fill(0);
    std::vector<Coord> st = {nbrs[0]};
    rVis[(nbrs[0].y - (y - 1)) * 3 + (nbrs[0].x - (x - 1))] = 1;
    while (!st.empty()) {
      Coord cur = st.back();
      st.pop_back();
      for (int d = 0; d < 4; ++d) {
        int nx = cur.x + DX[d], ny = cur.y + DY[d];
        if (std::abs(nx - x) > 1 || std::abs(ny - y) > 1) continue;
        if (nx == x && ny == y) continue;
        if (!grid.inBounds(nx, ny)) continue;
        int rIdx = (ny - (y - 1)) * 3 + (nx - (x - 1));
        if (!rVis[rIdx] && owner[FieldGrid::index(nx, ny)] == u) {
          rVis[rIdx] = 1;
          st.push_back({nx, ny});
        }
      }
    }
    for (const auto& nb : nbrs) {
      if (!rVis[(nb.y - (y - 1)) * 3 + (nb.x - (x - 1))]) return false;
    }
    return true;
  };

  loads.fill(0.0);
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (owner[i] >= 0) loads[owner[i]] += cellLoad[i];
  }
  double targetMax = avgLoad * 1.03;

  for (int pass = 0; pass < 20; ++pass) {
    bool changed = false;
    for (int u : activeIds) {
      if (loads[u] <= targetMax) continue;
      for (int y = 0; y < GRID_H && loads[u] > targetMax; ++y) {
        for (int x = 0; x < GRID_W && loads[u] > targetMax; ++x) {
          int idx = FieldGrid::index(x, y);
          if (owner[idx] != u || grid.cells[idx] != UNCOV_CROP || grid.isDockZone(x, y)) continue;
          if (!canFlipWithoutSplit(x, y, u)) continue;
          int bestNbr = -1;
          double bestLoad = loads[u] - cellLoad[idx];
          for (int d = 0; d < 4; ++d) {
            int nx = x + DX[d], ny = y + DY[d];
            if (grid.inBounds(nx, ny)) {
              int nOwner = owner[FieldGrid::index(nx, ny)];
              if (nOwner >= 0 && nOwner != u && activeUavs[nOwner] && loads[nOwner] < bestLoad) {
                bestLoad = loads[nOwner];
                bestNbr = nOwner;
              }
            }
          }
          if (bestNbr != -1) {
            owner[idx] = static_cast<int8_t>(bestNbr);
            loads[u] -= cellLoad[idx];
            loads[bestNbr] += cellLoad[idx];
            changed = true;
          }
        }
      }
    }
    if (!changed) break;
  }
  return owner;
}

// Unit IV Conflict-Free Dock Pad Interval Scheduling
inline int computeDockPadWaitTicks(const std::array<std::vector<std::pair<int, int>>, 4>& dockIntervals,
                                   int dockIdx,
                                   int etaTick,
                                   int padCapacity) {
  const auto& intervals = dockIntervals[dockIdx];
  if (intervals.empty()) return 0;
  int cap = std::max(1, padCapacity);
  auto sorted = intervals;
  std::sort(sorted.begin(), sorted.end());
  std::vector<int> padFreeAt(cap, 0);
  for (const auto& iv : sorted) {
    int minPad = 0;
    for (int p = 1; p < cap; ++p) {
      if (padFreeAt[p] < padFreeAt[minPad]) minPad = p;
    }
    int start = std::max(iv.first, padFreeAt[minPad]);
    padFreeAt[minPad] = start + std::max(1, iv.second - iv.first);
  }
  int earliest = *std::min_element(padFreeAt.begin(), padFreeAt.end());
  return std::max(0, earliest - etaTick);
}

// Unit III: Exact Held-Karp Bitmask TSP DP + 0/1 Knapsack Sortie Packing over obstacle-aware crop patches
struct CropCluster {
  std::vector<Coord> cells;
  Coord entry;
  Coord exit;
  int prioritySum = 0;
  int demandSum = 0;
};

inline std::vector<Coord> solveHeldKarpClusterOrder(const FieldGrid& grid,
                                                    std::vector<CropCluster>& clusters,
                                                    Coord startPoint,
                                                    const EnergyConfig& cfg,
                                                    const WindConfig& wind) {
  int K = static_cast<int>(clusters.size());
  if (K == 0) return {};
  if (K == 1) {
    int ds = std::abs(clusters[0].entry.x - startPoint.x) + std::abs(clusters[0].entry.y - startPoint.y);
    int de = std::abs(clusters[0].exit.x - startPoint.x) + std::abs(clusters[0].exit.y - startPoint.y);
    if (de < ds) std::reverse(clusters[0].cells.begin(), clusters[0].cells.end());
    return clusters[0].cells;
  }

  std::vector<double> startCost(K, 0.0);
  std::vector<double> endCost(K, 0.0);
  std::vector<std::vector<double>> trans(K, std::vector<double>(K, 0.0));
  for (int i = 0; i < K; ++i) {
    auto p0 = findWindTurnPathAStar(grid, startPoint, EAST, clusters[i].entry, cfg, wind);
    auto p0r = findWindTurnPathAStar(grid, startPoint, EAST, clusters[i].exit, cfg, wind);
    startCost[i] = std::min(p0.path.empty() ? 1e6 : p0.energyCost, p0r.path.empty() ? 1e6 : p0r.energyCost);
    endCost[i] = 0.0;
    for (int j = 0; j < K; ++j) {
      if (i == j) continue;
      Coord fromPt = clusters[i].exit, tgtPt = clusters[j].entry;
      int bestManh = 1000000;
      for (const auto& ca : clusters[i].cells) {
        for (const auto& cb : clusters[j].cells) {
          int d = std::abs(ca.x - cb.x) + std::abs(ca.y - cb.y);
          if (d < bestManh) { bestManh = d; fromPt = ca; tgtPt = cb; }
        }
      }
      if (bestManh <= 25) {
        auto pij = findWindTurnPathAStar(grid, fromPt, EAST, tgtPt, cfg, wind);
        trans[i][j] = pij.path.empty() ? 1e6 : pij.energyCost;
      } else {
        trans[i][j] = static_cast<double>(bestManh) * cfg.moveEnergy * 1.15 + cfg.turnEnergy;
      }
    }
  }

  int FULL = 1 << K;
  std::vector<std::vector<double>> dp(FULL, std::vector<double>(K, 1e12));
  std::vector<std::vector<int>> parent(FULL, std::vector<int>(K, -1));
  for (int i = 0; i < K; ++i) dp[1 << i][i] = startCost[i];

  for (int mask = 1; mask < FULL; ++mask) {
    for (int last = 0; last < K; ++last) {
      if (!(mask & (1 << last)) || dp[mask][last] >= 1e11) continue;
      for (int nxt = 0; nxt < K; ++nxt) {
        if (mask & (1 << nxt)) continue;
        int nmask = mask | (1 << nxt);
        double cand = dp[mask][last] + trans[last][nxt];
        if (cand < dp[nmask][nxt]) {
          dp[nmask][nxt] = cand;
          parent[nmask][nxt] = last;
        }
      }
    }
  }

  int bestLast = 0;
  double bestCost = 1e12;
  for (int i = 0; i < K; ++i) {
    if (dp[FULL - 1][i] + endCost[i] < bestCost) {
      bestCost = dp[FULL - 1][i] + endCost[i];
      bestLast = i;
    }
  }

  std::vector<int> order;
  int mask = FULL - 1, curr = bestLast;
  while (curr != -1) {
    order.push_back(curr);
    int prev = parent[mask][curr];
    mask ^= (1 << curr);
    curr = prev;
  }
  std::reverse(order.begin(), order.end());

  auto orientCluster = [&](const std::vector<Coord>& cells, Coord anch, const Coord* nxtPtr) {
    if (cells.size() <= 2 || cells.size() > 49) {
      int dE = std::abs(cells.front().x - anch.x) + std::abs(cells.front().y - anch.y);
      int dX = std::abs(cells.back().x - anch.x) + std::abs(cells.back().y - anch.y);
      if (dX < dE) {
        std::vector<Coord> r(cells.rbegin(), cells.rend());
        return r;
      }
      return cells;
    }
    std::array<uint8_t, TOTAL_CELLS> inSet;
    inSet.fill(0);
    int minX = GRID_W, maxX = -1, minY = GRID_H, maxY = -1;
    for (const auto& c : cells) {
      inSet[FieldGrid::index(c.x, c.y)] = 1;
      minX = std::min(minX, c.x); maxX = std::max(maxX, c.x);
      minY = std::min(minY, c.y); maxY = std::max(maxY, c.y);
    }
    std::vector<Coord> best = cells;
    double bestSc = 1e12;
    for (int vert = 0; vert < 2; ++vert) {
      for (int revO = 0; revO < 2; ++revO) {
        for (int revI = 0; revI < 2; ++revI) {
          std::vector<Coord> seq;
          bool flip = revI != 0;
          if (vert) {
            for (int ox = minX; ox <= maxX; ++ox) {
              int x = revO ? maxX - (ox - minX) : ox;
              bool em = false;
              for (int oy = minY; oy <= maxY; ++oy) {
                int y = flip ? maxY - (oy - minY) : oy;
                if (inSet[FieldGrid::index(x, y)]) { seq.push_back({x, y}); em = true; }
              }
              if (em) flip = !flip;
            }
          } else {
            for (int oy = minY; oy <= maxY; ++oy) {
              int y = revO ? maxY - (oy - minY) : oy;
              bool em = false;
              for (int ox = minX; ox <= maxX; ++ox) {
                int x = flip ? maxX - (ox - minX) : ox;
                if (inSet[FieldGrid::index(x, y)]) { seq.push_back({x, y}); em = true; }
              }
              if (em) flip = !flip;
            }
          }
          if (seq.size() != cells.size()) continue;
          double sc = std::abs(seq[0].x - anch.x) + std::abs(seq[0].y - anch.y);
          if (nxtPtr) {
            sc += 0.35 * (std::abs(seq.back().x - nxtPtr->x) + std::abs(seq.back().y - nxtPtr->y));
          }
          int prevH = -1;
          for (size_t i = 1; i < seq.size(); ++i) {
            int dx = seq[i].x - seq[i - 1].x, dy = seq[i].y - seq[i - 1].y;
            int manh = std::abs(dx) + std::abs(dy);
            int nh = std::abs(dx) >= std::abs(dy) ? (dx >= 0 ? EAST : WEST) : (dy >= 0 ? SOUTH : NORTH);
            int t = prevH == -1 ? 0 : countTurns90(static_cast<uint8_t>(prevH), static_cast<uint8_t>(nh));
            sc += manh + t * 1.4;
            prevH = nh;
          }
          if (sc < bestSc) { bestSc = sc; best = std::move(seq); }
        }
      }
    }
    return best;
  };

  std::vector<Coord> out;
  Coord anchor = startPoint;
  for (size_t ci = 0; ci < order.size(); ++ci) {
    int idx = order[ci];
    const Coord* nxt = (ci + 1 < order.size()) ? &clusters[order[ci + 1]].entry : nullptr;
    auto oriented = orientCluster(clusters[idx].cells, anchor, nxt);
    out.insert(out.end(), oriented.begin(), oriented.end());
    anchor = out.back();
  }
  return out;
}

inline std::vector<Coord> buildHeldKarpClusterTour(const FieldGrid& grid,
                                                   const std::array<int8_t, TOTAL_CELLS>& owner,
                                                   int uavIdx,
                                                   Coord dockCenter,
                                                   const EnergyConfig& cfg,
                                                   const WindConfig& wind) {
  std::array<uint8_t, TOTAL_CELLS> vis;
  vis.fill(0);
  std::array<int16_t, TOTAL_CELLS * 2> q;
  std::vector<std::vector<Coord>> rawPatches;

  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      int idx = FieldGrid::index(x, y);
      if (!vis[idx] && owner[idx] == uavIdx && grid.cells[idx] == UNCOV_CROP) {
        std::vector<Coord> comp;
        int h = 0, t = 0;
        vis[idx] = 1;
        q[t++] = static_cast<int16_t>(x);
        q[t++] = static_cast<int16_t>(y);
        while (h < t) {
          int cx = q[h++], cy = q[h++];
          comp.push_back({cx, cy});
          for (int d = 0; d < 4; ++d) {
            int nx = cx + DX[d], ny = cy + DY[d];
            if (FieldGrid::inBounds(nx, ny)) {
              int nIdx = FieldGrid::index(nx, ny);
              if (!vis[nIdx] && owner[nIdx] == uavIdx && grid.cells[nIdx] == UNCOV_CROP) {
                vis[nIdx] = 1;
                q[t++] = static_cast<int16_t>(nx);
                q[t++] = static_cast<int16_t>(ny);
              }
            }
          }
        }
        rawPatches.push_back(std::move(comp));
      }
    }
  }

  auto orderPatchCells = [&](const std::vector<Coord>& pts) {
    std::array<uint8_t, TOTAL_CELLS> inP;
    inP.fill(0);
    int minX = GRID_W, maxX = 0, minY = GRID_H, maxY = 0;
    for (const auto& p : pts) {
      inP[FieldGrid::index(p.x, p.y)] = 1;
      minX = std::min(minX, p.x);
      maxX = std::max(maxX, p.x);
      minY = std::min(minY, p.y);
      maxY = std::max(maxY, p.y);
    }
    auto buildMono = [&](bool vertical) {
      struct Sl { int pos, a, b; };
      struct Cell { std::vector<Sl> slices; int lastA, lastB; };
      std::vector<Cell> done, active;
      int oMin = vertical ? minX : minY, oMax = vertical ? maxX : maxY;
      int iMin = vertical ? minY : minX, iMax = vertical ? maxY : maxX;
      for (int outer = oMin; outer <= oMax; ++outer) {
        std::vector<Sl> ivs;
        int inner = iMin;
        while (inner <= iMax) {
          int x = vertical ? outer : inner, y = vertical ? inner : outer;
          if (inP[FieldGrid::index(x, y)]) {
            int a = inner;
            while (inner <= iMax) {
              int cx = vertical ? outer : inner, cy = vertical ? inner : outer;
              if (inP[FieldGrid::index(cx, cy)]) inner++;
              else break;
            }
            ivs.push_back({outer, a, inner - 1});
          } else {
            inner++;
          }
        }
        if (active.empty()) {
          for (const auto& iv : ivs) active.push_back({{iv}, iv.a, iv.b});
          continue;
        }
        std::vector<std::vector<int>> cOv(active.size()), iOv(ivs.size());
        for (size_t ci = 0; ci < active.size(); ++ci) {
          for (size_t ii = 0; ii < ivs.size(); ++ii) {
            if (std::max(active[ci].lastA, ivs[ii].a) <= std::min(active[ci].lastB, ivs[ii].b)) {
              cOv[ci].push_back(static_cast<int>(ii));
              iOv[ii].push_back(static_cast<int>(ci));
            }
          }
        }
        std::vector<Cell> nextAct;
        std::vector<uint8_t> usedI(ivs.size(), 0);
        for (size_t ci = 0; ci < active.size(); ++ci) {
          if (cOv[ci].size() == 1 && iOv[cOv[ci][0]].size() == 1) {
            const auto& iv = ivs[cOv[ci][0]];
            active[ci].slices.push_back(iv);
            active[ci].lastA = iv.a;
            active[ci].lastB = iv.b;
            nextAct.push_back(std::move(active[ci]));
            usedI[cOv[ci][0]] = 1;
          } else {
            done.push_back(std::move(active[ci]));
          }
        }
        for (size_t ii = 0; ii < ivs.size(); ++ii) {
          if (!usedI[ii]) nextAct.push_back({{ivs[ii]}, ivs[ii].a, ivs[ii].b});
        }
        active = std::move(nextAct);
      }
      for (auto& c : active) done.push_back(std::move(c));
      std::vector<std::vector<Coord>> res;
      for (const auto& c : done) {
        std::vector<Coord> arr;
        for (size_t s = 0; s < c.slices.size(); ++s) {
          const auto& sl = c.slices[s];
          bool rev = (s & 1) == 1;
          for (int k = sl.a; k <= sl.b; ++k) {
            int inn = rev ? (sl.b - (k - sl.a)) : k;
            arr.push_back(vertical ? Coord{sl.pos, inn} : Coord{inn, sl.pos});
          }
        }
        res.push_back(std::move(arr));
      }
      return res;
    };

    int spanX = maxX - minX, spanY = maxY - minY;
    bool crossVert = (wind.windDirection == EAST || wind.windDirection == WEST);
    auto vCells = buildMono(true);
    auto hCells = buildMono(false);
    auto& chosen = (vCells.size() < hCells.size()) ? vCells
                 : (hCells.size() < vCells.size()) ? hCells
                 : (spanX < spanY) ? vCells
                 : (spanY < spanX) ? hCells
                 : (crossVert ? vCells : hCells);
    if (chosen.empty()) return std::vector<Coord>{};
    if (chosen.size() == 1) return chosen[0];
    std::vector<uint8_t> used(chosen.size(), 0);
    std::vector<Coord> ordered = chosen[0];
    used[0] = 1;
    Coord cur = ordered.back();
    for (size_t step = 1; step < chosen.size(); ++step) {
      int best = -1;
      bool rev = false;
      int bestD = 1000000;
      for (size_t i = 0; i < chosen.size(); ++i) {
        if (used[i]) continue;
        int ds = std::abs(chosen[i].front().x - cur.x) + std::abs(chosen[i].front().y - cur.y);
        int de = std::abs(chosen[i].back().x - cur.x) + std::abs(chosen[i].back().y - cur.y);
        if (ds < bestD) { bestD = ds; best = static_cast<int>(i); rev = false; }
        if (de < bestD) { bestD = de; best = static_cast<int>(i); rev = true; }
      }
      if (best == -1) break;
      used[best] = 1;
      if (rev) std::reverse(chosen[best].begin(), chosen[best].end());
      ordered.insert(ordered.end(), chosen[best].begin(), chosen[best].end());
      cur = ordered.back();
    }
    return ordered;
  };

  std::vector<CropCluster> remaining;
  for (const auto& patch : rawPatches) {
    auto ordered = orderPatchCells(patch);
    size_t len = ordered.size();
    size_t chunkSize = len > 90 ? (len + (len / 45)) / ((len + 44) / 45) : len;
    if (chunkSize == 0) chunkSize = len;
    for (size_t i = 0; i < len; i += chunkSize) {
      size_t end = std::min(len, i + chunkSize);
      CropCluster cl;
      cl.cells.assign(ordered.begin() + i, ordered.begin() + end);
      cl.entry = cl.cells.front();
      cl.exit = cl.cells.back();
      for (const auto& c : cl.cells) {
        int idx = FieldGrid::index(c.x, c.y);
        cl.prioritySum += grid.priority[idx];
        cl.demandSum += std::max(5, static_cast<int>(std::round(grid.getDosage(idx) * 10.0)));
      }
      remaining.push_back(std::move(cl));
    }
  }

  if (remaining.empty()) return {};
  if (remaining.size() <= 12) {
    return solveHeldKarpClusterOrder(grid, remaining, dockCenter, cfg, wind);
  }

  std::vector<Coord> waypoints;
  Coord anchor = dockCenter;
  int Wcap = std::max(10, cfg.tankCapacity * 10);
  while (!remaining.empty()) {
    int n = static_cast<int>(remaining.size());
    std::vector<int> dp(Wcap + 1, 0);
    std::vector<std::vector<uint8_t>> keep(n, std::vector<uint8_t>(Wcap + 1, 0));
    for (int i = 0; i < n; ++i) {
      int wt = std::max(1, remaining[i].demandSum);
      int val = remaining[i].prioritySum * 10 + 1;
      for (int w = Wcap; w >= wt; --w) {
        if (dp[w - wt] + val > dp[w]) {
          dp[w] = dp[w - wt] + val;
          keep[i][w] = 1;
        }
      }
    }
    std::vector<int> picked;
    int remW = Wcap;
    for (int i = n - 1; i >= 0; --i) {
      if (remW >= 0 && keep[i][remW]) {
        picked.push_back(i);
        remW -= std::max(1, remaining[i].demandSum);
      }
    }
    std::reverse(picked.begin(), picked.end());
    std::vector<CropCluster> batch;
    if (picked.empty()) {
      auto bestIt = std::max_element(remaining.begin(), remaining.end(), [](const CropCluster& a, const CropCluster& b) {
        return (static_cast<double>(a.prioritySum) / std::max(1, a.demandSum)) <
               (static_cast<double>(b.prioritySum) / std::max(1, b.demandSum));
      });
      batch.push_back(std::move(*bestIt));
      remaining.erase(bestIt);
    } else {
      std::vector<uint8_t> isP(n, 0);
      for (int idx : picked) {
        isP[idx] = 1;
        batch.push_back(std::move(remaining[idx]));
      }
      std::vector<CropCluster> nextRem;
      for (int i = 0; i < n; ++i) {
        if (!isP[i]) nextRem.push_back(std::move(remaining[i]));
      }
      remaining = std::move(nextRem);
    }

    while (!batch.empty()) {
      std::sort(batch.begin(), batch.end(), [&](const CropCluster& a, const CropCluster& b) {
        int da = std::min(std::abs(a.entry.x - anchor.x) + std::abs(a.entry.y - anchor.y),
                          std::abs(a.exit.x - anchor.x) + std::abs(a.exit.y - anchor.y));
        int db = std::min(std::abs(b.entry.x - anchor.x) + std::abs(b.entry.y - anchor.y),
                          std::abs(b.exit.x - anchor.x) + std::abs(b.exit.y - anchor.y));
        return da < db;
      });
      size_t take = std::min<size_t>(12, batch.size());
      std::vector<CropCluster> chunk(std::make_move_iterator(batch.begin()),
                                     std::make_move_iterator(batch.begin() + take));
      batch.erase(batch.begin(), batch.begin() + take);
      auto orderedChunk = solveHeldKarpClusterOrder(grid, chunk, anchor, cfg, wind);
      if (!orderedChunk.empty()) {
        waypoints.insert(waypoints.end(), orderedChunk.begin(), orderedChunk.end());
        anchor = waypoints.back();
      }
    }
  }
  return waypoints;
}

} // namespace uav

#endif
