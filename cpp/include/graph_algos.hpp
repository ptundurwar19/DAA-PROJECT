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
    for (int d = 0; d < 4; ++d) {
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

  for (const auto& h : grid.hubs) {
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
  for (int u = 0; u < 4; ++u) {
    if (!activeUavs[u]) continue;
    Coord c = hubs[u].center;
    if (!grid.isTraversable(c.x, c.y)) continue;
    owner[FieldGrid::index(c.x, c.y)] = static_cast<int8_t>(u);
    queue[tail++] = static_cast<int16_t>(c.x);
    queue[tail++] = static_cast<int16_t>(c.y);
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
  auto owner = assignVoronoiSectors(grid, activeUavs);
  int activeCount = 0;
  for (bool a : activeUavs) if (a) activeCount++;
  if (activeCount <= 1) return owner;

  std::array<int, 4> counts = {{0, 0, 0, 0}};
  int totalCrop = 0;
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (grid.cells[i] == UNCOV_CROP && owner[i] >= 0) {
      counts[owner[i]]++;
      totalCrop++;
    }
  }
  if (totalCrop == 0) return owner;

  int targetMax = static_cast<int>(std::ceil((static_cast<double>(totalCrop) / activeCount) * 1.03));

  for (int pass = 0; pass < 45; ++pass) {
    bool changed = false;
    for (int u = 0; u < 4; ++u) {
      if (!activeUavs[u] || counts[u] <= targetMax) continue;
      for (int y = 0; y < GRID_H && counts[u] > targetMax; ++y) {
        for (int x = 0; x < GRID_W && counts[u] > targetMax; ++x) {
          int idx = FieldGrid::index(x, y);
          if (owner[idx] != u || grid.cells[idx] != UNCOV_CROP) continue;
          int bestNbr = -1;
          int bestCnt = counts[u] - 1;
          for (int d = 0; d < 4; ++d) {
            int nx = x + DX[d], ny = y + DY[d];
            if (grid.inBounds(nx, ny)) {
              int nOwner = owner[FieldGrid::index(nx, ny)];
              if (nOwner >= 0 && nOwner != u && activeUavs[nOwner] && counts[nOwner] < bestCnt) {
                bestCnt = counts[nOwner];
                bestNbr = nOwner;
              }
            }
          }
          if (bestNbr != -1) {
            owner[idx] = static_cast<int8_t>(bestNbr);
            counts[u]--;
            counts[bestNbr]++;
            changed = true;
          }
        }
      }
    }
    if (!changed) break;
  }
  return owner;
}

// Unit III: Exact Held-Karp Bitmask TSP DP over K <= 12 sector crop clusters
struct CropCluster {
  std::vector<Coord> cells;
  Coord entry;
  Coord exit;
  int prioritySum = 0;
  int demandSum = 0;
};

inline std::vector<Coord> buildHeldKarpClusterTour(const FieldGrid& grid,
                                                   const std::array<int8_t, TOTAL_CELLS>& owner,
                                                   int uavIdx,
                                                   Coord dockCenter,
                                                   const EnergyConfig& cfg,
                                                   const WindConfig& wind) {
  // Partition sector into up to 12 spatial super-blocks (10x10 quadrant tiles)
  std::vector<CropCluster> clusters;
  constexpr int TILE = 10;
  for (int ty = 0; ty < GRID_H; ty += TILE) {
    for (int tx = 0; tx < GRID_W; tx += TILE) {
      CropCluster cl;
      for (int x = tx; x < tx + TILE; ++x) {
        bool rev = ((x - tx) % 2) == 1;
        for (int dy = 0; dy < TILE; ++dy) {
          int y = rev ? (ty + TILE - 1 - dy) : (ty + dy);
          int idx = FieldGrid::index(x, y);
          if (owner[idx] == uavIdx && grid.cells[idx] == UNCOV_CROP) {
            cl.cells.push_back({x, y});
            cl.prioritySum += grid.priority[idx];
            cl.demandSum += grid.demand[idx];
          }
        }
      }
      if (!cl.cells.empty()) {
        cl.entry = cl.cells.front();
        cl.exit = cl.cells.back();
        clusters.push_back(std::move(cl));
      }
    }
  }

  int K = static_cast<int>(clusters.size());
  if (K == 0) return {};
  if (K > 12) {
    // Merge smallest adjacent clusters to keep bitmask DP strictly <= 12 (O(K^2 * 2^K))
    while (static_cast<int>(clusters.size()) > 12) {
      clusters[clusters.size() - 2].cells.insert(
          clusters[clusters.size() - 2].cells.end(),
          clusters.back().cells.begin(),
          clusters.back().cells.end());
      clusters[clusters.size() - 2].exit = clusters.back().exit;
      clusters[clusters.size() - 2].prioritySum += clusters.back().prioritySum;
      clusters[clusters.size() - 2].demandSum += clusters.back().demandSum;
      clusters.pop_back();
    }
    K = 12;
  }

  // Transition costs from dock -> cluster i and cluster i -> cluster j
  std::vector<double> startCost(K, 0.0);
  std::vector<std::vector<double>> trans(K, std::vector<double>(K, 0.0));
  for (int i = 0; i < K; ++i) {
    auto p0 = findWindTurnPathAStar(grid, dockCenter, EAST, clusters[i].entry, cfg, wind);
    startCost[i] = p0.path.empty() ? 1e6 : p0.energyCost;
    // Slight priority reward bias for high-severity pest hotspot clusters
    startCost[i] -= std::min(8.0, 0.3 * clusters[i].prioritySum);
    for (int j = 0; j < K; ++j) {
      if (i == j) continue;
      int manh = std::abs(clusters[i].exit.x - clusters[j].entry.x) +
                 std::abs(clusters[i].exit.y - clusters[j].entry.y);
      if (manh <= 6) {
        auto pij = findWindTurnPathAStar(grid, clusters[i].exit, EAST, clusters[j].entry, cfg, wind);
        trans[i][j] = pij.path.empty() ? 1e6 : pij.energyCost;
      } else {
        trans[i][j] = static_cast<double>(manh) * cfg.moveEnergy + cfg.turnEnergy;
      }
    }
  }

  int FULL = 1 << K;
  std::vector<std::vector<double>> dp(FULL, std::vector<double>(K, 1e12));
  std::vector<std::vector<int>> parent(FULL, std::vector<int>(K, -1));

  for (int i = 0; i < K; ++i) {
    dp[1 << i][i] = startCost[i];
  }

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
    if (dp[FULL - 1][i] < bestCost) {
      bestCost = dp[FULL - 1][i];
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

  std::vector<Coord> waypoints;
  for (int idx : order) {
    waypoints.insert(waypoints.end(), clusters[idx].cells.begin(), clusters[idx].cells.end());
  }
  return waypoints;
}

} // namespace uav

#endif
