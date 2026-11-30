#ifndef UAV_V3_GRID_HPP
#define UAV_V3_GRID_HPP

#include "types.hpp"
#include <algorithm>

namespace uav {

class FieldGrid {
 public:
  std::array<uint8_t, TOTAL_CELLS> cells;
  std::array<uint8_t, TOTAL_CELLS> priority; // 1 = normal crop, 3 = pest/blight hotspot
  std::array<uint8_t, TOTAL_CELLS> demand;   // 1 = standard spray, 2 = heavy blight spray
  std::array<DockHub, 4> hubs;

  FieldGrid() : hubs(getDockHubs()) { clear(); }

  static inline int index(int x, int y) { return y * GRID_W + x; }

  static inline bool inBounds(int x, int y) {
    return x >= 0 && x < GRID_W && y >= 0 && y < GRID_H;
  }

  inline bool isDockZone(int x, int y) const {
    for (const auto& h : hubs) {
      if (x >= h.startX && x < h.startX + DOCK_SIZE &&
          y >= h.startY && y < h.startY + DOCK_SIZE) {
        return true;
      }
    }
    return false;
  }

  inline void setDockHubs(const std::array<DockHub, 4>& newHubs) {
    for (const auto& oldH : hubs) {
      for (int dy = 0; dy < DOCK_SIZE; ++dy) {
        for (int dx = 0; dx < DOCK_SIZE; ++dx) {
          int x = oldH.startX + dx;
          int y = oldH.startY + dy;
          if (get(x, y) == DOCKING_HUB) {
            set(x, y, UNCOV_CROP);
            priority[index(x, y)] = 1;
            demand[index(x, y)] = 1;
          }
        }
      }
    }
    hubs = newHubs;
    applyDockHubs();
  }

  inline uint8_t get(int x, int y) const {
    if (!inBounds(x, y)) return OBSTACLE;
    return cells[index(x, y)];
  }

  inline void set(int x, int y, uint8_t val) {
    if (inBounds(x, y)) cells[index(x, y)] = val;
  }

  inline bool isTraversable(int x, int y) const {
    return inBounds(x, y) && cells[index(x, y)] != OBSTACLE;
  }

  void applyDockHubs() {
    for (const auto& hub : hubs) {
      for (int dy = 0; dy < DOCK_SIZE; ++dy) {
        for (int dx = 0; dx < DOCK_SIZE; ++dx) {
          int x = hub.startX + dx;
          int y = hub.startY + dy;
          set(x, y, DOCKING_HUB);
          priority[index(x, y)] = 0;
          demand[index(x, y)] = 0;
        }
      }
    }
  }

  void clear() {
    cells.fill(UNCOV_CROP);
    priority.fill(1);
    demand.fill(1);
    applyDockHubs();
  }
};

struct ConnectivityResult {
  bool isValid = false;
  bool docksConnected = false;
  int unreachableCount = 0;
  int componentCount = 0;
};

inline ConnectivityResult validateConnectivityBFS(const FieldGrid& grid) {
  std::array<uint8_t, TOTAL_CELLS> visited;
  visited.fill(0);
  std::array<int16_t, TOTAL_CELLS * 2> queue;

  const auto& hubs = grid.hubs;
  int sx = hubs[0].center.x;
  int sy = hubs[0].center.y;
  bool alphaOk = grid.isTraversable(sx, sy);

  int head = 0, tail = 0, reachable = 0;
  if (alphaOk) {
    visited[FieldGrid::index(sx, sy)] = 1;
    queue[tail++] = static_cast<int16_t>(sx);
    queue[tail++] = static_cast<int16_t>(sy);
    while (head < tail) {
      int cx = queue[head++];
      int cy = queue[head++];
      reachable++;
      for (int d = 0; d < 4; ++d) {
        int nx = cx + DX[d];
        int ny = cy + DY[d];
        if (grid.isTraversable(nx, ny)) {
          int nIdx = FieldGrid::index(nx, ny);
          if (!visited[nIdx]) {
            visited[nIdx] = 1;
            queue[tail++] = static_cast<int16_t>(nx);
            queue[tail++] = static_cast<int16_t>(ny);
          }
        }
      }
    }
  }

  bool allDocks = alphaOk;
  for (const auto& h : hubs) {
    if (!visited[FieldGrid::index(h.center.x, h.center.y)]) {
      allDocks = false;
    }
  }

  int totalTrav = 0;
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (grid.cells[i] != OBSTACLE) totalTrav++;
  }

  int comps = reachable > 0 ? 1 : 0;
  std::array<uint8_t, TOTAL_CELLS> secVisited = visited;
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      int idx = FieldGrid::index(x, y);
      if (grid.isTraversable(x, y) && !secVisited[idx]) {
        comps++;
        int sh = 0, st = 0;
        secVisited[idx] = 1;
        queue[st++] = static_cast<int16_t>(x);
        queue[st++] = static_cast<int16_t>(y);
        while (sh < st) {
          int cx = queue[sh++];
          int cy = queue[sh++];
          for (int d = 0; d < 4; ++d) {
            int nx = cx + DX[d];
            int ny = cy + DY[d];
            if (grid.isTraversable(nx, ny)) {
              int nIdx = FieldGrid::index(nx, ny);
              if (!secVisited[nIdx]) {
                secVisited[nIdx] = 1;
                queue[st++] = static_cast<int16_t>(nx);
                queue[st++] = static_cast<int16_t>(ny);
              }
            }
          }
        }
      }
    }
  }

  ConnectivityResult res;
  res.docksConnected = allDocks;
  res.unreachableCount = totalTrav - reachable;
  res.componentCount = comps;
  res.isValid = allDocks && (res.unreachableCount == 0);
  return res;
}

inline void stampHotspots(FieldGrid& grid, uint32_t seed, int clusterCount = 4) {
  Mulberry32 rng(seed ^ 0x9e3779b9u);
  for (int c = 0; c < clusterCount; ++c) {
    int cx = rng.nextInt(6, GRID_W - 7);
    int cy = rng.nextInt(6, GRID_H - 7);
    for (int dy = -2; dy <= 2; ++dy) {
      for (int dx = -2; dx <= 2; ++dx) {
        if (dx * dx + dy * dy <= 5) {
          int x = cx + dx;
          int y = cy + dy;
          if (FieldGrid::inBounds(x, y) && grid.get(x, y) == UNCOV_CROP) {
            int idx = FieldGrid::index(x, y);
            grid.priority[idx] = 3;
            grid.demand[idx] = 2;
          }
        }
      }
    }
  }
}

inline FieldGrid generateOpenAcreage(uint32_t seed, int sparsePylons = 8, bool withHotspots = true) {
  Mulberry32 rng(seed);
  FieldGrid grid;
  grid.clear();

  auto isProtected = [](int x, int y) {
    int m = DOCK_SIZE + 2;
    return (x < m || x >= GRID_W - m) && (y < m || y >= GRID_H - m);
  };

  int placed = 0, attempts = 0, maxAttempts = sparsePylons * 50;
  while (placed < sparsePylons && attempts < maxAttempts) {
    attempts++;
    int x = rng.nextInt(3, GRID_W - 4);
    int y = rng.nextInt(3, GRID_H - 4);
    if (isProtected(x, y) || grid.get(x, y) == OBSTACLE) continue;

    bool adj = false;
    for (int dy = -1; dy <= 1 && !adj; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (grid.get(x + dx, y + dy) == OBSTACLE) {
          adj = true;
          break;
        }
      }
    }
    if (!adj) {
      grid.set(x, y, OBSTACLE);
      grid.priority[FieldGrid::index(x, y)] = 0;
      grid.demand[FieldGrid::index(x, y)] = 0;
      placed++;
    }
  }

  grid.applyDockHubs();
  if (!validateConnectivityBFS(grid).isValid) grid.clear();
  if (withHotspots) stampHotspots(grid, seed);
  return grid;
}

inline void placeClusterHelper(std::array<uint8_t, (GRID_W / 2) * (GRID_H / 2)>& quad,
                               Mulberry32& rng,
                               int cx,
                               int cy,
                               int depth) {
  constexpr int halfW = GRID_W / 2;
  constexpr int halfH = GRID_H / 2;
  auto isProt = [](int x, int y) { return x < (DOCK_SIZE + 2) && y < (DOCK_SIZE + 2); };
  auto isArt = [](int x, int y) { return x >= halfW - 2 || y >= halfH - 2; };

  if (depth <= 0) return;
  std::vector<int> dirs = {0, 1, 2, 3};
  rng.shuffle(dirs);
  if (!isProt(cx, cy) && !isArt(cx, cy)) quad[cy * halfW + cx] = 1;
  for (int d : dirs) {
    int nx = cx + DX[d];
    int ny = cy + DY[d];
    if (nx >= 6 && nx < halfW - 3 && ny >= 5 && ny < halfH - 3 && !isProt(nx, ny) && !isArt(nx, ny)) {
      if (quad[ny * halfW + nx] == 0 && rng.chance(0.55)) {
        quad[ny * halfW + nx] = 1;
        placeClusterHelper(quad, rng, nx, ny, depth - 1);
        break;
      }
    }
  }
}

inline FieldGrid generateStructuredOrchard(uint32_t seed,
                                           int rowSpacing = 3,
                                           double passageFreq = 0.35,
                                           int barrierClusters = 2,
                                           bool withHotspots = true) {
  Mulberry32 rng(seed);
  FieldGrid grid;
  grid.clear();

  constexpr int halfW = GRID_W / 2;
  constexpr int halfH = GRID_H / 2;
  std::array<uint8_t, halfW * halfH> quad;
  quad.fill(0);

  auto getQ = [&](int x, int y) { return quad[y * halfW + x]; };
  auto setQ = [&](int x, int y, uint8_t v) { quad[y * halfW + x] = v; };
  auto isProt = [](int x, int y) { return x < (DOCK_SIZE + 2) && y < (DOCK_SIZE + 2); };
  auto isArt = [](int x, int y) { return x >= halfW - 2 || y >= halfH - 2; };

  for (int x = 4; x < halfW - 2; x += rowSpacing) {
    for (int y = 3; y < halfH - 2; ++y) {
      if (isProt(x, y) || isArt(x, y)) continue;
      if (!rng.chance(passageFreq)) setQ(x, y, 1);
    }
  }

  for (int c = 0; c < barrierClusters; ++c) {
    int rx = rng.nextInt(6, halfW - 5);
    int ry = rng.nextInt(5, halfH - 5);
    placeClusterHelper(quad, rng, rx, ry, 4);
  }

  // Seal unreachable micro-pockets in quadrant before mirroring
  std::array<uint8_t, halfW * halfH> qVis;
  qVis.fill(0);
  std::array<int16_t, halfW * halfH * 2> qQ;
  int qh = 0, qt = 0;
  qVis[(halfH - 1) * halfW + (halfW - 1)] = 1;
  qQ[qt++] = halfW - 1;
  qQ[qt++] = halfH - 1;
  while (qh < qt) {
    int qx = qQ[qh++], qy = qQ[qh++];
    for (int d = 0; d < 4; ++d) {
      int nx = qx + DX[d], ny = qy + DY[d];
      if (nx >= 0 && nx < halfW && ny >= 0 && ny < halfH) {
        if (!qVis[ny * halfW + nx] && getQ(nx, ny) == 0) {
          qVis[ny * halfW + nx] = 1;
          qQ[qt++] = static_cast<int16_t>(nx);
          qQ[qt++] = static_cast<int16_t>(ny);
        }
      }
    }
  }
  for (int y = 0; y < halfH; ++y) {
    for (int x = 0; x < halfW; ++x) {
      if (getQ(x, y) == 0 && !qVis[y * halfW + x]) setQ(x, y, 1);
    }
  }

  // Mirror 4 quadrants
  for (int y = 0; y < halfH; ++y) {
    for (int x = 0; x < halfW; ++x) {
      uint8_t val = getQ(x, y) ? OBSTACLE : UNCOV_CROP;
      int coords[4][2] = {
          {x, y},
          {GRID_W - 1 - x, y},
          {x, GRID_H - 1 - y},
          {GRID_W - 1 - x, GRID_H - 1 - y}
      };
      for (int k = 0; k < 4; ++k) {
        grid.set(coords[k][0], coords[k][1], val);
        int idx = FieldGrid::index(coords[k][0], coords[k][1]);
        grid.priority[idx] = val == OBSTACLE ? 0 : 1;
        grid.demand[idx] = val == OBSTACLE ? 0 : 1;
      }
    }
  }

  grid.applyDockHubs();
  auto clearDep = [&](int sx, int sy, int dx, int dy, int steps) {
    for (int s = 0; s < steps; ++s) {
      int x = sx + s * dx, y = sy + s * dy;
      grid.set(x, y, UNCOV_CROP);
      grid.priority[FieldGrid::index(x, y)] = 1;
      grid.demand[FieldGrid::index(x, y)] = 1;
    }
  };
  clearDep(DOCK_SIZE, 1, 1, 0, 3);
  clearDep(1, DOCK_SIZE, 0, 1, 3);
  clearDep(GRID_W - 1 - DOCK_SIZE, 1, -1, 0, 3);
  clearDep(GRID_W - 2, DOCK_SIZE, 0, 1, 3);
  clearDep(DOCK_SIZE, GRID_H - 2, 1, 0, 3);
  clearDep(1, GRID_H - 1 - DOCK_SIZE, 0, -1, 3);
  clearDep(GRID_W - 1 - DOCK_SIZE, GRID_H - 2, -1, 0, 3);
  clearDep(GRID_W - 2, GRID_H - 1 - DOCK_SIZE, 0, -1, 3);
  grid.applyDockHubs();

  if (!validateConnectivityBFS(grid).isValid) {
    int mx = GRID_W / 2, my = GRID_H / 2;
    for (int i = 0; i < GRID_W; ++i) {
      if (grid.get(i, my) == OBSTACLE) grid.set(i, my, UNCOV_CROP);
      if (grid.get(i, my - 1) == OBSTACLE) grid.set(i, my - 1, UNCOV_CROP);
      if (grid.get(mx, i) == OBSTACLE) grid.set(mx, i, UNCOV_CROP);
      if (grid.get(mx - 1, i) == OBSTACLE) grid.set(mx - 1, i, UNCOV_CROP);
    }
    grid.applyDockHubs();
  }

  if (withHotspots) stampHotspots(grid, seed);
  return grid;
}

} // namespace uav

#endif
