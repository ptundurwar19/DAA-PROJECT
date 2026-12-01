#ifndef UAV_V3_GRID_HPP
#define UAV_V3_GRID_HPP

#include "types.hpp"
#include <algorithm>

namespace uav {

class FieldGrid {
 public:
  std::array<uint8_t, TOTAL_CELLS> cells;
  std::array<uint8_t, TOTAL_CELLS> priority;     // 1 = normal crop, 2 = dense VRA, 3 = pest hotspot
  std::array<uint8_t, TOTAL_CELLS> demand;       // integer rounded demand
  std::array<uint8_t, TOTAL_CELLS> dosageTenths; // 5=0.5x, 10=1.0x, 20=2.0x, 30=3.0x
  std::array<uint8_t, TOTAL_CELLS> elevation;    // 0..4 terrain elevation contour
  std::array<DockHub, 4> hubs;
  int activeDockCount = 4;

  FieldGrid() : hubs(getDockHubs()), activeDockCount(4) { clear(); }

  inline double getDosage(int idx) const {
    return dosageTenths[idx] > 0 ? static_cast<double>(dosageTenths[idx]) / 10.0
                                 : static_cast<double>(demand[idx]);
  }

  static inline int index(int x, int y) { return y * GRID_W + x; }

  static inline bool inBounds(int x, int y) {
    return x >= 0 && x < GRID_W && y >= 0 && y < GRID_H;
  }

  inline int getDockIndexAt(int x, int y) const {
    for (int i = 0; i < activeDockCount; ++i) {
      const auto& h = hubs[i];
      if (x >= h.startX && x < h.startX + DOCK_SIZE &&
          y >= h.startY && y < h.startY + DOCK_SIZE) {
        return i;
      }
    }
    return -1;
  }

  inline bool isDockZone(int x, int y) const {
    return getDockIndexAt(x, y) != -1;
  }

  inline void setDockHubs(const std::array<DockHub, 4>& newHubs, int count = 4) {
    for (int i = 0; i < activeDockCount; ++i) {
      const auto& oldH = hubs[i];
      for (int dy = 0; dy < DOCK_SIZE; ++dy) {
        for (int dx = 0; dx < DOCK_SIZE; ++dx) {
          int x = oldH.startX + dx;
          int y = oldH.startY + dy;
          if (get(x, y) == DOCKING_HUB) {
            set(x, y, UNCOV_CROP);
            int idx = index(x, y);
            priority[idx] = 1;
            demand[idx] = 1;
            dosageTenths[idx] = 10;
          }
        }
      }
    }
    hubs = newHubs;
    activeDockCount = std::max(1, std::min(4, count));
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
    for (int i = 0; i < activeDockCount; ++i) {
      const auto& hub = hubs[i];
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
    dosageTenths.fill(10);
    elevation.fill(0);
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
  for (int i = 0; i < grid.activeDockCount; ++i) {
    const auto& h = hubs[i];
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
            grid.dosageTenths[idx] = 20;
          }
        }
      }
    }
  }
}

inline FieldGrid generateOpenAcreage(uint32_t seed, int sparsePylons = 6, bool withHotspots = true) {
  Mulberry32 rng(seed);
  FieldGrid grid;
  grid.clear();

  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      if (grid.isDockZone(x, y)) continue;
      bool isHeadland = x < 3 || x >= GRID_W - 3 || y < 3 || y >= GRID_H - 3;
      bool isCentralRoad = x == 19 || x == 20;
      bool isFurrow = !isHeadland && ((y - 3) % 3 == 2);
      if (isHeadland || isCentralRoad || isFurrow) {
        grid.set(x, y, FALLOW);
        int idx = FieldGrid::index(x, y);
        grid.priority[idx] = 0;
        grid.demand[idx] = 0;
        grid.dosageTenths[idx] = 0;
      }
    }
  }

  auto isProtected = [](int x, int y) {
    int m = DOCK_SIZE + 2;
    return (x < m || x >= GRID_W - m) && (y < m || y >= GRID_H - m);
  };

  int placed = 0, attempts = 0, maxAttempts = sparsePylons * 60;
  while (placed < sparsePylons && attempts < maxAttempts) {
    attempts++;
    int x = rng.nextInt(4, GRID_W - 5);
    int y = rng.nextInt(4, GRID_H - 5);
    if (isProtected(x, y) || (x >= 18 && x <= 21) || grid.get(x, y) != UNCOV_CROP) continue;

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
      int idx = FieldGrid::index(x, y);
      grid.priority[idx] = 0;
      grid.demand[idx] = 0;
      grid.dosageTenths[idx] = 0;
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
                                           int rowSpacing = 4,
                                           double passageFreq = 0.25,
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
    for (int y = 4; y < halfH - 2; ++y) {
      if (isProt(x, y) || isArt(x, y)) continue;
      if (!rng.chance(passageFreq)) setQ(x, y, 1);
    }
  }

  auto stamp2x2 = [&](int bx, int by) {
    for (int dy = 0; dy < 2; ++dy) {
      for (int dx = 0; dx < 2; ++dx) {
        int px = bx + dx, py = by + dy;
        if (px >= 4 && px < halfW - 3 && py >= 4 && py < halfH - 2 && !isProt(px, py) && !isArt(px, py)) {
          setQ(px, py, 1);
        }
      }
    }
  };
  const int bayCols[3] = {5, 9, 13};
  for (int c = 0; c < barrierClusters; ++c) {
    int rx = bayCols[rng.nextInt(0, 2)];
    int ry = rng.nextInt(3, 6) * 2;
    stamp2x2(rx, ry);
    std::vector<int> dirs = {0, 1, 2, 3};
    rng.shuffle(dirs);
    for (int d : dirs) {
      int nx = rx + DX[d] * 2;
      int ny = ry + DY[d] * 2;
      if (nx >= 5 && nx < halfW - 4 && ny >= 4 && ny < halfH - 3 && rng.chance(0.55)) {
        stamp2x2(nx, ny);
        break;
      }
    }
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

  // Mirror 4 quadrants with 2-wide orchard crop beds, fallow headlands & mid-block tractor cross-drives
  for (int y = 0; y < halfH; ++y) {
    for (int x = 0; x < halfW; ++x) {
      bool isTree = getQ(x, y) != 0;
      bool isFallow = !isTree && (x < 4 || y < 4 || x >= halfW - 3 || y >= halfH - 2 ||
                                  (x >= 4 && (x - 4) % rowSpacing == 0) ||
                                  (rowSpacing >= 4 && x >= 4 && x < halfW - 3 && (x - 4) % rowSpacing == 3));
      uint8_t val = isTree ? OBSTACLE : (isFallow ? FALLOW : UNCOV_CROP);
      int coords[4][2] = {
          {x, y},
          {GRID_W - 1 - x, y},
          {x, GRID_H - 1 - y},
          {GRID_W - 1 - x, GRID_H - 1 - y}
      };
      for (int k = 0; k < 4; ++k) {
        grid.set(coords[k][0], coords[k][1], val);
        int idx = FieldGrid::index(coords[k][0], coords[k][1]);
        grid.priority[idx] = (val == UNCOV_CROP) ? 1 : 0;
        grid.demand[idx] = (val == UNCOV_CROP) ? 1 : 0;
        grid.dosageTenths[idx] = (val == UNCOV_CROP) ? 10 : 0;
      }
    }
  }

  for (int y = 7; y < GRID_H - 7; ++y) {
    for (int x = 7; x < GRID_W - 7; ++x) {
      if (grid.get(x, y) == UNCOV_CROP && !grid.isDockZone(x, y)) {
        int idx = FieldGrid::index(x, y);
        grid.demand[idx] = 2;
        grid.dosageTenths[idx] = 20;
      }
    }
  }

  grid.applyDockHubs();
  auto clearDep = [&](int sx, int sy, int dx, int dy, int steps) {
    for (int s = 0; s < steps; ++s) {
      int x = sx + s * dx, y = sy + s * dy;
      if (!grid.isDockZone(x, y)) {
        grid.set(x, y, FALLOW);
        int idx = FieldGrid::index(x, y);
        grid.priority[idx] = 0;
        grid.demand[idx] = 0;
        grid.dosageTenths[idx] = 0;
      }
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
      if (grid.get(i, my) == OBSTACLE) grid.set(i, my, FALLOW);
      if (grid.get(i, my - 1) == OBSTACLE) grid.set(i, my - 1, FALLOW);
      if (grid.get(mx, i) == OBSTACLE) grid.set(mx, i, FALLOW);
      if (grid.get(mx - 1, i) == OBSTACLE) grid.set(mx - 1, i, FALLOW);
    }
    grid.applyDockHubs();
  }

  if (withHotspots) stampHotspots(grid, seed);
  return grid;
}

inline FieldGrid generatePatchyHotspots(uint32_t seed, int patchCount = 15) {
  Mulberry32 rng(seed);
  FieldGrid grid;
  grid.clear();
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      if (!grid.isDockZone(x, y)) {
        grid.set(x, y, FALLOW);
        grid.priority[FieldGrid::index(x, y)] = 0;
        grid.demand[FieldGrid::index(x, y)] = 0;
      }
    }
  }
  struct Patch { int x, y, rx, ry; };
  std::vector<Patch> patches;
  int attempts = 0;
  while (static_cast<int>(patches.size()) < patchCount && attempts < patchCount * 50) {
    attempts++;
    int rx = rng.nextInt(1, 2), ry = rng.nextInt(1, 2);
    int cx = rng.nextInt(5, GRID_W - 6), cy = rng.nextInt(5, GRID_H - 6);
    bool bad = false;
    for (const auto& h : grid.hubs) {
      if (std::abs(cx - h.center.x) <= rx + 3 && std::abs(cy - h.center.y) <= ry + 3) { bad = true; break; }
    }
    if (bad) continue;
    for (const auto& p : patches) {
      if (std::abs(cx - p.x) <= rx + p.rx + 3 && std::abs(cy - p.y) <= ry + p.ry + 3) { bad = true; break; }
    }
    if (bad) continue;
    bool isHot = static_cast<int>(patches.size()) < (patchCount * 55 + 99) / 100;
    patches.push_back({cx, cy, rx, ry});
    for (int dy = -ry; dy <= ry; ++dy) {
      for (int dx = -rx; dx <= rx; ++dx) {
        int px = cx + dx, py = cy + dy;
        if (FieldGrid::inBounds(px, py) && !grid.isDockZone(px, py)) {
          grid.set(px, py, UNCOV_CROP);
          int idx = FieldGrid::index(px, py);
          grid.priority[idx] = isHot ? 3 : 1;
          grid.demand[idx] = isHot ? 2 : 1;
          grid.dosageTenths[idx] = isHot ? 20 : 10;
        }
      }
    }
  }
  grid.applyDockHubs();
  return grid;
}

inline FieldGrid generateTerracedMaze(uint32_t seed, bool withHotspots = true) {
  Mulberry32 rng(seed);
  FieldGrid grid;
  grid.clear();
  for (int y = 5; y <= 34; y += 3) {
    bool dirRight = (((y - 5) / 3 + static_cast<int>(seed & 1)) % 2) == 0;
    int gateA = dirRight ? rng.nextInt(28, 34) : rng.nextInt(5, 11);
    int gateB = rng.nextInt(16, 23);
    for (int x = 4; x <= 35; ++x) {
      bool inGate = (x >= gateA && x <= gateA + 1) || (x >= gateB && x <= gateB + 1);
      if (!inGate && !grid.isDockZone(x, y)) grid.set(x, y, OBSTACLE);
    }
  }
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      if (grid.isDockZone(x, y) || grid.get(x, y) == OBSTACLE) continue;
      if (x < 4 || x > 35 || y < 5 || y > 35) {
        grid.set(x, y, FALLOW);
        int idx = FieldGrid::index(x, y);
        grid.priority[idx] = 0;
        grid.demand[idx] = 0;
        grid.dosageTenths[idx] = 0;
      }
    }
  }
  for (int x = 8; x <= 32; x += 6) {
    for (int y = 6; y <= 33; ++y) {
      if ((y - 5) % 3 == 0) continue;
      if ((y - 5) % 3 == 1 && rng.chance(0.75) && !grid.isDockZone(x, y)) grid.set(x, y, OBSTACLE);
    }
  }
  for (const auto& h : grid.hubs) {
    for (int dy = -2; dy <= 2; ++dy) {
      for (int dx = -2; dx <= 2; ++dx) {
        int cx = h.center.x + dx, cy = h.center.y + dy;
        if (FieldGrid::inBounds(cx, cy) && grid.get(cx, cy) == OBSTACLE) grid.set(cx, cy, FALLOW);
      }
    }
  }
  grid.applyDockHubs();
  if (!validateConnectivityBFS(grid).isValid) {
    for (int y = 4; y <= 35; ++y) {
      if (grid.get(4, y) == OBSTACLE) grid.set(4, y, FALLOW);
      if (grid.get(35, y) == OBSTACLE) grid.set(35, y, FALLOW);
    }
    grid.applyDockHubs();
    if (!validateConnectivityBFS(grid).isValid) {
      for (int y = 1; y < GRID_H - 1; ++y) {
        if (grid.get(20, y) == OBSTACLE) grid.set(20, y, FALLOW);
      }
      grid.applyDockHubs();
    }
  }
  for (int y = 0; y < GRID_H; ++y) {
    uint8_t band = static_cast<uint8_t>(std::min(3, (y * 4) / GRID_H));
    for (int x = 0; x < GRID_W; ++x) {
      if (grid.get(x, y) != OBSTACLE) grid.elevation[FieldGrid::index(x, y)] = band;
    }
  }
  if (withHotspots) stampHotspots(grid, seed, 3);
  return grid;
}

inline FieldGrid generateSlopedVra(uint32_t seed, bool withHotspots = true) {
  Mulberry32 rng(seed);
  FieldGrid grid;
  grid.clear();
  int peakX = rng.nextInt(16, 23), peakY = rng.nextInt(16, 23);
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      int ring = std::max(std::abs(x - peakX), std::abs(y - peakY));
      int elev = std::max(0, std::min(5, static_cast<int>(std::round(5.4 - static_cast<double>(ring) / 3.0))));
      int idx = FieldGrid::index(x, y);
      grid.elevation[idx] = static_cast<uint8_t>(elev);
      if (!grid.isDockZone(x, y)) {
        bool isHeadland = x < 3 || x >= GRID_W - 3 || y < 3 || y >= GRID_H - 3;
        bool isContourBund = !isHeadland && ring > 1 && (ring % 4 == 3);
        if (isHeadland || isContourBund) {
          grid.set(x, y, FALLOW);
          grid.priority[idx] = 0;
          grid.demand[idx] = 0;
          grid.dosageTenths[idx] = 0;
        } else {
          double wave = std::sin((x + static_cast<int>(seed)) * 0.25) + std::cos((y - static_cast<int>(seed)) * 0.25);
          if (elev <= 1 && wave > 0.35) {
            grid.demand[idx] = 3;
            grid.dosageTenths[idx] = 30;
            grid.priority[idx] = 2;
          } else if (wave > 0.55) {
            grid.demand[idx] = 2;
            grid.dosageTenths[idx] = 20;
            grid.priority[idx] = 2;
          }
        }
      }
    }
  }
  int placed = 0, attempts = 0;
  while (placed < 8 && attempts < 300) {
    attempts++;
    int x = rng.nextInt(5, GRID_W - 6), y = rng.nextInt(5, GRID_H - 6);
    if (grid.isDockZone(x, y) || grid.get(x, y) != UNCOV_CROP) continue;
    bool nearD = false;
    for (const auto& h : grid.hubs) {
      if (std::abs(x - h.center.x) <= 2 && std::abs(y - h.center.y) <= 2) { nearD = true; break; }
    }
    if (nearD) continue;
    grid.set(x, y, OBSTACLE);
    placed++;
  }
  grid.applyDockHubs();
  if (!validateConnectivityBFS(grid).isValid) {
    for (int i = 0; i < TOTAL_CELLS; ++i) {
      if (grid.cells[i] == OBSTACLE) grid.cells[i] = UNCOV_CROP;
    }
    grid.applyDockHubs();
  }
  if (withHotspots) stampHotspots(grid, seed, 5);
  return grid;
}

} // namespace uav

#endif
