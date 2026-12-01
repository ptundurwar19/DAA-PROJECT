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
  int prioritySum = 0;
};

// Unit II Divide & Conquer: Choset Boustrophedon Cellular Decomposition (BCD)
inline std::vector<Coord> buildBCDDecomposition(const FieldGrid& grid,
                                                const std::array<int8_t, TOTAL_CELLS>& owner,
                                                int uavIdx,
                                                Coord dockCenter,
                                                bool verticalSlices) {
  int outerMax = verticalSlices ? GRID_W : GRID_H;
  int innerMax = verticalSlices ? GRID_H : GRID_W;
  struct SliceInterval { int pos, a, b; };
  struct OpenBCDCell { std::vector<SliceInterval> slices; int lastA, lastB; };

  std::vector<OpenBCDCell> completed, active;
  for (int outer = 0; outer < outerMax; ++outer) {
    std::vector<SliceInterval> intervals;
    int inner = 0;
    while (inner < innerMax) {
      int x = verticalSlices ? outer : inner;
      int y = verticalSlices ? inner : outer;
      int idx = FieldGrid::index(x, y);
      if (owner[idx] == uavIdx && grid.cells[idx] == UNCOV_CROP) {
        int a = inner;
        while (inner < innerMax) {
          int cx = verticalSlices ? outer : inner;
          int cy = verticalSlices ? inner : outer;
          int cIdx = FieldGrid::index(cx, cy);
          if (owner[cIdx] == uavIdx && grid.cells[cIdx] == UNCOV_CROP) inner++;
          else break;
        }
        intervals.push_back({outer, a, inner - 1});
      } else {
        inner++;
      }
    }

    if (active.empty()) {
      for (const auto& iv : intervals) active.push_back({{iv}, iv.a, iv.b});
      continue;
    }

    std::vector<std::vector<int>> cOv(active.size()), iOv(intervals.size());
    for (size_t ci = 0; ci < active.size(); ++ci) {
      for (size_t ii = 0; ii < intervals.size(); ++ii) {
        if (std::max(active[ci].lastA, intervals[ii].a) <= std::min(active[ci].lastB, intervals[ii].b)) {
          cOv[ci].push_back(static_cast<int>(ii));
          iOv[ii].push_back(static_cast<int>(ci));
        }
      }
    }

    std::vector<OpenBCDCell> nextActive;
    std::vector<uint8_t> matchedIv(intervals.size(), 0);
    for (size_t ci = 0; ci < active.size(); ++ci) {
      if (cOv[ci].size() == 1 && iOv[cOv[ci][0]].size() == 1) {
        const auto& iv = intervals[cOv[ci][0]];
        active[ci].slices.push_back(iv);
        active[ci].lastA = iv.a;
        active[ci].lastB = iv.b;
        nextActive.push_back(std::move(active[ci]));
        matchedIv[cOv[ci][0]] = 1;
      } else {
        completed.push_back(std::move(active[ci]));
      }
    }
    for (size_t ii = 0; ii < intervals.size(); ++ii) {
      if (!matchedIv[ii]) nextActive.push_back({{intervals[ii]}, intervals[ii].a, intervals[ii].b});
    }
    active = std::move(nextActive);
  }
  for (auto& c : active) completed.push_back(std::move(c));
  if (completed.empty()) return {};

  std::vector<std::vector<Coord>> subTours;
  for (const auto& cell : completed) {
    std::vector<Coord> pts;
    for (size_t s = 0; s < cell.slices.size(); ++s) {
      const auto& sl = cell.slices[s];
      bool rev = (s & 1) == 1;
      for (int k = sl.a; k <= sl.b; ++k) {
        int inn = rev ? (sl.b - (k - sl.a)) : k;
        pts.push_back(verticalSlices ? Coord{sl.pos, inn} : Coord{inn, sl.pos});
      }
    }
    subTours.push_back(std::move(pts));
  }

  std::vector<uint8_t> used(subTours.size(), 0);
  int firstIdx = 0;
  bool firstRev = false;
  int minD = 1000000;
  for (size_t i = 0; i < subTours.size(); ++i) {
    int ds = std::abs(subTours[i].front().x - dockCenter.x) + std::abs(subTours[i].front().y - dockCenter.y);
    int de = std::abs(subTours[i].back().x - dockCenter.x) + std::abs(subTours[i].back().y - dockCenter.y);
    if (ds < minD) { minD = ds; firstIdx = static_cast<int>(i); firstRev = false; }
    if (de < minD) { minD = de; firstIdx = static_cast<int>(i); firstRev = true; }
  }

  std::vector<Coord> waypoints;
  used[firstIdx] = 1;
  if (firstRev) std::reverse(subTours[firstIdx].begin(), subTours[firstIdx].end());
  waypoints.insert(waypoints.end(), subTours[firstIdx].begin(), subTours[firstIdx].end());
  Coord cur = waypoints.back();

  std::vector<std::vector<std::pair<int, bool>>> endpointMap(TOTAL_CELLS);
  for (size_t i = 0; i < subTours.size(); ++i) {
    endpointMap[FieldGrid::index(subTours[i].front().x, subTours[i].front().y)].push_back({static_cast<int>(i), false});
    endpointMap[FieldGrid::index(subTours[i].back().x, subTours[i].back().y)].push_back({static_cast<int>(i), true});
  }
  std::array<uint8_t, TOTAL_CELLS> bfsVis;
  std::array<int16_t, TOTAL_CELLS * 2> bfsQ;

  for (size_t step = 1; step < subTours.size(); ++step) {
    int bestIdx = -1;
    bool bestRev = false;
    int bestScore = 1000000;
    for (size_t i = 0; i < subTours.size(); ++i) {
      if (used[i]) continue;
      int ds = std::abs(subTours[i].front().x - cur.x) + std::abs(subTours[i].front().y - cur.y);
      int de = std::abs(subTours[i].back().x - cur.x) + std::abs(subTours[i].back().y - cur.y);
      if (ds < bestScore) { bestScore = ds; bestIdx = static_cast<int>(i); bestRev = false; }
      if (de < bestScore) { bestScore = de; bestIdx = static_cast<int>(i); bestRev = true; }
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
        for (const auto& c : endpointMap[FieldGrid::index(cx, cy)]) {
          if (!used[c.first]) { bestIdx = c.first; bestRev = c.second; found = true; break; }
        }
        if (found) break;
        for (int d = 0; d < 4; ++d) {
          int nx = cx + DX[d], ny = cy + DY[d];
          if (grid.isTraversable(nx, ny)) {
            int nIdx = FieldGrid::index(nx, ny);
            if (!bfsVis[nIdx]) { bfsVis[nIdx] = 1; bfsQ[t++] = static_cast<int16_t>(nx); bfsQ[t++] = static_cast<int16_t>(ny); }
          }
        }
      }
    }
    if (bestIdx == -1) break;
    used[bestIdx] = 1;
    if (bestRev) std::reverse(subTours[bestIdx].begin(), subTours[bestIdx].end());
    waypoints.insert(waypoints.end(), subTours[bestIdx].begin(), subTours[bestIdx].end());
    cur = waypoints.back();
  }
  return waypoints;
}

inline std::vector<Coord> buildSimpleSerpentineSlice(const FieldGrid& grid,
                                                   const std::array<int8_t, TOTAL_CELLS>& owner,
                                                   int uavIdx,
                                                   Coord dockCenter,
                                                   bool useVert) {
  int minX = GRID_W, maxX = -1, minY = GRID_H, maxY = -1;
  for (int y = 0; y < GRID_H; ++y) {
    for (int x = 0; x < GRID_W; ++x) {
      int idx = FieldGrid::index(x, y);
      if (owner[idx] != uavIdx || grid.cells[idx] != UNCOV_CROP) continue;
      minX = std::min(minX, x); maxX = std::max(maxX, x);
      minY = std::min(minY, y); maxY = std::max(maxY, y);
    }
  }
  if (maxX < minX) return {};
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

inline double estimateCompactTourScore(const FieldGrid& grid,
                                       const std::vector<Coord>& pts,
                                       Coord dockCenter,
                                       const WindConfig& wind) {
  if (pts.empty()) return 1e12;
  double score = std::abs(pts[0].x - dockCenter.x) + std::abs(pts[0].y - dockCenter.y);
  uint8_t prevH = EAST;
  for (size_t i = 1; i < pts.size(); ++i) {
    int dx = pts[i].x - pts[i - 1].x;
    int dy = pts[i].y - pts[i - 1].y;
    int manh = std::abs(dx) + std::abs(dy);
    uint8_t nh = (std::abs(dx) >= std::abs(dy)) ? (dx >= 0 ? EAST : WEST) : (dy >= 0 ? SOUTH : NORTH);
    int turns = countTurns90(prevH, nh);
    double wallPen = 0.0;
    if (manh == 2 && pts[i].x == pts[i - 1].x && !grid.isTraversable(pts[i].x, (pts[i].y + pts[i - 1].y) >> 1)) {
      wallPen = 6.0;
    } else if (manh == 2 && pts[i].y == pts[i - 1].y && !grid.isTraversable((pts[i].x + pts[i - 1].x) >> 1, pts[i].y)) {
      wallPen = 6.0;
    } else if (manh > 2) {
      wallPen = static_cast<double>(manh - 1) * 1.8;
    }
    score += manh * windMoveMultiplier(nh, wind) + turns * 1.5 + wallPen;
    prevH = nh;
  }
  return score;
}

// Gabriely & Rimon (2002) MST-based Spanning Tree Coverage (STC) over 2x2 mega-cells
inline std::vector<Coord> buildGabrielyRimonMSTTour(const FieldGrid& grid,
                                                   const std::array<int8_t, TOTAL_CELLS>& owner,
                                                   int uavIdx,
                                                   Coord dockCenter,
                                                   const WindConfig& wind) {
  int bestOx = 0, bestOy = 0, bestFull = -1;
  for (int oy = 0; oy < 2; ++oy) {
    for (int ox = 0; ox < 2; ++ox) {
      int cnt = 0;
      for (int y = oy; y + 1 < GRID_H; y += 2) {
        for (int x = ox; x + 1 < GRID_W; x += 2) {
          bool ok = true;
          for (int dy = 0; dy < 2 && ok; ++dy) {
            for (int dx = 0; dx < 2; ++dx) {
              int idx = FieldGrid::index(x + dx, y + dy);
              if (owner[idx] != uavIdx || grid.cells[idx] != UNCOV_CROP) { ok = false; break; }
            }
          }
          if (ok) cnt++;
        }
      }
      if (cnt > bestFull) { bestFull = cnt; bestOx = ox; bestOy = oy; }
    }
  }
  if (bestFull <= 0) return {};

  int MW = (GRID_W - bestOx) / 2, MH = (GRID_H - bestOy) / 2;
  std::vector<uint8_t> isMega(MW * MH, 0), treeAdj(MW * MH, 0), inTree(MW * MH, 0);
  std::array<uint8_t, TOTAL_CELLS> covMask;
  covMask.fill(0);

  for (int my = 0; my < MH; ++my) {
    for (int mx = 0; mx < MW; ++mx) {
      int gx = bestOx + mx * 2, gy = bestOy + my * 2;
      bool ok = true;
      for (int dy = 0; dy < 2 && ok; ++dy) {
        for (int dx = 0; dx < 2; ++dx) {
          int idx = FieldGrid::index(gx + dx, gy + dy);
          if (owner[idx] != uavIdx || grid.cells[idx] != UNCOV_CROP) { ok = false; break; }
        }
      }
      if (ok) isMega[my * MW + mx] = 1;
    }
  }

  bool crossHoriz = (wind.windDirection == NORTH || wind.windDirection == SOUTH);
  auto edgeWeight = [&](int mx, int my, int dir, int pDir) -> double {
    bool isH = (dir == 1 || dir == 3);
    double wW = wind.windStrength > 0.0 ? (isH == crossHoriz ? 0.72 : 1.28) : 1.0;
    double sBonus = (pDir == dir) ? -0.35 : 0.0;
    int nmx = mx + DX[dir], nmy = my + DY[dir];
    int e1 = grid.elevation[FieldGrid::index(bestOx + mx * 2, bestOy + my * 2)];
    int e2 = grid.elevation[FieldGrid::index(bestOx + nmx * 2, bestOy + nmy * 2)];
    return wW + sBonus + 0.25 * std::abs(e1 - e2);
  };

  std::vector<std::vector<Coord>> stcLoops;
  for (int sy = 0; sy < MH; ++sy) {
    for (int sx = 0; sx < MW; ++sx) {
      int rootM = sy * MW + sx;
      if (!isMega[rootM] || inTree[rootM]) continue;

      std::vector<int> comp, bq = {rootM};
      std::vector<uint8_t> cVis(MW * MH, 0);
      cVis[rootM] = 1;
      int bestRoot = rootM, bestRootD = 1000000;
      for (size_t bi = 0; bi < bq.size(); ++bi) {
        int m = bq[bi];
        comp.push_back(m);
        int mx = m % MW, my = m / MW;
        int gx = bestOx + mx * 2, gy = bestOy + my * 2;
        int d = std::abs(gx - dockCenter.x) + std::abs(gy - dockCenter.y);
        if (d < bestRootD) { bestRootD = d; bestRoot = m; }
        for (int dir = 0; dir < 4; ++dir) {
          int nmx = mx + DX[dir], nmy = my + DY[dir];
          if (nmx >= 0 && nmx < MW && nmy >= 0 && nmy < MH) {
            int nm = nmy * MW + nmx;
            if (isMega[nm] && !cVis[nm]) { cVis[nm] = 1; bq.push_back(nm); }
          }
        }
      }

      std::vector<int> pDir(MW * MH, -1);
      inTree[bestRoot] = 1;
      std::vector<int> frontier = {bestRoot};
      while (true) {
        int bestU = -1, bestV = -1, bestD = -1;
        double bestW = 1e12;
        for (int u : frontier) {
          int ux = u % MW, uy = u / MW;
          for (int dir = 0; dir < 4; ++dir) {
            int vx = ux + DX[dir], vy = uy + DY[dir];
            if (vx < 0 || vx >= MW || vy < 0 || vy >= MH) continue;
            int v = vy * MW + vx;
            if (isMega[v] && !inTree[v]) {
              double w = edgeWeight(ux, uy, dir, pDir[u]);
              if (w < bestW) { bestW = w; bestU = u; bestV = v; bestD = dir; }
            }
          }
        }
        if (bestV == -1) break;
        inTree[bestV] = 1;
        pDir[bestV] = bestD;
        treeAdj[bestU] |= (1 << bestD);
        treeAdj[bestV] |= (1 << ((bestD + 2) & 3));
        frontier.push_back(bestV);
      }

      int rmx = bestRoot % MW, rmy = bestRoot / MW;
      int rgx = bestOx + rmx * 2, rgy = bestOy + rmy * 2;
      const int subOff[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
      int cx = rgx, cy = rgy, minSubD = 1000000;
      for (int k = 0; k < 4; ++k) {
        int sx0 = rgx + subOff[k][0], sy0 = rgy + subOff[k][1];
        int d = std::abs(sx0 - dockCenter.x) + std::abs(sy0 - dockCenter.y);
        if (d < minSubD) { minSubD = d; cx = sx0; cy = sy0; }
      }

      auto canStepSTC = [&](int ax, int ay, int bx, int by) -> bool {
        if (bx < bestOx || by < bestOy) return false;
        int amx = (ax - bestOx) / 2, amy = (ay - bestOy) / 2;
        int bmx = (bx - bestOx) / 2, bmy = (by - bestOy) / 2;
        if (bmx < 0 || bmx >= MW || bmy < 0 || bmy >= MH) return false;
        if (!isMega[bmy * MW + bmx]) return false;
        if (amx == bmx && amy == bmy) return true;
        int dx = bmx - amx, dy = bmy - amy, dir = -1;
        if (dx == 0 && dy == -1) dir = 0;
        else if (dx == 1 && dy == 0) dir = 1;
        else if (dx == 0 && dy == 1) dir = 2;
        else if (dx == -1 && dy == 0) dir = 3;
        if (dir == -1) return false;
        return (treeAdj[amy * MW + amx] & (1 << dir)) != 0;
      };

      int ch = 1;
      for (int d = 0; d < 4; ++d) {
        if (canStepSTC(cx, cy, cx + DX[d], cy + DY[d])) { ch = d; break; }
      }
      size_t totalSub = comp.size() * 4;
      std::vector<Coord> loop;
      std::set<int> subVis;
      for (size_t step = 0; step < totalSub + 4; ++step) {
        int gIdx = FieldGrid::index(cx, cy);
        if (!subVis.count(gIdx)) {
          subVis.insert(gIdx);
          covMask[gIdx] = 1;
          loop.push_back({cx, cy});
        }
        if (subVis.size() >= totalSub) break;
        bool moved = false;
        const int deltas[4] = {1, 0, 3, 2};
        for (int delta : deltas) {
          int nh = (ch + delta) & 3;
          int nx = cx + DX[nh], ny = cy + DY[nh];
          if (canStepSTC(cx, cy, nx, ny)) { cx = nx; cy = ny; ch = nh; moved = true; break; }
        }
        if (!moved) break;
      }
      if (!loop.empty()) stcLoops.push_back(std::move(loop));
    }
  }

  std::array<int8_t, TOTAL_CELLS> remOwner;
  remOwner.fill(-1);
  bool hasRem = false;
  for (int i = 0; i < TOTAL_CELLS; ++i) {
    if (owner[i] == uavIdx && grid.cells[i] == UNCOV_CROP && !covMask[i]) {
      remOwner[i] = static_cast<int8_t>(uavIdx);
      hasRem = true;
    }
  }
  auto remTour = hasRem ? buildBCDDecomposition(grid, remOwner, uavIdx, dockCenter, crossHoriz) : std::vector<Coord>{};
  std::vector<std::vector<Coord>> chunks = std::move(stcLoops);
  if (!remTour.empty()) chunks.push_back(std::move(remTour));
  if (chunks.empty()) return {};

  std::vector<uint8_t> usedC(chunks.size(), 0);
  std::vector<Coord> finalTour;
  Coord cur = dockCenter;
  for (size_t step = 0; step < chunks.size(); ++step) {
    int bestC = -1;
    bool bestRev = false;
    int bestD = 1000000;
    for (size_t i = 0; i < chunks.size(); ++i) {
      if (usedC[i]) continue;
      int ds = std::abs(chunks[i].front().x - cur.x) + std::abs(chunks[i].front().y - cur.y);
      int de = std::abs(chunks[i].back().x - cur.x) + std::abs(chunks[i].back().y - cur.y);
      if (ds < bestD) { bestD = ds; bestC = static_cast<int>(i); bestRev = false; }
      if (de < bestD) { bestD = de; bestC = static_cast<int>(i); bestRev = true; }
    }
    if (bestC == -1) break;
    usedC[bestC] = 1;
    if (bestRev) std::reverse(chunks[bestC].begin(), chunks[bestC].end());
    finalTour.insert(finalTour.end(), chunks[bestC].begin(), chunks[bestC].end());
    cur = finalTour.back();
  }
  return finalTour;
}

// Wind-aware & Alley-aligned Strip Tour + Gabriely-Rimon MST-STC (Units II, IV, V, VI)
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
            s.prioritySum += grid.priority[FieldGrid::index(x, y)];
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
            s.prioritySum += grid.priority[FieldGrid::index(x, y)];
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

  std::vector<Coord> stripWaypoints;
  used[firstIdx] = 1;
  if (firstRev) std::reverse(strips[firstIdx].cells.begin(), strips[firstIdx].cells.end());
  stripWaypoints.insert(stripWaypoints.end(), strips[firstIdx].cells.begin(), strips[firstIdx].cells.end());
  Coord cur = stripWaypoints.back();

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
    stripWaypoints.insert(stripWaypoints.end(), strips[bestIdx].cells.begin(), strips[bestIdx].cells.end());
    cur = stripWaypoints.back();
  }

  auto mstTour = buildGabrielyRimonMSTTour(grid, owner, uavIdx, dockCenter, wind);
  if (mstTour.size() == stripWaypoints.size() && !mstTour.empty()) {
    if (estimateCompactTourScore(grid, mstTour, dockCenter, wind) <
        estimateCompactTourScore(grid, stripWaypoints, dockCenter, wind)) {
      return mstTour;
    }
  }
  return stripWaypoints;
}

inline std::vector<Coord> buildSimpleBoustrophedonTour(const FieldGrid& grid,
                                                       const std::array<int8_t, TOTAL_CELLS>& owner,
                                                       int uavIdx,
                                                       Coord dockCenter,
                                                       const WindConfig& wind = {EAST, 0.3}) {
  std::vector<std::vector<Coord>> cands = {
      buildBCDDecomposition(grid, owner, uavIdx, dockCenter, true),
      buildBCDDecomposition(grid, owner, uavIdx, dockCenter, false),
      buildSimpleSerpentineSlice(grid, owner, uavIdx, dockCenter, true),
      buildSimpleSerpentineSlice(grid, owner, uavIdx, dockCenter, false),
  };
  std::vector<Coord> best;
  double bestScore = 1e12;
  for (auto& c : cands) {
    if (c.empty()) continue;
    double sc = estimateCompactTourScore(grid, c, dockCenter, wind);
    if (sc < bestScore) {
      bestScore = sc;
      best = std::move(c);
    }
  }
  return best;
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

  auto computeReturn = [&](UAV& u,
                           const std::array<std::vector<std::pair<int, int>>, 4>& dockIntervals,
                           int currentTick) -> std::vector<Coord> {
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
      double queuePenalty = 0.0;
      if (opts.algorithm == PROPOSED_FLOW_STC_V3) {
        int eta = currentTick + p.steps;
        int waitTicks = computeDockPadWaitTicks(dockIntervals, d, eta, cfg.dockPadCapacity);
        queuePenalty = static_cast<double>(waitTicks) * cfg.hoverEnergy * 2.0;
      }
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
    std::array<std::vector<std::pair<int, int>>, 4> dockIntervals;
    for (const auto& u : uavs) {
      if (u.status == RECHARGING) {
        dockPadOccupied[u.targetDock]++;
        dockIntervals[u.targetDock].push_back({tick, tick + std::max(1, u.rechargeLeft)});
      } else if (u.status == RETURNING) {
        int eta = tick + static_cast<int>(u.plannedPath.size());
        dockIntervals[u.targetDock].push_back({eta, eta + cfg.rechargeTicks});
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
          auto rp = computeReturn(u, dockIntervals, tick);
          if (rp.size() > 1) {
            u.plannedPath.assign(rp.begin() + 1, rp.end());
            int eta = tick + static_cast<int>(u.plannedPath.size());
            dockIntervals[u.targetDock].push_back({eta, eta + cfg.rechargeTicks});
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
        auto rp = computeReturn(u, dockIntervals, tick);
        if (rp.size() > 1) {
          u.status = RETURNING;
          u.plannedPath.assign(rp.begin() + 1, rp.end());
          int eta = tick + static_cast<int>(u.plannedPath.size());
          dockIntervals[u.targetDock].push_back({eta, eta + cfg.rechargeTicks});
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

        auto rp = computeReturn(u, dockIntervals, tick);
        if (rp.size() > 1) {
          u.status = RETURNING;
          u.plannedPath.assign(rp.begin() + 1, rp.end());
          int eta = tick + static_cast<int>(u.plannedPath.size());
          dockIntervals[u.targetDock].push_back({eta, eta + cfg.rechargeTicks});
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
