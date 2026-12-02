#include <iostream>
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>
#include <limits>

using namespace std;

struct Node {
    int r, c;
    double f;
    bool operator>(const Node& other) const {
        return f > other.f;
    }
};

double stepCost(int r1, int c1, int r2, int c2,
                const vector<vector<double>>& elevation,
                double windX, double windY) {
    double dx = c2 - c1;
    double dy = r2 - r1;
    double dist = hypot(dx, dy);

    double slope = (elevation[r2][c2] - elevation[r1][c1]) / dist;
    double slopeFactor = 1.0 + max(0.0, slope) * 1.5;

    // Wind alignment: positive dot product = tailwind (cheaper), negative = headwind (costlier)
    double dot = (dx * windX + dy * windY) / dist;
    double windFactor = max(0.5, 1.0 - 0.1 * dot);

    return dist * slopeFactor * windFactor;
}

vector<pair<int, int>> windSlopeAStar(pair<int, int> start, pair<int, int> goal,
                                      const vector<vector<double>>& elevation,
                                      double windX, double windY) {
    int rows = elevation.size();
    int cols = elevation[0].size();
    const double INF = numeric_limits<double>::infinity();

    vector<vector<double>> gScore(rows, vector<double>(cols, INF));
    vector<vector<pair<int, int>>> parent(rows, vector<pair<int, int>>(cols, {-1, -1}));
    priority_queue<Node, vector<Node>, greater<Node>> pq;

    gScore[start.first][start.second] = 0.0;
    double h0 = hypot(goal.first - start.first, goal.second - start.second);
    pq.push({start.first, start.second, h0});

    int dr[] = {-1, 1, 0, 0, -1, -1, 1, 1};
    int dc[] = {0, 0, -1, 1, -1, 1, -1, 1};

    while (!pq.empty()) {
        Node cur = pq.top();
        pq.pop();

        if (cur.r == goal.first && cur.c == goal.second) break;

        for (int i = 0; i < 8; ++i) {
            int nr = cur.r + dr[i];
            int nc = cur.c + dc[i];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;

            double tentativeG = gScore[cur.r][cur.c] +
                                stepCost(cur.r, cur.c, nr, nc, elevation, windX, windY);
            if (tentativeG < gScore[nr][nc]) {
                gScore[nr][nc] = tentativeG;
                parent[nr][nc] = {cur.r, cur.c};
                double h = hypot(goal.first - nr, goal.second - nc);
                pq.push({nr, nc, tentativeG + h});
            }
        }
    }

    vector<pair<int, int>> path;
    for (pair<int, int> cur = goal; cur.first != -1; cur = parent[cur.first][cur.second]) {
        path.push_back(cur);
    }
    reverse(path.begin(), path.end());
    return path;
}

int main() {
    vector<vector<double>> elevation = {
        {0, 1, 2, 2},
        {0, 3, 4, 2},
        {1, 2, 2, 1},
        {0, 0, 1, 0}
    };

    double windX = 1.0, windY = 0.5;
    vector<pair<int, int>> path = windSlopeAStar({0, 0}, {3, 3}, elevation, windX, windY);

    cout << "Wind/Slope A* Path:\n";
    for (const auto& p : path) {
        cout << "(" << p.first << ", " << p.second << ") ";
    }
    cout << "\n";
    return 0;
}
