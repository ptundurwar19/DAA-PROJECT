#include <iostream>
#include <vector>
#include <algorithm>
#include <limits>

using namespace std;

const double INF = numeric_limits<double>::infinity();

double heldKarpTSP(const vector<vector<double>>& dist) {
    int n = dist.size();
    int fullMask = (1 << n) - 1;
    vector<vector<double>> dp(1 << n, vector<double>(n, INF));

    dp[1][0] = 0.0;

    for (int mask = 1; mask <= fullMask; ++mask) {
        if (!(mask & 1)) continue;
        for (int u = 0; u < n; ++u) {
            if (!(mask & (1 << u)) || dp[mask][u] == INF) continue;
            for (int v = 0; v < n; ++v) {
                if (mask & (1 << v)) continue;
                int nextMask = mask | (1 << v);
                dp[nextMask][v] = min(dp[nextMask][v], dp[mask][u] + dist[u][v]);
            }
        }
    }

    double ans = INF;
    for (int u = 1; u < n; ++u) {
        ans = min(ans, dp[fullMask][u] + dist[u][0]);
    }
    return ans;
}

int main() {
    vector<vector<double>> dist = {
        {0, 10, 15, 20},
        {10, 0, 35, 25},
        {15, 35, 0, 30},
        {20, 25, 30, 0}
    };

    cout << "Held-Karp Optimal TSP Cost: " << heldKarpTSP(dist) << "\n";
    return 0;
}
