#include <iostream>
#include <vector>
#include <queue>
#include <algorithm>
#include <limits>

using namespace std;

int bfsAugment(int s, int t, vector<int>& parent, const vector<vector<int>>& capacity, const vector<vector<int>>& adj) {
    fill(parent.begin(), parent.end(), -1);
    parent[s] = -2;
    queue<pair<int, int>> q;
    q.push({s, numeric_limits<int>::max()});

    while (!q.empty()) {
        int cur = q.front().first;
        int flow = q.front().second;
        q.pop();

        for (int next : adj[cur]) {
            if (parent[next] == -1 && capacity[cur][next] > 0) {
                parent[next] = cur;
                int new_flow = min(flow, capacity[cur][next]);
                if (next == t) return new_flow;
                q.push({next, new_flow});
            }
        }
    }
    return 0;
}

int edmondsKarp(int n, int s, int t, vector<vector<int>>& capacity, const vector<vector<int>>& adj) {
    int max_flow = 0;
    vector<int> parent(n);
    int new_flow;

    while ((new_flow = bfsAugment(s, t, parent, capacity, adj)) > 0) {
        max_flow += new_flow;
        int cur = t;
        while (cur != s) {
            int prev = parent[cur];
            capacity[prev][cur] -= new_flow;
            capacity[cur][prev] += new_flow;
            cur = prev;
        }
    }
    return max_flow;
}

int main() {
    int n = 6;
    vector<vector<int>> capacity(n, vector<int>(n, 0));
    vector<vector<int>> adj(n);

    auto addEdge = [&](int u, int v, int cap) {
        adj[u].push_back(v);
        adj[v].push_back(u);
        capacity[u][v] = cap;
    };

    addEdge(0, 1, 16);
    addEdge(0, 2, 13);
    addEdge(1, 2, 10);
    addEdge(1, 3, 12);
    addEdge(2, 1, 4);
    addEdge(2, 4, 14);
    addEdge(3, 2, 9);
    addEdge(3, 5, 20);
    addEdge(4, 3, 7);
    addEdge(4, 5, 4);

    cout << "Max Flow: " << edmondsKarp(n, 0, 5, capacity, adj) << "\n";
    return 0;
}
