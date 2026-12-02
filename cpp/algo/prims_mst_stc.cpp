#include <iostream>
#include <vector>
#include <queue>
#include <limits>

using namespace std;

struct Edge {
    int to;
    double weight;
};

// Prim's MST returning parent array on a graph of n nodes
vector<int> primMST(int n, const vector<vector<Edge>>& adj) {
    const double INF = numeric_limits<double>::infinity();
    vector<double> key(n, INF);
    vector<int> parent(n, -1);
    vector<bool> inMST(n, false);

    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
    key[0] = 0.0;
    pq.push({0.0, 0});

    while (!pq.empty()) {
        int u = pq.top().second;
        pq.pop();
        if (inMST[u]) continue;
        inMST[u] = true;

        for (const auto& e : adj[u]) {
            if (!inMST[e.to] && e.weight < key[e.to]) {
                key[e.to] = e.weight;
                parent[e.to] = u;
                pq.push({key[e.to], e.to});
            }
        }
    }
    return parent;
}

// Spanning Tree Coverage (STC) DFS walk around MST nodes
void stcWalk(int u, const vector<vector<int>>& mstAdj, vector<bool>& visited, vector<int>& tour) {
    visited[u] = true;
    tour.push_back(u);
    for (int v : mstAdj[u]) {
        if (!visited[v]) {
            stcWalk(v, mstAdj, visited, tour);
            tour.push_back(u); // Return along spanning tree edge to cover opposite side
        }
    }
}

int main() {
    int rows = 2, cols = 3;
    int n = rows * cols;
    vector<vector<Edge>> adj(n);

    auto id = [&](int r, int c) { return r * cols + c; };
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (r + 1 < rows) {
                adj[id(r, c)].push_back({id(r + 1, c), 1.0});
                adj[id(r + 1, c)].push_back({id(r, c), 1.0});
            }
            if (c + 1 < cols) {
                adj[id(r, c)].push_back({id(r, c + 1), 1.0});
                adj[id(r, c + 1)].push_back({id(r, c), 1.0});
            }
        }
    }

    vector<int> parent = primMST(n, adj);
    vector<vector<int>> mstAdj(n);
    cout << "Prim's MST Edges:\n";
    for (int v = 1; v < n; ++v) {
        if (parent[v] != -1) {
            cout << parent[v] << " - " << v << "\n";
            mstAdj[parent[v]].push_back(v);
            mstAdj[v].push_back(parent[v]);
        }
    }

    vector<bool> visited(n, false);
    vector<int> tour;
    stcWalk(0, mstAdj, visited, tour);

    cout << "STC Coverage Tour: ";
    for (int node : tour) cout << node << " ";
    cout << "\n";
    return 0;
}
