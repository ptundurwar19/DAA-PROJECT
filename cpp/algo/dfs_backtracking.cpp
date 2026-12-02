#include <iostream>
#include <vector>

using namespace std;

void dfsBacktrack(int u, int target, const vector<vector<int>>& adj,
                  vector<bool>& visited, vector<int>& path,
                  vector<vector<int>>& allPaths) {
    visited[u] = true;
    path.push_back(u);

    if (u == target) {
        allPaths.push_back(path);
    } else {
        for (int v : adj[u]) {
            if (!visited[v]) {
                dfsBacktrack(v, target, adj, visited, path, allPaths);
            }
        }
    }

    // Backtrack
    path.pop_back();
    visited[u] = false;
}

int main() {
    int n = 5;
    vector<vector<int>> adj(n);
    adj[0] = {1, 2};
    adj[1] = {0, 2, 3};
    adj[2] = {0, 1, 4};
    adj[3] = {1, 4};
    adj[4] = {2, 3};

    vector<bool> visited(n, false);
    vector<int> path;
    vector<vector<int>> allPaths;

    dfsBacktrack(0, 4, adj, visited, path, allPaths);

    cout << "All paths from 0 to 4:\n";
    for (const auto& p : allPaths) {
        for (int node : p) cout << node << " ";
        cout << "\n";
    }
    return 0;
}
