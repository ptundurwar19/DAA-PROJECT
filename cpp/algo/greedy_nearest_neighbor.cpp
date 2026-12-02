#include <iostream>
#include <vector>
#include <cmath>
#include <limits>

using namespace std;

struct Point {
    double x, y;
};

double dist(const Point& a, const Point& b) {
    return hypot(a.x - b.x, a.y - b.y);
}

vector<int> greedyNearestNeighbor(const vector<Point>& pts, int start = 0) {
    int n = pts.size();
    vector<bool> visited(n, false);
    vector<int> tour;
    tour.reserve(n + 1);

    int curr = start;
    visited[curr] = true;
    tour.push_back(curr);

    for (int step = 1; step < n; ++step) {
        int nextNode = -1;
        double bestDist = numeric_limits<double>::infinity();

        for (int i = 0; i < n; ++i) {
            if (!visited[i]) {
                double d = dist(pts[curr], pts[i]);
                if (d < bestDist) {
                    bestDist = d;
                    nextNode = i;
                }
            }
        }
        visited[nextNode] = true;
        tour.push_back(nextNode);
        curr = nextNode;
    }

    tour.push_back(start);
    return tour;
}

int main() {
    vector<Point> pts = {{0, 0}, {2, 3}, {5, 4}, {1, 6}, {4, 1}};
    vector<int> tour = greedyNearestNeighbor(pts, 0);

    cout << "Greedy NN Tour: ";
    for (int idx : tour) cout << idx << " ";
    cout << "\n";
    return 0;
}
