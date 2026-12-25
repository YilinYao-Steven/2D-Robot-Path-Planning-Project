#include "Pathfinding.h"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <queue>
#include <vector>

namespace {
struct Entry {
    Point cell;
    double g;  // Actual cost from the start.
    double h;  // Lower bound on the remaining cost.
};

struct LowerPriority {
    bool operator()(const Entry& a, const Entry& b) const {
        const double fa = a.g + a.h;
        const double fb = b.g + b.h;
        if (fa != fb) return fa > fb;  // Prefer smaller f.
        if (a.h != b.h) return a.h > b.h;  // Break ties toward the goal.
        if (a.cell.r != b.cell.r) return a.cell.r > b.cell.r;
        return a.cell.c > b.cell.c;
    }
};

// Each four-directional move reduces Manhattan distance by at most one.
double heuristic(Point cell, Point goal, double min_cost) {
    const int rows = std::abs(cell.r - goal.r);
    const int cols = std::abs(cell.c - goal.c);
    return min_cost * (static_cast<double>(rows) + cols);
}
} // namespace

SearchResult run_astar(const GridMap& map) {
    SearchResult result;
    const double infinity = std::numeric_limits<double>::infinity();

    // Use the cheapest traversable cell, even if its cost is below 1.
    double min_cost = infinity;
    for (int r = 0; r < map.rows; ++r) {
        for (int c = 0; c < map.cols; ++c) {
            if (!map.blocked[r][c])
                min_cost = std::min(min_cost, map.enter_cost[r][c]);
        }
    }

    // Store actual costs in dist. Only the queue uses g + h.
    std::vector<std::vector<double>> dist(
        map.rows, std::vector<double>(map.cols, infinity));
    std::vector<std::vector<Point>> parent(
        map.rows, std::vector<Point>(map.cols));
    std::priority_queue<Entry, std::vector<Entry>, LowerPriority> frontier;

    // Right, down, left, up. The start cell is free.
    const int dr[] = {0, 1, 0, -1};
    const int dc[] = {1, 0, -1, 0};
    dist[map.start.r][map.start.c] = 0.0;
    frontier.push({map.start, 0.0, heuristic(map.start, map.goal, min_cost)});

    while (!frontier.empty()) {
        const Entry current = frontier.top();
        frontier.pop();
        const Point cell = current.cell;

        // Ignore stale entries before counting expansions or testing the goal.
        if (current.g > dist[cell.r][cell.c]) continue;
        ++result.expanded_nodes;

        if (cell == map.goal) {
            result.found = true;
            Point p = cell;
            // Walk backwards to the start, then restore travel order.
            while (!(p == map.start)) {
                result.path.push_back(p);
                p = parent[p.r][p.c];
            }
            result.path.push_back(map.start);
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        for (int i = 0; i < 4; ++i) {
            const int nr = cell.r + dr[i];
            const int nc = cell.c + dc[i];
            if (nr < 0 || nr >= map.rows || nc < 0 || nc >= map.cols)
                continue;
            if (map.blocked[nr][nc]) continue;

            // Relax using only the real cost of entering the neighbor.
            const double candidate = current.g + map.enter_cost[nr][nc];
            if (candidate < dist[nr][nc]) {
                dist[nr][nc] = candidate;
                parent[nr][nc] = cell;
                const Point next{nr, nc};
                frontier.push({next, candidate, heuristic(next, map.goal, min_cost)});
            }
        }
    }

    // No route exists. Preserve the expansion count for benchmarking.
    return result;
}
