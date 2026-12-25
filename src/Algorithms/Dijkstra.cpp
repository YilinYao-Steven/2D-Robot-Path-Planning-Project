#include "Pathfinding.h"

#include <algorithm>
#include <functional>
#include <limits>
#include <queue>
#include <tuple>
#include <vector>

// Minimize the sum of entry costs on a four-neighbor grid.
// The map loader guarantees positive costs for all traversable cells.

SearchResult run_dijkstra(const GridMap& map)
{
    SearchResult result;

    // Each entry contains (total cost, row, column).
    using Entry = std::tuple<double, int, int>;

    // Min-priority queue ordered by cumulative cost.
    std::priority_queue<
        Entry,
        std::vector<Entry>,
        std::greater<Entry>
    > frontier;

    // Initialize all distances to positive infinity.
    const double infinity =
        std::numeric_limits<double>::infinity();

    std::vector<std::vector<double>> dist(
        map.rows,
        std::vector<double>(map.cols, infinity)
    );

    // Record predecessors for path reconstruction.
    std::vector<std::vector<Point>> parent(
        map.rows,
        std::vector<Point>(map.cols)
    );

    // Four directions: right, down, left, up.
    const int dr[] = {0, 1, 0, -1};
    const int dc[] = {1, 0, -1, 0};

    // The starting position has zero initial cost.
    dist[map.start.r][map.start.c] = 0.0;

    frontier.emplace(0.0, map.start.r, map.start.c);

    while (!frontier.empty())
    {
        // Retrieve the node with the lowest cumulative cost.
        auto [cost, r, c] = frontier.top();
        frontier.pop();

        // Ignore outdated entries.
        if (cost > dist[r][c])
            continue;

        // Count valid expanded nodes.
        ++result.expanded_nodes;

        // The minimum cost is finalized when the goal is popped.
        if (Point{r, c} == map.goal)
        {
            result.found = true;

            Point current = map.goal;

            // Reconstruct the path from goal to start.
            while (!(current == map.start))
            {
                result.path.push_back(current);

                current = parent[current.r][current.c];
            }

            result.path.push_back(map.start);

            // Reverse the path into travel order.
            std::reverse(
                result.path.begin(),
                result.path.end()
            );

            return result;
        }

        // Explore all four neighboring cells.
        for (int i = 0; i < 4; ++i)
        {
            int nr = r + dr[i];
            int nc = c + dc[i];

            // Check map boundaries.
            if (nr < 0 || nr >= map.rows ||
                nc < 0 || nc >= map.cols)
                continue;

            // Skip obstacles.
            if (map.blocked[nr][nc])
                continue;

            // Calculate the cost of reaching the neighbor.
            double candidate =
                cost + map.enter_cost[nr][nc];

            // Relaxation: update only if a cheaper path exists.
            if (candidate < dist[nr][nc])
            {
                dist[nr][nc] = candidate;

                parent[nr][nc] = {r, c};

                frontier.emplace(candidate, nr, nc);
            }
        }
    }

    // No valid path exists.
    return result;
}
