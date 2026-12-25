#include "Pathfinding.h"

#include <algorithm>
#include <queue>
#include <vector>

// BFS minimizes the number of moves, ignoring terrain and turning costs.
// The map loader has already checked the start and goal cells.
SearchResult run_bfs(const GridMap& map) {

    SearchResult result;

    // FIFO queue storing cells waiting to be explored
    std::queue<Point> frontier;

    // Each cell is discovered once
    std::vector<std::vector<bool>> visited(
        map.rows, std::vector<bool>(map.cols, false)
    );

    // Record the predecessor of each cell for path reconstruction
    std::vector<std::vector<Point>> parent(
        map.rows, std::vector<Point>(map.cols)
    );

    // Four possible directions: right, down, left, up
    const int dr[] = {0, 1, 0, -1};
    const int dc[] = {1, 0, -1, 0};

    // Initialize the starting position
    visited[map.start.r][map.start.c] = true;
    frontier.push(map.start);

    // A FIFO queue processes cells in order of increasing distance
    while (!frontier.empty()) {

        // Retrieve and remove the first element
        Point current = frontier.front();
        frontier.pop();

        // Count the number of expanded nodes
        ++result.expanded_nodes;

        // Check whether the goal has been reached
        if (current == map.goal) {

            result.found = true;

            // Reconstruct the path from goal to start
            while (!(current == map.start)) {

                result.path.push_back(current);

                current = parent[current.r][current.c];
            }

            // Include the starting position
            result.path.push_back(map.start);

            // Reverse the path to obtain the correct order
            std::reverse(
                result.path.begin(),
                result.path.end()
            );

            return result;
        }

        // Explore all four neighboring cells
        for (int i = 0; i < 4; ++i) {

            int nr = current.r + dr[i];
            int nc = current.c + dc[i];

            // Check whether the neighbor is within bounds
            if (nr < 0 || nr >= map.rows ||
                nc < 0 || nc >= map.cols)
                continue;

            // Skip obstacles and previously discovered cells
            if (map.blocked[nr][nc] || visited[nr][nc])
                continue;

            // Mark the cell as visited before enqueueing
            visited[nr][nc] = true;

            // Record where this cell was discovered from
            parent[nr][nc] = current;

            // Add the neighbor to the exploration queue
            frontier.push({nr, nc});
        }
    }

    // The queue is empty and the goal is unreachable
    return result;
}
