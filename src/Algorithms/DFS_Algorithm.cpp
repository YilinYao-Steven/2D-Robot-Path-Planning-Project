#include <string>
#include <vector>
#include "Pathfinding.h"

bool dfs(const GridMap& map,                       // Using GridMap to represent the map itself, including its dimensions, obstacles, start and goal
         std::vector<std::vector<bool>>& visited,  // Using std::vector<std::vector<bool>> to represent the visited state of each cell
         int r, int c,
         SearchResult& result)                     // Using a reference to store and update the search results across recursive calls
{
    const int dr[] = {0, 1, 0, -1};
    const int dc[] = {1, 0, -1, 0};               // Using two arrays to represent the four possible directions of the robot

    // The indices 0, 1, 2, 3 correspond to right, down, left and up respectively.

    visited[r][c] = true;                         // Mark the current cell as visited

    ++result.expanded_nodes;                      // Record the total number of nodes explored during the search

    result.path.push_back({r, c});                 // Add the current position to the candidate path

    if (Point{r, c} == map.goal) return true;      // Check whether the robot has reached the goal

    for (int i = 0; i < 4; ++i) {                 // A for loop checks all possible recursive calls

        int nr = r + dr[i];
        int nc = c + dc[i];

        if (nr < 0 || nr >= map.rows ||
            nc < 0 || nc >= map.cols) continue;   // Skip the case where the next cell is outside the map

        if (map.blocked[nr][nc] ||
            visited[nr][nc]) continue;            // Skip obstacles and cells that have already been visited

        ++result.traversal_steps.value();         // Record one forward step during exploration

        if (dfs(map, visited, nr, nc, result)) return true;

        ++result.traversal_steps.value();         // Record one backward step if the recursive search fails
    }

    result.path.pop_back();                       // Remove the current position from the candidate path when all directions fail

    return false;                                 // No valid path to the goal can be found from the current position
}

SearchResult run_dfs(const GridMap& map)
{
    SearchResult result;

    result.traversal_steps = 0;

    std::vector<std::vector<bool>> visited(
        map.rows,
        std::vector<bool>(map.cols, false)
    );

    result.found = dfs(
        map,
        visited,
        map.start.r,
        map.start.c,
        result
    );

    return result;
}
