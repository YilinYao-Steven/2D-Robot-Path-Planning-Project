#ifndef PATHFINDING_H
#define PATHFINDING_H

#include <cstddef>
#include <string>
#include <vector>

struct Point {        //Representing a point with its coordinates
    int r{};
    int c{};

    bool operator==(const Point& other) const {
        return r == other.r && c == other.c;
    }
};

struct GridMap {
    int rows{};
    int cols{};
    Point start{};
    Point goal{};
    std::vector<std::vector<double>> enter_cost;
    std::vector<std::vector<bool>> blocked;
    std::string name;
};

struct SearchResult {
    bool found{false};
    std::vector<Point> path;   // ordered from start to goal, inclusive
    std::size_t expanded_nodes{0};
    std::optional<std::size_t> traversal_steps;
};

// All three functions must return a path ordered from start to goal.
// expanded_nodes should count how many nodes/cells were removed from the
// frontier and processed (use the same counting convention across algorithms).
SearchResult run_bfs(const GridMap& map);
SearchResult run_dijkstra(const GridMap& map);
SearchResult run_astar(const GridMap& map);
SearchResult run_dfs(const GridMap& map);

#endif
