#include "../Algorithms/Pathfinding.h"
#include "../Visualization/PathMap.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {
constexpr double EPS = 1e-8;

bool in_bounds(const GridMap& map, Point p) {
    return p.r >= 0 && p.r < map.rows && p.c >= 0 && p.c < map.cols;
}

bool load_map(const fs::path& file, GridMap& map, std::string& error) {
    std::ifstream fin(file);
    if (!fin) {
        error = "cannot open file";
        return false;
    }

    std::vector<std::string> tokens;
    std::string line;
    while (std::getline(fin, line)) {
        const auto comment = line.find("//");
        if (comment != std::string::npos) line.erase(comment);
        std::istringstream iss(line);
        std::string token;
        while (iss >> token) tokens.push_back(token);
    }

    std::size_t k = 0;
    auto next_int = [&](int& value) -> bool {
        if (k >= tokens.size()) return false;
        try {
            std::size_t used = 0;
            value = std::stoi(tokens[k], &used);
            if (used != tokens[k].size()) return false;
        } catch (...) {
            return false;
        }
        ++k;
        return true;
    };

    if (!next_int(map.rows) || !next_int(map.cols) ||
        map.rows <= 0 || map.cols <= 0) {
        error = "invalid rows/cols header";
        return false;
    }
    if (!next_int(map.start.r) || !next_int(map.start.c) ||
        !next_int(map.goal.r) || !next_int(map.goal.c)) {
        error = "invalid start/goal coordinates";
        return false;
    }

    map.enter_cost.assign(map.rows, std::vector<double>(map.cols, 1.0));
    map.blocked.assign(map.rows, std::vector<bool>(map.cols, false));

    for (int r = 0; r < map.rows; ++r) {
        for (int c = 0; c < map.cols; ++c) {
            if (k >= tokens.size()) {
                error = "not enough cell values";
                return false;
            }
            const std::string& t = tokens[k++];
            if (t == "#") {
                map.blocked[r][c] = true;
                map.enter_cost[r][c] = 0.0;
            } else {
                try {
                    std::size_t used = 0;
                    double cost = std::stod(t, &used);
                    if (used != t.size() || !std::isfinite(cost) || cost <= 0.0) {
                        error = "cell costs must be finite positive numbers";
                        return false;
                    }
                    map.enter_cost[r][c] = cost;
                } catch (...) {
                    error = "invalid cell token: " + t;
                    return false;
                }
            }
        }
    }

    if (k != tokens.size()) {
        error = "too many cell values";
        return false;
    }

    map.name = file.stem().string();

    if (!in_bounds(map, map.start) || !in_bounds(map, map.goal)) {
        error = "start or goal is outside the map";
        return false;
    }
    if (map.blocked[map.start.r][map.start.c] ||
        map.blocked[map.goal.r][map.goal.c]) {
        error = "start or goal is blocked";
        return false;
    }

    return true;
}

double path_cost(const GridMap& map, const std::vector<Point>& path) {
    double total = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Point p = path[i];
        total += map.enter_cost[p.r][p.c];
    }
    return total;
}

bool independently_reachable(const GridMap& map) {
    // A small unweighted flood fill used only to determine whether a route
    // exists at all; it does not compute an optimal path.
    std::vector<std::vector<bool>> seen(
        map.rows, std::vector<bool>(map.cols, false));
    std::vector<Point> queue;
    queue.push_back(map.start);
    seen[map.start.r][map.start.c] = true;
    const int dr[] = {0, 1, 0, -1};
    const int dc[] = {1, 0, -1, 0};

    for (std::size_t head = 0; head < queue.size(); ++head) {
        const Point u = queue[head];
        if (u == map.goal) return true;
        for (int i = 0; i < 4; ++i) {
            Point v{u.r + dr[i], u.c + dc[i]};
            if (!in_bounds(map, v) || map.blocked[v.r][v.c] ||
                seen[v.r][v.c]) continue;
            seen[v.r][v.c] = true;
            queue.push_back(v);
        }
    }
    return false;
}

bool validate_path(const GridMap& map, const SearchResult& result,
                   bool expected_found, std::string& reason) {
    if (!expected_found) {
        if (!result.found && result.path.empty()) {
            reason = "OK (correctly reports unreachable)";
            return true;
        }
        reason = "map is unreachable, but algorithm reported a path";
        return false;
    }
    if (!result.found) {
        reason = "algorithm reported no path, but one exists";
        return false;
    }
    if (result.path.empty()) {
        reason = "found=true but path is empty";
        return false;
    }
    if (!(result.path.front() == map.start)) {
        reason = "path does not begin at start";
        return false;
    }
    if (!(result.path.back() == map.goal)) {
        reason = "path does not end at goal";
        return false;
    }

    for (std::size_t i = 0; i < result.path.size(); ++i) {
        const Point p = result.path[i];
        if (!in_bounds(map, p)) {
            reason = "path contains out-of-bounds coordinate";
            return false;
        }
        if (map.blocked[p.r][p.c]) {
            reason = "path crosses an obstacle";
            return false;
        }
        if (i > 0) {
            const int dr = std::abs(p.r - result.path[i - 1].r);
            const int dc = std::abs(p.c - result.path[i - 1].c);
            if (dr + dc != 1) {
                reason = "consecutive path cells are not 4-neighbors";
                return false;
            }
        }
    }
    return true;
}

template <typename Function>
auto timed_run(Function function, const GridMap& map, double& ms) {
    const auto begin = std::chrono::steady_clock::now();
    SearchResult result = function(map);
    const auto end = std::chrono::steady_clock::now();
    ms = std::chrono::duration<double, std::milli>(end - begin).count();
    return result;
}

struct RunRecord {
    std::string algorithm;
    SearchResult result;
    bool valid{};
    std::string message;
    double milliseconds{};
    int steps{-1};
    double cost{-1.0};
};

RunRecord run_one(const std::string& name,
                  SearchResult (*algorithm)(const GridMap&),
                  const GridMap& map, bool expected_found) {
    RunRecord record;
    record.algorithm = name;
    record.result = timed_run(algorithm, map, record.milliseconds);
    record.valid = validate_path(map, record.result, expected_found, record.message);
    if (record.valid) {
        record.steps = static_cast<int>(record.result.path.size()) - 1;
        record.cost = path_cost(map, record.result.path);
        record.message = "OK";
    }
    if (!save_path_map(map, record.result, name, record.valid))
    {
        std::cerr << "Failed to save visualization.\n";
    }
    return record;
}

void print_record(const RunRecord& r) {
    std::cout << "  " << std::left << std::setw(10) << r.algorithm
              << " status=" << std::setw(7) << (r.valid ? "PASS" : "FAIL")
              << " steps=" << std::setw(4) << r.steps
              << " terrain_cost=" << std::setw(9);
    if (r.cost >= 0) std::cout << std::fixed << std::setprecision(2) << r.cost;
    else std::cout << "-";
    std::cout << " expanded=" << std::setw(6) << r.result.expanded_nodes
              << " time_ms=" << std::fixed << std::setprecision(4)
              << r.milliseconds;
    if (!r.valid) std::cout << "  (" << r.message << ")";
    std::cout << '\n';
}

std::vector<fs::path> collect_maps(int argc, char* argv[]) {
    std::vector<fs::path> maps;
    if (argc >= 2) {
        for (int i = 1; i < argc; ++i) maps.emplace_back(argv[i]);
        return maps;
    }

    const fs::path data_dir = "data";
    if (!fs::exists(data_dir)) return maps;
    for (const auto& entry : fs::directory_iterator(data_dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".map") {
            maps.push_back(entry.path());
        }
    }
    std::sort(maps.begin(), maps.end());
    return maps;
}
} // namespace

void print_path(const SearchResult& result)
{
    // Check whether a path has been found
    if (!result.found) {
        std::cout << "    Path: No path found.\n";
        return;
    }

    std::cout << "    Path: ";

    // Print each position from start to goal
    for (std::size_t i = 0; i < result.path.size(); ++i)
    {
        const Point& p = result.path[i];

        std::cout << "(" << p.r << "," << p.c << ")";

        // Avoid printing an arrow after the last position
        if (i + 1 < result.path.size())
            std::cout << " -> ";
    }

    std::cout << '\n';
}

int main(int argc, char* argv[]) {
    const auto map_files = collect_maps(argc, argv);
    if (map_files.empty()) {
        std::cerr << "No .map files found. Run from the project root, or pass map paths.\n";
        return 1;
    }

    std::ofstream csv("test_results.csv");
    if (csv) {
        csv << "map,algorithm,valid,steps,terrain_cost,expanded_nodes,time_ms\n";
    }

    int maps_passed = 0;
    int map_count = 0;

    for (const auto& file : map_files) {
        GridMap map;
        std::string error;
        std::cout << "\n=== " << file.string() << " ===\n";

        if (!load_map(file, map, error)) {
            std::cout << "MAP ERROR: " << error << '\n';
            continue;
        }

        ++map_count;
        std::cout << "size=" << map.rows << "x" << map.cols
                  << " start=(" << map.start.r << "," << map.start.c << ")"
                  << " goal=(" << map.goal.r << "," << map.goal.c << ")\n";

        const bool expected_found = independently_reachable(map);
        const RunRecord bfs = run_one("BFS", run_bfs, map, expected_found);
        const RunRecord dij = run_one("Dijkstra", run_dijkstra, map, expected_found);
        const RunRecord ast = run_one("A*", run_astar, map, expected_found);
        const RunRecord dfs = run_one("DFS", run_dfs, map, expected_found);

        print_record(bfs);
        if (bfs.valid) print_path(bfs.result);

        print_record(dij);
        if (dij.valid) print_path(dij.result);

        print_record(ast);
        if (ast.valid) print_path(ast.result);

        print_record(dfs);
        if (dfs.valid) print_path(dfs.result);

        bool map_ok = bfs.valid && dij.valid && ast.valid && dfs.valid;
        if (expected_found && dij.valid && ast.valid &&
            std::abs(dij.cost - ast.cost) > EPS) {
            map_ok = false;
            std::cout << "  CONSISTENCY FAIL: Dijkstra and A* costs differ.\n";
        }
        if (map_ok) ++maps_passed;

        if (csv) {
            for (const RunRecord* r : {&bfs, &dij, &ast, &dfs}) {
                csv << map.name << ',' << r->algorithm << ','
                    << (r->valid ? "true" : "false") << ','
                    << r->steps << ',';
                if (r->cost >= 0) csv << std::setprecision(12) << r->cost;
                csv << ',' << r->result.expanded_nodes << ','
                    << std::setprecision(12) << r->milliseconds << '\n';
            }
        }
    }

    std::cout << "\n=== SUMMARY ===\n"
              << "Loaded maps: " << map_count << '\n'
              << "Maps passed all path checks: " << maps_passed << '\n'
              << "CSV: test_results.csv\n";

    return (map_count > 0 && maps_passed == map_count) ? 0 : 2;
}
