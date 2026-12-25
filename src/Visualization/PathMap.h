#pragma once
#include "../Algorithms/Pathfinding.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

// Call after validation, outside the timed search. Never modify the input map.
inline bool save_path_map(const GridMap& map, const SearchResult& result,
                          const std::string& algorithm, bool valid) {
    namespace fs = std::filesystem;
    const fs::path directory = "results";
    std::error_code error;
    fs::create_directories(directory, error);
    if (error) return false;

    // Keep file names portable and escape labels for SVG text.
    const std::string tag = algorithm == "A*" ? "AStar" : algorithm;
    const auto file = directory / (map.name + "_" + tag + ".svg");
    std::ofstream out(file);
    if (!out) return false;

    auto escape = [](const std::string& text) {
        std::string escaped;
        for (char ch : text) {
            if (ch == '&') escaped += "&amp;";
            else if (ch == '<') escaped += "&lt;";
            else if (ch == '>') escaped += "&gt;";
            else escaped += ch;
        }
        return escaped;
    };

    const int cell = 56;
    const int width = std::max(600, map.cols * cell + 64);
    const int height = 158 + map.rows * cell;
    const int left = (width - map.cols * cell) / 2;
    const int top = 95;
    auto x = [=](int col) { return left + col * cell + cell / 2; };
    auto y = [=](int row) { return top + row * cell + cell / 2; };

    const bool draw = valid && result.found && !result.path.empty();
    std::ostringstream summary;
    if (draw) {
        double cost = 0;
        for (std::size_t i = 1; i < result.path.size(); ++i) {
            const Point p = result.path[i];
            cost += map.enter_cost[p.r][p.c];
        }
        summary << result.path.size() - 1 << " moves     /     cost " << cost;
    } else {
        summary << (valid ? "Unreachable" : "Invalid result");
    }
    summary << "     /     " << result.expanded_nodes << " expanded";

    out << "<svg xmlns='http://www.w3.org/2000/svg' width='" << width
        << "' height='" << height << "' viewBox='0 0 " << width << " " << height
        << "' font-family='Arial, sans-serif' fill='#16334a'>\n"
        << "<rect width='100%' height='100%' fill='#fafbfc'/>\n"
        << "<text x='32' y='38' font-size='23' font-weight='bold'>"
        << escape(algorithm) << "  /  " << escape(map.name) << "</text>\n"
        << "<text x='32' y='68' font-size='16'>" << summary.str() << "</text>\n";

    // Keep entry costs visible in the upper-left corner, away from the route.
    for (int r = 0; r < map.rows; ++r) {
        for (int c = 0; c < map.cols; ++c) {
            const double cost = map.enter_cost[r][c];
            const char* fill = "#e5edf3";
            if (map.blocked[r][c]) fill = "#26394b";
            else if (cost >= 5) fill = "#f6b47c";
            else if (cost > 1) fill = "#fce2ac";
            else if (cost < 1) fill = "#c5eedf";
            out << "<rect x='" << x(c)-27 << "' y='" << y(r)-27
                << "' width='54' height='54' rx='4' fill='" << fill << "'/>\n";
            if (!map.blocked[r][c])
                out << "<text x='" << x(c)-23 << "' y='" << y(r)-13
                    << "' font-size='12'>" << cost << "</text>\n";
        }
    }

    // SVG uses (x, y), while the grid uses (row, column).
    if (draw && result.path.size() > 1) {
        out << "<polyline fill='none' stroke='#1556cf' stroke-width='6' "
               "stroke-linejoin='round' points='";
        for (Point p : result.path) out << x(p.c) << "," << y(p.r) << " ";
        out << "'/>\n";
    }
    auto marker = [&](Point p, const char* label, const char* color) {
        out << "<circle cx='" << x(p.c) << "' cy='" << y(p.r)
            << "' r='15' fill='" << color << "'/>\n"
            << "<text x='" << x(p.c) << "' y='" << y(p.r)+5
            << "' text-anchor='middle' font-size='14' fill='white' "
               "font-weight='bold'>" << label << "</text>\n";
    };
    if (map.start == map.goal) marker(map.start, "S/G", "#6046ab");
    else {
        marker(map.start, "S", "#00755c");
        marker(map.goal, "G", "#b73543");
    }
    out << "<text x='32' y='" << height-25 << "' font-size='14'>"
           "S = start     G = goal     Blue = route     Dark = wall     Numbers = entry costs"
           "</text>\n</svg>\n";
    out.close();
    return out.good();
}
