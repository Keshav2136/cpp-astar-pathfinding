#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "AStar.h"

// Usage: astar [grid-file] [--diagonal]
// Without a file, runs on a built-in demo maze. The grid file holds one
// row per line using '.', '#', '1'-'9', 'S' and 'G' (see examples/maze.txt).
// Exit code: 0 = path found, 1 = no path, 2 = usage / input error.

namespace {

std::vector<std::string> demoGrid() {
    return {
        "S..#......",
        ".#.#.####.",
        ".#...#..#.",
        ".#####.#..",
        ".....#.#.#",
        ".###.#.#.#",
        "...#...#.#",
        ".#.#####.#",
        ".#.......G",
    };
}

void printGrid(const std::vector<std::string>& grid, const AStarResult& result) {
    std::vector<std::string> shown = grid;
    for (const Point& p : result.path) {
        char& cell = shown[p.row][p.col];
        if (cell != 'S' && cell != 'G') cell = '*';
    }
    for (const std::string& row : shown) std::cout << row << '\n';
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string file;
    bool diagonal = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--diagonal" || arg == "-d") {
            diagonal = true;
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: astar [grid-file] [--diagonal]\n";
            return 0;
        } else if (file.empty()) {
            file = arg;
        } else {
            std::cerr << "Usage: astar [grid-file] [--diagonal]\n";
            return 2;
        }
    }

    std::vector<std::string> grid;
    if (file.empty()) {
        grid = demoGrid();
    } else {
        std::ifstream in(file);
        if (!in) {
            std::cerr << "Cannot open grid file: " << file << '\n';
            return 2;
        }
        std::string line;
        while (std::getline(in, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (!line.empty()) grid.push_back(line);
        }
    }

    AStarResult result;
    try {
        result = findPath(grid, diagonal);
    } catch (const std::invalid_argument& e) {
        std::cerr << "Invalid grid: " << e.what() << '\n';
        return 2;
    }

    printGrid(grid, result);
    if (!result.found) {
        std::cout << "No path found. Cells visited: " << result.visited << '\n';
        return 1;
    }
    std::cout << "Path found: " << result.path.size() << " cells, cost "
              << std::fixed << std::setprecision(2) << result.cost
              << ", cells visited: " << result.visited
              << (diagonal ? " (diagonal movement on)" : "") << '\n';
    return 0;
}
