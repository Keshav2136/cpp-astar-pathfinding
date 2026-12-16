#pragma once

#include <string>
#include <vector>

// A* pathfinding on a rectangular grid.
//
// Grid characters:
//   '.'  free cell, cost 1 to enter
//   '#'  wall, cannot be entered
//   '1'..'9'  free cell with that cost to enter (weighted terrain)
//   'S'  start (free, cost 1)
//   'G'  goal  (free, cost 1)
//
// Coordinates are (row, col), both zero-based, row increasing downwards.

struct Point {
    int row = 0;
    int col = 0;

    bool operator==(const Point& other) const {
        return row == other.row && col == other.col;
    }
    bool operator!=(const Point& other) const { return !(*this == other); }
};

struct AStarResult {
    bool found = false;
    std::vector<Point> path;  // start .. goal, inclusive; empty if not found
    double cost = 0.0;        // total movement cost; 0 if not found
    int visited = 0;          // number of cells expanded from the open set
};

// Find the cheapest path from start to goal.
// With allowDiagonal = false movement is 4-directional (up/down/left/right)
// and the heuristic is Manhattan distance. With true, diagonal moves are
// allowed at sqrt(2) * terrain cost, the heuristic is octile distance, and
// a diagonal step may not cut the corner between two walls.
// Throws std::invalid_argument on an empty or ragged grid, unknown grid
// characters, or start/goal outside the grid.
AStarResult findPath(const std::vector<std::string>& grid, Point start,
                     Point goal, bool allowDiagonal = false);

// Same, taking start and goal from the 'S' and 'G' cells in the grid.
// Throws std::invalid_argument if there is not exactly one of each.
AStarResult findPath(const std::vector<std::string>& grid,
                     bool allowDiagonal = false);
