#include "AStar.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>

namespace {

bool isWall(char c) { return c == '#'; }

double terrainCost(char c) {
    if (c >= '1' && c <= '9') return static_cast<double>(c - '0');
    return 1.0;  // '.', 'S', 'G'
}

void validateGrid(const std::vector<std::string>& grid) {
    if (grid.empty() || grid.front().empty()) {
        throw std::invalid_argument("grid must not be empty");
    }
    const std::size_t width = grid.front().size();
    for (const std::string& row : grid) {
        if (row.size() != width) {
            throw std::invalid_argument("grid rows must all have the same width");
        }
        for (char c : row) {
            const bool ok = c == '.' || c == '#' || c == 'S' || c == 'G' ||
                            (c >= '1' && c <= '9');
            if (!ok) {
                throw std::invalid_argument(
                    std::string("unknown grid character: ") + c);
            }
        }
    }
}

double heuristic(Point a, Point goal, bool allowDiagonal) {
    const double dr = std::abs(a.row - goal.row);
    const double dc = std::abs(a.col - goal.col);
    if (!allowDiagonal) return dr + dc;  // Manhattan
    // Octile: diagonal steps for the shared part, straight for the rest.
    const double diag = std::min(dr, dc);
    const double straight = std::max(dr, dc) - diag;
    return diag * std::sqrt(2.0) + straight;
}

}  // namespace

AStarResult findPath(const std::vector<std::string>& grid, Point start,
                     Point goal, bool allowDiagonal) {
    validateGrid(grid);
    const int rows = static_cast<int>(grid.size());
    const int cols = static_cast<int>(grid.front().size());

    auto inside = [&](Point p) {
        return p.row >= 0 && p.row < rows && p.col >= 0 && p.col < cols;
    };
    if (!inside(start)) throw std::invalid_argument("start is outside the grid");
    if (!inside(goal)) throw std::invalid_argument("goal is outside the grid");

    AStarResult result;
    if (isWall(grid[start.row][start.col]) ||
        isWall(grid[goal.row][goal.col])) {
        return result;  // no path through a wall
    }

    const double kInfinity = std::numeric_limits<double>::infinity();
    std::vector<std::vector<double>> gScore(rows,
                                            std::vector<double>(cols, kInfinity));
    std::vector<std::vector<Point>> cameFrom(
        rows, std::vector<Point>(cols, Point{-1, -1}));
    std::vector<std::vector<bool>> closed(rows, std::vector<bool>(cols, false));

    // Open set ordered by f = g + h (smallest first). Ties break towards
    // the smaller h, which tends to expand fewer cells.
    using Node = std::tuple<double, double, int, int>;  // f, h, row, col
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;

    gScore[start.row][start.col] = 0.0;
    const double h0 = heuristic(start, goal, allowDiagonal);
    open.emplace(h0, h0, start.row, start.col);

    static const int kStraight[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    static const int kDiagonal[4][2] = {{-1, -1}, {-1, 1}, {1, -1}, {1, 1}};

    while (!open.empty()) {
        const auto [f, h, row, col] = open.top();
        open.pop();
        (void)f;
        (void)h;
        if (closed[row][col]) continue;  // stale entry for an expanded cell
        closed[row][col] = true;
        ++result.visited;

        const Point current{row, col};
        if (current == goal) {
            result.found = true;
            result.cost = gScore[row][col];
            for (Point p = goal; p != Point{-1, -1};
                 p = cameFrom[p.row][p.col]) {
                result.path.push_back(p);
                if (p == start) break;
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        auto relax = [&](Point next, double stepCost) {
            const double tentative = gScore[row][col] + stepCost;
            if (tentative < gScore[next.row][next.col]) {
                gScore[next.row][next.col] = tentative;
                cameFrom[next.row][next.col] = current;
                const double hn = heuristic(next, goal, allowDiagonal);
                open.emplace(tentative + hn, hn, next.row, next.col);
            }
        };

        for (const auto& d : kStraight) {
            const Point next{row + d[0], col + d[1]};
            if (!inside(next) || isWall(grid[next.row][next.col])) continue;
            relax(next, terrainCost(grid[next.row][next.col]));
        }
        if (allowDiagonal) {
            for (const auto& d : kDiagonal) {
                const Point next{row + d[0], col + d[1]};
                if (!inside(next) || isWall(grid[next.row][next.col])) continue;
                // No corner cutting: both orthogonal neighbours that the
                // diagonal squeezes between must be free.
                if (isWall(grid[row + d[0]][col]) ||
                    isWall(grid[row][col + d[1]])) {
                    continue;
                }
                relax(next, std::sqrt(2.0) *
                                terrainCost(grid[next.row][next.col]));
            }
        }
    }

    return result;  // open set exhausted: goal is unreachable
}

AStarResult findPath(const std::vector<std::string>& grid, bool allowDiagonal) {
    validateGrid(grid);
    Point start{-1, -1};
    Point goal{-1, -1};
    for (int r = 0; r < static_cast<int>(grid.size()); ++r) {
        for (int c = 0; c < static_cast<int>(grid[r].size()); ++c) {
            if (grid[r][c] == 'S') {
                if (start.row != -1)
                    throw std::invalid_argument("grid has more than one 'S'");
                start = Point{r, c};
            } else if (grid[r][c] == 'G') {
                if (goal.row != -1)
                    throw std::invalid_argument("grid has more than one 'G'");
                goal = Point{r, c};
            }
        }
    }
    if (start.row == -1) throw std::invalid_argument("grid has no 'S' start");
    if (goal.row == -1) throw std::invalid_argument("grid has no 'G' goal");
    return findPath(grid, start, goal, allowDiagonal);
}
