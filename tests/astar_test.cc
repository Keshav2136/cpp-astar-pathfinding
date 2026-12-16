#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "AStar.h"

namespace {

int failures = 0;

void check(bool condition, const std::string& name) {
    if (condition) {
        std::cout << "PASS: " << name << '\n';
    } else {
        std::cout << "FAIL: " << name << '\n';
        ++failures;
    }
}

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

bool pathIsContiguous(const AStarResult& r, bool diagonal) {
    for (std::size_t i = 1; i < r.path.size(); ++i) {
        const int dr = std::abs(r.path[i].row - r.path[i - 1].row);
        const int dc = std::abs(r.path[i].col - r.path[i - 1].col);
        if (diagonal ? (dr > 1 || dc > 1 || dr + dc == 0) : (dr + dc != 1)) {
            return false;
        }
    }
    return true;
}

}  // namespace

int main() {
    // 1. Straight line on an open row.
    {
        const auto r = findPath({"S...G"});
        check(r.found && r.path.size() == 5 && near(r.cost, 4.0),
              "straight line cost and length");
    }

    // 2. Detour around a wall takes the shortest way round.
    {
        const auto r = findPath({
            "S#G",
            "...",
        });
        check(r.found && near(r.cost, 4.0) && pathIsContiguous(r, false),
              "detour around wall is optimal");
    }

    // 3. Goal walled off: no path.
    {
        const auto r = findPath({
            "S#G",
            ".##",
            "...",
        });
        check(!r.found && r.path.empty(), "unreachable goal reports no path");
    }

    // 4. Start equals goal.
    {
        const auto r = findPath({"..."}, Point{0, 1}, Point{0, 1});
        check(r.found && r.path.size() == 1 && near(r.cost, 0.0),
              "start equals goal");
    }

    // 5. Diagonal movement is shorter on an open grid.
    {
        const std::vector<std::string> grid = {
            "S..",
            "...",
            "..G",
        };
        const auto straight = findPath(grid, false);
        const auto diagonal = findPath(grid, true);
        check(near(straight.cost, 4.0), "4-directional cost on open 3x3");
        check(near(diagonal.cost, 2.0 * std::sqrt(2.0)) &&
                  diagonal.path.size() == 3 && pathIsContiguous(diagonal, true),
              "diagonal cost on open 3x3");
    }

    // 6. Diagonal steps may not cut corners between walls.
    {
        const auto r = findPath({
            "S#",
            "#G",
        }, true);
        check(!r.found, "diagonal does not cut corners");
    }

    // 7. Weighted terrain: cheap detour beats expensive shortcut.
    {
        const auto r = findPath({
            "S99G",
            "....",
        });
        // Direct: 9 + 9 + 1 = 19. Detour along row 1: 1+1+1+1+1 = 5.
        check(r.found && near(r.cost, 5.0), "weighted terrain prefers cheap route");
    }

    // 8. Explicit start/goal overload, no S/G in grid.
    {
        const auto r = findPath({"...", ".#.", "..."}, Point{0, 0}, Point{2, 2});
        check(r.found && near(r.cost, 4.0), "explicit start and goal");
    }

    // 9. Malformed input throws instead of crashing.
    {
        bool threw = false;
        try {
            findPath({"S..", ".G"});  // ragged rows
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, "ragged grid throws");

        threw = false;
        try {
            findPath({"S..", "..."});  // no goal
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, "missing goal throws");
    }

    if (failures == 0) {
        std::cout << "All tests passed.\n";
        return 0;
    }
    std::cout << failures << " test(s) failed.\n";
    return 1;
}
