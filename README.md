# C++ A* Pathfinding

A* (A-star) pathfinding on a grid, in C++17 with no external dependencies.
Beginner-to-medium level: a small reusable library (`src/AStar.h` /
`src/AStar.cc`), a command-line demo that prints the path through a maze,
and a test suite.

## Features

- Cheapest path between a start and a goal cell, or a clear "no path" result
- 4-directional movement (Manhattan heuristic) or optional 8-directional
  diagonal movement (octile heuristic, diagonal cost `sqrt(2)`)
- Diagonal steps cannot cut corners between two walls
- Weighted terrain: cells `1`-`9` cost that much to enter, so the search
  prefers a cheap detour over an expensive shortcut
- Reports path, total cost, and how many cells were expanded
- Input validation: empty/ragged grids, unknown characters, missing or
  duplicate `S`/`G`, and out-of-grid coordinates throw
  `std::invalid_argument` instead of crashing

## How it works

A* expands cells in order of `f = g + h`, where `g` is the known cost from
the start and `h` is an admissible estimate of the remaining cost
(Manhattan distance for 4-directional movement, octile distance when
diagonals are allowed). Because the heuristic never overestimates, the
first time the goal is expanded its path is optimal, while the heuristic
still steers the search towards the goal instead of exploring everywhere
like plain Dijkstra/BFS would. The open set is a binary heap
(`std::priority_queue`), so the search runs in `O(E log V)` time on a grid
of `V` cells.

## Grid format

One row per line, all rows the same width:

| Character | Meaning |
|---|---|
| `.` | free cell, cost 1 to enter |
| `#` | wall |
| `1`-`9` | free cell with that entry cost (weighted terrain) |
| `S` | start |
| `G` | goal |

## Build and run

Requires a C++17 compiler and CMake 3.16+.

```bash
cmake -S . -B build
cmake --build build

./build/astar                       # built-in demo maze
./build/astar examples/maze.txt     # your own grid file
./build/astar examples/maze.txt --diagonal
```

No CMake? Compile directly:

```bash
g++ -std=c++17 -O2 -Isrc src/main.cc src/AStar.cc -o astar
./astar
```

Exit codes: `0` path found, `1` no path, `2` usage/input error.

### Example output

```text
$ ./build/astar examples/maze.txt
S..#......
*#.#.####.
*#...#..#.
*#####.#..
*....#.#.#
*###.#.#.#
***#...#.#
.#*#####.#
.#*******G
Path found: 18 cells, cost 17.00, cells visited: 32
```

`*` marks the path from `S` to `G`.

## Tests

```bash
./build/astar_test
# or
ctest --test-dir build --output-on-failure
```

Covers: straight-line cost, optimal detour around a wall, unreachable
goal, start equals goal, diagonal vs 4-directional cost, no corner
cutting, weighted-terrain route choice, explicit start/goal, and
malformed-input errors. All 11 checks pass.

## Use as a library

```cpp
#include "AStar.h"

std::vector<std::string> grid = {
    "S..#.",
    ".#.#.",
    ".#..G",
};

AStarResult r = findPath(grid);            // S/G taken from the grid
// AStarResult r = findPath(grid, true);   // allow diagonal movement
// AStarResult r = findPath(grid, Point{0, 0}, Point{2, 4});

if (r.found) {
    // r.path: start..goal cells, r.cost: total cost, r.visited: expansions
}
```

## Project structure

```text
cpp-astar-pathfinding/
├── CMakeLists.txt
├── README.md
├── examples/
│   └── maze.txt
├── src/
│   ├── AStar.h      # public API: Point, AStarResult, findPath
│   ├── AStar.cc     # A* implementation
│   └── main.cc      # CLI demo
└── tests/
    └── astar_test.cc
```

## Limitations

- Grid worlds only: no continuous coordinates, navmeshes, or dynamic
  obstacles that move during the search
- The whole grid is held in memory; very large maps would want a
  hierarchical or jump-point approach
- Terrain costs are single digits (1-9); start/goal cells always cost 1
