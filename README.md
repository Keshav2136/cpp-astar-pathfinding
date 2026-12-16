# C++ A* Pathfinding

![C++](https://img.shields.io/badge/C%2B%2B-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)

An implementation of the A* (A-star) search algorithm in C++ for finding the shortest path between two points on a grid, using a heuristic to guide the search efficiently toward the goal.

## 🛠️ Tech Stack
- C++17
- CMake (if included in the archive)
- STL data structures (priority queue, unordered maps/sets)

## 📦 Project Archive
The full source code is provided in `cpp-astar-pathfinding.zip` in this repository. Download and unzip it to explore or run the project.

## 🚀 Getting Started

### Prerequisites
- C++17 compiler (GCC or Clang)
- CMake 3.5 or newer (if the archive includes `CMakeLists.txt`)

### 1. Unzip the project
```bash
unzip cpp-astar-pathfinding.zip
cd cpp-astar-pathfinding
```
If the extracted folder has a different name, `cd` into that folder.

### 2. Build with CMake
```bash
cmake -S . -B build
cmake --build build -j
```
If there is no `CMakeLists.txt`, compile the sources directly, for example:

```bash
g++ -std=c++17 -O2 -o astar src/*.cpp
```
Adjust the source paths to match the archive layout.

### 3. Run tests (if included)
```bash
ctest --test-dir build
```

### 4. Run the application
```bash
./build/cpp-astar-pathfinding
```
If the executable has a different name, run the binary produced in the `build` folder (or `./astar` if you compiled it directly). This is a console application, so it does not open a network port.

## 🧭 How A* Works
A* explores nodes in order of `f(n) = g(n) + h(n)`, where `g(n)` is the cost from the start to node `n` and `h(n)` is a heuristic estimate (such as Manhattan distance on a grid) from `n` to the goal. With an admissible heuristic, the first path found to the goal is optimal.

## 👤 Author
**Keshav Sharma** — Software Engineer
- GitHub: https://github.com/Keshav2136
- Portfolio: https://developer.fluxiondynamic.com
- LinkedIn: https://www.linkedin.com/in/keshav2136
