cmake_minimum_required(VERSION 3.16)
project(cpp-astar-pathfinding CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(astar_lib src/AStar.cc)
target_include_directories(astar_lib PUBLIC src)

add_executable(astar src/main.cc)
target_link_libraries(astar PRIVATE astar_lib)

enable_testing()
add_executable(astar_test tests/astar_test.cc)
target_link_libraries(astar_test PRIVATE astar_lib)
add_test(NAME astar_test COMMAND astar_test)
