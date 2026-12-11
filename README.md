# Maze-escape-solver-
Maze Escape Solver (Case Study 34) - C++17 version

Files
  maze_solver.hpp   BFS, iterative DFS, recursive backtracking, input validation, route checker, ASCII renderer
  test_maze.cpp     14 test cases -> prints results and writes test_results.csv
  benchmark.cpp     scaling / obstacle-density / visited-marking experiments -> writes benchmark_*.csv
  dump_maze.cpp     dumps one maze with BFS/DFS explored cells (data for the report figure)
  Makefile          make        builds both programs
                    make run    builds and runs the tests then the benchmark

Manual build
  g++ -std=c++17 -O2 test_maze.cpp -o test_maze && ./test_maze
  g++ -std=c++17 -O2 benchmark.cpp -o benchmark && ./benchmark

Notes
  - Backtracking is recursive (depth up to R*C); the benchmark skips it above 300x300. Use dfs() for larger grids.
  - Neighbour order is Up, Right, Down, Left, so results are deterministic.
  - Random mazes use std::mt19937 seeded with 34 (different from the Python version's generator, so
    individual route lengths differ slightly; the trends are the same).
