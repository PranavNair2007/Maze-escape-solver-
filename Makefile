CXX      = g++
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra

all: test_maze benchmark

test_maze: test_maze.cpp maze_solver.hpp
	$(CXX) $(CXXFLAGS) test_maze.cpp -o test_maze

benchmark: benchmark.cpp maze_solver.hpp
	$(CXX) $(CXXFLAGS) benchmark.cpp -o benchmark

run: all
	./test_maze && ./benchmark

clean:
	rm -f test_maze benchmark *.csv

dump_maze: dump_maze.cpp maze_solver.hpp
	$(CXX) $(CXXFLAGS) dump_maze.cpp -o dump_maze
