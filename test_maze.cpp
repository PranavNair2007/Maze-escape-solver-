// 14 test cases for the Maze Escape Solver.  Build: g++ -std=c++17 -O2 test_maze.cpp -o test_maze
#include <fstream>
#include <iostream>
#include <sstream>
#include "maze_solver.hpp"
using namespace maze;

enum Kind { LEN, NOROUTE, INVALID };
struct Case {
    const char* id; const char* desc; std::vector<std::string> rows; Cell s, e; Kind kind; int expected; const char* how;
};
static std::vector<std::string> open_grid(int r, int c) { return std::vector<std::string>(r, std::string(c, '0')); }

int main() {
    std::vector<Case> cases = {
        {"T01", "Start equals exit", {"000", "010", "000"}, {0,0}, {0,0}, LEN, 0, "Zero moves by definition"},
        {"T02", "Single-cell maze", {"0"}, {0,0}, {0,0}, LEN, 0, "Smallest legal grid"},
        {"T03", "Straight corridor 1x6", {"000000"}, {0,0}, {0,5}, LEN, 5, "Only one route; 5 moves"},
        {"T04", "Open 5x5, opposite corners", open_grid(5,5), {0,0}, {4,4}, LEN, 8, "Manhattan distance 4+4"},
        {"T05", "Multiple routes (2 around a block)", {"000","010","000"}, {0,0}, {2,2}, LEN, 4, "Both ways round are 4 moves"},
        {"T06", "No route: full wall column", {"00100","00100","00100"}, {0,0}, {0,4}, NOROUTE, 0, "Column 2 fully blocked"},
        {"T07", "No route: exit enclosed", {"00000","01110","01010","01110","00000"}, {0,0}, {2,2}, NOROUTE, 0, "Exit walled in"},
        {"T08", "Boundary: corners, zig-zag corridor", {"00000","11110","00000","01111","00000"}, {0,0}, {4,4}, LEN, 16, "4+2+4+2+4 counted by hand"},
        {"T09", "Start cell is blocked", {"100","000"}, {0,0}, {1,2}, INVALID, 0, "Input validation"},
        {"T10", "Exit outside the grid", {"000","000"}, {0,0}, {5,5}, INVALID, 0, "Input validation"},
        {"T11", "Non-rectangular input", {"000","00"}, {0,0}, {0,2}, INVALID, 0, "Input validation"},
        {"T12", "Loop (cycle), exit unreachable", {"11111","10001","10101","10001","11110"}, {1,1}, {4,4}, NOROUTE, 0, "Visited set must stop looping"},
        {"T13", "DFS detour: open 7x7, exit adjacent", open_grid(7,7), {3,3}, {3,4}, LEN, 1, "BFS=1, DFS wanders"},
        {"T14", "Long winding single route", {"000000","111110","000000","011111","000000"}, {0,0}, {4,5}, LEN, 19, "5+2+5+2+5"},
    };
    std::ofstream csv("test_results.csv");
    csv << "ID,Test case,Expected shortest,BFS len,DFS len,Backtrack len,Expanded B/D/K,Result,How verified\n";
    int failures = 0;
    auto fmt = [](const Result& r) { return r.found ? std::to_string(r.length()) : std::string("none"); };
    for (auto& c : cases) {
        bool ok = false; std::string exp, b = "-", d = "-", k = "-", ex = "-";
        try {
            Grid g(c.rows);
            Result rb = bfs(g, c.s, c.e), rd = dfs(g, c.s, c.e), rk = backtracking(g, c.s, c.e);
            if (c.kind == INVALID) { ok = false; exp = "INVALID"; }
            else if (c.kind == NOROUTE) { ok = !rb.found && !rd.found && !rk.found; exp = "NO ROUTE"; }
            else {
                exp = std::to_string(c.expected);
                ok = rb.length() == c.expected && is_valid_route(g, rb, c.s, c.e) &&
                     is_valid_route(g, rd, c.s, c.e) && is_valid_route(g, rk, c.s, c.e) &&
                     rd.length() >= c.expected && rk.length() >= c.expected;
            }
            b = fmt(rb); d = fmt(rd); k = fmt(rk);
            ex = std::to_string(rb.expanded) + "/" + std::to_string(rd.expanded) + "/" + std::to_string(rk.expanded);
        } catch (const InvalidMazeError&) {
            ok = (c.kind == INVALID); exp = "INVALID";
        }
        failures += !ok;
        std::cout << c.id << " | " << c.desc << " | expected " << exp << " | BFS " << b << " DFS " << d
                  << " BT " << k << " | expanded " << ex << " | " << (ok ? "PASS" : "FAIL") << "\n";
        csv << c.id << ",\"" << c.desc << "\"," << exp << "," << b << "," << d << "," << k << "," << ex << ","
            << (ok ? "PASS" : "FAIL") << ",\"" << c.how << "\"\n";
    }
    std::cout << "\n" << (cases.size() - failures) << "/" << cases.size() << " passed\n";

    // Draw the explored path for one case (task 1: "draw the explored path")
    Grid g(cases[12].rows);
    Result b13 = bfs(g, {3,3}, {3,4}), d13 = dfs(g, {3,3}, {3,4});
    std::cout << "\nT13 explored-path drawing (BFS):\n" << render(g, {3,3}, {3,4}, &b13)
              << "\nT13 explored-path drawing (DFS):\n" << render(g, {3,3}, {3,4}, &d13);
    return failures;
}
