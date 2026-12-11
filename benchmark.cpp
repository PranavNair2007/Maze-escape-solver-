// Benchmarks for BFS / DFS / Backtracking.  Build: g++ -std=c++17 -O2 benchmark.cpp -o benchmark
// Writes benchmark_scaling.csv, benchmark_density.csv, benchmark_no_visited.csv
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <random>
#include "maze_solver.hpp"
using namespace maze;
using Clock = std::chrono::steady_clock;

static std::mt19937 rng(34);

static Grid random_grid(int n, double p) {
    std::bernoulli_distribution blocked(p);
    std::vector<char> cells(static_cast<size_t>(n) * n);
    for (auto& c : cells) c = blocked(rng) ? 1 : 0;
    cells[0] = 0; cells[cells.size() - 1] = 0;  // start and exit forced open
    return Grid(n, n, std::move(cells));
}

template <class F>
static double best_ms(F&& f, int reps = 5) {
    double best = 1e18;
    for (int i = 0; i < reps; ++i) {
        auto t = Clock::now(); f();
        double ms = std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        best = std::min(best, ms);
    }
    return best;
}

int main() {
    // ---------- Experiment A: scaling with grid size (20% obstacles, 8 solvable mazes per size)
    {
        std::ofstream out("benchmark_scaling.csv");
        out << "N,R*C,BFS ms,DFS ms,Backtrack ms,BFS expanded,DFS expanded,BT expanded,BFS path,DFS path,BFS max queue,DFS max stack\n";
        std::cout << "A: scaling (20% walls)\n";
        for (int n : {10, 25, 50, 100, 150, 200, 300, 500, 1000}) {
            bool do_bt = n <= 300;  // recursion depth can reach R*C; skip very large grids
            double tb = 0, td = 0, tk = 0, bx = 0, dx = 0, kx = 0, bl = 0, dl = 0, bq = 0, ds = 0;
            int trials = 0;
            while (trials < 8) {
                Grid g = random_grid(n, 0.20); Cell s{0, 0}, e{n - 1, n - 1};
                Result rb = bfs(g, s, e, false);
                if (!rb.found) continue;
                ++trials;
                Result rd = dfs(g, s, e, false);
                if (!is_valid_route(g, rb, s, e) || !is_valid_route(g, rd, s, e) || rd.length() < rb.length()) {
                    std::cerr << "VALIDATION FAILED\n"; return 1;
                }
                tb += best_ms([&] { bfs(g, s, e, false); });
                td += best_ms([&] { dfs(g, s, e, false); });
                bx += rb.expanded; dx += rd.expanded; bl += rb.length(); dl += rd.length();
                bq += rb.max_aux; ds += rd.max_aux;
                if (do_bt) {
                    Result rk = backtracking(g, s, e, true, false);
                    if (!is_valid_route(g, rk, s, e)) { std::cerr << "BT VALIDATION FAILED\n"; return 1; }
                    tk += best_ms([&] { backtracking(g, s, e, true, false); });
                    kx += rk.expanded;
                }
            }
            double t = trials;
            out << n << "," << n * n << "," << tb / t << "," << td / t << "," << (do_bt ? tk / t : -1) << ","
                << bx / t << "," << dx / t << "," << (do_bt ? kx / t : -1) << "," << bl / t << "," << dl / t << ","
                << bq / t << "," << ds / t << "\n";
            std::printf("N=%4d  BFS %8.3f ms  DFS %8.3f ms  BT %8.3f ms | route BFS %.0f DFS %.0f\n",
                        n, tb / t, td / t, do_bt ? tk / t : -1.0, bl / t, dl / t);
        }
    }
    // ---------- Experiment B: obstacle density at N = 100, 40 mazes each
    {
        std::ofstream out("benchmark_density.csv");
        out << "Obstacle density,% solvable,BFS path,DFS path,DFS/BFS ratio,BFS expanded,DFS expanded\n";
        std::cout << "\nB: density (N=100)\n";
        for (double p : {0.0, 0.10, 0.20, 0.30, 0.40, 0.50}) {
            int solv = 0; double bl = 0, dl = 0, bx = 0, dx = 0;
            for (int k = 0; k < 40; ++k) {
                Grid g = random_grid(100, p); Cell s{0, 0}, e{99, 99};
                Result rb = bfs(g, s, e, false), rd = dfs(g, s, e, false);
                if (rb.found) { ++solv; bl += rb.length(); dl += rd.length(); bx += rb.expanded; dx += rd.expanded; }
            }
            if (solv) {
                out << p << "," << solv / 40.0 * 100 << "," << bl / solv << "," << dl / solv << "," << dl / bl << ","
                    << bx / solv << "," << dx / solv << "\n";
                std::printf("p=%.2f solvable %5.1f%%  BFS %.1f  DFS %.1f  ratio %.2f\n", p, solv * 2.5, bl / solv, dl / solv, dl / bl);
            } else {
                out << p << ",0,,,,,\n";
                std::printf("p=%.2f solvable   0.0%%\n", p);
            }
        }
    }
    // ---------- Experiment C: backtracking with and without visited marks (exit unreachable)
    {
        std::ofstream out("benchmark_no_visited.csv");
        out << "N,Cells visited (no visited-mark),ms,Cells visited (with visited-mark),ms (with)\n";
        std::cout << "\nC: visited handling (unreachable exit)\n";
        for (int n = 2; n <= 7; ++n) {  // 7x7 is ~2.4e11 visits in the worst case, so cap at 6 below
            if (n == 7) break;
            std::vector<std::string> rows(n, std::string(n, '0') + "10");  // wall column, then exit column
            Grid g(rows); Cell s{0, 0}, e{0, n + 1};
            auto t0 = Clock::now(); Result r1 = backtracking(g, s, e, false, false);
            double ms1 = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
            auto t1 = Clock::now(); Result r2 = backtracking(g, s, e, true, false);
            double ms2 = std::chrono::duration<double, std::milli>(Clock::now() - t1).count();
            out << n << "," << r1.expanded << "," << ms1 << "," << r2.expanded << "," << ms2 << "\n";
            std::printf("N=%d  no-visited: %lld cells %.3f ms | with visited: %lld cells %.4f ms\n", n, r1.expanded, ms1, r2.expanded, ms2);
        }
    }
    return 0;
}
