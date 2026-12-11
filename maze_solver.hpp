// Maze Escape Solver - Case Study No. 34 (BFS, DFS & Backtracking) - C++17
// Grid: vector<string>; '0' or '.' = open, '1' or '#' = blocked. 4-connected moves, unit cost.
// Neighbour order is fixed: Up, Right, Down, Left (deterministic tie handling).
#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace maze {

using Cell = std::pair<int, int>;  // (row, col)

struct InvalidMazeError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

struct Result {
    std::string name;
    bool found = false;
    std::vector<Cell> path;      // start -> exit when found
    std::vector<Cell> explored;  // expansion order
    long long expanded = 0;      // cells expanded (machine independent work measure)
    long long max_aux = 0;       // peak queue size / stack size / recursion depth
    int length() const { return found ? static_cast<int>(path.size()) - 1 : -1; }
};

class Grid {
public:
    int R = 0, C = 0;
    std::vector<char> blocked;  // row-major, 1 = wall

    // Parse and validate rows. Throws InvalidMazeError on bad input.
    explicit Grid(const std::vector<std::string>& rows) {
        if (rows.empty()) throw InvalidMazeError("maze is empty");
        if (rows[0].empty()) throw InvalidMazeError("maze has zero columns");
        R = static_cast<int>(rows.size());
        C = static_cast<int>(rows[0].size());
        blocked.assign(static_cast<size_t>(R) * C, 0);
        for (int r = 0; r < R; ++r) {
            if (static_cast<int>(rows[r].size()) != C) throw InvalidMazeError("maze is not rectangular");
            for (int c = 0; c < C; ++c) {
                char ch = rows[r][c];
                if (ch == '0' || ch == '.' || ch == ' ') blocked[idx(r, c)] = 0;
                else if (ch == '1' || ch == '#') blocked[idx(r, c)] = 1;
                else throw InvalidMazeError(std::string("illegal cell symbol '") + ch + "'");
            }
        }
    }
    // Build directly from a 0/1 matrix (used by the benchmark).
    Grid(int rows, int cols, std::vector<char> cells) : R(rows), C(cols), blocked(std::move(cells)) {}

    size_t idx(int r, int c) const { return static_cast<size_t>(r) * C + c; }
    bool in_bounds(int r, int c) const { return r >= 0 && r < R && c >= 0 && c < C; }
    bool open(int r, int c) const { return in_bounds(r, c) && !blocked[idx(r, c)]; }

    void validate(Cell s, Cell e) const {
        auto check = [&](const char* label, Cell p) {
            if (!in_bounds(p.first, p.second))
                throw InvalidMazeError(std::string(label) + " is outside the grid");
            if (blocked[idx(p.first, p.second)])
                throw InvalidMazeError(std::string(label) + " is a blocked cell");
        };
        check("start", s);
        check("exit", e);
    }
};

inline constexpr int DR[4] = {-1, 0, 1, 0};
inline constexpr int DC[4] = {0, 1, 0, -1};

inline std::vector<Cell> rebuild(const Grid& g, const std::vector<int>& parent, Cell s, Cell e) {
    std::vector<Cell> path;
    int cur = static_cast<int>(g.idx(e.first, e.second));
    while (cur != -1) {
        path.emplace_back(cur / g.C, cur % g.C);
        cur = parent[cur];
    }
    std::reverse(path.begin(), path.end());
    (void)s;
    return path;
}

// ---------------------------------------------------------------- 1. BFS
// Shortest route in an unweighted grid. Cells are marked when ENQUEUED.
inline Result bfs(const Grid& g, Cell s, Cell e, bool record_explored = true) {
    g.validate(s, e);
    Result res; res.name = "BFS";
    std::vector<int> parent(g.blocked.size(), -2);  // -2 = unseen, -1 = root
    std::queue<int> q;
    int si = static_cast<int>(g.idx(s.first, s.second));
    parent[si] = -1; q.push(si);
    res.max_aux = 1;
    while (!q.empty()) {
        int cur = q.front(); q.pop();
        int r = cur / g.C, c = cur % g.C;
        ++res.expanded;
        if (record_explored) res.explored.emplace_back(r, c);
        if (r == e.first && c == e.second) {
            res.found = true; res.path = rebuild(g, parent, s, e); return res;
        }
        for (int d = 0; d < 4; ++d) {
            int nr = r + DR[d], nc = c + DC[d];
            if (!g.open(nr, nc)) continue;
            int ni = static_cast<int>(g.idx(nr, nc));
            if (parent[ni] == -2) { parent[ni] = cur; q.push(ni); }
        }
        res.max_aux = std::max<long long>(res.max_aux, static_cast<long long>(q.size()));
    }
    return res;
}

// ---------------------------------------------------------------- 2. DFS
// Iterative DFS with an explicit stack: finds *a* route, not necessarily shortest.
inline Result dfs(const Grid& g, Cell s, Cell e, bool record_explored = true) {
    g.validate(s, e);
    Result res; res.name = "DFS";
    std::vector<int> parent(g.blocked.size(), -2);
    std::vector<char> visited(g.blocked.size(), 0);
    std::vector<int> stack;
    int si = static_cast<int>(g.idx(s.first, s.second));
    parent[si] = -1; stack.push_back(si);
    res.max_aux = 1;
    while (!stack.empty()) {
        int cur = stack.back(); stack.pop_back();
        if (visited[cur]) continue;
        visited[cur] = 1;
        int r = cur / g.C, c = cur % g.C;
        ++res.expanded;
        if (record_explored) res.explored.emplace_back(r, c);
        if (r == e.first && c == e.second) {
            res.found = true; res.path = rebuild(g, parent, s, e); return res;
        }
        for (int d = 3; d >= 0; --d) {  // reverse push => Up is popped first
            int nr = r + DR[d], nc = c + DC[d];
            if (!g.open(nr, nc)) continue;
            int ni = static_cast<int>(g.idx(nr, nc));
            if (!visited[ni]) { parent[ni] = cur; stack.push_back(ni); }  // last writer wins
        }
        res.max_aux = std::max<long long>(res.max_aux, static_cast<long long>(stack.size()));
    }
    return res;
}

// ---------------------------------------------------------------- 3. Backtracking
// Recursive: extend path, recurse, pop on dead end.
//   visited_marks = true  : cells stay marked after backtracking  -> O(RC)
//   visited_marks = false : cells are un-marked (simple-path enumeration) -> exponential
namespace detail {
struct BT {
    const Grid& g; Cell e; bool keep_marks; bool record;
    std::vector<char> seen; std::vector<Cell> path; Result& res;
    BT(const Grid& g_, Cell e_, bool km, bool rec, Result& r)
        : g(g_), e(e_), keep_marks(km), record(rec), seen(g_.blocked.size(), 0), res(r) {}
    bool go(int r, int c) {
        seen[g.idx(r, c)] = 1;
        path.emplace_back(r, c);
        ++res.expanded;
        if (record) res.explored.emplace_back(r, c);
        res.max_aux = std::max<long long>(res.max_aux, static_cast<long long>(path.size()));
        if (r == e.first && c == e.second) return true;
        for (int d = 0; d < 4; ++d) {
            int nr = r + DR[d], nc = c + DC[d];
            if (g.open(nr, nc) && !seen[g.idx(nr, nc)] && go(nr, nc)) return true;
        }
        path.pop_back();                          // backtrack: undo the path entry
        if (!keep_marks) seen[g.idx(r, c)] = 0;   // ...and (only in the exponential variant) the mark
        return false;
    }
};
}  // namespace detail

// NOTE: recursion depth can reach R*C. Fine up to ~300x300 with an 8 MB stack;
// for much larger grids use dfs() (explicit stack) instead.
inline Result backtracking(const Grid& g, Cell s, Cell e, bool visited_marks = true,
                           bool record_explored = true) {
    g.validate(s, e);
    Result res; res.name = visited_marks ? "Backtracking" : "Backtracking (no visited)";
    detail::BT bt(g, e, visited_marks, record_explored, res);
    if (bt.go(s.first, s.second)) { res.found = true; res.path = bt.path; }
    return res;
}

// ---------------------------------------------------------------- helpers
inline bool is_valid_route(const Grid& g, const Result& r, Cell s, Cell e) {
    if (!r.found || r.path.front() != s || r.path.back() != e) return false;
    std::vector<char> used(g.blocked.size(), 0);
    for (size_t i = 0; i < r.path.size(); ++i) {
        auto [a, b] = r.path[i];
        if (!g.open(a, b) || used[g.idx(a, b)]) return false;
        used[g.idx(a, b)] = 1;
        if (i > 0) {
            auto [pa, pb] = r.path[i - 1];
            if (std::abs(a - pa) + std::abs(b - pb) != 1) return false;
        }
    }
    return true;
}

// ASCII drawing: # wall, S start, E exit, * route, + explored but not on route.
inline std::string render(const Grid& g, Cell s, Cell e, const Result* r = nullptr) {
    std::vector<std::string> rows(g.R, std::string(g.C, '.'));
    for (int i = 0; i < g.R; ++i)
        for (int j = 0; j < g.C; ++j)
            if (g.blocked[g.idx(i, j)]) rows[i][j] = '#';
    if (r) {
        for (auto [a, b] : r->explored) rows[a][b] = '+';
        if (r->found) for (auto [a, b] : r->path) rows[a][b] = '*';
    }
    rows[s.first][s.second] = 'S';
    rows[e.first][e.second] = 'E';
    std::string out;
    for (auto& row : rows) out += row + "\n";
    return out;
}

}  // namespace maze
