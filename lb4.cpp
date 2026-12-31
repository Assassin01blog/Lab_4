// ============================================================
// Р4: --mode base|adv|bench, в adv — Dijkstra (heap.h)
// Сборка: g++ -O2 -std=c++17 -o solution main.cpp
//
//   solution input.txt output.txt [--mode base|adv|bench]
//                                 [--draw f.bmp] [--time]
//   solution --anim input.txt [--mode base|adv]
//                             [--anim-dir d] [--anim-fps N] [--anim-sec N]
//   solution --gen W H seed loops ORDER out.txt
//
// Режимы:
//   base  (по умолчанию) — DFS + BFS → 2 строки (check.py)
//   adv                  — DFS + BFS + DIJ → 3 строки + BMP + замеры
//   bench                — только замеры, в output ничего
// ============================================================
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <queue>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "heap.h"

using namespace std;
namespace fs = std::filesystem;

// ============================================================
// Общие структуры
// ============================================================
struct Result {
    bool found = false;
    long long len = 0;
    long long cost = 0;
    long long visited = 0;
    vector<char> path;
};

struct PQItem { long long f; int v; };
struct BetterPQ {
    // MaxHeap.top() = «худший» (max по less_).
    // «a лучше b» = a.f > b.f ⇒ top() = минимальный f (для Дейкстры).
    bool operator()(const PQItem& a, const PQItem& b) const { return a.f > b.f; }
};

struct Cell { int code; int cost; };

// ============================================================
// Утилиты
// ============================================================
static bool isSpaceChar(char ch) { return isspace((unsigned char)ch) != 0; }

static vector<string> splitTokens(const string& s) {
    vector<string> res; string cur;
    for (char ch : s) {
        if (isSpaceChar(ch)) { if (!cur.empty()) { res.push_back(cur); cur.clear(); } }
        else cur.push_back(ch);
    }
    if (!cur.empty()) res.push_back(cur);
    return res;
}

static bool parseInteger(const string& s, int& value) {
    if (s.empty()) return false;
    size_t pos = 0;
    try { int v = stoi(s, &pos, 10); if (pos != s.size()) return false; value = v; return true; }
    catch (...) { return false; }
}

static bool validOrder(const string& s) {
    if (s.size() != 4) return false;
    bool seen[256] = {};
    for (char ch : s) {
        if (ch != 'U' && ch != 'D' && ch != 'L' && ch != 'R') return false;
        if (seen[(unsigned char)ch]) return false;
        seen[(unsigned char)ch] = true;
    }
    return true;
}

static void step(char d, int r, int c, int& nr, int& nc) {
    nr = r; nc = c;
    if (d == 'U') --nr; else if (d == 'D') ++nr;
    else if (d == 'L') --nc; else if (d == 'R') ++nc;
}

static bool insideFree(const vector<vector<int>>& g, int H, int W, int r, int c) {
    return r >= 0 && r < H && c >= 0 && c < W && g[r][c] != 4;
}

static bool parseCell(const string& tok, Cell& out) {
    size_t colon = tok.find(':');
    if (colon == string::npos) {
        int v;
        if (!parseInteger(tok, v)) return false;
        out.code = v; out.cost = 1;
    } else {
        int c, w;
        if (!parseInteger(tok.substr(0, colon), c)) return false;
        if (!parseInteger(tok.substr(colon + 1), w)) return false;
        if (w <= 0) return false;
        out.code = c; out.cost = w;
    }
    if (out.code != 2 && out.code != 4 && out.code != 9 && out.code != 10) return false;
    return true;
}

// ============================================================
// BMP-хелперы
// ============================================================
static void write16(ofstream& f, uint16_t v) { f.put((char)(v & 0xFF)); f.put((char)((v >> 8) & 0xFF)); }
static void write32(ofstream& f, uint32_t v) {
    f.put((char)(v & 0xFF)); f.put((char)((v >> 8) & 0xFF));
    f.put((char)((v >> 16) & 0xFF)); f.put((char)((v >> 24) & 0xFF));
}

// ============================================================
// Разбор файла
// ============================================================
struct ParsedMaze {
    string order;
    vector<vector<int>> grid, costs;
    bool hasCosts = false;
    int sr = -1, sc = -1, er = -1, ec = -1;
    int H = 0, W = 0;
    bool ok = false;
    int errLine = 0;
    string errCode;
};

static ParsedMaze parseMaze(const string& inPath) {
    ParsedMaze P;
    ifstream in(inPath);
    if (!in) { P.errCode = "cannot_open"; return P; }

    vector<string> lines; string line;
    while (getline(in, line)) lines.push_back(line);

    int headerLine = -1;
    vector<string> headerTokens;
    for (int i = 0; i < (int)lines.size(); ++i) {
        auto t = splitTokens(lines[i]);
        if (!t.empty()) { headerLine = i + 1; headerTokens = t; break; }
    }
    if (headerLine == -1) { P.errLine = (int)lines.size() + 1; P.errCode = "bad_header"; return P; }
    if (headerTokens.size() != 2 || headerTokens[0] != "ORDER" || !validOrder(headerTokens[1])) {
        P.errLine = headerLine; P.errCode = "bad_header"; return P;
    }
    P.order = headerTokens[1];

    int firstLen = -1;
    bool haveStart = false, haveEnd = false;

    for (int i = headerLine; i < (int)lines.size(); ++i) {
        auto t = splitTokens(lines[i]);
        if (t.empty()) continue;
        int lineNo = i + 1;
        if (firstLen == -1) firstLen = (int)t.size();
        else if ((int)t.size() != firstLen) { P.errLine = lineNo; P.errCode = "bad_row"; return P; }

        vector<int> rc, rw;
        for (const string& tok : t) {
            Cell cell;
            if (!parseCell(tok, cell)) { P.errLine = lineNo; P.errCode = "bad_row"; return P; }
            if (cell.code != 4 && cell.cost != 1) P.hasCosts = true;
            if (cell.code == 10) {
                if (haveStart) { P.errLine = lineNo; P.errCode = "bad_markers"; return P; }
                haveStart = true; P.sr = (int)P.grid.size(); P.sc = (int)rc.size();
            } else if (cell.code == 9) {
                if (haveEnd) { P.errLine = lineNo; P.errCode = "bad_markers"; return P; }
                haveEnd = true; P.er = (int)P.grid.size(); P.ec = (int)rc.size();
            }
            rc.push_back(cell.code);
            rw.push_back(cell.cost);
        }
        P.grid.push_back(rc);
        P.costs.push_back(rw);
    }
    if (!haveStart || !haveEnd) { P.errLine = (int)lines.size() + 1; P.errCode = "bad_markers"; return P; }
    P.H = (int)P.grid.size();
    P.W = firstLen;
    P.ok = true;
    return P;
}

// ============================================================
// Генератор
// ============================================================
static void generateMaze(int cellsW, int cellsH, uint32_t seed, double loops,
                         const string& order, const string& outFile) {
    if (cellsW < 1 || cellsH < 1) { cerr << "Bad size\n"; exit(1); }
    if (!validOrder(order)) { cerr << "Bad ORDER\n"; exit(1); }
    if (loops < 0.0 || loops > 1.0) { cerr << "Bad loops\n"; exit(1); }

    int W = 2 * cellsW + 1, H = 2 * cellsH + 1;
    mt19937 rng(seed);
    vector<vector<int>> grid(H, vector<int>(W, 4));

    vector<int> cellRows, cellCols;
    for (int r = 1; r < H - 1; r += 2) cellRows.push_back(r);
    for (int c = 1; c < W - 1; c += 2) cellCols.push_back(c);

    int sr = cellRows[rng() % cellRows.size()];
    int sc = cellCols[rng() % cellCols.size()];
    grid[sr][sc] = 2;

    set<pair<int,int>> visited;
    visited.insert({sr, sc});
    vector<pair<int,int>> st; st.push_back({sr, sc});
    const int dr[4] = {-2, 2, 0, 0}, dc[4] = {0, 0, -2, 2};
    const int wdr[4] = {-1, 1, 0, 0}, wdc[4] = {0, 0, -1, 1};

    while (!st.empty()) {
        auto [r, c] = st.back();
        int cand[4]; int nc = 0;
        for (int k = 0; k < 4; ++k) {
            int nr = r + dr[k], ncc = c + dc[k];
            if (nr >= 1 && nr < H - 1 && ncc >= 1 && ncc < W - 1 &&
                !visited.count({nr, ncc})) cand[nc++] = k;
        }
        if (nc == 0) { st.pop_back(); continue; }
        int k = cand[rng() % nc];
        int nr = r + dr[k], ncc = c + dc[k];
        grid[r + wdr[k]][c + wdc[k]] = 2;
        grid[nr][ncc] = 2;
        visited.insert({nr, ncc});
        st.push_back({nr, ncc});
    }

    vector<pair<int,int>> removable;
    for (int r = 1; r < H - 1; ++r)
        for (int c = 1; c < W - 1; ++c) {
            if (grid[r][c] != 4) continue;
            bool h = (c > 0 && c + 1 < W && grid[r][c-1] == 2 && grid[r][c+1] == 2);
            bool v = (r > 0 && r + 1 < H && grid[r-1][c] == 2 && grid[r+1][c] == 2);
            if (h || v) removable.push_back({r, c});
        }
    shuffle(removable.begin(), removable.end(), rng);
    int nRemove = (int)(removable.size() * loops);
    for (int i = 0; i < nRemove; ++i) grid[removable[i].first][removable[i].second] = 2;

    vector<pair<int,int>> passages, topLeft;
    for (int r = 1; r < H - 1; ++r)
        for (int c = 1; c < W - 1; ++c)
            if (grid[r][c] == 2) {
                passages.push_back({r, c});
                if (r <= H / 2 && c <= W / 2) topLeft.push_back({r, c});
            }
    pair<int,int> start = topLeft.empty()
        ? passages[rng() % passages.size()]
        : topLeft[rng() % topLeft.size()];

    vector<vector<int>> dist(H, vector<int>(W, -1));
    queue<pair<int,int>> q;
    q.push(start); dist[start.first][start.second] = 0;
    int maxD = 0;
    const int d4r[4] = {-1, 1, 0, 0}, d4c[4] = {0, 0, -1, 1};
    while (!q.empty()) {
        auto [r, c] = q.front(); q.pop();
        for (int k = 0; k < 4; ++k) {
            int nr = r + d4r[k], ncc = c + d4c[k];
            if (nr < 0 || nr >= H || ncc < 0 || ncc >= W) continue;
            if (grid[nr][ncc] == 4 || dist[nr][ncc] != -1) continue;
            dist[nr][ncc] = dist[r][c] + 1;
            if (dist[nr][ncc] > maxD) maxD = dist[nr][ncc];
            q.push({nr, ncc});
        }
    }
    vector<pair<int,int>> furthest;
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c)
            if (dist[r][c] == maxD) furthest.push_back({r, c});
    pair<int,int> exitCell = furthest[rng() % furthest.size()];

    grid[start.first][start.second] = 10;
    grid[exitCell.first][exitCell.second] = 9;

    ofstream f(outFile);
    if (!f) { cerr << "Cannot write: " << outFile << "\n"; exit(1); }
    f << "ORDER " << order << "\n";
    for (auto& row : grid) {
        for (size_t i = 0; i < row.size(); ++i) { if (i) f << ' '; f << row[i]; }
        f << '\n';
    }
    f.close();
    cout << "Generated: " << outFile << " (" << W << "x" << H << ")\n";
}

// ============================================================
// AnimWriter
// ============================================================
struct AnimWriter {
    string dir;
    int cellSize = 4;
    int width = 0, height = 0, rowSize = 0;
    vector<unsigned char> row;
    int frameNo = 0;
    int subsample = 1;
    int dup = 1;
    long long stepCounter = 0;
    bool dryRun = false;

    AnimWriter(const string& d, int H, int W, int cs = 4) : dir(d), cellSize(cs) {
        width = W * cellSize; height = H * cellSize;
        rowSize = (width * 3 + 3) & ~3;
        row.resize(rowSize);
    }
    void step() { ++stepCounter; }
    bool shouldSave() const { return !dryRun && (stepCounter % subsample) == 0; }

    void save(const vector<vector<int>>& g, int H, int W,
              const vector<char>& visited, const vector<char>& onPath,
              const vector<char>& onFrontier,
              int curR, int curC, int sr, int sc, int er, int ec) {
        for (int rep = 0; rep < dup; ++rep) {
            char buf[512];
            snprintf(buf, sizeof(buf), "%s/frame_%05d.bmp", dir.c_str(), frameNo++);
            ofstream f(buf, ios::binary);
            if (!f) return;

            int imageSize = rowSize * height;
            f.put('B'); f.put('M');
            write32(f, 54 + imageSize);
            write16(f, 0); write16(f, 0); write32(f, 54);
            write32(f, 40); write32(f, width); write32(f, height);
            write16(f, 1); write16(f, 24);
            write32(f, 0); write32(f, imageSize);
            write32(f, 0); write32(f, 0); write32(f, 0); write32(f, 0);

            for (int y = height - 1; y >= 0; --y) {
                fill(row.begin(), row.end(), 0);
                int r = y / cellSize;
                for (int x = 0; x < width; ++x) {
                    int c = x / cellSize, idx = r * W + c;
                    unsigned char B = 255, G = 255, R = 255;
                    if (g[r][c] == 4) { B = G = R = 0; }
                    else if (onPath[idx])     { B = 255; G = 0;   R = 0;   }
                    else if (onFrontier[idx]) { B = 255; G = 255; R = 0;   }
                    else if (visited[idx])    { B = 180; G = 180; R = 180; }
                    if (r == sr && c == sc)      { B = 0; G = 255; R = 0; }
                    else if (r == er && c == ec) { B = 0; G = 0;   R = 255; }
                    if (r == curR && c == curC &&
                        !(r == sr && c == sc) && !(r == er && c == ec)) {
                        B = 0; G = 128; R = 255;
                    }
                    int off = x * 3;
                    row[off + 0] = B; row[off + 1] = G; row[off + 2] = R;
                }
                f.write((const char*)row.data(), rowSize);
            }
        }
    }
};

// ============================================================
// DFS
// ============================================================
static Result runDFS(const vector<vector<int>>& g, int H, int W,
                     int sr, int sc, int er, int ec, const string& order,
                     AnimWriter* anim) {
    Result res;
    const int N = H * W;
    vector<char> visited(N, 0), onPath(N, 0), empty(N, 0);
    struct Frame { int r, c, nextDir; };
    vector<Frame> st;

    auto snap = [&](int cr, int cc) {
        if (!anim) return;
        anim->step();
        if (anim->shouldSave())
            anim->save(g, H, W, visited, onPath, empty, cr, cc, sr, sc, er, ec);
    };

    visited[sr * W + sc] = 1; onPath[sr * W + sc] = 1; ++res.visited;
    if (sr == er && sc == ec) { res.found = true; snap(sr, sc); return res; }

    st.push_back({sr, sc, 0});
    snap(sr, sc);

    while (!st.empty()) {
        int idx = (int)st.size() - 1;
        if (st[idx].nextDir >= 4) {
            int fr = st[idx].r, fc = st[idx].c;
            onPath[fr * W + fc] = 0;
            st.pop_back();
            if (!res.path.empty()) res.path.pop_back();
            if (!st.empty()) snap(st.back().r, st.back().c);
            continue;
        }
        char d = order[st[idx].nextDir++];
        int nr, nc; step(d, st[idx].r, st[idx].c, nr, nc);
        if (!insideFree(g, H, W, nr, nc)) continue;
        int u = nr * W + nc;
        if (visited[u]) continue;
        visited[u] = 1; onPath[u] = 1; ++res.visited;
        res.path.push_back(d);
        if (nr == er && nc == ec) {
            res.found = true; res.len = (long long)res.path.size();
            snap(nr, nc);
            if (anim && !anim->dryRun) {
                fill(onPath.begin(), onPath.end(), 0);
                onPath[sr * W + sc] = 1;
                int cr = sr, cc = sc;
                for (char pd : res.path) {
                    int nr2, nc2; step(pd, cr, cc, nr2, nc2);
                    cr = nr2; cc = nc2;
                    onPath[cr * W + cc] = 1;
                    snap(cr, cc);
                }
            }
            return res;
        }
        st.push_back({nr, nc, 0});
        snap(nr, nc);
    }
    return res;
}

// ============================================================
// BFS
// ============================================================
static Result runBFS(const vector<vector<int>>& g, int H, int W,
                     int sr, int sc, int er, int ec, const string& order,
                     AnimWriter* anim) {
    Result res;
    const int N = H * W;
    vector<char> marked(N, 0), onFrontier(N, 0), empty(N, 0);
    vector<int> parent(N, -1);
    vector<char> pdir(N, 0);
    queue<int> q;
    int start = sr * W + sc, finish = er * W + ec;

    auto snap = [&](int cr, int cc) {
        if (!anim) return;
        anim->step();
        if (anim->shouldSave())
            anim->save(g, H, W, marked, onFrontier, onFrontier, cr, cc, sr, sc, er, ec);
    };

    marked[start] = 1; onFrontier[start] = 1;
    q.push(start);
    snap(sr, sc);

    bool found = false;
    while (!q.empty()) {
        int v = q.front(); q.pop();
        onFrontier[v] = 0;
        ++res.visited;
        int r = v / W, c = v % W;
        if (v == finish) { found = true; break; }
        for (char d : order) {
            int nr, nc; step(d, r, c, nr, nc);
            if (!insideFree(g, H, W, nr, nc)) continue;
            int u = nr * W + nc;
            if (marked[u]) continue;
            marked[u] = 1; onFrontier[u] = 1;
            parent[u] = v; pdir[u] = d;
            q.push(u);
        }
        snap(r, c);
    }
    if (!found) return res;

    vector<char> rev;
    int cur = finish;
    while (cur != start) {
        if (cur < 0 || parent[cur] == -1) return Result{};
        rev.push_back(pdir[cur]); cur = parent[cur];
    }
    reverse(rev.begin(), rev.end());
    res.found = true; res.path = rev; res.len = (long long)rev.size();

    if (anim && !anim->dryRun) {
        fill(onFrontier.begin(), onFrontier.end(), 0);
        vector<char> onPath(N, 0);
        onPath[sr * W + sc] = 1;
        int cr = sr, cc = sc;
        snap(cr, cc);
        for (char pd : res.path) {
            int nr, nc; step(pd, cr, cc, nr, nc);
            cr = nr; cc = nc;
            onPath[cr * W + cc] = 1;
            anim->step();
            if (anim->shouldSave())
                anim->save(g, H, W, marked, onPath, empty, cr, cc, sr, sc, er, ec);
        }
    }
    return res;
}

// ============================================================
// Дейкстра — использует MaxHeap из heap.h
// ============================================================
static Result runDijkstra(const vector<vector<int>>& g,
                          const vector<vector<int>>& cost,
                          int H, int W, int sr, int sc, int er, int ec,
                          const string& order, AnimWriter* anim) {
    Result res;
    const int N = H * W;
    const long long INF = (long long)4e18;
    vector<long long> dist(N, INF);
    vector<int> parent(N, -1);
    vector<char> pdir(N, 0);
    vector<char> visited(N, 0), inHeap(N, 0), onPath(N, 0);

    auto snap = [&](int cr, int cc) {
        if (!anim) return;
        anim->step();
        if (anim->shouldSave())
            anim->save(g, H, W, visited, onPath, inHeap, cr, cc, sr, sc, er, ec);
    };

    MaxHeap<PQItem, BetterPQ> pq;
    int start = sr * W + sc, finish = er * W + ec;
    dist[start] = 0; inHeap[start] = 1;
    pq.push({0, start});
    snap(sr, sc);

    bool found = false;
    while (!pq.empty()) {
        PQItem it = pq.top(); pq.pop();
        if (it.f != dist[it.v]) continue;
        int v = it.v;
        inHeap[v] = 0; visited[v] = 1;
        ++res.visited;
        int r = v / W, c = v % W;
        if (v == finish) { found = true; snap(r, c); break; }
        for (char d : order) {
            int nr, nc; step(d, r, c, nr, nc);
            if (!insideFree(g, H, W, nr, nc)) continue;
            int u = nr * W + nc;
            long long nd = dist[v] + cost[nr][nc];
            if (nd < dist[u]) {
                dist[u] = nd; parent[u] = v; pdir[u] = d;
                inHeap[u] = 1;
                pq.push({nd, u});
            }
        }
        snap(r, c);
    }
    if (!found) return res;

    vector<char> rev;
    int cur = finish;
    while (cur != start) {
        if (cur < 0 || parent[cur] == -1) return Result{};
        rev.push_back(pdir[cur]); cur = parent[cur];
    }
    reverse(rev.begin(), rev.end());
    res.found = true; res.path = rev; res.len = (long long)rev.size();
    res.cost = dist[finish];

    if (anim && !anim->dryRun) {
        fill(onPath.begin(), onPath.end(), 0);
        fill(inHeap.begin(), inHeap.end(), 0);
        onPath[sr * W + sc] = 1;
        int cr = sr, cc = sc;
        snap(cr, cc);
        for (char pd : res.path) {
            int nr, nc; step(pd, cr, cc, nr, nc);
            cr = nr; cc = nc;
            onPath[cr * W + cc] = 1;
            snap(cr, cc);
        }
    }
    return res;
}

// ============================================================
// Статический BMP (DFS синий / BFS оранжевый)
// ============================================================
static bool saveBMP(const string& fn, const vector<vector<int>>& g,
                    int H, int W, int sr, int sc, int er, int ec,
                    const Result& dfs, const Result& bfs) {
    const int CELL = 8;
    int width = W * CELL, height = H * CELL;
    int rowSize = (width * 3 + 3) & ~3;
    int imageSize = rowSize * height;

    ofstream f(fn, ios::binary);
    if (!f) return false;
    f.put('B'); f.put('M');
    write32(f, 54 + imageSize);
    write16(f, 0); write16(f, 0); write32(f, 54);
    write32(f, 40); write32(f, width); write32(f, height);
    write16(f, 1); write16(f, 24);
    write32(f, 0); write32(f, imageSize);
    write32(f, 0); write32(f, 0); write32(f, 0); write32(f, 0);

    const int N = H * W;
    vector<char> onD(N, 0), onB(N, 0);
    auto mark = [&](const Result& r, vector<char>& m) {
        if (!r.found) return;
        int cr = sr, cc = sc; m[cr * W + cc] = 1;
        for (char d : r.path) {
            int nr, nc; step(d, cr, cc, nr, nc);
            cr = nr; cc = nc;
            if (cr >= 0 && cr < H && cc >= 0 && cc < W) m[cr * W + cc] = 1;
        }
    };
    mark(dfs, onD); mark(bfs, onB);

    vector<unsigned char> row(rowSize, 0);
    for (int y = height - 1; y >= 0; --y) {
        fill(row.begin(), row.end(), 0);
        int r = y / CELL;
        for (int x = 0; x < width; ++x) {
            int c = x / CELL, idx = r * W + c;
            unsigned char B = 255, G = 255, R = 255;
            if (g[r][c] == 4) { B = G = R = 0; }
            else if (onD[idx] && onB[idx]) { B = 128; G = 0;   R = 128; }
            else if (onD[idx])             { B = 255; G = 0;   R = 0;   }
            else if (onB[idx])             { B = 0;   G = 165; R = 255; }
            if (r == sr && c == sc)      { B = 0; G = 255; R = 0; }
            else if (r == er && c == ec) { B = 0; G = 0;   R = 255; }
            int off = x * 3;
            row[off + 0] = B; row[off + 1] = G; row[off + 2] = R;
        }
        f.write((const char*)row.data(), rowSize);
    }
    return true;
}

// ============================================================
// План анимации
// ============================================================
struct AnimPlan {
    long long steps = 0;
    int subsample = 1;
    int dup = 1;
    long long frames = 0;
};

static AnimPlan planAnim(long long steps, int targetFrames) {
    AnimPlan p;
    p.steps = steps;
    if (steps <= 0) { p.frames = 0; return p; }
    int subs = max(1, (int)(steps / targetFrames));
    long long after = (steps + subs - 1) / subs;
    int d = 1;
    if (after < targetFrames)
        d = (int)((targetFrames + after - 1) / after);
    p.subsample = subs;
    p.dup = d;
    p.frames = after * d;
    return p;
}

// ============================================================
// Подкоманда --anim
//   --anim input [--mode base|adv] [--anim-dir d] [--anim-fps N] [--anim-sec N]
// В adv — всегда Дейкстра (heap.h).
// ============================================================
static int animMode(int argc, char** argv) {
    if (argc < 3) {
        cerr << "Usage: solution --anim input.txt "
                "[--mode base|adv] [--anim-algo dfs|bfs|dij|all] "
                "[--anim-dir dir] [--anim-fps N] [--anim-sec N]\n";
        return 1;
    }

    string inPath = argv[2];
    string animDir = "anim";
    string mode = "base";
    string algo = "all";
    int fps = 25, sec = 10;

    for (int i = 3; i < argc; ++i) {
        string a = argv[i];
        if (a == "--anim-dir" && i + 1 < argc) animDir = argv[++i];
        else if (a == "--anim-fps" && i + 1 < argc) fps = atoi(argv[++i]);
        else if (a == "--anim-sec" && i + 1 < argc) sec = atoi(argv[++i]);
        else if (a == "--mode" && i + 1 < argc) mode = argv[++i];
        else if (a == "--anim-algo" && i + 1 < argc) algo = argv[++i];
        else { cerr << "Unknown arg: " << a << '\n'; return 1; }
    }
    if (mode != "base" && mode != "adv") {
        cerr << "Unknown mode: " << mode << " (expected base|adv)\n";
        return 1;
    }
    if (algo != "all" && algo != "dfs" && algo != "bfs" && algo != "dij") {
        cerr << "Unknown algo: " << algo << " (expected dfs|bfs|dij|all)\n";
        return 1;
    }
    if (fps < 1) fps = 25;
    if (sec < 1) sec = 10;

    ParsedMaze P = parseMaze(inPath);
    if (!P.ok) {
        cerr << "ERROR " << P.errLine << " " << P.errCode << "\n";
        return 0;
    }

    int H = P.H, W = P.W;
    int targetFrames = fps * sec;
    bool needDfs = (algo == "all" || algo == "dfs");
    bool needBfs = (algo == "all" || algo == "bfs");
    bool needDij = (algo == "dij" || (algo == "all" && mode == "adv"));

    int cs = 4;
    if ((long long)H * W > 100000) cs = 2;
    if ((long long)H * W > 500000) cs = 1;

    // Вспомогательная функция: делает dry-run и сохраняет кадры в свою подпапку
    auto generateOne = [&](const string& subName, auto fn) -> int {
        string subDir = animDir + "/" + subName;
        fs::create_directories(subDir);

        AnimWriter dry(subDir, H, W, cs);
        dry.dryRun = true;
        fn(dry);
        AnimPlan plan = planAnim(dry.stepCounter, targetFrames);

        AnimWriter anim(subDir, H, W, cs);
        anim.dryRun = false;
        anim.subsample = plan.subsample;
        anim.dup = plan.dup;
        fn(anim);
        return anim.frameNo;
    };

    cout << "Saved animations to " << animDir << "/:\n";
    if (needDfs) {
        int f = generateOne("dfs", [&](AnimWriter& a) {
            runDFS(P.grid, H, W, P.sr, P.sc, P.er, P.ec, P.order, &a);
        });
        cout << "  " << animDir << "/dfs/ : " << f << " frames\n";
    }
    if (needBfs) {
        int f = generateOne("bfs", [&](AnimWriter& a) {
            runBFS(P.grid, H, W, P.sr, P.sc, P.er, P.ec, P.order, &a);
        });
        cout << "  " << animDir << "/bfs/ : " << f << " frames\n";
    }
    if (needDij) {
        int f = generateOne("dij", [&](AnimWriter& a) {
            runDijkstra(P.grid, P.costs, H, W, P.sr, P.sc, P.er, P.ec, P.order, &a);
        });
        cout << "  " << animDir << "/dij/ : " << f << " frames\n";
    }
    return 0;
}

// ============================================================
// main
// ============================================================
int main(int argc, char** argv) {
    // ----- --gen -----
    if (argc >= 2 && string(argv[1]) == "--gen") {
        if (argc < 8) {
            cerr << "Usage: solution --gen W H seed loops ORDER out.txt\n";
            return 1;
        }
        int W = atoi(argv[2]), H = atoi(argv[3]);
        uint32_t seed = (uint32_t)strtoul(argv[4], nullptr, 10);
        double loops = atof(argv[5]);
        string order = argv[6], outFile = argv[7];
        generateMaze(W, H, seed, loops, order, outFile);
        return 0;
    }

    // ----- --anim -----
    if (argc >= 2 && string(argv[1]) == "--anim") {
        return animMode(argc, argv);
    }

    // ----- Обычный режим -----
    if (argc < 3) {
        cerr << "Usage:\n"
             << "  solution input.txt output.txt [--mode base|adv|bench] "
                "[--draw f.bmp] [--time]\n"
             << "  solution --anim input.txt [--mode base|adv] [--anim-algo dfs|bfs|dij|all] [--anim-dir d] [--anim-fps N] [--anim-sec N]\n "

             << "  solution --gen W H seed loops ORDER out.txt\n";
        return 1;
    }

    string inPath = argv[1], outPath = argv[2];
    string mode = "base";
    string drawPath;
    bool timeMode = false;
    bool explicitDraw = false, explicitTime = false;

    for (int i = 3; i < argc; ++i) {
        string a = argv[i];
        if (a == "--mode" && i + 1 < argc) mode = argv[++i];
        else if (a == "--draw" && i + 1 < argc) { drawPath = argv[++i]; explicitDraw = true; }
        else if (a == "--time") { timeMode = true; explicitTime = true; }
        else { cerr << "Unknown arg: " << a << '\n'; return 1; }
    }

    if (mode != "base" && mode != "adv" && mode != "bench") {
        cerr << "Unknown mode: " << mode << " (expected base|adv|bench)\n";
        return 1;
    }

    bool isAdv = (mode == "adv");
    bool isBench = (mode == "bench");
    bool needBMP = explicitDraw || (isAdv && !isBench);
    bool needTime = explicitTime || isAdv || isBench;
    if (isAdv && drawPath.empty()) drawPath = "personal.bmp";

    // Выходной файл открываем СРАЗУ
    ofstream out(outPath);
    if (!out) { cerr << "Cannot open output: " << outPath << '\n'; return 1; }

    auto writeError = [&](int line, const string& code) {
        out << "ERROR " << line << " " << code << '\n';
        out.close();
    };

    ParsedMaze P = parseMaze(inPath);
    if (!P.ok) {
        if (P.errCode == "cannot_open") { cerr << "Cannot open input\n"; return 1; }
        writeError(P.errLine, P.errCode);
        return 0;
    }

    int H = P.H, W = P.W;

    // ---- DFS ----
    auto t0 = chrono::steady_clock::now();
    Result dfs = runDFS(P.grid, H, W, P.sr, P.sc, P.er, P.ec, P.order, nullptr);
    auto t1 = chrono::steady_clock::now();

    // ---- BFS ----
    Result bfs = runBFS(P.grid, H, W, P.sr, P.sc, P.er, P.ec, P.order, nullptr);
    auto t2 = chrono::steady_clock::now();

    // ---- ADV: Дейкстра ----
    Result dij;
    auto t3 = t2, t4 = t2;
    if (isAdv) {
        t3 = chrono::steady_clock::now();
        dij = runDijkstra(P.grid, P.costs, H, W, P.sr, P.sc, P.er, P.ec, P.order, nullptr);
        t4 = chrono::steady_clock::now();
    }

    // ---- Вывод ----
    if (!isBench) {
        auto emit = [&](const char* tag, const Result& r, bool useCost) {
            if (r.found) {
                out << tag << ' ' << (useCost ? r.cost : r.len)
                    << ' ' << r.visited << ' ';
                for (char ch : r.path) out << ch;
                out << '\n';
            } else {
                out << tag << " NO " << r.visited << '\n';
            }
        };
        emit("DFS", dfs, false);
        emit("BFS", bfs, false);
        if (isAdv) emit("DIJ", dij, true);
    }
    out.close();

    if (needBMP) {
        if (!saveBMP(drawPath, P.grid, H, W, P.sr, P.sc, P.er, P.ec, dfs, bfs))
            cerr << "Cannot save BMP: " << drawPath << '\n';
    }

    if (needTime) {
        auto usDFS = chrono::duration_cast<chrono::microseconds>(t1 - t0).count();
        auto usBFS = chrono::duration_cast<chrono::microseconds>(t2 - t1).count();
        cerr << "DFS " << usDFS << " us\n";
        cerr << "BFS " << usBFS << " us\n";
        if (isAdv) {
            auto usD = chrono::duration_cast<chrono::microseconds>(t4 - t3).count();
            cerr << "DIJ " << usD << " us\n";
        }
    }
    return 0;
}