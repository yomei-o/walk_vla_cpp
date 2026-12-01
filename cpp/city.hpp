// city.hpp — tools/build_city.py が焼いた街のテキストを読む。歩ける道のグラフ、建物、面、線、目印。
#pragma once
#include "geom.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <map>

namespace wv {

enum RoadKind { RK_MAJOR = 0, RK_MID, RK_MINOR, RK_FOOT };
enum AreaKind { AK_WATER = 0, AK_PARK, AK_GRASS, AK_RAIL, AK_SCHOOL, AK_PARKING, AK_CEMETERY, AK_N };
enum PoiKind { PK_STATION = 0, PK_SENTO, PK_CONVENI, PK_FOOD, PK_BANK, PK_SCHOOL, PK_MEDICAL, PK_SHRINE, PK_PARK, PK_SHOP, PK_N };

inline const char* poiKindName(int k) {
  static const char* n[] = {"駅", "銭湯", "コンビニ", "飲食店", "銀行・郵便", "学校", "病院・薬局", "寺社", "公園", "お店"};
  return k >= 0 && k < PK_N ? n[k] : "?";
}

struct Edge {
  int a, b, kind;
  float width, len;
  std::vector<V2> pts;
  std::vector<float> cum;  // 折れ線の累積長
  bool spur = false;       // 短い行き止まり（駐車場の出入り口など）。曲がり角としては数えない
  // 端 end（0 = a 側, 1 = b 側）から入ったときの、そこから dist m 進んだ点
  V2 at(float s) const {
    s = std::clamp(s, 0.f, len);
    size_t i = std::upper_bound(cum.begin(), cum.end(), s) - cum.begin();
    if (i == 0) return pts[0];
    if (i >= pts.size()) return pts.back();
    float f = (s - cum[i - 1]) / std::max(1e-6f, cum[i] - cum[i - 1]);
    return pts[i - 1] + (pts[i] - pts[i - 1]) * f;
  }
  V2 tangent(float s) const {
    s = std::clamp(s, 0.f, len);
    size_t i = std::upper_bound(cum.begin(), cum.end(), s) - cum.begin();
    i = std::clamp<size_t>(i, 1, pts.size() - 1);
    return unit(pts[i] - pts[i - 1]);
  }
  // 点 p に一番近い位置（弧長）と距離
  float project(V2 p, float& dist) const {
    float best = 1e30f, bs = 0;
    for (size_t i = 0; i + 1 < pts.size(); i++) {
      float t, d = segDist(p, pts[i], pts[i + 1], t);
      if (d < best) { best = d; bs = cum[i] + t * (cum[i + 1] - cum[i]); }
    }
    dist = best; return bs;
  }
};

struct Building { float h; std::vector<V2> ring; std::vector<int> tri; V2 c; float r; };
struct Area { int kind; std::vector<V2> ring; std::vector<int> tri; };
struct Line { int kind; float width; std::vector<V2> pts; };  // kind 0 = 線路（地面）, 1 = 川, 2 = 線路（高架・橋）, 3 = 線路（盛り土）
struct RRoad { int kind; float width; std::vector<V2> pts; V2 c; float r; };  // 見た目用の道（歩道・横断歩道も含む全部の線）
struct Poi { int kind; V2 p; std::string name; int node = -1; };

// 単純な多角形の耳切り三角形分割（自己交差していたら扇形でごまかす）
inline std::vector<int> triangulate(const std::vector<V2>& P) {
  int n = (int)P.size();
  std::vector<int> out, idx(n);
  if (n < 3) return out;
  float area = 0;
  for (int i = 0; i < n; i++) area += cross(P[i], P[(i + 1) % n]);
  for (int i = 0; i < n; i++) idx[i] = area > 0 ? i : n - 1 - i;  // 反時計回り（cross > 0）にそろえる
  int guard = 0;
  while (idx.size() > 3 && guard++ < 4 * n * n) {
    bool cut = false;
    int m = (int)idx.size();
    for (int k = 0; k < m; k++) {
      int i0 = idx[(k + m - 1) % m], i1 = idx[k], i2 = idx[(k + 1) % m];
      V2 a = P[i0], b = P[i1], c = P[i2];
      if (cross(b - a, c - b) <= 1e-9f) continue;
      bool inside = false;
      for (int q = 0; q < m && !inside; q++) {
        int j = idx[q];
        if (j == i0 || j == i1 || j == i2) continue;
        V2 p = P[j];
        if (cross(b - a, p - a) > 0 && cross(c - b, p - b) > 0 && cross(a - c, p - c) > 0) inside = true;
      }
      if (inside) continue;
      out.insert(out.end(), {i0, i1, i2});
      idx.erase(idx.begin() + k);
      cut = true; break;
    }
    if (!cut) break;
  }
  if (idx.size() == 3) out.insert(out.end(), {idx[0], idx[1], idx[2]});
  else for (size_t k = 1; k + 1 < idx.size(); k++) out.insert(out.end(), {idx[0], idx[k], idx[k + 1]});
  return out;
}

struct City {
  double lat0 = 0, lon0 = 0;
  std::vector<V2> node;
  std::vector<Edge> edge;
  std::vector<std::vector<int>> adj;  // 節ごとの道の番号
  std::vector<Building> bldg;
  std::vector<Area> area;
  std::vector<Line> line;
  std::vector<RRoad> rroad;
  std::vector<V2> piers;  // 高架の橋脚（道の上には立てない）
  std::vector<Poi> poi;
  float minx = 1e9f, maxx = -1e9f, minz = 1e9f, maxz = -1e9f;
  // 格子（建物と道の近く探し）
  float cell = 40; int gw = 0, gh = 0;
  std::vector<std::vector<int>> gBldg, gEdge;

  static std::vector<V2> parsePts(std::istringstream& is) {
    std::vector<V2> v; std::string tok;
    while (is >> tok) { float x, z; if (std::sscanf(tok.c_str(), "%f,%f", &x, &z) == 2) v.push_back({x, z}); }
    return v;
  }
  bool load(const std::string& text) {
    std::istringstream all(text);
    std::string line_;
    static const std::map<std::string, int> rk = {{"major", RK_MAJOR}, {"mid", RK_MID}, {"minor", RK_MINOR}, {"foot", RK_FOOT}};
    static const std::map<std::string, int> ak = {{"water", AK_WATER}, {"park", AK_PARK}, {"grass", AK_GRASS}, {"rail", AK_RAIL},
                                                  {"school", AK_SCHOOL}, {"parking", AK_PARKING}, {"cemetery", AK_CEMETERY}};
    static const std::map<std::string, int> pk = {{"station", PK_STATION}, {"sento", PK_SENTO}, {"conveni", PK_CONVENI}, {"food", PK_FOOD},
                                                  {"bank", PK_BANK}, {"school", PK_SCHOOL}, {"medical", PK_MEDICAL}, {"shrine", PK_SHRINE},
                                                  {"park", PK_PARK}, {"shop", PK_SHOP}};
    while (std::getline(all, line_)) {
      if (line_.empty()) continue;
      std::istringstream is(line_);
      std::string t; is >> t;
      if (t == "O") is >> lat0 >> lon0;
      else if (t == "N") { V2 p; is >> p.x >> p.z; node.push_back(p); }
      else if (t == "E") {
        Edge e; std::string k; is >> e.a >> e.b >> k >> e.width;
        e.kind = rk.count(k) ? rk.at(k) : RK_MINOR;
        e.pts = parsePts(is);
        if (e.pts.size() < 2) continue;
        e.cum.assign(e.pts.size(), 0);
        for (size_t i = 1; i < e.pts.size(); i++) e.cum[i] = e.cum[i - 1] + len(e.pts[i] - e.pts[i - 1]);
        e.len = e.cum.back();
        if (e.len < 0.05f) continue;
        edge.push_back(std::move(e));
      } else if (t == "B") {
        Building b; is >> b.h; b.ring = parsePts(is);
        if (b.ring.size() < 3) continue;
        b.tri = triangulate(b.ring);
        V2 c{0, 0}; for (auto& p : b.ring) c = c + p; b.c = c * (1.0f / b.ring.size());
        b.r = 0; for (auto& p : b.ring) b.r = std::max(b.r, len(p - b.c));
        bldg.push_back(std::move(b));
      } else if (t == "A") {
        std::string k; is >> k; Area a; a.kind = ak.count(k) ? ak.at(k) : AK_GRASS;
        a.ring = parsePts(is); if (a.ring.size() < 3) continue;
        a.tri = triangulate(a.ring); area.push_back(std::move(a));
      } else if (t == "L") {
        std::string k; Line l; is >> k >> l.width; l.kind = k == "rail" ? 0 : k == "river" ? 1 : k == "railb" ? 2 : 3; l.pts = parsePts(is);
        if (l.pts.size() >= 2) line.push_back(std::move(l));
      } else if (t == "R") {
        RRoad rr; std::string k; is >> k >> rr.width; rr.kind = rk.count(k) ? rk.at(k) : RK_MINOR; rr.pts = parsePts(is);
        if (rr.pts.size() < 2) continue;
        V2 lo = rr.pts[0], hi = rr.pts[0];
        for (auto& p : rr.pts) { lo = {std::min(lo.x, p.x), std::min(lo.z, p.z)}; hi = {std::max(hi.x, p.x), std::max(hi.z, p.z)}; }
        rr.c = (lo + hi) * 0.5f; rr.r = len(hi - lo) * 0.5f + rr.width;
        rroad.push_back(std::move(rr));
      } else if (t == "P") {
        std::string k; Poi p; is >> k >> p.p.x >> p.p.z; std::getline(is, p.name);
        while (!p.name.empty() && p.name[0] == ' ') p.name.erase(0, 1);
        if (p.name == "-") p.name.clear();
        p.kind = pk.count(k) ? pk.at(k) : PK_SHOP; poi.push_back(std::move(p));
      }
    }
    if (node.empty() || edge.empty()) return false;
    adj.assign(node.size(), {});
    for (int i = 0; i < (int)edge.size(); i++) { adj[edge[i].a].push_back(i); adj[edge[i].b].push_back(i); }
    for (auto& e : edge) {  // 15 m 未満の行き止まりは「角」に数えない
      bool deadA = adj[e.a].size() == 1, deadB = adj[e.b].size() == 1;
      e.spur = (deadA || deadB) && e.len < 15;
    }
    for (auto& p : node) { minx = std::min(minx, p.x); maxx = std::max(maxx, p.x); minz = std::min(minz, p.z); maxz = std::max(maxz, p.z); }
    buildGrid();
    for (auto& p : poi) p.node = nearestNode(p.p);
    for (auto& l : line) {
      if (l.kind != 2) continue;
      for (size_t i = 0; i + 1 < l.pts.size(); i++) {
        V2 a = l.pts[i], b = l.pts[i + 1]; V2 d = unit(b - a); float L = len(b - a);
        for (float s = 0; s < L; s += 14) {
          V2 p = a + d * s; bool onRoad = false;
          for (const RRoad& r : rroad) {
            if (len(r.c - p) > r.r + 3) continue;
            for (size_t k = 0; k + 1 < r.pts.size() && !onRoad; k++) { float t; if (segDist(p, r.pts[k], r.pts[k + 1], t) < r.width * 0.5f + 1.5f) onRoad = true; }
            if (onRoad) break;
          }
          if (!onRoad) piers.push_back(p);
        }
      }
    }
    return true;
  }
  void cellOf(V2 p, int& cx, int& cz) const {
    cx = std::clamp((int)((p.x - minx + 200) / cell), 0, gw - 1);
    cz = std::clamp((int)((p.z - minz + 200) / cell), 0, gh - 1);
  }
  void buildGrid() {
    gw = (int)((maxx - minx + 400) / cell) + 1; gh = (int)((maxz - minz + 400) / cell) + 1;
    gBldg.assign(gw * gh, {}); gEdge.assign(gw * gh, {});
    for (int i = 0; i < (int)bldg.size(); i++) { int cx, cz; cellOf(bldg[i].c, cx, cz); gBldg[cz * gw + cx].push_back(i); }
    for (int i = 0; i < (int)edge.size(); i++) {
      std::vector<int> cells;
      const Edge& e = edge[i];
      for (float s = 0; s <= e.len + 1; s += cell * 0.5f) { int cx, cz; cellOf(e.at(s), cx, cz); cells.push_back(cz * gw + cx); }
      std::sort(cells.begin(), cells.end()); cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
      for (int c : cells) gEdge[c].push_back(i);
    }
  }
  // 半径 r の中にある格子のものを fn に渡す（重複あり得る）
  template <class F> void nearCells(V2 p, float r, F fn) const {
    int x0, z0, x1, z1; cellOf(p - V2{r, r}, x0, z0); cellOf(p + V2{r, r}, x1, z1);
    for (int z = z0; z <= z1; z++) for (int x = x0; x <= x1; x++) fn(z * gw + x);
  }
  int nearestNode(V2 p) const {
    int best = -1; float bd = 1e30f;
    for (int i = 0; i < (int)node.size(); i++) { float d = dot(node[i] - p, node[i] - p); if (d < bd) { bd = d; best = i; } }
    return best;
  }
  // 一番近い道（番号、弧長、距離）
  int nearestEdge(V2 p, float& s, float& dist, float r = 60) const {
    int best = -1; dist = 1e30f;
    nearCells(p, r, [&](int c) {
      for (int i : gEdge[c]) { float d, ss = edge[i].project(p, d); if (d < dist) { dist = d; s = ss; best = i; } }
    });
    return best;
  }
  int other(int e, int n) const { return edge[e].a == n ? edge[e].b : edge[e].a; }
};

}  // namespace wv
