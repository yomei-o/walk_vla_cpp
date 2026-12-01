// cityscene.hpp — 街を描く。どちらもソフトウェア描画（WebGL なし）。
//   A: 上から見た地図。ロボットの向きが画面の上（ヘディングアップ）
//   B: ロボットの目線の 3D。建物は OSM の外形を押し出して立てる（屋根は平ら、階ごとに窓の帯）
#pragma once
#include "raster.hpp"
#include "walk.hpp"

namespace wv {

inline uint32_t rgb(uint32_t hex) { return ((hex >> 16) & 255) | (hex & 0xff00) | ((hex & 255) << 16) | 0xff000000u; }

// ---------------------------------------------------------------- 2D の塗り（A 用。z バッファを使わず、描いた順に上書き）
struct Map2D {
  Raster* R; V2 c; V2 f, l; float ppm; float ax, ay;  // 中心、前、左、1 m あたりの画素、中心の画面位置
  void setup(Raster& r, V2 center, float heading, float pixPerM, float anchorX, float anchorY) {
    R = &r; c = center; f = {std::cos(heading), std::sin(heading)}; l = leftOf(f); ppm = pixPerM; ax = anchorX; ay = anchorY;
  }
  V2 S(V2 p) const { V2 d = p - c; return {ax - dot(d, l) * ppm, ay - dot(d, f) * ppm}; }  // V2 を画面の (x, y) として使う
  bool visible(V2 p, float r) const {
    V2 s = S(p); float rr = r * ppm;
    return s.x + rr >= 0 && s.x - rr < R->W && s.z + rr >= 0 && s.z - rr < R->H;
  }
  void tri(V2 a, V2 b, V2 cc, uint32_t col) {
    V2 p[3] = {S(a), S(b), S(cc)};
    float area = (p[1].x - p[0].x) * (p[2].z - p[0].z) - (p[1].z - p[0].z) * (p[2].x - p[0].x);
    if (std::fabs(area) < 1e-6f) return;
    if (area < 0) std::swap(p[1], p[2]);
    int x0 = std::max(0, (int)std::floor(std::min({p[0].x, p[1].x, p[2].x})));
    int x1 = std::min(R->W - 1, (int)std::ceil(std::max({p[0].x, p[1].x, p[2].x})));
    int y0 = std::max(0, (int)std::floor(std::min({p[0].z, p[1].z, p[2].z})));
    int y1 = std::min(R->H - 1, (int)std::ceil(std::max({p[0].z, p[1].z, p[2].z})));
    for (int y = y0; y <= y1; y++) {
      float py = y + 0.5f;
      for (int x = x0; x <= x1; x++) {
        float px = x + 0.5f;
        bool in = true;
        for (int k = 0; k < 3 && in; k++) {
          V2 a2 = p[k], b2 = p[(k + 1) % 3];
          if ((b2.x - a2.x) * (py - a2.z) - (b2.z - a2.z) * (px - a2.x) < 0) in = false;
        }
        if (in) R->px[y * R->W + x] = col;
      }
    }
  }
  void poly(const std::vector<V2>& ring, const std::vector<int>& t, uint32_t col) {
    for (size_t i = 0; i + 2 < t.size(); i += 3) tri(ring[t[i]], ring[t[i + 1]], ring[t[i + 2]], col);
  }
  void disc(V2 p, float r, uint32_t col, int n = 10) {
    for (int i = 0; i < n; i++) {
      float a0 = 2 * PI * i / n, a1 = 2 * PI * (i + 1) / n;
      tri(p, p + V2{std::cos(a0) * r, std::sin(a0) * r}, p + V2{std::cos(a1) * r, std::sin(a1) * r}, col);
    }
  }
  void thick(const std::vector<V2>& pts, float w, uint32_t col, bool joints = true) {
    for (size_t i = 0; i + 1 < pts.size(); i++) {
      V2 d = unit(pts[i + 1] - pts[i]), n = leftOf(d) * (w * 0.5f);
      tri(pts[i] + n, pts[i + 1] + n, pts[i + 1] - n, col); tri(pts[i] + n, pts[i + 1] - n, pts[i] - n, col);
      if (joints && i > 0) disc(pts[i], w * 0.5f, col, 8);
    }
  }
};

inline uint32_t poiColor(int k) {
  static const uint32_t c[] = {0xd8312a, 0xff8a1e, 0x1f9d55, 0xe0569b, 0x3a6fd8, 0x7a5cc8, 0x2aa7b8, 0x8a5a2b, 0x2f8a3a, 0xb08a30};
  return k >= 0 && k < PK_N ? c[k] : 0x888888;
}
inline uint32_t areaColor(int k) {
  static const uint32_t c[] = {0x8cc4ec, 0xb9df9e, 0xc8e6b0, 0xd2cec6, 0xeee2c4, 0xdcdcdc, 0xcfd8c4};
  return k >= 0 && k < AK_N ? c[k] : 0xdddddd;
}

// A: 上から見た地図。route / goal は大きい表示のときだけ（VLA の入力には描かない）
struct MapOpts { const std::vector<V2>* trail = nullptr; const std::vector<Leg>* route = nullptr; V2 goal{0, 0}; bool hasGoal = false; bool robot = false; float robotH = 0; };
inline void drawMapA(Raster& R, const City& c, V2 center, float heading, float pixPerM, float ax, float ay, const MapOpts& o = {}) {
  Map2D M; M.setup(R, center, heading, pixPerM, ax, ay);
  std::fill(R.px.begin(), R.px.end(), rgb(0xebe7de));
  float view = std::sqrt((float)(R.W * R.W + R.H * R.H)) / pixPerM;
  auto near = [&](V2 p, float r) { return len(p - center) < view + r; };
  for (auto& a : c.area) if (near(a.ring[0], 400)) M.poly(a.ring, a.tri, rgb(areaColor(a.kind)));
  for (auto& l : c.line) if (l.kind == 1 && near(l.pts[0], 3000)) M.thick(l.pts, l.width, rgb(0x8cc4ec));
  // 道: 縁取り → 中身（太い順）
  for (int pass = 0; pass < 2; pass++)
    for (int k = RK_FOOT; k >= RK_MAJOR; k--)
      for (auto& e : c.rroad) {
        if (e.kind != k || !M.visible(e.c, e.r)) continue;
        static const uint32_t fill[] = {0xf6cf6a, 0xfbe7a3, 0xffffff, 0xf3efe6};
        if (pass == 0) M.thick(e.pts, e.width + 1.2f, rgb(k == RK_FOOT ? 0xc9bfae : 0xb4aa98));
        else M.thick(e.pts, e.width, rgb(fill[k]));
      }
  for (auto& l : c.line)
    if (l.kind != 1 && near(l.pts[0], 3000)) { M.thick(l.pts, 3.5f, rgb(l.kind == 2 ? 0x55606b : 0x6d6d6d)); M.thick(l.pts, 1.2f, rgb(0xf0f0f0), false); }
  for (auto& b : c.bldg) if (M.visible(b.c, b.r)) M.poly(b.ring, b.tri, rgb(b.h > 12 ? 0xb9b0a3 : 0xcfc6b8));
  for (auto& p : c.poi) if (M.visible(p.p, 3)) { M.disc(p.p, 2.6f, rgb(0xffffff), 8); M.disc(p.p, 1.9f, rgb(poiColor(p.kind)), 8); }
  if (o.route) {
    for (auto& lg : *o.route) {
      const Edge& e = c.edge[lg.e];
      if (M.visible(e.at(e.len * 0.5f), e.len * 0.5f + 20)) M.thick(e.pts, std::max(1.6f, 4.f / pixPerM), rgb(0x2f7cf6));
    }
  }
  if (o.trail && o.trail->size() > 1) M.thick(*o.trail, std::max(1.0f, 3.f / pixPerM), rgb(0xff8a1e));
  if (o.hasGoal) { M.disc(o.goal, 3.2f, rgb(0xffffff)); M.disc(o.goal, 2.4f, rgb(0xd8312a)); }
  if (o.robot) {
    V2 f = {std::cos(o.robotH), std::sin(o.robotH)}, lf = leftOf(f);
    float s = std::max(1.2f, 9.f / pixPerM);
    M.tri(center + f * (1.4f * s), center - f * (0.8f * s) + lf * (0.9f * s), center - f * (0.8f * s) - lf * (0.9f * s), rgb(0x1b1b1b));
    M.tri(center + f * (1.0f * s), center - f * (0.5f * s) + lf * (0.6f * s), center - f * (0.5f * s) - lf * (0.6f * s), rgb(0x34c3ff));
  }
}

// ---------------------------------------------------------------- B: 3D
inline Light cityLight() {
  Light l = defaultLight();
  l.grass0 = hexc(0xbdb6a8); l.grass1 = hexc(0xc4bdaf); l.fog = hexc(0xd9e1e8); l.fogFar = 120;
  return l;
}
inline Col bldgColor(int i) {
  static const uint32_t c[] = {0xe9e2d4, 0xd8cbb5, 0xc9c9c4, 0xe6d3c0, 0xbfc6cc, 0xd9d3c3, 0xf0ebe0, 0xc4b39c, 0xa9b4ba, 0xdcc9a8};
  return hexc(c[(i * 2654435761u >> 7) % 10]);
}

inline void drawPole(Raster& R, V2 p, float h, Col col, float sz) {
  R.box(p, {1, 0}, 0.12f, 0.12f, 0, h, hexc(0x7d8288));
  R.box(p, {1, 0}, sz, sz, h, h + sz, col);
}

// 人型ロボット（高さ約 1.55 m）。歩いた距離に合わせて脚と腕を振る
inline void drawHumanoid(Raster& R, const Robot& rb) {
  V2 f = rb.fwd(), l = leftOf(f), p = rb.pos();
  float ph = rb.stride * 2 * PI / 1.3f, sw = std::sin(ph) * 0.17f * std::min(1.f, rb.v / 0.8f);
  Col white = hexc(0xeef1f4), gray = hexc(0x9aa3ad), dark = hexc(0x2a2f36), blue = hexc(0x2f9cff);
  for (float s : {-1.f, 1.f}) {
    float d = sw * s;
    R.box(p + l * (0.11f * s) + f * d, f, 0.16f, 0.13f, 0.0f, 0.10f, dark);       // 足
    R.box(p + l * (0.11f * s) + f * (d * 0.8f), f, 0.13f, 0.12f, 0.08f, 0.80f, gray);  // 脚
    R.box(p + l * (0.28f * s) - f * (d * 0.9f), f, 0.11f, 0.10f, 0.80f, 1.24f, gray);  // 腕（脚と逆に振る）
  }
  R.box(p, f, 0.26f, 0.40f, 0.78f, 1.28f, white);                    // 胴
  R.box(p + f * 0.135f, f, 0.02f, 0.22f, 1.02f, 1.18f, blue);         // 胸のランプ
  R.box(p, f, 0.10f, 0.10f, 1.28f, 1.34f, dark);                      // 首
  R.box(p, f, 0.26f, 0.24f, 1.34f, 1.58f, white);                     // 頭
  R.box(p + f * 0.13f, f, 0.02f, 0.20f, 1.42f, 1.50f, hexc(0x15232f)); // 顔のバイザー
  R.box(p + f * 0.141f, f, 0.01f, 0.14f, 1.44f, 1.48f, blue);
}

inline void drawCityB(Raster& R, const City& c, const Robot* robot, float range = 95) {
  R.lt = cityLight();
  R.cam.farZ = range + 20;
  R.background();
  V2 cp = {R.cam.pos.x, R.cam.pos.z}, cf = unit(V2{R.cam.F.x, R.cam.F.z});
  auto seen = [&](V2 p, float r) { V2 d = p - cp; float L = len(d); return L < range + r && (dot(d, cf) > -r - 2); };
  // 面
  for (auto& a : c.area) {
    bool any = false; for (auto& p : a.ring) if (seen(p, 30)) { any = true; break; }
    if (!any) continue;
    Col col = hexc(areaColor(a.kind));
    for (size_t i = 0; i + 2 < a.tri.size(); i += 3) {
      V2 p0 = a.ring[a.tri[i]], p1 = a.ring[a.tri[i + 1]], p2 = a.ring[a.tri[i + 2]];
      R.tri({p0.x, 0, p0.z}, {p1.x, 0, p1.z}, {p2.x, 0, p2.z}, col, 5e-5f);
    }
  }
  // 川・線路
  for (auto& l : c.line) {
    for (size_t i = 0; i + 1 < l.pts.size(); i++) {
      V2 a = l.pts[i], b = l.pts[i + 1];
      if (!seen(a, len(b - a) + 20)) continue;
      V2 d = unit(b - a), n = leftOf(d);
      if (l.kind == 1) {
        float w = l.width * 0.5f;
        R.quad({a.x + n.x * w, 0, a.z + n.z * w}, {b.x + n.x * w, 0, b.z + n.z * w}, {b.x - n.x * w, 0, b.z - n.z * w}, {a.x - n.x * w, 0, a.z - n.z * w}, hexc(0x6fa6cf), 1e-4f);
        continue;
      }
      // 線路: 0 地面, 2 高架・橋（桁と橋脚。下を道がくぐれる）, 3 盛り土
      float y = l.kind == 2 ? 6.0f : l.kind == 3 ? 2.5f : 0.0f, w = 3.0f;
      V2 mid = (a + b) * 0.5f; float L = len(b - a);
      if (l.kind == 2) {
        R.box(mid, d, L + 0.2f, 2 * w + 1.0f, y - 1.0f, y, hexc(0x9da3a8));          // 桁

      } else if (l.kind == 3) {
        for (float s : {-1.f, 1.f}) {  // 盛り土の斜面
          V2 t0 = a + n * (s * w), t1 = b + n * (s * w), g0 = a + n * (s * (w + 3)), g1 = b + n * (s * (w + 3));
          R.quad({t0.x, y, t0.z}, {t1.x, y, t1.z}, {g1.x, 0, g1.z}, {g0.x, 0, g0.z}, hexc(0x7d9a6a));
        }
      }
      R.quad({a.x + n.x * w, y + 0.01f, a.z + n.z * w}, {b.x + n.x * w, y + 0.01f, b.z + n.z * w}, {b.x - n.x * w, y + 0.01f, b.z - n.z * w}, {a.x - n.x * w, y + 0.01f, a.z - n.z * w}, hexc(0x8b8278), 1e-4f);
      for (float s : {-0.75f, 0.75f}) {  // レール
        V2 q0 = a + n * s, q1 = b + n * s, m = n * 0.06f;
        R.quad({q0.x + m.x, y + 0.02f, q0.z + m.z}, {q1.x + m.x, y + 0.02f, q1.z + m.z}, {q1.x - m.x, y + 0.02f, q1.z - m.z}, {q0.x - m.x, y + 0.02f, q0.z - m.z}, hexc(0x4a4a4a), 3e-4f);
      }
    }
  }
  for (V2 p : c.piers) if (seen(p, 2) && len(p - cp) < 90) R.box(p, {1, 0}, 1.4f, 1.4f, 0, 5.0f, hexc(0x8b9196));  // 橋脚
  // 道（見た目用の全部の線。継ぎ目と交差点は頂点ごとの円で埋める）
  static const uint32_t roadCol[] = {0x5b5e63, 0x63666b, 0x6e7176, 0xa8a196};
  for (const RRoad& e : c.rroad) {
    if (!seen(e.c, e.r)) continue;
    Col col = hexc(roadCol[e.kind]);
    float zb = 2e-4f + 1e-5f * (3 - e.kind), hw = e.width * 0.5f;
    for (size_t k = 0; k + 1 < e.pts.size(); k++) {
      V2 a = e.pts[k], b = e.pts[k + 1];
      if (!seen(a, len(b - a) + e.width)) continue;
      V2 d = unit(b - a), n = leftOf(d) * hw;
      R.quad({a.x + n.x, 0, a.z + n.z}, {b.x + n.x, 0, b.z + n.z}, {b.x - n.x, 0, b.z - n.z}, {a.x - n.x, 0, a.z - n.z}, col, zb);
      if (e.kind <= RK_MID) {
        for (float s : {-1.f, 1.f}) {
          V2 o0 = leftOf(d) * (s * (hw - 0.35f)), o1 = leftOf(d) * (s * (hw - 0.5f));
          R.quad({a.x + o0.x, 0, a.z + o0.z}, {b.x + o0.x, 0, b.z + o0.z}, {b.x + o1.x, 0, b.z + o1.z}, {a.x + o1.x, 0, a.z + o1.z}, hexc(0xe8e8e8), zb + 1e-4f);
        }
      }
    }
    for (size_t k = 0; k < e.pts.size(); k++) {
      V2 p = e.pts[k];
      if (!seen(p, hw) || len(p - cp) > 70) continue;
      for (int q = 0; q < 8; q++) {
        float a0 = 2 * PI * q / 8, a1 = 2 * PI * (q + 1) / 8;
        R.tri({p.x, 0, p.z}, {p.x + std::cos(a0) * hw, 0, p.z + std::sin(a0) * hw}, {p.x + std::cos(a1) * hw, 0, p.z + std::sin(a1) * hw}, col, zb - 1e-5f);
      }
    }
  }
  // 建物
  Col roof = hexc(0x8c8c8c);
  for (int i = 0; i < (int)c.bldg.size(); i++) {
    const Building& b = c.bldg[i];
    if (!seen(b.c, b.r)) continue;
    Col col = bldgColor(i);
    float dcam = len(b.c - cp);
    size_t n = b.ring.size();
    for (size_t k = 0; k < n; k++) {
      V2 p0 = b.ring[k], p1 = b.ring[(k + 1) % n];
      V2 mid = (p0 + p1) * 0.5f, nn = leftOf(unit(p1 - p0));
      if (dot(nn, mid - b.c) < 0) nn = nn * -1;
      if (dot(nn, cp - mid) <= 0) continue;
      V3 nrm{nn.x, 0, nn.z};
      R.quad({p0.x, 0, p0.z}, {p1.x, 0, p1.z}, {p1.x, b.h, p1.z}, {p0.x, b.h, p0.z}, R.shade(col, nrm));
      if (dcam < 70 && len(p1 - p0) > 2.5f) {  // 窓の帯（階ごと）
        V2 o = nn * 0.03f; V2 q0 = p0 + o + unit(p1 - p0) * 0.6f, q1 = p1 + o - unit(p1 - p0) * 0.6f;
        Col win = R.shade(hexc(0x5f7487), nrm);
        for (float y = 1.0f; y + 1.4f < b.h; y += 3.0f)
          R.quad({q0.x, y, q0.z}, {q1.x, y, q1.z}, {q1.x, y + 1.2f, q1.z}, {q0.x, y + 1.2f, q0.z}, win, 1e-3f);
      }
    }
    if (R.cam.pos.y < b.h) continue;  // 屋根は上から見えるときだけ
    for (size_t k = 0; k + 2 < b.tri.size(); k += 3) {
      V2 p0 = b.ring[b.tri[k]], p1 = b.ring[b.tri[k + 1]], p2 = b.ring[b.tri[k + 2]];
      R.tri({p0.x, b.h, p0.z}, {p1.x, b.h, p1.z}, {p2.x, b.h, p2.z}, roof);
    }
  }
  // 目印（色つきの看板）
  for (auto& p : c.poi) if (seen(p.p, 2) && len(p.p - cp) < 70) drawPole(R, p.p, p.kind == PK_STATION ? 4.0f : 2.4f, hexc(poiColor(p.kind)), p.kind == PK_STATION ? 1.4f : 0.7f);
  if (robot) drawHumanoid(R, *robot);
}

// ---------------------------------------------------------------- カメラと VLA の入力
constexpr int A_W = 64, A_H = 64;     // A の入力: 40 m 四方、ロボットは下から 1/4 の位置
constexpr float A_PPM = 1.6f;
constexpr int B_W = 128, B_H = 64;    // B の入力: ロボット目線

inline void robotCamera(Camera& cam, const Robot& r) {
  V2 f = r.fwd();
  cam.pos = {r.x + f.x * 0.2f, 1.45f, r.z + f.z * 0.2f};  // 人型ロボットの目の高さ
  cam.yaw = r.h; cam.pitch = -0.10f; cam.fovy = 55 * PI / 180; cam.nearZ = 0.2f;
}
inline void chaseCamera(Camera& cam, const Robot& r, float& sy) {
  sy += wrapPi(r.h - sy) * 0.15f;
  V2 f = {std::cos(sy), std::sin(sy)};
  cam.pos = {r.x - f.x * 4.0f, 2.7f, r.z - f.z * 4.0f};
  cam.yaw = sy; cam.pitch = -0.28f; cam.fovy = 60 * PI / 180; cam.nearZ = 0.2f;
}

// 2 倍で描いて平均で縮め、RGB の uint8 にする
inline void downsample(const Raster& R, int W, int H, uint8_t* out) {
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++) {
      int acc[3] = {0, 0, 0};
      for (int dy = 0; dy < 2; dy++) for (int dx = 0; dx < 2; dx++) {
        uint32_t p = R.px[(y * 2 + dy) * R.W + x * 2 + dx];
        acc[0] += p & 255; acc[1] += (p >> 8) & 255; acc[2] += (p >> 16) & 255;
      }
      uint8_t* o = out + (y * W + x) * 3;
      for (int k = 0; k < 3; k++) o[k] = (uint8_t)((acc[k] + 2) / 4);
    }
}
struct Eyes {
  Raster ra, rb;
  Eyes() { ra.resize(A_W * 2, A_H * 2); rb.resize(B_W * 2, B_H * 2); }
  void captureA(const City& c, const Robot& r, uint8_t* out) {
    drawMapA(ra, c, r.pos(), r.h, A_PPM * 2, A_W, A_H * 2 * 0.75f);
    downsample(ra, A_W, A_H, out);
  }
  void captureB(const City& c, const Robot& r, uint8_t* out) {
    robotCamera(rb.cam, r);
    drawCityB(rb, c, nullptr, 90);
    downsample(rb, B_W, B_H, out);
  }
};

}  // namespace wv
