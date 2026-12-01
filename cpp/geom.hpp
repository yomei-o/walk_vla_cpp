// geom.hpp — 2D/3D の小さな道具と、環境に依存しない乱数。
// 座標: Y が上、地面は X-Z 平面。x = 東、z = 南（右手系）。向き h の前方は (cos h, sin h)、左は (sin h, -cos h)。
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include <algorithm>

namespace wv {

constexpr float PI = 3.14159265358979f;

struct Rng {  // 環境に依存しない乱数（学習データの再現性のため std の分布は使わない）
  uint64_t s;
  explicit Rng(uint64_t seed = 1) : s(seed * 0x9E3779B97F4A7C15ull + 0x1234567ull) { next(); next(); }
  uint32_t next() {
    s ^= s >> 12; s ^= s << 25; s ^= s >> 27;
    return (uint32_t)((s * 0x2545F4914F6CDD1Dull) >> 32);
  }
  float uni() { return (next() >> 8) * (1.0f / 16777216.0f); }
  float uni(float a, float b) { return a + (b - a) * uni(); }
  int irange(int n) { return (int)(uni() * n) % n; }
  float normal() {
    float u = std::max(uni(), 1e-7f), v = uni();
    return std::sqrt(-2.0f * std::log(u)) * std::cos(2 * PI * v);
  }
};

struct V2 { float x, z; };
inline V2 operator+(V2 a, V2 b) { return {a.x + b.x, a.z + b.z}; }
inline V2 operator-(V2 a, V2 b) { return {a.x - b.x, a.z - b.z}; }
inline V2 operator*(V2 a, float k) { return {a.x * k, a.z * k}; }
inline float dot(V2 a, V2 b) { return a.x * b.x + a.z * b.z; }
inline float cross(V2 a, V2 b) { return a.x * b.z - a.z * b.x; }
inline float len(V2 a) { return std::sqrt(dot(a, a)); }
inline V2 unit(V2 a) { float l = len(a); return l > 1e-9f ? a * (1 / l) : V2{1, 0}; }
inline V2 leftOf(V2 f) { return {f.z, -f.x}; }
inline float wrapPi(float a) { while (a > PI) a -= 2 * PI; while (a < -PI) a += 2 * PI; return a; }
// 点 p と線分 ab の最短距離と、線分上の位置 t (0..1)
inline float segDist(V2 p, V2 a, V2 b, float& t) {
  V2 ab = b - a; float l2 = dot(ab, ab);
  t = l2 > 1e-12f ? std::clamp(dot(p - a, ab) / l2, 0.f, 1.f) : 0.f;
  return len(p - (a + ab * t));
}

}  // namespace wv
