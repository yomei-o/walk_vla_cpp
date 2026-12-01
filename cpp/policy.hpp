// policy.hpp — 歩くロボットの VLA の推論（C++、依存なし）。python/train.py の WalkPolicy と同じ計算。
//   画像 3xHxW → conv5x5/2(24) → conv3x3/2(32) → conv3x3/2(48) → conv3x3(64) → fc 128 ─┐
//   指示文 → 文字 n-gram の埋め込みの平均(32) → 64 ──────────── FiLM（γ, β）────────┴→ [h, 速度] → 64 → (速度, 角速度)
//   指示文側には「どの指示か」を当てる補助の頭もあり、画面に解釈として出す。
// 重みのファイル: "VLAW" 版(1) H W 個数 → float32 の並び。A（上から見た地図 64x64）と B（ロボット目線 128x64）で別の重み。
#pragma once
#include <cstring>
#include <string>
#include "lang.hpp"

namespace wv {

struct Conv { int ci, co, k, st, pad; const float *w, *b; };
struct Lin { int ni, no; const float *w, *b; };
constexpr int EMB = 32, TXT = 64, HID = 128, HID2 = 64;
constexpr float V_SCALE = 2.0f, W_SCALE = 1.5f;

struct Policy {
  int H = 0, W = 0;
  std::vector<float> buf;
  Conv c1, c2, c3, c4;
  Lin fc1, t1, gam, bet, cls, fc2, out;
  const float* emb = nullptr;
  std::vector<float> g, b, logits;
  std::string cachedText = "\x01";
  std::vector<float> x, a, bb;

  bool load(const void* data, size_t bytes) {
    if (bytes < 20 || std::memcmp(data, "VLAW", 4) != 0) return false;
    uint32_t hd[4]; std::memcpy(hd, (const char*)data + 4, 16);
    if (hd[0] != 1 || bytes < 20 + (size_t)hd[3] * 4) return false;
    H = hd[1]; W = hd[2];
    buf.resize(hd[3]); std::memcpy(buf.data(), (const char*)data + 20, (size_t)hd[3] * 4);
    const float* p = buf.data();
    auto take = [&](size_t k) { const float* q = p; p += k; return q; };
    auto conv = [&](int ci, int co, int k, int st) { Conv c{ci, co, k, st, k / 2, nullptr, nullptr}; c.w = take((size_t)co * ci * k * k); c.b = take(co); return c; };
    auto lin = [&](int ni, int no) { Lin l{ni, no, nullptr, nullptr}; l.w = take((size_t)ni * no); l.b = take(no); return l; };
    c1 = conv(3, 24, 5, 2); c2 = conv(24, 32, 3, 2); c3 = conv(32, 48, 3, 2); c4 = conv(48, 64, 3, 1);
    fc1 = lin(64 * (H / 8) * (W / 8), HID);
    emb = take((size_t)VOCAB * EMB);
    t1 = lin(EMB, TXT); gam = lin(TXT, HID); bet = lin(TXT, HID); cls = lin(TXT, N_CMD);
    fc2 = lin(HID + 1, HID2); out = lin(HID2, 2);
    cachedText = "\x01";
    return (size_t)(p - buf.data()) == hd[3];
  }
  static void conv(const Conv& c, const float* in, int H, int W, std::vector<float>& o, int& Ho, int& Wo) {
    Ho = (H + 2 * c.pad - c.k) / c.st + 1; Wo = (W + 2 * c.pad - c.k) / c.st + 1;
    o.assign((size_t)c.co * Ho * Wo, 0);
    for (int co = 0; co < c.co; co++) {
      float* op = &o[(size_t)co * Ho * Wo];
      for (int i = 0; i < Ho * Wo; i++) op[i] = c.b[co];
      for (int ci = 0; ci < c.ci; ci++) {
        const float* ip = in + (size_t)ci * H * W;
        const float* wp = c.w + ((size_t)co * c.ci + ci) * c.k * c.k;
        for (int ky = 0; ky < c.k; ky++)
          for (int kx = 0; kx < c.k; kx++) {
            float wv = wp[ky * c.k + kx];
            for (int y = 0; y < Ho; y++) {
              int iy = y * c.st + ky - c.pad;
              if (iy < 0 || iy >= H) continue;
              const float* row = ip + (size_t)iy * W;
              float* orow = op + (size_t)y * Wo;
              for (int xx = 0; xx < Wo; xx++) {
                int ix = xx * c.st + kx - c.pad;
                if (ix >= 0 && ix < W) orow[xx] += wv * row[ix];
              }
            }
          }
      }
      for (int i = 0; i < Ho * Wo; i++) op[i] = op[i] > 0 ? op[i] : 0;
    }
  }
  static void linear(const Lin& l, const float* in, float* o, bool relu) {
    for (int j = 0; j < l.no; j++) {
      const float* w = l.w + (size_t)j * l.ni;
      float s = l.b[j];
      for (int i = 0; i < l.ni; i++) s += w[i] * in[i];
      o[j] = relu && s < 0 ? 0 : s;
    }
  }
  void setText(const std::string& text) {
    if (text == cachedText) return;
    cachedText = text;
    std::vector<int> ids = tokenize(text);
    float e[EMB] = {0}, t[TXT];
    for (int id : ids) for (int k = 0; k < EMB; k++) e[k] += emb[(size_t)id * EMB + k];
    for (int k = 0; k < EMB; k++) e[k] /= (float)ids.size();
    linear(t1, e, t, true);
    g.resize(HID); b.resize(HID); logits.resize(N_CMD);
    linear(gam, t, g.data(), false); linear(bet, t, b.data(), false); linear(cls, t, logits.data(), false);
  }
  std::vector<float> cmdProbs() const {
    std::vector<float> p(N_CMD);
    float m = -1e30f, s = 0;
    for (float v : logits) m = std::max(m, v);
    for (int i = 0; i < N_CMD; i++) s += p[i] = std::exp(logits[i] - m);
    for (auto& v : p) v /= s;
    return p;
  }
  int cmdArgmax() const { auto p = cmdProbs(); return (int)(std::max_element(p.begin(), p.end()) - p.begin()); }
  // img: H x W x RGB uint8
  void act(const uint8_t* img, float speed, float& v, float& w) {
    x.resize((size_t)3 * H * W);
    for (int y = 0; y < H; y++)
      for (int xx = 0; xx < W; xx++)
        for (int c = 0; c < 3; c++) x[(size_t)c * H * W + y * W + xx] = img[(y * W + xx) * 3 + c] / 255.f - 0.5f;
    int h = H, wd = W, Ho, Wo;
    conv(c1, x.data(), h, wd, a, Ho, Wo); h = Ho; wd = Wo;
    conv(c2, a.data(), h, wd, bb, Ho, Wo); h = Ho; wd = Wo;
    conv(c3, bb.data(), h, wd, a, Ho, Wo); h = Ho; wd = Wo;
    conv(c4, a.data(), h, wd, bb, Ho, Wo);
    float hv[HID + 1], h2[HID2], o[2];
    linear(fc1, bb.data(), hv, true);
    for (int k = 0; k < HID; k++) hv[k] = hv[k] * (1 + g[k]) + b[k];
    hv[HID] = speed / V_SCALE;
    linear(fc2, hv, h2, true);
    linear(out, h2, o, false);
    v = o[0] * V_SCALE; w = o[1] * W_SCALE;
  }
};

}  // namespace wv
