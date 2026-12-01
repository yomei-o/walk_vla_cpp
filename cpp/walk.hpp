// walk.hpp — 街を歩くロボット、指示の意味（お手本が従う正解）、目的地までの経路計画。
//
// 指示（VLA が言葉から読み取るもの）:
//   まっすぐ   交差点ではいちばんまっすぐな道へ。まっすぐな道がなければ交差点の手前で止まって待つ
//   次を右/左  次に右（左）へ曲がれる角で曲がる。曲がったら「まっすぐ」に戻る（経路計画・画面側が判断）
//   止まる     その場で止まる
//   引き返す   その場で向きを変えて、来た道を戻る
// 道の分かれ方は「入ってきた向きに対する出ていく向きの角度」で決める。左が正。
//   |θ| < 35° まっすぐ、35°〜155° 左、-155°〜-35° 右、それより後ろ向きは選ばない
// 歩く位置は道の左側（道幅に応じて中心から左へずらす）。
#pragma once
#include "city.hpp"

namespace wv {

enum Cmd { C_STRAIGHT = 0, C_RIGHT, C_LEFT, C_STOP, C_UTURN, N_CMD };
inline const char* cmdName(int c) {
  static const char* n[] = {"まっすぐ", "次の角を右", "次の角を左", "止まる", "引き返す"};
  return c >= 0 && c < N_CMD ? n[c] : "?";
}
inline const char* cmdPhrase(int c) {  // 経路計画が出す決まった言い方
  static const char* n[] = {"まっすぐ進んで", "次の角を右に曲がって", "次の角を左に曲がって", "止まって", "引き返して"};
  return n[c];
}

constexpr float WALK_V = 1.4f, TURN_V = 0.9f, MAX_W = 1.5f;
constexpr float STRAIGHT_DEG = 35, BACK_DEG = 155, TURN_MAX_DEG = 140;  // 140° を超える折り返しは「角」に数えない

// 向きつきの道（e を a→b に通るなら fwd）
struct Leg {
  int e = -1; bool fwd = true;
  int from(const City& c) const { return fwd ? c.edge[e].a : c.edge[e].b; }
  int to(const City& c) const { return fwd ? c.edge[e].b : c.edge[e].a; }
  float len(const City& c) const { return c.edge[e].len; }
  V2 at(const City& c, float s) const { const Edge& E = c.edge[e]; return E.at(fwd ? s : E.len - s); }
  V2 tangent(const City& c, float s) const { const Edge& E = c.edge[e]; V2 t = E.tangent(fwd ? s : E.len - s); return fwd ? t : t * -1; }
  bool operator==(const Leg& o) const { return e == o.e && fwd == o.fwd; }
};
inline Leg legFrom(const City& c, int e, int node) { return Leg{e, c.edge[e].a == node}; }
inline float sideOffset(const City& c, int e) { return std::clamp(c.edge[e].width * 0.5f - 0.9f, 0.f, 4.f); }

// 入ってきた道の終わりの向きと、出ていく道のはじめの向き
inline V2 inDir(const City& c, const Leg& l) { float L = l.len(c); return unit(l.at(c, L) - l.at(c, std::max(0.f, L - 6))); }
inline V2 outDir(const City& c, const Leg& l) { return unit(l.at(c, std::min(l.len(c), 6.f)) - l.at(c, 0)); }
inline float turnAngle(V2 in, V2 out) { return std::atan2(dot(out, leftOf(in)), dot(out, in)) * 180 / PI; }

struct Branch { Leg leg; float deg; };
// 節 node に leg で入ってきたときの分かれ道（短い行き止まりと、ほぼ後ろ向きは除く）
inline std::vector<Branch> branches(const City& c, const Leg& in) {
  std::vector<Branch> v;
  int n = in.to(c);
  V2 d = inDir(c, in);
  for (int e : c.adj[n]) {
    if (e == in.e || c.edge[e].spur) continue;
    Leg o = legFrom(c, e, n);
    float a = turnAngle(d, outDir(c, o));
    if (std::fabs(a) > BACK_DEG) continue;
    v.push_back({o, a});
  }
  return v;
}
// 「まっすぐ」のときに選ぶ道（なければ e = -1）
inline Leg straightChoice(const std::vector<Branch>& br) {
  if (br.size() == 1) return br[0].leg;  // 1 本しかなければ曲がっていても道なり
  Leg best; float bd = STRAIGHT_DEG;
  for (auto& b : br) if (std::fabs(b.deg) < bd) { bd = std::fabs(b.deg); best = b.leg; }
  return best;
}
// 右（side = -1）/ 左（+1）へ曲がれる道のうち 90° にいちばん近いもの。角として数えるのは分かれ道が 2 本以上のときだけ
inline Leg turnChoice(const std::vector<Branch>& br, int side) {
  if (br.size() < 2) return Leg{};
  // 「まっすぐ」で選ばれる道以外で、20°〜140° そちらへ曲がる道（ゆるい分かれ道も「右/左」で言えるように）
  Leg st = straightChoice(br), best; float bd = 1e9f;
  for (auto& b : br) {
    if (b.leg == st) continue;
    float a = b.deg * side;
    if (a >= 20 && a <= TURN_MAX_DEG && std::fabs(a - 90) < bd) { bd = std::fabs(a - 90); best = b.leg; }
  }
  return best;
}

// ---------------------------------------------------------------- ロボット
struct Robot {
  float x = 0, z = 0, h = 0, v = 0, w = 0;  // w: 左回りが正の角速度
  float stride = 0;                          // 歩いた距離（脚の振りの位相に使う）
  V2 pos() const { return {x, z}; }
  V2 fwd() const { return {std::cos(h), std::sin(h)}; }
  void step(float vCmd, float wCmd, float dt) {
    vCmd = std::clamp(vCmd, 0.f, 2.5f); wCmd = std::clamp(wCmd, -MAX_W, MAX_W);
    v += std::clamp(vCmd - v, -2.0f * dt, 1.5f * dt);
    w += std::clamp(wCmd - w, -4.0f * dt, 4.0f * dt);
    h -= w * dt;  // 左回り = 前方ベクトルが左へ = h が減る向き（geom.hpp の左の定義に合わせる）
    x += std::cos(h) * v * dt; z += std::sin(h) * v * dt;
    stride += std::max(v, std::fabs(w) * 0.25f) * dt;
  }
};

// ---------------------------------------------------------------- お手本（グラフと自分の位置を正確に知っている）
struct Expert {
  std::vector<Leg> plan;  // plan[0] が今いる道
  float s = 0;            // plan[0] の上の位置
  int cmd = C_STRAIGHT, planCmd = -1;
  Leg turnLeg;            // 右/左の指示で曲がると決めた道
  bool stopAtEnd = false; // 計画の終わりで止まる（行き止まり・まっすぐ行けない）
  bool turned = false;    // 右/左の指示で実際に曲がり終えた
  float uturnH = 0; bool uturning = false;
  int relocs = 0;         // 計画の道から外れて位置を探し直した回数（はじめの 1 回は数えない）

  // ロボットの位置から今いる道を決め直す（向きの合う方向に）
  void localize(const City& c, const Robot& r) {
    float ss, d; int e = c.nearestEdge(r.pos(), ss, d);
    if (e < 0) return;
    if (!plan.empty()) relocs++;
    // 曲がる角を決めたのに曲がらずに外れたら、そこから見た「次の角」を数え直す
    if ((cmd == C_RIGHT || cmd == C_LEFT) && !turned) turnLeg = Leg{};
    Leg l{e, true};
    if (dot(c.edge[e].tangent(ss), r.fwd()) < 0) { l.fwd = false; ss = c.edge[e].len - ss; }
    plan.assign(1, l); s = ss; planCmd = -1; stopAtEnd = false;
  }
  // 指示に従って、plan の最後の道の先を決める
  void extend(const City& c) {
    const Leg& last = plan.back();
    auto br = branches(c, last);
    Leg nx;
    if (cmd == C_RIGHT || cmd == C_LEFT) {
      if (turnLeg.e < 0) {  // まだ曲がる先を決めていない
        Leg t = turnChoice(br, cmd == C_RIGHT ? -1 : +1);
        if (t.e >= 0) { turnLeg = t; nx = t; }
      }
      if (nx.e < 0) nx = straightChoice(br);
    } else nx = straightChoice(br);
    if (nx.e < 0) { stopAtEnd = true; return; }
    plan.push_back(nx);
  }
  void setCmd(const City& c, int k) {
    if (k == cmd) return;
    cmd = k; turned = false; turnLeg = Leg{};
    if (!plan.empty()) plan.resize(1);
    stopAtEnd = false; uturning = false;
    if (k == C_UTURN && !plan.empty()) {  // 今の道を逆向きに
      Leg l = plan[0]; l.fwd = !l.fwd; float L = l.len(c);
      plan.assign(1, l); s = L - s; uturning = true;
      uturnH = std::atan2(l.tangent(c, s).z, l.tangent(c, s).x);
    }
  }
  // 1 ステップぶんの正解の (速度, 角速度)
  void act(const City& c, const Robot& r, float& vOut, float& wOut) {
    if (plan.empty()) localize(c, r);
    if (plan.empty()) { vOut = wOut = 0; return; }
    // 今の道の上の位置。終わりを越えたら次の道へ
    for (int it = 0; it < 4; it++) {
      const Edge& E = c.edge[plan[0].e];
      float d, ss = E.project(r.pos(), d);
      s = plan[0].fwd ? ss : E.len - ss;
      if (d > 6) { localize(c, r); continue; }
      if (s >= plan[0].len(c) - 4.0f && plan.size() > 1) {
        // 終わりまで来たか、角の手前でも次の道の方が近ければ乗り換える
        const Edge& E2 = c.edge[plan[1].e]; float d2; E2.project(r.pos(), d2);
        if ((s >= plan[0].len(c) - 0.3f && d2 <= d + 0.5f) || d2 + 0.2f < d) {
          if (plan[1] == turnLeg) turned = true;
          plan.erase(plan.begin()); continue;
        }
      }
      break;
    }
    if (cmd == C_STOP) { vOut = 0; wOut = 0; return; }
    if (uturning) {
      float err = wrapPi(uturnH - r.h);
      if (std::fabs(err) > 0.35f) { vOut = 0; wOut = 1.2f; return; }  // 左回りでその場で向きを変える
      uturning = false;
    }
    // 先を 15 m ぶん決めておく
    float ahead = plan[0].len(c) - s;
    for (size_t i = 1; i < plan.size(); i++) ahead += plan[i].len(c);
    while (ahead < 15 && !stopAtEnd && plan.size() < 12) { size_t n0 = plan.size(); extend(c); if (plan.size() == n0) break; ahead += plan.back().len(c); }
    // 3 m 先の点（道の左側）を追う
    // 内回りの角では道に沿って 3 m 先の点がロボットのすぐそばに来てしまうので、2.5 m 以上離れるまで先へずらす
    auto target = [&](float Ld) {
      float rem = s + Ld; size_t i = 0;
      while (i + 1 < plan.size() && rem > plan[i].len(c)) { rem -= plan[i].len(c); i++; }
      rem = std::min(rem, plan[i].len(c));
      V2 tp = plan[i].at(c, rem), tt = plan[i].tangent(c, rem);
      // 交差点の前後 6 m では左へのずらしを 0 へ（角の内側で目標が後ろに回り込まないように）
      float L = plan[i].len(c), taper = std::clamp(std::min(rem, L - rem) / 6.0f, 0.f, 1.f);
      return tp + leftOf(tt) * (sideOffset(c, plan[i].e) * taper);
    };
    V2 T = target(3.0f);
    for (float Ld = 3.5f; Ld <= 12 && len(T - r.pos()) < 2.5f; Ld += 0.5f) T = target(Ld);
    V2 rel = T - r.pos(), f = r.fwd(), l = leftOf(f);
    float a = dot(rel, f), b = dot(rel, l);
    float v = WALK_V;
    // 曲がり角の手前では少しゆっくり、止まる場所の手前では止まる
    float toEnd = plan[0].len(c) - s;
    if (plan.size() > 1) {
      float deg = std::fabs(turnAngle(inDir(c, plan[0]), outDir(c, plan[1])));
      if (deg > STRAIGHT_DEG && toEnd < 6) v = TURN_V;
    }
    if (stopAtEnd) {
      float rest = 0; for (size_t k = 1; k < plan.size(); k++) rest += plan[k].len(c);
      float dist = toEnd + rest - 2.5f;
      v = std::min(v, std::sqrt(2 * 0.8f * std::max(0.f, dist)));
      if (dist < 0.2f) v = 0;
    }
    if (a < 0.3f || std::fabs(std::atan2(b, a)) > 1.0f) {  // 目標が横・後ろ: その場で向きを変える
      vOut = std::min(v, 0.3f); wOut = b >= 0 ? 1.2f : -1.2f; return;
    }
    float k = 2 * b / std::max(0.25f, a * a + b * b);
    vOut = v; wOut = std::clamp(std::max(v, 0.5f) * k, -MAX_W, MAX_W);
  }
  bool uturnDone() const { return cmd == C_UTURN && !uturning; }
};

// ---------------------------------------------------------------- 経路計画（目的地 → 指示の列）
struct Planner {
  int goal = -1;          // 目的地の節
  V2 goalPos{0, 0};
  std::vector<Leg> route; // 今いる道の次から目的地まで
  bool arrived = false;

  // ダイクストラ（節から節）
  std::vector<int> shortest(const City& c, int src, int dst) const {
    std::vector<float> dist(c.node.size(), 1e30f); std::vector<int> prevE(c.node.size(), -1);
    std::vector<std::pair<float, int>> heap; dist[src] = 0; heap.push_back({0, src});
    auto cmp = [](auto& a, auto& b) { return a.first > b.first; };
    while (!heap.empty()) {
      std::pop_heap(heap.begin(), heap.end(), cmp); auto [d, u] = heap.back(); heap.pop_back();
      if (d > dist[u]) continue;
      if (u == dst) break;
      for (int e : c.adj[u]) {
        int v = c.other(e, u); float nd = d + c.edge[e].len;
        if (nd < dist[v]) { dist[v] = nd; prevE[v] = e; heap.push_back({nd, v}); std::push_heap(heap.begin(), heap.end(), cmp); }
      }
    }
    std::vector<int> edges;
    if (dist[dst] >= 1e29f) return edges;
    for (int v = dst; v != src; ) { int e = prevE[v]; edges.push_back(e); v = c.other(e, v); }
    std::reverse(edges.begin(), edges.end());
    return edges;
  }
  void setGoal(const City& c, V2 p) { goal = c.nearestNode(p); goalPos = c.node[goal]; arrived = false; route.clear(); }
  // 今いる道 cur（位置 s）から、次に出す指示
  int command(const City& c, const Leg& cur, float s, const Robot& r) {
    if (goal < 0) return C_STRAIGHT;
    if (len(r.pos() - goalPos) < 6) { arrived = true; return C_STOP; }
    // 経路を引き直す（今の道の行き先から）。目的地が後ろなら引き返す
    int a = cur.to(c), b = cur.from(c);
    auto ea = shortest(c, a, goal), eb = shortest(c, b, goal);
    float la = cur.len(c) - s, lb = s;
    for (int e : ea) la += c.edge[e].len;
    for (int e : eb) lb += c.edge[e].len;
    if (goal == b) lb = s;
    if (goal == a) la = cur.len(c) - s;
    if (lb + 25 < la) return C_UTURN;
    route.clear(); int n = a;
    for (int e : ea) { route.push_back(legFrom(c, e, n)); n = c.other(e, n); }
    // 経路の各節で「まっすぐ」が経路と合うか見て、最初に合わない節で曲がる向きを決める
    Leg in = cur; bool rightBefore = false, leftBefore = false;
    for (const Leg& nx : route) {
      auto br = branches(c, in);
      Leg st = straightChoice(br);
      if (!(st == nx)) {
        float deg = turnAngle(inDir(c, in), outDir(c, nx));
        if (deg < 0) return rightBefore ? C_STRAIGHT : C_RIGHT;
        return leftBefore ? C_STRAIGHT : C_LEFT;
      }
      if (turnChoice(br, -1).e >= 0) rightBefore = true;
      if (turnChoice(br, +1).e >= 0) leftBefore = true;
      in = nx;
    }
    return C_STRAIGHT;
  }
};

}  // namespace wv
