// web/main.cpp — ブラウザ版。描画はソフトウェア（RGBA を JS が canvas の putImageData で貼るだけ）。
// 運転手: 0 = VLA（学習済みの重みがあるとき）, 1 = お手本, 2 = 手動
// 表示:   0 = A 上から見た地図, 1 = B 後ろから, 2 = B ロボットの目線
#include <emscripten/emscripten.h>
#include <cstdio>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include "cityscene.hpp"
#include "policy.hpp"

using namespace wv;

namespace {
City city;
Robot robot;
Expert expert;
Planner planner;
Policy polA, polB;
bool hasA = false, hasB = false;
Raster screen, inset;
Eyes eyes;
std::vector<uint8_t> inA(A_W* A_H * 3), inB(B_W* B_H * 3);
std::vector<uint32_t> insetPx(B_W* B_H);
int driver = 1, view = 1, keys = 0, cmd = C_STRAIGHT;
bool goalMode = false;
std::string text = "まっすぐ進んで", status;
float chaseYaw = 0, replan = 0, mapPpm = 2.5f, lastV = 0, lastW = 0, doneTimer = 0;
std::string jsonBuf;
std::vector<V2> trail;  // 通った跡（地図に描く）
// B のときに右下に重ねるミニマップ（ロボットの向きが上）
constexpr int MINI = 190; int MINI_X = 0, MINI_Y = 0; float miniPpm = 1.3f;
Raster mini;
float statusT = 0;
void say(const std::string& m) { status = m; statusT = 4; }
const float DT = 0.1f;

// 指示文 → 指示（VLA の重みがなければ、学習用の言い回しの中で文字 n-gram が一番重なるもの）
std::vector<std::pair<std::set<int>, int>> refs;
int classify(const std::string& t, float& score) {
  Policy* P = view == 0 ? (hasA ? &polA : nullptr) : (hasB ? &polB : nullptr);
  if (P) { P->setText(t); auto p = P->cmdProbs(); int k = P->cmdArgmax(); score = p[k]; return k; }
  if (refs.empty())
    for (auto& p : phrases()) if (p.split == 0) { auto v = tokenize(p.text); refs.push_back({std::set<int>(v.begin(), v.end()), p.cmd}); }
  auto v = tokenize(t); std::set<int> q(v.begin(), v.end());
  int best = C_STRAIGHT; score = 0;
  for (auto& [s, c] : refs) {
    int inter = 0; for (int x : q) inter += s.count(x);
    float j = inter / (float)(q.size() + s.size() - inter);
    if (j > score) { score = j; best = c; }
  }
  return best;
}
void setCmd(int c) { cmd = c; expert.setCmd(city, c); }
void placeStart() {
  // 新小岩駅の南口あたりの道
  float s, d; int e = city.nearestEdge({0, 60}, s, d, 200);
  const Edge& E = city.edge[e];
  V2 p = E.at(s), tg = E.tangent(s);
  robot = Robot{}; robot.x = p.x; robot.z = p.z; robot.h = std::atan2(tg.z, tg.x);
  expert = Expert{}; setCmd(C_STOP); chaseYaw = robot.h; trail.clear(); text = cmdPhrase(C_STOP);
  goalMode = false; planner = Planner{};
}
}  // namespace

extern "C" {
EMSCRIPTEN_KEEPALIVE int vd_init(int w, int h) {
  screen.resize(w, h);
  auto rd = [](const char* p) { std::ifstream f(p, std::ios::binary); std::stringstream ss; ss << f.rdbuf(); return ss.str(); };
  if (!city.load(rd("/city.txt"))) return 0;
  std::string a = rd("/policy_A.bin"), b = rd("/policy_B.bin");
  hasA = !a.empty() && polA.load(a.data(), a.size());
  hasB = !b.empty() && polB.load(b.data(), b.size());
  if (!hasA && !hasB) driver = 1;
  placeStart();
  return 1 + (hasA ? 2 : 0) + (hasB ? 4 : 0);
}
// 指示文。目的地への案内は止める
EMSCRIPTEN_KEEPALIVE int vd_set_text(const char* t) {
  text = t; goalMode = false; planner.goal = -1;
  float sc; int c = classify(text, sc);
  setCmd(c);
  return c;
}
EMSCRIPTEN_KEEPALIVE void vd_set_driver(int d) { driver = (d == 0 && !(hasA || hasB)) ? 1 : d; }
EMSCRIPTEN_KEEPALIVE void vd_set_view(int v) { view = v; }
EMSCRIPTEN_KEEPALIVE void vd_set_keys(int k) { keys = k; }
EMSCRIPTEN_KEEPALIVE void vd_zoom(float f) {
  if (view == 0) mapPpm = std::clamp(mapPpm * f, 0.4f, 8.f); else miniPpm = std::clamp(miniPpm * f, 0.3f, 5.f);
}
EMSCRIPTEN_KEEPALIVE void vd_reset() { placeStart(); }
EMSCRIPTEN_KEEPALIVE void vd_set_goal_xy(float x, float z) {
  planner.setGoal(city, {x, z}); goalMode = true; replan = 0; setCmd(C_STRAIGHT);
}
EMSCRIPTEN_KEEPALIVE void vd_set_goal_poi(int i) {
  if (i < 0 || i >= (int)city.poi.size()) return;
  vd_set_goal_xy(city.poi[i].p.x, city.poi[i].p.z);
}
// A の画面をクリック → そこを目的地に
// B のときは右下のミニマップの中だけ
EMSCRIPTEN_KEEPALIVE void vd_click(float sx, float sy) {
  float ax, ay, ppm;
  if (view == 0) { ax = screen.W * 0.5f; ay = screen.H * 0.72f; ppm = mapPpm; }
  else {
    if (sx < MINI_X || sy < MINI_Y || sx >= MINI_X + MINI || sy >= MINI_Y + MINI) return;
    sx -= MINI_X; sy -= MINI_Y; ax = MINI * 0.5f; ay = MINI * 0.68f; ppm = miniPpm;
  }
  V2 f = robot.fwd(), l = leftOf(f);
  V2 p = robot.pos() + l * ((ax - sx) / ppm) + f * ((ay - sy) / ppm);
  vd_set_goal_xy(p.x, p.z);
}
// 名前のある目印の一覧（JSON）
EMSCRIPTEN_KEEPALIVE const char* vd_poi_json() {
  std::ostringstream o; o << "[";
  bool first = true;
  for (int i = 0; i < (int)city.poi.size(); i++) {
    const Poi& p = city.poi[i];
    if (p.name.empty()) continue;
    std::string n; for (char ch : p.name) { if (ch == '"' || ch == '\\') n += '\\'; n += ch; }
    o << (first ? "" : ",") << "{\"i\":" << i << ",\"k\":\"" << poiKindName(p.kind) << "\",\"n\":\"" << n << "\",\"d\":" << (int)len(p.p) << "}";
    first = false;
  }
  o << "]"; jsonBuf = o.str(); return jsonBuf.c_str();
}

EMSCRIPTEN_KEEPALIVE void vd_step(int n) {
  for (int k = 0; k < n; k++) {
    if (goalMode) {
      if ((cmd == C_RIGHT || cmd == C_LEFT) && expert.turned) { setCmd(C_STRAIGHT); text = cmdPhrase(C_STRAIGHT); replan = 0; }
      if (cmd == C_UTURN && expert.uturnDone()) { setCmd(C_STRAIGHT); text = cmdPhrase(C_STRAIGHT); replan = 0; }
      if ((replan -= DT) <= 0 && !expert.plan.empty()) {
        replan = 0.5f;
        int want = planner.command(city, expert.plan[0], expert.s, robot);
        if (want != cmd) { setCmd(want); text = cmdPhrase(want); }
      }
      if (planner.arrived && robot.v < 0.05f) { goalMode = false; say("到着しました"); }
    } else if ((cmd == C_RIGHT || cmd == C_LEFT) && expert.turned) {
      say(cmd == C_RIGHT ? "右に曲がりました → まっすぐに戻します" : "左に曲がりました → まっすぐに戻します");
      setCmd(C_STRAIGHT); text = cmdPhrase(C_STRAIGHT);
    } else if (cmd == C_UTURN && expert.uturnDone()) {
      say("向きを変えました → まっすぐに戻します");
      setCmd(C_STRAIGHT); text = cmdPhrase(C_STRAIGHT);
    }
    if (statusT > 0 && (statusT -= DT) <= 0) status.clear();
    if (trail.empty() || len(trail.back() - robot.pos()) > 1.0f) { trail.push_back(robot.pos()); if (trail.size() > 1500) trail.erase(trail.begin(), trail.begin() + 300); }
    float ev, ew; expert.act(city, robot, ev, ew);
    float v = ev, w = ew;
    if (driver == 0) {
      Policy* P = view == 0 ? &polA : &polB;
      bool ok = view == 0 ? hasA : hasB;
      if (ok) {
        if (view == 0) eyes.captureA(city, robot, inA.data()); else eyes.captureB(city, robot, inB.data());
        P->setText(text); P->act(view == 0 ? inA.data() : inB.data(), robot.v, v, w);
      }
    } else if (driver == 2) {
      v = (keys & 1) ? 1.6f : (keys & 2) ? 0 : std::max(0.f, robot.v - 0.3f);
      w = (keys & 4) ? 1.0f : (keys & 8) ? -1.0f : 0;
    }
    lastV = v; lastW = w;
    robot.step(v, w, DT);
  }
}
EMSCRIPTEN_KEEPALIVE void vd_render() {
  if (view == 0) {
    MapOpts o; o.robot = true; o.robotH = robot.h; o.trail = &trail;
    if (goalMode) { o.route = &planner.route; o.goal = planner.goalPos; o.hasGoal = true; }
    drawMapA(screen, city, robot.pos(), robot.h, mapPpm, screen.W * 0.5f, screen.H * 0.72f, o);
    eyes.captureA(city, robot, inA.data());
    for (int i = 0; i < A_W * A_H; i++) insetPx[i] = inA[i * 3] | (inA[i * 3 + 1] << 8) | (inA[i * 3 + 2] << 16) | 0xff000000u;
  } else {
    if (view == 1) chaseCamera(screen.cam, robot, chaseYaw);
    else { robotCamera(screen.cam, robot); chaseYaw = robot.h; }
    drawCityB(screen, city, view == 1 ? &robot : nullptr, 110);
    // 右下にミニマップ（どこを歩いているか人が分かるように）
    if (mini.W != MINI) mini.resize(MINI, MINI);
    MapOpts o; o.robot = true; o.robotH = robot.h; o.trail = &trail;
    if (goalMode) { o.route = &planner.route; o.goal = planner.goalPos; o.hasGoal = true; }
    drawMapA(mini, city, robot.pos(), robot.h, miniPpm, MINI * 0.5f, MINI * 0.68f, o);
    MINI_X = screen.W - MINI - 10; MINI_Y = screen.H - MINI - 10;
    for (int y = -2; y < MINI + 2; y++)
      for (int x = -2; x < MINI + 2; x++) {
        uint32_t c = (x < 0 || y < 0 || x >= MINI || y >= MINI) ? 0xff1c1c1cu : mini.px[y * MINI + x];
        screen.px[(MINI_Y + y) * screen.W + MINI_X + x] = c;
      }
    eyes.captureB(city, robot, inB.data());
    for (int i = 0; i < B_W * B_H; i++) insetPx[i] = inB[i * 3] | (inB[i * 3 + 1] << 8) | (inB[i * 3 + 2] << 16) | 0xff000000u;
  }
}
EMSCRIPTEN_KEEPALIVE uint32_t* vd_fb() { return screen.px.data(); }
EMSCRIPTEN_KEEPALIVE uint32_t* vd_inset() { return insetPx.data(); }
// 表示用: {cmd, text, status, goal, dist, v, w, x, z, probs[], arrived}
EMSCRIPTEN_KEEPALIVE const char* vd_state() {
  std::ostringstream o;
  auto esc = [](const std::string& s) { std::string r; for (char ch : s) { if (ch == '"' || ch == '\\') r += '\\'; r += ch; } return r; };
  o << "{\"cmd\":" << cmd << ",\"cmdName\":\"" << cmdName(cmd) << "\",\"text\":\"" << esc(text) << "\",\"status\":\"" << esc(status)
    << "\",\"goal\":" << (goalMode ? 1 : 0) << ",\"dist\":" << (goalMode ? (int)len(robot.pos() - planner.goalPos) : -1)
    << ",\"v\":" << robot.v << ",\"w\":" << lastW << ",\"x\":" << robot.x << ",\"z\":" << robot.z << "}";
  jsonBuf = o.str(); return jsonBuf.c_str();
}
}

int main() { return 0; }
