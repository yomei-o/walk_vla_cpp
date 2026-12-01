// walk_tool — 学習データづくり・評価・確認用のコマンドライン。ブラウザ版と同じヘッダを使う。
//   walk_tool render city.txt out_prefix [x z heading]        A・B・追跡視点の絵（PPM）
//   walk_tool texts  out.tsv                                   指示文の一覧とトークン
//   walk_tool gen    city.txt A|B out_prefix episodes seed0 [policy.bin p_policy]
//   walk_tool eval   city.txt A|B policy.bin|expert episodes split [seed0]
//   walk_tool infer  city.txt policy.bin prefix n              データの先頭 n 件に推論（Python との一致確認用）
// 評価用に、北東の一角（x > 250 かつ z < -150）は学習で歩かせない。
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include "cityscene.hpp"
#include "policy.hpp"

using namespace wv;

static std::string readAll(const char* p) {
  std::ifstream f(p, std::ios::binary);
  if (!f) { std::fprintf(stderr, "cannot read %s\n", p); std::exit(1); }
  std::stringstream ss; ss << f.rdbuf(); return ss.str();
}
static void writePPM(const std::string& path, const uint32_t* px, int W, int H) {
  FILE* f = std::fopen(path.c_str(), "wb"); std::fprintf(f, "P6\n%d %d\n255\n", W, H);
  for (int i = 0; i < W * H; i++) { unsigned char c[3] = {(unsigned char)(px[i] & 255), (unsigned char)((px[i] >> 8) & 255), (unsigned char)((px[i] >> 16) & 255)}; std::fwrite(c, 1, 3, f); }
  std::fclose(f);
}
static void writePPM3(const std::string& path, const uint8_t* rgb, int W, int H) {
  FILE* f = std::fopen(path.c_str(), "wb"); std::fprintf(f, "P6\n%d %d\n255\n", W, H); std::fwrite(rgb, 1, (size_t)W * H * 3, f); std::fclose(f);
}
static bool heldOut(V2 p) { return p.x > 250 && p.z < -150; }
static std::vector<int> phrasesOf(int cmd, int split) {
  std::vector<int> v;
  for (int i = 0; i < (int)phrases().size(); i++) if (phrases()[i].cmd == cmd && phrases()[i].split == split) v.push_back(i);
  return v;
}
// 道の上にロボットを置く（向きはどちらか）
static void placeRobot(const City& c, Rng& r, Robot& rb, bool wantHeld) {
  for (int t = 0; t < 1000; t++) {
    int e = r.irange((int)c.edge.size());
    const Edge& E = c.edge[e];
    if (E.spur || E.len < 8) continue;
    float s = r.uni(2, E.len - 2);
    V2 p = E.at(s), tg = E.tangent(s);
    if (heldOut(p) != wantHeld) continue;
    if (r.uni() < 0.5f) tg = tg * -1;
    float off = sideOffset(c, e) + r.uni(-0.6f, 0.6f);
    V2 q = p + leftOf(tg) * off;
    rb = Robot{}; rb.x = q.x; rb.z = q.z; rb.h = std::atan2(tg.z, tg.x) + r.uni(-0.25f, 0.25f);
    rb.v = r.uni(0, WALK_V);
    return;
  }
}
static bool offRoad(const City& c, const Robot& rb) {
  float s, d; int e = c.nearestEdge(rb.pos(), s, d, 40);
  return e < 0 || d > c.edge[e].width * 0.5f + 2.5f;
}
struct Ou { float x = 0; float step(Rng& r, float sigma, float theta, float dt) { x += -theta * x * dt + sigma * std::sqrt(dt) * r.normal(); return x; } };

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "see the header of tools/walk_tool.cpp\n"); return 1; }
  std::string cmd = argv[1];
  const float dt = 0.1f;

  if (cmd == "texts" && argc >= 3) {
    FILE* f = std::fopen(argv[2], "wb");
    auto row = [&](int c, int split, const std::string& t) {
      std::fprintf(f, "%d\t%d\t%s\t", c, split, t.c_str());
      auto ids = tokenize(t);
      for (size_t i = 0; i < ids.size(); i++) std::fprintf(f, "%s%d", i ? " " : "", ids[i]);
      std::fprintf(f, "\n");
    };
    for (auto& p : phrases()) row(p.cmd, p.split, p.text);
    int extra = 0;
    for (auto& p : phrases()) {
      if (p.split) continue;
      for (auto& v : affixed(p.text)) {
        bool clash = false;
        for (auto& q : phrases()) if (q.split && v == q.text) clash = true;
        if (!clash) { row(p.cmd, 0, v); extra++; }
      }
    }
    std::fclose(f);
    std::printf("%zu phrases + %d affixed variants\n", phrases().size(), extra);
    return 0;
  }
  City city;
  if (argc >= 3 && !city.load(readAll(argv[2]))) { std::fprintf(stderr, "bad city\n"); return 1; }

  if (cmd == "render" && argc >= 4) {
    std::string pre = argv[3];
    Robot rb;
    if (argc >= 7) { rb.x = std::atof(argv[4]); rb.z = std::atof(argv[5]); rb.h = std::atof(argv[6]); }
    else { Rng r(argc >= 5 ? std::atoi(argv[4]) : 5); placeRobot(city, r, rb, false); }
    Raster big; big.resize(640, 360);
    MapOpts mo; mo.robot = true; mo.robotH = rb.h;
    drawMapA(big, city, rb.pos(), rb.h, 3.0f, 320, 260, mo);
    writePPM(pre + "_A.ppm", big.px.data(), 640, 360);
    float sy = rb.h; chaseCamera(big.cam, rb, sy); drawCityB(big, city, &rb);
    writePPM(pre + "_chase.ppm", big.px.data(), 640, 360);
    robotCamera(big.cam, rb); drawCityB(big, city, nullptr);
    writePPM(pre + "_eye.ppm", big.px.data(), 640, 360);
    Eyes ey; std::vector<uint8_t> a(A_W * A_H * 3), b(B_W * B_H * 3);
    ey.captureA(city, rb, a.data()); ey.captureB(city, rb, b.data());
    writePPM3(pre + "_inA.ppm", a.data(), A_W, A_H); writePPM3(pre + "_inB.ppm", b.data(), B_W, B_H);
    std::printf("nodes %zu edges %zu buildings %zu pois %zu, robot (%.1f, %.1f)\n", city.node.size(), city.edge.size(), city.bldg.size(), city.poi.size(), rb.x, rb.z);
    return 0;
  }
  bool useA = argc >= 4 && std::string(argv[3]) == "A";
  int IW = useA ? A_W : B_W, IH = useA ? A_H : B_H;
  Eyes eyes;
  std::vector<uint8_t> img((size_t)IW * IH * 3);
  auto capture = [&](const Robot& rb) { if (useA) eyes.captureA(city, rb, img.data()); else eyes.captureB(city, rb, img.data()); };
  auto loadPolicy = [&](Policy& P, const char* path) {
    std::string d = readAll(path);
    if (!P.load(d.data(), d.size())) { std::fprintf(stderr, "bad policy %s\n", path); std::exit(1); }
    if (P.H != IH || P.W != IW) { std::fprintf(stderr, "policy is for %dx%d\n", P.W, P.H); std::exit(1); }
  };

  if (cmd == "gen" && argc >= 7) {
    std::string pre = argv[4];
    int eps = std::atoi(argv[5]); uint32_t seed0 = std::atoi(argv[6]);
    Policy P; bool usePol = argc >= 8; if (usePol) loadPolicy(P, argv[7]);
    float pPol = argc >= 9 ? std::atof(argv[8]) : 0.7f;
    FILE* fi = std::fopen((pre + ".img").c_str(), "wb");
    FILE* fm = std::fopen((pre + ".meta").c_str(), "wb");
    long total = 0, fails = 0;
    for (int e = 0; e < eps; e++) {
      Rng r(seed0 * 1000003u + e);
      Robot rb; placeRobot(city, r, rb, false);
      Expert ex; Planner pl; Ou ou;
      bool planMode = r.uni() < 0.5f;
      if (planMode) {
        for (int t = 0; t < 100; t++) {
          V2 g = city.node[r.irange((int)city.node.size())];
          float d = len(g - rb.pos());
          if (d > 120 && d < 700 && !heldOut(g)) { pl.setGoal(city, g); break; }
        }
      }
      auto pickFree = [&]() { float u = r.uni(); return u < 0.34f ? C_STRAIGHT : u < 0.6f ? C_RIGHT : u < 0.86f ? C_LEFT : u < 0.93f ? C_STOP : C_UTURN; };
      int c = planMode ? C_STRAIGHT : pickFree();
      auto pickText = [&](int k) {
        auto v = phrasesOf(k, 0);
        return v[r.irange((int)v.size())];
      };
      int text = pickText(c);
      ex.setCmd(city, c);
      bool polDrive = usePol && r.uni() < pPol;
      float sigma = r.uni(0.0f, 0.6f), nextFree = r.uni(8, 25), stopT = 0, replan = 0;
      int steps = (int)(r.uni(50, 90) / dt);
      for (int k = 0; k < steps; k++) {
        float t = k * dt;
        // 指示の切り替え
        int want = c;
        if (planMode) {
          // 曲がり終えたら一度「まっすぐ」に戻す（同じ向きにもう一度曲がる指示を新しい指示として受け取れるように）
          if ((c == C_RIGHT || c == C_LEFT) && ex.turned) { c = C_STRAIGHT; ex.setCmd(city, c); replan = 0; }
          if (c == C_UTURN && ex.uturnDone()) { c = C_STRAIGHT; ex.setCmd(city, c); replan = 0; }
          if ((replan -= dt) <= 0) { replan = 0.5f; if (!ex.plan.empty()) want = pl.command(city, ex.plan[0], ex.s, rb); }
          if (pl.arrived) want = C_STOP;
        } else {
          if ((c == C_RIGHT || c == C_LEFT) && ex.turned) want = C_STRAIGHT;
          else if (c == C_UTURN && ex.uturnDone()) want = C_STRAIGHT;
          else if (c == C_STOP && (stopT += dt) > 3) { want = pickFree(); stopT = 0; }
          else if (t > nextFree && c == C_STRAIGHT) { want = pickFree(); nextFree = t + r.uni(8, 25); }
        }
        if (want != c) { c = want; text = pickText(c); ex.setCmd(city, c); if (usePol) polDrive = r.uni() < pPol; }
        float ev, ew; ex.act(city, rb, ev, ew);
        bool sample = (k % 2) == 0;
        if (sample || polDrive) capture(rb);
        float v = ev, w = ew;
        if (polDrive) { P.setText(phrases()[text].text); P.act(img.data(), rb.v, v, w); }
        else { w += ou.step(r, sigma, 1.0f, dt); v *= r.uni(0.85f, 1.1f); }
        if (sample) {
          float m[6] = {rb.v, ev, ew, (float)c, (float)text, w};
          std::fwrite(img.data(), 1, img.size(), fi); std::fwrite(m, 4, 6, fm); total++;
        }
        rb.step(v, w, dt);
        if (offRoad(city, rb)) { fails++; break; }
        if (heldOut(rb.pos())) break;
        if (planMode && pl.arrived && rb.v < 0.05f) break;
      }
    }
    std::fclose(fi); std::fclose(fm);
    std::printf("%s: %ld samples, %d episodes, %ld left the road\n", pre.c_str(), total, eps, fails);
    return 0;
  }
  if (cmd == "eval" && argc >= 7) {
    bool expert = std::string(argv[4]) == "expert";
    Policy P; if (!expert) loadPolicy(P, argv[4]);
    int eps = std::atoi(argv[5]); std::string sp = argv[6];
    int split = sp == "train" ? 0 : sp == "test" ? 1 : 2;
    uint32_t seed0 = argc >= 8 ? std::atoi(argv[7]) : 777;
    // 1 つの指示を与えて、決まった時間内にお手本と同じことをできたか
    std::printf("%-12s %4s %7s %7s %7s\n", "command", "eps", "success", "offroad", "textOK");
    for (int k = 0; k <= N_CMD; k++) {  // k == N_CMD は目的地まで（経路計画＋VLA）
      int ok = 0, off = 0, tok = 0;
      for (int e = 0; e < eps; e++) {
        Rng r(seed0 * 7919u + k * 1000 + e);
        Robot rb; placeRobot(city, r, rb, true); rb.h = std::atan2(rb.fwd().z, rb.fwd().x);
        Expert ex; Planner pl;
        int c = k == N_CMD ? C_STRAIGHT : k;
        if (k == N_CMD) {
          for (int t = 0; t < 200; t++) {
            V2 g = city.node[r.irange((int)city.node.size())];
            float d = len(g - rb.pos());
            if (d > 150 && d < 400 && heldOut(g)) { pl.setGoal(city, g); break; }
          }
          if (pl.goal < 0) continue;
        }
        auto ph = phrasesOf(c, split);
        int text = ph.empty() ? 0 : ph[e % ph.size()];
        ex.setCmd(city, c);
        float limit = k == C_STRAIGHT ? 40 : k == C_STOP ? 4 : k == C_UTURN ? 15 : k == N_CMD ? 600 : 200;
        bool success = false, failed = false; float straightDist = 0; int relocs0 = 0; Leg firstTurn;
        float replan = 0; V2 start = rb.pos(); bool first = true;
        if (!expert && k < N_CMD) { P.setText(phrases()[text].text); tok += P.cmdArgmax() == c; } else tok++;
        for (float t = 0; t < limit; t += dt) {
          if (k == N_CMD) {
            if ((c == C_RIGHT || c == C_LEFT) && ex.turned) { c = C_STRAIGHT; ex.setCmd(city, c); replan = 0; }
            if (c == C_UTURN && ex.uturnDone()) { c = C_STRAIGHT; ex.setCmd(city, c); replan = 0; }
            if ((replan -= dt) <= 0 && !ex.plan.empty()) {
              replan = 0.5f; int want = pl.command(city, ex.plan[0], ex.s, rb);
              if (want != c) { c = want; ex.setCmd(city, c); }
              if (!expert) { auto v = phrasesOf(c, split); P.setText(phrases()[v.empty() ? 0 : v[0]].text); }
            }
            if (pl.arrived && rb.v < 0.1f) { success = true; break; }
          }
          // お手本の計画から外れた（違う道に入った）かを数える
          float ev, ew; ex.act(city, rb, ev, ew);
          relocs0 = ex.relocs; (void)first;
          float v = ev, w = ew;
          if (!expert) { capture(rb); P.act(img.data(), rb.v, v, w); }
          rb.step(v, w, dt);
          if (offRoad(city, rb)) { failed = true; off++; break; }
          if (k == C_RIGHT || k == C_LEFT) {
            // 最初に決まった角で曲がったときだけ成功（曲がり損ねて次の角で曲がったのは失敗）
            if (firstTurn.e < 0 && ex.turnLeg.e >= 0) firstTurn = ex.turnLeg;
            if (ex.turned) { success = ex.turnLeg == firstTurn; break; }
            if (firstTurn.e >= 0 && !(ex.turnLeg == firstTurn)) break;
          }
          if (k == C_UTURN && ex.uturnDone()) {
            // 向きが変わったら（ブラウザ版と同じく）指示を「まっすぐ」に切り替え、5 m 戻れたら成功
            if (c != C_STRAIGHT) { c = C_STRAIGHT; if (!expert) P.setText(cmdPhrase(C_STRAIGHT)); }
            straightDist += rb.v * dt; if (straightDist > 5) { success = true; break; }
          }
          if (k == C_STRAIGHT) straightDist += rb.v * dt;
        }
        if (k == C_STRAIGHT && !failed) success = relocs0 == 0 && straightDist > 15;
        if (k == C_STOP && !failed) success = rb.v < 0.1f;
        ok += success;
        if (k == N_CMD && !success && getenv("VERB"))
          std::fprintf(stderr, "  goal fail: dist %.1f, cmd %s, relocs %d, v %.2f, pos (%.0f,%.0f)\n", len(rb.pos() - pl.goalPos), cmdName(c), ex.relocs, rb.v, rb.x, rb.z);
        (void)start;
      }
      std::printf("%-12s %4d %7d %7d %7d\n", k == N_CMD ? "目的地まで" : cmdName(k), eps, ok, off, tok);
    }
    return 0;
  }
  if (cmd == "infer" && argc >= 6) {
    Policy P; std::string d = readAll(argv[3]); if (!P.load(d.data(), d.size())) return 1;
    std::string pre = argv[4]; int n = std::atoi(argv[5]);
    FILE* fi = std::fopen((pre + ".img").c_str(), "rb"); FILE* fm = std::fopen((pre + ".meta").c_str(), "rb");
    std::vector<uint8_t> im((size_t)P.W * P.H * 3); float m[6];
    for (int i = 0; i < n; i++) {
      if (std::fread(im.data(), 1, im.size(), fi) != im.size() || std::fread(m, 4, 6, fm) != 6) break;
      P.setText(phrases()[(int)m[4]].text);
      float v, w; P.act(im.data(), m[0], v, w);
      std::printf("%.6f %.6f\n", v, w);
    }
    return 0;
  }
  std::fprintf(stderr, "bad command\n");
  return 1;
}
