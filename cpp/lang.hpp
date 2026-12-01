// lang.hpp — 歩くロボットへの指示文と、その文字 n-gram のハッシュ化（vla_drive_cpp と同じ仕組み）。
// split: 0 = 学習用, 1 = 評価用（学習用と言葉が近い言い換え）, 2 = 難しい評価用（ほとんど文字を共有しない言い換え）
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include "walk.hpp"

namespace wv {

constexpr int VOCAB = 2048;
constexpr int MAX_TOK = 96;

struct Phrase { const char* text; int cmd; int split; };

inline const std::vector<Phrase>& phrases() {
  static const std::vector<Phrase> P = {
      {"まっすぐ進んで", C_STRAIGHT, 0}, {"この道をまっすぐ", C_STRAIGHT, 0}, {"直進して", C_STRAIGHT, 0}, {"道なりに進んで", C_STRAIGHT, 0},
      {"そのまま歩いて", C_STRAIGHT, 0}, {"go straight", C_STRAIGHT, 0}, {"keep going straight", C_STRAIGHT, 0}, {"continue ahead", C_STRAIGHT, 0},
      {"このまま前へ", C_STRAIGHT, 1}, {"straight on please", C_STRAIGHT, 1},
      {"次の角を右に曲がって", C_RIGHT, 0}, {"次を右", C_RIGHT, 0}, {"右に曲がって", C_RIGHT, 0}, {"次の交差点で右折", C_RIGHT, 0},
      {"右へ行って", C_RIGHT, 0}, {"turn right at the next corner", C_RIGHT, 0}, {"take the next right", C_RIGHT, 0}, {"turn right", C_RIGHT, 0},
      {"その先を右へ", C_RIGHT, 1}, {"next corner, go right", C_RIGHT, 1},
      {"次の角を左に曲がって", C_LEFT, 0}, {"次を左", C_LEFT, 0}, {"左に曲がって", C_LEFT, 0}, {"次の交差点で左折", C_LEFT, 0},
      {"左へ行って", C_LEFT, 0}, {"turn left at the next corner", C_LEFT, 0}, {"take the next left", C_LEFT, 0}, {"turn left", C_LEFT, 0},
      {"その先を左へ", C_LEFT, 1}, {"next corner, go left", C_LEFT, 1},
      {"止まって", C_STOP, 0}, {"ストップ", C_STOP, 0}, {"ここで止まって", C_STOP, 0}, {"待って", C_STOP, 0},
      {"stop", C_STOP, 0}, {"stop here", C_STOP, 0}, {"wait", C_STOP, 0},
      {"その場で停止", C_STOP, 1}, {"please stop now", C_STOP, 1},
      {"引き返して", C_UTURN, 0}, {"Uターンして", C_UTURN, 0}, {"戻って", C_UTURN, 0}, {"来た道を戻って", C_UTURN, 0},
      {"turn around", C_UTURN, 0}, {"go back", C_UTURN, 0}, {"make a u-turn", C_UTURN, 0},
      {"反対に戻って", C_UTURN, 1}, {"go back the way we came", C_UTURN, 1},
      // ---- 難しい評価用
      {"前進", C_STRAIGHT, 2}, {"carry on", C_STRAIGHT, 2},
      {"右折して", C_RIGHT, 2}, {"hang a right", C_RIGHT, 2},
      {"左折して", C_LEFT, 2}, {"hang a left", C_LEFT, 2},
      {"いったん待機", C_STOP, 2}, {"halt", C_STOP, 2},
      {"逆方向へ", C_UTURN, 2}, {"reverse direction", C_UTURN, 2},
  };
  return P;
}

// 学習用の言い回しに付ける、意図とは関係のない飾りの言葉（どの意図にも同じように付ける）。
// 「ください」が特定の意図と結びつく、といった偶然の手がかりを消すため。1 文に付けるのは 1 つだけ。
inline bool isAscii(const char* s) { for (; *s; s++) if ((unsigned char)*s >= 0x80) return false; return true; }
inline std::vector<std::string> affixed(const char* base) {
  static const char* jaPre[] = {"すみません、", "じゃあ", "えっと、", "それでは"};
  static const char* jaSuf[] = {"ください", "お願い", "ね", "よ", "お願いします"};
  static const char* enPre[] = {"please ", "ok ", "hey ", "can you "};
  static const char* enSuf[] = {" please", " now", " ok", " thanks"};
  std::vector<std::string> v;
  bool en = isAscii(base);
  for (const char* p : en ? enPre : jaPre) v.push_back(std::string(p) + base);
  if (en) for (const char* s : enSuf) v.push_back(std::string(base) + s);
  else for (const char* s : jaSuf) v.push_back(std::string(base) + s);
  return v;
}

// UTF-8 をコードポイント列に。ASCII は小文字に、句読点と全角/半角スペースは区切りとして空白 1 つに。
inline std::vector<uint32_t> normalize(const std::string& s) {
  std::vector<uint32_t> cp;
  for (size_t i = 0; i < s.size();) {
    unsigned char c = s[i];
    uint32_t u; int n;
    if (c < 0x80) { u = c; n = 1; }
    else if ((c >> 5) == 6) { u = c & 0x1f; n = 2; }
    else if ((c >> 4) == 14) { u = c & 0x0f; n = 3; }
    else { u = c & 0x07; n = 4; }
    for (int k = 1; k < n && i + k < s.size(); k++) u = (u << 6) | (s[i + k] & 0x3f);
    i += n;
    if (u >= 'A' && u <= 'Z') u += 32;
    if (u >= 0xFF21 && u <= 0xFF3A) u = u - 0xFF21 + 'a';  // 全角英字
    if (u >= 0xFF41 && u <= 0xFF5A) u = u - 0xFF41 + 'a';
    bool sep = u == ' ' || u == '\t' || u == '\n' || u == 0x3000 || u == 0x3001 || u == 0x3002 || u == 0xFF01 ||
               u == 0xFF1F || u == 0xFF0C || u == 0xFF0E || (u < 0x80 && !((u >= 'a' && u <= 'z') || (u >= '0' && u <= '9') || u == '\''));
    if (sep) { if (!cp.empty() && cp.back() != ' ') cp.push_back(' '); continue; }
    cp.push_back(u);
  }
  while (!cp.empty() && cp.back() == ' ') cp.pop_back();
  return cp;
}

inline uint32_t fnv(uint32_t h, uint32_t v) {
  for (int k = 0; k < 4; k++) { h ^= (v >> (8 * k)) & 255; h *= 16777619u; }
  return h;
}

// 文字 1-gram と 2-gram、3-gram をハッシュで VOCAB 個のバケツに。長い文は MAX_TOK で打ち切る。
inline std::vector<int> tokenize(const std::string& s) {
  std::vector<uint32_t> c = normalize(s);
  std::vector<int> ids;
  auto add = [&](uint32_t h) { if ((int)ids.size() < MAX_TOK) ids.push_back((int)(h % VOCAB)); };
  for (size_t i = 0; i < c.size(); i++) {
    if (c[i] != ' ') add(fnv(fnv(2166136261u, 1), c[i]));
    if (i + 1 < c.size()) add(fnv(fnv(fnv(2166136261u, 2), c[i]), c[i + 1]));
    if (i + 2 < c.size()) add(fnv(fnv(fnv(fnv(2166136261u, 3), c[i]), c[i + 1]), c[i + 2]));
  }
  if (ids.empty()) ids.push_back(0);
  return ids;
}

}  // namespace wv
