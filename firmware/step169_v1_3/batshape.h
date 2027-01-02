// step139: 電池の絵の形(色のテーマごと)。1点ずつ「何の点か」を答えるだけで、色は .ino の drawBatShape が決める。
// tools/battery_preview.py がこのファイルを JavaScript に読みかえて見本の PNG を作るので、int と簡単な式だけで書く
#pragma once

namespace bs {
const int COUNT = 11;                  // THEMES と同じ数・同じ順番
const int BOLT_W = 8, BOLT_H = 11;
const int NONE = 0, EDGE = 1, FILL = 2, HOLLOW = 3;

//                          ダーク ライト 緑 橙 高コン サイバー ガラス 桜 海 夜 セピア
const int BODY_W[COUNT] = { 24, 25, 28, 28, 27, 28, 25, 17, 13, 15, 26 };   // 本体の幅(出っ張りを除く)
const int BODY_H[COUNT] = { 12, 12, 15, 12, 14, 13, 13, 17, 17, 15, 13 };
const int NUB_W[COUNT]  = {  2,  2,  0,  0,  3,  0,  2,  0,  0,  0,  3 };   // 右の出っ張り
const int THICK[COUNT]  = {  1,  1,  1,  1,  2,  1,  1,  1,  1,  1,  1 };   // 枠の太さ
const int GAP[COUNT]    = {  1,  1,  0,  1,  1,  1,  1,  0,  0,  0,  1 };   // 枠と中身の間
const int PX[5] = { 0, 43, 26, -26, -43 };      // 桜の花びらの真ん中(1/10 点)
const int PY[5] = { -45, -14, 36, 36, -14 };
const int BOLT[BOLT_H] = { 0x0C, 0x18, 0x38, 0x70, 0x7E, 0x3E, 0x0E, 0x0C, 0x18, 0x30, 0x20 };

inline int iabs(int a) { return a < 0 ? -a : a; }

// 角を r で丸めた四角の中か
inline int inRound(int x, int y, int w, int h, int r) {
  if (x < 0 || y < 0 || x >= w || y >= h) return 0;
  int cx = x < r ? r - 1 - x : x - (w - r);
  int cy = y < r ? r - 1 - y : y - (h - r);
  if (cx < 0 || cy < 0) return 1;
  return (2 * cx + 1) * (2 * cx + 1) + (2 * cy + 1) * (2 * cy + 1) <= 4 * r * r ? 1 : 0;
}

// 本体の中か(出っ張りは別)
inline int inBody(int t, int x, int y) {
  int w = BODY_W[t], h = BODY_H[t];
  if (x < 0 || y < 0 || x >= w || y >= h) return 0;
  if (t == 1) return inRound(x, y, w, h, 4);                     // ライト: 角の丸い電池
  if (t == 2) {                                                  // 緑: 葉
    int u = x - 3, L = 24;
    if (u < 0) return y == 7 ? 1 : 0;                            // 茎
    return iabs(y - 7) * L * L <= 30 * u * (L - u) + L * L / 2 ? 1 : 0;
  }
  if (t == 3) return inRound(x, y, w, h, 6);                     // 橙: カプセル
  if (t == 5) return x + y >= 5 && (w - 1 - x) + (h - 1 - y) >= 5 ? 1 : 0;   // サイバー: 角を斬った形
  if (t == 6) return inRound(x, y, w, h, 5);                     // ガラス: 角の丸いつや
  if (t == 7) {                                                  // 桜: 花びら 5枚
    if ((x - 8) * (x - 8) + (y - 8) * (y - 8) <= 5) return 1;    // 真ん中のすき間
    int k = 0;
    while (k < 5) {
      int dx = (x - 8) * 10 - PX[k], dy = (y - 8) * 10 - PY[k];
      if (dx * dx + dy * dy <= 1600) return 1;
      k++;
    }
    return 0;
  }
  if (t == 8) {                                                  // 海: しずく
    if (y >= 8) return (x - 6) * (x - 6) + (y - 10) * (y - 10) <= 38 ? 1 : 0;
    return iabs(x - 6) * 8 <= y * 6 + 2 ? 1 : 0;
  }
  if (t == 9) return (x - 7) * (x - 7) + (y - 7) * (y - 7) <= 54 ? 1 : 0;   // 夜: 月
  if (t == 10) return inRound(x, y, w, h, 2);                    // セピア: 昔の乾電池
  return 1;                                                      // ダーク・高コントラスト: 四角
}

// 本体の枠か(外から太さ n 点まで)
inline int nearOut(int t, int x, int y, int n) {
  int j = -n;
  while (j <= n) {
    int i = -n;
    while (i <= n) {
      if ((n > 1 || i == 0 || j == 0) && !inBody(t, x + i, y + j)) return 1;
      i++;
    }
    j++;
  }
  return 0;
}

// (x, y) は何の点か。pct 0〜100、blocks = 1 なら 4つに区切る
inline int pix(int t, int x, int y, int pct, int blocks) {
  int w = BODY_W[t], h = BODY_H[t], th = THICK[t], m = THICK[t] + GAP[t];
  if (x >= w) {                                                  // 出っ張り
    int q = t == 10 ? 3 : t == 0 ? 3 : 4;
    return x < w + NUB_W[t] && y >= q && y < h - q ? EDGE : NONE;
  }
  if (!inBody(t, x, y)) return NONE;
  if (nearOut(t, x, y, th)) return EDGE;
  if (t == 10 && (x == 4 || x == w - 5)) return EDGE;            // セピア: 帯の線
  if (m > th && nearOut(t, x, y, m)) return HOLLOW;
  if (blocks && t == 9) pct = pct <= 0 ? 0 : ((pct + 24) / 25 | 0) * 25;
  if (t == 9) {                                                  // 夜: 月の満ち欠け(右から満ちる)
    if (pct <= 0) return HOLLOW;
    int d = x - 7, s = 54 - (y - 7) * (y - 7), k = 2 * pct - 100;   // d >= -k% * √s
    int lim = k * k * s, dd = d * d * 10000;
    if (k >= 0) return d >= 0 || dd <= lim ? FILL : HOLLOW;
    return d > 0 && dd >= lim ? FILL : HOLLOW;
  }
  int n, p;                                                      // 中身の長さ・端からの位置
  if (t == 7 || t == 8) {                                        // 桜・海: 下から上へ
    n = h - 2 * m;
    p = h - 1 - m - y;
    if (t == 8 && !blocks && pct < 100 && ((x + 1) / 3 | 0) % 2 == 1) p--;   // 水面の波
    if (p < 0) p = 0;
  } else {
    int x0 = t == 2 ? 4 : m;
    n = w - m - x0;
    p = x - x0;
    if (p < 0) p = 0;
  }
  if (pct <= 0) return HOLLOW;
  if (blocks) {
    int k = (p * 4 / n | 0);
    if (k < 3 && ((p + 1) * 4 / n | 0) != k) return HOLLOW;      // 区切り
    return k * 25 < pct ? FILL : HOLLOW;
  }
  if (t == 5 && p % 4 == 3) return HOLLOW;                       // サイバー: 細かい目盛り
  return p == 0 || p * 100 < pct * n ? FILL : HOLLOW;
}

// 稲妻の点か。1 = 稲妻、2 = そのまわり(下の絵と離す縁)
inline int bolt(int x, int y) {
  if (x >= 0 && y >= 0 && x < BOLT_W && y < BOLT_H && (BOLT[y] >> (7 - x) & 1)) return 1;
  int j = -1;
  while (j <= 1) {
    int i = -1;
    while (i <= 1) {
      int a = x + i, b = y + j;
      if (a >= 0 && b >= 0 && a < BOLT_W && b < BOLT_H && (BOLT[b] >> (7 - a) & 1)) return 2;
      i++;
    }
    j++;
  }
  return 0;
}
}  // namespace bs
