// step34: Goom のような音の絵。説明は goom.h
// step35: 軽くした(絵は step34 と同じ)。ゆがめ方の表を 5つとも先に作る・輪の cos/sin を表に・-O2
// step43: 「ゆがめる」と「描く」を分けた(絵は同じ)。ゆがめは、液晶へ送っている間に少しずつ先に進められる
// step44: ゆがめを小数点まで(1/16 点きざみ。4点を重み付きで混ぜる)。絵は step43 と変わる(動きがなめらかに、線がくっきり)
// step71: 6つ目「光の玉」(warpShift・drawOrbs・palette の幅)。ほかの 5つの絵は step70 と同じ
// step72: 7つ目「鏡写し」(warpMirror・drawMirror・mirrorAll・mirTables・palette)。ほかの 6つは step71 と同じ
// step73: 8つ目「立方体」(drawCube。ゆがめは「ズーム」の表、暗くし方は割合)。ほかの 7つは step72 と同じ
// step74: 9つ目「森」(makeForest・drawForest・palette)。ほかの 8つは step73 と同じ
// step86: 10〜17番目「線で描く形」(drawOrbit・drawTorus・drawMorph・drawFlower・drawNest・drawKalei・fold*、表 4つ、
//   暗くし方は割合 geoKeep)。ほかの 9つは step85 と同じ
// step117: 18〜20番目「光る棒」「光の枠」「オーロラ」(drawSticks・drawFrames・drawAurora)。ほかの 17 は step115 と同じ
// step123: 21〜22番目「プラズマ」「干渉じま」(drawPlasma・drawMoire・psyRad・palette)。ほかの 20 は step122 と同じ
// step132: 回る十字(crossStep・crossRaster・crossDraw・endFrame)。
// step133: 花火(fireStep・fireBurst・fireDraw。endFrame で十字の後に描く)
// step131: 23〜26番目「うずの煙」「光のトンネル」「万華鏡の花」「流れる星雲」(drawSmoke・drawTunnel2・drawBloom・fold8・drawNebula・warpNebula・palette)。ほかの 22 は step130 と同じ
#pragma GCC optimize("O2")
#include "goom.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

namespace gm {

const char* const PATTERN_NAMES[PATTERNS] = { "ズーム", "うず", "波", "トンネル", "吸い込み", "光の玉", "鏡写し", "立方体", "森",
                                              "輪の軌道", "ドーナツ", "変わる網", "音の花", "入れ子の円", "糸の万華鏡",
                                              "輪の軌道・上下", "変わる網・左右",   // step86
                                              "光る棒", "光の枠", "オーロラ",         // step117
                                              "プラズマ", "干渉じま",                 // step123
                                              "うずの煙", "光のトンネル", "万華鏡の花", "流れる星雲" };   // step131

// step86: ゆがめ方 p が使う表の番号(-1 = 表を使わない)
static int tableOf(int p) {
  if (p < 5) return p;
  if (p == P_CUBE) return 0;           // step73: 「ズーム」の表
  if (p == P_MORPH || p == P_MORPH_H) return 5;
  if (p == P_FLOWER || p == P_BLOOM) return 6;   // step131: 万華鏡の花も音の花の表
  if (p == P_SMOKE) return 9;          // step131
  if (p == P_NEST) return 7;
  if (p == P_KALEI || p == P_FRAMES) return 8;   // step117: 光の枠も真ん中へ縮む表
  return -1;
}
// step86: 線で描く形の暗くし方(前の絵 × keep / 256)
static int geoKeep(int p) {
  switch (p) {
    case P_ORBIT: case P_ORBIT_V: return 200;
    case P_TORUS: return 170;
    case P_MORPH: case P_MORPH_H: return 190;
    case P_FLOWER: return 232;
    case P_NEST: return 215;
    case P_STICKS: return 218;         // step117
    case P_FRAMES: return 244;
    case P_AURORA: return 175;
    case P_SMOKE: return 242;          // step131
    case P_TUNNEL2: return 160;
    case P_BLOOM: return 192;
    case P_NEBULA: return 250;
    default: return 212;               // 糸の万華鏡
  }
}

static uint8_t*  bufA = nullptr;       // 今の絵
static uint8_t*  bufB = nullptr;       // 次の絵(frame の中で作って入れ替える)
static uint16_t* allMaps = nullptr;    // ゆがめ方の表 5つ分(MAP_PATTERNS*W*H)
static uint16_t* builtFor = nullptr;   // この allMaps で表を作り終えた
static uint16_t* srcMap = nullptr;     // 今のゆがめ方: 次の絵の各点が、前の絵のどこ(2×2 の左上)から来るか
static uint8_t*  allFracs = nullptr;   // step44: その小数部 5つ分(上 4ビット = 縦、下 4ビット = 横。0〜15 = 0〜15/16 点)
static uint8_t*  srcFrac = nullptr;    // step44: 今のゆがめ方の小数部
static int       curPattern = 0;
static int       warped = 0;           // step43: 次の絵(bufB)のうち、もうゆがめ終えた行の数(0〜H)
static uint32_t  rng = 1;

static const float PI_F = 3.14159265f;
static const int NP = 96;              // 音の輪の点の数
static float ringCos[NP], ringSin[NP]; // 音の輪の向き
static const int BEAT_PTS = 64 * 3;    // 拍の輪(半径 5〜7、64方向)
static int8_t beatDx[BEAT_PTS], beatDy[BEAT_PTS];
static bool tablesReady = false;

// step71: 光の玉
static int   flowX16 = 19, flowY16 = 11;   // 絵全体が流れる速さ(1/16 点 / 枚。右・下が +)
static int   accX16 = 0, accY16 = 0;   // 流れの小数部のたまり(1 点になったら動かす)
static int   shiftX = 1, shiftY = 0;   // 次の絵で実際に動かす量(整数の点。ぼけないように)
static float flowDir = 0.52f, flowTarget = 0.52f;   // 流れる向き(ラジアン)と、ゆっくり近づける先
static float orbPhase = 0.0f;          // 玉の動き
static int   orbMode = 0, orbModeFrames = 0;   // 波の描き方(0 = 玉をつなぐ線、1 = 輪、2 = 玉ごとの小さな輪)と、続けた枚数

// step72: 鏡写し。左上 Q×Q の各点が、前の絵のどこ(1/16 点)から来るか = 列の分 + 行の分(表は 60 個ずつで済む)
static const int Q = W / 2;            // 左上の大きさ(60)
static int16_t mirBX[Q], mirBY[Q];     // x 列・y 行ごとの元の位置(真ん中へ寄せる = 外へ引き伸ばす)
static int16_t mirWX[Q], mirWY[Q];     // ゆらし: 行 y ごとに横へ、列 x ごとに縦へ(毛並みの筋になる)
static float   mirPhase = 0.0f;

// step73: 立方体の回る角度
static float cubeAx = 0.3f, cubeAy = 0.5f, cubeAz = 0.0f;

// step74: 森
static const int LW = 256;             // 木の列の数(横にくり返す)
static uint8_t treeTop[3][LW];         // 列ごとの木のてっぺんの y(0 = 遠い、1 = 中、2 = 近い)
static const uint8_t LG_GROUND[3] = { 92, 102, 116 };   // 地面の y
static const uint8_t LG_HMIN[3]   = { 22, 34, 46 };     // 木の高さ
static const uint8_t LG_HMAX[3]   = { 42, 58, 80 };
static const uint8_t LG_N[3]      = { 30, 18, 7 };      // 木の数(256列あたり)
static const uint8_t LG_MIST      = 14;                 // 遠い・中の層は、地面から上 14点を霞ませる(明るく)
static const uint8_t LG_IDX[3]    = { 172, 150, 128 };  // 明るさの表の番号(遠いほど明るく = 霞む)
static const float   LG_SPEED[3]  = { 0.15f, 0.4f, 1.0f };   // 流れる速さ(近いほど速い)
static const int NSTAR = 24, NFLY = 8;
static uint8_t starX[NSTAR], starY[NSTAR];
static float   flyX[NFLY], flyY[NFLY], flyPh[NFLY];
static bool    forestReady = false;
static float   walkPos = 0.0f, walkSpeed = 0.0f;   // 歩いた量(近い木の点)と速さ(点 / ms)
static uint32_t walkMs = 0;
static float   lightAcc = 0.0f, lightLast = 0.0f;   // 光の残像を近い木と一緒に流すための、歩いた量のたまり
static bool    forestPrev = false;     // 前の絵も森だった(残像を引き継げる)
static const int MOON_X = 88, MOON_Y = 24, MOON_R2 = 49;   // 月(半径 7)

static uint32_t rand32() {             // xorshift
  rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
  return rng;
}

// ゆがめ方 p の表を map に作る(step34 の setPattern と同じ計算)
static void buildMap(int p, uint16_t* map, uint8_t* frac) {
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f, rmax = cx;
  for (int y = 0; y < H; y++) {
    for (int x = 0; x < W; x++) {
      float dx = x - cx, dy = y - cy;
      float r = sqrtf(dx * dx + dy * dy) / rmax;     // 0(真ん中)〜1.4(角)
      float s = 1.0f, a = 0.0f, ox = 0.0f, oy = 0.0f;
      switch (p) {
        case 0: s = 0.94f; a = 0.03f; break;                         // ズーム: 外へ広がりながら少し回る
        case 1: s = 0.97f; a = 0.22f * (1.0f - r); if (a < 0.02f) a = 0.02f; break;   // うず: 真ん中ほど速く回る
        case 2: s = 0.95f; ox = 2.5f * sinf(y * 0.16f); oy = 2.5f * sinf(x * 0.16f); break;   // 波: ゆらゆら
        case 3: s = 0.86f + 0.10f * (r > 1.0f ? 1.0f : r); a = 0.01f; break;   // トンネル: 真ん中ほど速く広がる
        case 4: s = 1.05f; a = -0.05f; break;                        // 吸い込み: 真ん中へ縮みながら回る
        case 5: s = 0.975f; a = 0.01f; break;                        // step86 変わる網: ゆっくり外へ広がる
        case 6: s = 0.955f; a = 0.025f; break;                       // step86 音の花: 外へ広がりながら回る
        case 7: s = 1.0f; a = 0.045f; break;                         // step86 入れ子の円: その場で回る(うず)
        case 9: s = 1.045f; a = 0.09f + 0.16f * (1.0f - (r > 1.0f ? 1.0f : r)); break;   // step131 うずの煙: 吸い込みながら、真ん中ほど速く回る
        default: s = 1.02f; a = 0.0f; break;                         // step86 糸の万華鏡: 真ん中へ縮む
      }
      float ca = cosf(a), sa = sinf(a);
      float sx = cx + (dx * ca - dy * sa) * s + ox;
      float sy = cy + (dx * sa + dy * ca) * s + oy;
      // step44: 1/16 点きざみの整数にしてから、整数部(2×2 の左上)と小数部(0〜15)に分ける。step43 までは小数を捨てていた
      int qx = (int)floorf(sx * 16.0f + 0.5f), qy = (int)floorf(sy * 16.0f + 0.5f);
      if (qx < 0) qx = 0;
      if (qx > (W - 1) * 16 - 1) qx = (W - 1) * 16 - 1;   // 左上が W-2 までに収まるように
      if (qy < 0) qy = 0;
      if (qy > (H - 1) * 16 - 1) qy = (H - 1) * 16 - 1;
      map[y * W + x] = (uint16_t)((qy >> 4) * W + (qx >> 4));
      frac[y * W + x] = (uint8_t)(((qy & 15) << 4) | (qx & 15));
    }
  }
}

static void makeTables() {
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  for (int k = 0; k < NP; k++) {
    float th = 2.0f * PI_F * k / NP;
    ringCos[k] = cosf(th);
    ringSin[k] = sinf(th);
  }
  int n = 0;
  for (int k = 0; k < 64; k++) {
    float th = 2.0f * PI_F * k / 64;
    for (int rr = 5; rr <= 7; rr++, n++) {           // step34 と同じ点になるよう、真ん中を足してから整数にして差を取る
      beatDx[n] = (int8_t)((int)(cx + rr * cosf(th)) - (int)cx);
      beatDy[n] = (int8_t)((int)(cy + rr * sinf(th)) - (int)cy);
    }
  }
  tablesReady = true;
}

// step72: 次の絵の鏡写しの表。低い音が強いほど速く広がる
static void mirTables(float bass) {
  const float c = Q - 0.5f;            // 絵の真ん中(左上の右下の角)
  const float sx = 0.92f - bass * 0.04f, sy = 0.975f - bass * 0.02f;   // 横は強く、縦は弱く引き伸ばす
  for (int i = 0; i < Q; i++) {
    mirBX[i] = (int16_t)((c - (c - i) * sx) * 16.0f);
    mirBY[i] = (int16_t)((c - (c - i) * sy) * 16.0f);
    mirWX[i] = (int16_t)(sinf(i * 0.85f + mirPhase) * 1.3f * 16.0f);
    mirWY[i] = (int16_t)(sinf(i * 0.60f - mirPhase * 0.7f) * 0.9f * 16.0f);
  }
}

void init(uint8_t* a, uint8_t* b, uint16_t* maps, uint8_t* fracs) {
  bufA = a; bufB = b;
  memset(bufA, 0, W * H);
  memset(bufB, 0, W * H);
  if (!tablesReady) makeTables();
  if (builtFor != maps || allFracs != fracs) {                // 表を5つとも作る(最初の1回だけ)
    allMaps = maps;
    allFracs = fracs;
    for (int p = 0; p < MAP_PATTERNS; p++) buildMap(p, allMaps + p * W * H, allFracs + p * W * H);
    builtFor = maps;
  }
  warped = 0;
  srcMap = nullptr;
  mirTables(0.0f);                     // step72
  setPattern(0);
}

int pattern() { return curPattern; }
const uint8_t* image() { return bufA; }

void setPattern(int p) {
  int old = curPattern;
  curPattern = ((p % PATTERNS) + PATTERNS) % PATTERNS;
  // step71・72: 光の玉・鏡写しは表を使わない。step73: 立方体は「ズーム」(0)の表。step86: tableOf で決める
  const int mp = tableOf(curPattern);
  uint16_t* m = mp >= 0 ? allMaps + mp * W * H : nullptr;
  if (m != srcMap || old != curPattern) warped = 0;   // step43: ゆがめ方が変わったら、先に進めた分は捨てる(次の絵から新しいゆがめ方になるように)
  if (old != curPattern) forestPrev = false;          // step74: 前の絵はほかのゆがめ方なので、森の光の残像として引き継がない
  srcMap = m;
  srcFrac = m ? allFracs + mp * W * H : nullptr;
}

static inline void plot(int x, int y, uint8_t v) {
  if (x < 0 || y < 0 || x >= W || y >= H) return;
  uint8_t& p = bufB[y * W + x];
  if (v > p) p = v;
}

static void line(int x0, int y0, int x1, int y1, uint8_t v) {   // ブレゼンハム
  int dx = x1 > x0 ? x1 - x0 : x0 - x1, sx = x0 < x1 ? 1 : -1;
  int dy = y1 > y0 ? y0 - y1 : y1 - y0, sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    plot(x0, y0, v);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

// 1. 前の絵をゆがめて、少し暗くする。step43: 次の rows 行だけ進める(今の絵は読むだけ)
// step44: 2×2 の 4点を、小数部(fx・fy = 0〜15)の重みで混ぜる(横に混ぜてから縦に。重みの合計は 256)。
//   step43 までは 4点の平均(= いつも点と点の真ん中から取るのと同じ)で、1点より小さい動きが消え、いつもぼけていた
// step71: 光の玉のゆがめ。絵全体を (shiftX, shiftY) 点だけ流して暗くする(表は要らない)。
//   小数点で動かすと毎回少しぼけて玉の列がにじむので、整数の点だけ動かす(小数部は drawOrbs でためて次へ)。
//   絵の外から来る所は黒。暗くする量は少なめ(残像を長く)
static void warpShift(int from, int end) {
  const int decay = 6;
  const uint8_t* __restrict src = bufA;
  int x0 = shiftX > 0 ? shiftX : 0, x1 = shiftX < 0 ? W + shiftX : W;   // 前の絵から取れる x の範囲
  if (x0 > W) x0 = W;
  if (x1 < x0) x1 = x0;
  for (int y = from; y < end; y++) {
    uint8_t* __restrict d = bufB + y * W;
    const int iy = y - shiftY;
    if (iy < 0 || iy >= H) { memset(d, 0, W); continue; }
    const uint8_t* __restrict s = src + iy * W - shiftX;
    memset(d, 0, x0);
    for (int x = x0; x < x1; x++) { const int v = s[x]; d[x] = (uint8_t)(v > decay ? v - decay : 0); }
    memset(d + x1, 0, W - x1);
  }
}

// step72: 鏡写しのゆがめ。左上の行(y < Q)だけ作る。残りの 3つは frame の最後に折り返す(mirrorAll)。
//   元の位置は真ん中寄りなので、右・下の点(x+1・y+1)は前の絵の折り返した所から取れる
static void warpMirror(int from, int end) {
  const int decay = 5;
  const int MAXQ = (W - 2) * 16 + 15;
  const uint8_t* __restrict src = bufA;
  if (end > Q) end = Q;
  for (int y = from; y < end; y++) {
    uint8_t* __restrict d = bufB + y * W;
    const int wx = mirWX[y], by = mirBY[y];
    for (int x = 0; x < Q; x++) {
      int sx16 = mirBX[x] + wx, sy16 = by + mirWY[x];
      if (sx16 < 0) sx16 = 0;
      if (sx16 > MAXQ) sx16 = MAXQ;
      if (sy16 < 0) sy16 = 0;
      if (sy16 > MAXQ) sy16 = MAXQ;
      const uint8_t* s = src + (sy16 >> 4) * W + (sx16 >> 4);
      const int fx = sx16 & 15, fy = sy16 & 15;
      const int top = s[0] * (16 - fx) + s[1] * fx;
      const int bot = s[W] * (16 - fx) + s[W + 1] * fx;
      const int v = (top * (16 - fy) + bot * fy + 128) >> 8;
      d[x] = (uint8_t)(v > decay ? v - decay : 0);
    }
  }
}

// step131: 流れる星雲のゆがめ。元の位置 = (x, y) + (nbRow[y], nbCol[x])(1/16 点)。表は drawNebula が次の絵の分を作る
static int16_t nbRow[H], nbCol[W];
static void warpNebula(int from, int end) {
  const int MAXQ = (W - 2) * 16 + 15, keep = 250;
  const uint8_t* __restrict src = bufA;
  for (int y = from; y < end; y++) {
    uint8_t* __restrict d = bufB + y * W;
    const int ry = nbRow[y];
    for (int x = 0; x < W; x++) {
      int sx16 = x * 16 + ry, sy16 = y * 16 + nbCol[x];
      if (sx16 < 0) sx16 = 0;
      if (sx16 > MAXQ) sx16 = MAXQ;
      if (sy16 < 0) sy16 = 0;
      if (sy16 > MAXQ) sy16 = MAXQ;
      const uint8_t* s = src + (sy16 >> 4) * W + (sx16 >> 4);
      const int fx = sx16 & 15, fy = sy16 & 15;
      const int top = s[0] * (16 - fx) + s[1] * fx;
      const int bot = s[W] * (16 - fx) + s[W + 1] * fx;
      const int v = (top * (16 - fy) + bot * fy + 128) >> 8;
      d[x] = (uint8_t)((v * keep) >> 8);
    }
  }
}

void warp(int rows) {
  int end = warped + rows;
  if (end > H) end = H;
  if (end <= warped) return;
  if (!srcMap) {                       // step71・72: 表を使わないゆがめ方。step74: 森はゆがめない(frame でまるごと描く)
    if (curPattern == P_FOREST || cyclic(curPattern)) {}   // step123: プラズマ・干渉じまも毎回まるごと描く
    else if (curPattern == P_MIRROR) warpMirror(warped, end);
    else if (curPattern == P_NEBULA) warpNebula(warped, end);     // step131
    else if (curPattern == P_ORBIT || curPattern == P_ORBIT_V || curPattern == P_TORUS ||
             curPattern == P_STICKS || curPattern == P_AURORA || curPattern == P_TUNNEL2) {   // step131: 光のトンネルも   // step86: ゆがめず暗くするだけ(step117: 光る棒・オーロラも)
      const int keep = geoKeep(curPattern);
      for (int i = warped * W; i < end * W; i++) bufB[i] = (uint8_t)((bufA[i] * keep) >> 8);
    }
    else warpShift(warped, end);
    warped = end;
    return;
  }
  const int decay = 8;                 // 毎回これだけ暗くする(大きいほど黒が多く、線がくっきり)。step44: 6 → 8(ぼけが減って明るさが残る分)
  const uint8_t* __restrict src = bufA;
  uint8_t* __restrict dst = bufB;
  const uint16_t* __restrict map = srcMap;
  const uint8_t* __restrict frac = srcFrac;
  if (curPattern == P_CUBE) {          // step73: 暗くし方は割合(× 0.875、明るい所ほど早く暗くなる)。暗い所も最後は 0 になるよう 1 引く
    for (int i = warped * W; i < end * W; i++) {
      const uint8_t* s = src + map[i];
      const int fx = frac[i] & 15, fy = frac[i] >> 4;
      const int top = s[0] * (16 - fx) + s[1] * fx;
      const int bot = s[W] * (16 - fx) + s[W + 1] * fx;
      const int v = (top * (16 - fy) + bot * fy + 128) >> 8;
      const int o = v - (v >> 3) - 1;
      dst[i] = (uint8_t)(o > 0 ? o : 0);
    }
    warped = end;
    return;
  }
  if (curPattern >= P_ORBIT) {         // step86: 線で描く形。暗くし方は割合(geoKeep)
    const int keep = geoKeep(curPattern);
    for (int i = warped * W; i < end * W; i++) {
      const uint8_t* s = src + map[i];
      const int fx = frac[i] & 15, fy = frac[i] >> 4;
      const int top = s[0] * (16 - fx) + s[1] * fx;
      const int bot = s[W] * (16 - fx) + s[W + 1] * fx;
      const int v = (top * (16 - fy) + bot * fy + 128) >> 8;
      dst[i] = (uint8_t)((v * keep) >> 8);
    }
    warped = end;
    return;
  }
  for (int i = warped * W; i < end * W; i++) {
    const uint8_t* s = src + map[i];
    const int fx = frac[i] & 15, fy = frac[i] >> 4;
    const int top = s[0] * (16 - fx) + s[1] * fx;          // 上の 2点を横に混ぜる(16倍)
    const int bot = s[W] * (16 - fx) + s[W + 1] * fx;      // 下の 2点
    const int v = (top * (16 - fy) + bot * fy + 128) >> 8; // 縦に混ぜて 256 で割る(四捨五入)
    dst[i] = (uint8_t)(v > decay ? v - decay : 0);
  }
  warped = end;
}

// step120: 替える前の絵の残像。前のゆがめ方の表で流すだけ(描かない)。暗くし方は弱く
static uint8_t*        ghostA = nullptr;   // 今の残像
static uint8_t*        ghostB = nullptr;   // 次の残像(ghostWarp で作る)
static const uint16_t* ghostMap = nullptr; // 前のゆがめ方の表(無ければ その場で暗くするだけ)
static const uint8_t*  ghostFrac = nullptr;
static int             ghostWarped = 0;

void ghostBegin(uint8_t* ga, uint8_t* gb) {
  if (!ga || !gb || !bufA) return;
  memcpy(ga, bufA, W * H);
  ghostA = ga; ghostB = gb;
  const int mp = tableOf(curPattern);
  ghostMap = mp >= 0 ? allMaps + mp * W * H : nullptr;
  ghostFrac = mp >= 0 ? allFracs + mp * W * H : nullptr;
  ghostWarped = 0;
}

void ghostEnd() { ghostA = ghostB = nullptr; ghostWarped = 0; }

const uint8_t* ghostImage() { return ghostA; }

void ghostWarp(int rows) {
  if (!ghostA) return;
  int end = ghostWarped + rows;
  if (end > H) end = H;
  if (end <= ghostWarped) return;
  const uint8_t* __restrict src = ghostA;
  uint8_t* __restrict dst = ghostB;
  if (!ghostMap) {
    for (int i = ghostWarped * W; i < end * W; i++) dst[i] = (uint8_t)((src[i] * 250) >> 8);
  } else {
    const uint16_t* __restrict map = ghostMap;
    const uint8_t* __restrict frac = ghostFrac;
    for (int i = ghostWarped * W; i < end * W; i++) {
      const uint8_t* s = src + map[i];
      const int fx = frac[i] & 15, fy = frac[i] >> 4;
      const int top = s[0] * (16 - fx) + s[1] * fx;
      const int bot = s[W] * (16 - fx) + s[W + 1] * fx;
      const int v = (top * (16 - fy) + bot * fy + 128) >> 8;
      dst[i] = (uint8_t)(v > 2 ? v - 2 : 0);
    }
  }
  ghostWarped = end;
}

// step71: 光る玉(縁を明るく、まん中を少し暗く)
static void disc(int x0, int y0, int r) {
  const int r2 = r * r, ri = (r - 1) * (r - 1);
  for (int dy = -r; dy <= r; dy++)
    for (int dx = -r; dx <= r; dx++) {
      const int d = dx * dx + dy * dy;
      if (d <= r2) plot(x0 + dx, y0 + dy, d >= ri ? 255 : 190);
    }
}

static inline float waveAt(const Audio& au, int k, int n) {   // 音の波の k 番目(n 等分)。-1〜1
  return au.waveN > 0 ? au.wave[(long)k * au.waveN / n] / 32768.0f : 0.0f;
}

// step71: 光の玉を描いて、次の絵の流れる向きを決める
static void drawOrbs(const Audio& au) {
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  orbPhase += 0.035f + au.mid * 0.05f;
  if (orbPhase > 1000.0f) orbPhase -= 1000.0f;
  float ax[2], ay[2];                  // 2つの玉は、速さの違う sin でゆっくり曲線を描く
  ax[0] = cx + 40.0f * sinf(orbPhase * 1.00f);
  ay[0] = cy + 34.0f * sinf(orbPhase * 1.37f + 1.0f);
  ax[1] = cx + 40.0f * sinf(orbPhase * 0.81f + 2.1f);
  ay[1] = cy + 34.0f * cosf(orbPhase * 1.13f + 0.4f);
  // 波の描き方: 110枚ごと、または拍でときどき替える
  if (++orbModeFrames > 110 || (au.beat && orbModeFrames > 40 && rand32() % 100 < 30)) {
    orbMode = (orbMode + 1) % 3;
    orbModeFrames = 0;
  }
  const int n = 48;
  int px = 0, py = 0;
  if (orbMode == 0) {                  // 玉と玉を、音の波でゆれる線でつなぐ(両端は玉に付くよう、真ん中ほど大きくゆらす)
    const float dx = ax[1] - ax[0], dy = ay[1] - ay[0];
    const float len = sqrtf(dx * dx + dy * dy) + 0.001f, nx = -dy / len, ny = dx / len;
    const float amp = 10.0f + au.treble * 14.0f;
    for (int k = 0; k <= n; k++) {
      const float t = (float)k / n, s = waveAt(au, k, n + 1) * amp * sinf(PI_F * t);
      const int x = (int)(ax[0] + dx * t + nx * s), y = (int)(ay[0] + dy * t + ny * s);
      if (k) line(px, py, x, y, 230);
      px = x; py = y;
    }
  } else if (orbMode == 1) {           // 2つの玉の真ん中に、音の波でぎざぎざの輪
    const float mx = (ax[0] + ax[1]) * 0.5f, my = (ay[0] + ay[1]) * 0.5f, r0 = 10.0f + au.bass * 14.0f;
    int fx = 0, fy = 0;
    for (int k = 0; k <= n; k++) {
      const int kk = (k % n) * 2;      // 輪の向きの表(NP = 96)を 1つおきに
      const float r = r0 + waveAt(au, k % n, n) * 12.0f;
      const int x = (int)(mx + r * ringCos[kk]), y = (int)(my + r * ringSin[kk]);
      if (k == 0) { fx = x; fy = y; }
      else line(px, py, k == n ? fx : x, k == n ? fy : y, 230);
      px = x; py = y;
    }
  } else {                             // 玉ごとに小さなぎざぎざの輪
    for (int o = 0; o < 2; o++) {
      const float r0 = 6.0f + au.bass * 6.0f;
      int fx = 0, fy = 0;
      for (int k = 0; k <= 32; k++) {
        const int kk = (k % 32) * 3;
        const float r = r0 + waveAt(au, (k % 32) + o * 32, 64) * 10.0f;
        const int x = (int)(ax[o] + r * ringCos[kk]), y = (int)(ay[o] + r * ringSin[kk]);
        if (k == 0) { fx = x; fy = y; }
        else line(px, py, k == 32 ? fx : x, k == 32 ? fy : y, 210);
        px = x; py = y;
      }
    }
  }
  const int rad = 2 + (int)(au.bass * 2.5f);   // 低い音が強いほど大きな玉
  for (int o = 0; o < 2; o++) disc((int)ax[o], (int)ay[o], rad);
  // 高い音: 玉のまわりに光の粒
  int sparks = (int)(au.treble * 6.0f);
  for (int k = 0; k < sparks; k++) {
    uint32_t r = rand32();
    const int o = r & 1;
    plot((int)ax[o] + (int)((r >> 1) % 17) - 8, (int)ay[o] + (int)((r >> 6) % 17) - 8, (uint8_t)(180 + (r >> 12) % 76));
  }
  // 流れる向き: 拍でときどき新しい向きを決め、ゆっくり近づける。低い音が強いほど速く流れる
  if (au.beat && rand32() % 100 < 35) flowTarget = (float)(rand32() % 628) / 100.0f;
  float d = flowTarget - flowDir;
  while (d > PI_F) d -= 2.0f * PI_F;
  while (d < -PI_F) d += 2.0f * PI_F;
  flowDir += d * 0.04f;
  if (flowDir > PI_F) flowDir -= 2.0f * PI_F;
  if (flowDir < -PI_F) flowDir += 2.0f * PI_F;
  const float sp = 1.6f + au.bass * 1.6f;   // 玉より速く流して、玉の列が離れて見えるように
  flowX16 = (int)lroundf(cosf(flowDir) * sp * 16.0f);
  flowY16 = (int)lroundf(sinf(flowDir) * sp * 16.0f);
  accX16 += flowX16;                   // 整数の点になった分だけ、次の絵で動かす
  accY16 += flowY16;
  shiftX = accX16 >> 4;                // 負の数でも切り下げ(gcc)
  shiftY = accY16 >> 4;
  accX16 -= shiftX * 16;
  accY16 -= shiftY * 16;
}

// step72: 鏡写しで描く(左上だけ。x < Q・y < Q。真ん中は右下の角 (Q-1, Q-1))
static void drawMirror(const Audio& au) {
  const int c = Q - 1;
  mirPhase += 0.06f + au.mid * 0.06f;
  if (mirPhase > 1000.0f) mirPhase -= 1000.0f;
  // 真ん中の横の線に沿って音の波(折り返すと上下に向かい合う)
  int px = 0, py = 0;
  for (int k = 0; k <= 30; k++) {
    int x = k * 2, y = c - 3 + (int)(waveAt(au, k, 31) * 16.0f);
    if (x > c) x = c;
    if (y > c) y = c;
    if (y < 0) y = 0;
    if (k) line(px, py, x, y, 240);
    px = x; py = y;
  }
  // 真ん中の光る帯(低い音で明るく)
  const uint8_t glow = (uint8_t)(150 + au.bass * 100.0f);
  line(0, c, c, c, glow);
  line(0, c - 1, c, c - 1, (uint8_t)(glow * 3 / 4));
  // 高い音: 真ん中の帯から斜め上へ短い筋
  int n = (int)(au.treble * 6.0f);
  for (int k = 0; k < n; k++) {
    uint32_t r = rand32();
    int x = (int)(r % Q), y = c - (int)((r >> 8) % 10);
    line(x, y, x - 2 - (int)((r >> 12) % 5), y - 4 - (int)((r >> 16) % 8), 210);
  }
  // 拍: 玉の列(折り返すと上下に 2列、左右対称に 8つ)
  if (au.beat) {
    uint32_t r = rand32();
    const int y = 14 + (int)(r % 16), rad = 2 + (int)(au.bass * 2.0f);
    for (int x = 14; x < Q; x += 12) disc(x, y, rad);
  }
  // 中くらいの音: ときどき真ん中から角のほうへ稲妻(折り返すと 4方向の星)
  if (au.mid > 0.6f && rand32() % 4 == 0) {
    uint32_t r = rand32();
    const int tx = (int)(r % 40), ty = (int)((r >> 8) % 40);
    int lx = c, ly = c;
    for (int k = 1; k <= 8; k++) {
      int x = c + (tx - c) * k / 8 + (int)(waveAt(au, k, 9) * 6.0f);
      int y = c + (ty - c) * k / 8 + (int)(waveAt(au, k + 9, 18) * 6.0f);
      line(lx, ly, x, y, 230);
      lx = x; ly = y;
    }
  }
  mirTables(au.bass);                  // 次の絵のゆがめ
}

// step72: 左上を、右上・左下・右下へ折り返す
static void mirrorAll() {
  for (int y = 0; y < Q; y++) {
    uint8_t* row = bufB + y * W;
    for (int x = 0; x < Q; x++) row[W - 1 - x] = row[x];
    memcpy(bufB + (H - 1 - y) * W, row, W);
  }
}

// step73: 網目の立方体を 1つ描く。h = 半分の大きさ(1 = 外の立方体)、向き a・b・c(ラジアン)、明るさ v、辺のゆれ amp(点)
static void cube(const Audio& au, float h, float a, float b, float c, uint8_t v, float amp, float size, int waveOfs) {
  static const int8_t E[12][2] = { {0,1},{1,3},{3,2},{2,0},{4,5},{5,7},{7,6},{6,4},{0,4},{1,5},{2,6},{3,7} };   // 頂点の番号(xyz のビット)
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f, dist = 3.5f;
  const float ca = cosf(a), sa = sinf(a), cb = cosf(b), sb = sinf(b), cc = cosf(c), sc = sinf(c);
  float px[8], py[8];
  for (int k = 0; k < 8; k++) {
    float x = (k & 1) ? h : -h, y = (k & 2) ? h : -h, z = (k & 4) ? h : -h;
    float t = y * ca - z * sa; z = y * sa + z * ca; y = t;     // x 軸のまわり
    t = x * cb + z * sb; z = -x * sb + z * cb; x = t;          // y 軸のまわり
    t = x * cc - y * sc; y = x * sc + y * cc; x = t;           // z 軸のまわり
    const float f = size * dist / (z + dist);                  // 遠いほど小さく
    px[k] = cx + x * f;
    py[k] = cy + y * f;
  }
  const int SEG = 6;                   // 辺を 6つに分けて、音の波で少しゆらす
  for (int e = 0; e < 12; e++) {
    const float x0 = px[E[e][0]], y0 = py[E[e][0]], dx = px[E[e][1]] - x0, dy = py[E[e][1]] - y0;
    const float len = sqrtf(dx * dx + dy * dy) + 0.001f, nx = -dy / len, ny = dx / len;
    int lx = (int)x0, ly = (int)y0;
    for (int s = 1; s <= SEG; s++) {
      const float t = (float)s / SEG;
      const float w = s < SEG ? waveAt(au, waveOfs + e * SEG + s, 12 * SEG * 2) * amp : 0.0f;   // 端はゆらさない
      const int x = (int)(x0 + dx * t + nx * w), y = (int)(y0 + dy * t + ny * w);
      line(lx, ly, x, y, v);
      lx = x; ly = y;
    }
  }
}

// step73: 立方体 2つ(外は大きく、中は小さく逆向きに)。拍で角に光
static void drawCube(const Audio& au) {
  cubeAx += 0.013f + au.mid * 0.03f;
  cubeAy += 0.017f + au.bass * 0.035f;
  cubeAz += 0.007f + au.treble * 0.02f;
  if (cubeAx > 1000.0f) { cubeAx -= 1000.0f; cubeAy -= 1000.0f; cubeAz -= 1000.0f; }   // 大きくなりすぎないように(見た目は少し飛ぶだけ)
  const float size = 19.0f + au.bass * 8.0f;   // 外の立方体が画面に収まるくらい
  cube(au, 1.0f, cubeAx, cubeAy, cubeAz, 255, 2.0f + au.treble * 4.0f, size, 0);
  cube(au, 0.45f, -cubeAx * 1.3f, -cubeAy * 0.8f, cubeAz * 1.7f, 200, 1.5f, size, 12 * 6);
  if (au.beat) {                       // 拍: 真ん中に小さな光の玉(ズームで外へ広がる)
    const int c = (W - 1) / 2;
    disc(c, c, 3 + (int)(au.bass * 3.0f));
  }
}

// step74: 森の木の形(3層)・星・ホタルを作る(最初に 1回。いつも同じ森になるよう、決まった乱数で)
static void makeForest() {
  uint32_t s = 12345;
  auto rnd = [&s]() { s = s * 1664525u + 1013904223u; return (int)(s >> 8); };
  for (int L = 0; L < 3; L++) {
    memset(treeTop[L], LG_GROUND[L], LW);
    for (int t = 0; t < LG_N[L]; t++) {                 // 松: 上から下へ、段ごとに広がる
      const int c = rnd() % LW, h = LG_HMIN[L] + rnd() % (LG_HMAX[L] - LG_HMIN[L] + 1);
      const int top = LG_GROUND[L] - h, tier = h / 5 > 4 ? h / 5 : 4;   // 5段くらい
      for (int v = 0; v < h; v++) {
        const int hw = (v % tier) * 50 / 100 + v * 14 / 100 + 1, y = top + v;   // 段ごとに広がって、上の段の下で細くなる
        for (int dx = -hw; dx <= hw; dx++) {
          uint8_t& p = treeTop[L][(c + dx) & (LW - 1)];
          if (y < p) p = (uint8_t)y;
        }
      }
    }
  }
  for (int k = 0; k < NSTAR; k++) { starX[k] = (uint8_t)(rnd() % W); starY[k] = (uint8_t)(rnd() % 60); }
  for (int k = 0; k < NFLY; k++) { flyX[k] = (float)(rnd() % W); flyY[k] = 70.0f + rnd() % 40; flyPh[k] = (rnd() % 628) / 100.0f; }
  forestReady = true;
}

// step74: 森をまるごと bufB に描く
static void drawForest(const Audio& au) {
  if (!forestReady) makeForest();
  // 歩く: 速さは低い音で決め(なめらかに近づける)、進む量は時間で決める(枚数が減っても同じ速さ)
  uint32_t dt = walkMs ? au.ms - walkMs : 0;
  if (dt > 500) dt = 500;
  walkMs = au.ms;
  walkSpeed += (0.010f + au.bass * 0.025f - walkSpeed) * 0.1f;
  const float step = walkSpeed * dt;
  walkPos += step;
  if (walkPos > 256000.0f) walkPos -= 256000.0f;       // どの層も 256列の倍数だけ戻るので、見た目は変わらない
  int off[3];
  for (int L = 0; L < 3; L++) off[L] = ((int)(walkPos * LG_SPEED[L])) & (LW - 1);
  // 空・月・木(列ごとに 3層のてっぺんを見て、上から塗る)
  // step98: 行の順に書く(step74 は列の順で、PSRAM へ 120 バイトおきに書いていたので遅かった)。どの点の値も step74 と同じ式
  const int glow = 26 + (int)(au.bass * 14.0f);        // 月の光の強さ
  uint8_t tF[W], tM[W], tN[W];
  for (int x = 0; x < W; x++) {
    tF[x] = treeTop[0][(x + off[0]) & (LW - 1)];
    tM[x] = treeTop[1][(x + off[1]) & (LW - 1)];
    tN[x] = treeTop[2][(x + off[2]) & (LW - 1)];
  }
  // 霞の明るさ(行で決まる)
  for (int y = 0; y < H; y++) {
    uint8_t* p = bufB + y * W;
    int mM = y - (LG_GROUND[1] - LG_MIST), mF = y - (LG_GROUND[0] - LG_MIST);
    const uint8_t vM = (uint8_t)(LG_IDX[1] + (mM <= 0 ? 0 : mM > LG_MIST ? LG_MIST : mM));   // 地面の近くは霞む
    const uint8_t vF = (uint8_t)(LG_IDX[0] + (mF <= 0 ? 0 : mF > LG_MIST ? LG_MIST : mF));   // (地面より下も同じ明るさ)
    const int dy = y - MOON_Y, dy2 = dy * dy;
    const int sky = 6 + (y < 90 ? y * 50 / 90 : 50);
    for (int x = 0; x < W; x++) {
      const int n = tN[x], m = tM[x];
      if (y >= n) p[x] = (y < n + 2 && n < LG_GROUND[2]) ? 112 : LG_IDX[2];   // 近い木のてっぺんの縁 2点は月明かりで光る
      else if (y == m && m < LG_GROUND[1]) p[x] = 104;                       // 中の木の縁は 1点、少し暗く
      else if (y >= m) p[x] = vM;
      else if (y >= tF[x]) p[x] = vF;
      else {
        const int dx = x - MOON_X, d2 = dx * dx + dy2;
        if (d2 <= MOON_R2) p[x] = (uint8_t)(96 + (MOON_R2 - d2) * 31 / MOON_R2);
        else {
          int v = sky + glow * 400 / (d2 + 400);
          p[x] = (uint8_t)(v > 95 ? 95 : v);
        }
      }
    }
  }
  // 星: 空の所だけ。高い音でよくまたたく
  for (int k = 0; k < NSTAR; k++) {
    uint8_t& p = bufB[starY[k] * W + starX[k]];
    if (p >= 96) continue;                               // 月や木の上には出さない
    const float tw = sinf(au.ms * 0.004f + k * 1.7f) * 0.5f + 0.5f;
    p = (uint8_t)(100 + (int)(tw * (10.0f + au.treble * 17.0f)));
  }
  // 光の残像: 前の絵(bufA)の光った所(198 以上)を、近い木と一緒に左へ流し、ときどき 1点上へ浮かせて、6 暗くして重ねる
  float d = walkPos * LG_SPEED[2] - lightLast;
  if (d < -1000.0f) d += 256000.0f;                    // walkPos が戻ったとき
  lightLast = walkPos * LG_SPEED[2];
  lightAcc += d;
  const int sh = (int)lightAcc;
  lightAcc -= sh;
  if (forestPrev) {
    const int up = (au.ms >> 6) & 1;
    for (int y = up; y < H; y++) {
      const uint8_t* s = bufA + y * W;
      uint8_t* t = bufB + (y - up) * W;
      for (int x = 0; x < W; x++) {
        const int v = s[x];
        if (v < 198) continue;
        const int nx = x - sh;
        if (nx < 0 || nx >= W) continue;
        const uint8_t o = (uint8_t)(v - 6);
        if (o > t[nx]) t[nx] = o;
      }
    }
  }
  forestPrev = true;
  // 地面の光の線(音の波)
  int px = 0, py = 0;
  const float amp = 3.0f + au.bass * 5.0f;
  for (int k = 0; k <= 40; k++) {
    int x = k * 3, y = 113 + (int)(waveAt(au, k, 41) * amp);
    if (x > W - 1) x = W - 1;
    if (y > H - 1) y = H - 1;
    if (k) line(px, py, x, y, 245);
    px = x; py = y;
  }
  // ホタル: ふわふわ動き、近い木と一緒に後ろへ流れる。中くらいの音で明るく
  for (int k = 0; k < NFLY; k++) {
    flyPh[k] += dt * 0.002f;
    flyX[k] += sinf(flyPh[k] * 1.3f) * 0.006f * dt - step * 0.7f;
    flyY[k] += cosf(flyPh[k] * 0.9f) * 0.004f * dt;
    if (flyX[k] < -2.0f) flyX[k] += W + 4;
    if (flyX[k] > W + 2) flyX[k] -= W + 4;
    if (flyY[k] < 62.0f) flyY[k] = 62.0f;
    if (flyY[k] > 112.0f) flyY[k] = 112.0f;
    const float b = 0.5f + 0.5f * sinf(flyPh[k] * 3.0f);
    const int v = 200 + (int)(b * au.mid * 55.0f), x = (int)flyX[k], y = (int)flyY[k];
    plot(x, y, (uint8_t)v);
    plot(x - 1, y, (uint8_t)(v - 8)); plot(x + 1, y, (uint8_t)(v - 8));
    plot(x, y - 1, (uint8_t)(v - 8)); plot(x, y + 1, (uint8_t)(v - 8));
  }
}

// ---------------- step86: 線で描く形 ----------------
static float geoBeatK = 0.0f;          // 拍で 1、そのあと少しずつ 0 へ(真ん中の玉の大きさ)

// 回す(x 軸 → y 軸 → z 軸のまわり)向き。cos・sin を先に計算しておく
struct Rot { float ca, sa, cb, sb, cc, sc; };
static Rot makeRot(float a, float b, float c) { return { cosf(a), sinf(a), cosf(b), sinf(b), cosf(c), sinf(c) }; }
// 点 (x, y, z) を回して遠近を付け、画面の (sx, sy) にする。z は回したあとの奥行き(負 = 手前)
static void project(const Rot& r, float x, float y, float z, float size, float& sx, float& sy, float& oz) {
  float t = y * r.ca - z * r.sa; z = y * r.sa + z * r.ca; y = t;
  t = x * r.cb + z * r.sb; z = -x * r.sb + z * r.cb; x = t;
  t = x * r.cc - y * r.sc; y = x * r.sc + y * r.cc; x = t;
  const float f = size * 3.5f / (z + 3.5f);
  sx = (W - 1) * 0.5f + x * f;
  sy = (H - 1) * 0.5f + y * f;
  oz = z;
}

// 明るさを選べる光の玉(縁を明るく)
static void discV(int x0, int y0, int r, int v) {
  if (v > 255) v = 255;
  const int r2 = r * r, ri = (r - 1) * (r - 1);
  for (int dy = -r; dy <= r; dy++)
    for (int dx = -r; dx <= r; dx++) {
      const int d = dx * dx + dy * dy;
      if (d <= r2) plot(x0 + dx, y0 + dy, (uint8_t)(d >= ri ? v : v * 3 / 4));
    }
}

// 輪の軌道: 傾いた輪 3つ(遠近付き)が、それぞれの向きで回る。光る粒が 2つずつ輪の上を走る。真ん中の玉は拍でふくらむ
static float orbitT = 0.0f, orbitPh[3] = { 0.0f, 2.0f, 4.0f };
static void drawOrbit(const Audio& au) {
  static const float TILT[3][2] = { { 0.3f, 0.0f }, { 1.1f, 0.9f }, { 2.0f, 2.1f } };
  orbitT += 0.02f + au.mid * 0.02f;
  if (orbitT > 1000.0f) orbitT -= 1000.0f;
  const float base = 0.75f + au.bass * 0.25f, size = 48.0f, amp = 0.08f * (0.5f + au.treble);
  const int S = 48;
  for (int r = 0; r < 3; r++) {
    const float R = base * (0.6f + r * 0.25f);
    const Rot ro = makeRot(TILT[r][0] + orbitT * (0.4f + r * 0.15f), TILT[r][1] + orbitT * (0.25f - r * 0.12f), 0.0f);
    int px = 0, py = 0;
    for (int k = 0; k <= S; k++) {
      const int kk = (k % S) * (NP / S);                         // 輪の向きの表(NP = 96)を 1つおきに
      const float w = R * (1.0f + waveAt(au, (k % S) + r * S, S * 3) * amp);
      float sx, sy, z;
      project(ro, ringCos[kk] * w, ringSin[kk] * w, 0.0f, size, sx, sy, z);
      if (k) line(px, py, (int)sx, (int)sy, z < 0.0f ? 210 : 150);   // 手前の半分は明るく
      px = (int)sx; py = (int)sy;
    }
    orbitPh[r] += 0.08f + 0.05f * r + au.bass * 0.06f;
    if (orbitPh[r] > 1000.0f) orbitPh[r] -= 1000.0f;
    for (int e = 0; e < 2; e++) {
      const float th = orbitPh[r] + e * PI_F;
      float sx, sy, z;
      project(ro, cosf(th) * R, sinf(th) * R, 0.0f, size, sx, sy, z);
      disc((int)sx, (int)sy, 2);
    }
  }
  const int c = (W - 1) / 2;
  discV(c, c, 2 + (int)(geoBeatK * 4.0f), 230);
}

// ドーナツ: 網のドーナツ(管を回る輪 14本 + 管に沿う線 4本)。管の太さが低い音で太り、音の波でうねる。手前の線ほど明るい
static float torA = 0.4f, torB = 0.0f, torC = 0.0f;
static void drawTorus(const Audio& au) {
  torA += 0.011f + au.mid * 0.02f;
  torB += 0.017f + au.bass * 0.02f;
  torC += 0.006f;
  if (torA > 1000.0f) { torA -= 1000.0f; torB -= 1000.0f; torC -= 1000.0f; }
  const Rot ro = makeRot(torA, torB, torC);
  const float rt = 0.36f * (1.0f + au.bass * 0.35f), size = 30.0f;
  const int U = 14, V = 24;
  auto pt = [&](float u, float v, int k, int& x, int& y, uint8_t& br) {
    const float r = rt * (1.0f + waveAt(au, k % (U * V), U * V) * 0.25f);
    const float ring = 1.0f + r * cosf(v);
    float sx, sy, z;
    project(ro, ring * cosf(u), ring * sinf(u), r * sinf(v), size, sx, sy, z);
    x = (int)sx; y = (int)sy; br = z < 0.0f ? 250 : 150;
  };
  for (int i = 0; i < U; i++) {                                 // 管を回る輪
    const float u = 2.0f * PI_F * i / U;
    int px = 0, py = 0;
    for (int j = 0; j <= V; j++) {
      int x, y; uint8_t br;
      pt(u, 2.0f * PI_F * j / V, i * V + j, x, y, br);
      if (j) line(px, py, x, y, br);
      px = x; py = y;
    }
  }
  for (int j = 0; j < 4; j++) {                                 // 管に沿う線
    const float v = 2.0f * PI_F * j / 4;
    int px = 0, py = 0;
    for (int i = 0; i <= 36; i++) {
      int x, y; uint8_t br;
      pt(2.0f * PI_F * i / 36, v, i * 7 + j, x, y, br);
      if (i) line(px, py, x, y, br);
      px = x; py = y;
    }
  }
}

// 変わる網: 110 個の点を 1本の糸でつなぐ。点の置き方 4つ(球・立方体・ドーナツ・星)を 8拍ごとに入れ替え、なめらかに移る
static const int MORPH_N = 110;
static int   morphCur = 0, morphBeats = 0;
static float morphMix = 1.0f, morphA = 0.0f, morphB = 0.0f;
static void morphPoint(int s, int i, float& x, float& y, float& z) {
  if (s == 2) {                        // ドーナツ(糸が管に巻き付く)
    const float u = 2.0f * PI_F * i / MORPH_N, v = u * 12.0f, ring = 0.8f + 0.3f * cosf(v);
    x = ring * cosf(u); y = ring * sinf(u); z = 0.3f * sinf(v);
    return;
  }
  if (s == 3) {                        // 星(花びら 5つの平たい形)
    const float k = 2.0f * PI_F * 3.0f * i / MORPH_N, rr = 0.5f + 0.5f * fabsf(cosf(2.5f * k));
    x = cosf(k) * rr; y = sinf(k) * rr; z = 0.25f * sinf(k * 5.0f);
    return;
  }
  const float yy = 1.0f - 2.0f * (i + 0.5f) / MORPH_N, r = sqrtf(1.0f - yy * yy), th = i * 2.39996f;   // 球の上にらせん状に均等に
  x = cosf(th) * r; y = yy; z = sinf(th) * r;
  if (s == 1) {                        // 立方体: 球の点を立方体の面まで押し出す
    float m = fabsf(x);
    if (fabsf(y) > m) m = fabsf(y);
    if (fabsf(z) > m) m = fabsf(z);
    const float k = 0.75f / m;
    x *= k; y *= k; z *= k;
  }
}
static void drawMorph(const Audio& au) {
  if (au.beat && ++morphBeats % 8 == 0) { morphCur = (morphCur + 1) % 4; morphMix = 0.0f; }
  morphMix += 0.04f;
  if (morphMix > 1.0f) morphMix = 1.0f;
  const float s = morphMix * morphMix * (3.0f - 2.0f * morphMix);   // ゆっくり始まってゆっくり止まる
  const int from = (morphCur + 3) % 4;
  morphA += 0.012f + au.mid * 0.02f;
  morphB += 0.019f;
  if (morphA > 1000.0f) { morphA -= 1000.0f; morphB -= 1000.0f; }
  const Rot ro = makeRot(morphA, morphB, 0.0f);
  const float size = 26.0f + au.bass * 8.0f;
  const int dot = 200 + (int)(au.treble * 55.0f);
  int px = 0, py = 0;
  for (int i = 0; i < MORPH_N; i++) {
    float fx, fy, fz, tx, ty, tz, sx, sy, z;
    morphPoint(from, i, fx, fy, fz);
    morphPoint(morphCur, i, tx, ty, tz);
    project(ro, fx + (tx - fx) * s, fy + (ty - fy) * s, fz + (tz - fz) * s, size, sx, sy, z);
    const int x = (int)sx, y = (int)sy;
    if (i) line(px, py, x, y, z < 0.0f ? 190 : 110);
    if (i % 8 == 0) discV(x, y, 1, dot);                          // 高い音で光る点
    px = x; py = y;
  }
}

// 音の花: 花びらの曲線(大きいのと、花びらが倍の小さいの)が回る。表で外へ流れ、次々に咲いて広がる。4拍ごとに花びらの数
static int   flowerK = 5, flowerBeats = 0;
static float flowerPh = 0.0f;
static void drawFlower(const Audio& au) {
  static const uint8_t KS[6] = { 3, 4, 5, 6, 7, 8 };
  if (au.beat && ++flowerBeats % 4 == 0) flowerK = KS[rand32() % 6];
  flowerPh += 0.02f + au.mid * 0.03f;
  if (flowerPh > 1000.0f) flowerPh -= 1000.0f;
  const float R = 14.0f + au.bass * 14.0f, amp = 3.0f * (1.0f + au.treble * 2.0f);
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  const int S = 180;
  for (int c = 0; c < 2; c++) {
    const float k = c ? flowerK * 2.0f : (float)flowerK, RR = c ? R * 0.55f : R, ph = c ? -flowerPh * 1.5f : flowerPh;
    int px = 0, py = 0;
    for (int i = 0; i <= S; i++) {
      const float th = 2.0f * PI_F * i / S;
      const float r = RR * (0.35f + 0.65f * fabsf(cosf(k * 0.5f * th + ph))) + waveAt(au, i % S, S) * amp;
      const float a = th + ph * 0.3f;
      const int x = (int)(cx + cosf(a) * r), y = (int)(cy + sinf(a) * r);
      if (i) line(px, py, x, y, c ? 200 : 255);
      px = x; py = y;
    }
  }
}

// 入れ子の円: 音の高さ 7つの輪(内側ほど低い音)。強い音ほど長い弧で明るく、とても強いと 2重。表でうずのように回って尾を引く
static float nestRot[7] = { 0, 0, 0, 0, 0, 0, 0 };
static void drawNest(const Audio& au) {
  static const uint8_t B0[7] = { 0, 2, 4, 6, 9, 12, 14 }, B1[7] = { 2, 4, 6, 9, 12, 14, 16 };   // 16本 → 7つ
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  for (int j = 0; j < 7; j++) {
    float e;
    if (au.bands) {
      e = 0.0f;
      for (int b = B0[j]; b < B1[j]; b++) e += au.bands[b];
      e /= (B1[j] - B0[j]);
    } else e = j < 2 ? au.bass : j < 5 ? au.mid : au.treble;
    if (e > 1.0f) e = 1.0f;
    const float r = 7.0f + j * 7.5f, len = (0.15f + e * 0.85f) * 2.0f * PI_F;
    nestRot[j] += (j & 1 ? 1.0f : -1.0f) * (0.03f + e * 0.08f);
    if (nestRot[j] > 1000.0f || nestRot[j] < -1000.0f) nestRot[j] = 0.0f;
    int S = (int)(len * r / 3.0f);
    if (S < 4) S = 4;
    const uint8_t v = (uint8_t)(120 + e * 135.0f);
    const int rings = e > 0.55f ? 2 : 1;
    for (int g = 0; g < rings; g++) {
      const float rr = r + g;
      int px = 0, py = 0;
      for (int i = 0; i <= S; i++) {
        const float th = nestRot[j] + len * i / S;
        const int x = (int)(cx + cosf(th) * rr), y = (int)(cy + sinf(th) * rr);
        if (i) line(px, py, x, y, v);
        px = x; py = y;
      }
    }
  }
  const int c = (W - 1) / 2;
  discV(c, c, 1 + (int)(geoBeatK * 3.0f), 255);
}

// 糸の万華鏡: 音の波(X)と少し後の波(Y)で糸を描き(音の形がそのまま糸の形になる)、ゆっくり回す。あとで 4方向に折り返す
static float kaleiA = 0.0f, kaleiD = 1.0f;
static void drawKalei(const Audio& au) {
  if (au.beat && rand32() % 100 < 30) kaleiD = -kaleiD;   // 拍でときどき回る向きを変える
  kaleiA += kaleiD * (0.015f + au.mid * 0.03f);
  if (kaleiA > 1000.0f || kaleiA < -1000.0f) kaleiA = 0.0f;
  if (au.waveN < 64) return;
  const int D = au.waveN / 16, M = 128, span = au.waveN - D;
  int peak = 1;                        // 小さい音でも糸が小さくなりすぎないよう、いちばん大きい値で割る
  for (int i = 0; i < M; i++) {
    const int v = au.wave[i * span / M];
    const int a = v < 0 ? -v : v;
    if (a > peak) peak = a;
  }
  float pk = peak / 32768.0f;
  if (pk < 0.2f) pk = 0.2f;
  const float sc = (34.0f + au.bass * 20.0f) / pk, c = cosf(kaleiA), s = sinf(kaleiA);
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  int px = 0, py = 0;
  for (int i = 0; i < M; i++) {
    const int k = i * span / M;
    const float l = au.wave[k] / 32768.0f, r = au.wave[k + D] / 32768.0f;
    const int x = (int)(cx + (l * c - r * s) * sc), y = (int)(cy + (l * s + r * c) * sc);
    if (i) line(px, py, x, y, 230);
    px = x; py = y;
  }
}

// 折り返し(明るい方をとる)。上下 / 左右 / 4方向
static void foldV() {
  for (int y = 0; y < H / 2; y++) {
    uint8_t* a = bufB + y * W;
    uint8_t* b = bufB + (H - 1 - y) * W;
    for (int x = 0; x < W; x++) { const uint8_t m = a[x] > b[x] ? a[x] : b[x]; a[x] = b[x] = m; }
  }
}
static void foldH() {
  for (int y = 0; y < H; y++) {
    uint8_t* row = bufB + y * W;
    for (int x = 0; x < W / 2; x++) { const uint8_t m = row[x] > row[W - 1 - x] ? row[x] : row[W - 1 - x]; row[x] = row[W - 1 - x] = m; }
  }
}
static void fold4() { foldH(); foldV(); }

// ---------------- step117: 光る棒・光の枠・オーロラ ----------------
// 光る棒: 下の 2か所から伸びる光の棒が、左右に振れる(低い音が強いほど大きく速く)。拍で振る向きを変え、先から高い音で火花
static float stickPh = 0.0f, stickKick = 0.0f;
static int   stickDir = 1;
static void drawSticks(const Audio& au) {
  if (au.beat) { stickDir = -stickDir; stickKick = 1.0f; }
  stickKick *= 0.85f;
  stickPh += (0.045f + au.bass * 0.09f + stickKick * 0.12f) * stickDir;
  if (stickPh > 1000.0f || stickPh < -1000.0f) stickPh = 0.0f;
  const float len = 36.0f + au.bass * 12.0f, swing = 0.5f + au.bass * 0.35f;
  for (int s = 0; s < 2; s++) {
    const float bx = s ? 80.0f : 40.0f, by = 112.0f;
    const float a = s ? 0.2f - swing * sinf(stickPh + 0.6f) : -0.2f + swing * sinf(stickPh);   // 0 = まっすぐ上。左右は映したように振る
    const float dx = sinf(a), dy = -cosf(a);
    const float tx = bx + dx * len, ty = by + dy * len;
    for (int o = -1; o <= 1; o++) {    // 3本並べて太く(真ん中を明るく)
      const int ox = (int)(-dy * o), oy = (int)(dx * o);
      line((int)bx + ox, (int)by + oy, (int)tx + ox, (int)ty + oy, o ? 170 : 225);
    }
    discV((int)tx, (int)ty, 2 + (int)(stickKick * 2.0f), 255);   // 先の光
    const int n = (int)(au.treble * 6.0f);
    for (int k = 0; k < n; k++) {      // 火花
      const uint32_t r = rand32();
      plot((int)tx + (int)(r % 13) - 6, (int)ty + (int)((r >> 8) % 13) - 6, (uint8_t)(190 + (r >> 16) % 66));
    }
  }
}

// 光の枠: 縁に四角い枠を描く(辺は音の波で少しゆれ、中くらいの音で少し回る)。表で真ん中へ縮むので、奥へ続くトンネルになる
static float frameA = 0.0f;
static void drawFrames(const Audio& au) {
  frameA += 0.004f + au.mid * 0.012f;
  if (frameA > 1000.0f) frameA -= 1000.0f;
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  const int rings = au.beat ? 2 : 1;
  for (int g = 0; g < rings; g++) {
    const float h = 48.0f - g * 3.0f;   // 縁から少し離す(表の外は端の色がくり返すため)
    const float tw = 0.18f * sinf(frameA * 3.0f);   // ゆっくり傾く
    const float ca = cosf(tw), sa = sinf(tw);
    const uint8_t v = au.beat ? 255 : (uint8_t)(110 + au.bass * 120.0f);
    const int S = 16;                  // 1辺を 16 に分けて、波でゆらす
    int px = 0, py = 0;
    for (int i = 0; i <= S * 4; i++) {
      const int side = (i / S) & 3, k = i % S;
      const float t = -1.0f + 2.0f * k / S;
      float x, y;
      switch (side) {
        case 0: x = t; y = -1.0f; break;
        case 1: x = 1.0f; y = t; break;
        case 2: x = -t; y = 1.0f; break;
        default: x = -1.0f; y = -t; break;
      }
      const float w = 1.0f + waveAt(au, i % (S * 4), S * 4) * 0.06f;
      const float X = x * h * w, Y = y * h * w;
      const int sx = (int)(cx + X * ca - Y * sa), sy = (int)(cy + X * sa + Y * ca);
      if (i) line(px, py, sx, sy, v);
      px = sx; py = sy;
    }
  }
  const int c = (W - 1) / 2;
  discV(c, c, 1 + (int)(geoBeatK * 2.0f), 200);   // 奥の光
}

// オーロラ: 上の縁がゆっくり波打つ光のカーテン。縁が一番明るく、下へ薄くなる縦の筋。明るさは横に流れる。星は上の方に
static float auroraT = 0.0f;
static uint8_t auStarX[20], auStarY[20];
static bool auStars = false;
static void drawAurora(const Audio& au) {
  if (!auStars) {
    uint32_t s = 12345u;
    for (int i = 0; i < 20; i++) {
      s ^= s << 13; s ^= s >> 17; s ^= s << 5;
      auStarX[i] = (uint8_t)(s % W);
      auStarY[i] = (uint8_t)((s >> 8) % 40);
    }
    auStars = true;
  }
  auroraT += 0.02f + au.mid * 0.03f;
  if (auroraT > 1000.0f) auroraT -= 1000.0f;
  for (int i = 0; i < 20; i++) {       // 星(高い音でまたたく)
    const uint32_t r = rand32();
    plot(auStarX[i], auStarY[i], (uint8_t)(60 + ((r & 7) < 2 ? (int)(au.treble * 120.0f) : 0)));
  }
  const float len = 26.0f + au.bass * 22.0f;
  for (int x = 0; x < W; x++) {
    const float top = 44.0f + 10.0f * sinf(x * 0.045f + auroraT) + 5.0f * sinf(x * 0.12f - auroraT * 1.7f)
                      + waveAt(au, x, W) * 6.0f;
    float k = 0.55f + 0.45f * sinf(x * 0.08f - auroraT * 2.3f);   // 横に流れる明るさ
    k *= 0.6f + au.mid * 0.6f;
    if (k > 1.0f) k = 1.0f;
    const int y0 = (int)top, n = (int)(len * (0.6f + 0.4f * k));
    const float v0 = 120.0f + 135.0f * k;
    for (int j = 0; j < n; j++) {
      const float f = 1.0f - (float)j / n;
      plot(x, y0 + j, (uint8_t)(v0 * f * f));
    }
  }
}

// ---- step123: プラズマ・干渉じま ----
// 明るさは「輪」の値(255 の次が 0)。色の表もくり返しにする(palette)
static int8_t   psSin[256];            // round(127·sin(2πk/256))
static bool     psSinReady = false;
static uint8_t* psBig = nullptr;       // 240×240: (x,y) から真ん中 (120,120) までの距離 × 1.5(255 まで)。PSRAM
static bool     psBigTried = false;
static uint32_t psLastMs = 0;
static float    psQ1 = 0, psQ2 = 0, psQ3 = 0, psQ4 = 0, psCol = 0, psPh = 0;
static int      psFor = -1;            // 今の状態を作ったゆがめ方(替わったら頭から)
static const float PS_WRAP = 20.0f * 3.14159265f;   // sin(q)・cos(0.7q)・sin(1.3q) のどれも 1周する長さ

static void psPrepare(int p) {
  if (!psSinReady) {
    for (int k = 0; k < 256; k++) psSin[k] = (int8_t)lroundf(127.0f * sinf(2.0f * PI_F * k / 256.0f));
    psSinReady = true;
  }
  if (!psBig && !psBigTried) {         // 1回だけ試す(取れなければ psRad が計算する)
    psBigTried = true;
    psBig = (uint8_t*)malloc(240 * 240);
    if (psBig) {
      for (int y = 0; y < 240; y++)
        for (int x = 0; x < 240; x++) {
          const int v = (int)(sqrtf((float)((x - 120) * (x - 120) + (y - 120) * (y - 120))) * 1.5f);
          psBig[y * 240 + x] = (uint8_t)(v > 255 ? 255 : v);
        }
    }
  }
  if (psFor != p) { psQ1 = psQ2 = psQ3 = psQ4 = psCol = psPh = 0; psFor = p; psLastMs = 0; }
}
// 前の枚からの時間 ÷ 83ms(見本は 1秒 12枚で作った)。速さが枚数で変わらないように
static float psStep(uint32_t ms) {
  float k = psLastMs ? (ms - psLastMs) / 83.3f : 1.0f;
  psLastMs = ms;
  return k < 0.1f ? 0.1f : k > 3.0f ? 3.0f : k;
}
// 点 (cx,cy) からの距離の、y 行目の並び(x = 0〜119 を引く)。表が無ければ row に計算して返す
static const uint8_t* psRadRow(int y, int cx, int cy, uint8_t* row) {
  if (psBig) return psBig + (y - cy + 120) * 240 + (120 - cx);
  const float dy = (float)(y - cy);
  for (int x = 0; x < W; x++) {
    const float dx = (float)(x - cx);
    const int v = (int)(sqrtf(dx * dx + dy * dy) * 1.5f);
    row[x] = (uint8_t)(v > 255 ? 255 : v);
  }
  return row;
}
static void psWrap(float& q, float per) { if (q > per) q -= per; else if (q < -per) q += per; }

// プラズマ: 横・縦・斜めの波と、動く点からの輪の波を足す
static void drawPlasma(const Audio& au) {
  psPrepare(P_PLASMA);
  const float k = psStep(au.ms);
  const float sp = 0.6f + au.bass * 2.0f;
  psQ1 += 1.7f * sp * k; psQ2 += 2.3f * sp * k; psQ3 -= 1.3f * sp * k;
  psQ4 += (0.02f + au.bass * 0.03f) * k;
  psCol += (2.0f + au.bass * 4.0f) * k;
  if (au.beat) psCol += 48.0f;
  psWrap(psQ1, 25600.0f); psWrap(psQ2, 25600.0f); psWrap(psQ3, 25600.0f); psWrap(psCol, 25600.0f); psWrap(psQ4, PS_WRAP);
  const int i1 = (int)psQ1 & 255, i2 = (int)psQ2 & 255, i3 = (int)psQ3 & 255, c = (int)psCol & 255;
  const int mx = 60 + (int)(34.0f * sinf(psQ4)), my = 60 + (int)(34.0f * cosf(psQ4 * 0.7f));
  uint8_t tmp[W];
  for (int y = 0; y < H; y++) {
    const int ty = psSin[(y * 4 + i2) & 255];
    const uint8_t* rm = psRadRow(y, mx, my, tmp);
    uint8_t* d = bufB + y * W;
    for (int x = 0; x < W; x++) {
      const int s = psSin[(x * 3 + i1) & 255] + ty + psSin[((x + y) * 2 + i3) & 255] + psSin[(rm[x] * 2) & 255];
      d[x] = (uint8_t)((((s + 512) >> 1) + c) & 255);
    }
  }
}

// 干渉じま: 動く 2つの点からの輪の波を足す(間隔はふつう、なめらかに混ざる)
static void drawMoire(const Audio& au) {
  psPrepare(P_MOIRE);
  const float k = psStep(au.ms);
  psQ1 += (0.02f + au.bass * 0.04f) * k;
  psQ2 += (0.017f + au.mid * 0.03f) * k;
  psPh += (1.0f + au.bass * 2.0f) * k;
  psCol += (1.0f + au.bass * 1.5f) * k;
  if (au.beat) psCol += 12.0f;
  psWrap(psQ1, PS_WRAP); psWrap(psQ2, PS_WRAP); psWrap(psPh, 25600.0f); psWrap(psCol, 25600.0f);
  const int k16 = 56 + (int)(au.mid * 20.0f), c = (int)psCol & 255, p = (int)psPh & 255;
  const int ax = 60 + (int)(32.0f * sinf(psQ1)), ay = 60 + (int)(32.0f * cosf(psQ1 * 0.7f));
  const int bx = 60 + (int)(32.0f * sinf(psQ2 * 1.3f + 2.0f)), by = 60 + (int)(32.0f * cosf(psQ2 + 1.0f));
  uint8_t ta[W], tb[W];
  for (int y = 0; y < H; y++) {
    const uint8_t* ra = psRadRow(y, ax, ay, ta);
    const uint8_t* rb = psRadRow(y, bx, by, tb);
    uint8_t* d = bufB + y * W;
    for (int x = 0; x < W; x++) {
      const int s = psSin[(((ra[x] * k16) >> 4) - p) & 255] + psSin[(((rb[x] * k16) >> 4) - p) & 255];
      d[x] = (uint8_t)((((s + 256) >> 1) + c) & 255);
    }
  }
}

// ---- step131: うずの煙・光のトンネル・万華鏡の花・流れる星雲 ----
// うずの煙: 縁の近くを回る 2本の弧(音の波でゆれる)と弧の先の光。表 9 で真ん中へうずを巻いて吸い込まれる。高い音で縁に粒
static float smA = 0.0f;
static void drawSmoke(const Audio& au) {
  smA += 0.03f + au.mid * 0.04f;
  if (smA > 1000.0f) smA -= 1000.0f;
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f, R = 44.0f + au.bass * 8.0f;
  const int S = 48;
  for (int g = 0; g < 2; g++) {
    int px = 0, py = 0;
    for (int i = 0; i <= S; i++) {
      const float th = smA + g * PI_F + i * 2.4f / S;
      const float r = R + waveAt(au, i + g * S, 2 * S + 1) * 12.0f;
      const int x = (int)(cx + cosf(th) * r), y = (int)(cy + sinf(th) * r);
      if (i) line(px, py, x, y, 235);
      px = x; py = y;
    }
    const float te = smA + g * PI_F + 2.4f;
    discV((int)(cx + cosf(te) * R), (int)(cy + sinf(te) * R), 1 + (au.beat ? 2 : 0), 255);
  }
  const int n = (int)(au.treble * 8.0f);
  for (int k = 0; k < n; k++) {
    const uint32_t r = rand32();
    const float th = (r % 628) / 100.0f, rr = 50.0f + (r >> 10) % 8;
    plot((int)(cx + cosf(th) * rr), (int)(cy + sinf(th) * rr), (uint8_t)(190 + (r >> 16) % 66));
  }
}

// 光のトンネル: 真ん中から多角形の輪を出して、回しながら外へ広げる(輪はその場で描く)。外ほど明るく、画面の外へ出たら消す
struct TunRing { float r, a; uint8_t n, v; };
static const int TUN_MAX = 14;
static TunRing tunR[TUN_MAX];
static int   tunCount = 0, tunN = 4, tunBeats = 0, tunF = 0;
static float tunA = 0.0f;
static void drawTunnel2(const Audio& au) {
  if (au.beat && ++tunBeats % 2 == 0) tunN = 3 + (int)(rand32() % 4);
  tunA += 0.03f + au.mid * 0.05f;
  if (tunA > 1000.0f) tunA -= 1000.0f;
  if (au.beat || ++tunF % 4 == 0) {    // 輪を 1つ出す(いっぱいなら一番古いのを捨てる)
    if (tunCount >= TUN_MAX) { memmove(tunR, tunR + 1, sizeof(TunRing) * (TUN_MAX - 1)); tunCount--; }
    tunR[tunCount++] = { 4.0f, tunA, (uint8_t)tunN, (uint8_t)(au.beat ? 255 : 190) };
  }
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f, g = 1.06f + au.bass * 0.04f;
  int keepN = 0;
  for (int j = 0; j < tunCount; j++) {
    TunRing q = tunR[j];
    q.r *= g;
    q.a += 0.02f;
    if (q.r > 95.0f) continue;
    tunR[keepN++] = q;
    const int S = q.n * 8;
    float vf = q.v * (0.55f + q.r / 60.0f);
    const uint8_t v = (uint8_t)(vf > 255.0f ? 255.0f : vf);
    int px = 0, py = 0;
    for (int i = 0; i <= S; i++) {
      const int k = i / 8;
      const float f = (i % 8) / 8.0f;
      const float a0 = q.a + 2.0f * PI_F * k / q.n, a1 = q.a + 2.0f * PI_F * (k + 1) / q.n;
      const float x = cosf(a0) * (1.0f - f) + cosf(a1) * f, y = sinf(a0) * (1.0f - f) + sinf(a1) * f;
      const float r = q.r * (1.0f + waveAt(au, i % S, S) * 0.12f);
      const int sx = (int)(cx + x * r), sy = (int)(cy + y * r);
      if (i) line(px, py, sx, sy, v);
      px = sx; py = sy;
    }
  }
  tunCount = keepN;
  const int c = (W - 1) / 2;
  discV(c, c, 1 + (au.beat ? 2 : 0), 255);
}

// 8方向に折り返す(対角線 → 左右 → 上下。明るい方をとる)
static void fold8() {
  for (int y = 0; y < H; y++)
    for (int x = y + 1; x < W; x++) {
      uint8_t& a = bufB[y * W + x];
      uint8_t& b = bufB[x * W + y];
      const uint8_t m = a > b ? a : b;
      a = b = m;
    }
  foldH();
  foldV();
}

// 万華鏡の花: 真ん中から外への曲線 1本(先ほど明るく、音の波でうねる)と先の光を、8方向に折り返す
static float blA = 0.0f;
static void drawBloom(const Audio& au) {
  blA += 0.02f + au.mid * 0.03f;
  if (blA > 1000.0f) blA -= 1000.0f;
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f, L = 36.0f + au.bass * 10.0f;
  const int S = 40;
  int px = 0, py = 0;
  for (int i = 0; i <= S; i++) {
    const float t = (float)i / S, r = 3.0f + t * L;
    const float th = blA + t * 1.2f + waveAt(au, i, S + 1) * 0.6f * t;
    const int x = (int)(cx + cosf(th) * r), y = (int)(cy + sinf(th) * r);
    if (i) line(px, py, x, y, (uint8_t)(120 + t * 110.0f));
    px = x; py = y;
  }
  discV(px, py, 1 + (int)(au.mid * 2.0f), 255);
  fold8();
}

// 流れる星雲: 動く光の玉 4つ(真ん中ほど明るいぼんやりした玉。低い音で大きく明るく)。高い音で星。
//   最後に次の絵の流れ(nbRow・nbCol)を作る(低い音が強いほど大きくゆれる)
static float nbP[4] = { 0.0f, 1.6f, 3.1f, 4.7f };
static float nbT = 0.0f;
static void drawNebula(const Audio& au) {
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  for (int k = 0; k < 4; k++) {
    nbP[k] += 0.012f + au.mid * 0.02f;
    if (nbP[k] > 1000.0f) nbP[k] -= 1000.0f;
    const float x = cx + 38.0f * sinf(nbP[k] * 1.3f + k), y = cy + 38.0f * cosf(nbP[k] * 0.9f + 2 * k);
    const int R = (int)(6.0f + au.bass * 6.0f);
    const float v = 150.0f + au.bass * 100.0f;
    for (int dy = -R; dy <= R; dy++)
      for (int dx = -R; dx <= R; dx++) {
        const float d = (float)(dx * dx + dy * dy) / (R * R);
        if (d <= 1.0f) plot((int)(x + dx), (int)(y + dy), (uint8_t)(v * (1.0f - d)));
      }
  }
  const int n = (int)(au.treble * 8.0f);
  for (int k = 0; k < n; k++) {
    const uint32_t r = rand32();
    plot((int)(r % W), (int)((r >> 8) % H), (uint8_t)(200 + (r >> 16) % 56));
  }
  nbT += 0.025f + au.bass * 0.03f;
  if (nbT > 1000.0f) nbT -= 1000.0f;
  const float amp = (1.1f + au.bass * 1.2f) * 16.0f;
  for (int y = 0; y < H; y++) nbRow[y] = (int16_t)(amp * sinf(y * 0.07f + nbT) + 8.0f * sinf(y * 0.19f - nbT * 1.7f));
  for (int x = 0; x < W; x++) nbCol[x] = (int16_t)(amp * cosf(x * 0.06f - nbT * 1.3f) + 8.0f * sinf(x * 0.17f + nbT * 2.1f));
}

// ---- step132: 回る十字 ----
// crEnv(0〜1): 出て 150ms で 1、終わりの 700ms で 0 へ。出ている間は crossRaster が前の絵を行ごとに横へずらし(1/16 点)、
// crossDraw が真ん中を通る 2本の線(長さ 180、音の波で ±2 点)と真ん中の玉を描く。2本の開きは 1.0±0.45 rad で「X」と「十」の間を行き来する
static float    crT = 0.0f, crA = 0.0f, crEnv = 0.0f;
static uint32_t crStart = 0, crEnd = 0, crNext = 0, crLastMs = 0, crCount = 0;
static bool     crOn = false, crForce = false, crMsOk = false;
static int16_t  rsOff[H];
static const uint32_t CR_IN_MS = 150, CR_OUT_MS = 700;

void crossForce() { crForce = true; }
uint32_t crossCount() { return crCount; }
bool crossActive() { return crOn; }

static void crossStep(const Audio& au) {
  const uint32_t ms = au.ms;
  float k = crMsOk ? (ms - crLastMs) / 50.0f : 1.0f;   // 見本は 1秒に 20枚(50ms)で決めたので、その何枚分か
  if (k < 0.2f) k = 0.2f;
  if (k > 3.0f) k = 3.0f;
  if (!crMsOk) { crNext = ms + 4000; crMsOk = true; }  // 開いてすぐには出さない
  crLastMs = ms;
  if (!crossAllowed(curPattern)) { crOn = false; crForce = false; crEnv = 0.0f; return; }
  if (!crOn && (crForce || (au.beat && (int32_t)(ms - crNext) >= 0 && rand32() % 100 < 30))) {
    crOn = true; crForce = false; crCount++;
    crStart = ms;
    crEnd = ms + 2000 + rand32() % 2000;
  }
  if (crOn && (int32_t)(ms - crEnd) >= 0) {
    crOn = false;
    crNext = ms + 5000 + rand32() % 7000;
  }
  if (!crOn) { crEnv = 0.0f; return; }
  const float a = (ms - crStart) / (float)CR_IN_MS, b = (int32_t)(crEnd - ms) / (float)CR_OUT_MS;
  crEnv = a < b ? a : b;
  if (crEnv > 1.0f) crEnv = 1.0f;
  crT += 0.05f * k;
  crA += (0.04f + au.mid * 0.06f) * k + (au.beat ? 0.2f : 0.0f);
  if (crT > 1000.0f) crT -= 1000.0f;
  if (crA > 1000.0f) crA -= 1000.0f;
  const float amp = crEnv * (1.2f + au.bass * 2.5f) * k * 16.0f, fq = 0.22f + 0.1f * sinf(crT * 0.7f), ph = crT * 4.0f;
  for (int y = 0; y < H; y++) rsOff[y] = (int16_t)(amp * sinf(y * fq + ph));
}

// 前の絵(bufB)を行ごとに横へ rsOff[y]/16 点ずらす。間は前後 2点を混ぜ、外は端の点
static void crossRaster() {
  if (!crOn) return;
  uint8_t row[W];
  for (int y = 0; y < H; y++) {
    const int o = rsOff[y];
    if (o == 0) continue;
    uint8_t* d = bufB + y * W;
    memcpy(row, d, W);
    const int io = o >> 4, fr = o & 15;  // o = io×16 + fr(io は切り下げ)
    for (int x = 0; x < W; x++) {
      int sa = x - io, sb = sa - 1;
      if (sa < 0) sa = 0; else if (sa > W - 1) sa = W - 1;
      if (sb < 0) sb = 0; else if (sb > W - 1) sb = W - 1;
      d[x] = (uint8_t)((row[sa] * (16 - fr) + row[sb] * fr + 8) >> 4);
    }
  }
}

static void crossDraw(const Audio& au) {
  if (!crOn || crEnv <= 0.0f) return;
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f, gap = 1.0f + 0.45f * sinf(crT * 1.1f);
  const int S = 60;
  int v = (int)(255.0f * crEnv);
  if (v < 1) return;
  for (int g = 0; g < 2; g++) {
    const float th = crA + g * gap, c = cosf(th), s = sinf(th);
    int px = 0, py = 0;
    for (int i = 0; i <= S; i++) {
      const float u = -90.0f + 180.0f * i / S, wv = waveAt(au, i, S + 1) * 2.0f * crEnv;
      const int x = (int)(cx + c * u - s * wv), y = (int)(cy + s * u + c * wv);
      if (i) line(px, py, x, y, (uint8_t)v);
      px = x; py = y;
    }
  }
  discV((W - 1) / 2, (H - 1) / 2, 2 + (int)(au.bass * 3.0f), v);
}

// ---- step133: 花火 ----
// 打ち上げ(fwShow)の間、拍で 1つ開く。火の粉は fwP に詰めて持ち、消えたら最後のものを入れて詰める
struct Spark { float x, y, px, py, vx, vy, age, life; };
static const int FW_MAX = 300;
static Spark*   fwP = nullptr;          // FW_MAX 個(9.6KB)。最初に要るときに malloc(4KB を超えるので PSRAM)。取れなければ花火なし
static bool     fwTried = false;
static int      fwN = 0;
static bool     fwShow = false, fwForce = false, fwMsOk = false;
static uint32_t fwShowEnd = 0, fwNext = 0, fwLastBurst = 0, fwLastMs = 0, fwCount = 0;

void fireForce() { fwForce = true; }
uint32_t fireCount() { return fwCount; }
bool fireActive() { return fwShow || fwN > 0; }
int  fireSparks() { return fwN; }

static void fireBurst(const Audio& au) {
  const float cx = 25.0f + rand32() % 70, cy = 16.0f + rand32() % 50;
  const int n = 60 + rand32() % 30;
  const bool ring = rand32() % 3 == 0;
  const float sp = 1.6f + au.bass * 1.3f;
  for (int i = 0; i < n && fwN < FW_MAX; i++) {
    const float a = 2.0f * PI_F * i / n + (rand32() % 100) / 400.0f;
    const float s = sp * (ring ? 1.0f : 0.35f + (rand32() % 65) / 100.0f);
    Spark& p = fwP[fwN++];
    p.x = p.px = cx; p.y = p.py = cy;
    p.vx = cosf(a) * s; p.vy = sinf(a) * s;
    p.age = 0.0f; p.life = 24.0f + rand32() % 16;
  }
  discV((int)cx, (int)cy, 3, 255);     // 開いた所の光
  fwCount++;
}

// frame の頭(十字の後)で: 打ち上げを始める・やめる、開く、火の粉を動かす
static void fireStep(const Audio& au) {
  const uint32_t ms = au.ms;
  float k = fwMsOk ? (ms - fwLastMs) / 50.0f : 1.0f;   // 見本は 1秒に 20枚(50ms)で決めた
  if (k < 0.2f) k = 0.2f;
  if (k > 3.0f) k = 3.0f;
  if (!fwMsOk) { fwNext = ms + 4000; fwMsOk = true; }  // 開いてすぐには出さない
  fwLastMs = ms;
  if (!fwTried) { fwTried = true; fwP = (Spark*)malloc(sizeof(Spark) * FW_MAX); }
  if (!fwP || !fireAllowed(curPattern)) { fwShow = false; fwForce = false; fwN = 0; return; }
  if (!fwShow && (fwForce || (au.beat && !crOn && (int32_t)(ms - fwNext) >= 0 && rand32() % 100 < 25))) {
    fwShow = true;
    fwShowEnd = ms + 2000 + rand32() % 2000;
    fwLastBurst = ms - 1000;
    if (fwForce) { fwForce = false; fireBurst(au); fwLastBurst = ms; }   // 頼まれたらすぐ 1つ
  }
  if (fwShow && (int32_t)(ms - fwShowEnd) >= 0) {
    fwShow = false;
    fwNext = ms + 6000 + rand32() % 8000;
  }
  if (fwShow && au.beat && ms - fwLastBurst >= 300 && rand32() % 10 < 6) {
    fireBurst(au);
    fwLastBurst = ms;
  }
  const float d = powf(0.95f, k), g = 0.045f * k;
  for (int i = fwN - 1; i >= 0; i--) {
    Spark& p = fwP[i];
    p.px = p.x; p.py = p.y;
    p.vx *= d; p.vy = p.vy * d + g;
    p.x += p.vx * k; p.y += p.vy * k;
    p.age += k;
    if (p.age >= p.life || p.y > H + 2) fwP[i] = fwP[--fwN];
  }
}

static void fireDraw() {
  for (int i = 0; i < fwN; i++) {
    const Spark& p = fwP[i];
    const float f = 1.0f - p.age / p.life;
    int v = 90 + (int)(165.0f * f);
    if (f < 0.3f && (rand32() & 1)) v >>= 1;   // 消える前はちらちら
    line((int)p.px, (int)p.py, (int)p.x, (int)p.y, (uint8_t)v);
  }
}

// 絵を描き終えたら: 十字と花火を上に描いて、入れ替える
static void endFrame(const Audio& au) {
  crossDraw(au);
  fireDraw();                          // step133
  uint8_t* t = bufA; bufA = bufB; bufB = t;
  warped = 0;
}

void frame(const Audio& au, uint32_t rnd) {
  rng ^= rnd | 1;
  if (rng == 0) rng = 1;               // 0 になると xorshift が止まる
  warp(H);                             // step43: まだゆがめていない行を終わらせる(先に進めてあれば何もしない)
  if (ghostA) {                        // step120: 残像も 1枚進める
    ghostWarp(H);
    uint8_t* t = ghostA; ghostA = ghostB; ghostB = t;
    ghostWarped = 0;
  }
  crossStep(au);                       // step132: 十字(出ている間は残像を行ごとにずらす)
  crossRaster();
  fireStep(au);                        // step133: 花火(描くのは endFrame)
  geoBeatK = au.beat ? 1.0f : geoBeatK * 0.8f;   // step86
  if (curPattern >= P_ORBIT) {         // step86: 線で描く形
    switch (curPattern) {
      case P_ORBIT:   drawOrbit(au); break;
      case P_ORBIT_V: drawOrbit(au); foldV(); break;
      case P_TORUS:   drawTorus(au); break;
      case P_MORPH:   drawMorph(au); break;
      case P_MORPH_H: drawMorph(au); foldH(); break;
      case P_FLOWER:  drawFlower(au); break;
      case P_NEST:    drawNest(au); break;
      case P_STICKS:  drawSticks(au); break;     // step117
      case P_FRAMES:  drawFrames(au); break;
      case P_AURORA:  drawAurora(au); break;
      case P_PLASMA:  drawPlasma(au); break;     // step123
      case P_MOIRE:   drawMoire(au); break;
      case P_SMOKE:   drawSmoke(au); break;      // step131
      case P_TUNNEL2: drawTunnel2(au); break;
      case P_BLOOM:   drawBloom(au); break;
      case P_NEBULA:  drawNebula(au); break;
      default:        drawKalei(au); fold4(); break;
    }
    endFrame(au);
    return;
  }
  if (curPattern == P_FOREST) {        // step74
    drawForest(au);
    endFrame(au);
    return;
  }
  if (curPattern == P_CUBE) {          // step73
    drawCube(au);
    endFrame(au);
    return;
  }
  if (curPattern == P_MIRROR) {        // step72
    drawMirror(au);
    mirrorAll();
    endFrame(au);
    return;
  }
  if (curPattern == P_ORBS) {          // step71
    drawOrbs(au);
    endFrame(au);
    return;
  }
  const float cx = (W - 1) * 0.5f, cy = (H - 1) * 0.5f;
  // 2. 音の波を丸く(低い音が強いほど大きく)
  int px0 = 0, py0 = 0, fx = 0, fy = 0;
  const float r0 = 20.0f + au.bass * 12.0f;
  for (int k = 0; k <= NP; k++) {
    int kk = k % NP;
    float s = au.waveN > 0 ? au.wave[(long)kk * au.waveN / NP] / 32768.0f : 0.0f;
    float r = r0 + s * 18.0f;
    int x = (int)(cx + r * ringCos[kk]), y = (int)(cy + r * ringSin[kk]);
    if (k == 0) { fx = x; fy = y; }
    else line(px0, py0, k == NP ? fx : x, k == NP ? fy : y, 255);
    px0 = x; py0 = y;
  }
  // 強い拍: 真ん中に輪(ゆがめ方で外へ飛んでいく)
  if (au.beat) {
    const int icx = (int)cx, icy = (int)cy;
    for (int k = 0; k < BEAT_PTS; k++) plot(icx + beatDx[k], icy + beatDy[k], 255);
  }
  // 高い音: 光の粒
  int n = (int)(au.treble * 14.0f);
  for (int k = 0; k < n; k++) {
    uint32_t r = rand32();
    int x = (int)(r % W), y = (int)((r >> 8) % H);
    plot(x, y, (uint8_t)(200 + (r >> 16) % 56));
  }
  // 中くらいの音: 横の短い線が真ん中あたりに
  if (au.mid > 0.55f) {
    uint32_t r = rand32();
    int y = (int)(cy - 20 + (r % 40)), x0 = (int)(r >> 8) % (W / 2);
    line(x0, y, x0 + 10 + (int)(au.mid * 30), y, 230);
  }
  endFrame(au);                        // step43: 次の絵はまだ 1行もゆがめていない(warped = 0)
}

// h(0〜1)・s・v → RGB565
static uint32_t* sRgbOut = nullptr;   // step99: paletteRgb のときだけ。hsv565 が 0xRRGGBB をここ(sRgbI 番目)にも書く
static int sRgbI = 0;

static uint16_t hsv565(float h, float s, float v) {
  h -= floorf(h);
  float r, g, b;
  float i = floorf(h * 6.0f), f = h * 6.0f - i;
  float p = v * (1 - s), q = v * (1 - s * f), t = v * (1 - s * (1 - f));
  switch ((int)i % 6) {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    case 4: r = t; g = p; b = v; break;
    default: r = v; g = p; b = q; break;
  }
  int R = (int)(r * 255 + 0.5f), G = (int)(g * 255 + 0.5f), B = (int)(b * 255 + 0.5f);
  if (sRgbOut && sRgbI < 256) sRgbOut[sRgbI++] = ((uint32_t)R << 16) | ((uint32_t)G << 8) | (uint32_t)B;   // step99: 8ビットの色も残す
  return (uint16_t)(((R & 0xF8) << 8) | ((G & 0xFC) << 3) | (B >> 3));
}

static uint16_t rgb565(float r, float g, float b) {   // 0〜255
  int R = (int)(r + 0.5f), G = (int)(g + 0.5f), B = (int)(b + 0.5f);
  R = R < 0 ? 0 : R > 255 ? 255 : R; G = G < 0 ? 0 : G > 255 ? 255 : G; B = B < 0 ? 0 : B > 255 ? 255 : B;
  return (uint16_t)(((R & 0xF8) << 8) | ((G & 0xFC) << 3) | (B >> 3));
}

void palette(float hue, uint16_t* pal) {
  if (cyclic(curPattern)) {            // step123: くり返しの色の表(0 と 255 がつながる)
    const bool moire = curPattern == P_MOIRE;
    for (int i = 0; i < 256; i++) {
      const float t = i / 256.0f;
      if (moire) {                     // 近い色(hue-0.1 〜 hue+0.22)を行って戻る。明るさの帯 1本
        const float c = cosf(2.0f * PI_F * t), w = 0.5f - 0.5f * c, b = 0.5f + 0.5f * c;
        pal[i] = hsv565(hue - 0.1f + 0.32f * w, 0.75f + 0.15f * b, 0.18f + 0.82f * b);
      } else {                         // 虹 1周、明るさの帯 2本
        const float b = 0.5f + 0.5f * cosf(2.0f * PI_F * t * 2.0f);
        pal[i] = hsv565(hue + t, 0.8f + 0.2f * b, 0.22f + 0.78f * b);
      }
    }
    return;
  }
  if (curPattern >= P_SMOKE && curPattern <= P_NEBULA) {   // step131: 4つそれぞれの色の表
    for (int i = 0; i < 256; i++) {
      const float t = i / 255.0f;
      float h, s, v;
      switch (curPattern) {
        case P_SMOKE:   h = hue + 0.4f * (1.0f - t); s = 0.95f - 0.6f * t * t * t; v = 1.35f * t; break;   // 古い残像ほど色をずらす
        case P_TUNNEL2: h = hue + 0.7f * t; s = 1.0f - 0.5f * t * t * t * t; v = 1.25f * t; break;     // 外の明るい輪ほど色が回る
        case P_BLOOM:   h = hue + 0.25f - 0.25f * t; s = 0.9f - 0.5f * t * t * t; v = 1.4f * t; break;
        default:        h = hue + 0.5f * (1.0f - t) * (1.0f - t); s = 0.85f - 0.5f * t * t; v = 1.1f * powf(t, 0.8f); break;   // 星雲: 薄い所は反対の色
      }
      pal[i] = hsv565(h, s, v > 1.0f ? 1.0f : v);
    }
    return;
  }
  if (curPattern == P_FOREST) {        // step74: 空・月・木は hue+0.6 の色合い(時間で回る)、ホタルと光の線はその反対側(hue)
    const float h = hue + 0.6f;
    for (int i = 0; i < 256; i++) {
      if (i < 96) { float t = i / 95.0f; pal[i] = hsv565(h, 0.7f, 0.05f + 0.45f * t); }                 // 空
      else if (i < 128) { float t = (i - 96) / 31.0f; pal[i] = hsv565(h, 0.35f * (1 - t), 0.55f + 0.45f * t); }   // 月・星・木の縁
      else if (i < 192) { float t = (i - 128) / 63.0f; pal[i] = hsv565(h, 0.55f, 0.03f + 0.40f * t); }  // 木(近いほど暗く)
      else { float t = (i - 192) / 63.0f, v = 0.4f + 0.65f * t; pal[i] = hsv565(hue, 0.9f - 0.5f * t, v > 1.0f ? 1.0f : v); }   // 光
    }
    return;
  }
  if (curPattern == P_MIRROR) {        // step72: 1つの色の系統(色合いの幅は小さく)。明るい所は白っぽく
    for (int i = 0; i < 256; i++) {
      float t = i / 255.0f;
      float v = t * 1.25f;
      if (v > 1.0f) v = 1.0f;
      pal[i] = hsv565(hue + 0.12f * t, 0.9f - 0.55f * t * t, v);
    }
    return;
  }
  if (curPattern == P_ORBS) {          // step71: 明るい(新しい)所は hue、暗い(古い)残像ほど色合いをずらす。いちばん明るい所は白っぽく
    for (int i = 0; i < 256; i++) {
      float t = i / 255.0f;
      float v = t * 1.5f;
      if (v > 1.0f) v = 1.0f;
      pal[i] = hsv565(hue + 0.55f * (1.0f - t), 1.0f - 0.55f * t * t * t, v);
    }
    return;
  }
  for (int i = 0; i < 256; i++) {
    float t = i / 255.0f;
    float v = t * 1.3f;                // 暗い所は黒、明るい所ほど色が付き、いちばん明るい所は白に近く
    if (v > 1.0f) v = 1.0f;
    pal[i] = hsv565(hue + 0.18f * t, 1.0f - 0.75f * t * t, v);
  }
}

// step99: palette と同じ色の表を、8ビットの色(0xRRGGBB)でも作る。palette の中では hsv565 を 0〜255 番の順に 1回ずつ呼ぶので、
//   呼ばれた順に rgb[] へ入れていけば番号がそろう
void paletteRgb(float hue, uint16_t* pal, uint32_t* rgb) {
  sRgbOut = rgb;
  sRgbI = 0;
  palette(hue, pal);
  sRgbOut = nullptr;
}

}  // namespace gm
