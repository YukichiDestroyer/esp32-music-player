// step166: カセットモードの音の計算(Arduino に依存しない)。16bit ステレオ 44.1kHz
//   Glide … 止める・始めるときに、テープのように速さ(と高さ)がなめらかに変わる
//           step167: 速さをゆっくり揺らす(ゆれ)。間の点は 8点のフィルター(cas_table.h)で作る(前は 2点の直線で、高い音がこもった)
//   Hiss  … step167: テープの「サー」という音
//   wind  … 巻き戻し・早送りの音。短い切れ端を速く(巻き戻しは逆向きに)読む
//   PC での確かめは tools/cassette_check.py(同じ計算の Python)
#pragma once
#include <stdint.h>
#include <string.h>
#include "cas_table.h"

namespace cas {

const uint32_t ONE  = 1u << 24;                    // 速さ 1.0
const uint32_t DOWN = ONE / (44100 * 55 / 100);    // 止まるまで 約0.55秒
const uint32_t UP   = ONE / (44100 * 35 / 100);    // 動き出すまで 約0.35秒
const int      BLK  = 64;                          // 1回に作るフレーム数(ゆれの速さはこの間 同じ)

// ゆれ: 3つの波(約0.6Hz・1.7Hz・7.3Hz)を足す。WSTEP は 1フレームに進む量(2^32 で 1周)、WAMP は速さの変わる量(ONE = 1.0)
const uint32_t WSTEP[3] = { 58435, 165567, 710963 };
const uint32_t WSTEP_R[3] = { 54106, 108212, 162318 };   // step172: レコード(1周に 1回・2回)
const int32_t  WAMP[5][3] = { { 0, 0, 0 }, { 30199, 13422, 8389 }, { 105696, 46976, 30199 },
                               { 25166, 5033, 0 }, { 83886, 16777, 0 } };   // step172: レコード 弱い(±0.16%)/ 強い(±0.54%)。前の 3つは   // オフ / 弱い(最大 ±0.31%)/ 強い(±1.09%)

struct Glide {
  uint32_t rate = 0;                   // 今の速さ(0〜ONE。ゆれは入れない)
  uint32_t ph   = 0;                   // h[3] と h[4] の間の位置
  uint32_t wp[3] = { 0, 0, 0 };        // ゆれの波の位置
  uint8_t  wow  = 0;                   // ゆれの強さ(0〜2 カセット、step172: 3〜4 レコード)
  int16_t  h[TAPS * 2] = { 0 };        // 受け取った音の最後の 8フレーム
  int32_t  lp[2] = { 0, 0 };           // 音をこもらせる分(16倍の値)
  uint32_t up = UP, down = DOWN;       // step172: 1フレームに変わる速さ(レコードはゆっくり)
};

inline uint32_t nextRate(const Glide& g, uint32_t r, bool run) {
  if (run) return r + g.up >= ONE ? ONE : r + g.up;
  return r <= g.down ? 0 : r - g.down;
}

// 今のゆれの倍率(ONE = 1.0)
inline uint32_t wowMul(const Glide& g) {
  int32_t v = 0;
  for (int i = 0; i < 3; i++) v += (int32_t)(((int64_t)SINE[g.wp[i] >> 24] * WAMP[g.wow][i]) >> 15);
  return ONE + v;
}
inline uint32_t stepOf(uint32_t r, uint32_t w) { return r == ONE ? w : (uint32_t)((uint64_t)r * w >> 24); }

// n フレーム(BLK まで)作るのに、元の音が何フレーム要るか(状態は変えない)。多くて n + 1
inline int need(const Glide& g, bool run, int n) {
  uint32_t r = g.rate, ph = g.ph, w = wowMul(g);
  int k = 0;
  while (n-- > 0) {
    r = nextRate(g, r, run);
    ph += stepOf(r, w);
    while (ph >= ONE) { ph -= ONE; k++; }
  }
  return k;
}

// buf は 頭の TAPS フレームが空き(ここで g.h を入れる)、その後ろに need() のフレーム数
inline void render(Glide& g, bool run, int16_t* buf, int16_t* out, int n) {
  const uint32_t w = wowMul(g);
  for (int i = 0; i < 3; i++) g.wp[i] += (g.wow > 2 ? WSTEP_R : WSTEP)[i] * (uint32_t)n;
  memcpy(buf, g.h, sizeof(g.h));
  const int16_t* s = buf;
  while (n-- > 0) {
    g.rate = nextRate(g, g.rate, run);
    g.ph += stepOf(g.rate, w);
    while (g.ph >= ONE) { g.ph -= ONE; s += 2; }
    const int16_t* c = COEF[g.ph >> 16];
    int32_t x[2] = { 8192, 8192 };
    for (int k = 0; k < TAPS; k++) { x[0] += s[k * 2] * c[k]; x[1] += s[k * 2 + 1] * c[k]; }
    int32_t a = g.rate >= ONE / 2 ? 32768 : (int32_t)(g.rate >> 8);     // 遅いほどこもる
    int32_t v = g.rate >= ONE / 4 ? 32768 : (int32_t)(g.rate >> 7);     // とても遅い所は小さく
    for (int c2 = 0; c2 < 2; c2++) {
      int32_t y = x[c2] >> 14;
      y = y > 32767 ? 32767 : y < -32768 ? -32768 : y;
      if (a == 32768) {
        g.lp[c2] = y * 16;
        out[c2] = (int16_t)y;
      } else {
        g.lp[c2] += (int32_t)(((int64_t)(y * 16 - g.lp[c2]) * a) >> 15);
        out[c2] = (int16_t)(((g.lp[c2] >> 4) * (int64_t)v) >> 15);
      }
    }
    out += 2;
  }
  memcpy(g.h, s, sizeof(g.h));
}

// そのまま流した out(n フレーム)の最後の 4フレームを覚える。次に render するときは、h の後ろ 4つに続きを入れる
inline void remember(Glide& g, const int16_t* out, int n) {
  int k = n < 4 ? n : 4;
  memmove(g.h, g.h + k * 2, (4 - k) * 4);
  memcpy(g.h + (4 - k) * 2, out + (n - k) * 2, k * 4);
  g.ph = 0;
}

// テープの「サー」。高い音が多めの雑音を足す。amp はオフ / 小さい / 大きい。テープが遅いときは小さく
const int32_t HISS[3] = { 0, 45, 150 };
struct Hiss {
  uint32_t s = 0x1234567;
  int32_t  lp[2] = { 0, 0 };
};
inline void addHiss(Hiss& z, int level, uint32_t rate, int16_t* out, int n) {
  const int32_t amp = (int32_t)((uint64_t)HISS[level] * 64 * rate >> 24);   // 64倍の値
  if (amp == 0) return;
  while (n-- > 0) {
    z.s ^= z.s << 13; z.s ^= z.s >> 17; z.s ^= z.s << 5;
    int32_t w[2] = { (int16_t)(z.s & 0xFFFF), (int16_t)(z.s >> 16) };
    for (int c = 0; c < 2; c++) {
      z.lp[c] += (w[c] - z.lp[c]) >> 3;
      int32_t y = out[c] + (((w[c] - (z.lp[c] * 3 >> 2)) * amp + (1 << 20)) >> 21);
      out[c] = (int16_t)(y > 32767 ? 32767 : y < -32768 ? -32768 : y);
    }
    out += 2;
  }
}

// 切れ端 p(len フレーム)を step(Q16、2.0 = 131072)ずつ読む。pos は Q16 の位置。終わったら false
//   両端の約4ms は音を小さくしてつなぐ。全体は半分の大きさ
const int FADE = 176;
inline void at(const int16_t* p, uint32_t len, uint32_t q, bool rev, int32_t* o) {
  uint32_t i = q >> 16, f = (q & 0xFFFF) >> 1;
  uint32_t j = i + 1 < len ? i + 1 : len - 1;
  if (rev) { i = len - 1 - i; j = len - 1 - j; }
  for (int c = 0; c < 2; c++) o[c] = p[i * 2 + c] + (((int32_t)p[j * 2 + c] - p[i * 2 + c]) * (int32_t)f >> 15);
}
inline bool windFrame(const int16_t* p, uint32_t len, uint32_t& pos, uint32_t step, bool rev, int16_t* out) {
  const uint32_t end = len << 16;
  if (len < 2 || pos >= end - 65536) return false;
  int32_t a[2], b[2];
  uint32_t q = pos + step / 2;
  at(p, len, pos, rev, a);
  at(p, len, q < end ? q : end - 1, rev, b);
  uint32_t k = pos / step, m = (end - 65536 - pos) / step;
  uint32_t e = k < m ? k : m;
  int32_t g = e >= (uint32_t)FADE ? 8192 : (int32_t)(e * 8192 / FADE);  // 8192 = 2つの平均 × 半分(Q15)
  for (int c = 0; c < 2; c++) out[c] = (int16_t)((a[c] + b[c]) * (int64_t)g >> 15);
  pos += step;
  return true;
}

}  // namespace cas
