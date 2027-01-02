// step172: レコードモードの音(Arduino に依存しない)。16bit ステレオ 44.1kHz
//   Noise … 盤の「サー」(小さい)・ときどきの「プチッ」・1周(1.8秒)ごとに同じ所で鳴る傷・針を落とす「ボッ」
//   速さ・ゆれは cassette.h の Glide を使う(up・down・wow 3〜4)
//   PC での確かめは tools/record_check.py(同じ計算の Python)
#pragma once
#include <stdint.h>
#include "cassette.h"

namespace rec {

const uint32_t REV  = 54106;                              // 1フレームに回る量(2^32 で 1周 = 33 1/3 回転)
const uint32_t UP   = cas::ONE / (44100 * 7 / 10);        // 回り出すまで 約0.7秒
const uint32_t DOWN = cas::ONE / (44100 * 11 / 10);       // 止まるまで 約1.1秒
// オフ / 小さい / 大きい
const int32_t  SURF[3]  = { 0, 16, 40 };                  // 盤の「サー」
const int32_t  POP[3]   = { 0, 900, 2600 };               // 「プチッ」の大きさ(いちばん大きいとき)
const uint32_t PROB[3]  = { 0, 4 * 97392, 9 * 97392 };    // 1秒に 約4回 / 約9回(2^32 / 44100 = 97392)
const int32_t  THUMP[3] = { 0, 2600, 5200 };              // 針を落とす音

struct Noise {
  uint32_t s = 0x2468ACE1, t = 0x13579BDF;
  int32_t  lp[2] = { 0, 0 };
  int32_t  a[2] = { 0, 0 }, b[2] = { 0, 0 };              // プチッの形(b − a。16倍の値)
  uint32_t ph = 0;                                        // 盤の向き
  uint32_t scr[2] = { 0x30000000, 0xB4000000 };           // 傷の場所
  uint32_t dropN = UINT32_MAX, dropPh = 0, dropEnv = 0;   // 針を落とす音(UINT32_MAX = 鳴っていない)
};
inline uint32_t rnd(uint32_t& x) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }
inline void drop(Noise& z) { z.dropN = 0; z.dropPh = 0; z.dropEnv = 1u << 24; }

// amp の大きさのプチッを 1つ。r で左右の強さ・向き・大きさを変える
inline void pop(Noise& z, int32_t amp, uint32_t r) {
  uint32_t u = (r >> 16) & 255;
  int32_t v = amp * (int32_t)(24 + ((u * u >> 8) * u >> 8)) >> 8;      // 小さいのが多く、大きいのは少し
  v *= (r >> 14) & 1 ? 34 : -34;
  int32_t l = v * (int32_t)(128 + (r & 127)) >> 8, q = v * (int32_t)(128 + (r >> 7 & 127)) >> 8;
  z.a[0] += l; z.b[0] += l;
  z.a[1] += q; z.b[1] += q;
}

// out に n フレーム足す。rate = 今の回る速さ(cas::ONE = 1.0)
inline void add(Noise& z, int level, uint32_t rate, int16_t* out, int n) {
  if (level == 0) { z.dropN = UINT32_MAX; return; }
  const int32_t  surf = (int32_t)((uint64_t)SURF[level] * 64 * rate >> 24), amp = (int32_t)((uint64_t)POP[level] * rate >> 24);
  const uint32_t prob = (uint32_t)((uint64_t)PROB[level] * rate >> 24), step = (uint32_t)((uint64_t)REV * rate >> 24);
  for (; n > 0; n--, out += 2) {
    uint32_t w0 = rnd(z.s), r = rnd(z.t);
    if (r < prob) pop(z, amp, rnd(z.t));
    for (int k = 0; k < 2; k++) {
      if (z.scr[k] - z.ph >= step) continue;
      pop(z, amp / 2, rnd(z.t) | 0x00800000);
      if ((z.t >> 28) < 2) z.scr[k] = rnd(z.t);           // ときどき別の傷に
    }
    z.ph += step;
    int32_t th = 0;
    if (z.dropN != UINT32_MAX) {
      if (z.dropN == 0 || z.dropN == 1100 || z.dropN == 2700) pop(z, POP[level] * 3 / 2, rnd(z.t) | 0x00C00000);
      z.dropN++;
      z.dropPh += 5356535;                                // 55Hz
      th = (int32_t)(((int64_t)cas::SINE[z.dropPh >> 24] * THUMP[level] >> 15) * (int32_t)(z.dropEnv >> 9) >> 15);
      z.dropEnv -= z.dropEnv >> 11;
      if (z.dropEnv < 16384) z.dropN = UINT32_MAX;
    }
    const int32_t w[2] = { (int16_t)(w0 & 0xFFFF), (int16_t)(w0 >> 16) };
    for (int c = 0; c < 2; c++) {
      z.lp[c] += (w[c] - z.lp[c]) >> 3;
      z.a[c] -= z.a[c] / 4;
      z.b[c] -= z.b[c] / 16;
      int32_t y = out[c] + (((w[c] - (z.lp[c] >> 1)) * surf + (1 << 20)) >> 21) + (z.b[c] - z.a[c]) / 16 + th;
      out[c] = (int16_t)(y > 32767 ? 32767 : y < -32768 ? -32768 : y);
    }
  }
}

}  // namespace rec