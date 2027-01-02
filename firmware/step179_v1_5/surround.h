// step177: サラウンド(ヘッドホン・イヤホンの左右 2つの音で、まわりのスピーカーから聞こえる感じを作る。Arduino に依存しない)
//   ・出す直前(Core): 左右 = ななめ前のスピーカー。反対の耳へは 少し遅れて(itd)、高い音を弱くして(頭の陰)届く。部屋の壁からの短い響きも 少し足す
//   ・5.1ch などの後ろ(Rear): 読み込みの所で、前・真ん中に混ぜる前に、高い音を弱く(耳たぶの陰)・遅れた響きを反対側に足して、前とちがう音にする
//     (全部を読み込みの所で計算すると、FLAC・48kHz の WAV が途切れた。2027-01-02 実機)
//   ・計算は全部 整数。tools/surround_check.py が同じ計算をする(直すときは両方)
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
#pragma GCC push_options
#pragma GCC optimize("O2")

namespace sv {

const int RING = 512;                  // 響きの遅れの輪(半分の周波数のフレーム。48kHz で 21.3ms。2KB なので内蔵 RAM に置ける)
const int NEAR = 32;                   // 反対の耳への遅れの輪(フレーム)
const int TAPS = 4, RRING = 1024;      // RRING: 後ろの遅れの輪(96kHz で 10.6ms)
const int WET = 4096;                  // 効きの全部。1サンプルに 4 ずつ動かす(約23ms)

struct Par {                           // 割合は 8192 = 1、フィルターの a は 1024 = 1、遅れはフレーム
  int mid, side;                       // 前の左右の、同じ成分・ちがう成分
  int itd, aF, gFL, gFH;               // 前 → 反対の耳(低い音・高い音の割合)
  int d[TAPS], g[TAPS];                // 響き(半分の周波数。0・2 番目は反対側の音、1・3 番目は同じ側の音)
  int aL, aH;                          // 響きの 上・下 を切る
};

inline int lpA(float fc, float fs) { return (int)lroundf((1.0f - expf(-6.2831853f * fc / fs)) * 32768.0f); }
inline int lpB(float fc, float fs) { return (int)lroundf((1.0f - expf(-6.2831853f * fc / fs)) * 1024.0f); }
inline int fr(float ms, float fs) { return (int)lroundf(ms * fs / 1000.0f); }

// mode 1 = 弱い、2 = 強い
inline void setup(Par& p, int mode, float fs) {
  const bool s = mode >= 2;
  p.mid  = s ? 5900 : 6060;             // 0.72 / 0.74
  p.side = s ? 7780 : 6060;             // ちがう成分は 強い で 1.3倍
  p.itd = fr(s ? 0.40f : 0.26f, fs);
  p.aF = lpB(s ? 600.0f : 700.0f, fs);
  p.gFL = s ? 3280 : 3690;  p.gFH = s ? 490 : 900;     // 0.40・0.06 / 0.45・0.11
  static const float D[TAPS] = { 7.3f, 11.9f, 16.3f, 20.7f };
  static const int G1[TAPS] = { 980, 740, 570, 410 }, G2[TAPS] = { 1720, 1310, 1060, 820 };
  for (int k = 0; k < TAPS; k++) { p.d[k] = fr(D[k], fs / 2); p.g[k] = s ? G2[k] : G1[k]; }
  p.aL = lpB(5000.0f, fs / 2);
  p.aH = lpB(250.0f, fs / 2);
}

// 大きな所は、なめらかに 16bit の中へ(26000 までは そのまま)
inline int16_t knee(int32_t v) {
  const int32_t T = 26000, M = 32767 - T;
  if (v > T) { int32_t o = v - T; if (o > 200000) o = 200000; return (int16_t)(T + o * M / (o + M)); }
  if (v < -T) { int32_t o = -T - v; if (o > 200000) o = 200000; return (int16_t)(-T - o * M / (o + M)); }
  return (int16_t)v;
}
inline int16_t clip(int32_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v; }
// z は 256倍の値
inline int32_t lp(int32_t& z, int32_t x, int32_t a) { z += (int32_t)(((int64_t)((x << 8) - z) * a) >> 15); return z >> 8; }

// z は 16倍の値。x は 16bit に入ること(32bit だけで計算する)
inline int32_t lq(int32_t& z, int32_t x, int32_t a) { z += (((x << 4) - z) * a) >> 10; return z >> 4; }

struct Core {
  int16_t* f = nullptr;                // 響きの輪(RING × 2)
  int16_t  nr[NEAR * 2];               // 反対の耳への輪
  uint32_t w = 0, h = 0;
  int32_t  zF[2], zL[2], zH[2], hold[2], echo[2];   // hold: 半分にする前の 1つ目、echo: 前の響き
  Par      p;
  int      mode = 0, wet = 0, goal = 0;
  float    fs = 0;

  void reset() {
    if (f) memset(f, 0, RING * 4);
    memset(nr, 0, sizeof(nr));
    memset(zF, 0, sizeof(zF)); memset(zL, 0, sizeof(zL)); memset(zH, 0, sizeof(zH));
    memset(hold, 0, sizeof(hold)); memset(echo, 0, sizeof(echo));
    w = h = 0;
  }
  // かたまりの頭で: 使い方を want・周波数を rate に近づける。計算が要らなければ false
  bool begin(int want, float rate) {
    if (!f || rate > 48000) want = 0;
    if (wet == 0 && (mode != want || (want && fs != rate))) {
      mode = want;
      fs = rate;
      if (mode) { setup(p, mode, fs); reset(); }
    }
    goal = want == mode && mode ? WET : 0;
    return mode != 0;
  }

  // その場で書き換える。begin が true のときだけ
  void stereo(int16_t* lr, size_t n) {
    const int mid = p.mid, side = p.side, itd = p.itd, aF = p.aF, gL = p.gFL, gH = p.gFH;
    int32_t zf0 = zF[0], zf1 = zF[1], e0 = echo[0], e1 = echo[1], ww = wet;
    uint32_t t = w;
    for (size_t i = 0; i < n; i++, lr += 2, t++) {
      const int32_t l = lr[0], r = lr[1];
      const int32_t md = ((l + r) * mid) >> 14, sd = ((l - r) * side) >> 14;
      const int32_t u = md + sd, v = md - sd;
      int16_t* q = nr + (t & (NEAR - 1)) * 2;
      q[0] = (int16_t)u; q[1] = (int16_t)v;
      const int16_t* o = nr + ((t - itd) & (NEAR - 1)) * 2;
      const int32_t a = lq(zf0, o[1], aF), b = lq(zf1, o[0], aF);   // 左の耳へ来る右の音、右の耳へ来る左の音
      int32_t yl = u + ((a * gL + (o[1] - a) * gH) >> 13);
      int32_t yr = v + ((b * gL + (o[0] - b) * gH) >> 13);
      if (t & 1) {                     // 響きは 2フレームに 1回。間はまっすぐつなぐ
        int16_t* c = f + (h & (RING - 1)) * 2;
        c[0] = (int16_t)((hold[0] + u) >> 1); c[1] = (int16_t)((hold[1] + v) >> 1);
        int32_t tl = 0, tr = 0;
        for (int k = 0; k < TAPS; k++) {
          const int16_t* e = f + ((h - p.d[k]) & (RING - 1)) * 2;
          const int x = (k & 1) ^ 1;   // 0・2 番目は反対側
          tl += e[x] * p.g[k];
          tr += e[x ^ 1] * p.g[k];
        }
        h++;
        const int32_t c0 = lq(zL[0], tl >> 13, p.aL), c1 = lq(zL[1], tr >> 13, p.aL);
        const int32_t n0 = c0 - lq(zH[0], c0, p.aH), n1 = c1 - lq(zH[1], c1, p.aH);
        yl += (e0 + n0) >> 1; yr += (e1 + n1) >> 1;
        e0 = n0; e1 = n1;
      } else {
        hold[0] = u; hold[1] = v;
        yl += e0; yr += e1;
      }
      yl = knee(yl); yr = knee(yr);
      lr[0] = clip(l + (((yl - l) * ww) >> 12));
      lr[1] = clip(r + (((yr - r) * ww) >> 12));
      if (ww < goal) ww += 4; else if (ww > goal) ww -= 4;
    }
    zF[0] = zf0; zF[1] = zf1; echo[0] = e0; echo[1] = e1; wet = ww; w = t;
  }
};

// 5.1ch などの後ろの左右(読み込みの所。軽く)
struct Rear {
  int16_t* s = nullptr;                // RRING × 2
  uint32_t w = 0, mask = RRING - 1;
  int32_t  z[2];
  int      mode = 0, wet = 0, goal = 0, aN = 0, gL = 0, gH = 0, d = 0, g = 0;
  float    fs = 0;
  void reset() { if (s) memset(s, 0, RRING * 4); z[0] = z[1] = 0; w = 0; }
  bool begin(int want, float rate) {
    if (!s) want = 0;
    if (wet == 0 && (mode != want || (want && fs != rate))) {
      mode = want;
      fs = rate;
      if (mode) {
        aN = lpA(3000.0f, fs);
        gL = mode >= 2 ? 9011 : 8192;  gH = mode >= 2 ? 3280 : 4506;   // 1.1・0.40 / 1.0・0.55
        d = fr(9.1f, fs);
        g = mode >= 2 ? 2870 : 1640;                                   // 0.35 / 0.20
        mask = rate <= 48000 ? RRING / 2 - 1 : RRING - 1;
        reset();
      }
    }
    goal = want == mode && mode ? WET : 0;
    return mode != 0;
  }
  // 前の左右(真ん中も入れたもの)+ 後ろの左右 → 左右。fl〜rr は 16bit × 割合(32768 = 1)
  void mix(const int32_t* fl, const int32_t* fr, const int32_t* rl, const int32_t* rr, int16_t* out, size_t n) {
    int32_t z0 = z[0], z1 = z[1], ww = wet;
    uint32_t p = w;
    for (size_t i = 0; i < n; i++, out += 2, p++) {
      const int32_t l = (rl[i] + 16384) >> 15, r = (rr[i] + 16384) >> 15;
      int16_t* q = s + (p & mask) * 2;
      q[0] = (int16_t)l; q[1] = (int16_t)r;
      const int16_t* o = s + ((p - d) & mask) * 2;
      const int32_t a = lp(z0, l, aN), b = lp(z1, r, aN);
      const int32_t yl = (a * gL + (l - a) * gH + o[1] * g) >> 13, yr = (b * gL + (r - b) * gH + o[0] * g) >> 13;
      out[0] = clip(((fl[i] + 16384) >> 15) + l + (((yl - l) * ww) >> 12));
      out[1] = clip(((fr[i] + 16384) >> 15) + r + (((yr - r) * ww) >> 12));
      if (ww < goal) ww += 4; else if (ww > goal) ww -= 4;
    }
    z[0] = z0; z[1] = z1; wet = ww; w = p;
  }
};

}  // namespace sv
#pragma GCC pop_options
