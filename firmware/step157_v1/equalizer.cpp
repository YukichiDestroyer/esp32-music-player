// step21: 5バンドのイコライザー
// step22: 係数を作る所と音を通す所を分けた。音を通す所はバンドごとに区切り全体を回す(状態をレジスタに置いたまま)
// 動作確認済み
//
// ・各バンドはピーキング(RBJ の式、Q=0.8)。中心の周波数で ±12dB、離れるほど 0dB に戻る
// ・計算は整数(係数 Q28・信号 Q12、64bit で足す)。切り捨てた端数を次のサンプルに足す(低い音での雑音を抑える)
// ・強くしたとき音がはみ出さないよう、全体の特性の一番大きい所の分だけ、先に全体を小さくする(プリアンプ)
// ・0dB のバンドは計算しない(直前2サンプルだけ覚えておき、あとで強くしたときに続けてつながるようにする)
// ・出てくる音は step21 と同じ(計算の順番を変えただけ)
#pragma GCC optimize("O2")
#include "equalizer.h"
#include <math.h>
#include "esp_attr.h"

namespace eq {

const uint16_t FREQS[BANDS] = { 60, 250, 1000, 4000, 12000 };
static const double QV = 0.8;
static const int    CB = 28;                  // 係数の小数のビット数
static const int    SH = 12;                  // 信号の小数のビット数
static const size_t BLOCK = 256;              // 一度に回すフレーム数

struct State {
  int32_t x1, x2, y1, y2;                     // 直前の入力・出力(Q12)
  int32_t e;                                  // 切り捨てた端数(次に足す)
};

static Coefs   cur = {};                      // 今使っている係数
static State   st[BANDS][2];
static bool    isOn = false;
static int16_t last1[2], last2[2];            // 何もしていない間の、直前2サンプル
static DRAM_ATTR int32_t work[BLOCK];         // 1 チャンネル分の作業用(Q12)

// 係数 c(a0 で割ったもの)の、角周波数 w での大きさ
static float mag(const float* c, float w) {
  float c1 = cosf(w), s1 = sinf(w), c2 = cosf(2 * w), s2 = sinf(2 * w);
  float nr = c[0] + c[1] * c1 + c[2] * c2, ni = c[1] * s1 + c[2] * s2;
  float dr = 1 + c[3] * c1 + c[4] * c2,    di = c[3] * s1 + c[4] * s2;
  return sqrtf((nr * nr + ni * ni) / (dr * dr + di * di));
}

void design(const int8_t* g, Coefs& out, double fs) {
  float cf[BANDS][5];
  out.any = false;
  for (int k = 0; k < BANDS; k++) {
    int db = g[k];
    if (db > GAIN_MAX) db = GAIN_MAX;
    if (db < -GAIN_MAX) db = -GAIN_MAX;
    if (FREQS[k] * 2.2 > fs) db = 0;           // step154: 周波数の低い音では、出せない高さのバンドは使わない
    out.on[k] = db != 0;
    if (!out.on[k]) { for (int i = 0; i < 5; i++) out.c[k][i] = 0; continue; }
    out.any = true;
    double A  = pow(10.0, db / 40.0);
    double w  = 2 * M_PI * FREQS[k] / fs;
    double al = sin(w) / (2 * QV);
    double c  = cos(w);
    double a0 = 1 + al / A;
    double v[5] = { (1 + al * A) / a0, -2 * c / a0, (1 - al * A) / a0, -2 * c / a0, (1 - al / A) / a0 };
    for (int i = 0; i < 5; i++) {
      cf[k][i] = (float)v[i];
      out.c[k][i] = (int32_t)lround(v[i] * (1 << CB));
    }
  }
  // プリアンプ: 20Hz〜20kHz の 96 か所で全体の大きさを見て、一番大きい所が 1 倍になるようにする
  float mx = 1.0f;
  if (out.any) {
    for (int i = 0; i < 96; i++) {
      float f = 20.0f * powf(1000.0f, i / 95.0f);
      float w = 2.0f * (float)M_PI * f / (float)fs;
      float m = 1.0f;
      for (int k = 0; k < BANDS; k++) if (out.on[k]) m *= mag(cf[k], w);
      if (m > mx) mx = m;
    }
  }
  int32_t np = (int32_t)(65536.0f / mx);
  out.pre = np > 65536 ? 65536 : np;
  out.preDb10 = (int)lroundf(-200.0f * log10f(mx));
}

void use(const Coefs& c) {
  bool was = isOn;
  // 今まで計算していなかったバンドは、過去の値を「素通しだった」ことにしてつなぐ
  for (int k = 0; k < BANDS; k++) {
    bool fresh = !was || !cur.on[k];
    if (!c.any || !fresh) continue;
    for (int ch = 0; ch < 2; ch++) {
      State& s = st[k][ch];
      int32_t h1, h2;
      if (was) { h1 = s.x1; h2 = s.x2; }                    // 0dB の間も入力は覚えている
      else {                                               // 何もしていなかった: 直前のサンプルにプリアンプを掛ける
        h1 = (int32_t)(((int64_t)last1[ch] * c.pre) >> (16 - SH));
        h2 = (int32_t)(((int64_t)last2[ch] * c.pre) >> (16 - SH));
      }
      s.x1 = s.y1 = h1;
      s.x2 = s.y2 = h2;
      s.e = 0;
    }
  }
  cur = c;
  isOn = c.any;
}

bool active() { return isOn; }

void reset() {
  for (int k = 0; k < BANDS; k++)
    for (int ch = 0; ch < 2; ch++) st[k][ch] = State{ 0, 0, 0, 0, 0 };
  last1[0] = last1[1] = last2[0] = last2[1] = 0;
}

// 1 バンドを n サンプル通す(w はその場で書き換える)
static void runBand(const int32_t* c, State& s, int32_t* w, size_t n) {
  const int32_t b0 = c[0], b1 = c[1], b2 = c[2], a1 = c[3], a2 = c[4];
  int32_t x1 = s.x1, x2 = s.x2, y1 = s.y1, y2 = s.y2;
  uint32_t e = (uint32_t)s.e;
  for (size_t i = 0; i < n; i++) {
    int32_t x = w[i];
    int64_t acc = (int64_t)b0 * x + (int64_t)b1 * x1 + (int64_t)b2 * x2
                - (int64_t)a1 * y1 - (int64_t)a2 * y2 + e;
    e = (uint32_t)acc & ((1u << CB) - 1);
    int64_t yq = acc >> CB;
    int32_t y = yq > (1 << 30) - 1 ? (1 << 30) - 1 : yq < -(1 << 30) ? -(1 << 30) : (int32_t)yq;
    x2 = x1; x1 = x;
    y2 = y1; y1 = y;
    w[i] = y;
  }
  s.x1 = x1; s.x2 = x2; s.y1 = y1; s.y2 = y2; s.e = (int32_t)e;
}

void process(int16_t* lr, size_t frames) {
  if (!isOn) {
    // 何もしない。あとで始めたときにつながるよう、直前2サンプルだけ覚えておく
    for (int ch = 0; ch < 2; ch++) {
      if (frames >= 2) {
        last2[ch] = lr[(frames - 2) * 2 + ch];
        last1[ch] = lr[(frames - 1) * 2 + ch];
      } else if (frames == 1) {
        last2[ch] = last1[ch];
        last1[ch] = lr[ch];
      }
    }
    return;
  }
  const int32_t pre = cur.pre;
  while (frames > 0) {
    size_t n = frames < BLOCK ? frames : BLOCK;
    for (int ch = 0; ch < 2; ch++) {
      int16_t* p = lr + ch;
      for (size_t i = 0; i < n; i++) work[i] = (int32_t)(((int64_t)p[i * 2] * pre) >> (16 - SH));
      for (int k = 0; k < BANDS; k++) {
        State& s = st[k][ch];
        if (cur.on[k]) {
          runBand(cur.c[k], s, work, n);
        } else {                              // 0dB: 素通し。入力の直前2サンプルだけ覚えておく
          s.x2 = n >= 2 ? work[n - 2] : s.x1;
          s.x1 = work[n - 1];
        }
      }
      for (size_t i = 0; i < n; i++) {
        int32_t o = (work[i] + (1 << (SH - 1))) >> SH;
        p[i * 2] = (int16_t)(o > 32767 ? 32767 : o < -32768 ? -32768 : o);
      }
    }
    lr += n * 2;
    frames -= n;
  }
}

}  // namespace eq
