// step16_48khz の一部: 48000Hz → 44100Hz の変換(ポリフェーズ FIR)
//
// 44100 / 48000 = 147 / 160。考え方: 音を 147 倍に細かくし(間は 0)、ローパスフィルターをかけ、160 個ごとに 1 個取り出す。
// 実際には 0 の所の掛け算を省き、出力 1 個ごとに「147 通りのうちの 1 組(32 個)」の係数だけを使う。
//   出力 n 番目の位置 = 入力の n × 160/147 番目 = 入力 i 番目 + 端数 p/147
//   出力 = Σ(k=0..31) 係数[p][k] × 入力[i - k]
// フィルター: 21kHz で切る sinc に Kaiser 窓(β=7)。147×32 = 4704 個。
//   PC で同じ計算をして確かめた: 1k〜18kHz は 0dB(誤差 約80dB 下)、20kHz は -2dB。
//   22.05kHz より上の音(44.1kHz では出せない)は、23kHz で -26dB、24kHz で -48dB に下がる。
//   残った分は 20kHz より上に折り返すので、耳には聞こえない
// 係数は Q15(32768 = 1 倍)の int16。各組の合計がちょうど 32768 になるように直す(どの位置でも音量が同じになる)
//
// step18: 計算は step16 と同じまま、速くした:
//   ・最適化を -O2 にする(Arduino は -Os = 大きさ優先)
//   ・係数(約9.4KB)と作業用(約4.7KB)を、速い内蔵 RAM に置く(足りなければ PSRAM)。
//     代わりに、音のバッファ(16KB)を内蔵 RAM から PSRAM へ移した(step18_speed_fix.ino)
// step87: 係数を起動のたびに計算する(約0.5秒)のをやめ、PC で同じ計算をして作った表(filter_tables.h)を写す。
//   計算する所は check()(シリアルの tabcheck)で表と同じか確かめるためだけに残した
#pragma GCC optimize ("O2")
#include "resample48.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"   // step102: esp_ptr_internal
#include "filter_tables.h"   // step87

extern bool dspForcePsram;
extern uint32_t dspKeepInternal;   // step105: .ino   // step102: .ino(シリアル dspps)

namespace rs48 {

static const int L = 147;      // 細かくする倍率
static const int M = 160;      // 間引く間隔
static const int T = 32;       // 1組の係数の数(= 前の入力を何個使うか)
static const double FC = 21000.0;
static const double BETA = 7.0;

static int16_t* coef = nullptr;   // [L][T]
static int16_t* work = nullptr;   // 前の入力の残り (T-1) フレーム + 今回の入力 MAX_IN フレーム(左右交互)
static uint32_t phase = 0;        // p(0〜146)
static uint32_t idx = 0;          // i(今回の入力の何番目か)

static void* allocBest(size_t bytes) {   // step18: 内蔵 RAM を先に
  // step105: 内蔵 RAM は、取ったあとも dspKeepInternal バイト残るときだけ(MP3 の作業用・BT の分を残す)
  bool roomy = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= bytes + dspKeepInternal && heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) >= bytes;
  void* p = (dspForcePsram || !roomy) ? nullptr : heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);   // step102: dspps 1 なら PSRAM だけ
  if (!p) p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p;
}

static double besselI0(double x) {
  double s = 1.0, t = 1.0;
  for (int k = 1; k < 100; k++) {
    double h = x / (2.0 * k);
    t *= h * h;
    s += t;
    if (t < 1e-12 * s) break;
  }
  return s;
}

// 係数を計算して dst([L][T])に書く(step87: 起動では使わない。表と同じか確かめる check() だけが使う)
static void compute(int16_t* dst) {
  int16_t* coef = dst;
  const int N = L * T;
  const double c = (N - 1) / 2.0;
  const double fcn = FC / (48000.0 * L);   // 細かくした後の速さに対する割合
  const double i0b = besselI0(BETA);
  double ph[T];
  for (int p = 0; p < L; p++) {
    double sum = 0;
    for (int k = 0; k < T; k++) {
      int j = p + k * L;
      double x = j - c;
      double s = (x == 0) ? 2 * fcn : sin(2 * M_PI * fcn * x) / (M_PI * x);
      double r = 2.0 * j / (N - 1) - 1.0;
      double w = besselI0(BETA * sqrt(fmax(0.0, 1 - r * r))) / i0b;
      ph[k] = s * w;
      sum += ph[k];
    }
    int total = 0, kmax = 0;
    for (int k = 0; k < T; k++) {
      int q = (int)lround(ph[k] / sum * 32768.0);
      coef[p * T + k] = (int16_t)q;
      total += q;
      if (abs(q) > abs(coef[p * T + kmax])) kmax = k;
    }
    coef[p * T + kmax] += (int16_t)(32768 - total);   // 合計をちょうど 32768 にする(誤差は一番大きい係数へ)
  }
}

bool init() {
  if (coef && work) return true;
  coef = (int16_t*)allocBest(sizeof(int16_t) * L * T);
  work = (int16_t*)allocBest(sizeof(int16_t) * 2 * (T - 1 + MAX_IN));
  if (!coef || !work) return false;
  memcpy(coef, RS48_COEF, sizeof(int16_t) * L * T);   // step87: 前もって作った表を写すだけ(前は計算して 約0.5秒)
  reset();
  return true;
}

// step102
bool ready() { return coef && work; }
void release() {
  heap_caps_free(coef); coef = nullptr;
  heap_caps_free(work); work = nullptr;
  phase = 0;
  idx = 0;
}
bool internalNow() { return coef && esp_ptr_internal(coef) && esp_ptr_internal(work); }

int check() {
  int16_t* t = (int16_t*)malloc(sizeof(int16_t) * L * T);
  if (!t) return -1;
  compute(t);
  int bad = 0;
  for (int i = 0; i < L * T; i++) if (t[i] != RS48_COEF[i]) bad++;
  free(t);
  return bad;
}

void reset() {
  if (work) memset(work, 0, sizeof(int16_t) * 2 * (T - 1));
  phase = 0;
  idx = 0;
}

static inline int16_t clip16(int32_t v) {
  return v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
}

size_t process(const int16_t* in, size_t n, int16_t* out) {
  if (!coef || !work || n == 0) return 0;
  if (n > MAX_IN) n = MAX_IN;
  memcpy(work + 2 * (T - 1), in, n * 4);
  size_t o = 0;
  while (idx < n) {
    const int16_t* cp = coef + phase * T;
    const int16_t* xp = work + 2 * (idx + T - 1);   // 入力[i]。k が増えるほど前の入力
    // 係数の絶対値の合計は 1組 約64000(< 65536)なので、int32 であふれない
    int32_t l = 16384, r = 16384;                    // 16384 は四捨五入の分
    for (int k = 0; k < T; k++) {
      int32_t cv = cp[k];
      l += cv * xp[-2 * k];
      r += cv * xp[-2 * k + 1];
    }
    out[2 * o]     = clip16(l >> 15);
    out[2 * o + 1] = clip16(r >> 15);
    o++;
    phase += M;
    while (phase >= (uint32_t)L) { phase -= L; idx++; }
  }
  idx -= n;
  memmove(work, work + 2 * n, sizeof(int16_t) * 2 * (T - 1));   // 次の分のために、最後の T-1 フレームを残す
  return o;
}

}
