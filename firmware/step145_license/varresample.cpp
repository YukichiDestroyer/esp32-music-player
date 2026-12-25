// step19_pitch の一部: 好きな割合で音を読み出す(帯域制限つきの補間)
//
// 出力 1 個ごとに、入力の「今の位置」(整数 idx + 端数 frac)のまわり 32 個に係数をかけて足す。
//   出力 = Σ(k=0..31) 係数(端数, k) × 入力[idx - k]
// 係数: sinc に Kaiser 窓(β=7)をかけたもの。端数を 64 に分けた 65 組の表を作り、間は直線で補間する。
//   ・step <= 1(音を低くする・48kHz を少し速く読む程度): 入力の 0.45(44.1kHz なら 19.8kHz)で切る
//   ・step > 1(音を高くする): 0.45 / step で切る(切らないと、22.05kHz より上に行った音が折り返して雑音になる)
// 係数は Q14(16384 = 1 倍)の int16。各組の合計を 16384 に合わせる(音量が位置で変わらないように)。
//   Q14 にしたのは、低い所で切ると係数の絶対値の合計が大きくなり、Q15 だと int32 の積和があふれうるため
// 出る音は、入力の 15.5 フレームぶん遅れる(どの割合でも同じ)
// step87: 起動のときの表(切る所 0.45)は計算せず、PC で同じ計算をして作った表(filter_tables.h)を写す(前は 約0.2秒)
#pragma GCC optimize ("O2")
#include "varresample.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"   // step102: esp_ptr_internal
#include "filter_tables.h"   // step87

extern bool dspForcePsram;
extern uint32_t dspKeepInternal;   // step105: .ino   // step102: .ino(シリアル dspps)

namespace vr {

static const int T = 32;                // 1組の係数の数
static const int P = 64;                // 端数を何個に分けるか
static const double BETA = 7.0;
static const double D = (T - 1) / 2.0;  // 遅れ(15.5 フレーム)

static int16_t* coef = nullptr;   // [P+1][T]
static int16_t* diff = nullptr;   // [P][T] 隣の組との差(補間用)
static int16_t* work = nullptr;   // 前の入力の残り (T-1) フレーム + 今回の入力 MAX_IN フレーム
static double   curFc = -1;       // 今の表を作ったときの切る所
static uint32_t stepInt = 1, stepFrac = 0;   // step の整数部と端数(2^32 分の)
static int32_t  idx = 0;          // 今回の入力の何番目か
static uint32_t frac = 0;         // 位置の端数(2^32 分の)

static void* allocInternalFirst(size_t bytes) {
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

// 切る所 fc(入力の速さに対する割合、0.5 が入力のナイキスト)で表を作る
// step87: 0.45(高さ 0 と、低くするとき)は前もって作った表(filter_tables.h)を写す。高くするときだけ計算する
static void computeCoef(double fc, int16_t* coef);
static void build(double fc) {
  if (fabs(fc - 0.45) < 1e-9) memcpy(coef, VR_COEF_045, sizeof(int16_t) * (P + 1) * T);
  else computeCoef(fc, coef);
  for (int q = 0; q < P; q++)
    for (int k = 0; k < T; k++) diff[q * T + k] = coef[(q + 1) * T + k] - coef[q * T + k];
  curFc = fc;
}

static void computeCoef(double fc, int16_t* coef) {
  const double i0b = besselI0(BETA);
  double h[T];
  for (int q = 0; q <= P; q++) {
    double phi = (double)q / P;
    double sum = 0;
    for (int k = 0; k < T; k++) {
      double u = k + phi - D;                // 出力の位置と、入力[idx-k] の距離
      double x = 2 * fc * u;
      double s = (fabs(x) < 1e-9) ? 2 * fc : sin(M_PI * x) / (M_PI * u);
      double r = u / (T / 2.0);
      double w = (fabs(r) >= 1) ? 0 : besselI0(BETA * sqrt(1 - r * r)) / i0b;
      h[k] = s * w;
      sum += h[k];
    }
    int16_t* c = coef + q * T;
    int total = 0, kmax = 0;
    for (int k = 0; k < T; k++) {
      int v = (int)lround(h[k] / sum * 16384.0);
      c[k] = (int16_t)v;
      total += v;
      if (abs(v) > abs(c[kmax])) kmax = k;
    }
    c[kmax] += (int16_t)(16384 - total);
  }
}

int check() {
  int16_t* t = (int16_t*)malloc(sizeof(int16_t) * (P + 1) * T);
  if (!t) return -1;
  computeCoef(0.45, t);
  int bad = 0;
  for (int i = 0; i < (P + 1) * T; i++) if (t[i] != VR_COEF_045[i]) bad++;
  free(t);
  return bad;
}

bool init() {
  if (coef && diff && work) return true;
  if (!coef) coef = (int16_t*)allocInternalFirst(sizeof(int16_t) * (P + 1) * T);
  if (!diff) diff = (int16_t*)allocInternalFirst(sizeof(int16_t) * P * T);
  if (!work) work = (int16_t*)allocInternalFirst(sizeof(int16_t) * 2 * (T - 1 + MAX_IN));
  if (!coef || !diff || !work) return false;
  build(0.45);
  reset();
  return true;
}

// step102: 高さを変えない間は表と作業用(内蔵 RAM に 約12KB)を返す
bool ready() { return coef && diff && work; }
void release() {
  heap_caps_free(coef); coef = nullptr;
  heap_caps_free(diff); diff = nullptr;
  heap_caps_free(work); work = nullptr;
  curFc = -1;
  idx = 0;
  frac = 0;
}
bool internalNow() { return coef && esp_ptr_internal(coef) && esp_ptr_internal(work); }

void reset() {
  if (work) memset(work, 0, sizeof(int16_t) * 2 * (T - 1));
  idx = 0;
  frac = 0;
}

static double curStep = 1.0;              // step115: maxIn 用

// step115: 1回の process に渡してよい入力の数(出力が MAX_OUT に入りきる数)。step が 1 より小さい(8k〜32kHz の曲)と少なくなる
size_t maxIn() {
  double m = (double)(MAX_OUT - 2) * curStep;
  if (m >= (double)MAX_IN) return MAX_IN;
  return m < 1 ? 1 : (size_t)m;
}

void setStep(double step) {
  if (step < 0.12) step = 0.12;            // step115: 0.7 → 0.12(8kHz の曲を高さ −6 で)。入りきらない分は maxIn で分けて渡す
  if (step > 1.7) step = 1.7;
  curStep = step;
  double fc = step > 1.0 ? 0.45 / step : 0.45;
  if (coef && fabs(fc - curFc) > 1e-6) build(fc);
  stepInt = (uint32_t)step;
  stepFrac = (uint32_t)((step - stepInt) * 4294967296.0);
}

static inline int16_t clip16(int32_t v) {
  return v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
}

size_t process(const int16_t* in, size_t n, int16_t* out) {
  if (!coef || !work || n == 0) return 0;
  if (n > MAX_IN) n = MAX_IN;
  memcpy(work + 2 * (T - 1), in, n * 4);
  size_t o = 0;
  while (idx < (int32_t)n && o < MAX_OUT) {
    uint32_t q = frac >> 26;                    // 64 組のどれか
    int32_t  f = (int32_t)((frac >> 11) & 0x7FFF);   // 組と組の間の位置(0〜32767)
    const int16_t* a = coef + q * T;
    const int16_t* d = diff + q * T;
    // step105: 左右 1組を 32bit で 1回に読み(work は 4 バイト境界)、8つずつ回す。計算の中身・順番は step104 と同じ(結果も同じ)
    const uint32_t* xw = (const uint32_t*)(work + 2 * (idx + T - 1));   // 入力[idx]。k が増えるほど前の入力
    int32_t l = 8192, r = 8192;                     // 8192 は四捨五入の分
    for (int k = 0; k < T; k += 8) {
#define VR_TAP(j) { int32_t c = a[k + j] + ((d[k + j] * f) >> 15); uint32_t s = xw[-(k + j)]; \
                    l += c * (int16_t)(s & 0xFFFF); r += c * (int16_t)(s >> 16); }
      VR_TAP(0) VR_TAP(1) VR_TAP(2) VR_TAP(3) VR_TAP(4) VR_TAP(5) VR_TAP(6) VR_TAP(7)
#undef VR_TAP
    }
    out[2 * o]     = clip16(l >> 14);
    out[2 * o + 1] = clip16(r >> 14);
    o++;
    uint32_t nf = frac + stepFrac;
    idx += stepInt + (nf < frac ? 1 : 0);
    frac = nf;
  }
  idx -= n;
  memmove(work, work + 2 * n, sizeof(int16_t) * 2 * (T - 1));   // 次の分のために、最後の T-1 フレームを残す
  return o;
}

}
