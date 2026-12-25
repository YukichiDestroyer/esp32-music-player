// step33: スペクトラム。説明は viz.h
// step35: 軽くした。結果は step34 とほぼ同じ(窓の形がほんの少し違うだけ。tools/viz_check.py で確かめる)
//   ・音は実数なので、偶数番目を実部・奇数番目を虚部にして N/2 点の複素 FFT を1回だけ回し、最後に分け直す(計算が約半分)
//   ・cos/sin は 1/4 周期の表(257 個)から引く(毎回 cosf を 1024 回呼んでいたのをやめた)
//   ・ハン窓は周期型 0.5-0.5cos(2πi/N)(表がそのまま使える。山の高さは ref のとおり N/4 になる)
//   ・棒の境目と、棒ごとに足す dB(ref と傾き)は、nb と fs が変わったときだけ計算する
//   ・作業用は static(内蔵RAM 約5KB)。PSRAM より速い
// step40: 作業用(buf と cos の表)は呼ぶ側が attach したメモリを使う(視覚化を開いている間だけ。内蔵RAM か PSRAM)
#pragma GCC optimize("O2")
#include "viz.h"
#include <math.h>

namespace viz {

static const float PI_F = 3.14159265358979f;
static const int M = N / 2;                  // 複素 FFT の点の数

static float* cosQ = nullptr;                // cos(2πk/N)、k = 0〜N/4(attach したメモリの後ろの方)
static float* buf  = nullptr;                // 複素 FFT の作業用(re, im を交互に。2M 個)
static bool   tableReady = false;

size_t workBytes() { return sizeof(float) * (2 * M + N / 4 + 1); }

void attach(void* mem) {
  buf = (float*)mem;
  cosQ = mem ? buf + 2 * M : nullptr;
  tableReady = false;                        // 表は新しいメモリに作り直す
}

bool attached() { return buf != nullptr; }

// 棒の境目(FFT の何点目から何点目の手前まで)と、棒ごとに足す dB
static int     cacheNb = -1;
static float   cacheFs = 0.0f;
static int16_t edgeLo[MAX_BARS], edgeHi[MAX_BARS];
static float   offsetDb[MAX_BARS];

// cos(2πk/N)・sin(2πk/N)(k は 0〜N/2)
static inline float cosN(int k) { return k <= N / 4 ? cosQ[k] : -cosQ[N / 2 - k]; }
static inline float sinN(int k) { return k <= N / 4 ? cosQ[N / 4 - k] : cosQ[k - N / 4]; }

static void makeTable() {
  for (int k = 0; k <= N / 4; k++) cosQ[k] = cosf(2.0f * PI_F * k / N);
  cosQ[N / 4] = 0.0f;
  tableReady = true;
}

static void makeBands(int nb, float fs) {
  const float df = fs / N;
  const float ref = 20.0f * log10f(32767.0f * N / 4.0f);   // フルスケールのサイン波にハン窓をかけたときの山の高さ
  const float ratio = powf(F_HI / F_LO, 1.0f / nb);
  // 低い音は 1点より狭くなるので、どの棒も少なくとも 1点ずつ持つようにずらす(step33 と同じ決め方)
  int k0 = (int)(F_LO / df + 0.5f);
  if (k0 < 1) k0 = 1;
  float f = F_LO;
  for (int b = 0; b < nb; b++) {
    f *= ratio;
    int k1 = (int)(f / df + 0.5f);
    if (k1 <= k0) k1 = k0 + 1;
    if (k1 > N / 2) k1 = N / 2;
    float fc = sqrtf((float)k0 * (float)(k1 > k0 + 1 ? k1 : k0 + 1)) * df;   // 棒の真ん中の周波数(目安)
    edgeLo[b] = (int16_t)k0;
    edgeHi[b] = (int16_t)k1;
    offsetDb[b] = -ref + 3.0f * log2f(fc / 1000.0f);
    k0 = k1 < N / 2 ? k1 : N / 2 - 1;
  }
  cacheNb = nb;
  cacheFs = fs;
}

// その場で複素 FFT(buf の M 点)。基数 2・時間間引き。回転は表から
static void fftM() {
  float* z = buf;
  for (int i = 1, j = 0; i < M; i++) {         // ビット反転の並べ替え
    int bit = M >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = z[2 * i]; z[2 * i] = z[2 * j]; z[2 * j] = t;
      t = z[2 * i + 1]; z[2 * i + 1] = z[2 * j + 1]; z[2 * j + 1] = t;
    }
  }
  for (int len = 2; len <= M; len <<= 1) {
    int half = len >> 1;
    int step = N / len;                         // 回転 e^(-2πik/len) は、N 点の角度の表の k*step 番目
    for (int i = 0; i < M; i += len) {
      float* a = z + 2 * i;
      float* b = a + 2 * half;
      for (int k = 0; k < half; k++) {
        float cr = cosN(k * step), ci = -sinN(k * step);
        float br = b[2 * k], bi = b[2 * k + 1];
        float vr = br * cr - bi * ci;
        float vi = br * ci + bi * cr;
        float ar = a[2 * k], ai = a[2 * k + 1];
        b[2 * k] = ar - vr; b[2 * k + 1] = ai - vi;
        a[2 * k] = ar + vr; a[2 * k + 1] = ai + vi;
      }
    }
  }
}

// N 点の実数 FFT の k 番目(1〜N/2)の強さ |X[k]|^2。buf に M 点の複素 FFT が入っている前提
static inline float power(int k) {
  int ka = k < M ? k : 0;                       // Z[M] = Z[0]
  int kb = M - k;                               // Z[M-k](k = M なら Z[0])
  float zr = buf[2 * ka], zi = buf[2 * ka + 1];
  float cr = buf[2 * kb], ci = buf[2 * kb + 1];
  float er = 0.5f * (zr + cr), ei = 0.5f * (zi - ci);    // 偶数番目の音の FFT
  float orr = 0.5f * (zi + ci), oi = -0.5f * (zr - cr);  // 奇数番目の音の FFT
  float wr = cosN(k), wi = -sinN(k);            // e^(-2πik/N)
  float xr = er + wr * orr - wi * oi;
  float xi = ei + wr * oi + wi * orr;
  return xr * xr + xi * xi;
}

void spectrum(const int16_t* x, int nb, float* out, float fs) {
  if (nb > MAX_BARS) nb = MAX_BARS;
  if (!buf) {                                // step40: 作業用のメモリが無い
    for (int b = 0; b < nb; b++) out[b] = -120.0f;
    return;
  }
  if (!tableReady) makeTable();
  if (nb != cacheNb || fs != cacheFs) makeBands(nb, fs);
  // ハン窓をかけて、偶数番目を実部・奇数番目を虚部に入れる
  for (int n = 0; n < M; n++) {
    int i0 = 2 * n, i1 = 2 * n + 1;
    float w0 = 0.5f - 0.5f * cosN(i0 <= N / 2 ? i0 : N - i0);
    float w1 = 0.5f - 0.5f * cosN(i1 <= N / 2 ? i1 : N - i1);
    buf[2 * n] = x[i0] * w0;
    buf[2 * n + 1] = x[i1] * w1;
  }
  fftM();
  for (int b = 0; b < nb; b++) {
    float p = 0.0f;
    for (int k = edgeLo[b]; k < edgeHi[b]; k++) p += power(k);
    out[b] = 10.0f * log10f(p + 1e-9f) + offsetDb[b];
  }
}

}  // namespace viz
