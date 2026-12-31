// step95: 曲の聞こえる大きさを測る(説明は loudness.h)。step96: Meter にした(計算は同じ)
#include "loudness.h"
#include <math.h>
#include <string.h>

namespace ld {

// 区切りの強さを 0.1 LU ごとの箱に分けて、数と強さの合計を持つ(全部の区切りを覚えなくても、2つの門を計算できる)
const int   BINS = 800;                // -70 〜 +10 LUFS
const float BIN_LO = -70.0f, BIN_STEP = 0.1f;

struct Meter::Work {
  double   energy[BINS];               // 箱ごとの強さの合計
  uint32_t count[BINS];                // 箱ごとの区切りの数
};

size_t Meter::workBytes() { return sizeof(Work); }

void Meter::design(uint32_t rate) {
  const double fs = rate;
  // 1段目: 高い音を持ち上げる(BS.1770 の 48kHz の係数と同じになる式。libebur128 と同じ考え方)
  {
    const double f0 = 1681.974450955533, G = 3.999843853973347, Q = 0.7071752369554196;
    const double K = tan(M_PI * f0 / fs);
    const double Vh = pow(10.0, G / 20.0), Vb = pow(Vh, 0.4996667741545416);
    const double a0 = 1.0 + K / Q + K * K;
    b[0][0] = (Vh + Vb * K / Q + K * K) / a0;
    b[0][1] = 2.0 * (K * K - Vh) / a0;
    b[0][2] = (Vh - Vb * K / Q + K * K) / a0;
    a[0][1] = 2.0 * (K * K - 1.0) / a0;
    a[0][2] = (1.0 - K / Q + K * K) / a0;
  }
  // 2段目: 低い音を切る
  {
    const double f0 = 38.13547087602444, Q = 0.5003270373238773;
    const double K = tan(M_PI * f0 / fs);
    const double a0 = 1.0 + K / Q + K * K;
    b[1][0] = 1.0; b[1][1] = -2.0; b[1][2] = 1.0;
    a[1][1] = 2.0 * (K * K - 1.0) / a0;
    a[1][2] = (1.0 - K / Q + K * K) / a0;
  }
}

void Meter::begin(void* work, uint32_t rate) {
  w = (Work*)work;
  if (w) memset(w, 0, sizeof(Work));
  design(rate);
  memset(z, 0, sizeof(z));
  subLen = rate / 10;
  subPos = 0;
  subSum = 0;
  subCount = 0;
  nFrames = 0;
  peakAbs = 0;
  allSame = true;
}

inline float Meter::stage(int s, int ch, float x) {
  // 直接形 II の転置
  float y = b[s][0] * x + z[s][ch][0];
  z[s][ch][0] = b[s][1] * x - a[s][1] * y + z[s][ch][1];
  z[s][ch][1] = b[s][2] * x - a[s][2] * y;
  return y;
}

void Meter::addBlock(double e) {       // e = 400ms の平均の強さ
  if (e <= 0) return;
  float l = -0.691f + 10.0f * log10f((float)e);
  if (l < BIN_LO) return;              // -70 LUFS の門
  int k = (int)((l - BIN_LO) / BIN_STEP);
  if (k >= BINS) k = BINS - 1;
  w->energy[k] += e;
  w->count[k]++;
}

void Meter::feed(const int16_t* lr, size_t n) {
  if (!w) return;
  for (size_t i = 0; i < n; i++) {
    int16_t L = lr[i * 2], R = lr[i * 2 + 1];
    if (L != R) allSame = false;
    int32_t al = L < 0 ? -(int32_t)L : L, ar = R < 0 ? -(int32_t)R : R;
    if (al > peakAbs) peakAbs = al;
    if (ar > peakAbs) peakAbs = ar;
    float xl = stage(1, 0, stage(0, 0, L * (1.0f / 32768.0f)));
    float xr = stage(1, 1, stage(0, 1, R * (1.0f / 32768.0f)));
    subSum += xl * xl + xr * xr;
    if (++subPos >= subLen) {          // 100ms できた
      sub[subCount & 3] = (double)subSum / subLen;
      subCount++;
      subPos = 0;
      subSum = 0;
      if (subCount >= 4) addBlock((sub[0] + sub[1] + sub[2] + sub[3]) * 0.25);
    }
  }
  nFrames += n;
}

bool Meter::result(float* lufs, float* peak) const {
  if (!w) return false;
  // 1つ目の門(-70)を通った区切りの平均から、2つ目の門(10 LU 下)を決める
  double e = 0;
  uint64_t c = 0;
  for (int k = 0; k < BINS; k++) { e += w->energy[k]; c += w->count[k]; }
  if (c == 0) return false;
  float rel = -0.691f + 10.0f * log10f((float)(e / c)) - 10.0f;
  int k0 = (int)ceilf((rel - BIN_LO) / BIN_STEP);   // 箱の下の端が門より上の箱から(0.1 LU の誤差)
  if (k0 < 0) k0 = 0;
  e = 0;
  c = 0;
  for (int k = k0; k < BINS; k++) { e += w->energy[k]; c += w->count[k]; }
  if (c == 0) return false;
  float l = -0.691f + 10.0f * log10f((float)(e / c));
  if (allSame) l -= 3.0103f;           // モノラルを 2つにしたもの: 1チャンネルとして
  *lufs = l;
  *peak = peakAbs / 32768.0f;
  return true;
}

}  // namespace ld
