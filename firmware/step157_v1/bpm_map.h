// step82: 曲の途中で BPM・拍子が変わる .bpm の区間(BpmMap)
// 動作確認済み(2026-12-04 実機)
// .ino で型を作ると、Arduino が作る関数の宣言より後になってしまうので、ここに置く
#pragma once
#include <math.h>
#include <stdint.h>

const int   BPM_SEG_MAX = 24;          // 区間の数(bpm_editor.html の SEG_MAX と同じ)
const float BPM_MIN = 1.0f, BPM_MAX = 1000.0f;   // BPM の範囲(0 や とても大きい値で計算が止まらないように)
const int   METER_MAX = 12;            // 拍子(1小節の拍の数)は 1〜12。書いていなければ 4

inline bool bpmOk(float b) { return b >= BPM_MIN && b <= BPM_MAX; }

// n = 0 なら BPM なし。区間 i は t[i] から次の区間まで。拍は t[i] + j × 60/b[i]、区間の始まりは小節の頭
struct BpmMap {
  int     n = 0;
  float   t[BPM_SEG_MAX];              // 区間の始まり(秒)。t[0] = 最初の拍
  float   b[BPM_SEG_MAX];              // BPM
  uint8_t m[BPM_SEG_MAX];              // 拍子(1小節の拍の数)
  int32_t k0[BPM_SEG_MAX];             // 区間の始まりの、通しの拍の番号
  int32_t bar0[BPM_SEG_MAX];           // 区間の始まりの、通しの小節の番号
};

// 通しの拍・小節の番号を作る(区間の始まりは小節の頭なので、前の区間の小節の数を切り上げる)
inline void bpmMapFix(BpmMap& m) {
  if (m.n <= 0) return;
  m.k0[0] = 0;
  m.bar0[0] = 0;
  for (int i = 1; i < m.n; i++) {
    double beats = (double)(m.t[i] - m.t[i - 1]) * m.b[i - 1] / 60.0;
    int32_t bars = (int32_t)ceil((beats - 0.5) / m.m[i - 1]);
    if (bars < 0) bars = 0;
    m.bar0[i] = m.bar0[i - 1] + bars;
    m.k0[i] = m.k0[i - 1] + bars * m.m[i - 1];
  }
}

// 時刻 t(秒)の区間
inline int bpmSegAt(const BpmMap& m, float t) {
  int i = 0;
  while (i + 1 < m.n && m.t[i + 1] <= t) i++;
  return i;
}

// 時刻 t は通しで何拍目か(小数。最初の拍 = 0。前は負)
inline float bpmBeatAt(const BpmMap& m, float t) {
  int i = bpmSegAt(m, t);
  return m.k0[i] + (t - m.t[i]) * m.b[i] / 60.0f;
}

// 時刻 t の拍(切り捨て): 通しの拍の番号・通しの小節の番号・小節の中の何拍目か(0 = 小節の頭)
inline void bpmBeatInfo(const BpmMap& m, float t, int32_t& beat, int32_t& bar, int& inBar) {
  int i = bpmSegAt(m, t);
  int32_t j = (int32_t)floorf((t - m.t[i]) * m.b[i] / 60.0f);
  int mm = m.m[i];
  int32_t q = j >= 0 ? j / mm : -((-j + mm - 1) / mm);
  beat = m.k0[i] + j;
  bar = m.bar0[i] + q;
  inBar = (int)(j - q * mm);
}
