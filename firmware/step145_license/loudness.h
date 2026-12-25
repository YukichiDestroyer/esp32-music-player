// step95: 曲の聞こえる大きさ(ラウドネス、ITU-R BS.1770 / EBU R128 の積分ラウドネス)を測る。
//   ReplayGain 2.0 と同じ測り方: K 特性のフィルター → 400ms の区切り(100ms ずつずらす)の平均の強さ →
//   -70 LUFS の門と、平均より 10 LU 下の門で静かな所を除いて平均する。基準は -18 LUFS(ゲイン = -18 - 測った値)。
//   Arduino に依存しない(PC でも同じ計算を確かめやすいように)。作業用のメモリ(約10KB)は呼ぶ側が渡す
// step96: 再生しながら測るのと、充電中にまとめて測るのを同時にできるように、1つずつの「はかり」(Meter)にした
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace ld {

const float REF_LUFS = -18.0f;         // ReplayGain 2.0 の基準

class Meter {
public:
  // 作業用のメモリの大きさ(バイト、8 バイト境界)。呼ぶ側が確保して begin に渡す
  static size_t workBytes();
  // 測り始める(曲の周波数 rate)。前の分は捨てる
  void begin(void* work, uint32_t rate);
  // 16bit ステレオ(左右交互)を n 組わたす
  void feed(const int16_t* lr, size_t n);
  // 今までに渡した組の数
  uint64_t frames() const { return nFrames; }
  // begin で渡した周波数(100ms の組の数 × 10)
  uint32_t rate() const { return subLen * 10; }
  // 結果。測れる所が無ければ false。lufs = 積分ラウドネス、peak = サンプルのピーク(1.0 = フルスケール)
  //   左右がずっと同じ(モノラルを 2つにした)なら、1チャンネルとして数える(-3.01dB)
  bool result(float* lufs, float* peak) const;

private:
  struct Work;
  Work*    w = nullptr;
  float    b[2][3] = {}, a[2][3] = {}; // K 特性のフィルター(2段の biquad)。[0] = 高い音を持ち上げる、[1] = 低い音を切る
  float    z[2][2][2] = {};            // [段][ch][状態]
  uint32_t subLen = 4410;              // 100ms の組の数
  uint32_t subPos = 0;
  float    subSum = 0;                 // 今の 100ms の強さの合計(左右の 2乗の和。ESP32 は double が遅いので float)
  double   sub[4] = {};                // 最近の 100ms 4つ(400ms の区切りを作る)
  uint32_t subCount = 0;
  uint64_t nFrames = 0;
  int32_t  peakAbs = 0;
  bool     allSame = true;             // 左右がずっと同じ

  void  design(uint32_t rate);
  float stage(int s, int ch, float x);
  void  addBlock(double e);
};

}  // namespace ld
