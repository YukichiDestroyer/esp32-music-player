// step16_48khz の一部: 48000Hz の音を 44100Hz にする(16bit ステレオ)
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace rs48 {

const size_t MAX_IN = 1152;   // process() に一度に渡せるフレーム数(MP3 の1フレーム分)

// 係数の表と作業用のメモリを用意する(step18: 内蔵 RAM を優先)。失敗したら false
bool init();
// step102: 48kHz の曲でない間は表と作業用を返す(次に使うとき init() で取り直す)
bool ready();
void release();
bool internalNow();   // 表と作業用が内蔵 RAM にあるか(シリアル用)
// step87: 係数を ESP32 で計算し直し、前もって作った表と比べる。違った個数を返す(0 なら同じ。-1 はメモリ不足)。約0.5秒かかる
int check();

// 曲の頭・飛んだときに呼ぶ(前の音の残りを消す)
void reset();

// in: n フレーム(左右交互の int16、n <= MAX_IN)。out には n フレーム分の場所を用意する。
// 変換後のフレーム数を返す(だいたい n × 147/160)
size_t process(const int16_t* in, size_t n, int16_t* out);

// 48kHz のフレーム数 → 44.1kHz にしたときのフレーム数(曲の長さの計算用)
inline uint64_t outFrames(uint64_t inFrames) { return inFrames * 147 / 160; }
// 44.1kHz のフレーム数 → 48kHz のフレーム数(途中から再生するときの位置の計算用)
inline uint64_t inFrames(uint64_t outFrames) { return outFrames * 160 / 147; }

}
