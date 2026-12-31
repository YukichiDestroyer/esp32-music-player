// step19_pitch の一部: 音の高さを変えずに速さを変える(44100Hz・16bit ステレオ)
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace ts {

const size_t OUT_FRAMES = 1764 - 352;   // produce() が一度に出すフレーム数(1412 = 約32ms)

// 作業用のメモリを用意する(ためる所は PSRAM、探す表は内蔵 RAM を優先)。失敗したら false
bool init();
// step102: 使わない間は内蔵 RAM の作業用を返す(次に使うとき init() で取り直す)
bool ready();
void release();
bool internalNow();   // 作業用が内蔵 RAM にあるか(シリアル用)

// 中の音を全部捨てる(曲の頭・飛んだときに呼ぶ)
void reset();

// 速さを決める(step19: 65536 = 1.0倍の固定小数点、0.5〜2.5倍)。中の音は捨てる(先に finish・take で出しておく)
//   音の高さを変えるときは「速さ ÷ 高さの倍率」にするので、細かい値が要る
const uint32_t TEMPO_ONE = 65536;
void     setTempoQ16(uint32_t q);
uint32_t tempoQ16();

// 音を n フレーム入れる(左右交互の int16)。入れたフレーム数を返す(いっぱいなら n より少ない)
size_t feed(const int16_t* in, size_t n);

// 速さを変えた音を OUT_FRAMES フレーム作って out に入れる。まだ足りなければ 0
size_t produce(int16_t* out);

// 速さを変えるのをやめるとき・曲の終わり: 残りの音をそのまま取り出せるようにする。
// このあと take() で 0 が返るまで取り出し、reset() する
void   finish();
size_t take(int16_t* out, size_t maxFrames);

}
