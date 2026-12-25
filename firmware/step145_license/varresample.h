// step19_pitch の一部: 好きな割合で音を読み出す(16bit ステレオ)。音の高さを変えるのに使う
// step115: 8k〜47.9kHz の曲を 44.1kHz にするのにも使う(step 0.12 から)。未検証
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace vr {

const size_t MAX_IN  = 1152;                  // process() に一度に渡せるフレーム数
const size_t MAX_OUT = MAX_IN * 3 / 2 + 4;    // process() が一度に出す最大のフレーム数(step が 0.7 以上のとき)

// 係数の表と作業用のメモリを用意する(内蔵 RAM を優先)。失敗したら false
bool init();
// step102: 使わない間は表と作業用を返す(次に使うとき init() で取り直す)
bool ready();
void release();
bool internalNow();   // 表と作業用が内蔵 RAM にあるか(シリアル用)
// step87: 切る所 0.45 の係数を ESP32 で計算し直し、前もって作った表と比べる。違った個数を返す(0 なら同じ。-1 はメモリ不足)
int check();

// 前の音の残りを消す(曲の頭・飛んだとき・使い始め)
void reset();

// 読み出す割合を決める: 出力 1 フレームごとに入力を step フレーム進む(0.12〜1.7。step115 で 0.7 → 0.12)。
// 1 より大きいと音が高くなる。前の音の残りはそのまま(途中で変えてもつながる)。
// step が 1 より大きいときは、折り返しの雑音が出ないよう係数を作り直す(数十ms かかる)
void setStep(double step);

// in: n フレーム(左右交互の int16、n <= MAX_IN)。out には MAX_OUT フレーム分の場所を用意する。
// 出したフレーム数を返す(だいたい n / step)
size_t process(const int16_t* in, size_t n, int16_t* out);

// step115: 今の step で 1回に渡してよい入力の数(n をこれ以下にする。8k〜32kHz の曲は step が小さく、出力が多くなるため)
size_t maxIn();

}
