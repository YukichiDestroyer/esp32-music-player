// step115: 高い周波数(88.2k・96k・176.4k・192k)の音を、半分ずつにして 44.1k・48k にする(16bit ステレオ)。未検証
//   ハーフバンドの FIR(係数は dec_tables.h、tools/make_dec_tables.py が作る)。
//   ・1段(stages 1): A(119 タップ)で 88.2k → 44.1k、96k → 48k。20kHz まで ±0.002dB、24.1k(96k なら 28k)から -73dB
//   ・2段(stages 2): B(27 タップ)で 176.4k → 88.2k・192k → 96k、そのあと A
//   出る音は入力の 59(2段なら 13 + 59×2)フレームぶん遅れる。曲の頭・飛んだときは reset で前の音を消す。
//   読み込みタスクの分(decMain)と試験の分は別の State にする(前の音の残りを混ぜない)
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace dc {

const size_t CHUNK = 576;              // 1回に段へ入れるフレーム数(process はこれより多くても分けてする)

struct Stage {
  const int16_t* h = nullptr;          // 片側の係数(真ん中から 1・3・5… 離れた所)
  int half = 0;                        // 片側の数
  int len = 0;                         // タップの数(4×half − 1)
  int16_t* w = nullptr;                // 前の残り (len−1) + CHUNK フレーム
  bool skip = false;                   // 次の入力は出さない番か
};

struct State {
  int stages = 0;                      // 0 = 使わない、1 = A だけ、2 = B → A
  Stage a, b;
  int16_t* mid = nullptr;              // B の出力(CHUNK/2 + 1 フレーム)
};

// stages(1 か 2)の分の作業用を取る(内蔵 RAM を先に。残りが dspKeepInternal を切るなら PSRAM)。失敗したら false
bool init(State& s, int stages);
void release(State& s);
bool internalNow(const State& s);
// 前の音の残りを消す
void reset(State& s);
// in: n フレーム。out には n / 2^stages + 1 フレームの場所。出したフレーム数を返す
size_t process(State& s, const int16_t* in, size_t n, int16_t* out);

}
