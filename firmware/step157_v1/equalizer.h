// step21: 5バンドのイコライザー(44.1kHz・16bit ステレオ)
// step22: 係数を作る所(design、loop)と、音を通す所(use・process、出力側)を分けた
// 動作確認済み
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace eq {
const int BANDS    = 5;
const int GAIN_MAX = 12;                      // ±12dB
extern const uint16_t FREQS[BANDS];           // 60 / 250 / 1000 / 4000 / 12000 Hz

// 係数一式(design が作り、use で使い始める)
struct Coefs {
  bool    any;                                // 1つでも 0dB 以外がある
  bool    on[BANDS];
  int32_t c[BANDS][5];                        // b0 b1 b2 a1 a2(Q28)
  int32_t pre;                                // プリアンプ(Q16)
  int     preDb10;                            // プリアンプ(0.1dB 単位、0 か負)
};

// 各バンドの強さ(dB、-12〜+12)から係数とプリアンプを作る(どこから呼んでもよい。状態には触らない)
void design(const int8_t* g, Coefs& out, double fs = 44100.0);   // step154: fs = 音の周波数
// ここから下は、音を通す側(1つのタスク)だけが呼ぶ
void use(const Coefs& c);                     // この係数に切り替える(途中から入れてもつながる)
bool active();
void reset();                                 // 中に残った音を消す
void process(int16_t* lr, size_t frames);     // その場で書き換える
}
