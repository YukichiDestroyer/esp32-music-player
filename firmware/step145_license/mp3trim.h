// step42: MP3 の頭と終わりの「詰め物」を落とす(曲の変わり目をすき間なくつなぐため)
// 未検証(PC では tools/mp3trim_check.cpp で確かめた。実機ではまだ)
//
// MP3 は作るときに、頭に delay サンプル、終わりに padding サンプルの無音に近い詰め物が入る。
// LAME・ffmpeg で作ったファイルは、最初のフレーム(Xing / Info)の中の LAME タグにその長さが書いてある。
// デコーダ自身も 529 サンプル遅れるので、
//   頭で捨てる   = 1152(Xing / Info のフレーム自身)+ delay + 529
//   終わりで捨てる = padding - 529(0 より小さければ 0)
// 終わりは「最後の hold フレームを出さずに取っておき、曲が終わったら捨てる」ことで落とす。
// Arduino に依存しない(PC でも同じ計算ができる)
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace mt {
const size_t HOLD_MAX      = 4096;            // 取っておける最大(ステレオのフレーム数。padding は 4095 まで)
const int    DECODER_DELAY = 529;             // MP3 デコーダの遅れ(サンプル)
const int    FRAME_SAMPLES = 1152;            // MPEG1 Layer III の 1フレーム

// 出す先。false が返ったら(曲の切り替えが来た)、取ってある分も捨てて false を返す
typedef bool (*Emit)(const int16_t* lr, size_t frames);

size_t workBytes();                           // attach に渡すメモリの大きさ(HOLD_MAX × 4 バイト)
void attach(int16_t* mem);                    // 取っておく所(nullptr なら終わりは落とさない)
// 曲を開いた・飛んだとき: 取ってある分を捨て、これから skip フレーム捨てて、最後の hold フレームを出さないようにする
void start(uint32_t skip, uint32_t hold);
void drop();                                  // 取ってある分を捨てる(曲の終わり)
uint32_t held();                              // 今取ってあるフレーム数
bool feed(const int16_t* lr, size_t frames, Emit emit);   // デコードした音(ステレオ)を通す

// first = 最初のフレームの頭から len バイト(200 バイトあれば足りる)。
// LAME タグ(LAME / Lavc / Lavf)があって長さが書いてあれば true、delay と padding を入れる
bool lameGaps(const uint8_t* first, size_t len, int* delay, int* padding);
}
