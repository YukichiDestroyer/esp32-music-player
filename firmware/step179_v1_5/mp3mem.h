// step105: libhelix の MP3 デコーダの作業用を、内蔵 RAM と PSRAM の間で動かす
// ライブラリ(arduino-libhelix の AllocatorExt)は作業用を全部 PSRAM に取る。PSRAM は内蔵 RAM より遅く、
// 重い組み合わせ(48kHz MP3・1.5倍・+6)では MP3 のデコードが読み込みタスクの半分以上を使っていた。
// MP3InitDecoder が作った塊(MP3DecInfo と、その中の 7つのポインタの先)を、中身ごと写して入れ替える。
// ライブラリの helix_free は ::free なので、どちらに置いた塊でも MP3FreeDecoder で返せる。
// デコードの途中(mp3.write の中)では呼ばないこと(読み込みタスクの、write の外から呼ぶ)
#pragma once
#include <stdint.h>

namespace mm {

// 動かす順(速さに効く順)。名前はシリアルに出す用
const int PARTS = 8;
const char* partName(int i);

// dec(HMP3Decoder)の塊を動かし、新しい dec を返す(MP3DecInfo 自身も動くことがある)。
// toInternal: 内蔵 RAM へ。取ったあとも内蔵 RAM の空きが keep バイト以上残る塊だけ動かす(残りは PSRAM のまま)
// toInternal = false: 全部 PSRAM へ戻す
void* move(void* dec, bool toInternal, uint32_t keep);

// 今、内蔵 RAM にある塊のバイト数と、全部のバイト数
uint32_t internalBytes(void* dec);
uint32_t totalBytes();

// step178: 内蔵 RAM にある塊の印(ビット i = i 番目)と、印のある塊だけを内蔵 RAM へ戻すもの(keep は move と同じ)
uint32_t internalMask(void* dec);
void* moveBack(void* dec, uint32_t mask, uint32_t keep);

}
