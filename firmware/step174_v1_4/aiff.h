// step109: AIFF の COMM・SSND を読んだ結果(読むのは .ino の aiffParse)。動作確認済み(2026-12-11 実機)
// step111: WAV の fmt・data も同じ形に入れる(wavParseInfo)。kind を足した。動作確認済み(2026-12-12 実機)
//   .ino の中で struct を作ると、Arduino が足す関数の宣言より後ろになって使えないので、ここに置く
#pragma once
#include <stdint.h>

// step111: 1サンプルの形
const uint8_t PK_INT   = 0;            // 符号つきの整数(8・16・24・32bit)
const uint8_t PK_FLOAT = 1;            // 浮動小数点(32bit)
const uint8_t PK_U8    = 2;            // 符号なしの 8bit(WAV の 8bit)

struct AiffFmt {
  int ch, bits;
  uint32_t rate, frames;
  bool be;                             // 並びが大きい方から(AIFF・AIFC の NONE / twos / fl32)。sowt と WAV は小さい方から
  char comp[5];                        // AIFC の圧縮の種類(AIFF は "NONE"、WAV は "WAV ")
  uint32_t start, bytes;               // 音の頭と大きさ(1組の倍数にそろえる)
  uint8_t kind;                        // step111: PK_INT / PK_FLOAT / PK_U8
  uint32_t mask;                       // step164: WAV のチャンネルの並び(dwChannelMask。0 = 書いていない)
  uint16_t wavFormat;                  // step111: WAV の形式の番号(1 = PCM、3 = 浮動小数点。0xFFFE は中の番号)
};
