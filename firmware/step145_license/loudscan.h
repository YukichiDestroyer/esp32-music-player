// step95・96: 大きさを測る所で使う形(.ino に書くと、Arduino が関数の宣言を形より前に置いてしまうので、ここに置く)
#pragma once
#include <stdint.h>
#include "MP3DecoderHelix.h"           // libhelix の MP3InitDecoder など(C の関数)
#include "flac.h"
#include "m4a.h"
#include "ogg.h"                       // step106
#include "loudness.h"

// step95: 覚えた 1曲(パスの番号・ファイルの大きさ・ゲイン dB・ピーク)
struct LdEntry { uint32_t hash; uint32_t size; float gain; float peak; };

// step96: lsRead が読むファイル
struct LsFile {
  const char* path;
  uint32_t size;
  uint8_t* cache;
  uint32_t cPos, cLen;                 // cache に入っている所
  bool     fail;                       // 開けなかった・読めなかった
};

// step96: まとめて測るための道具(lsTask の中だけで使う。PSRAM)
struct LsTools {
  ld::Meter   meter;
  void*       work;
  uint8_t*    cache;
  uint8_t*    tagWork;
  uint8_t*    in;                      // MP3 の入力
  int16_t*    pcm;                     // ステレオにした音(MP3 のモノラルを広げるのにも使う)
  HMP3Decoder mp3;
  fl::Decoder* flac;
  m4a::Decoder* m4a;                   // step97(取れなければ nullptr: M4A は測らない)
  ogv::Decoder* ogg;                   // step106(取れなければ nullptr: Ogg は測らない)
};
