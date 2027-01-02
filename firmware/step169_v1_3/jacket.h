// step163: ジャケットから選ぶ(小さくした絵を SD に残しておく所の形)。Arduino に依存しない
//   /.catalog/jacket.idx: 頭 16 バイト("ESPJKT01"・絵の一辺・予備)+ Ent が並ぶ(アルバム 1枚に 1つ)
//   /.catalog/jacket.pix: 絵(SIZE×SIZE の RGB565、液晶に送る並び)が slot の順に並ぶ
#pragma once
#include <stdint.h>
#include <string.h>

namespace jkt {

const int      SIZE = 72;                          // 絵の一辺(点)
const uint32_t PX_BYTES = SIZE * SIZE * 2;         // 10368
const uint32_t NO_ART = 0xFFFFFFFF;                // slot がこれなら、絵は無いと分かっている
const char     MAGIC[8] = { 'E', 'S', 'P', 'J', 'K', 'T', '0', '1' };
const uint32_t HEAD_BYTES = 16;

struct Ent  { uint64_t key; uint32_t sig, slot; };  // 16 バイト。sig = 0 なら作り直す
struct Slot { int album; uint32_t use; };          // メモリに読んである絵(album = -1 なら空き)
struct Job  {                                      // 縮めるタスクに渡す 1枚分
  uint8_t* data; uint32_t n;                       // 元の絵(JPEG か PNG)
  uint8_t* px;                                     // できた絵
  uint64_t key; uint32_t sig;
  int album; uint32_t gen;                         // 頼んだときの一覧(閉じていたら、画面には使わない)
  uint32_t ms, stack;
  volatile int state;                              // 0 = なし、1 = 縮めている、2 = できた、3 = 出せない絵
};

inline uint64_t fnv(const char* s, uint64_t h = 1469598103934665603ULL) {
  for (; *s; s++) h = (h ^ (uint8_t)*s) * 1099511628211ULL;
  return h;
}
// アルバムの印(アーティスト + アルバムの名前)
inline uint64_t key(const char* artist, const char* album) { return fnv(album, (fnv(artist) ^ 0xFF) * 1099511628211ULL); }
// 中身が変わったかを見る印(最初の曲の場所と大きさ)。0 にはしない
inline uint32_t sig(const char* path, uint32_t size) {
  uint64_t h = fnv(path) ^ ((uint64_t)size * 0x9E3779B97F4A7C15ULL);
  uint32_t v = (uint32_t)(h ^ (h >> 32));
  return v ? v : 1;
}
// 2倍の大きさの絵(src、SIZE*2 四方)を、4点の平均で SIZE 四方に。どちらもバイトの順は液晶に送る並び
inline void half(const uint16_t* src, uint16_t* dst) {
  const int W = SIZE * 2;
  for (int y = 0; y < SIZE; y++)
    for (int x = 0; x < SIZE; x++) {
      const uint16_t* a = src + y * 2 * W + x * 2;
      uint32_t r = 2, g = 2, b = 2;
      const uint16_t q[4] = { a[0], a[1], a[W], a[W + 1] };
      for (int i = 0; i < 4; i++) {
        uint16_t v = (uint16_t)((q[i] >> 8) | (q[i] << 8));
        r += v >> 11; g += (v >> 5) & 63; b += v & 31;
      }
      uint16_t v = (uint16_t)(((r >> 2) << 11) | ((g >> 2) << 5) | (b >> 2));
      dst[y * SIZE + x] = (uint16_t)((v >> 8) | (v << 8));
    }
}

}  // namespace jkt
