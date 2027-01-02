// step42: MP3 の頭と終わりの詰め物を落とす(説明は mp3trim.h)
// 未検証(PC では tools/mp3trim_check.cpp で確かめた。実機ではまだ)
#include "mp3trim.h"
#include <string.h>

namespace mt {

static int16_t* buf  = nullptr;               // 輪になったバッファ(HOLD_MAX フレーム)
static size_t   head = 0, len = 0;            // 一番古いフレームの位置と、入っているフレーム数
static uint32_t skipLeft = 0, holdN = 0;

size_t workBytes() { return HOLD_MAX * 4; }

void attach(int16_t* mem) {
  buf = mem;
  head = len = 0;
}

void start(uint32_t skip, uint32_t hold) {
  head = len = 0;
  skipLeft = skip;
  holdN = buf ? (hold > HOLD_MAX ? (uint32_t)HOLD_MAX : hold) : 0;
}

void drop() { head = len = 0; }

uint32_t held() { return (uint32_t)len; }

// 取ってある分の古い方から n フレーム出す
static bool emitHeld(size_t n, Emit emit) {
  while (n > 0) {
    size_t run = HOLD_MAX - head;             // 輪の端まで
    if (run > n) run = n;
    if (!emit(buf + head * 2, run)) return false;
    head = (head + run) % HOLD_MAX;
    len -= run;
    n -= run;
  }
  return true;
}

static void store(const int16_t* lr, size_t n) {
  while (n > 0) {
    size_t tail = (head + len) % HOLD_MAX;
    size_t run = HOLD_MAX - tail;
    if (run > n) run = n;
    memcpy(buf + tail * 2, lr, run * 4);
    len += run;
    lr += run * 2;
    n -= run;
  }
}

bool feed(const int16_t* lr, size_t frames, Emit emit) {
  if (skipLeft > 0) {                         // 頭の詰め物
    size_t d = frames < skipLeft ? frames : skipLeft;
    skipLeft -= d;
    lr += d * 2;
    frames -= d;
  }
  if (frames == 0) return true;
  if (holdN == 0) return emit(lr, frames);    // 終わりは落とさない: そのまま出す
  size_t total = len + frames;
  if (total > holdN) {                        // 最後の holdN フレームだけ残して、古い方から出す
    size_t out = total - holdN;
    size_t fromHeld = out < len ? out : len;
    if (fromHeld && !emitHeld(fromHeld, emit)) { drop(); return false; }
    size_t fromIn = out - fromHeld;
    if (fromIn) {
      if (!emit(lr, fromIn)) { drop(); return false; }
      lr += fromIn * 2;
      frames -= fromIn;
    }
  }
  store(lr, frames);
  return true;
}

static uint32_t be32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

bool lameGaps(const uint8_t* first, size_t n, int* delay, int* padding) {
  *delay = *padding = 0;
  if (n < 4 + 32 + 8) return false;
  bool mono = (first[3] >> 6) == 3;
  size_t x = 4 + (mono ? 17 : 32);            // サイド情報の後ろ(MPEG1)
  if (memcmp(first + x, "Xing", 4) && memcmp(first + x, "Info", 4)) return false;
  uint32_t flags = be32(first + x + 4);
  size_t t = x + 8 + ((flags & 1) ? 4 : 0) + ((flags & 2) ? 4 : 0) + ((flags & 4) ? 100 : 0) + ((flags & 8) ? 4 : 0);
  if (t + 24 > n) return false;
  const uint8_t* g = first + t;               // LAME タグ: 作ったソフトの名前 9 文字 … 21 バイト目から delay 12bit + padding 12bit
  if (memcmp(g, "LAME", 4) && memcmp(g, "Lavc", 4) && memcmp(g, "Lavf", 4)) return false;
  int d = (g[21] << 4) | (g[22] >> 4);
  int p = ((g[22] & 0x0F) << 8) | g[23];
  if (d == 0 && p == 0) return false;         // 書いていない
  *delay = d;
  *padding = p;
  return true;
}

}  // namespace mt
