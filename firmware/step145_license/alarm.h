// step141: アラームの時刻の計算だけ(Arduino に依存しない)。時刻は「日本の時刻を 1970-01-01 からの秒にしたもの」
#pragma once
#include <stdint.h>
namespace al {
const int M_OFF = 0, M_ONCE = 1, M_DAILY = 2, M_WEEKDAY = 3, M_WEEKEND = 4, M_COUNT = 5;

inline int wday(int64_t t) { return (int)((t / 86400 + 4) % 7); }   // 0 = 日(1970-01-01 は木)

inline bool dayOk(int mode, int wd) {
  if (mode == M_WEEKDAY) return wd >= 1 && wd <= 5;
  if (mode == M_WEEKEND) return wd == 0 || wd == 6;
  return mode == M_ONCE || mode == M_DAILY;
}

// after より後(同じは入らない)で最初に鳴る時刻。オフなら 0
inline int64_t next(int64_t after, int mode, int h, int m) {
  if (mode <= M_OFF || mode >= M_COUNT) return 0;
  int64_t t = after / 86400 * 86400 + h * 3600 + m * 60;
  if (t <= after) t += 86400;
  for (int i = 0; i < 7 && !dayOk(mode, wday(t)); i++) t += 86400;
  return t;
}

// 眠る秒数。ESP32 の眠っている間の時計は数 % ずれるので、残りの 9割だけ眠って RTC を読み直す(長くても 1時間)
inline uint32_t nap(int64_t left) {
  if (left <= 1) return 1;
  if (left <= 60) return (uint32_t)left;
  int64_t s = left * 9 / 10;
  return (uint32_t)(s > 3600 ? 3600 : s);
}
}