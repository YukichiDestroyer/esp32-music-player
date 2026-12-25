// step15_wrover の一部。
#include <stdint.h>
#include <time.h>

// step15: 時刻の関数を自前のものに置き換える(IRAM を空けるため)。
// PSRAM を有効にすると、ESP32 の命令用の速いメモリ(IRAM、128KB)が約1KB足りなくなる(PSRAM の部品が約4KB入るため)。
// SD(FatFs)がファイルの日時のために使う mktime / localtime_r / gmtime_r とタイムゾーンの処理(約4KB)は、
// ESP32 用のライブラリの設定で IRAM に置かれている。ここで同じ名前の関数を書くと、ライブラリのものは使われず、
// こちら(普通のフラッシュに置かれる)が使われる。時計が無いので日時は 1970年 からの秒で、タイムゾーンは使わない(UTC)
static int64_t daysFromCivil(int64_t y, int m, int d) {    // 1970/1/1 からの日数(グレゴリオ暦)
  y -= m <= 2;
  int64_t era = (y >= 0 ? y : y - 399) / 400;
  int64_t yoe = y - era * 400;
  int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

extern "C" struct tm* gmtime_r(const time_t* tp, struct tm* r) {
  int64_t t = (int64_t)*tp;
  int64_t days = t / 86400;
  int64_t sec = t % 86400;
  if (sec < 0) { sec += 86400; days--; }
  r->tm_hour = sec / 3600;
  r->tm_min  = (sec % 3600) / 60;
  r->tm_sec  = sec % 60;
  r->tm_wday = (int)((days % 7 + 11) % 7);   // 1970/1/1 は木曜(4)
  int64_t z = days + 719468;
  int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  int64_t doe = z - era * 146097;
  int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int64_t y = yoe + era * 400;
  int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int64_t mp = (5 * doy + 2) / 153;
  int d = (int)(doy - (153 * mp + 2) / 5 + 1);
  int m = (int)(mp < 10 ? mp + 3 : mp - 9);
  if (m <= 2) y++;
  r->tm_year = (int)(y - 1900);
  r->tm_mon  = m - 1;
  r->tm_mday = d;
  r->tm_yday = (int)(days - daysFromCivil(y, 1, 1));
  r->tm_isdst = 0;
  return r;
}

extern "C" struct tm* localtime_r(const time_t* tp, struct tm* r) {
  return gmtime_r(tp, r);
}

extern "C" time_t mktime(struct tm* t) {
  int64_t y = t->tm_year + 1900LL;
  int64_t mon = t->tm_mon;                    // 範囲の外(13月など)でも直す
  y += mon >= 0 ? mon / 12 : -((11 - mon) / 12);
  mon = ((mon % 12) + 12) % 12;
  int64_t s = daysFromCivil(y, (int)mon + 1, 1) * 86400LL + (int64_t)(t->tm_mday - 1) * 86400LL +
              (int64_t)t->tm_hour * 3600 + (int64_t)t->tm_min * 60 + t->tm_sec;
  time_t r = (time_t)s;
  gmtime_r(&r, t);                            // 曜日などを埋める(mktime の決まり)
  return r;
}
