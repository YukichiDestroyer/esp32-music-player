// step173: 聴いた時間の記録(/.player/listen.txt)を読んで、足し合わせて、数える
//   T<タブ>年月日<タブ>時<タブ>秒            その日のその時間帯に聴いた秒
//   A<タブ>年月<タブ>秒<タブ>アーティスト    その月にそのアーティストを聴いた秒(名前が空 = タグなし)
//   時計が合っていない間は、年月日・年月・時を 0 にする(合計だけに入る)
// .ino の PsAlloc を使うので、その後ろで読み込む
#pragma once
#include <vector>
#include <algorithm>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

namespace lt {

// 1970-01-01 からの日数 ⇔ 年月日
inline int32_t daysOf(int y, int m, int d) {
  y -= m <= 2;
  int era = (y >= 0 ? y : y - 399) / 400;
  int yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  return era * 146097 + (yoe * 365 + yoe / 4 - yoe / 100 + doy) - 719468;
}
inline void civil(int32_t z, int& y, int& m, int& d) {
  z += 719468;
  int era = (z >= 0 ? z : z - 146096) / 146097;
  int doe = z - era * 146097, yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp + (mp < 10 ? 3 : -9);
  y = yoe + era * 400 + (m <= 2);
}
inline int     weekday(int32_t day) { return (int)((day % 7 + 11) % 7); }        // 0 = 日曜(1970-01-01 は木曜)
inline int32_t monOf(int32_t day) { int y, m, d; civil(day, y, m, d); return y * 12 + m - 1; }
inline int32_t monStart(int32_t mon) { return daysOf(mon / 12, mon % 12 + 1, 1); }

struct T { int32_t day; uint32_t hour, sec; };          // day 0 = 日付なし
struct A { int32_t mon; uint32_t sec, name; };          // mon 0 = 日付なし(年×12 + 月−1)。name = buf の中の場所

struct Data {
  char*  buf = nullptr;                // 呼ぶ側が heap_caps_malloc で取って渡す(size + 1 バイト)。ここで返す
  size_t size = 0;
  std::vector<T, PsAlloc<T>> t;
  std::vector<A, PsAlloc<A>> a;
  uint32_t lines = 0;
  ~Data() { free(buf); }

  // buf の中身を読む(buf は書き換える)。形の合わない行(途中で電源が切れたなど)は捨てる
  void parse() {
    buf[size] = 0;
    size_t nt = 0, na = 0;             // 先に数えて、ぴったり取る(増やしながら取ると、途中で 3倍いる)
    for (size_t i = 0; i < size; i++) if (i == 0 || buf[i - 1] == '\n') { if (buf[i] == 'T') nt++; else if (buf[i] == 'A') na++; }
    t.reserve(nt);
    a.reserve(na);
    for (char* p = buf; p < buf + size;) {
      char* e = (char*)memchr(p, '\n', buf + size - p);
      char* next = e ? e + 1 : buf + size;
      if (e) *e = 0;
      if (e) line(p);                  // 改行の無い最後の行は、書きかけなので使わない
      lines++;
      p = next;
    }
    merge();
  }

  void merge() {
    std::sort(t.begin(), t.end(), [](const T& x, const T& y) { return x.day != y.day ? x.day < y.day : x.hour < y.hour; });
    size_t w = 0;
    for (size_t i = 0; i < t.size(); i++) {
      if (w && t[w - 1].day == t[i].day && t[w - 1].hour == t[i].hour) t[w - 1].sec += t[i].sec;
      else t[w++] = t[i];
    }
    t.resize(w);
    const char* b = buf;
    std::sort(a.begin(), a.end(), [b](const A& x, const A& y) { return x.mon != y.mon ? x.mon < y.mon : strcmp(b + x.name, b + y.name) < 0; });
    w = 0;
    for (size_t i = 0; i < a.size(); i++) {
      if (w && a[w - 1].mon == a[i].mon && strcmp(b + a[w - 1].name, b + a[i].name) == 0) a[w - 1].sec += a[i].sec;
      else a[w++] = a[i];
    }
    a.resize(w);
  }

  void text(std::vector<char, PsAlloc<char>>& o) const {
    char b[48];
    size_t need = t.size() * 40 + a.size() * 32;
    for (const A& x : a) need += strlen(buf + x.name);
    o.reserve(need);
    for (const T& x : t) {
      int y = 0, m = 0, d = 0;
      if (x.day > 0) civil(x.day, y, m, d);
      int k = snprintf(b, sizeof(b), "T\t%d\t%lu\t%lu\n", y * 10000 + m * 100 + d, (unsigned long)x.hour, (unsigned long)x.sec);
      o.insert(o.end(), b, b + k);
    }
    for (const A& x : a) {
      int k = snprintf(b, sizeof(b), "A\t%d\t%lu\t", x.mon > 0 ? (int)(x.mon / 12 * 100 + x.mon % 12 + 1) : 0, (unsigned long)x.sec);
      o.insert(o.end(), b, b + k);
      o.insert(o.end(), buf + x.name, buf + x.name + strlen(buf + x.name));
      o.push_back('\n');
    }
  }

  uint32_t total() const { uint32_t s = 0; for (const T& x : t) s += x.sec; return s; }
  uint32_t range(int32_t from, int32_t to) const { uint32_t s = 0; for (const T& x : t) if (x.day >= from && x.day < to) s += x.sec; return s; }   // to は入らない
  int32_t  first() const { for (const T& x : t) if (x.day > 0) return x.day; return 0; }   // 一番古い日(無ければ 0)
  void hours(int32_t from, int32_t to, uint32_t* out) const {
    for (int h = 0; h < 24; h++) out[h] = 0;
    for (const T& x : t) if (x.day >= from && x.day < to) out[x.hour] += x.sec;
  }
  // mon のアーティストを多い順に(mon < 0 なら全部の月を合わせて)
  void artists(int32_t mon, std::vector<A, PsAlloc<A>>& out) const {
    const char* b = buf;
    out.clear();
    for (const A& x : a) if (mon < 0 || x.mon == mon) out.push_back(x);
    if (mon < 0) {
      std::sort(out.begin(), out.end(), [b](const A& x, const A& y) { return strcmp(b + x.name, b + y.name) < 0; });
      size_t w = 0;
      for (size_t i = 0; i < out.size(); i++) {
        if (w && strcmp(b + out[w - 1].name, b + out[i].name) == 0) out[w - 1].sec += out[i].sec;
        else out[w++] = out[i];
      }
      out.resize(w);
    }
    std::sort(out.begin(), out.end(), [b](const A& x, const A& y) { return x.sec != y.sec ? x.sec > y.sec : strcmp(b + x.name, b + y.name) < 0; });
  }

private:
  static bool num(char*& p, uint32_t max, uint32_t& v) {   // 数とその後のタブ(または行の終わり)
    if (*p < '0' || *p > '9') return false;
    v = 0;
    while (*p >= '0' && *p <= '9') { v = v * 10 + (*p++ - '0'); if (v > max) return false; }
    if (*p == '\t') { p++; return true; }
    return *p == 0 || *p == '\r';
  }
  void line(char* p) {
    char kind = p[0];
    if ((kind != 'T' && kind != 'A') || p[1] != '\t') return;
    p += 2;
    uint32_t date, hour = 0, sec;
    if (!num(p, kind == 'T' ? 20991231 : 209912, date)) return;
    int y = kind == 'T' ? date / 10000 : date / 100, m = kind == 'T' ? date / 100 % 100 : date % 100, d = kind == 'T' ? date % 100 : 1;
    if (date && (y < 2000 || m < 1 || m > 12 || d < 1 || d > 31)) return;
    if (kind == 'T' && !num(p, 23, hour)) return;
    if (!num(p, 100000000, sec) || sec == 0) return;
    if (kind == 'T') { if (*p && *p != '\r') return; t.push_back({ date ? daysOf(y, m, d) : 0, hour, sec }); return; }
    if (p[-1] != '\t') return;                                // 名前の前のタブが無い
    size_t n = strlen(p);
    if (n && p[n - 1] == '\r') p[n - 1] = 0;
    if (strchr(p, '\t')) return;                              // 2行がつながっている
    a.push_back({ date ? (int32_t)(y * 12 + m - 1) : 0, sec, (uint32_t)(p - buf) });
  }
};

}  // namespace lt
