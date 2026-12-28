// step32: 歌詞・字幕(LRC・SRT)を読む。説明は lyrics.h
#include "lyrics.h"
#include <string.h>
#include <stdlib.h>

namespace ly {

static bool isDigit(char c) { return c >= '0' && c <= '9'; }

// 前後の空白(半角・全角)を除いた先頭を返す(後ろはその場で '\0' にする)
static char* trim(char* s) {
  for (;;) {
    if (*s == ' ' || *s == '\t') { s++; continue; }
    if ((uint8_t)s[0] == 0xE3 && (uint8_t)s[1] == 0x80 && (uint8_t)s[2] == 0x80) { s += 3; continue; }   // 全角の空白
    break;
  }
  size_t n = strlen(s);
  for (;;) {
    if (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t' || s[n - 1] == '\r')) { s[--n] = 0; continue; }
    if (n >= 3 && (uint8_t)s[n - 3] == 0xE3 && (uint8_t)s[n - 2] == 0x80 && (uint8_t)s[n - 1] == 0x80) { n -= 3; s[n] = 0; continue; }
    break;
  }
  return s;
}

// open〜close で囲まれた所を消す。digitOnly なら、中が数字で始まるものだけ(LRC の単語ごとの時間 <01:23.45>)
static void stripTags(char* s, char open, char close, bool digitOnly) {
  char* w = s;
  for (char* r = s; *r;) {
    if (*r == open && (!digitOnly || isDigit(r[1]))) {
      char* e = strchr(r, close);
      if (e) { r = e + 1; continue; }
    }
    *w++ = *r++;
  }
  *w = 0;
}

// 「mm:ss」「mm:ss.xx」「mm:ss.xxx」「mm:ss:xx」→ ms
static bool lrcTime(const char* s, uint32_t& ms) {
  if (!isDigit(*s)) return false;
  char* e;
  long m = strtol(s, &e, 10);
  if (*e != ':' || !isDigit(e[1])) return false;
  long sec = strtol(e + 1, &e, 10);
  long frac = 0;
  if (*e == '.' || *e == ':') {
    const char* f = e + 1;
    int d = 0;
    while (isDigit(*f)) { if (d < 3) { frac = frac * 10 + (*f - '0'); d++; } f++; }
    while (d < 3) { frac *= 10; d++; }
    e = (char*)f;
  }
  if (*e) return false;
  ms = (uint32_t)((m * 60 + sec) * 1000 + frac);
  return true;
}

// 「hh:mm:ss,mmm」(, の代わりに . も)→ ms。s は読んだ後ろへ進める
static bool srtTime(const char*& s, uint32_t& ms) {
  while (*s == ' ') s++;
  long v[3];
  for (int k = 0; k < 3; k++) {
    if (!isDigit(*s)) return false;
    char* e;
    v[k] = strtol(s, &e, 10);
    s = e;
    if (k < 2) { if (*s != ':') return false; s++; }
  }
  long frac = 0;
  if (*s == ',' || *s == '.') {
    s++;
    int d = 0;
    while (isDigit(*s)) { if (d < 3) { frac = frac * 10 + (*s - '0'); d++; } s++; }
    while (d < 3) { frac *= 10; d++; }
  }
  ms = (uint32_t)(((v[0] * 60 + v[1]) * 60 + v[2]) * 1000 + frac);
  return true;
}

// 次の1行を取り出す(改行を '\0' にする)。無ければ nullptr
static char* nextLine(char*& p) {
  if (!*p) return nullptr;
  char* line = p;
  char* e = strchr(p, '\n');
  if (e) { *e = 0; p = e + 1; }
  else p += strlen(p);
  size_t n = strlen(line);
  if (n > 0 && line[n - 1] == '\r') line[n - 1] = 0;
  return line;
}

// 時間の順に並べる(同じ時間はファイルの順のまま。ほぼ並んでいるので挿入ソートで足りる)
static void sortLines(Line* a, int n) {
  for (int i = 1; i < n; i++) {
    Line x = a[i];
    int j = i - 1;
    while (j >= 0 && a[j].ms > x.ms) { a[j + 1] = a[j]; j--; }
    a[j + 1] = x;
  }
}

static int parseLrc(char* buf, Line* lines, int maxLines) {
  char* p = buf;
  int n = 0;
  long offset = 0;
  const int32_t empty = (int32_t)strlen(buf);   // buf の終わりの '\0' を「空の字」に使う
  char* line;
  while ((line = nextLine(p)) != nullptr) {
    uint32_t stamps[16];
    int ns = 0;
    char* q = line;
    while (*q == ' ' || *q == '\t') q++;
    while (*q == '[') {
      char* close = strchr(q, ']');
      if (!close) break;
      *close = 0;
      uint32_t t;
      if (lrcTime(q + 1, t)) { if (ns < 16) stamps[ns++] = t; }
      else if (strncmp(q + 1, "offset:", 7) == 0) offset = strtol(q + 8, nullptr, 10);
      q = close + 1;
    }
    if (ns == 0) continue;                       // 時間の無い行([ar:…] など)は使わない
    stripTags(q, '<', '>', true);
    char* text = trim(q);
    int32_t pos = *text ? (int32_t)(text - buf) : empty;
    for (int k = 0; k < ns && n < maxLines; k++) lines[n++] = { stamps[k], UINT32_MAX, pos, -1 };
  }
  // offset: + なら歌詞を早く出す
  for (int i = 0; i < n; i++) {
    long t = (long)lines[i].ms - offset;
    lines[i].ms = t < 0 ? 0 : (uint32_t)t;
  }
  sortLines(lines, n);
  // 同じ時間の行が続いたら、2つ目を sub にまとめる(3つ目からは使わない)
  int w = 0;
  for (int i = 0; i < n; i++) {
    if (w > 0 && lines[w - 1].ms == lines[i].ms) {
      if (lines[w - 1].sub < 0 && buf[lines[i].main]) lines[w - 1].sub = lines[i].main;
      continue;
    }
    lines[w++] = lines[i];
  }
  return w;
}

static int parseSrt(char* buf, Line* lines, int maxLines) {
  char* p = buf;
  int n = 0;
  const int32_t empty = (int32_t)strlen(buf);
  char* line;
  while ((line = nextLine(p)) != nullptr && n < maxLines) {
    const char* arrow = strstr(line, "-->");
    if (!arrow) continue;                        // 番号の行・空の行は読み飛ばす
    uint32_t t0, t1;
    const char* s = line;
    if (!srtTime(s, t0)) continue;
    s = arrow + 3;
    if (!srtTime(s, t1)) continue;
    Line L = { t0, t1, empty, -1 };
    int k = 0;
    while ((line = nextLine(p)) != nullptr) {    // 空の行までが字
      stripTags(line, '<', '>', false);          // <i> などの飾りを消す
      stripTags(line, '{', '}', false);          // {\an8} などを消す
      char* text = trim(line);
      if (!*text) break;
      if (k == 0) L.main = (int32_t)(text - buf);
      else if (k == 1) L.sub = (int32_t)(text - buf);
      k++;
    }
    lines[n++] = L;
  }
  sortLines(lines, n);
  return n;
}

int parse(char* buf, int n, bool srt, Line* lines, int maxLines) {
  buf[n] = 0;
  char* p = buf;
  if ((uint8_t)p[0] == 0xEF && (uint8_t)p[1] == 0xBB && (uint8_t)p[2] == 0xBF) { p[0] = p[1] = p[2] = ' '; }   // UTF-8 の BOM
  return srt ? parseSrt(buf, lines, maxLines) : parseLrc(buf, lines, maxLines);
}

int find(const Line* lines, int count, const char* buf, uint32_t ms, bool& blank) {
  int lo = 0, hi = count;                        // ms 以下の最後の行を二分探索
  while (lo < hi) {
    int mid = (lo + hi) / 2;
    if (lines[mid].ms <= ms) lo = mid + 1;
    else hi = mid;
  }
  int i = lo - 1;
  blank = i < 0 || ms >= lines[i].endMs || buf[lines[i].main] == 0;
  return i;
}

}  // namespace ly
