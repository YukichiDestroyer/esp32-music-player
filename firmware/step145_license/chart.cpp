// step60: 譜面ファイルを読んで絵にする(説明は chart.h)
#pragma GCC optimize ("O2")
#include "chart.h"
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>

namespace ch {

// ---------------- 読む ----------------

enum { S_NONE, S_GENERAL, S_DIFFICULTY, S_TIMING, S_OBJECTS, S_METADATA };

// step61: 難易度名に CTB / Catch が入っているか(大文字・小文字は問わない)
static bool nameIsCatch(const char* p, const char* le) {
  for (; p < le; p++) {
    if (le - p >= 3 && !strncasecmp(p, "ctb", 3)) return true;
    if (le - p >= 5 && !strncasecmp(p, "catch", 5)) return true;
  }
  return false;
}

// 1行の範囲を返す(終わりの \r は含めない)。次の行の頭を返す
static const char* lineAt(const char* p, const char* end, const char** le) {
  const char* q = p;
  while (q < end && *q != '\n') q++;
  const char* e = q;
  while (e > p && (e[-1] == '\r' || e[-1] == ' ' || e[-1] == '\t')) e--;
  *le = e;
  return q < end ? q + 1 : end;
}

static int sectionOf(const char* p, const char* le) {
  size_t n = le - p;
  if (n == 9 && !memcmp(p, "[General]", 9)) return S_GENERAL;
  if (n == 10 && !memcmp(p, "[Metadata]", 10)) return S_METADATA;
  if (n == 12 && !memcmp(p, "[Difficulty]", 12)) return S_DIFFICULTY;
  if (n == 14 && !memcmp(p, "[TimingPoints]", 14)) return S_TIMING;
  if (n == 12 && !memcmp(p, "[HitObjects]", 12)) return S_OBJECTS;
  return S_NONE;
}

static bool keyIs(const char* p, const char* le, const char* key, const char** val) {
  size_t k = strlen(key);
  if ((size_t)(le - p) < k || memcmp(p, key, k)) return false;
  p += k;
  while (p < le && (*p == ' ' || *p == '\t')) p++;
  *val = p;
  return true;
}

// カンマで区切られた次の数。p は次の項目の頭へ進む(行の外へは出ない)
static double num(const char*& p, const char* le) {
  if (p >= le) return 0;
  char* q;
  double v = strtod(p, &q);
  const char* r = q;
  while (r < le && *r != ',') r++;
  p = r < le ? r + 1 : le;
  return v;
}

void inspect(const char* s, size_t n, char* audio, int audioMax, int* mode, int* objs) {
  const char* p = s, *end = s + n;
  int sec = S_NONE;
  if (audioMax > 0) audio[0] = 0;
  *mode = 0;
  *objs = 0;
  while (p < end) {
    const char* le, *val;
    const char* next = lineAt(p, end, &le);
    if (le > p && *p == '[') sec = sectionOf(p, le);
    else if (sec == S_GENERAL) {
      if (keyIs(p, le, "AudioFilename:", &val)) {
        int k = (int)(le - val);
        if (k >= audioMax) k = audioMax - 1;
        if (k > 0) { memcpy(audio, val, k); audio[k] = 0; }
      } else if (keyIs(p, le, "Mode:", &val)) *mode = atoi(val);
    } else if (sec == S_OBJECTS && le > p) (*objs)++;
    p = next;
  }
}

bool parse(const char* s, size_t n, Chart* c) {
  const char* p = s, *end = s + n;
  int sec = S_NONE, mode = 0, nTp = 0, ti = 0;
  double mult = 1.4, beat = 500, sv = 1;
  bool beatSet = false, catchName = false;
  c->count = 0;
  c->nPts = 0;
  c->falling = false;
  while (p < end) {
    const char* le, *val;
    const char* next = lineAt(p, end, &le);
    if (le > p && *p == '[') {
      sec = sectionOf(p, le);
      if (sec == S_OBJECTS) {
        if (!modeOk(mode)) return false;
        for (int i = 0; i < nTp && !beatSet; i++)      // 最初の曲の速さ(最初のノーツが速さの行より前のとき用)
          if (c->tp[i].beat > 0) { beat = c->tp[i].beat; beatSet = true; }
      }
    } else if (le > p && !(le - p >= 2 && p[0] == '/' && p[1] == '/')) {
      if (sec == S_GENERAL) {
        if (keyIs(p, le, "Mode:", &val)) mode = atoi(val);
      } else if (sec == S_METADATA) {
        if (keyIs(p, le, "Version:", &val)) catchName = nameIsCatch(val, le);
      } else if (sec == S_DIFFICULTY) {
        if (keyIs(p, le, "SliderMultiplier:", &val)) { double m = strtod(val, nullptr); if (m > 0.05 && m < 20) mult = m; }
      } else if (sec == S_TIMING) {
        if (nTp < MAX_TIMING) {
          const char* f = p;
          double t = num(f, le), b = num(f, le);
          if (b != 0) { c->tp[nTp].t = (int32_t)t; c->tp[nTp].beat = (float)b; nTp++; }
        }
      } else if (sec == S_OBJECTS && c->count < MAX_OBJS) {
        const char* f = p;
        int x = (int)num(f, le), y = (int)num(f, le);
        int32_t t = (int32_t)num(f, le);
        int type = (int)num(f, le);
        num(f, le);                    // 音の種類
        while (ti < nTp && c->tp[ti].t <= t + 1) {
          double b = c->tp[ti].beat;
          if (b > 0) { beat = b; sv = 1; }
          else { sv = -100.0 / b; if (sv < 0.05) sv = 0.05; if (sv > 20) sv = 20; }
          ti++;
        }
        Obj& o = c->objs[c->count];
        o.t = o.end = t;
        o.x = (int16_t)x;
        o.y = (int16_t)y;
        o.first = 0;
        o.nPts = 0;
        o.kind = K_CIRCLE;
        o.slides = 1;
        if (type & 2) {                // スライダー: 形|x:y|x:y,回数,長さ
          o.kind = K_SLIDER;
          o.first = (uint16_t)c->nPts;
          int k = 0;
          int16_t* d = c->pts + 2 * c->nPts;
          bool room = c->nPts + MAX_CURVE <= MAX_POINTS;
          if (room) { d[0] = o.x; d[1] = o.y; k = 1; }
          const char* q = f;
          while (q < le && *q != ',') {
            if (*q == '|') {
              char* r;
              long a = strtol(q + 1, &r, 10);
              if (*r == ':') {
                long b = strtol(r + 1, &r, 10);
                if (room) {
                  int at = k < MAX_CURVE ? k++ : MAX_CURVE - 1;   // 多いときは、最後の点が残るように上書き
                  d[2 * at] = (int16_t)a;
                  d[2 * at + 1] = (int16_t)b;
                }
                q = r;
                continue;
              }
            }
            q++;
          }
          o.nPts = (uint8_t)k;
          c->nPts += k;
          f = q < le ? q + 1 : le;
          int slides = (int)num(f, le);
          double len = num(f, le);
          if (slides < 1) slides = 1;
          if (slides > 255) slides = 255;
          o.slides = (uint8_t)slides;
          double dur = len / (mult * 100.0 * sv) * beat * slides;
          if (dur < 0) dur = 0;
          if (dur > 600000) dur = 600000;
          o.end = t + (int32_t)dur;
        } else if (type & 8) {         // スピナー: 終わりの時刻
          o.kind = K_SPINNER;
          o.x = 256;
          o.y = 192;
          int32_t e = (int32_t)num(f, le);
          o.end = e > t ? e : t;
        }
        c->count++;
      }
    }
    p = next;
  }
  c->falling = mode == 2 || catchName;
  return modeOk(mode) && c->count > 0;
}

// ---------------- 描く ----------------

static inline int sx(int x) { return 2 + x * 116 / 512; }
static inline int sy(int y) { return 16 + y * 116 / 512; }

static inline void plot(uint8_t* m, int x, int y, int v) {
  if (x < 0 || y < 0 || x >= W || y >= H) return;
  uint8_t* d = m + y * W + x;
  if (*d < v) *d = (uint8_t)v;
}

static void line(uint8_t* m, int x0, int y0, int x1, int y1, int v) {
  int dx = abs(x1 - x0), dy = -abs(y1 - y0), sxx = x0 < x1 ? 1 : -1, syy = y0 < y1 ? 1 : -1, e = dx + dy;
  for (int guard = 0; guard < 400; guard++) {
    plot(m, x0, y0, v);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * e;
    if (e2 >= dy) { e += dy; x0 += sxx; }
    if (e2 <= dx) { e += dx; y0 += syy; }
  }
}

static void ring(uint8_t* m, int cx, int cy, int r, int v) {
  int x = r, y = 0, e = 1 - r;
  while (x >= y) {
    plot(m, cx + x, cy + y, v); plot(m, cx - x, cy + y, v); plot(m, cx + x, cy - y, v); plot(m, cx - x, cy - y, v);
    plot(m, cx + y, cy + x, v); plot(m, cx - y, cy + x, v); plot(m, cx + y, cy - x, v); plot(m, cx - y, cy - x, v);
    y++;
    if (e < 0) e += 2 * y + 1;
    else { x--; e += 2 * (y - x) + 1; }
  }
}

static void blob(uint8_t* m, int cx, int cy, int r, int v) {
  for (int y = -r; y <= r; y++)
    for (int x = -r; x <= r; x++)
      if (x * x + y * y <= r * r + 1) plot(m, cx + x, cy + y, v);
}

// スライダーの線の f(0〜1)の所(譜面の座標)
static void pathAt(const Chart* c, const Obj& o, float f, int* px, int* py) {
  if (o.nPts < 2) { *px = o.x; *py = o.y; return; }
  const int16_t* d = c->pts + 2 * o.first;
  float total = 0;
  for (int i = 0; i + 1 < o.nPts; i++) total += hypotf(d[2 * i + 2] - d[2 * i], d[2 * i + 3] - d[2 * i + 1]);
  float want = f * total;
  for (int i = 0; i + 1 < o.nPts; i++) {
    float seg = hypotf(d[2 * i + 2] - d[2 * i], d[2 * i + 3] - d[2 * i + 1]);
    if (want <= seg && seg > 0) {
      float u = want / seg;
      *px = (int)(d[2 * i] + (d[2 * i + 2] - d[2 * i]) * u);
      *py = (int)(d[2 * i + 1] + (d[2 * i + 3] - d[2 * i + 1]) * u);
      return;
    }
    want -= seg;
  }
  *px = d[2 * o.nPts - 2];
  *py = d[2 * o.nPts - 1];
}

// ノーツが ms の時刻にいる所(スライダーは往復する)
static void objAt(const Chart* c, const Obj& o, int32_t ms, int* px, int* py) {
  if (o.kind == K_SPINNER) { *px = 256; *py = 192; return; }
  if (o.kind != K_SLIDER || o.end <= o.t) { *px = o.x; *py = o.y; return; }
  int32_t a = ms < o.t ? o.t : ms > o.end ? o.end : ms;
  float ph = (float)(a - o.t) / (o.end - o.t) * o.slides;
  int k = (int)ph;
  float fr = ph - k;
  if (k >= o.slides) { k = o.slides - 1; fr = 1; }
  pathAt(c, o, (k & 1) ? 1.0f - fr : fr, px, py);
}

static void drawPath(uint8_t* m, const Chart* c, const Obj& o, int v) {
  const int16_t* d = c->pts + 2 * o.first;
  for (int i = 0; i + 1 < o.nPts; i++)
    line(m, sx(d[2 * i]), sy(d[2 * i + 1]), sx(d[2 * i + 2]), sy(d[2 * i + 3]), v);
}

// ---- step61: CtB の譜面(このプレーヤー独自の見た目。光の粒が上から落ち、下の光の棒が受ける) ----
static const int FALL_MS = 1000, FALL_Y = 106, FALL_TOP = 4;
static inline int fx(int x) { return 4 + x * 112 / 512; }
static inline int fy(int32_t dt) { return FALL_Y - dt * (FALL_Y - FALL_TOP) / FALL_MS; }

// 光の棒の位置(譜面の x)
static int fallX(const Chart* c, int32_t ms, int cur) {
  if (cur < 0) return c->objs[0].x;
  const Obj& o = c->objs[cur];
  int ax, ay;
  if (ms <= o.end) {
    if (o.kind == K_SPINNER) return 256;
    objAt(c, o, ms, &ax, &ay);
    return ax;
  }
  objAt(c, o, o.end, &ax, &ay);
  if (cur + 1 >= c->count) return ax;
  const Obj& b = c->objs[cur + 1];
  float u = b.t > o.end ? (float)(ms - o.end) / (b.t - o.end) : 1.0f;
  if (u > 1) u = 1;
  u = u * u * (3 - 2 * u);
  return (int)(ax + (b.x - ax) * u);
}

static void renderFall(const Chart* c, int32_t ms, int cur, uint8_t* img) {
  const int FLASH = 220;
  int shown = 0;
  for (int j = cur > 24 ? cur - 24 : 0; j < c->count && shown < 64; j++) {
    const Obj& o = c->objs[j];
    if (o.t > ms + FALL_MS) break;
    if (o.end < ms) continue;
    shown++;
    if (o.kind == K_CIRCLE) {
      int32_t dt = o.t - ms;
      blob(img, fx(o.x), fy(dt), 2, 255 - dt * 170 / FALL_MS);
    } else if (o.kind == K_SLIDER) {           // 線: 時刻ごとの x を、縦に並べる
      int32_t a = o.t > ms ? o.t : ms, e = o.end < ms + FALL_MS ? o.end : ms + FALL_MS;
      int px, py, qx, qy;
      objAt(c, o, a, &px, &py);
      for (int32_t k = a + 30; ; k += 30) {
        int32_t b = k < e ? k : e;
        objAt(c, o, b, &qx, &qy);
        line(img, fx(px), fy(b - 30 < a ? 0 + (a - ms) : b - 30 - ms), fx(qx), fy(b - ms), 135);
        px = qx;
        if (b >= e) break;
      }
      if (o.t >= ms) blob(img, fx(o.x), fy(o.t - ms), 2, 235);
    } else {                                   // スピナー: 散らばって落ちる粒
      int32_t from = o.t > ms ? o.t : ms, e = o.end < ms + FALL_MS ? o.end : ms + FALL_MS;
      int32_t k = o.t + ((from - o.t) / 70 + 1) * 70;
      for (int n = 0; k <= e && n < 16; k += 70, n++) {
        int x = (int)(((uint32_t)k * 2654435761u) >> 23) % 512;
        blob(img, fx(x), fy(k - ms), 1, 175);
      }
    }
  }
  // 受けたときの光
  for (int j = cur, n = 0; j >= 0 && n < 8; j--, n++) {
    const Obj& o = c->objs[j];
    int32_t age = ms - o.t;
    if (age >= FLASH) break;
    if (age >= 0 && o.kind != K_SPINNER) ring(img, fx(o.x), FALL_Y, 2 + age * 10 / FLASH, 220 - age * 190 / FLASH);
  }
  for (int x = 4; x < 116; x += 2) plot(img, x, FALL_Y + 2, 40);
  int bx = fx(fallX(c, ms, cur));
  for (int y = FALL_Y + 4; y <= FALL_Y + 6; y++) line(img, bx - 10, y, bx + 10, y, 255);
}

void render(const Chart* c, int32_t ms, uint8_t* img) {
  for (int i = 0; i < W * H; i++) { uint8_t v = img[i]; img[i] = v - (v >> 2) - (v >> 5); }   // 残像
  if (c->count <= 0) return;
  const int LOOK = 700, RIPPLE = 350;
  int lo = 0, hi = c->count - 1, cur = -1;     // ms より前で一番新しいノーツ
  while (lo <= hi) {
    int mid = (lo + hi) / 2;
    if (c->objs[mid].t <= ms) { cur = mid; lo = mid + 1; }
    else hi = mid - 1;
  }
  if (c->falling) { renderFall(c, ms, cur, img); return; }   // step61: CtB
  // これから来るノーツ: 近づくほど明るく大きく
  for (int j = cur + 1, n = 0; j < c->count && n < 24; j++, n++) {
    const Obj& o = c->objs[j];
    int32_t dt = o.t - ms;
    if (dt > LOOK) break;
    int a = 255 - dt * 255 / LOOK;
    if (o.kind == K_SLIDER) drawPath(img, c, o, 25 + a / 4);
    if (o.kind != K_SPINNER) blob(img, sx(o.x), sy(o.y), 1 + a / 110, 45 + a * 5 / 8);
  }
  // 鳴ったノーツの波紋
  for (int j = cur, n = 0; j >= 0 && n < 16; j--, n++) {
    const Obj& o = c->objs[j];
    int32_t age = ms - o.t;
    if (age > 2000 && ms > o.end + RIPPLE) break;
    if (age >= 0 && age < RIPPLE && o.kind != K_SPINNER) ring(img, sx(o.x), sy(o.y), 2 + age * 15 / RIPPLE, 230 - age * 190 / RIPPLE);
    if (o.kind == K_SLIDER && ms <= o.end) drawPath(img, c, o, 105);
    if (o.kind == K_SLIDER && ms > o.end && ms - o.end < RIPPLE) {
      int ex, ey, e2 = ms - o.end;
      objAt(c, o, o.end, &ex, &ey);
      ring(img, sx(ex), sy(ey), 2 + e2 * 12 / RIPPLE, 190 - e2 * 160 / RIPPLE);
    }
  }
  // 光の点
  int px, py;
  if (cur < 0) {
    px = c->objs[0].x;
    py = c->objs[0].y;
  } else {
    const Obj& o = c->objs[cur];
    if (o.kind == K_SPINNER && ms <= o.end) {  // スピナー: 真ん中のまわりを回る光
      float ang = (ms - o.t) * 0.012f;
      int cx = sx(256), cy = sy(192);
      for (int k = 0; k < 3; k++) {
        float q = ang + k * 2.0944f;
        line(img, cx, cy, cx + (int)(cosf(q) * 32), cy + (int)(sinf(q) * 32), 175);
      }
      ring(img, cx, cy, 36, 70);
      px = 256 + (int)(cosf(ang) * 130);
      py = 192 + (int)(sinf(ang) * 130);
    } else if (ms <= o.end) {
      objAt(c, o, ms, &px, &py);
    } else {
      int ax, ay;
      objAt(c, o, o.end, &ax, &ay);
      if (cur + 1 < c->count) {                // 次のノーツへ、なめらかに動く
        const Obj& b = c->objs[cur + 1];
        float u = b.t > o.end ? (float)(ms - o.end) / (b.t - o.end) : 1.0f;
        if (u > 1) u = 1;
        u = u * u * (3 - 2 * u);
        px = (int)(ax + (b.x - ax) * u);
        py = (int)(ay + (b.y - ay) * u);
      } else {
        px = ax;
        py = ay;
      }
    }
  }
  blob(img, sx(px), sy(py), 4, 120);
  blob(img, sx(px), sy(py), 2, 255);
}

}  // namespace ch
