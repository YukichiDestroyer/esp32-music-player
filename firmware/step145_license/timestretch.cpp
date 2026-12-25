// step19_pitch の一部: 音の高さを変えずに速さを変える(WSOLA という方法)
//
// 考え方: 音を 40ms ずつの「切れ端」にして、少しずつ重ねながら並べ直す。
//   ・出す量は いつも 1412 フレーム(40ms - 重ねる 8ms)。
//   ・読み進める量を 速さ × 1412 フレームにする(1.25倍なら 1765)。速くするときは少し飛ばし、遅くするときは少し重複する。
//   ・切れ端の始まりは、読み進めた所から 15ms の範囲で、前の切れ端の終わりと波の形が一番よく合う所を探す
//     (形が合わない所でつなぐとブツブツ・ゆらゆらする)。合う所は、左右を混ぜた音の相関(似ている度合い)で決める。
//   ・つなぎ目の 8ms は、前の切れ端を小さく・次の切れ端を大きくしながら足す(クロスフェード)。
//   切れ端の中の波はそのままなので、音の高さは変わらない。
//
// step18 で速くした所(出す音の作り方は step17 と同じ):
//   ・最適化を -O2 にする(Arduino は -Os = 大きさ優先)
//   ・粗く探すときは、相関を 1 つおきのフレームで計算する(4 フレームおきに 165 か所 → 良かった所の前後 3 を全部のフレームで)
//   ・音の大きさ(2 乗の和)は、ずらしながら足し引きして求める(累積和の表をやめた)
//   ・読み進めるたびに、ためた入力を前へずらす(memmove)のをやめ、読む位置(head)を進める。端に来たときだけ前へ詰める
//   ・探すのに使う作業用の表は、速い内蔵 RAM に置く(約7KB)。ためた入力は PSRAM
//
// step19 で変えた所:
//   ・速さを 65536 = 1.0倍 の固定小数点にした(0.5〜2.5倍)。音の高さを変えるとき「速さ ÷ 高さの倍率」になるため
//   ・2倍より速いと、読み進める量(最大 3530)が produce に要る量(2424)より多くなるので、
//     produce は「要る量」と「読み進める量」の多い方がたまってから動く
#pragma GCC optimize ("O2")
#include "timestretch.h"
#include <math.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"   // step102: esp_ptr_internal

extern bool dspForcePsram;
extern uint32_t dspKeepInternal;   // step105: .ino   // step102: .ino(シリアル dspps)

namespace ts {

static const int SEQ  = 1764;          // 切れ端の長さ(40ms)
static const int OVL  = 352;           // 重ねる長さ(8ms、4の倍数)
static const int SEEK = 660;           // 合う所を探す範囲(15ms、4の倍数)
static const int OUTN = SEQ - OVL;     // 1回に出す量(= OUT_FRAMES)
static const int NEED = SEEK + SEQ;    // produce に要る入力の量
static const int CAP  = 8192;          // 入力をためておく量(フレーム)

static int16_t* store = nullptr; // ためた入力 [CAP][2](PSRAM)。中身は store[head .. head+avail)
static int16_t* mid = nullptr;   // 前の切れ端の終わり(次のつなぎ目で使う) [OVL][2]
static float*   ref = nullptr;   // mid を左右混ぜて窓をかけたもの [OVL](内蔵 RAM)
static float*   xm  = nullptr;   // 探す範囲の入力を左右混ぜたもの [SEEK + OVL](内蔵 RAM)
static int16_t* xs  = nullptr;   // 同じものの整数(音の大きさ用) [SEEK + OVL](内蔵 RAM)

static int  head = 0;            // store の中の、ためた入力の先頭
static int  avail = 0;           // ためた入力のフレーム数
static bool first = true;        // true なら mid がまだ無い(最初の切れ端はそのまま出す)
static int  nextPos = 0;         // mid の続きが、ためた入力の何フレーム目か(finish で使う。負なら飛ばしすぎ)
static int  takePos = 0;         // finish 後、take で次に出す位置
static uint32_t tempoQ = TEMPO_ONE;
static uint32_t skipAcc = 0;     // 読み進める量の端数(65536 分の)

static inline int16_t* bufAt(int i) { return store + 2 * (head + i); }

static void* allocPsramFirst(size_t bytes) {
  void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  return p;
}
static void* allocInternalFirst(size_t bytes) {
  // step105: 内蔵 RAM は、取ったあとも dspKeepInternal バイト残るときだけ(MP3 の作業用・BT の分を残す)
  bool roomy = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= bytes + dspKeepInternal && heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) >= bytes;
  void* p = (dspForcePsram || !roomy) ? nullptr : heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);   // step102: dspps 1 なら PSRAM だけ
  if (!p) p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p;
}

bool init() {
  if (store && mid && ref && xm && xs) return true;
  if (!store) store = (int16_t*)allocPsramFirst(sizeof(int16_t) * 2 * CAP);
  if (!mid) mid = (int16_t*)allocInternalFirst(sizeof(int16_t) * 2 * OVL);
  if (!ref) ref = (float*)allocInternalFirst(sizeof(float) * OVL);
  if (!xm)  xm  = (float*)allocInternalFirst(sizeof(float) * (SEEK + OVL));
  if (!xs)  xs  = (int16_t*)allocInternalFirst(sizeof(int16_t) * (SEEK + OVL));
  reset();
  return store && mid && ref && xm && xs;
}

// step102: 速さを変えない間は、内蔵 RAM の作業用(mid・ref・xm・xs、約8.9KB)を返す。store(PSRAM)は持ったまま
bool ready() { return store && mid && ref && xm && xs; }
void release() {
  heap_caps_free(mid); mid = nullptr;
  heap_caps_free(ref); ref = nullptr;
  heap_caps_free(xm);  xm = nullptr;
  heap_caps_free(xs);  xs = nullptr;
  reset();
}
bool internalNow() { return mid && esp_ptr_internal(mid) && esp_ptr_internal(xm); }

void reset() {
  head = 0;
  avail = 0;
  first = true;
  nextPos = 0;
  takePos = 0;
  skipAcc = 0;
}

void setTempoQ16(uint32_t q) {
  if (q < TEMPO_ONE / 2) q = TEMPO_ONE / 2;
  if (q > TEMPO_ONE * 5 / 2) q = TEMPO_ONE * 5 / 2;
  tempoQ = q;
  reset();
}

uint32_t tempoQ16() { return tempoQ; }

size_t feed(const int16_t* in, size_t n) {
  if (!store) return 0;
  if (head + avail + (int)n > CAP && head > 0) {   // 端に来たので前へ詰める
    memmove(store, store + 2 * head, (size_t)avail * 4);
    head = 0;
  }
  size_t space = CAP - (head + avail);
  if (n > space) n = space;
  memcpy(bufAt(avail), in, n * 4);
  avail += n;
  return n;
}

// 1 つおきのフレームで相関を出す(粗く探す用)
static inline float corrHalf(int off) {
  const float* x = xm + off;
  float c0 = 0, c1 = 0;
  for (int i = 0; i < OVL; i += 4) {
    c0 += ref[i] * x[i];
    c1 += ref[i + 2] * x[i + 2];
  }
  return c0 + c1;
}

// 全部のフレームで相関を出す(細かく探す用)
static inline float corrFull(int off) {
  const float* x = xm + off;
  float c0 = 0, c1 = 0, c2 = 0, c3 = 0;
  for (int i = 0; i < OVL; i += 4) {
    c0 += ref[i] * x[i];
    c1 += ref[i + 1] * x[i + 1];
    c2 += ref[i + 2] * x[i + 2];
    c3 += ref[i + 3] * x[i + 3];
  }
  return (c0 + c1) + (c2 + c3);
}

static inline int64_t energyAt(int off) {
  int64_t e = 0;
  for (int i = 0; i < OVL; i++) { int32_t v = xs[off + i]; e += v * v; }
  return e;
}

// 前の切れ端の終わり(mid)と一番よく合う、次の切れ端の始まり(0〜SEEK-1)を探す
static int bestOffset() {
  // mid は真ん中を重く見る(端より中央が合っている方が、つなぎ目が目立たない)
  const float k = 4.0f / ((float)OVL * OVL);
  for (int i = 0; i < OVL; i++) {
    float m = 0.5f * ((int32_t)mid[2 * i] + mid[2 * i + 1]);
    ref[i] = m * (float)(i * (OVL - i)) * k;
  }
  const int16_t* b = bufAt(0);
  for (int j = 0; j < SEEK + OVL; j++) {
    int32_t m = ((int32_t)b[2 * j] + b[2 * j + 1]) >> 1;
    xs[j] = (int16_t)m;
    xm[j] = (float)m;
  }
  // 粗く: 4 フレームおき。音の大きさはずらしながら足し引きする
  int best = 0;
  float bs = -1e30f;
  int64_t e = energyAt(0);
  for (int off = 0; off < SEEK; off += 4) {
    if (off > 0) {
      for (int i = 0; i < 4; i++) {
        int32_t o = xs[off - 4 + i], n = xs[off - 4 + OVL + i];
        e += n * n - o * o;
      }
    }
    float s = corrHalf(off) / sqrtf((float)e + 1.0f);
    if (s > bs) { bs = s; best = off; }
  }
  // 細かく: 良かった所の前後 3 を、全部のフレームで比べ直す
  int c = best;
  bs = -1e30f;
  for (int off = c - 3; off <= c + 3; off++) {
    if (off < 0 || off >= SEEK) continue;
    float s = corrFull(off) / sqrtf((float)energyAt(off) + 1.0f);
    if (s > bs) { bs = s; best = off; }
  }
  return best;
}

size_t produce(int16_t* out) {
  if (!store || !mid) return 0;        // step102: mid などを返してあるとき
  uint32_t acc = skipAcc + tempoQ * (uint32_t)OUTN;   // 最大 163840 × 1412 = 約2.3億(uint32 に入る)
  int skip = (int)(acc >> 16);
  if (avail < NEED || avail < skip) return 0;
  int off;
  if (first) {
    off = 0;
    memcpy(out, bufAt(0), OUTN * 4);
  } else {
    off = bestOffset();
    const int16_t* x = bufAt(off);
    for (int i = 0; i < OVL; i++) {          // つなぎ目: 前の切れ端を小さく、次の切れ端を大きく
      int32_t a = OVL - i, b = i;
      out[2 * i]     = (int16_t)(((int32_t)mid[2 * i] * a     + (int32_t)x[2 * i] * b)     / OVL);
      out[2 * i + 1] = (int16_t)(((int32_t)mid[2 * i + 1] * a + (int32_t)x[2 * i + 1] * b) / OVL);
    }
    memcpy(out + 2 * OVL, x + 2 * OVL, (SEQ - 2 * OVL) * 4);
  }
  memcpy(mid, bufAt(off + SEQ - OVL), OVL * 4);
  first = false;

  // 速さ × 1412 フレーム読み進める(skip は最初に計算した)
  skipAcc = acc & 0xFFFF;
  head += skip;
  avail -= skip;
  if (avail == 0) head = 0;
  nextPos = off + SEQ - skip;
  return OUTN;
}

void finish() {
  if (!mid) { reset(); return; }       // step102: 返してある(使っていない)
  if (!store) return;
  // まだ出していない音 = mid + その続き(nextPos から)。store の頭に詰めて、take で出せるようにする
  int m = first ? 0 : OVL;
  int from = first ? 0 : (nextPos > 0 ? nextPos : 0);
  if (from > avail) from = avail;
  int rest = avail - from;
  if (m + rest > CAP) rest = CAP - m;
  memmove(store + 2 * m, bufAt(from), (size_t)rest * 4);
  if (m) memcpy(store, mid, (size_t)m * 4);
  head = 0;
  avail = m + rest;
  takePos = 0;
  first = true;
}

size_t take(int16_t* out, size_t maxFrames) {
  if (!store || takePos >= avail) return 0;
  size_t k = (size_t)(avail - takePos);
  if (k > maxFrames) k = maxFrames;
  memcpy(out, bufAt(takePos), k * 4);
  takePos += k;
  return k;
}

}
