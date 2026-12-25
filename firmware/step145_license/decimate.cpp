// step115: 半分ずつにする(decimate.h の説明を見る)。未検証
//   1段: 入力を w の後ろに写し、2つに 1つ、真ん中 c のまわり len 個で
//   y = (16384 × x[c] + Σ h[j] × (x[c − (2j+1)] + x[c + (2j+1)]) + 16384) >> 15
//   を作る(係数の絶対値の合計 × 32767 × 32768 が int32 に入ることは make_dec_tables.py で確かめた)。
//   最後の len−1 フレームを次の分のために残す。tools/rate_check.py が同じ計算(PC で確かめる)
#pragma GCC optimize ("O2")
#include "decimate.h"
#include "dec_tables.h"
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_attr.h"

extern bool dspForcePsram;
extern uint32_t dspKeepInternal;

namespace dc {

static void coefInit();

static void* allocInternalFirst(size_t bytes) {
  bool roomy = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= bytes + dspKeepInternal && heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) >= bytes;
  void* p = (dspForcePsram || !roomy) ? nullptr : heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!p) p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p;
}

static bool stageInit(Stage& st, const int16_t* h, int half) {
  st.h = h;
  st.half = half;
  st.len = 4 * half - 1;
  if (!st.w) st.w = (int16_t*)allocInternalFirst(sizeof(int16_t) * 2 * (st.len - 1 + CHUNK));
  return st.w != nullptr;
}

bool init(State& s, int stages) {
  if (stages < 1 || stages > 2) return false;
  coefInit();
  if (s.stages == stages && s.a.w && (stages == 1 || (s.b.w && s.mid))) { reset(s); return true; }
  release(s);
  bool ok = stageInit(s.a, DEC_A, DEC_A_HALF);
  if (ok && stages == 2) {
    ok = stageInit(s.b, DEC_B, DEC_B_HALF);
    if (ok) s.mid = (int16_t*)allocInternalFirst(sizeof(int16_t) * 2 * (CHUNK / 2 + 1));
    ok = ok && s.mid;
  }
  if (!ok) { release(s); return false; }
  s.stages = stages;
  reset(s);
  return true;
}

void release(State& s) {
  heap_caps_free(s.a.w); s.a.w = nullptr;
  heap_caps_free(s.b.w); s.b.w = nullptr;
  heap_caps_free(s.mid); s.mid = nullptr;
  s.stages = 0;
}

bool internalNow(const State& s) { return s.a.w && esp_ptr_internal(s.a.w); }

static void stageReset(Stage& st) {
  if (st.w) memset(st.w, 0, sizeof(int16_t) * 2 * (st.len - 1));
  st.skip = false;
}

void reset(State& s) {
  stageReset(s.a);
  stageReset(s.b);
}

static inline int16_t clip16(int32_t v) {
  return v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
}

// 係数を内蔵 RAM に int32 で写しておく(フラッシュの int16 を毎回読むより速い)
static DRAM_ATTR int32_t hA[DEC_A_HALF], hB[DEC_B_HALF];
static bool hReady = false;

static void coefInit() {
  if (hReady) return;
  for (int k = 0; k < DEC_A_HALF; k++) hA[k] = DEC_A[k];
  for (int k = 0; k < DEC_B_HALF; k++) hB[k] = DEC_B[k];
  hReady = true;
}

// n <= CHUNK
//   1フレーム(左右)を uint32 で 1回に読む。下の 16bit が左、上が右。対になる 2フレームを足してから掛ける(計算は前と同じ)
static size_t stageRun(Stage& st, const int16_t* in, size_t n, int16_t* out) {
  const int keep = st.len - 1, c = keep / 2, half = st.half;
  const int32_t* __restrict h = st.h == DEC_A ? hA : hB;
  memcpy(st.w + 2 * keep, in, n * 4);
  const uint32_t* __restrict w = (const uint32_t*)st.w;
  uint32_t* __restrict o32 = (uint32_t*)out;
  size_t j = st.skip ? 1 : 0;          // skip なら最初の 1つは出さない
  size_t o = 0;
  for (; j < n; j += 2) {
    const uint32_t* x = w + j + c;
    uint32_t v = x[0];
    int32_t l = 16384 + 16384 * (int32_t)(int16_t)v;
    int32_t r = 16384 + 16384 * ((int32_t)v >> 16);
    for (int k = 0; k < half; k += 2) {
      const int m0 = 2 * k + 1;
      uint32_t a0 = x[-m0], b0 = x[m0];
      int32_t h0 = h[k];
      l += h0 * ((int32_t)(int16_t)a0 + (int32_t)(int16_t)b0);
      r += h0 * (((int32_t)a0 >> 16) + ((int32_t)b0 >> 16));
      if (k + 1 < half) {
        const int m1 = m0 + 2;
        uint32_t a1 = x[-m1], b1 = x[m1];
        int32_t h1 = h[k + 1];
        l += h1 * ((int32_t)(int16_t)a1 + (int32_t)(int16_t)b1);
        r += h1 * (((int32_t)a1 >> 16) + ((int32_t)b1 >> 16));
      }
    }
    o32[o++] = (uint16_t)clip16(l >> 15) | ((uint32_t)(uint16_t)clip16(r >> 15) << 16);
  }
  st.skip = (n & 1) ? !st.skip : st.skip;   // 出した数で次の頭が出すか決まる
  memmove(st.w, st.w + 2 * n, sizeof(int16_t) * 2 * keep);
  return o;
}

size_t process(State& s, const int16_t* in, size_t n, int16_t* out) {
  if (s.stages == 0 || !s.a.w) return 0;
  size_t o = 0;
  while (n > 0) {
    size_t k = n < CHUNK ? n : CHUNK;
    if (s.stages == 2) {
      size_t m = stageRun(s.b, in, k, s.mid);
      o += stageRun(s.a, s.mid, m, out + 2 * o);
    } else {
      o += stageRun(s.a, in, k, out + 2 * o);
    }
    in += 2 * k;
    n -= k;
  }
  return o;
}

}
