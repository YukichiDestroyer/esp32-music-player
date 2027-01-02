// step105: MP3 デコーダの作業用を内蔵 RAM ⇔ PSRAM で動かす(mp3mem.h の説明)
#include "mp3mem.h"
#include <string.h>
#include <stdlib.h>
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
extern "C" {
#include "libhelix-mp3/coder.h"   // MP3DecInfo と各塊の形(ライブラリの中のヘッダ)
}

namespace mm {

static const char* NAMES[PARTS] = { "合成(Subband)", "IMDCT", "Huffman", "本体(mainBuf)", "逆量子化", "スケール", "サイド", "ヘッダ" };
const char* partName(int i) { return (i >= 0 && i < PARTS) ? NAMES[i] : "?"; }

static size_t partSize(int i) {
  switch (i) {
    case 0: return sizeof(SubbandInfo);
    case 1: return sizeof(IMDCTInfo);
    case 2: return sizeof(HuffmanInfo);
    case 3: return sizeof(MP3DecInfo);
    case 4: return sizeof(DequantInfo);
    case 5: return sizeof(ScaleFactorInfo);
    case 6: return sizeof(SideInfo);
    default: return sizeof(FrameHeader);
  }
}

// MP3DecInfo の中の、i 番目の塊を指すポインタの場所(3 = MP3DecInfo 自身なので nullptr)
static void** partSlot(MP3DecInfo* d, int i) {
  switch (i) {
    case 0: return &d->SubbandInfoPS;
    case 1: return &d->IMDCTInfoPS;
    case 2: return &d->HuffmanInfoPS;
    case 4: return &d->DequantInfoPS;
    case 5: return &d->ScaleFactorInfoPS;
    case 6: return &d->SideInfoPS;
    case 7: return &d->FrameHeaderPS;
    default: return nullptr;
  }
}

// p(大きさ n)を、望む所へ写す。写せなければ p のまま
static void* relocate(void* p, size_t n, bool toInternal, uint32_t keep) {
  if (!p) return p;
  bool inInternal = esp_ptr_internal(p);
  if (inInternal == toInternal) return p;
  void* q = nullptr;
  if (toInternal) {
    if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= n + keep && heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) >= n)
      q = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  } else {
    q = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!q) return p;
  memcpy(q, p, n);
  free(p);
  return q;
}

static void* moveMask(void* dec, uint32_t mask, bool toInternal, uint32_t keep) {
  MP3DecInfo* d = (MP3DecInfo*)dec;
  if (!d) return dec;
  for (int i = 0; i < PARTS; i++) {
    if (!(mask >> i & 1)) continue;    // step178
    if (i == 3) {
      d = (MP3DecInfo*)relocate(d, sizeof(MP3DecInfo), toInternal, keep);   // 中のポインタも一緒に写る
    } else {
      void** s = partSlot(d, i);
      *s = relocate(*s, partSize(i), toInternal, keep);
    }
  }
  return d;
}

void* move(void* dec, bool toInternal, uint32_t keep) { return moveMask(dec, 0xFFFFFFFFu, toInternal, keep); }

// step178
void* moveBack(void* dec, uint32_t mask, uint32_t keep) { return moveMask(dec, mask, true, keep); }
uint32_t internalMask(void* dec) {
  MP3DecInfo* d = (MP3DecInfo*)dec;
  if (!d) return 0;
  uint32_t m = 0;
  for (int i = 0; i < PARTS; i++) {
    void* p = (i == 3) ? (void*)d : *partSlot(d, i);
    if (p && esp_ptr_internal(p)) m |= 1u << i;
  }
  return m;
}

uint32_t internalBytes(void* dec) {
  MP3DecInfo* d = (MP3DecInfo*)dec;
  if (!d) return 0;
  uint32_t n = 0;
  for (int i = 0; i < PARTS; i++) {
    void* p = (i == 3) ? (void*)d : *partSlot(d, i);
    if (p && esp_ptr_internal(p)) n += partSize(i);
  }
  return n;
}

uint32_t totalBytes() {
  uint32_t n = 0;
  for (int i = 0; i < PARTS; i++) n += partSize(i);
  return n;
}

}
