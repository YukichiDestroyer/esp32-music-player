// step63: FLAC のデコーダーとタグ読み
// 動作確認済み(2026-11-22 実機)
#pragma GCC optimize ("O2")
// step116: 予測の残りを読みながら予測を足す(residual → applyPred。未検証、計算は前と同じ)
#include "flac.h"
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include "esp_heap_caps.h"

namespace fl {

// ---------------- 頭の情報 ----------------

static uint32_t be24(const uint8_t* p) { return ((uint32_t)p[0] << 16) | (p[1] << 8) | p[2]; }
static uint32_t le32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint32_t be32(const uint8_t* p) { return ((uint32_t)p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3]; }

// "fLaC" の位置(頭に ID3v2 が付いたファイルも読む)。無ければ false
static bool findMagic(tg::ReadAt rd, void* ctx, uint32_t size, uint32_t* at) {
  uint8_t h[10];
  if (rd(ctx, 0, h, 10) != 10) return false;
  uint32_t p = 0;
  if (!memcmp(h, "ID3", 3)) {
    p = 10 + (((uint32_t)(h[6] & 0x7F) << 21) | ((uint32_t)(h[7] & 0x7F) << 14) | ((uint32_t)(h[8] & 0x7F) << 7) | (h[9] & 0x7F));
    if (h[5] & 0x10) p += 10;
    if (p + 4 > size || rd(ctx, p, h, 4) != 4) return false;
  }
  if (memcmp(h, "fLaC", 4)) return false;
  *at = p;
  return true;
}

bool parseInfo(tg::ReadAt rd, void* ctx, uint32_t size, StreamInfo* out, uint8_t* work) {
  memset(out, 0, sizeof(*out));
  uint32_t p;
  if (!findMagic(rd, ctx, size, &p)) return false;
  p += 4;
  bool got = false;
  for (int guard = 0; guard < 256; guard++) {
    uint8_t h[4];
    if (p + 4 > size || rd(ctx, p, h, 4) != 4) return false;
    int type = h[0] & 0x7F;
    uint32_t len = be24(h + 1);
    if (type == 127 || len > size - p - 4) return false;
    if (type == 0) {
      if (len < 34 || rd(ctx, p + 4, work, 34) != 34) return false;
      out->minBlock = (work[0] << 8) | work[1];
      out->maxBlock = (work[2] << 8) | work[3];
      out->rate = ((uint32_t)work[10] << 12) | (work[11] << 4) | (work[12] >> 4);
      out->channels = ((work[12] >> 1) & 7) + 1;
      out->bits = (((work[12] & 1) << 4) | (work[13] >> 4)) + 1;
      out->total = ((uint64_t)(work[13] & 0x0F) << 32) | be32(work + 14);
      memcpy(out->md5, work + 18, 16);
      got = true;
    }
    p += 4 + len;
    if (h[0] & 0x80) break;
  }
  out->audioStart = p;
  return got && p < size;
}

// ---------------- ビットの読み出し ----------------

bool Decoder::begin() {
  if (in) return true;
  in = (uint8_t*)heap_caps_malloc(IN_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  chBuf[0] = (int32_t*)heap_caps_malloc(MAX_BLOCK * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  chBuf[1] = (int32_t*)heap_caps_malloc(MAX_BLOCK * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (in && chBuf[0] && chBuf[1]) return true;
  end();
  return false;
}

void Decoder::end() {
  heap_caps_free(in);
  heap_caps_free(chBuf[0]);
  heap_caps_free(chBuf[1]);
  heap_caps_free(extra);               // step164
  extra = nullptr;
  extraN = 0;
  in = nullptr;
  chBuf[0] = chBuf[1] = nullptr;
}

bool Decoder::open(tg::ReadAt r, void* c, uint32_t size, const StreamInfo& info) {
  if (!in || info.channels < 1 || info.channels > MAX_CH) return false;
  // step164: 3ch 目からの分。前の曲と同じ大きさなら使い回す
  uint32_t need = info.channels > 2 ? (info.channels - 2) * (info.maxBlock < (uint32_t)MAX_BLOCK ? info.maxBlock : (uint32_t)MAX_BLOCK) : 0;
  if (need != extraN) {
    heap_caps_free(extra);
    extraN = 0;
    extra = need ? (int32_t*)heap_caps_malloc(need * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : nullptr;
    if (need && !extra) return false;
    extraN = need;
  }
  for (int c = 2; c < MAX_CH; c++) chBuf[c] = c < info.channels ? extra + (c - 2) * (need / (info.channels - 2)) : nullptr;
  rd = r;
  ctx = c;
  fileSize = size;
  si = info;
  errors = 0;
  skipCh = 0;
  rewind();
  return true;
}

void Decoder::rewind() { setPos(si.audioStart); curSample = 0; }

void Decoder::setPos(uint32_t p) {
  filePos = p;
  ip = il = 0;
  acc = 0;
  nb = 0;
  pad = 0;
}

// 読み終わった位置(終わりを越えて足したゼロも数える)
uint32_t Decoder::bytePos() const { return filePos + pad - (il - ip) - nb / 8; }

bool Decoder::refill() {
  if (filePos >= fileSize) return false;
  uint32_t want = fileSize - filePos;
  uint32_t most = IN_BYTES - (filePos & 511);   // step164: 終わりを SD の 512 バイトの区切りにそろえる(次から半端な読み方をしない)
  if (want > most) want = most;
  int n = rd(ctx, filePos, in, (int)want);
  if (n <= 0) return false;
  filePos += n;
  ip = 0;
  il = n;
  return true;
}

inline void Decoder::fill() {
  while (nb <= 24) {
    uint32_t b = 0;
    if (ip < il || refill()) b = in[ip++];
    else pad++;
    acc |= b << (24 - nb);
    nb += 8;
  }
}

inline uint32_t Decoder::getU(int n) {
  if (n == 0) return 0;
  if (n > 24) {
    uint32_t hi = getU(n - 16);
    return (hi << 16) | getU(16);
  }
  if (nb < n) fill();
  uint32_t v = acc >> (32 - n);
  acc <<= n;
  nb -= n;
  return v;
}

inline int32_t Decoder::getS(int n) {
  if (n == 0) return 0;
  uint32_t v = getU(n);
  if (n == 32) return (int32_t)v;
  return ((int32_t)(v << (32 - n))) >> (32 - n);
}

// 1 が出るまでの 0 の数
inline bool Decoder::unary(uint32_t* q) {
  uint32_t c = 0;
  for (;;) {
    if (nb < 25) fill();
    if (acc) {
      int z = __builtin_clz(acc);
      acc = z == 31 ? 0 : acc << (z + 1);
      nb -= z + 1;
      *q = c + z;
      return true;
    }
    c += nb;
    acc = 0;
    nb = 0;
    if (c > (1u << 24) || atEnd()) return false;
  }
}

void Decoder::align() {
  int k = nb & 7;
  if (k) { acc <<= k; nb -= k; }
}

// ---------------- フレーム ----------------

static uint8_t crc8(const uint8_t* p, int n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// 同期(0xFF, b1)の次から読む
bool Decoder::readHeader(uint8_t b1) {
  uint8_t h[18];
  int n = 0;
  h[n++] = 0xFF;
  h[n++] = b1;
  h[n++] = (uint8_t)getU(8);
  h[n++] = (uint8_t)getU(8);
  int bsCode = h[2] >> 4, rCode = h[2] & 15, chCode = h[3] >> 4, szCode = (h[3] >> 1) & 7;
  if (bsCode == 0 || rCode == 15 || chCode > 10 || szCode == 3 || (h[3] & 1)) return false;

  // UTF-8 のような形の番号(最大 7 バイト)
  uint8_t u = (uint8_t)getU(8);
  h[n++] = u;
  uint64_t num;
  int extra;
  if (!(u & 0x80)) { num = u; extra = 0; }
  else if ((u & 0xE0) == 0xC0) { num = u & 0x1F; extra = 1; }
  else if ((u & 0xF0) == 0xE0) { num = u & 0x0F; extra = 2; }
  else if ((u & 0xF8) == 0xF0) { num = u & 0x07; extra = 3; }
  else if ((u & 0xFC) == 0xF8) { num = u & 0x03; extra = 4; }
  else if ((u & 0xFE) == 0xFC) { num = u & 0x01; extra = 5; }
  else if (u == 0xFE) { num = 0; extra = 6; }
  else return false;
  for (int i = 0; i < extra; i++) {
    uint8_t c = (uint8_t)getU(8);
    if ((c & 0xC0) != 0x80) return false;
    h[n++] = c;
    num = (num << 6) | (c & 0x3F);
  }

  uint32_t block;
  if (bsCode == 1) block = 192;
  else if (bsCode <= 5) block = 576u << (bsCode - 2);
  else if (bsCode == 6) { uint8_t a = (uint8_t)getU(8); h[n++] = a; block = a + 1u; }
  else if (bsCode == 7) {
    uint8_t a = (uint8_t)getU(8), b = (uint8_t)getU(8);
    h[n++] = a; h[n++] = b;
    block = ((uint32_t)a << 8 | b) + 1;
  } else block = 256u << (bsCode - 8);

  uint32_t rate = si.rate;
  static const uint32_t RATES[12] = { 0, 88200, 176400, 192000, 8000, 16000, 22050, 24000, 32000, 44100, 48000, 96000 };
  if (rCode >= 1 && rCode <= 11) rate = RATES[rCode];
  else if (rCode == 12) { uint8_t a = (uint8_t)getU(8); h[n++] = a; rate = a * 1000u; }
  else if (rCode >= 13) {
    uint8_t a = (uint8_t)getU(8), b = (uint8_t)getU(8);
    h[n++] = a; h[n++] = b;
    rate = ((uint32_t)a << 8 | b) * (rCode == 14 ? 10 : 1);
  }
  uint8_t c = (uint8_t)getU(8);
  if (crc8(h, n) != c) return false;

  static const uint8_t SIZES[8] = { 0, 8, 12, 0, 16, 20, 24, 32 };
  int bits = szCode ? SIZES[szCode] : si.bits;
  int chans = chCode <= 7 ? chCode + 1 : 2;
  if (rate != si.rate || bits != si.bits || chans != si.channels || block > (uint32_t)MAX_BLOCK || block == 0) return false;
  if (chans > 2 && block > extraN / (chans - 2)) return false;   // step164

  hBlock = block;
  hChan = chCode;
  hSample = (b1 & 1) ? num : num * si.maxBlock;   // 固定ブロックは番号 × 大きさ
  if (si.total && hSample >= si.total) return false;
  return true;
}

bool Decoder::findFrame(uint32_t* start) {
  align();
  uint32_t prev = 0;
  for (;;) {
    if (atEnd()) return false;
    uint32_t b = getU(8);
    if (prev == 0xFF && (b == 0xF8 || b == 0xF9)) {
      uint32_t at = bytePos() - 2;
      if (readHeader((uint8_t)b)) { *start = at; return true; }
      setPos(at + 1);                  // 偶然の並びだった: 1 バイト先から探し直す
      prev = 0;
      continue;
    }
    prev = b;
  }
}

bool Decoder::residual(int32_t* x, int n, int order) {
  int method = getU(2);
  if (method > 1) return false;
  int pBits = method ? 5 : 4, esc = method ? 31 : 15;
  int po = getU(4);
  int parts = 1 << po;
  int each = n >> po;
  if ((each << po) != n || each < order) return false;
  int i = order;
  for (int p = 0; p < parts; p++) {
    int end = (p + 1) * each;
    int k = getU(pBits);
    int raw = k == esc ? getU(5) : 0;
    while (i < end) {                  // step116: RB 個ずつ rb に読んで、すぐ予測を足す
      int cnt = end - i < RB ? end - i : RB;
      int32_t* r = rb;
      if (k == esc) {
        for (int c = 0; c < cnt; c++) r[c] = getS(raw);
      } else if (k == 0) {
        for (int c = 0; c < cnt; c++) {
          uint32_t q;
          if (!unary(&q)) return false;
          r[c] = (int32_t)(q >> 1) ^ -(int32_t)(q & 1);
        }
      } else {
        for (int c = 0; c < cnt; c++) {
          uint32_t q;
          if (!unary(&q)) return false;
          uint32_t u = (q << k) | getU(k);
          r[c] = (int32_t)(u >> 1) ^ -(int32_t)(u & 1);
        }
      }
      if (!noPred) applyPred(x, i, cnt);
      i += cnt;
    }
  }
  return true;
}

// step116: rb の cnt 個に予測を足して x[i0..] に書く(前は x に残りを書いてから、もう 1回 x を回して足していた。計算は同じ)
void Decoder::applyPred(int32_t* x, int i0, int cnt) {
  const int32_t* __restrict r = rb;
  int32_t* __restrict p = x + i0;
  switch (pk) {
    case 0:
      for (int c = 0; c < cnt; c++) p[c] = r[c];
      break;
    case 1: {
      int32_t a = p[-1];
      for (int c = 0; c < cnt; c++) { a += r[c]; p[c] = a; }
      break;
    }
    case 2: {
      int32_t a = p[-1], b = p[-2];
      for (int c = 0; c < cnt; c++) { int32_t v = r[c] + 2 * a - b; p[c] = v; b = a; a = v; }
      break;
    }
    case 3: {
      int32_t a = p[-1], b = p[-2], d = p[-3];
      for (int c = 0; c < cnt; c++) { int32_t v = r[c] + 3 * (a - b) + d; p[c] = v; d = b; b = a; a = v; }
      break;
    }
    case 4: {
      int32_t a = p[-1], b = p[-2], d = p[-3], e = p[-4];
      for (int c = 0; c < cnt; c++) { int32_t v = r[c] + 4 * (a + d) - 6 * b - e; p[c] = v; e = d; d = b; b = a; a = v; }
      break;
    }
    case 5: {
      int32_t co[32];
      const int order = pOrder, shift = pShift;
      for (int j = 0; j < order; j++) co[j] = pCo[j];
      for (int c = 0; c < cnt; c++) {
        int32_t s = 0;
        const int32_t* h = p + c - 1;
        for (int j = 0; j < order; j++) s += co[j] * h[-j];
        p[c] = r[c] + (s >> shift);
      }
      break;
    }
    default: {
      int32_t co[32];
      const int order = pOrder, shift = pShift;
      for (int j = 0; j < order; j++) co[j] = pCo[j];
      for (int c = 0; c < cnt; c++) {
        int64_t s = 0;
        const int32_t* h = p + c - 1;
        for (int j = 0; j < order; j++) s += (int64_t)co[j] * h[-j];
        p[c] = r[c] + (int32_t)(s >> shift);
      }
      break;
    }
  }
}

bool Decoder::subframe(int32_t* x, int n, int bps) {
  if (getU(1)) return false;
  int type = getU(6);
  int wasted = 0;
  if (getU(1)) {
    uint32_t q;
    if (!unary(&q) || q + 1 >= (uint32_t)bps) return false;
    wasted = q + 1;
    bps -= wasted;
  }
  if (type == 0) {
    int32_t v = getS(bps);
    for (int i = 0; i < n; i++) x[i] = v;
  } else if (type == 1) {
    for (int i = 0; i < n; i++) x[i] = getS(bps);
  } else if (type >= 8 && type <= 12) {
    int order = type - 8;
    if (order > n) return false;
    for (int i = 0; i < order; i++) x[i] = getS(bps);
    pk = (uint8_t)order;               // step116: 足すのは residual の中(applyPred)
    if (!residual(x, n, order)) return false;
  } else if (type >= 32) {
    int order = (type & 31) + 1;
    if (order > n) return false;
    for (int i = 0; i < order; i++) x[i] = getS(bps);
    int prec = getU(4) + 1;
    if (prec == 16) return false;
    int shift = getS(5);
    if (shift < 0) return false;
    int32_t co[32];
    for (int i = 0; i < order; i++) co[i] = getS(prec);
    int ordBits = 32 - __builtin_clz((uint32_t)order);
    // 32 ビットで足りる(16bit の曲はほとんどこちら)なら 5、足りなければ 64 ビットで 6。足すのは residual の中(applyPred)
    pk = bps + prec + ordBits <= 32 ? 5 : 6;
    pOrder = (uint8_t)order;
    pShift = (int8_t)shift;
    for (int i = 0; i < order; i++) pCo[i] = co[i];
    if (!residual(x, n, order)) return false;
  } else {
    return false;
  }
  if (wasted) for (int i = 0; i < n; i++) x[i] = (int32_t)((uint32_t)x[i] << wasted);
  return true;
}

bool Decoder::decodeFrame() {
  int n = hBlock, bps = si.bits;
  int32_t* a = chBuf[0];
  int32_t* b = chBuf[1];
  if (hChan <= 1) {
    if (!subframe(a, n, bps)) return false;
    if (hChan == 1 && !subframe(b, n, bps)) return false;
  } else if (hChan == 8) {             // 左 / 差
    if (!subframe(a, n, bps) || !subframe(b, n, bps + 1)) return false;
    for (int i = 0; i < n; i++) b[i] = a[i] - b[i];
  } else if (hChan == 9) {             // 差 / 右
    if (!subframe(a, n, bps + 1) || !subframe(b, n, bps)) return false;
    for (int i = 0; i < n; i++) a[i] += b[i];
  } else if (hChan == 10) {            // 中 / 差
    if (!subframe(a, n, bps) || !subframe(b, n, bps + 1)) return false;
    for (int i = 0; i < n; i++) {
      int32_t s = b[i];
      int32_t m = (int32_t)((uint32_t)a[i] << 1) | (s & 1);
      a[i] = (m + s) >> 1;
      b[i] = (m - s) >> 1;
    }
  } else if (hChan < MAX_CH) {         // step164: 3〜8ch は、どのチャンネルもそのまま入っている
    for (int c = 0; c <= hChan; c++) {
      noPred = skipCh >> c & 1;
      bool ok = subframe(chBuf[c], n, bps);
      noPred = false;
      if (!ok) return false;
    }
  } else {
    return false;
  }
  align();
  getU(16);                            // CRC-16(確かめは MD5 の試験でする)
  return true;
}

int Decoder::next() {
  for (int tries = 0; tries < 64; tries++) {
    uint32_t start;
    if (!findFrame(&start)) return 0;
    if (decodeFrame() && bytePos() <= fileSize) {
      curSample = hSample;
      return (int)hBlock;
    }
    errors++;
    setPos(start + 1);
  }
  return -1;
}

bool Decoder::seek(uint64_t target, uint32_t* skip) {
  *skip = 0;
  if (si.total == 0 || target >= si.total) return false;
  uint32_t lo = si.audioStart, hi = fileSize;
  uint64_t loS = 0, hiS = si.total;
  // step166: 割合の見当だけだと、静かな所と大きな所の差が大きい曲で片側からしか近づかず、16回で終わって
  //   曲の頭から全部デコードして捨てていた(何十秒も無音)。範囲が半分にならなかったら、次は真ん中を見る
  bool half = false;
  for (int it = 0; it < 40 && hi > lo + 64 && hiS > loS; it++) {
    uint32_t width = hi - lo;
    uint32_t guess = lo + (half ? width / 2 : (uint32_t)((uint64_t)width * (target - loS) / (hiS - loS)));
    if (guess >= hi) guess = hi - 1;
    setPos(guess);
    uint32_t at;
    if (!findFrame(&at) || at >= hi) {  // この先に頭が無い: 上の範囲を縮める
      if (guess <= lo) break;
      hi = guess;
      half = !half && hi - lo > width / 2;
      continue;
    }
    uint64_t s = hSample;
    if (s <= target && target < s + hBlock) {
      setPos(at);
      *skip = (uint32_t)(target - s);
      return true;
    }
    if (s > target) { hi = at; hiS = s; }
    else { lo = at; loS = s; if (at == guess) { lo = at; } if (hi - at < 8192) break; }
    half = !half && hi - lo > width / 2;
  }
  // 残りは lo のフレームから順にデコードして捨てる
  setPos(lo);
  uint32_t at;
  if (!findFrame(&at)) { rewind(); return false; }
  uint64_t s = hSample;
  setPos(at);
  if (s > target) { rewind(); s = 0; }
  uint64_t d = target - s;
  *skip = d > 0xFFFFFFFFULL ? 0xFFFFFFFFUL : (uint32_t)d;
  return true;
}

// ---------------- タグ ----------------

// メタデータのブロックを順に見る。fn が false を返したら終わり
template <typename F>
static void eachBlock(tg::ReadAt rd, void* ctx, uint32_t size, F fn) {
  uint32_t p;
  if (!findMagic(rd, ctx, size, &p)) return;
  p += 4;
  for (int guard = 0; guard < 256; guard++) {
    uint8_t h[4];
    if (p + 4 > size || rd(ctx, p, h, 4) != 4) return;
    uint32_t len = be24(h + 1);
    if ((h[0] & 0x7F) == 127 || len > size - p - 4) return;
    if (!fn(h[0] & 0x7F, p + 4, len)) return;
    p += 4 + len;
    if (h[0] & 0x80) return;
  }
}

// Vorbis コメントを 1つずつ work に読んで fn(名前, 値, 値の長さ) を呼ぶ
template <typename F>
static void eachComment(tg::ReadAt rd, void* ctx, uint32_t size, uint8_t* work, F fn) {
  eachBlock(rd, ctx, size, [&](int type, uint32_t at, uint32_t len) {
    if (type != 4) return true;
    uint32_t end = at + len, p = at;
    uint8_t b[4];
    if (p + 4 > end || rd(ctx, p, b, 4) != 4) return false;
    uint32_t vl = le32(b);
    if (vl > len - 4) return false;
    p += 4 + vl;
    if (p + 4 > end || rd(ctx, p, b, 4) != 4) return false;
    uint32_t cnt = le32(b);
    p += 4;
    for (uint32_t i = 0; i < cnt && i < 512; i++) {
      if (p + 4 > end || rd(ctx, p, b, 4) != 4) return false;
      uint32_t cl = le32(b);
      p += 4;
      if (cl > end - p) return false;
      int n = cl < (uint32_t)tg::WORK_BYTES - 1 ? (int)cl : tg::WORK_BYTES - 1;
      if (rd(ctx, p, work, n) == n) {
        work[n] = 0;
        char* eq = (char*)memchr(work, '=', n);
        if (eq) {
          *eq = 0;
          fn((const char*)work, (const char*)eq + 1, n - (int)((uint8_t*)eq + 1 - work));
        }
      }
      p += cl;
    }
    return false;
  });
}

static bool sameName(const char* a, const char* b) { return strcasecmp(a, b) == 0; }

bool readTags(tg::ReadAt rd, void* ctx, uint32_t size, tg::Info* out, uint8_t* work) {
  memset(out, 0, sizeof(*out));
  bool any = false;
  auto text = [&](char* to, const char* v, int n) {
    if (to[0]) return;                 // 同じ名前が 2つあれば最初のもの
    tg::decodeText(3, (const uint8_t*)v, n, to, tg::TEXT_MAX);
    if (to[0]) any = true;
  };
  eachComment(rd, ctx, size, work, [&](const char* k, const char* v, int n) {
    if (sameName(k, "TITLE")) text(out->title, v, n);
    else if (sameName(k, "ARTIST")) text(out->artist, v, n);
    else if (sameName(k, "ALBUM")) text(out->album, v, n);
    else if (sameName(k, "ALBUMARTIST") || sameName(k, "ALBUM ARTIST")) text(out->albumArtist, v, n);
    else if (sameName(k, "TRACKNUMBER")) { if (!out->track) { out->track = (uint16_t)atoi(v); if (out->track) any = true; } }
    else if (sameName(k, "DISCNUMBER")) { if (!out->disc) { out->disc = (uint16_t)atoi(v); if (out->disc) any = true; } }
  });
  return any;
}

void readGain(tg::ReadAt rd, void* ctx, uint32_t size, tg::Gain* out, uint8_t* work) {
  memset(out, 0, sizeof(*out));
  eachComment(rd, ctx, size, work, [&](const char* k, const char* v, int) {
    if (sameName(k, "REPLAYGAIN_TRACK_GAIN")) { out->track = (float)atof(v); out->hasTrack = true; }
    else if (sameName(k, "REPLAYGAIN_ALBUM_GAIN")) { out->album = (float)atof(v); out->hasAlbum = true; }
    else if (sameName(k, "REPLAYGAIN_TRACK_PEAK")) out->trackPeak = (float)atof(v);
    else if (sameName(k, "REPLAYGAIN_ALBUM_PEAK")) out->albumPeak = (float)atof(v);
  });
}

bool findArt(tg::ReadAt rd, void* ctx, uint32_t size, uint32_t* off, uint32_t* len, uint8_t* work) {
  bool have = false, front = false;
  eachBlock(rd, ctx, size, [&](int type, uint32_t at, uint32_t blen) {
    if (type != 6 || blen < 32) return true;
    uint32_t end = at + blen, p = at;
    if (rd(ctx, p, work, 8) != 8) return true;
    uint32_t kind = be32(work), mime = be32(work + 4);
    if (mime > blen - 8) return true;
    p += 8 + mime;
    if (p + 4 > end || rd(ctx, p, work, 4) != 4) return true;
    uint32_t desc = be32(work);
    if (desc > end - p - 4) return true;
    p += 4 + desc;
    if (p + 20 > end || rd(ctx, p + 16, work, 4) != 4) return true;
    uint32_t dl = be32(work);
    p += 20;
    if (dl < 4 || dl > end - p || rd(ctx, p, work, 4) != 4) return true;
    bool jpeg = work[0] == 0xFF && work[1] == 0xD8 && work[2] == 0xFF;
    bool png = work[0] == 0x89 && work[1] == 'P' && work[2] == 'N' && work[3] == 'G';   // step113
    if (!jpeg && !png) return true;
    if (!have || (kind == 3 && !front)) {
      *off = p;
      *len = dl;
      have = true;
      front = kind == 3;
    }
    return !front;
  });
  return have;
}

}  // namespace fl
