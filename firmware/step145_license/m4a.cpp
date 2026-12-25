// step97: M4A(MP4 の入れ物に入った AAC)を読む。説明は m4a.h
// 動作確認済み(2026-12-09 実機。runner 0161〜0164。12-09 に parseHd の mdhd 版 0(24バイト)を直した)
// step108: stsd の alac(ALAC)も読み、Decoder で ALAC も戻す(openAlac・decodeAlac・nextAlac)。未検証
#include "m4a.h"
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include "esp_heap_caps.h"
#include "libhelix-aac/aacdec.h"

namespace m4a {

static uint16_t be16(const uint8_t* p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t be32(const uint8_t* p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }
static uint64_t be64(const uint8_t* p) { return ((uint64_t)be32(p) << 32) | be32(p + 4); }

// ---------------- 箱(atom)をたどる ----------------
struct Box {
  uint32_t start, body, end;
  char type[4];
};

// pos にある箱の頭を読む(limit を越える箱は壊れているとみなす)
static bool boxAt(tg::ReadAt rd, void* ctx, uint32_t pos, uint32_t limit, Box* b) {
  uint8_t h[16];
  if (pos >= limit || limit - pos < 8) return false;
  if (rd(ctx, pos, h, 8) != 8) return false;
  uint64_t sz = be32(h);
  uint32_t hl = 8;
  if (sz == 1) {                       // 64bit の大きさ
    if (limit - pos < 16 || rd(ctx, pos + 8, h + 8, 8) != 8) return false;
    sz = be64(h + 8);
    hl = 16;
  } else if (sz == 0) sz = limit - pos;   // ファイルの終わりまで
  if (sz < hl || sz > (uint64_t)(limit - pos)) return false;
  b->start = pos;
  b->body = pos + hl;
  b->end = pos + (uint32_t)sz;
  memcpy(b->type, h + 4, 4);
  return true;
}

static bool findBox(tg::ReadAt rd, void* ctx, uint32_t from, uint32_t limit, const char* type, Box* out) {
  Box b;
  for (uint32_t p = from; boxAt(rd, ctx, p, limit, &b); p = b.end)
    if (!memcmp(b.type, type, 4)) { *out = b; return true; }
  return false;
}

// 一番上から moov を探す。mdatFirst = moov より前に mdat があった
static bool findMoov(tg::ReadAt rd, void* ctx, uint32_t size, Box* moov, bool* mdatFirst) {
  Box b;
  bool mdat = false;
  for (uint32_t p = 0; boxAt(rd, ctx, p, size, &b); p = b.end) {
    if (!memcmp(b.type, "moov", 4)) { *moov = b; if (mdatFirst) *mdatFirst = mdat; return true; }
    if (!memcmp(b.type, "mdat", 4)) mdat = true;
  }
  return false;
}

// meta は普通 FullBox(4バイトの版)だが、QuickTime の形では無いことがある
static uint32_t metaChildren(tg::ReadAt rd, void* ctx, const Box& meta) {
  uint8_t h[8];
  if (meta.end - meta.body >= 8 && rd(ctx, meta.body, h, 8) == 8 && !memcmp(h + 4, "hdlr", 4)) return meta.body;
  return meta.body + 4;
}

// ---------------- ilst(タグ)をたどる ----------------
// 1つの data ごとに呼ぶ。name は ---- のときの名前(それ以外は空)。false を返したら止める
typedef bool (*ItemFn)(void* u, const char* item, const char* name, uint32_t dataType, uint32_t valPos, uint32_t valLen);

static bool walkIlst(tg::ReadAt rd, void* ctx, uint32_t size, ItemFn fn, void* u) {
  Box moov, udta, meta, ilst;
  if (!findMoov(rd, ctx, size, &moov, nullptr)) return false;
  if (!findBox(rd, ctx, moov.body, moov.end, "udta", &udta)) return false;
  if (!findBox(rd, ctx, udta.body, udta.end, "meta", &meta)) return false;
  if (!findBox(rd, ctx, metaChildren(rd, ctx, meta), meta.end, "ilst", &ilst)) return false;
  Box it;
  for (uint32_t p = ilst.body; boxAt(rd, ctx, p, ilst.end, &it); p = it.end) {
    char item[5];
    memcpy(item, it.type, 4);
    item[4] = 0;
    char name[64];
    name[0] = 0;
    bool isFree = !memcmp(it.type, "----", 4);
    Box d;
    for (uint32_t q = it.body; boxAt(rd, ctx, q, it.end, &d); q = d.end) {
      uint32_t n = d.end - d.body;
      if (isFree && !memcmp(d.type, "name", 4) && n > 4) {   // FullBox + 名前
        uint32_t k = n - 4 < sizeof(name) - 1 ? n - 4 : sizeof(name) - 1;
        if (rd(ctx, d.body + 4, (uint8_t*)name, (int)k) != (int)k) return true;
        name[k] = 0;
      } else if (!memcmp(d.type, "data", 4) && n >= 8) {
        uint8_t h[8];
        if (rd(ctx, d.body, h, 8) != 8) return true;
        if (!fn(u, item, name, be32(h) & 0xFFFFFF, d.body + 8, n - 8)) return true;
      }
    }
  }
  return true;
}

// ---------------- AudioSpecificConfig ----------------
static const uint32_t RATES[13] = { 96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350 };

struct Bits {
  const uint8_t* p;
  int n, pos;
  uint32_t get(int k) {
    uint32_t v = 0;
    while (k--) {
      int b = pos < n * 8 ? (p[pos >> 3] >> (7 - (pos & 7))) & 1 : 0;
      v = (v << 1) | b;
      pos++;
    }
    return v;
  }
};

static void parseAsc(const uint8_t* a, int n, Info* o) {
  Bits b = { a, n, 0 };
  uint32_t aot = b.get(5);
  if (aot == 31) aot = 32 + b.get(6);
  uint32_t fi = b.get(4);
  uint32_t rate = fi == 15 ? b.get(24) : fi < 13 ? RATES[fi] : 0;
  uint32_t ch = b.get(4);
  o->aot = (uint8_t)aot;
  o->coreAot = (uint8_t)aot;
  o->coreRate = rate;
  if (ch) o->channels = (uint8_t)ch;
  if (aot == 5 || aot == 29) {         // SBR・PS を明示: 出る周波数と中身の種類が続く
    uint32_t ef = b.get(4);
    o->extRate = ef == 15 ? b.get(24) : ef < 13 ? RATES[ef] : 0;
    uint32_t c = b.get(5);
    if (c == 31) c = 32 + b.get(6);
    o->coreAot = (uint8_t)c;
  }
}

// esds の中の記述子の長さ(7bit ずつ、最大4バイト)
static int descLen(const uint8_t* b, int n, int* p) {
  int len = 0;
  for (int i = 0; i < 4 && *p < n; i++) {
    uint8_t c = b[(*p)++];
    len = (len << 7) | (c & 0x7F);
    if (!(c & 0x80)) break;
  }
  return len;
}

static bool parseEsds(tg::ReadAt rd, void* ctx, const Box& esds, Info* o) {
  uint8_t b[128];
  int n = (int)(esds.end - esds.body);
  if (n > (int)sizeof(b)) n = sizeof(b);
  if (n < 8 || rd(ctx, esds.body, b, n) != n) return false;
  int p = 4;                           // FullBox の版
  if (b[p] == 0x03) {                  // ES_Descriptor
    p++;
    descLen(b, n, &p);
    p += 2;
    if (p >= n) return false;
    uint8_t fl = b[p++];
    if (fl & 0x80) p += 2;
    if (fl & 0x40) { if (p >= n) return false; p += 1 + b[p]; }
    if (fl & 0x20) p += 2;
  }
  if (p >= n || b[p] != 0x04) return false;   // DecoderConfigDescriptor
  p++;
  descLen(b, n, &p);
  if (p + 13 > n) return false;
  o->objType = b[p];
  p += 13;
  if (p >= n || b[p] != 0x05) return false;   // DecoderSpecificInfo = AudioSpecificConfig
  p++;
  int al = descLen(b, n, &p);
  if (al < 2 || p + al > n) return false;
  parseAsc(b + p, al, o);
  return true;
}

// mp4a の箱の中から esds を探す(QuickTime の形では wave の中)
static bool parseMp4a(tg::ReadAt rd, void* ctx, const Box& e, Info* o) {
  uint8_t h[28];
  if (e.end - e.body < 28 || rd(ctx, e.body, h, 28) != 28) return false;
  uint16_t ver = be16(h + 8);
  o->channels = (uint8_t)be16(h + 16);   // ASC に無いときの予備
  uint32_t kids = e.body + 28 + (ver == 1 ? 16 : ver == 2 ? 36 : 0);
  Box esds, wave;
  if (findBox(rd, ctx, kids, e.end, "esds", &esds)) return parseEsds(rd, ctx, esds, o);
  if (findBox(rd, ctx, kids, e.end, "wave", &wave) && findBox(rd, ctx, wave.body, wave.end, "esds", &esds)) return parseEsds(rd, ctx, esds, o);
  return false;
}

// step108: alac の箱の中の設定(ALACSpecificConfig 24 バイト。普通は FullBox の 4 バイトの後ろ)
static bool parseAlacBox(tg::ReadAt rd, void* ctx, const Box& b, Info* o) {
  uint8_t h[24];
  uint32_t len = b.end - b.body;
  uint32_t at = len >= 28 ? b.body + 4 : len == 24 ? b.body : 0;
  if (!at || rd(ctx, at, h, 24) != 24) return false;
  AlacConfig& c = o->alac;
  c.frameLength = be32(h);
  c.bitDepth = h[5];
  c.pb = h[6];
  c.mb = h[7];
  c.kb = h[8];
  c.numChannels = h[9];
  c.maxRun = be16(h + 10);
  c.maxFrameBytes = be32(h + 12);
  c.avgBitRate = be32(h + 16);
  c.sampleRate = be32(h + 20);
  o->codec = ALAC;
  o->channels = c.numChannels;
  o->coreRate = c.sampleRate;
  return true;
}

// step108: stsd の alac(中にもう 1つ alac の箱。QuickTime の形では wave の中)
static bool parseAlacEntry(tg::ReadAt rd, void* ctx, const Box& e, Info* o) {
  uint8_t h[28];
  if (e.end - e.body < 28 || rd(ctx, e.body, h, 28) != 28) return false;
  uint16_t ver = be16(h + 8);
  uint32_t kids = e.body + 28 + (ver == 1 ? 16 : ver == 2 ? 36 : 0);
  Box a, wave;
  if (findBox(rd, ctx, kids, e.end, "alac", &a)) return parseAlacBox(rd, ctx, a, o);
  if (findBox(rd, ctx, kids, e.end, "wave", &wave) && findBox(rd, ctx, wave.body, wave.end, "alac", &a)) return parseAlacBox(rd, ctx, a, o);
  return false;
}

const char* codecName(const Info& i) { return i.codec == ALAC ? "ALAC" : "AAC"; }

// mvhd・mdhd: 版 0 は 32bit、版 1 は 64bit
static bool parseHd(tg::ReadAt rd, void* ctx, const Box& b, uint32_t* scale, uint64_t* dur) {
  uint8_t h[32];
  // 0162 の実機: mdhd は版 0 だと中身 24 バイト(32 を求めていたので、どの M4A も開けなかった)。版 0 は 20、版 1 は 32 あればよい
  uint32_t len = b.end - b.body;
  if (len < 20 || rd(ctx, b.body, h, 1) != 1) return false;
  uint32_t need = h[0] == 1 ? 32 : 20;
  if (len < need || rd(ctx, b.body, h, (int)need) != (int)need) return false;
  if (h[0] == 1) { *scale = be32(h + 20); *dur = be64(h + 24); }
  else           { *scale = be32(h + 12); *dur = be32(h + 16); }
  return *scale != 0;
}

static void parseElst(tg::ReadAt rd, void* ctx, const Box& b, Info* o) {
  uint8_t h[20];
  if (b.end - b.body < 8 || rd(ctx, b.body, h, 8) != 8) return;
  bool v1 = h[0] == 1;
  uint32_t n = be32(h + 4);
  uint32_t es = v1 ? 20 : 12;
  for (uint32_t i = 0; i < n && i < 8; i++) {
    uint32_t pos = b.body + 8 + i * es;
    if (pos + es > b.end || rd(ctx, pos, h, (int)es) != (int)es) return;
    int64_t media = v1 ? (int64_t)be64(h + 8) : (int64_t)(int32_t)be32(h + 4);
    if (media < 0) continue;           // 空の編集(頭の無音)は見ない
    o->hasElst = true;
    o->elstMedia = media;
    o->elstDur = v1 ? be64(h) : be32(h);
    return;
  }
}

// trak が音で、mp4a(AAC)なら表の位置を読む
static bool parseTrak(tg::ReadAt rd, void* ctx, const Box& trak, Info* o) {
  Box mdia, hdlr, mdhd, minf, stbl, stsd, b;
  if (!findBox(rd, ctx, trak.body, trak.end, "mdia", &mdia)) return false;
  if (!findBox(rd, ctx, mdia.body, mdia.end, "hdlr", &hdlr)) return false;
  uint8_t h[16];
  if (hdlr.end - hdlr.body < 12 || rd(ctx, hdlr.body, h, 12) != 12 || memcmp(h + 8, "soun", 4)) return false;
  if (!findBox(rd, ctx, mdia.body, mdia.end, "mdhd", &mdhd) || !parseHd(rd, ctx, mdhd, &o->timescale, &o->duration)) return false;
  if (!findBox(rd, ctx, mdia.body, mdia.end, "minf", &minf)) return false;
  if (!findBox(rd, ctx, minf.body, minf.end, "stbl", &stbl)) return false;
  if (!findBox(rd, ctx, stbl.body, stbl.end, "stsd", &stsd)) return false;
  if (!boxAt(rd, ctx, stsd.body + 8, stsd.end, &b)) return false;   // 1つ目の中身
  if (!memcmp(b.type, "mp4a", 4)) { if (!parseMp4a(rd, ctx, b, o)) return false; }
  else if (!memcmp(b.type, "alac", 4)) { if (!parseAlacEntry(rd, ctx, b, o)) return false; }   // step108
  else return false;
  if (findBox(rd, ctx, stbl.body, stbl.end, "stsz", &b)) {
    if (b.end - b.body < 12 || rd(ctx, b.body, h, 12) != 12) return false;
    o->stszFixed = be32(h + 4);
    o->samples = be32(h + 8);
    o->stszPos = b.body + 12;
    if (!o->stszFixed && b.end - o->stszPos < (uint64_t)o->samples * 4) return false;
  } else return false;
  if (findBox(rd, ctx, stbl.body, stbl.end, "stco", &b)) o->co64 = false;
  else if (findBox(rd, ctx, stbl.body, stbl.end, "co64", &b)) o->co64 = true;
  else return false;
  if (b.end - b.body < 8 || rd(ctx, b.body, h, 8) != 8) return false;
  o->chunks = be32(h + 4);
  o->stcoPos = b.body + 8;
  if (b.end - o->stcoPos < (uint64_t)o->chunks * (o->co64 ? 8 : 4)) return false;
  if (!findBox(rd, ctx, stbl.body, stbl.end, "stsc", &b)) return false;
  if (b.end - b.body < 8 || rd(ctx, b.body, h, 8) != 8) return false;
  o->stscN = be32(h + 4);
  o->stscPos = b.body + 8;
  if (b.end - o->stscPos < (uint64_t)o->stscN * 12) return false;
  if (o->chunks) {
    if (o->co64) { if (rd(ctx, o->stcoPos, h, 8) == 8) o->audioStart = (uint32_t)be64(h); }
    else if (rd(ctx, o->stcoPos, h, 4) == 4) o->audioStart = be32(h);
  }
  Box edts, elst;
  if (findBox(rd, ctx, trak.body, trak.end, "edts", &edts) && findBox(rd, ctx, edts.body, edts.end, "elst", &elst)) parseElst(rd, ctx, elst, o);
  return true;
}

// 文字の値を読む(\0 で終える)
static int readText(tg::ReadAt rd, void* ctx, uint32_t pos, uint32_t len, char* buf, int max) {
  int n = len < (uint32_t)(max - 1) ? (int)len : max - 1;
  if (rd(ctx, pos, (uint8_t*)buf, n) != n) n = 0;
  buf[n] = 0;
  return n;
}

struct SmpbCtx { tg::ReadAt rd; void* ctx; Info* o; };
static bool smpbItem(void* u, const char* item, const char* name, uint32_t, uint32_t pos, uint32_t len) {
  SmpbCtx* c = (SmpbCtx*)u;
  if (strcmp(item, "----") || strcasecmp(name, "iTunSMPB")) return true;
  char t[128];
  readText(c->rd, c->ctx, pos, len, t, sizeof(t));
  // " 00000000 00000840 000001CA 00000000003A6BF6 ..." = 0・頭の詰め物・終わりの詰め物・本当の長さ
  uint64_t v[4] = { 0, 0, 0, 0 };
  char* p = t;
  for (int i = 0; i < 4; i++) {
    while (*p == ' ') p++;
    if (!*p) return false;
    char* e;
    v[i] = strtoull(p, &e, 16);
    if (e == p) return false;
    p = e;
  }
  if (v[3] == 0) return false;
  c->o->hasSmpb = true;
  c->o->smpbDelay = (uint32_t)v[1];
  c->o->smpbPad = (uint32_t)v[2];
  c->o->smpbLen = v[3];
  return false;
}

bool parseInfo(tg::ReadAt rd, void* ctx, uint32_t size, Info* o) {
  memset(o, 0, sizeof(*o));
  o->elstMedia = -1;
  Box moov, b;
  if (!findMoov(rd, ctx, size, &moov, &o->moovAfterMdat)) return false;
  uint64_t d;
  if (findBox(rd, ctx, moov.body, moov.end, "mvhd", &b)) parseHd(rd, ctx, b, &o->movieScale, &d);
  bool found = false;
  for (uint32_t p = moov.body; boxAt(rd, ctx, p, moov.end, &b); p = b.end) {
    if (memcmp(b.type, "trak", 4)) continue;
    Info t = *o;
    if (parseTrak(rd, ctx, b, &t)) { *o = t; found = true; break; }
  }
  if (!found) return false;
  SmpbCtx c = { rd, ctx, o };
  walkIlst(rd, ctx, size, smpbItem, &c);
  return true;
}

// ---------------- デコーダー ----------------
bool Decoder::begin() {
  if (!in) in = (uint8_t*)heap_caps_malloc(IN_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!out) out = (int16_t*)heap_caps_malloc(MAX_FRAMES * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!dec) dec = AACInitDecoder();
  return in && out && dec;
}

void Decoder::close() {
  heap_caps_free(sizes);
  heap_caps_free(chunkOff);
  heap_caps_free(stsc);
  sizes = nullptr;
  chunkOff = nullptr;
  stsc = nullptr;
  // step108: ALAC の場所も返す(曲を開くたびに取り直す)
  heap_caps_free(frame);
  heap_caps_free(aw.pred);
  heap_caps_free(aw.mixU);
  heap_caps_free(aw.mixV);
  heap_caps_free(aw.shift);
  heap_caps_free(apcm);
  frame = nullptr;
  aw = {};
  apcm = nullptr;
  isAlac = false;
  aLeft = 0;
}

void Decoder::end() {
  close();
  if (dec) AACFreeDecoder(dec);
  dec = nullptr;
  heap_caps_free(in);
  heap_caps_free(out);
  in = nullptr;
  out = nullptr;
}

// 表(4バイトか8バイトの数の並び)を in を通して読む
static bool readTable(tg::ReadAt rd, void* ctx, uint32_t pos, uint32_t count, int width, uint8_t* buf, int bufBytes,
                      bool (*put)(void* u, uint32_t i, uint64_t v), void* u) {
  uint32_t per = (uint32_t)(bufBytes / width);
  for (uint32_t i = 0; i < count;) {
    uint32_t k = count - i < per ? count - i : per;
    int bytes = (int)(k * width);
    if (rd(ctx, pos + i * width, buf, bytes) != bytes) return false;
    for (uint32_t j = 0; j < k; j++) {
      uint64_t v = width == 8 ? be64(buf + j * 8) : be32(buf + j * 4);
      if (!put(u, i + j, v)) return false;
    }
    i += k;
  }
  return true;
}

static bool putSize(void* u, uint32_t i, uint64_t v) {
  if (v == 0 || v > 0xFFFF) return false;
  ((uint16_t*)u)[i] = (uint16_t)v;
  return true;
}
static bool putOff(void* u, uint32_t i, uint64_t v) {
  if (v > 0xFFFFFFFFull) return false;
  ((uint32_t*)u)[i] = (uint32_t)v;
  return true;
}

const uint32_t MAX_SAMPLES = 300000;   // かたまりの数の上限(AAC-LC 44.1kHz で約 1時間56分。大きさの表は 2バイト × 数)

uint32_t Decoder::perChunk(uint32_t c) const {
  // stsc は firstChunk(1 から)の順。c を含む最後の組を探す
  uint32_t lo = 0, hi = si.stscN;
  while (hi - lo > 1) {
    uint32_t mid = (lo + hi) / 2;
    if (stsc[mid * 2] <= c + 1) lo = mid; else hi = mid;
  }
  return stsc[lo * 2 + 1];
}

bool Decoder::setAu(uint32_t target) {
  if (target >= si.samples) { au = si.samples; return false; }
  uint32_t s = 0, c = 0;
  for (; c < si.chunks; c++) {
    uint32_t n = perChunk(c);
    if (target < s + n) break;
    s += n;
  }
  if (c >= si.chunks) { au = si.samples; return false; }
  uint32_t pos = chunkOff[c];
  for (uint32_t i = s; i < target; i++) pos += auSize(i);
  au = target;
  chunk = c;
  inChunk = target - s;
  auPos = pos;
  return true;
}

bool Decoder::readAu(uint8_t** p, uint32_t len) {
  if (len == 0 || len > (uint32_t)IN_BYTES || auPos >= fileSize || len > fileSize - auPos) return false;
  if (!(inLen && auPos >= inPos && auPos + len <= inPos + inLen)) {
    uint32_t want = fileSize - auPos < (uint32_t)IN_BYTES ? fileSize - auPos : IN_BYTES;
    int got = rd(ctx, auPos, in, (int)want);
    inPos = auPos;
    inLen = got > 0 ? (uint32_t)got : 0;
    if (inLen < len) return false;
  }
  *p = in + (auPos - inPos);
  return true;
}

int Decoder::decodeOne() {
  if (au >= si.samples) return 0;
  uint32_t len = auSize(au);
  uint8_t* p = nullptr;
  bool ok = readAu(&p, len);
  // 次のかたまりへ
  au++;
  auPos += len;
  if (++inChunk >= perChunk(chunk)) {
    chunk++;
    inChunk = 0;
    if (chunk < si.chunks) auPos = chunkOff[chunk];
  }
  int rc = -1;
  if (ok) {
    int left = (int)len;
    uint8_t* q = p;
    rc = AACDecode(dec, &q, &left, out);
    if (rc == ERR_AAC_NONE) {
      AACFrameInfo fi;
      AACGetLastFrameInfo(dec, &fi);
      if (outCh && (fi.nChans != outCh || fi.sampRateOut != (int)outRate || fi.outputSamps != (int)(frameLen * outCh))) rc = -1;
      else if (!outCh) return fi.nChans > 0 ? fi.outputSamps / fi.nChans : -1;   // open の最初の 1回
    }
  }
  if (rc != ERR_AAC_NONE) {            // 読めなかった: 長さを保つため無音にする
    errors++;
    if (!outCh) return -1;
    memset(out, 0, frameLen * outCh * sizeof(int16_t));
    return -(int)frameLen;             // 負 = 無音にした(呼ぶ側が数える)
  }
  return (int)frameLen;
}

bool Decoder::open(tg::ReadAt r, void* c, uint32_t size, const Info& info) {
  close();
  rd = r;
  ctx = c;
  fileSize = size;
  si = info;
  errors = 0;
  inLen = 0;
  outCh = 0;
  outRate = 0;
  why = "";
  bool mpeg = si.objType == 0x40 || si.objType == 0x66 || si.objType == 0x67 || si.objType == 0x68;
  if (si.codec != ALAC && (!mpeg || si.coreAot != 2)) { why = "AAC-LC / HE-AAC ではない"; return false; }   // step108: ALAC は openAlac で見る
  if (si.channels < 1 || si.channels > 2) { why = "3チャンネル以上"; return false; }
  if (!si.samples || !si.chunks || !si.stscN) { why = "音のデータが無い"; return false; }
  if (si.samples > MAX_SAMPLES) { why = "長すぎる"; return false; }
  if (!si.stszFixed) {
    sizes = (uint16_t*)heap_caps_malloc(si.samples * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!sizes) { why = "メモリが足りない"; return false; }
    if (!readTable(rd, ctx, si.stszPos, si.samples, 4, in, IN_BYTES, putSize, sizes)) { why = "大きさの表が読めない"; close(); return false; }
  }
  chunkOff = (uint32_t*)heap_caps_malloc(si.chunks * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  stsc = (uint32_t*)heap_caps_malloc(si.stscN * 8, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!chunkOff || !stsc) { why = "メモリが足りない"; close(); return false; }
  if (!readTable(rd, ctx, si.stcoPos, si.chunks, si.co64 ? 8 : 4, in, IN_BYTES, putOff, chunkOff)) { why = "位置の表が読めない"; close(); return false; }
  for (uint32_t i = 0; i < si.stscN;) {   // 12バイトの組の最初の 2つ
    uint32_t k = si.stscN - i < (uint32_t)(IN_BYTES / 12) ? si.stscN - i : (uint32_t)(IN_BYTES / 12);
    if (rd(ctx, si.stscPos + i * 12, in, (int)(k * 12)) != (int)(k * 12)) { why = "stsc が読めない"; close(); return false; }
    for (uint32_t j = 0; j < k; j++) {
      stsc[(i + j) * 2] = be32(in + j * 12);
      stsc[(i + j) * 2 + 1] = be32(in + j * 12 + 4);
      if (!stsc[(i + j) * 2 + 1]) { why = "stsc が壊れている"; close(); return false; }
    }
    i += k;
  }
  inLen = 0;                           // in を表に使ったので、窓は空にする
  if (si.codec == ALAC) return openAlac();   // step108
  // 1つ目をデコードして、本当の周波数とチャンネル数を見る(HE-AAC は出る周波数が 2倍)
  AACFrameInfo fi = {};
  fi.nChans = si.channels;
  fi.sampRateCore = (int)si.coreRate;
  fi.profile = AAC_PROFILE_LC;
  if (AACSetRawBlockParams(dec, 0, &fi) != ERR_AAC_NONE) { why = "デコーダーの設定ができない"; close(); return false; }
  setAu(0);
  int n = -1;
  for (int i = 0; i < 8 && n <= 0 && au < si.samples; i++) n = decodeOne();
  if (n <= 0) { why = "最初の音が読めない"; close(); return false; }
  AACGetLastFrameInfo(dec, &fi);
  outRate = (uint32_t)fi.sampRateOut;
  outCh = fi.nChans;
  frameLen = (uint32_t)n;
  if (outCh < 1 || outCh > 2 || frameLen > (uint32_t)MAX_FRAMES) { why = "非対応の形"; close(); return false; }
  // 詰め物と長さ
  uint64_t rawTotal = (uint64_t)si.samples * frameLen;
  delay = 0;
  totalOut = 0;
  if (si.hasSmpb) {
    delay = si.smpbDelay;
    totalOut = si.smpbLen;
  } else if (si.hasElst && si.elstMedia >= 0) {
    delay = (uint32_t)(((uint64_t)si.elstMedia * outRate + si.timescale / 2) / si.timescale);
    if (si.movieScale && si.elstDur) totalOut = (si.elstDur * outRate + si.movieScale / 2) / si.movieScale;
  }
  if (delay >= rawTotal) delay = 0;
  if (!totalOut || totalOut > rawTotal - delay) totalOut = rawTotal - delay;
  errors = 0;
  seek(0);
  return true;
}

bool Decoder::seek(uint64_t target) {
  if (target > totalOut) target = totalOut;
  uint64_t raw = target + delay;
  if (isAlac) {                        // step108: かたまりは前と関係なく戻せるので、そのかたまりの頭から
    uint32_t a = (uint32_t)(raw / frameLen);
    outDone = target;
    discard = (uint32_t)(raw - (uint64_t)a * frameLen);
    aLeft = 0;
    return setAu(a);
  }
  uint32_t a = (uint32_t)(raw / frameLen);
  uint32_t start = a > 0 ? a - 1 : 0;  // 1つ前から: 重なりの分(前のかたまりの後ろ半分)を作るため、最初の 1つは捨てる
  AACFlushCodec(dec);
  outDone = target;
  discard = (uint32_t)(raw - (uint64_t)start * frameLen);
  return setAu(start);
}

// ---------------- step108: ALAC ----------------
bool Decoder::openAlac() {
  const AlacConfig& c = si.alac;
  isAlac = true;
  if (c.numChannels < 1 || c.numChannels > 2) { why = "3チャンネル以上"; close(); return false; }
  if (c.bitDepth != 16 && c.bitDepth != 20 && c.bitDepth != 24 && c.bitDepth != 32) { why = "ビットの深さが非対応"; close(); return false; }
  if (c.frameLength < 1 || c.frameLength > 4096) { why = "1かたまりが 4096 サンプルより大きい"; close(); return false; }
  // 圧縮しない形だけのファイル(ffmpeg の -compression_level 0)は pb・mb・kb が 0 なので、kb = 0 は許す(PC で確かめた)
  if (!c.sampleRate || c.kb > 24) { why = "設定が壊れている"; close(); return false; }
  uint32_t fl = c.frameLength;
  frame = (uint8_t*)heap_caps_malloc(65536 + 32, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  aw.pred = (int32_t*)heap_caps_malloc(fl * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  aw.mixU = (int32_t*)heap_caps_malloc(fl * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  aw.mixV = (int32_t*)heap_caps_malloc(fl * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  aw.shift = (uint16_t*)heap_caps_malloc(fl * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  apcm = (int16_t*)heap_caps_malloc(fl * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!frame || !aw.pred || !aw.mixU || !aw.mixV || !aw.shift || !apcm) { why = "メモリが足りない"; close(); return false; }
  outRate = c.sampleRate;
  outCh = c.numChannels;
  frameLen = fl;
  // 1つ目を戻して確かめる
  setAu(0);
  int n = decodeAlac();
  if (n <= 0) { why = "最初の音が読めない"; close(); return false; }
  // 詰め物は普通ない。長さは mdhd(timescale は普通 周波数と同じ)
  uint64_t rawTotal = (uint64_t)si.samples * frameLen;
  delay = 0;
  if (si.hasElst && si.elstMedia > 0 && si.timescale)
    delay = (uint32_t)(((uint64_t)si.elstMedia * outRate + si.timescale / 2) / si.timescale);
  if (delay >= rawTotal) delay = 0;
  totalOut = si.timescale ? (si.duration * outRate + si.timescale / 2) / si.timescale : 0;
  if (totalOut > delay) totalOut -= delay; else totalOut = 0;
  if (!totalOut || totalOut > rawTotal - delay) totalOut = rawTotal - delay;
  errors = 0;
  seek(0);
  return true;
}

int Decoder::decodeAlac() {
  if (au >= si.samples) return 0;
  uint32_t len = auSize(au);
  uint32_t pos = auPos;
  // 次のかたまりへ
  au++;
  auPos += len;
  if (++inChunk >= perChunk(chunk)) {
    chunk++;
    inChunk = 0;
    if (chunk < si.chunks) auPos = chunkOff[chunk];
  }
  int n = -1;
  if (len && len <= 65536 && pos < fileSize && len <= fileSize - pos && rd(ctx, pos, frame, (int)len) == (int)len) {
    memset(frame + len, 0, 32);
    n = alacDecode(si.alac, frame, len, aw, apcm, outCh);
  }
  if (n <= 0) {                        // 読めなかった: 長さを保つため無音にする
    errors++;
    memset(apcm, 0, frameLen * outCh * sizeof(int16_t));
    return -(int)frameLen;
  }
  return n;
}

int Decoder::nextAlac() {
  int bad = 0;
  for (;;) {
    if (outDone >= totalOut) return 0;
    if (!aLeft) {
      int n = decodeAlac();
      if (n == 0) return 0;
      if (n < 0) {
        if (++bad > 50) return -1;
        n = -n;
      }
      aAt = 0;
      aLeft = (uint32_t)n;
      if (discard) {
        uint32_t k = discard < aLeft ? discard : aLeft;
        discard -= k;
        aAt += k;
        aLeft -= k;
        continue;
      }
    }
    uint32_t m = aLeft < (uint32_t)MAX_FRAMES ? aLeft : (uint32_t)MAX_FRAMES;
    if (outDone + m > totalOut) m = (uint32_t)(totalOut - outDone);
    if (m == 0) return 0;
    outPtr = apcm + aAt * outCh;
    aAt += m;
    aLeft -= m;
    outDone += m;
    return (int)m;
  }
}

int Decoder::next() {
  if (isAlac) return nextAlac();       // step108
  int bad = 0;
  for (;;) {
    if (outDone >= totalOut) return 0;
    int n = decodeOne();
    if (n == 0) return 0;
    if (n < 0) {
      if (++bad > 50) return -1;       // 読めない所が続いた
      n = -n;
    }
    const int16_t* p = out;
    uint32_t m = (uint32_t)n;
    if (discard) {
      if (discard >= m) { discard -= m; continue; }
      p += discard * outCh;
      m -= discard;
      discard = 0;
    }
    if (outDone + m > totalOut) m = (uint32_t)(totalOut - outDone);
    if (m == 0) return 0;
    outDone += m;
    outPtr = p;
    return (int)m;
  }
}

// ---------------- タグ ----------------
struct TagCtx { tg::ReadAt rd; void* ctx; tg::Info* o; uint8_t* work; bool any; };

static void putText(TagCtx* c, uint32_t type, uint32_t pos, uint32_t len, char* to) {
  if (to[0] || (type != 1 && type != 2)) return;   // 先に読んだ方を使う
  int n = len < (uint32_t)tg::WORK_BYTES ? (int)len : tg::WORK_BYTES;
  if (c->rd(c->ctx, pos, c->work, n) != n) return;
  tg::decodeText(type == 1 ? 3 : 2, c->work, n, to, tg::TEXT_MAX);
  if (to[0]) c->any = true;
}

static bool tagItem(void* u, const char* item, const char*, uint32_t type, uint32_t pos, uint32_t len) {
  TagCtx* c = (TagCtx*)u;
  if (!strcmp(item, "\xA9nam")) putText(c, type, pos, len, c->o->title);
  else if (!strcmp(item, "\xA9" "ART")) putText(c, type, pos, len, c->o->artist);
  else if (!strcmp(item, "\xA9" "alb")) putText(c, type, pos, len, c->o->album);
  else if (!strcmp(item, "aART")) putText(c, type, pos, len, c->o->albumArtist);
  else if ((!strcmp(item, "trkn") || !strcmp(item, "disk")) && len >= 4) {
    uint8_t b[4];
    if (c->rd(c->ctx, pos, b, 4) != 4) return true;
    uint16_t v = be16(b + 2);          // 0・番号・全部の数・0
    if (!v) return true;
    if (item[0] == 't') { if (!c->o->track) c->o->track = v; }
    else if (!c->o->disc) c->o->disc = v;
    c->any = true;
  }
  return true;
}

bool readTags(tg::ReadAt rd, void* ctx, uint32_t size, tg::Info* out, uint8_t* work) {
  memset(out, 0, sizeof(*out));
  TagCtx c = { rd, ctx, out, work, false };
  walkIlst(rd, ctx, size, tagItem, &c);
  return c.any;
}

struct GainCtx { tg::ReadAt rd; void* ctx; tg::Gain* g; };
static bool gainItem(void* u, const char* item, const char* name, uint32_t, uint32_t pos, uint32_t len) {
  GainCtx* c = (GainCtx*)u;
  if (strcmp(item, "----") || strncasecmp(name, "replaygain_", 11)) return true;
  char t[40];
  readText(c->rd, c->ctx, pos, len, t, sizeof(t));
  char* e;
  float v = strtof(t, &e);
  if (e == t) return true;
  const char* k = name + 11;
  if (!strcasecmp(k, "track_gain")) { c->g->track = v; c->g->hasTrack = true; }
  else if (!strcasecmp(k, "album_gain")) { c->g->album = v; c->g->hasAlbum = true; }
  else if (!strcasecmp(k, "track_peak")) c->g->trackPeak = v;
  else if (!strcasecmp(k, "album_peak")) c->g->albumPeak = v;
  return true;
}

void readGain(tg::ReadAt rd, void* ctx, uint32_t size, tg::Gain* out, uint8_t*) {
  memset(out, 0, sizeof(*out));
  GainCtx c = { rd, ctx, out };
  walkIlst(rd, ctx, size, gainItem, &c);
}

struct ArtCtx { tg::ReadAt rd; void* ctx; uint32_t off, len; bool found; };
static bool artItem(void* u, const char* item, const char*, uint32_t type, uint32_t pos, uint32_t len) {
  ArtCtx* c = (ArtCtx*)u;
  if (strcmp(item, "covr") || len < 4) return true;
  uint8_t b[4];
  if (c->rd(c->ctx, pos, b, 4) != 4) return true;
  bool jpeg = b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF;   // 13 = JPEG だが、0 のままのファイルもあるので中身で見る
  bool png = b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G';   // step113: 14 = PNG
  if ((!jpeg && !png) || (type != 13 && type != 14 && type != 0)) return true;
  c->off = pos;
  c->len = len;
  c->found = true;
  return false;
}

bool findArt(tg::ReadAt rd, void* ctx, uint32_t size, uint32_t* off, uint32_t* len, uint8_t*) {
  ArtCtx c = { rd, ctx, 0, 0, false };
  walkIlst(rd, ctx, size, artItem, &c);
  if (c.found) { *off = c.off; *len = c.len; }
  return c.found;
}

}  // namespace m4a
