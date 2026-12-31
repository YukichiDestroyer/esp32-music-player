// step107: Ogg Vorbis・Ogg Opus を読む(ogg.h の説明を見ること。step106 に Opus を足した)
// 未検証
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <alloca.h>
#include <new>
#include <esp_heap_caps.h>
#include "ogg.h"

// ---- stb_vorbis のファイルの読み方を差し替える ----
//   stb_vorbis は FILE* を fgetc・fread・fseek・ftell で読む。ここでは FILE* の代わりに ogv::Decoder::Src を渡し、
//   tg::ReadAt(SD のファイル)から 4KB ずつ読む。stb_vorbis_impl.h 自体は変えていない
typedef ogv::Decoder::Src OvSrc;

static bool ovFill(OvSrc* s) {
  if (s->pos >= s->size) return false;
  uint32_t n = s->size - s->pos;
  if (n > 4096) n = 4096;
  int got = s->rd(s->ctx, s->pos, s->buf, (int)n);
  if (got <= 0) { s->bufLen = 0; return false; }
  s->bufPos = s->pos;
  s->bufLen = (uint32_t)got;
  return true;
}
static int ovGetc(FILE* fp) {
  OvSrc* s = (OvSrc*)fp;
  if (s->pos < s->bufPos || s->pos >= s->bufPos + s->bufLen) {
    if (!ovFill(s)) return EOF;
  }
  return s->buf[s->pos++ - s->bufPos];
}
static size_t ovRead(void* d, size_t sz, size_t cnt, FILE* fp) {
  OvSrc* s = (OvSrc*)fp;
  uint32_t want = (uint32_t)(sz * cnt), got = 0;
  uint8_t* o = (uint8_t*)d;
  while (got < want) {
    if (s->pos < s->bufPos || s->pos >= s->bufPos + s->bufLen) {
      if (want - got >= 4096) {        // 大きい所は直接読む
        if (s->pos >= s->size) break;
        uint32_t n = want - got;
        if (n > s->size - s->pos) n = s->size - s->pos;
        int r = s->rd(s->ctx, s->pos, o + got, (int)n);
        if (r <= 0) break;
        s->pos += (uint32_t)r;
        got += (uint32_t)r;
        continue;
      }
      if (!ovFill(s)) break;
    }
    uint32_t k = s->bufPos + s->bufLen - s->pos;
    if (k > want - got) k = want - got;
    memcpy(o + got, s->buf + (s->pos - s->bufPos), k);
    s->pos += k;
    got += k;
  }
  return sz ? got / sz : 0;
}
static int ovSeek(FILE* fp, long off, int whence) {
  OvSrc* s = (OvSrc*)fp;
  long p = whence == SEEK_SET ? off : whence == SEEK_END ? (long)s->size + off : (long)s->pos + off;
  if (p < 0) return -1;
  s->pos = (uint32_t)p;                // 終わりより後ろでもよい(読むと EOF)
  return 0;
}
static long ovTell(FILE* fp) { return (long)((OvSrc*)fp)->pos; }

#define fgetc(fp)           ovGetc(fp)
#define fread(d, s, n, fp)  ovRead(d, s, n, fp)
#define fseek(fp, o, w)     ovSeek(fp, o, w)
#define ftell(fp)           ovTell(fp)
#define fclose(fp)          ((void)(fp), 0)

#define STB_VORBIS_NO_PUSHDATA_API
#define STB_VORBIS_MAX_CHANNELS 2
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmisleading-indentation"
#include "stb_vorbis_impl.h"
#pragma GCC diagnostic pop

#undef fgetc
#undef fread
#undef fseek
#undef ftell
#undef fclose

#include "src/opus/opus.h"            // step107: Opus
#include "src/opus/opus_esp.h"

namespace ogv {

static uint32_t le32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint16_t le16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int64_t le64(const uint8_t* p) { return (int64_t)((uint64_t)le32(p) | ((uint64_t)le32(p + 4) << 32)); }

// ---- Ogg のパケットを順に読む(タグ・頭の情報用。Vorbis の音は stb_vorbis が読む。Opus の音もこれで読む) ----
class Pk {
public:
  Pk(tg::ReadAt r, void* c, uint32_t s) : rd(r), ctx(c), size(s) {}
  uint32_t serial = 0;                 // 最初に読んだページの流れの番号
  // step107: ページの頭 p から読み直す(p は新しいパケットで始まるページ)
  void reset(uint32_t p) {
    pagePos = p; pos = p; segRem = 0; nseg = si = 0;
    final = ended = eof = false;
  }
  // step107: ページ p で終わるパケットを全部飛ばし、その次のパケット(p の granule から始まる)の頭へ
  bool startAfter(uint32_t p) {
    reset(p);
    if (!loadPage()) { ended = eof = true; return false; }
    int last = -1;
    for (int i = 0; i < nseg; i++) if (lace[i] < 255) last = i;
    for (int i = 0; i <= last; i++) pos += lace[i];
    si = last + 1;
    return true;
  }
  // 今のパケットの残りを飛ばして、次のパケットの頭へ。false = もう無い
  bool next() {
    skip(0xFFFFFFFFu);
    if (eof) return false;
    ended = false; final = false; segRem = 0;
    return true;
  }
  // 今のパケットから読む。読めたバイト数(パケットの終わりで少なくなる)
  int read(uint8_t* b, int n) { return (int)move(b, (uint32_t)n); }
  uint32_t skip(uint32_t n) { return move(nullptr, n); }
  bool ended = false, eof = false;
  uint32_t filePos() const { return pos; }
  uint32_t nextPage() const { return pagePos; }
  bool atPageEnd() const { return si >= nseg && segRem == 0; }

private:
  tg::ReadAt rd;
  void* ctx;
  uint32_t size, pagePos = 0, pos = 0, segRem = 0;
  uint8_t lace[255];
  int nseg = 0, si = 0;
  uint32_t pages = 0;
  bool final = false;

  bool loadPage() {
    uint8_t h[27];
    if (pagePos + 27 > size || rd(ctx, pagePos, h, 27) != 27) return false;
    if (memcmp(h, "OggS", 4) || h[4] != 0) return false;
    if (!pages++) serial = le32(h + 14);
    nseg = h[26];
    if (nseg && rd(ctx, pagePos + 27, lace, nseg) != nseg) return false;
    pos = pagePos + 27 + nseg;
    uint32_t body = 0;
    for (int i = 0; i < nseg; i++) body += lace[i];
    pagePos = pos + body;
    si = 0;
    return true;
  }
  uint32_t move(uint8_t* b, uint32_t n) {
    uint32_t got = 0;
    while (got < n) {
      if (segRem == 0) {
        if (final || ended) { ended = true; break; }
        while (si >= nseg) {
          if (!loadPage()) { ended = eof = true; return got; }
        }
        uint8_t s = lace[si++];
        segRem = s;
        final = s < 255;
        continue;
      }
      uint32_t k = n - got < segRem ? n - got : segRem;
      if (b) {
        if (rd(ctx, pos, b + got, (int)k) != (int)k) { ended = eof = true; break; }
      }
      pos += k;
      segRem -= k;
      got += k;
    }
    return got;
  }
};

const char* codecName(uint8_t c) { return c == VORBIS ? "Vorbis" : c == OPUS ? "Opus" : "?"; }

// step107: Opus の頭(OpusHead と OpusTags)。p は 1つ目のパケットの頭から 8 バイト読んだ後
static bool parseOpus(Pk& p, const uint8_t* h8, Info* out) {
  uint8_t h[24];
  memcpy(h, h8, 8);
  if (p.read(h + 8, 11) != 11) return false;
  if ((h[8] >> 4) != 0) return false;  // 版の上 4bit が 0 のものだけ読んでよい(RFC 7845)
  out->codec = OPUS;
  out->channels = h[9];
  out->preSkip = le16(h + 10);
  out->inputRate = le32(h + 12);
  out->outputGain = (int16_t)le16(h + 16);
  out->rate = 48000;
  if (h[18] == 1 && out->channels <= 2) {   // 割り当て 1 でも、1〜2ch で流れが 1つなら同じ
    if (p.read(h + 19, 2 + out->channels) != 2 + out->channels) return false;
    if (h[19] != 1 || h[20] != out->channels - 1) return false;
    for (int i = 0; i < out->channels; i++) if (h[21 + i] != i) return false;
  } else if (h[18] != 0) return false; // 3ch 以上(割り当て 1・255)は非対応
  if (out->channels < 1 || out->channels > 2) return false;
  if (!p.next()) return false;
  uint8_t t[8];
  if (p.read(t, 8) != 8 || memcmp(t, "OpusTags", 8)) return false;
  p.skip(0xFFFFFFFFu);
  if (p.eof) return false;
  out->audioStart = p.atPageEnd() ? p.nextPage() : p.filePos();   // OpusTags の後ろは新しいページのはず
  out->serial = p.serial;
  return true;
}

bool parseInfo(tg::ReadAt rd, void* ctx, uint32_t size, Info* out) {
  memset(out, 0, sizeof(*out));
  Pk p(rd, ctx, size);
  uint8_t h[30];
  if (p.read(h, 8) != 8) return false;
  if (!memcmp(h, "OpusHead", 8)) return parseOpus(p, h, out);   // step107
  if (p.read(h + 8, 22) != 22 || h[0] != 1 || memcmp(h + 1, "vorbis", 6)) return false;
  out->codec = VORBIS;
  out->channels = h[11];
  out->rate = le32(h + 12);
  out->inputRate = out->rate;
  out->nominalBitrate = le32(h + 20);
  out->serial = p.serial;
  for (int k = 0; k < 2; k++) {        // コメントと setup
    if (!p.next()) return false;
    uint8_t t[7];
    if (p.read(t, 7) != 7 || t[0] != 3 + 2 * k || memcmp(t + 1, "vorbis", 6)) return false;
  }
  p.skip(0xFFFFFFFFu);
  if (p.eof) return false;
  out->audioStart = p.atPageEnd() ? p.nextPage() : p.filePos();
  return out->channels >= 1 && out->rate > 0;
}

// ---- デコーダー ----
static const char* errText(int e) {
  switch (e) {
    case VORBIS_outofmem:                return "作業用のメモリが足りない";
    case VORBIS_too_many_channels:       return "3チャンネル以上";
    case VORBIS_feature_not_supported:   return "古い形式(floor 0)";
    case VORBIS_ogg_skeleton_not_supported: return "Ogg Skeleton 入り";
    case VORBIS_file_open_failure:       return "開けない";
    case VORBIS_unexpected_eof:          return "途中で終わっている";
    case VORBIS_invalid_setup:
    case VORBIS_invalid_stream:
    case VORBIS_missing_capture_pattern:
    case VORBIS_invalid_stream_structure_version:
    case VORBIS_invalid_first_page:      return "Ogg Vorbis として読めない";
    case VORBIS_incorrect_stream_serial_number: return "Ogg の中に音が複数ある";
    case VORBIS_cant_find_last_page:     return "最後のページが無い";
    default:                             return "読めない";
  }
}

bool Decoder::begin() {
  if (work) return true;
  const uint32_t ps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  work = heap_caps_malloc(WORK_BYTES, ps);
  out = (int16_t*)heap_caps_malloc(MAX_FRAMES * 2 * sizeof(int16_t), ps);
  src.buf = (uint8_t*)heap_caps_malloc(IO_BYTES, ps);
  if (!work || !out || !src.buf) { end(); return false; }
  return true;
}

void Decoder::end() {
  close();
  heap_caps_free(work); work = nullptr;
  heap_caps_free(out); out = nullptr;
  heap_caps_free(src.buf); src.buf = nullptr;
}

// step107: Opus も Src を通して 4KB ずつ読む(Pk・ページ探しから使う)
static int srcRead(void* ctx, uint32_t pos, uint8_t* b, int n) {
  OvSrc* s = (OvSrc*)ctx;
  s->pos = pos;
  return (int)ovRead(b, 1, (size_t)n, (FILE*)s);
}

bool Decoder::open(tg::ReadAt rd, void* ctx, uint32_t size) {
  close();
  why = "";
  if (!work) { why = "デコーダーの準備ができていない"; return false; }
  uint8_t* b = src.buf;
  src = {};
  src.rd = rd; src.ctx = ctx; src.size = size; src.buf = b;
  errors = 0;
  Info in;
  if (parseInfo(srcRead, &src, size, &in) && in.codec == OPUS) return openOpus(in);   // step107
  // step109: parseInfo で読む位置が頭の後ろへ進んでいる。stb_vorbis_open_file は ftell の所を
  //   ファイルの頭とみなすので、0 に戻さないと「Ogg Vorbis として読めない」になる(step107 で入れた間違い)
  src.pos = 0;
  stb_vorbis_alloc a;
  a.alloc_buffer = (char*)work;
  a.alloc_buffer_length_in_bytes = (int)WORK_BYTES;
  int err = 0;
  stb_vorbis* f = stb_vorbis_open_file((FILE*)&src, 0, &err, &a);
  if (!f) { why = errText(err); return false; }
  stb_vorbis_info i = stb_vorbis_get_info(f);
  outRate = i.sample_rate;
  outCh = i.channels;
  memUsed = i.setup_memory_required + i.temp_memory_required;
  v = f;
  cdc = VORBIS;
  totalOut = stb_vorbis_stream_length_in_samples64(f);
  if (!totalOut) { why = "曲の長さが分からない(最後のページが無い)"; close(); return false; }
  stb_vorbis_get_error(f);             // 長さを調べたときのものを消す
  outPtr = out;
  return true;
}

void Decoder::close() {
  if (v) stb_vorbis_close((stb_vorbis*)v);   // メモリは work の中なので返すものは無い
  v = nullptr;
  od = nullptr; pk = nullptr;          // Opus のものも work の中
  cdc = NONE;
  pcmAt = pcmN = 0;
}

long Decoder::stackPeak() const { return cdc == OPUS ? opus_esp_peak() : 0; }

// ---- step107: Opus ----
static const int PKT_BYTES = 16384;    // 1パケットの最大(120ms・最高のビットレートでも 8KB くらい)
static const int OPUS_MAX_PCM = 5760;  // 1パケットの最大(120ms × 48kHz)
static const int OPUS_PREROLL = 3840;  // 飛ぶとき、目的の 80ms 前からデコードする(RFC 7845)

// from 以降で最初の(流れの番号が同じ)ページを探す。ページの頭が limit より前のものだけ
bool Decoder::findPage(uint32_t from, uint32_t limit, uint32_t* at, uint32_t* len, int64_t* g) {
  uint32_t size = src.size;
  while (from < limit && from + 27 <= size) {
    uint32_t want = size - from < 4096 ? size - from : 4096;
    int n = srcRead(&src, from, pkt, (int)want);
    if (n < 27) return false;
    for (int i = 0; i + 4 <= n; i++) {
      if (pkt[i] != 'O' || pkt[i + 1] != 'g' || pkt[i + 2] != 'g' || pkt[i + 3] != 'S') continue;
      uint32_t p = from + (uint32_t)i;
      if (p >= limit) return false;
      uint8_t h[27], lace[255];
      if (p + 27 > size || srcRead(&src, p, h, 27) != 27) return false;
      if (h[4] != 0 || le32(h + 14) != oi.serial) continue;
      int ns = h[26];
      if (ns && srcRead(&src, p + 27, lace, ns) != ns) return false;
      uint32_t body = 0;
      for (int k = 0; k < ns; k++) body += lace[k];
      uint32_t l = 27 + ns + body;
      if (p + l > size) continue;      // 途中で切れたページ
      *at = p; *len = l; *g = le64(h + 6);
      return true;
    }
    if ((uint32_t)n < want || n < 4) return false;
    from += (uint32_t)n - 3;           // "OggS" が区切りをまたぐときのため
  }
  return false;
}

bool Decoder::openOpus(const Info& in) {
  oi = in;
  uint8_t* w = (uint8_t*)work;
  uint32_t used = 0;
  auto take = [&](uint32_t n) -> uint8_t* { n = (n + 15) & ~15u; uint8_t* r = w + used; used += n; return r; };
  int odSize = opus_decoder_get_size(in.channels);
  if (odSize <= 0) { why = "Opus のデコーダーが作れない"; return false; }
  pk = new (take(sizeof(Pk))) Pk(srcRead, &src, src.size);
  od = take((uint32_t)odSize);
  pkt = take(PKT_BYTES);
  opcm = (int16_t*)take(OPUS_MAX_PCM * 2 * sizeof(int16_t));
  if (used + 32768 > WORK_BYTES) { why = "作業用のメモリが足りない"; close(); return false; }
  stack = (char*)w + used;
  stackBytes = WORK_BYTES - used;
  memUsed = used;
  opus_esp_stack(stack);
  if (opus_decoder_init((OpusDecoder*)od, 48000, in.channels) != OPUS_OK) { why = "Opus のデコーダーが作れない"; close(); return false; }
  opus_decoder_ctl((OpusDecoder*)od, OPUS_SET_GAIN(in.outputGain));
  cdc = OPUS;
  outRate = 48000;
  outCh = in.channels;
  // 長さ = 最後のページの granule - pre-skip。後ろから 64KB・128KB… と広げて探す
  int64_t last = -1;
  for (uint32_t back = 65536;; back *= 2) {
    uint32_t from = src.size > back ? src.size - back : in.audioStart;
    if (from < in.audioStart) from = in.audioStart;
    uint32_t at = from, l; int64_t g;
    while (findPage(at, src.size, &at, &l, &g)) {
      if (g != -1) last = g;
      at += l;
    }
    if (last >= 0 || from <= in.audioStart || back >= 0x40000000u) break;
  }
  if (last < 0) { why = "曲の長さが分からない(最後のページが無い)"; close(); return false; }
  totalOut = last > (int64_t)in.preSkip ? (uint64_t)(last - in.preSkip) : 0;
  if (!totalOut) { why = "音が入っていない"; close(); return false; }
  rewind();
  return true;
}

void Decoder::rewind() {
  if (cdc == OPUS) {
    ((Pk*)pk)->reset(oi.audioStart);
    pkFresh = true;
    gran = 0;                          // 頭のページは granule 0 から始まるとみなす
    outFrom = oi.preSkip;
    outEnd = (int64_t)oi.preSkip + (int64_t)totalOut;
    pcmAt = pcmN = 0;
    opus_esp_stack(stack);
    opus_decoder_ctl((OpusDecoder*)od, OPUS_RESET_STATE);
    return;
  }
  if (!v) return;
  stb_vorbis* f = (stb_vorbis*)v;
  // 終わりまで読んだ後でも頭から読めるよう、seek_to_sample_coarse と同じものを戻してから
  f->last_seg = FALSE;
  f->valid_bits = 0;
  f->packet_bytes = 0;
  f->bytes_in_seg = 0;
  f->current_loc_valid = FALSE;
  stb_vorbis_seek_start(f);
  f->channel_buffer_start = f->channel_buffer_end = 0;   // 前に出しかけた音を捨てる
  stb_vorbis_get_error(f);
}

int Decoder::next() {
  if (cdc == OPUS) {
    Pk& p = *(Pk*)pk;
    for (;;) {
      if (pcmAt < pcmN) {
        int k = pcmN - pcmAt < MAX_FRAMES ? pcmN - pcmAt : MAX_FRAMES;
        outPtr = opcm + pcmAt * outCh;
        pcmAt += k;
        return k;
      }
      if (gran >= outEnd) return 0;
      if (!pkFresh && !p.next()) return 0;
      pkFresh = false;
      int len = p.read(pkt, PKT_BYTES);
      if (len <= 0) { if (p.eof) return 0; continue; }   // 長さ 0 のパケットは飛ばす
      if (len == PKT_BYTES && p.skip(1)) { errors++; continue; }   // 大きすぎる
      opus_esp_stack(stack);
      int n = opus_decode((OpusDecoder*)od, pkt, len, opcm, OPUS_MAX_PCM, 0);
      if (n < 0) {                     // 壊れたパケット: 長さが分かれば、その分を補って時間をずらさない
        errors++;
        int d = opus_packet_get_nb_samples(pkt, len, 48000);
        if (d <= 0 || d > OPUS_MAX_PCM) continue;
        n = opus_decode((OpusDecoder*)od, nullptr, 0, opcm, d, 0);
        if (n < 0) { memset(opcm, 0, (size_t)d * outCh * 2); n = d; }
      }
      int64_t a = gran, b = gran + n;
      gran = b;
      int64_t s = a > outFrom ? a : outFrom, e = b < outEnd ? b : outEnd;
      if (e <= s) continue;
      pcmAt = (int)(s - a);
      pcmN = (int)(e - a);
    }
  }
  if (!v) return 0;
  stb_vorbis* f = (stb_vorbis*)v;
  int n = stb_vorbis_get_samples_short_interleaved(f, outCh, out, MAX_FRAMES * outCh);
  int e = stb_vorbis_get_error(f);
  if (e && e != VORBIS_unexpected_eof) errors++;
  outPtr = out;
  return n;
}

bool Decoder::seek(uint64_t target) {
  if (cdc == OPUS) {
    if (target >= totalOut) return false;
    int64_t want = (int64_t)target + oi.preSkip;
    int64_t goal = want - OPUS_PREROLL;
    // goal 以下の granule を持つ最後のページを、半分ずつ狭めて探す
    bool found = false;
    uint32_t best = 0; int64_t bestG = 0;
    if (goal > 0) {
      uint32_t lo = oi.audioStart, hi = src.size;
      while (hi - lo > 16384) {
        uint32_t mid = lo + (hi - lo) / 2, at = mid, l; int64_t g = -1;
        bool hit = false;
        while (findPage(at, hi, &at, &l, &g)) {
          if (g != -1) { hit = true; break; }
          at += l;
        }
        if (!hit || g > goal) { hi = mid; continue; }
        found = true; best = at; bestG = g;
        lo = at + l;
      }
      uint32_t at = lo, l; int64_t g;
      while (findPage(at, src.size, &at, &l, &g)) {
        if (g != -1) {
          if (g > goal) break;
          found = true; best = at; bestG = g;
        }
        at += l;
      }
    }
    Pk& p = *(Pk*)pk;
    if (found && p.startAfter(best)) gran = bestG;
    else { p.reset(oi.audioStart); gran = 0; }
    pkFresh = true;
    outFrom = want;
    pcmAt = pcmN = 0;
    opus_esp_stack(stack);
    opus_decoder_ctl((OpusDecoder*)od, OPUS_RESET_STATE);
    return true;
  }
  if (!v) return false;
  if (target == 0) { rewind(); return true; }
  if (target >= totalOut) return false;
  stb_vorbis* f = (stb_vorbis*)v;
  if (stb_vorbis_seek64(f, (stb_vorbis_int64)target)) { stb_vorbis_get_error(f); return true; }
  rewind();
  return false;
}

// ---- タグ(Vorbis コメント。2つ目のパケット) ----
template <typename F>
static void eachComment(tg::ReadAt rd, void* ctx, uint32_t size, uint8_t* work, F fn) {
  Pk p(rd, ctx, size);
  uint8_t h[8], b[4];
  if (p.read(h, 8) != 8) return;
  if (!memcmp(h, "OpusHead", 8)) {     // step107: Opus は 2つ目のパケットが "OpusTags" + Vorbis コメントと同じ形
    if (!p.next() || p.read(h, 8) != 8 || memcmp(h, "OpusTags", 8)) return;
  } else {
    if (h[0] != 1 || memcmp(h + 1, "vorbis", 6)) return;
    if (!p.next() || p.read(h, 7) != 7 || h[0] != 3 || memcmp(h + 1, "vorbis", 6)) return;
  }
  if (p.read(b, 4) != 4) return;
  uint32_t vl = le32(b);
  if (p.skip(vl) != vl || p.read(b, 4) != 4) return;
  uint32_t cnt = le32(b);
  for (uint32_t i = 0; i < cnt && i < 512; i++) {
    if (p.read(b, 4) != 4) return;
    uint32_t cl = le32(b);
    int n = cl < (uint32_t)tg::WORK_BYTES - 1 ? (int)cl : tg::WORK_BYTES - 1;
    if (p.read(work, n) != n) return;
    if (p.skip(cl - n) != cl - n) return;
    work[n] = 0;
    char* eq = (char*)memchr(work, '=', n);
    if (eq) {
      *eq = 0;
      fn((const char*)work, (const char*)eq + 1, n - (int)((uint8_t*)eq + 1 - work));
    }
  }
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
  bool r128t = false, r128a = false;
  float rt = 0, ra = 0;
  eachComment(rd, ctx, size, work, [&](const char* k, const char* v, int) {
    if (sameName(k, "REPLAYGAIN_TRACK_GAIN")) { out->track = (float)atof(v); out->hasTrack = true; }
    else if (sameName(k, "REPLAYGAIN_ALBUM_GAIN")) { out->album = (float)atof(v); out->hasAlbum = true; }
    else if (sameName(k, "REPLAYGAIN_TRACK_PEAK")) out->trackPeak = (float)atof(v);
    else if (sameName(k, "REPLAYGAIN_ALBUM_PEAK")) out->albumPeak = (float)atof(v);
    // step107: Opus の R128(dB × 256 の整数、-23 LUFS 基準)。ReplayGain の基準 -18 LUFS に直すので +5dB
    else if (sameName(k, "R128_TRACK_GAIN") && !r128t) { rt = atoi(v) / 256.0f + 5.0f; r128t = true; }
    else if (sameName(k, "R128_ALBUM_GAIN") && !r128a) { ra = atoi(v) / 256.0f + 5.0f; r128a = true; }
  });
  if (r128t) { out->track = rt; out->hasTrack = true; }   // Opus の決まりでは R128 の方を使う
  if (r128a) { out->album = ra; out->hasAlbum = true; }
}

// ---- step112: 絵(METADATA_BLOCK_PICTURE・古い COVERART。中身は base64) ----
// コメントを順に。名前('=' の前、31字まで)を読んだら fn(番号, 名前, p, left)。left = 値の残りのバイト数で、
// fn が値を読んだら left を減らす(読み残しはここで飛ばす)。fn が false を返したらやめる
template <typename F>
static bool eachCommentRaw(tg::ReadAt rd, void* ctx, uint32_t size, F fn) {
  Pk p(rd, ctx, size);
  uint8_t h[8], b[4];
  if (p.read(h, 8) != 8) return false;
  if (!memcmp(h, "OpusHead", 8)) {
    if (!p.next() || p.read(h, 8) != 8 || memcmp(h, "OpusTags", 8)) return false;
  } else {
    if (h[0] != 1 || memcmp(h + 1, "vorbis", 6)) return false;
    if (!p.next() || p.read(h, 7) != 7 || h[0] != 3 || memcmp(h + 1, "vorbis", 6)) return false;
  }
  if (p.read(b, 4) != 4) return false;
  uint32_t vl = le32(b);
  if (p.skip(vl) != vl || p.read(b, 4) != 4) return false;
  uint32_t cnt = le32(b);
  for (uint32_t i = 0; i < cnt && i < 512; i++) {
    if (p.read(b, 4) != 4) return false;
    uint32_t cl = le32(b);
    char key[32];
    uint32_t k = 0;
    bool eq = false;
    while (k < cl && k < 32) {         // '=' まで 1字ずつ(値の頭を読みすぎない)
      uint8_t c;
      if (p.read(&c, 1) != 1) return false;
      k++;
      if (c == '=') { eq = true; break; }
      if (k <= 31) key[k - 1] = (char)c;
    }
    uint32_t left = cl - k;
    if (eq) {
      key[k - 1] = 0;
      if (!fn(i, (const char*)key, p, left)) return true;
    }
    if (p.skip(left) != left) return false;
  }
  return true;
}

namespace {
// base64 を少しずつ戻す(空白などは飛ばす、'=' で終わり)
struct B64 {
  Pk& p;
  uint32_t left;                       // まだ読んでいない値のバイト数
  uint32_t acc = 0;
  int bits = 0;
  bool end = false;
  uint8_t in[256];
  int inN = 0, inAt = 0;
  B64(Pk& pk, uint32_t l) : p(pk), left(l) {}
  static int val(uint8_t c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+' || c == '-') return 62;
    if (c == '/' || c == '_') return 63;
    if (c == '=') return -2;
    return -1;
  }
  // n バイト戻す(out が nullptr なら捨てる)。戻せた数
  uint32_t get(uint8_t* out, uint32_t n) {
    uint32_t got = 0;
    while (got < n) {
      if (bits >= 8) {
        bits -= 8;
        if (out) out[got] = (uint8_t)(acc >> bits);
        got++;
        continue;
      }
      if (end) break;
      if (inAt >= inN) {
        if (!left) { end = true; continue; }
        int k = left < sizeof(in) ? (int)left : (int)sizeof(in);
        inN = p.read(in, k);
        inAt = 0;
        if (inN <= 0) { inN = 0; end = true; continue; }
        left -= inN;
      }
      int v = val(in[inAt++]);
      if (v == -2) { end = true; continue; }
      if (v < 0) continue;
      acc = ((acc << 6) | (uint32_t)v) & 0xFFFFFF;
      bits += 6;
    }
    return got;
  }
  bool be32(uint32_t* v) {
    uint8_t b[4];
    if (get(b, 4) != 4) return false;
    *v = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
    return true;
  }
};

// METADATA_BLOCK_PICTURE の頭(FLAC の PICTURE と同じ形)を読む。dataLen の所まで進む
bool picHead(B64& b, uint32_t* type, char* mime, uint32_t* w, uint32_t* h, uint32_t* dataLen) {
  uint32_t ml, dl, depth, colors;
  if (!b.be32(type) || !b.be32(&ml) || ml > 4096) return false;
  uint32_t mk = ml < 31 ? ml : 31;
  if (b.get((uint8_t*)mime, mk) != mk) return false;
  mime[mk] = 0;
  if (b.get(nullptr, ml - mk) != ml - mk) return false;
  if (!b.be32(&dl) || b.get(nullptr, dl) != dl) return false;
  return b.be32(w) && b.be32(h) && b.be32(&depth) && b.be32(&colors) && b.be32(dataLen);
}

// step113: PNG も
bool isImageMime(const char* m) { return !strcasecmp(m, "image/jpeg") || !strcasecmp(m, "image/jpg") || !strcasecmp(m, "image/png") || !m[0]; }
bool isImage(const uint8_t* b) { return (b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF) || (b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G'); }
}  // namespace

bool readArt(tg::ReadAt rd, void* ctx, uint32_t size, uint32_t maxBytes, Art* out, bool (*keep)(void*), void* kctx) {
  memset(out, 0, sizeof(*out));
  out->type = -1;
  // 1回目: どれにするか決める(表紙(3)の JPEG > ほかの JPEG(最初のもの)> 古い COVERART)
  int best = -1, bestRank = 0;
  uint32_t bestLen = 0;
  bool bestLegacy = false;
  eachCommentRaw(rd, ctx, size, [&](uint32_t i, const char* k, Pk& p, uint32_t& left) {
    bool pic = sameName(k, "METADATA_BLOCK_PICTURE"), legacy = sameName(k, "COVERART");
    if (!pic && !legacy) return true;
    B64 b(p, left);
    uint32_t type = 0, w = 0, h = 0, dl = 0;
    char mime[32] = "";
    uint8_t mag[4];
    int rank = 0;
    if (pic) {
      if (picHead(b, &type, mime, &w, &h, &dl) && isImageMime(mime) && dl >= 4 && dl <= maxBytes &&
          b.get(mag, 4) == 4 && isImage(mag))
        rank = type == 3 ? 3 : 2;
    } else {
      dl = left / 4 * 3 + 3;           // 長さは書いていないので、多めに見積もる
      if (dl <= maxBytes + 3 && b.get(mag, 4) == 4 && isImage(mag)) rank = 1;
    }
    left = b.left;
    if (rank > bestRank) { best = (int)i; bestRank = rank; bestLen = dl; bestLegacy = legacy; out->type = legacy ? -1 : (int)type; out->w = w; out->h = h; }
    return bestRank < 3;               // 表紙が見つかったら、その後ろは見ない
  });
  if (best < 0) return false;
  // 2回目: その絵を戻す
  uint8_t* m = (uint8_t*)heap_caps_malloc(bestLen, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!m) return false;
  uint32_t got = 0;
  bool ok = false, stopped = false;
  eachCommentRaw(rd, ctx, size, [&](uint32_t i, const char*, Pk& p, uint32_t& left) {
    if ((int)i != best) return true;
    B64 b(p, left);
    uint32_t type, w, h, dl = bestLen;
    char mime[32];
    if (!bestLegacy && (!picHead(b, &type, mime, &w, &h, &dl) || dl != bestLen)) return false;
    while (got < dl) {
      uint32_t c = dl - got < 4096 ? dl - got : 4096;
      uint32_t r = b.get(m + got, c);
      got += r;
      if (r < c) break;
      if (keep && !keep(kctx)) { stopped = true; return false; }
    }
    left = b.left;
    ok = bestLegacy ? got >= 4 : got == dl;
    return false;
  });
  if (!ok || stopped || got < 4 || !isImage(m)) { heap_caps_free(m); return false; }
  out->jpg = m;
  out->len = got;
  out->legacy = bestLegacy;
  return true;
}

}  // namespace ogv
