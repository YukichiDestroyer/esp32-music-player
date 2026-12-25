// step45: 曲のタグを読む(説明は tags.h)
#include "tags.h"
#include <string.h>

namespace tg {

extern const uint16_t SJIS_TABLE[60 * 188];   // sjis_table.cpp(tools/make_sjis_table.py が作る)

// ---------------- 文字 ----------------

// Shift_JIS の 2バイト → Unicode。1バイト目は 0x81〜0x9F・0xE0〜0xFC(60通り)、2バイト目は 0x40〜0x7E・0x80〜0xFC(188通り)
uint16_t sjisToUnicode(uint8_t lead, uint8_t trail) {
  int li, ti;
  if (lead >= 0x81 && lead <= 0x9F) li = lead - 0x81;
  else if (lead >= 0xE0 && lead <= 0xFC) li = lead - 0xE0 + 31;
  else return 0;
  if (trail >= 0x40 && trail <= 0x7E) ti = trail - 0x40;
  else if (trail >= 0x80 && trail <= 0xFC) ti = trail - 0x41;
  else return 0;
  return SJIS_TABLE[li * 188 + ti];
}

// UTF-8 で書き足していく所。入りきらなくなったら、そこで止める(字の途中では切らない)
struct Out {
  char* p;
  int   n, max;
  bool  full;
};

static void put(Out& o, uint32_t cp) {
  if (cp == '\t' || cp == '\n' || cp == '\r') cp = ' ';
  if (cp < 0x20 || cp == 0x7F || cp == 0xFEFF) return;          // 制御文字・BOM は捨てる
  if (cp == ' ' && o.n == 0) return;                            // 頭の空白は捨てる
  if (cp >= 0xD800 && cp <= 0xDFFF) return;                     // 片方だけのサロゲート
  if (cp > 0x10FFFF) return;
  int k = cp < 0x80 ? 1 : cp < 0x800 ? 2 : cp < 0x10000 ? 3 : 4;
  if (o.full || o.n + k > o.max - 1) { o.full = true; return; }
  char* d = o.p + o.n;
  if (k == 1) d[0] = (char)cp;
  else if (k == 2) { d[0] = (char)(0xC0 | (cp >> 6)); d[1] = (char)(0x80 | (cp & 0x3F)); }
  else if (k == 3) { d[0] = (char)(0xE0 | (cp >> 12)); d[1] = (char)(0x80 | ((cp >> 6) & 0x3F)); d[2] = (char)(0x80 | (cp & 0x3F)); }
  else { d[0] = (char)(0xF0 | (cp >> 18)); d[1] = (char)(0x80 | ((cp >> 12) & 0x3F)); d[2] = (char)(0x80 | ((cp >> 6) & 0x3F)); d[3] = (char)(0x80 | (cp & 0x3F)); }
  o.n += k;
}

static int finish(Out& o) {
  while (o.n > 0 && o.p[o.n - 1] == ' ') o.n--;                 // 終わりの空白は捨てる
  o.p[o.n] = 0;
  return o.n;
}

// UTF-8 の 1字の長さ(頭のバイトから)。頭として正しくなければ 0
static int utf8Len(uint8_t c) {
  if (c < 0x80) return 1;
  if (c >= 0xC2 && c <= 0xDF) return 2;
  if (c >= 0xE0 && c <= 0xEF) return 3;
  if (c >= 0xF0 && c <= 0xF4) return 4;
  return 0;
}

// UTF-8 として正しいか(最後の 1字が途中で切れているのは許す)
static bool validUtf8(const uint8_t* s, int n) {
  for (int i = 0; i < n;) {
    int k = utf8Len(s[i]);
    if (k == 0) return false;
    for (int j = 1; j < k; j++) {
      if (i + j >= n) return true;                              // 途中で切れている
      if ((s[i + j] & 0xC0) != 0x80) return false;
    }
    if (k == 3 && s[i] == 0xE0 && s[i + 1] < 0xA0) return false;   // 長すぎる書き方
    if (k == 4 && s[i] == 0xF0 && s[i + 1] < 0x90) return false;
    i += k;
  }
  return true;
}

static void putUtf8(Out& o, const uint8_t* s, int n) {
  for (int i = 0; i < n;) {
    int k = utf8Len(s[i]);
    if (k == 0 || i + k > n) break;
    uint32_t cp = k == 1 ? s[i] : k == 2 ? (s[i] & 0x1F) : k == 3 ? (s[i] & 0x0F) : (s[i] & 0x07);
    for (int j = 1; j < k; j++) cp = (cp << 6) | (s[i + j] & 0x3F);
    put(o, cp);
    i += k;
  }
}

// Shift_JIS として正しいか(最後の 1字が途中で切れているのは許す)
static bool validSjis(const uint8_t* s, int n) {
  for (int i = 0; i < n;) {
    uint8_t c = s[i];
    if (c < 0x80 || (c >= 0xA1 && c <= 0xDF)) { i++; continue; }   // ASCII・半角カナ
    if (!((c >= 0x81 && c <= 0x9F) || (c >= 0xE0 && c <= 0xFC))) return false;
    if (i + 1 >= n) return true;
    if (sjisToUnicode(c, s[i + 1]) == 0) return false;
    i += 2;
  }
  return true;
}

static void putSjis(Out& o, const uint8_t* s, int n) {
  for (int i = 0; i < n;) {
    uint8_t c = s[i];
    if (c < 0x80) { put(o, c); i++; continue; }
    if (c >= 0xA1 && c <= 0xDF) { put(o, 0xFF61 + (c - 0xA1)); i++; continue; }   // 半角カナ
    if (i + 1 >= n) break;
    put(o, sjisToUnicode(c, s[i + 1]));
    i += 2;
  }
}

static void putUtf16(Out& o, const uint8_t* s, int n, bool be) {
  uint32_t hi = 0;                                              // 前半のサロゲート(待っているとき)
  for (int i = 0; i + 1 < n; i += 2) {
    uint32_t u = be ? ((uint32_t)s[i] << 8) | s[i + 1] : ((uint32_t)s[i + 1] << 8) | s[i];
    if (u == 0) break;
    if (u >= 0xD800 && u <= 0xDBFF) { hi = u; continue; }
    if (u >= 0xDC00 && u <= 0xDFFF) {
      if (hi) put(o, 0x10000 + ((hi - 0xD800) << 10) + (u - 0xDC00));
      hi = 0;
      continue;
    }
    hi = 0;
    put(o, u);
  }
}

int decodeText(int enc, const uint8_t* src, int n, char* out, int outMax) {
  Out o = { out, 0, outMax, false };
  if (outMax <= 0) return 0;
  if (n < 0) n = 0;
  if (enc == 1 || enc == 2) {
    bool be = enc == 2;
    if (n >= 2 && src[0] == 0xFF && src[1] == 0xFE) { be = false; src += 2; n -= 2; }
    else if (n >= 2 && src[0] == 0xFE && src[1] == 0xFF) { be = true; src += 2; n -= 2; }
    putUtf16(o, src, n, be);
    return finish(o);
  }
  int len = 0;
  while (len < n && src[len]) len++;                            // \0 まで(v2.4 の 2つ目以降の値は使わない)
  bool ascii = true;
  for (int i = 0; i < len; i++) if (src[i] >= 0x80) { ascii = false; break; }
  if (ascii || validUtf8(src, len)) putUtf8(o, src, len);       // enc 3 でも、正しくなければ下で決め直す
  else if (validSjis(src, len)) putSjis(o, src, len);
  else for (int i = 0; i < len; i++) put(o, src[i]);            // ISO-8859-1
  return finish(o);
}

// ---------------- ファイルを少しずつ読む ----------------

static const int RBUF = 256;                   // work の頭 256 バイトを読み込みに使う
static const int RAW_MAX = WORK_BYTES - RBUF;  // 残りを 1項目の中身に使う

struct Rd {
  ReadAt   rd;
  void*    ctx;
  uint32_t pos, end;
  uint8_t* buf;
  uint32_t bufPos;
  int      bufLen;
  bool     unsync;                             // 非同期化を戻しながら読む(0xFF の後の 0x00 を捨てる)
  bool     lastFF;
};

static int rawByte(Rd& r) {
  if (r.pos >= r.end) return -1;
  if (r.pos < r.bufPos || r.pos >= r.bufPos + (uint32_t)r.bufLen) {
    uint32_t want = r.end - r.pos;
    if (want > (uint32_t)RBUF) want = RBUF;
    int got = r.rd(r.ctx, r.pos, r.buf, (int)want);
    if (got <= 0) return -1;
    r.bufPos = r.pos;
    r.bufLen = got;
  }
  return r.buf[r.pos++ - r.bufPos];
}

static int getByte(Rd& r) {
  int c = rawByte(r);
  if (c < 0) return -1;
  if (r.unsync && r.lastFF && c == 0) {
    c = rawByte(r);
    if (c < 0) return -1;
  }
  r.lastFF = c == 0xFF;
  return c;
}

static bool getBytes(Rd& r, uint8_t* dst, uint32_t n) {
  for (uint32_t i = 0; i < n; i++) {
    int c = getByte(r);
    if (c < 0) return false;
    dst[i] = (uint8_t)c;
  }
  return true;
}

static bool skip(Rd& r, uint32_t n) {
  if (!r.unsync) {
    if (n > r.end - r.pos) return false;
    r.pos += n;
    r.lastFF = false;
    return true;
  }
  if (n > 32768) return false;                 // 非同期化された大きなフレーム(絵など)は読み飛ばすのに時間がかかるので、そこでやめる
  for (uint32_t i = 0; i < n; i++) if (getByte(r) < 0) return false;
  return true;
}

static int toNumber(const char* s) {           // 「3/12」→ 3
  int v = 0;
  while (*s == ' ') s++;
  while (*s >= '0' && *s <= '9' && v < 6000) v = v * 10 + (*s++ - '0');
  return v;
}

// ---------------- ID3v2 ----------------

enum { F_TITLE, F_ARTIST, F_ALBUM, F_ALBUMARTIST, F_TRACK, F_DISC, F_COUNT };
static const char* const ID_V22[F_COUNT] = { "TT2", "TP1", "TAL", "TP2", "TRK", "TPA" };
static const char* const ID_V23[F_COUNT] = { "TIT2", "TPE1", "TALB", "TPE2", "TRCK", "TPOS" };

static char* fieldText(Info* out, int f) {
  return f == F_TITLE ? out->title : f == F_ARTIST ? out->artist : f == F_ALBUM ? out->album : f == F_ALBUMARTIST ? out->albumArtist : nullptr;
}

// 読んだ中身 raw(n バイト)を項目 f に入れる(もう入っていれば何もしない)。入れたら true
static bool setField(Info* out, int f, int enc, const uint8_t* raw, int n) {
  char* dst = fieldText(out, f);
  if (dst) {
    if (dst[0]) return false;
    return decodeText(enc, raw, n, dst, TEXT_MAX) > 0;
  }
  char num[16];
  decodeText(enc, raw, n, num, sizeof(num));
  int v = toNumber(num);
  if (v <= 0) return false;
  if (f == F_TRACK) { if (out->track) return false; out->track = (uint16_t)v; }
  else              { if (out->disc)  return false; out->disc  = (uint16_t)v; }
  return true;
}

static uint32_t syncsafe(const uint8_t* p) {
  return ((uint32_t)(p[0] & 0x7F) << 21) | ((uint32_t)(p[1] & 0x7F) << 14) | ((uint32_t)(p[2] & 0x7F) << 7) | (p[3] & 0x7F);
}
static uint32_t be32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

// base から始まる ID3v2 を読む(limit はファイル・チャンクの終わり)。項目を 1つでも入れたら true
static bool parseId3v2(ReadAt rd, void* ctx, uint32_t base, uint32_t limit, Info* out, uint8_t* work) {
  uint8_t h[10];
  if (limit < base + 10 || rd(ctx, base, h, 10) != 10) return false;
  if (memcmp(h, "ID3", 3) || h[3] < 2 || h[3] > 4 || h[4] == 0xFF) return false;
  if ((h[6] | h[7] | h[8] | h[9]) & 0x80) return false;
  const int ver = h[3], flags = h[5];
  if (ver == 2 && (flags & 0x40)) return false;                 // v2.2 の「圧縮」(決まりが無いので読めない)
  uint32_t end = base + 10 + syncsafe(h + 6);
  if (end > limit) end = limit;
  Rd r = { rd, ctx, base + 10, end, work, 0, 0, (flags & 0x80) && ver <= 3, false };
  const bool allUnsync4 = ver == 4 && (flags & 0x80);           // v2.4: 全部のフレームが非同期化されている
  uint8_t* raw = work + RBUF;
  if (ver >= 3 && (flags & 0x40)) {                             // 拡張ヘッダを飛ばす
    uint8_t e[4];
    if (!getBytes(r, e, 4)) return false;
    uint32_t es = ver == 3 ? be32(e) : syncsafe(e);
    if (ver == 4) es = es >= 4 ? es - 4 : 0;                    // v2.4 は自分の 4バイトを含む
    if (!skip(r, es)) return false;
  }
  const int hdrLen = ver == 2 ? 6 : 10, idLen = ver == 2 ? 3 : 4;
  bool any = false;
  int found = 0;
  for (int count = 0; count < 300 && found < F_COUNT; count++) {
    uint8_t fh[10];
    if (r.end - r.pos < (uint32_t)hdrLen || !getBytes(r, fh, hdrLen)) break;
    if (fh[0] == 0) break;                                      // 詰め物
    bool idOk = true;
    for (int i = 0; i < idLen; i++) if (!((fh[i] >= 'A' && fh[i] <= 'Z') || (fh[i] >= '0' && fh[i] <= '9'))) idOk = false;
    if (!idOk) break;
    uint32_t size;
    if (ver == 2) size = ((uint32_t)fh[3] << 16) | ((uint32_t)fh[4] << 8) | fh[5];
    else if (ver == 3) size = be32(fh + 4);
    else size = ((fh[4] | fh[5] | fh[6] | fh[7]) & 0x80) ? be32(fh + 4) : syncsafe(fh + 4);   // 決まりを守らず普通の数で書くソフトがある
    const int fl = ver >= 3 ? fh[9] : 0;
    if (size == 0) continue;
    if (size > r.end - r.pos) break;
    int f = -1;
    for (int i = 0; i < F_COUNT; i++) if (!memcmp(fh, ver == 2 ? ID_V22[i] : ID_V23[i], idLen)) f = i;
    if (f < 0 || (ver == 3 && (fl & 0xC0)) || (ver == 4 && (fl & 0x0C))) {   // 要らない・圧縮・暗号化
      if (!skip(r, size)) break;
      continue;
    }
    uint32_t left = size;
    uint32_t extra = 0;                                         // 中身の前に付く飾り
    if (ver == 3 && (fl & 0x20)) extra += 1;                    // グループ
    if (ver == 4 && (fl & 0x40)) extra += 1;
    if (ver == 4 && (fl & 0x01)) extra += 4;                    // 元の長さ
    if (left < extra + 1) { if (!skip(r, left)) break; continue; }
    if (extra && !skip(r, extra)) break;
    left -= extra;
    int enc = getByte(r);
    if (enc < 0) break;
    left--;
    uint32_t take = left > (uint32_t)RAW_MAX ? (uint32_t)RAW_MAX : left;
    if (!getBytes(r, raw, take)) break;
    if (left > take && !skip(r, left - take)) break;
    int n = (int)take;
    if (ver == 4 && ((fl & 0x02) || allUnsync4)) {              // このフレームの非同期化を戻す
      int w = 0;
      for (int i = 0; i < n; i++) {
        raw[w++] = raw[i];
        if (raw[i] == 0xFF && i + 1 < n && raw[i + 1] == 0) i++;
      }
      n = w;
    }
    if (setField(out, f, enc, raw, n)) any = true;
    found++;
  }
  if (any) out->source |= SRC_ID3V2;
  return any;
}

// ---------------- ID3v1 ----------------

static bool parseId3v1(ReadAt rd, void* ctx, uint32_t size, Info* out, uint8_t* work) {
  if (size < 128) return false;
  uint8_t* b = work + RBUF;
  if (rd(ctx, size - 128, b, 128) != 128 || memcmp(b, "TAG", 3)) return false;
  bool any = false;
  if (setField(out, F_TITLE, 0, b + 3, 30)) any = true;
  if (setField(out, F_ARTIST, 0, b + 33, 30)) any = true;
  if (setField(out, F_ALBUM, 0, b + 63, 30)) any = true;
  if (b[125] == 0 && b[126] != 0 && out->track == 0) { out->track = b[126]; any = true; }   // v1.1
  if (any) out->source |= SRC_ID3V1;
  return any;
}

bool readMp3(ReadAt rd, void* ctx, uint32_t size, Info* out, uint8_t* work) {
  memset(out, 0, sizeof(*out));
  bool any = parseId3v2(rd, ctx, 0, size, out, work);
  if (!out->title[0] || !out->artist[0] || !out->album[0]) {
    if (parseId3v1(rd, ctx, size, out, work)) any = true;
  }
  return any;
}

// ---------------- WAV ----------------

static uint32_t le32(const uint8_t* p) {
  return ((uint32_t)p[3] << 24) | ((uint32_t)p[2] << 16) | ((uint32_t)p[1] << 8) | p[0];
}

// step109: WAV(RIFF。大きさは小さい方から)か AIFF(FORM の AIFF・AIFC。大きい方から)か。どちらもチャンクが並ぶ形
static bool chunkFile(ReadAt rd, void* ctx, uint32_t size, bool* be) {
  uint8_t h[12];
  if (size < 12 || rd(ctx, 0, h, 12) != 12) return false;
  if (!memcmp(h, "RIFF", 4) && !memcmp(h + 8, "WAVE", 4)) { *be = false; return true; }
  if (!memcmp(h, "FORM", 4) && (!memcmp(h + 8, "AIFF", 4) || !memcmp(h + 8, "AIFC", 4))) { *be = true; return true; }
  return false;
}

bool readWav(ReadAt rd, void* ctx, uint32_t size, Info* out, uint8_t* work) {
  memset(out, 0, sizeof(*out));
  uint8_t h[12];
  bool be;
  if (!chunkFile(rd, ctx, size, &be)) return false;   // step109: AIFF も
  uint8_t* raw = work + RBUF;
  bool any = false;
  uint32_t pos = 12;
  for (int count = 0; count < 64 && pos + 8 <= size; count++) {
    if (rd(ctx, pos, h, 8) != 8) break;
    uint32_t cs = be ? be32(h + 4) : le32(h + 4);
    uint32_t body = pos + 8;
    if (cs > size - body) cs = size - body;                     // 大きさがおかしい(録音の途中で切れたものなど): ファイルの終わりまで
    if (!memcmp(h, "LIST", 4) && cs >= 4 && rd(ctx, body, h + 8, 4) == 4 && !memcmp(h + 8, "INFO", 4)) {
      bool got = false;
      uint32_t p = body + 4, end = body + cs;
      for (int k = 0; k < 64 && p + 8 <= end; k++) {
        uint8_t sh[8];
        if (rd(ctx, p, sh, 8) != 8) break;
        uint32_t ss = le32(sh + 4);
        if (ss > end - (p + 8)) ss = end - (p + 8);
        int f = !memcmp(sh, "INAM", 4) ? F_TITLE : !memcmp(sh, "IART", 4) ? F_ARTIST : !memcmp(sh, "IPRD", 4) ? F_ALBUM :
                (!memcmp(sh, "ITRK", 4) || !memcmp(sh, "IPRT", 4) || !memcmp(sh, "TRCK", 4)) ? F_TRACK : -1;
        if (f >= 0 && ss > 0) {
          int take = ss > (uint32_t)RAW_MAX ? RAW_MAX : (int)ss;
          if (rd(ctx, p + 8, raw, take) == take && setField(out, f, 0, raw, take)) got = true;
        }
        p += 8 + ss + (ss & 1);
      }
      if (got) { out->source |= SRC_RIFF; any = true; }
    } else if ((!memcmp(h, "id3 ", 4) || !memcmp(h, "ID3 ", 4)) && cs >= 10) {
      if (parseId3v2(rd, ctx, body, body + cs, out, work)) any = true;
    } else if (be && (!memcmp(h, "NAME", 4) || !memcmp(h, "AUTH", 4)) && cs > 0) {   // step109: AIFF の曲名・作った人
      int take = cs > (uint32_t)RAW_MAX ? RAW_MAX : (int)cs;
      if (rd(ctx, body, raw, take) == take && setField(out, h[0] == 'N' ? F_TITLE : F_ARTIST, 0, raw, take)) { out->source |= SRC_RIFF; any = true; }
    }
    uint32_t next = body + cs + (cs & 1);
    if (next <= pos) break;
    pos = next;
  }
  return any;
}

// ---------------- step57: ReplayGain ----------------

// 「-6.50 dB」「+1,2」「0.98」の頭の数を読む。読めなければ false
static bool parseNum(const char* s, float* out) {
  while (*s == ' ') s++;
  bool neg = *s == '-';
  if (*s == '-' || *s == '+') s++;
  float v = 0, unit = 0.1f;
  int digits = 0;
  for (; *s >= '0' && *s <= '9' && digits < 8; s++, digits++) v = v * 10 + (*s - '0');
  if (*s == '.' || *s == ',') {
    s++;
    for (int k = 0; *s >= '0' && *s <= '9' && k < 8; s++, k++, digits++) { v += (*s - '0') * unit; unit *= 0.1f; }
  }
  if (digits == 0) return false;
  *out = neg ? -v : v;
  return true;
}

static bool sameKey(const char* a, const char* lowerB) {
  for (; *a && *lowerB; a++, lowerB++) {
    char c = *a;
    if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    if (c != *lowerB) return false;
  }
  return *a == 0 && *lowerB == 0;
}

// 名前と値を 1組 入れる(先に見つかった方を使う。おかしい値は入れない)
static void gainPut(Gain* g, const char* key, const char* val) {
  float v;
  if (!parseNum(val, &v)) return;
  if (sameKey(key, "replaygain_track_gain")) { if (!g->hasTrack && v >= -60 && v <= 60) { g->track = v; g->hasTrack = true; } }
  else if (sameKey(key, "replaygain_album_gain")) { if (!g->hasAlbum && v >= -60 && v <= 60) { g->album = v; g->hasAlbum = true; } }
  else if (sameKey(key, "replaygain_track_peak")) { if (g->trackPeak == 0 && v > 0 && v <= 16) g->trackPeak = v; }
  else if (sameKey(key, "replaygain_album_peak")) { if (g->albumPeak == 0 && v > 0 && v <= 16) g->albumPeak = v; }
}

static void gainId3(ReadAt rd, void* ctx, uint32_t base, uint32_t limit, Gain* out, uint8_t* work) {
  uint8_t h[10];
  if (limit < base + 10 || rd(ctx, base, h, 10) != 10) return;
  if (memcmp(h, "ID3", 3) || h[3] < 2 || h[3] > 4 || h[4] == 0xFF) return;
  if ((h[6] | h[7] | h[8] | h[9]) & 0x80) return;
  const int ver = h[3], flags = h[5];
  if (ver == 2 && (flags & 0x40)) return;
  uint32_t end = base + 10 + syncsafe(h + 6);
  if (end > limit) end = limit;
  Rd r = { rd, ctx, base + 10, end, work, 0, 0, (flags & 0x80) && ver <= 3, false };
  const bool allUnsync4 = ver == 4 && (flags & 0x80);
  uint8_t* raw = work + RBUF;
  if (ver >= 3 && (flags & 0x40)) {
    uint8_t e[4];
    if (!getBytes(r, e, 4)) return;
    uint32_t es = ver == 3 ? be32(e) : syncsafe(e);
    if (ver == 4) es = es >= 4 ? es - 4 : 0;
    if (!skip(r, es)) return;
  }
  const int hdrLen = ver == 2 ? 6 : 10, idLen = ver == 2 ? 3 : 4;
  for (int count = 0; count < 300; count++) {
    if (out->hasTrack && out->hasAlbum && out->trackPeak > 0 && out->albumPeak > 0) break;
    uint8_t fh[10];
    if (r.end - r.pos < (uint32_t)hdrLen || !getBytes(r, fh, hdrLen)) break;
    if (fh[0] == 0) break;
    bool idOk = true;
    for (int i = 0; i < idLen; i++) if (!((fh[i] >= 'A' && fh[i] <= 'Z') || (fh[i] >= '0' && fh[i] <= '9'))) idOk = false;
    if (!idOk) break;
    uint32_t size;
    if (ver == 2) size = ((uint32_t)fh[3] << 16) | ((uint32_t)fh[4] << 8) | fh[5];
    else if (ver == 3) size = be32(fh + 4);
    else size = ((fh[4] | fh[5] | fh[6] | fh[7]) & 0x80) ? be32(fh + 4) : syncsafe(fh + 4);
    const int fl = ver >= 3 ? fh[9] : 0;
    if (size == 0) continue;
    if (size > r.end - r.pos) break;
    bool isTxxx = !memcmp(fh, ver == 2 ? "TXX" : "TXXX", idLen);
    if (!isTxxx || (ver == 3 && (fl & 0xC0)) || (ver == 4 && (fl & 0x0C))) {
      if (!skip(r, size)) break;
      continue;
    }
    uint32_t left = size, extra = 0;
    if (ver == 3 && (fl & 0x20)) extra += 1;
    if (ver == 4 && (fl & 0x40)) extra += 1;
    if (ver == 4 && (fl & 0x01)) extra += 4;
    if (left < extra + 1) { if (!skip(r, left)) break; continue; }
    if (extra && !skip(r, extra)) break;
    left -= extra;
    int enc = getByte(r);
    if (enc < 0) break;
    left--;
    uint32_t take = left > (uint32_t)RAW_MAX ? (uint32_t)RAW_MAX : left;
    if (!getBytes(r, raw, take)) break;
    if (left > take && !skip(r, left - take)) break;
    int n = (int)take;
    if (ver == 4 && ((fl & 0x02) || allUnsync4)) {
      int w = 0;
      for (int i = 0; i < n; i++) {
        raw[w++] = raw[i];
        if (raw[i] == 0xFF && i + 1 < n && raw[i + 1] == 0) i++;
      }
      n = w;
    }
    // 説明 \0 値(UTF-16 は \0\0)
    int sep = -1, valAt = 0;
    if (enc == 1 || enc == 2) {
      for (int i = 0; i + 1 < n; i += 2) if (!raw[i] && !raw[i + 1]) { sep = i; valAt = i + 2; break; }
    } else {
      for (int i = 0; i < n; i++) if (!raw[i]) { sep = i; valAt = i + 1; break; }
    }
    if (sep < 0) continue;
    char key[32], val[24];
    decodeText(enc, raw, sep, key, sizeof(key));
    decodeText(enc, raw + valAt, n - valAt, val, sizeof(val));
    gainPut(out, key, val);
  }
}

// APEv2: ファイルの終わり(ID3v1 があればその前)のフッタから読む
static void gainApe(ReadAt rd, void* ctx, uint32_t size, Gain* out, uint8_t* work) {
  uint8_t* b = work + RBUF;
  for (int t = 0; t < 2; t++) {
    uint32_t tail = t == 0 ? 0 : 128;
    if (size < tail + 32) return;
    uint32_t foot = size - tail - 32;
    if (rd(ctx, foot, b, 32) != 32 || memcmp(b, "APETAGEX", 8)) continue;
    uint32_t tagSize = le32(b + 12), items = le32(b + 16);
    if (tagSize < 32 || tagSize > foot + 32 || tagSize > 1024 * 1024) return;
    uint32_t p = foot + 32 - tagSize;
    if (items > 256) items = 256;
    for (uint32_t i = 0; i < items && p + 9 <= foot; i++) {
      int got = rd(ctx, p, b, 8 + 40);
      if (got < 10) return;
      uint32_t vsize = le32(b), flags = le32(b + 4);
      int k = 8;
      while (k < got && b[k]) k++;
      if (k >= got) return;                    // 名前が長すぎる・おかしい
      uint32_t klen = k - 8;
      uint32_t vpos = p + 8 + klen + 1;
      if (vsize > foot - (vpos > foot ? foot : vpos) || vpos > foot) return;
      if (klen < 32 && vsize < 24 && ((flags >> 1) & 3) == 0) {
        char key[32], val[24];
        memcpy(key, b + 8, klen);
        key[klen] = 0;
        if (vsize == 0 || rd(ctx, vpos, (uint8_t*)val, (int)vsize) == (int)vsize) {
          val[vsize] = 0;
          gainPut(out, key, val);
        }
      }
      p = vpos + vsize;
    }
    return;
  }
}

void readGain(ReadAt rd, void* ctx, uint32_t size, bool wav, Gain* out, uint8_t* work) {
  memset(out, 0, sizeof(*out));
  if (!wav) {
    gainId3(rd, ctx, 0, size, out, work);
    if (!out->hasTrack || !out->hasAlbum) gainApe(rd, ctx, size, out, work);
    return;
  }
  uint8_t h[12];
  bool be;
  if (!chunkFile(rd, ctx, size, &be)) return;   // step109: AIFF も
  uint32_t pos = 12;
  for (int count = 0; count < 64 && pos + 8 <= size; count++) {
    if (rd(ctx, pos, h, 8) != 8) return;
    uint32_t cs = be ? be32(h + 4) : le32(h + 4), body = pos + 8;
    if (cs > size - body) cs = size - body;
    if ((!memcmp(h, "id3 ", 4) || !memcmp(h, "ID3 ", 4)) && cs >= 10) gainId3(rd, ctx, body, body + cs, out, work);
    uint32_t next = body + cs + (cs & 1);
    if (next <= pos) return;
    pos = next;
  }
}

// ---------------- step58: アルバムアート ----------------

static bool artId3(ReadAt rd, void* ctx, uint32_t base, uint32_t limit, uint32_t* off, uint32_t* len, uint8_t* work) {
  uint8_t h[10];
  if (limit < base + 10 || rd(ctx, base, h, 10) != 10) return false;
  if (memcmp(h, "ID3", 3) || h[3] < 2 || h[3] > 4 || h[4] == 0xFF) return false;
  if ((h[6] | h[7] | h[8] | h[9]) & 0x80) return false;
  const int ver = h[3], flags = h[5];
  if (flags & 0x80) return false;              // タグ全体が非同期化されていると、画像がファイルにそのまま並んでいない
  if (ver == 2 && (flags & 0x40)) return false;
  uint32_t end = base + 10 + syncsafe(h + 6);
  if (end > limit) end = limit;
  Rd r = { rd, ctx, base + 10, end, work, 0, 0, false, false };
  uint8_t* raw = work + RBUF;
  if (ver >= 3 && (flags & 0x40)) {
    uint8_t e[4];
    if (!getBytes(r, e, 4)) return false;
    uint32_t es = ver == 3 ? be32(e) : syncsafe(e);
    if (ver == 4) es = es >= 4 ? es - 4 : 0;
    if (!skip(r, es)) return false;
  }
  const int hdrLen = ver == 2 ? 6 : 10, idLen = ver == 2 ? 3 : 4;
  bool found = false;
  for (int count = 0; count < 300; count++) {
    uint8_t fh[10];
    if (r.end - r.pos < (uint32_t)hdrLen || !getBytes(r, fh, hdrLen)) break;
    if (fh[0] == 0) break;
    bool idOk = true;
    for (int i = 0; i < idLen; i++) if (!((fh[i] >= 'A' && fh[i] <= 'Z') || (fh[i] >= '0' && fh[i] <= '9'))) idOk = false;
    if (!idOk) break;
    uint32_t size;
    if (ver == 2) size = ((uint32_t)fh[3] << 16) | ((uint32_t)fh[4] << 8) | fh[5];
    else if (ver == 3) size = be32(fh + 4);
    else size = ((fh[4] | fh[5] | fh[6] | fh[7]) & 0x80) ? be32(fh + 4) : syncsafe(fh + 4);
    const int fl = ver >= 3 ? fh[9] : 0;
    if (size == 0) continue;
    if (size > r.end - r.pos) break;
    if (!memcmp(fh, ver == 2 ? "PIC" : "APIC", idLen)) {
      uint32_t extra = 0;
      bool bad = false;
      if (ver == 3) { bad = fl & 0xC0; if (fl & 0x20) extra = 1; }
      if (ver == 4) { bad = fl & 0x0E; if (fl & 0x40) extra += 1; if (fl & 0x01) extra += 4; }
      if (!bad && size > extra + 4) {
        uint32_t p = r.pos + extra, avail = size - extra;
        int want = avail < 256 ? (int)avail : 256;
        if (rd(ctx, p, raw, want) == want) {
          int i = 0, enc = raw[i++];
          if (ver == 2) i += 3;                // 形式 3文字
          else { while (i < want && raw[i]) i++; i++; }   // MIME \0
          if (i < want) {
            int type = raw[i++];
            bool ok = false;
            if (enc == 1 || enc == 2) {        // 説明 \0\0
              for (; i + 1 < want; i += 2) if (!raw[i] && !raw[i + 1]) { i += 2; ok = true; break; }
            } else {
              for (; i < want; i++) if (!raw[i]) { i++; ok = true; break; }
            }
            // step113: JPEG(FF D8 FF)と PNG(89 'P' 'N' 'G')
            if (ok && i + 4 <= want && ((raw[i] == 0xFF && raw[i + 1] == 0xD8 && raw[i + 2] == 0xFF) ||
                                        (raw[i] == 0x89 && raw[i + 1] == 'P' && raw[i + 2] == 'N' && raw[i + 3] == 'G'))) {
              if (!found || type == 3) { *off = p + i; *len = avail - i; found = true; }
              if (type == 3) return true;
            }
          }
        }
      }
    }
    if (!skip(r, size)) break;
  }
  return found;
}

bool findArt(ReadAt rd, void* ctx, uint32_t size, bool wav, uint32_t* off, uint32_t* len, uint8_t* work) {
  *off = *len = 0;
  if (!wav) return artId3(rd, ctx, 0, size, off, len, work);
  uint8_t h[12];
  bool be;
  if (!chunkFile(rd, ctx, size, &be)) return false;   // step109: AIFF も
  uint32_t pos = 12;
  for (int count = 0; count < 64 && pos + 8 <= size; count++) {
    if (rd(ctx, pos, h, 8) != 8) return false;
    uint32_t cs = be ? be32(h + 4) : le32(h + 4), body = pos + 8;
    if (cs > size - body) cs = size - body;
    if ((!memcmp(h, "id3 ", 4) || !memcmp(h, "ID3 ", 4)) && cs >= 10 && artId3(rd, ctx, body, body + cs, off, len, work)) return true;
    uint32_t next = body + cs + (cs & 1);
    if (next <= pos) return false;
    pos = next;
  }
  return false;
}

}  // namespace tg
