// step46: 目録を作る・書く・読む(説明は catalog.h)
#pragma GCC optimize("O2")
#include "catalog.h"
#include <string.h>

namespace cat {

static const uint32_t NONE = 0xFFFFFFFFu;

// ---------------- 比べ方 ----------------

static inline int fold(unsigned char c) { return c >= 'A' && c <= 'Z' ? c + 32 : c; }

int compareNames(const char* a, const char* b) {
  for (;; a++, b++) {
    int x = fold((unsigned char)*a), y = fold((unsigned char)*b);
    if (x != y) return x < y ? -1 : 1;
    if (x == 0) return 0;
  }
}

// ---------------- 作る ----------------

void begin(Builder& b) {
  b.poolLen = 0;
  if (b.poolCap > 0) { b.pool[0] = 0; b.poolLen = 1; }           // 位置 0 は空の文字
  b.nTracks = b.nDirs = 0;
  b.lastArtist = b.lastGArtist = b.lastAlbum = NONE;
  b.full = false;
  b.nArtists = b.nAlbums = 0;
}

// 文字を積んで位置を返す。last が同じ文字ならそれを使う。入りきらなければ NONE
static uint32_t addStr(Builder& b, const char* s, uint32_t* last) {
  if (!s || !s[0]) return 0;
  if (last && *last != NONE && !strcmp(b.pool + *last, s)) return *last;
  uint32_t n = (uint32_t)strlen(s) + 1;
  if (b.poolLen + n > b.poolCap) { b.full = true; return NONE; }
  uint32_t at = b.poolLen;
  memcpy(b.pool + at, s, n);
  b.poolLen += n;
  if (last) *last = at;
  return at;
}

int addDir(Builder& b, const char* path) {
  if (b.nDirs >= b.maxDirs || b.nDirs >= 65535) { b.full = true; return -1; }
  uint32_t at = addStr(b, path, nullptr);
  if (at == NONE) return -1;
  b.dirs[b.nDirs] = at;
  return (int)b.nDirs++;
}

bool addTrack(Builder& b, int dir, const char* name, uint32_t size, uint32_t mtime, const char* title, const char* artist,
              const char* gartist, const char* album, int disc, int track) {
  if (dir < 0 || (uint32_t)dir >= b.nDirs) return false;
  if (b.nTracks >= b.maxTracks || b.nTracks >= MAX_TRACKS) { b.full = true; return false; }
  const uint32_t keep = b.poolLen;                               // 途中で入りきらなくなったら、積んだ文字を戻す
  const uint32_t la = b.lastArtist, lg = b.lastGArtist, ll = b.lastAlbum;
  BTrack t;
  t.name = addStr(b, name, nullptr);
  t.title = addStr(b, title, nullptr);
  t.gartist = addStr(b, gartist, &b.lastGArtist);
  t.artist = (artist && gartist && !strcmp(artist, gartist)) ? t.gartist : addStr(b, artist, &b.lastArtist);
  t.album = addStr(b, album, &b.lastAlbum);
  if (t.name == NONE || t.title == NONE || t.gartist == NONE || t.artist == NONE || t.album == NONE) {
    b.poolLen = keep;
    b.lastArtist = la; b.lastGArtist = lg; b.lastAlbum = ll;
    return false;
  }
  t.size = size;
  t.mtime = mtime;
  t.dir = (uint16_t)dir;
  t.track = (uint16_t)(track < 0 ? 0 : track > 65535 ? 65535 : track);
  t.disc = (uint8_t)(disc < 0 ? 0 : disc > 255 ? 255 : disc);
  b.tracks[b.nTracks++] = t;
  return true;
}

static inline bool sameArtist(const Builder& b, const BTrack& x, const BTrack& y) {
  return x.gartist == y.gartist || compareNames(b.pool + x.gartist, b.pool + y.gartist) == 0;
}
static inline bool sameAlbum(const Builder& b, const BTrack& x, const BTrack& y) {
  return sameArtist(b, x, y) && (x.album == y.album || compareNames(b.pool + x.album, b.pool + y.album) == 0);
}

// 並べる順で x が y より前なら負
static int compareTracks(const Builder& b, uint16_t ix, uint16_t iy) {
  const BTrack& x = b.tracks[ix];
  const BTrack& y = b.tracks[iy];
  int c = x.gartist == y.gartist ? 0 : compareNames(b.pool + x.gartist, b.pool + y.gartist);
  if (c) return c;
  c = x.album == y.album ? 0 : compareNames(b.pool + x.album, b.pool + y.album);
  if (c) return c;
  if (x.disc != y.disc) return x.disc < y.disc ? -1 : 1;
  if (x.track != y.track) return x.track < y.track ? -1 : 1;
  c = compareNames(b.pool + x.name, b.pool + y.name);
  if (c) return c;
  return ix < iy ? -1 : ix > iy ? 1 : 0;                         // 全部同じなら足した順(いつも同じ結果になるように)
}

void sort(Builder& b) {
  const uint32_t n = b.nTracks;
  for (uint32_t i = 0; i < n; i++) b.order[i] = (uint16_t)i;
  // シェルソート(作業用のメモリもスタックも使わない)
  static const uint32_t GAPS[] = { 40423, 17961, 7983, 3548, 1577, 701, 301, 132, 57, 23, 10, 4, 1 };
  for (uint32_t g = 0; g < sizeof(GAPS) / sizeof(GAPS[0]); g++) {
    const uint32_t gap = GAPS[g];
    if (gap >= n) continue;
    for (uint32_t i = gap; i < n; i++) {
      const uint16_t v = b.order[i];
      uint32_t j = i;
      while (j >= gap && compareTracks(b, b.order[j - gap], v) > 0) {
        b.order[j] = b.order[j - gap];
        j -= gap;
      }
      b.order[j] = v;
    }
  }
  b.nArtists = b.nAlbums = 0;
  for (uint32_t i = 0; i < n; i++) {
    const BTrack& cur = b.tracks[b.order[i]];
    const bool newArtist = i == 0 || !sameArtist(b, b.tracks[b.order[i - 1]], cur);
    const bool newAlbum = newArtist || !sameAlbum(b, b.tracks[b.order[i - 1]], cur);
    if (newArtist) b.nArtists++;
    if (newAlbum) b.nAlbums++;
  }
}

uint32_t fileBytes(const Builder& b) {
  return HEADER_BYTES + b.nDirs * DIR_BYTES + b.nArtists * ARTIST_BYTES + b.nAlbums * ALBUM_BYTES + b.nTracks * TRACK_BYTES + b.poolLen;
}

// 少しためてから書く
struct Writer {
  WriteFn wr;
  void*   ctx;
  uint8_t buf[256];
  uint32_t n;
  bool    ok;
};
static void flush(Writer& w) {
  if (w.n && w.ok && !w.wr(w.ctx, w.buf, w.n)) w.ok = false;
  w.n = 0;
}
static void put8(Writer& w, uint32_t v) {
  if (w.n >= sizeof(w.buf)) flush(w);
  w.buf[w.n++] = (uint8_t)v;
}
static void put16(Writer& w, uint32_t v) { put8(w, v); put8(w, v >> 8); }
static void put32(Writer& w, uint32_t v) { put16(w, v); put16(w, v >> 16); }

bool write(Builder& b, WriteFn wr, void* ctx) {
  Writer w;
  w.wr = wr; w.ctx = ctx; w.n = 0; w.ok = true;
  const uint32_t n = b.nTracks;
  for (int i = 0; i < 8; i++) put8(w, (uint8_t)CATALOG_MAGIC[i]);
  put32(w, HEADER_BYTES);
  put32(w, b.nDirs); put32(w, b.nArtists); put32(w, b.nAlbums); put32(w, n); put32(w, b.poolLen);
  put32(w, 0); put32(w, 0);
  for (uint32_t i = 0; i < b.nDirs; i++) put32(w, b.dirs[i]);
  // アーティスト
  {
    uint32_t album = 0, firstAlbum = 0, name = 0;
    for (uint32_t i = 0; i < n; i++) {
      const BTrack& cur = b.tracks[b.order[i]];
      const bool newArtist = i == 0 || !sameArtist(b, b.tracks[b.order[i - 1]], cur);
      const bool newAlbum = newArtist || !sameAlbum(b, b.tracks[b.order[i - 1]], cur);
      if (newArtist) {
        if (i > 0) { put32(w, name); put16(w, firstAlbum); put16(w, album - firstAlbum); }
        firstAlbum = album;
        name = cur.gartist;
      }
      if (newAlbum) album++;
    }
    if (n > 0) { put32(w, name); put16(w, firstAlbum); put16(w, album - firstAlbum); }
  }
  // アルバム
  {
    uint32_t artist = 0, firstTrack = 0, name = 0;
    for (uint32_t i = 0; i < n; i++) {
      const BTrack& cur = b.tracks[b.order[i]];
      const bool newArtist = i == 0 || !sameArtist(b, b.tracks[b.order[i - 1]], cur);
      const bool newAlbum = newArtist || !sameAlbum(b, b.tracks[b.order[i - 1]], cur);
      if (newAlbum) {
        if (i > 0) { put32(w, name); put16(w, artist); put16(w, i - firstTrack); put32(w, firstTrack); }
        if (newArtist && i > 0) artist++;
        firstTrack = i;
        name = cur.album;
      }
    }
    if (n > 0) { put32(w, name); put16(w, artist); put16(w, n - firstTrack); put32(w, firstTrack); }
  }
  // 曲
  {
    uint32_t album = 0;
    for (uint32_t i = 0; i < n; i++) {
      const BTrack& cur = b.tracks[b.order[i]];
      if (i > 0 && !sameAlbum(b, b.tracks[b.order[i - 1]], cur)) album++;
      put32(w, cur.title); put32(w, cur.artist); put32(w, cur.name); put32(w, cur.size); put32(w, cur.mtime);
      put16(w, cur.dir); put16(w, album); put16(w, cur.track); put8(w, cur.disc); put8(w, 0);
    }
  }
  flush(w);
  // 文字(大きいので、そのまま少しずつ渡す)
  for (uint32_t at = 0; w.ok && at < b.poolLen;) {
    uint32_t k = b.poolLen - at;
    if (k > 4096) k = 4096;
    if (!wr(ctx, b.pool + at, k)) w.ok = false;
    at += k;
  }
  return w.ok;
}

// ---------------- 読む ----------------

static inline uint32_t le16(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); }
static inline uint32_t le32(const uint8_t* p) { return le16(p) | (le16(p + 2) << 16); }

bool open(View& v, const uint8_t* p, uint32_t len) {
  memset(&v, 0, sizeof(v));
  if (!p || len < HEADER_BYTES || memcmp(p, CATALOG_MAGIC, 8) || le32(p + 8) != HEADER_BYTES) return false;
  v.p = p; v.len = len;
  v.nDirs = le32(p + 12); v.nArtists = le32(p + 16); v.nAlbums = le32(p + 20); v.nTracks = le32(p + 24); v.strBytes = le32(p + 28);
  if (v.nDirs > 65535 || v.nTracks > MAX_TRACKS || v.nAlbums > v.nTracks || v.nArtists > v.nAlbums || v.strBytes == 0 || v.strBytes > len) return false;
  uint32_t need = HEADER_BYTES + v.nDirs * DIR_BYTES + v.nArtists * ARTIST_BYTES + v.nAlbums * ALBUM_BYTES + v.nTracks * TRACK_BYTES + v.strBytes;
  if (need != len) return false;
  v.dirs = p + HEADER_BYTES;
  v.artists = v.dirs + v.nDirs * DIR_BYTES;
  v.albums = v.artists + v.nArtists * ARTIST_BYTES;
  v.tracks = v.albums + v.nAlbums * ALBUM_BYTES;
  v.str = (const char*)(v.tracks + v.nTracks * TRACK_BYTES);
  if (v.str[0] != 0 || v.str[v.strBytes - 1] != 0) return false;   // 頭は空の文字、終わりは \0
  return true;
}

static const char* strAt(const View& v, uint32_t off) { return off < v.strBytes ? v.str + off : nullptr; }

const char* dirPath(const View& v, uint32_t i) {
  return i < v.nDirs ? strAt(v, le32(v.dirs + i * DIR_BYTES)) : nullptr;
}

bool artist(const View& v, uint32_t i, Artist& out) {
  if (i >= v.nArtists) return false;
  const uint8_t* r = v.artists + i * ARTIST_BYTES;
  out.name = strAt(v, le32(r));
  out.firstAlbum = le16(r + 4);
  out.nAlbums = le16(r + 6);
  return out.name != nullptr;
}

bool album(const View& v, uint32_t i, Album& out) {
  if (i >= v.nAlbums) return false;
  const uint8_t* r = v.albums + i * ALBUM_BYTES;
  out.name = strAt(v, le32(r));
  out.artist = le16(r + 4);
  out.nTracks = le16(r + 6);
  out.firstTrack = le32(r + 8);
  return out.name != nullptr;
}

bool track(const View& v, uint32_t i, Track& out) {
  if (i >= v.nTracks) return false;
  const uint8_t* r = v.tracks + i * TRACK_BYTES;
  out.title = strAt(v, le32(r));
  out.artist = strAt(v, le32(r + 4));
  out.name = strAt(v, le32(r + 8));
  out.size = le32(r + 12);
  out.mtime = le32(r + 16);
  out.dir = le16(r + 20);
  out.album = le16(r + 22);
  out.track = le16(r + 24);
  out.disc = r[26];
  return out.title && out.artist && out.name;
}

const char* check(const View& v) {
  for (uint32_t i = 0; i < v.nDirs; i++) if (!dirPath(v, i)) return "dir";
  uint32_t nextAlbum = 0;
  Artist prevA;
  for (uint32_t i = 0; i < v.nArtists; i++) {
    Artist a;
    if (!artist(v, i, a)) return "artist";
    if (a.firstAlbum != nextAlbum || a.nAlbums == 0) return "artist-albums";
    if (i > 0 && compareNames(prevA.name, a.name) >= 0) return "artist-order";
    nextAlbum += a.nAlbums;
    prevA = a;
  }
  if (nextAlbum != v.nAlbums) return "album-count";
  uint32_t nextTrack = 0;
  for (uint32_t ai = 0; ai < v.nArtists; ai++) {
    Artist a;
    artist(v, ai, a);
    Album prevL;
    for (uint32_t k = 0; k < a.nAlbums; k++) {
      Album l;
      if (!album(v, a.firstAlbum + k, l)) return "album";
      if (l.artist != ai) return "album-artist";
      if (l.firstTrack != nextTrack || l.nTracks == 0) return "album-tracks";
      if (k > 0 && compareNames(prevL.name, l.name) >= 0) return "album-order";
      Track prevT;
      for (uint32_t j = 0; j < l.nTracks; j++) {
        Track t;
        if (!track(v, l.firstTrack + j, t)) return "track";
        if (t.album != a.firstAlbum + k) return "track-album";
        if (t.dir >= v.nDirs) return "track-dir";
        if (j > 0) {
          if (prevT.disc > t.disc) return "track-order";
          if (prevT.disc == t.disc && prevT.track > t.track) return "track-order";
          if (prevT.disc == t.disc && prevT.track == t.track && compareNames(prevT.name, t.name) > 0) return "track-order";
        }
        prevT = t;
      }
      nextTrack += l.nTracks;
      prevL = l;
    }
  }
  if (nextTrack != v.nTracks) return "track-count";
  return nullptr;
}

}  // namespace cat
