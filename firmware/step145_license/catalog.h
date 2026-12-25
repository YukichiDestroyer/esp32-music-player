// step46: 目録(SD 全体の曲を、アーティスト → アルバム → 曲 の順に並べた 1つのファイル)
// Arduino に依存しない。メモリは呼ぶ側が用意する(PSRAM でよい)。
//
// 作り方(Builder):
//   begin → フォルダごとに addDir、曲ごとに addTrack(曲名・アーティストなどは呼ぶ側がタグから決めて渡す)→ sort → write
//   並べる順: アーティスト(アルバムのアーティストがあればそれ)→ アルバム → ディスク → 曲順 → ファイル名。
//   英字の大文字・小文字は区別しない。それ以外は UTF-8 のバイトの順(漢字は文字コードの順)
// 読み方(View): ファイルを丸ごとメモリに読んでから open。アーティスト・アルバム・曲を番号で取り出せる
//
// ファイルの形(数は全部リトルエンディアン。CATALOG_MAGIC が違えば読まない):
//   Header(40 バイト)
//   フォルダ   nDirs    × 4:  パスの文字の位置
//   アーティスト nArtists × 8:  名前の位置(4)、最初のアルバムの番号(2)、アルバムの数(2)
//   アルバム   nAlbums  × 12: 名前の位置(4)、アーティストの番号(2)、曲の数(2)、最初の曲の番号(4)
//   曲         nTracks  × 28: 曲名(4)、曲のアーティスト(4)、ファイル名(4)、ファイルの大きさ(4)、更新日時(4)、
//                              フォルダの番号(2)、アルバムの番号(2)、曲順(2)、ディスク(1)、予備(1)
//   文字       strBytes:      \0 で終わる UTF-8 が並ぶ(上の「位置」はこの頭からのバイト数)
// 曲の「大きさ」はファイルの大きさ。「更新日時」は今は使っていない(いつも 0。調べると遅いので)
#pragma once
#include <stdint.h>

namespace cat {

const char CATALOG_MAGIC[8] = { 'E', 'S', 'P', 'C', 'A', 'T', '0', '1' };
const uint32_t HEADER_BYTES = 40, DIR_BYTES = 4, ARTIST_BYTES = 8, ALBUM_BYTES = 12, TRACK_BYTES = 28;
const uint32_t MAX_TRACKS = 65000;     // 番号を 16ビットで持つ所があるので

// ---------------- 作る ----------------

struct BTrack {                        // 作っている途中の 1曲(文字は pool の中の位置)
  uint32_t title, artist, gartist, album, name;
  uint32_t size, mtime;
  uint16_t dir, track;
  uint8_t  disc;
};

struct Builder {
  char*     pool;      uint32_t poolCap, poolLen;     // 文字を積む所
  BTrack*   tracks;    uint32_t maxTracks, nTracks;
  uint32_t* dirs;      uint32_t maxDirs, nDirs;       // フォルダのパスの位置
  uint16_t* order;                                    // 並べた順(maxTracks 個)
  uint32_t  lastArtist, lastGArtist, lastAlbum;       // 直前に積んだ文字(同じなら積み直さない)
  bool      full;                                     // 入りきらなかった(曲・フォルダ・文字のどれか)
  uint32_t  nArtists, nAlbums;                        // sort の後で入る
};

// pool(poolCap バイト)・tracks(maxTracks 個)・dirs(maxDirs 個)・order(maxTracks 個)を入れてから呼ぶ
void begin(Builder& b);
// フォルダを足す。番号を返す(入りきらなければ -1)
int  addDir(Builder& b, const char* path);
// 曲を足す。gartist = 並べるときのアーティスト(アルバムのアーティストがあればそれ)。入りきらなければ false
bool addTrack(Builder& b, int dir, const char* name, uint32_t size, uint32_t mtime, const char* title, const char* artist,
              const char* gartist, const char* album, int disc, int track);
// 並べて、アーティスト・アルバムの数を数える
void sort(Builder& b);
// ファイルに書く(頭から順に write を呼ぶ)。全部書けたら true
typedef bool (*WriteFn)(void* ctx, const void* data, uint32_t n);
bool write(Builder& b, WriteFn wr, void* ctx);
// 書いたときのファイルの大きさ
uint32_t fileBytes(const Builder& b);

// ---------------- 読む ----------------

struct View {
  const uint8_t* p;
  uint32_t len;
  uint32_t nDirs, nArtists, nAlbums, nTracks, strBytes;
  const uint8_t* dirs; const uint8_t* artists; const uint8_t* albums; const uint8_t* tracks; const char* str;
};
struct Artist { const char* name; uint32_t firstAlbum, nAlbums; };
struct Album  { const char* name; uint32_t artist, nTracks, firstTrack; };
struct Track  { const char* title; const char* artist; const char* name; uint32_t size, mtime, dir, album, track, disc; };

// メモリに読んだ目録(p、len バイト)を開く。形がおかしければ false
bool open(View& v, const uint8_t* p, uint32_t len);
const char* dirPath(const View& v, uint32_t i);
bool artist(const View& v, uint32_t i, Artist& out);
bool album(const View& v, uint32_t i, Album& out);
bool track(const View& v, uint32_t i, Track& out);
// 中身のつじつまが合っているか全部見る(番号・位置の範囲、数の合計、並び順)。おかしければ、最初に見つけた理由(英字の短い言葉)を返す。合っていれば nullptr
const char* check(const View& v);

// 並べるときの比べ方(英字の大文字・小文字を区別しない。同じなら 0)
int compareNames(const char* a, const char* b);

}  // namespace cat
