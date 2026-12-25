// step45: 曲のファイルに入っているタグ(曲名・アーティスト・アルバムなど)を読む
// Arduino に依存しない(ファイルは「pos から n バイト読む」関数を渡してもらう)。
//
// 読めるもの:
//   MP3: 頭の ID3v2.2 / 2.3 / 2.4(非同期化・拡張ヘッダ・フレームごとの飾りにも対応。圧縮・暗号化されたフレームは飛ばす)、
//        無い項目は終わりの ID3v1 / v1.1(128 バイト)から
//   WAV: LIST チャンクの INFO(INAM・IART・IPRD・ITRK など)、"id3 " チャンク(中身は ID3v2)
//   step109: AIFF(.aif / .aiff / .aifc)も WAV と同じ関数(readWav・readGain・findArt の wav = true)で読む。
//            "ID3 " チャンク(ID3v2)と NAME(曲名)・AUTH(作った人)。未検証
// 文字: どれも UTF-8 にして返す
//   ID3v2 の UTF-16(BOM あり・なし、サロゲートも)・UTF-8 はそのまま変える。
//   「ISO-8859-1」と書いてあるもの・ID3v1・WAV は、日本のファイルでは Shift_JIS のことが多いので、中身を見て決める:
//     全部 ASCII → そのまま / UTF-8 として正しい → UTF-8 / Shift_JIS(CP932)として正しい → Shift_JIS / どれでもない → ISO-8859-1
//   Shift_JIS → Unicode の表は sjis_table.cpp(tools/make_sjis_table.py が作る。約22KB、フラッシュに置かれる)
#pragma once
#include <stdint.h>

namespace tg {

const int TEXT_MAX = 128;              // 1項目のバイト数(終わりの \0 を含む。長いものは字の切れ目で切る)
const int WORK_BYTES = 1024;           // 呼ぶ側が用意する作業用メモリ(PSRAM でよい)

struct Info {
  char title[TEXT_MAX];                // 曲名(無ければ空)
  char artist[TEXT_MAX];               // アーティスト
  char album[TEXT_MAX];                // アルバム
  char albumArtist[TEXT_MAX];          // アルバムのアーティスト(TPE2。目録で使う)
  uint16_t track;                      // 曲順(無ければ 0)
  uint16_t disc;                       // ディスクの番号(無ければ 0)
  uint8_t  source;                     // どこから読んだか(下の SRC_xxx を足したもの。確かめる用)
};
const uint8_t SRC_ID3V2 = 1, SRC_ID3V1 = 2, SRC_RIFF = 4;

// ファイルの pos バイト目から n バイトを buf に読む。読めたバイト数を返す(終わりなら少ない・0、失敗は 0 以下)
typedef int (*ReadAt)(void* ctx, uint32_t pos, uint8_t* buf, int n);

// タグを読む。size はファイルの大きさ、work は WORK_BYTES バイト。何か 1つでも読めたら true。out はいつも初期化される
bool readMp3(ReadAt rd, void* ctx, uint32_t size, Info* out, uint8_t* work);
bool readWav(ReadAt rd, void* ctx, uint32_t size, Info* out, uint8_t* work);

// step58: ID3v2 の画像(APIC / PIC)のうち JPEG を探す。表紙(種類 3)を優先し、無ければ最初の JPEG。
// 見つかれば true、off = ファイルの中の JPEG の頭、len = 大きさ。非同期化・圧縮・暗号化された画像と PNG は読まない
bool findArt(ReadAt rd, void* ctx, uint32_t size, bool wav, uint32_t* off, uint32_t* len, uint8_t* work);

// step57: ReplayGain の値。peak は 1.0 = フルスケール(無ければ 0)
struct Gain {
  bool  hasTrack, hasAlbum;
  float track, album;                  // dB
  float trackPeak, albumPeak;
};
// ID3v2 の TXXX(replaygain_track_gain など)と APEv2 タグから読む(WAV は "id3 " チャンク)。無ければ hasTrack・hasAlbum が false
void readGain(ReadAt rd, void* ctx, uint32_t size, bool wav, Gain* out, uint8_t* work);

// 文字を UTF-8 にする(確かめる用にも外へ出してある)。enc は ID3v2 の番号(0 = 中身を見て決める、1 = UTF-16、2 = UTF-16BE、3 = UTF-8)。
// out は outMax バイト(\0 を含む)。書いたバイト数(\0 を含まない)を返す
int decodeText(int enc, const uint8_t* src, int n, char* out, int outMax);

// Shift_JIS(CP932)の 2バイト → Unicode。無い字は 0
uint16_t sjisToUnicode(uint8_t lead, uint8_t trail);

}  // namespace tg
