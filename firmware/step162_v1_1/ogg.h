// step107: Ogg Vorbis(.ogg)・Ogg Opus(.opus / .ogg)を読む(Arduino に依存しない。メモリは ESP32 の heap_caps で PSRAM から取る)
// 動作確認済み(2026-12-11 実機)
// step112: タグの絵(METADATA_BLOCK_PICTURE・COVERART)を readArt で読む。動作確認済み(2026-12-12 実機)
// step113: PNG の絵も返す(呼ぶ側は頭の 4バイトで JPEG か PNG かを見る)。動作確認済み(2026-12-12 実機)
//   Vorbis を音にするのは stb_vorbis(stb_vorbis_impl.h。public domain の v1.25。スタックの配列 3つを小さくしただけ。ファイルの読み方は ogg.cpp で差し替える)
//   Opus を音にするのは本家 libopus 1.5.2(src/opus/。固定小数点・デコードだけ。tools/vendor_opus.py で写した。BSD ライセンス)
//   入れ物(Ogg のページ)とタグ(Vorbis コメント・OpusTags)は ogg.cpp で読む。Opus の飛ぶ・長さ・頭の捨てる分(pre-skip)も ogg.cpp
//   対応: Vorbis(44.1kHz・48kHz)、Opus(出る音はいつも 48kHz)。モノラル / ステレオ。出る音が鳴らせる周波数かは呼ぶ側が見る
//   非対応: 3チャンネル以上・Ogg FLAC・つなげた Ogg(1つ目の曲だけ)・
//           Opus の頭が 0 から始まらないもの(途中から切り出したもの。長さが少しずれる)
//   ファイルは「pos から n バイト読む」関数(tg::ReadAt)で渡す
#pragma once
#include <stdint.h>
#include "tags.h"

namespace ogv {

const int MAX_FRAMES = 2048;           // 1回の next で出る最大(1チャンネルあたり)
const uint32_t WORK_BYTES = 256 * 1024;   // 作業用(PSRAM)。Vorbis は stb_vorbis の表とデコードの途中、Opus はデコーダー・パケット・音・疑似スタック

enum Codec : uint8_t { NONE = 0, VORBIS = 1, OPUS = 2 };

struct Info {
  uint8_t  codec;                      // Codec
  uint8_t  channels;
  uint32_t rate;                       // 出る音の周波数(Opus はいつも 48000)
  uint32_t inputRate;                  // Opus: 元の音の周波数(表示だけ。0 = 書いていない)。Vorbis は rate と同じ
  uint32_t nominalBitrate;             // Vorbis: 0 = 書いていない。Opus: 0
  uint32_t audioStart;                 // ヘッダーの後ろ = 音の頭のページ
  uint32_t serial;                     // Ogg の流れの番号(最初のページ)
  uint16_t preSkip;                    // Opus: 頭で捨てるサンプル数(48kHz)
  int16_t  outputGain;                 // Opus: ヘッダーの音量(dB × 256)。デコーダーが掛ける
};

// 頭のヘッダーを確かめる。true なら Vorbis か Opus の Ogg として読めた(周波数などが鳴らせるかは Decoder::open が見る)
bool parseInfo(tg::ReadAt rd, void* ctx, uint32_t size, Info* out);
const char* codecName(uint8_t c);

class Decoder {
public:
  bool begin();                        // メモリを取る(PSRAM)
  void end();
  // Vorbis: 表を作り、曲の長さを調べる。Opus: デコーダーを用意して、最後のページから長さを調べる。false なら非対応(why に理由)
  bool open(tg::ReadAt rd, void* ctx, uint32_t size);
  void close();
  uint8_t  codec() const { return cdc; }
  uint32_t rate() const { return outRate; }
  int      channels() const { return outCh; }
  uint64_t total() const { return totalOut; }   // 曲の長さ(1チャンネルのサンプル数。Opus は pre-skip を引いた後)
  void rewind();
  // 次の音を出す。戻り値 = 1チャンネルのサンプル数(MAX_FRAMES まで)、0 = 終わり
  int  next();
  const int16_t* pcm() const { return outPtr; }   // チャンネルが交互に並んだ 16bit
  // target サンプル目から出るようにする(ずれない)
  bool seek(uint64_t target);
  uint32_t errors = 0;                 // デコーダーが返したエラーの数(確かめる用)
  uint32_t memUsed = 0;                // 作業用のうち使った大きさ(Vorbis: 表 + デコードの途中。Opus: 疑似スタックを除く)
  long     stackPeak() const;          // Opus: 疑似スタックを一番深く使った大きさ(この Decoder を最後に使ったタスクの分)
  uint32_t stackBytes = 0;             // Opus: 疑似スタックの大きさ
  const char* why = "";

  struct Src {                         // ファイルの読み方(stb_vorbis の FILE* の代わり。Opus も同じものを使う)
    tg::ReadAt rd;
    void*    ctx;
    uint32_t size, pos;
    uint8_t* buf;
    uint32_t bufPos, bufLen;
  };

private:
  static const int IO_BYTES = 4096;
  void*    work = nullptr;             // WORK_BYTES
  int16_t* out = nullptr;              // MAX_FRAMES × 2ch(Vorbis)
  const int16_t* outPtr = nullptr;
  void*    v = nullptr;                // stb_vorbis*
  Src      src = {};
  uint8_t  cdc = NONE;
  uint32_t outRate = 0;
  int      outCh = 0;
  uint64_t totalOut = 0;

  // ---- Opus(work の中に置く) ----
  bool openOpus(const Info& in);
  bool findPage(uint32_t from, uint32_t limit, uint32_t* at, uint32_t* len, int64_t* gran);
  void*    od = nullptr;               // OpusDecoder*
  void*    pk = nullptr;               // ogg.cpp の Pk
  uint8_t* pkt = nullptr;              // パケット(PKT_BYTES)
  int16_t* opcm = nullptr;             // 1パケット分の音(5760 × 2ch)
  char*    stack = nullptr;            // 疑似スタック(stackBytes)
  Info     oi = {};
  bool     pkFresh = false;            // 今のパケットをまだ読んでいない
  int64_t  gran = 0;                   // 次にデコードする音の granule(pre-skip を含む)
  int64_t  outFrom = 0, outEnd = 0;    // 出す granule の範囲
  int      pcmAt = 0, pcmN = 0;
};

// タグ(Vorbis コメント・OpusTags)。何か 1つでも読めたら true。work は tg::WORK_BYTES
bool readTags(tg::ReadAt rd, void* ctx, uint32_t size, tg::Info* out, uint8_t* work);
// ReplayGain。Opus の R128_TRACK_GAIN・R128_ALBUM_GAIN は ReplayGain の基準(-18 LUFS)に直す(+5dB)
void readGain(tg::ReadAt rd, void* ctx, uint32_t size, tg::Gain* out, uint8_t* work);

// step112: 絵。Vorbis コメント・OpusTags の METADATA_BLOCK_PICTURE(base64 の FLAC の PICTURE)と古い COVERART(base64 の画像だけ)。
//   表紙(種類 3)> ほかの絵(最初のもの)> COVERART。step113 から JPEG と PNG(ほかの形と maxBytes より大きいものは使わない)。
//   1回目で選び、2回目で base64 を戻しながら PSRAM に置く(4KB ごとに keep(kctx) を呼び、false ならやめる)。
//   true なら out->jpg を heap_caps_free する
struct Art {
  uint8_t* jpg;                        // step113 から PNG のこともある(名前はそのまま)
  uint32_t len;
  int      type;                       // 絵の種類(3 = 表紙)。COVERART は -1
  uint32_t w, h;                       // 書いてある大きさ(0 = 書いていない)
  bool     legacy;                     // COVERART だった
};
bool readArt(tg::ReadAt rd, void* ctx, uint32_t size, uint32_t maxBytes, Art* out, bool (*keep)(void*), void* kctx);

}  // namespace ogv
