// step63: FLAC のデコーダーとタグ読み(Arduino に依存しない)
// 動作確認済み(2026-11-22 実機)
//   対応: 16bit / 24bit、44.1kHz / 48kHz、モノラル / ステレオ、ブロック 16384 サンプルまで(step115。前は 4608)
//   ファイルは「pos から n バイト読む」関数(tg::ReadAt)で渡す
#pragma once
#include <stdint.h>
#include "tags.h"

namespace fl {

const int MAX_CH = 8;                     // step164: 3〜8ch も(出すのは全部のチャンネル。左右に混ぜるのは呼ぶ側)
const int MAX_BLOCK = 16384;              // step115: 88.2k〜192k の FLAC は 8192・16384 のことがある(作業用 PSRAM 2×64KB)

struct StreamInfo {
  uint32_t minBlock, maxBlock, rate;
  uint8_t  channels, bits;
  uint64_t total;                      // 1チャンネルあたりのサンプル数(0 = 不明)
  uint8_t  md5[16];
  uint32_t audioStart;                 // 最初のフレームの位置
};

// 頭の情報を読む。true なら FLAC として読めた(対応する形式かは呼ぶ側が見る)
bool parseInfo(tg::ReadAt rd, void* ctx, uint32_t size, StreamInfo* out, uint8_t* work);

class Decoder {
public:
  bool begin();                        // メモリを取る(PSRAM)
  void end();
  bool open(tg::ReadAt rd, void* ctx, uint32_t size, const StreamInfo& info);
  void rewind();                       // 曲の頭へ
  // 次のフレームをデコードする。戻り値 = 1チャンネルのサンプル数、0 = 終わり、負 = 読めない
  int  next();
  const int32_t* ch(int i) const { return chBuf[i]; }
  uint64_t frameSample() const { return curSample; }
  // target サンプル目を含むフレームの頭へ飛ぶ。skip = そのフレームで捨てるサンプル数(足りなければ次のフレームも捨てる)
  bool seek(uint64_t target, uint32_t* skip);
  uint8_t  skipCh = 0;                 // step164: 使わないチャンネル(bit)。読み飛ばすだけで音にしない(3ch 以上の「.1」)。open で 0 に戻る
  uint32_t errors = 0;                 // 読めずに飛ばしたフレームの数

private:
  static const int IN_BYTES = 16384;   // step164: 8192 → 16384
  bool     noPred = false;             // 今のチャンネルは使わない(skipCh)
  tg::ReadAt rd = nullptr;
  void*    ctx = nullptr;
  uint32_t fileSize = 0, filePos = 0;
  StreamInfo si = {};
  uint8_t* in = nullptr;
  int32_t* chBuf[MAX_CH] = {};         // step164: 3ch 目からは open で取る(曲のブロックの大きさ × チャンネルの数)
  int32_t* extra = nullptr;
  uint32_t extraN = 0;                 // extra に入るサンプルの数(全部のチャンネルの合計)
  int      ip = 0, il = 0;
  uint32_t acc = 0;
  int      nb = 0;
  uint32_t pad = 0;
  uint64_t curSample = 0;

  // ヘッダーの中身
  uint32_t hBlock = 0;
  uint8_t  hChan = 0;
  uint64_t hSample = 0;

  void setPos(uint32_t p);
  uint32_t bytePos() const;
  bool atEnd() const { return bytePos() >= fileSize; }
  bool refill();
  void fill();
  uint32_t getU(int n);
  int32_t  getS(int n);
  bool unary(uint32_t* q);
  void align();
  bool findFrame(uint32_t* start);     // 次の正しいフレームのヘッダーまで読む
  bool readHeader(uint8_t b1);
  bool subframe(int32_t* x, int n, int bps);
  bool residual(int32_t* x, int n, int order);
  // step116: 予測の残りを RB 個ずつ rb(この中、内蔵 RAM)に読み、すぐ予測を足して x に書く(PSRAM の x を 1回だけ書く)
  static const int RB = 256;
  int32_t  rb[RB];
  uint8_t  pk = 0;                     // 0〜4 = 決まった予測の次数、5 = LPC(32bit)、6 = LPC(64bit)
  uint8_t  pOrder = 0;
  int8_t   pShift = 0;
  int32_t  pCo[32];
  void applyPred(int32_t* x, int i0, int cnt);
  bool decodeFrame();
};

// タグ(Vorbis コメント)を読む。何か 1つでも読めたら true。work は tg::WORK_BYTES
bool readTags(tg::ReadAt rd, void* ctx, uint32_t size, tg::Info* out, uint8_t* work);
void readGain(tg::ReadAt rd, void* ctx, uint32_t size, tg::Gain* out, uint8_t* work);
// PICTURE ブロックの JPEG を探す(表紙を優先)
bool findArt(tg::ReadAt rd, void* ctx, uint32_t size, uint32_t* off, uint32_t* len, uint8_t* work);

}  // namespace fl
