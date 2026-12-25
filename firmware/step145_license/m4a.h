// step97: M4A(MP4 の入れ物に入った AAC)を読む(Arduino に依存しない)
// 動作確認済み(2026-12-09 実機。runner 0161〜0164)
//   入れ物(moov・stbl の表・タグ)はここで読み、AAC の音にするのは libhelix(AACDecode。AAC-LC と HE-AAC の SBR)
//   対応: AAC-LC / HE-AAC(SBR)、出る音が 44.1kHz か 48kHz、モノラル / ステレオ。
//         HE-AAC v2(PS)はモノラルで鳴る(libhelix が PS を持たない)。ALAC など AAC 以外は非対応
//   頭と終わりの詰め物は iTunSMPB(iTunes など)か、無ければ edts の elst(ffmpeg など)で落とす(すき間なくつながる)
//   ファイルは「pos から n バイト読む」関数(tg::ReadAt)で渡す
// step108: ALAC(Apple ロスレス。同じ .m4a)も読む。未検証
//   ALAC の音にするのはここ(alac.cpp。Apple が公開した仕組みどおりに書いた)。16 / 20 / 24 / 32bit、モノラル / ステレオ、
//   1かたまり 4096 サンプルまで。かたまりは前と関係なく戻せるので、飛ぶのはそのかたまりの頭から
//   Decoder は AAC と ALAC のどちらも同じ形で使える(next が出すのは MAX_FRAMES まで。ALAC の 4096 は分けて出す)
#pragma once
#include <stdint.h>
#include "tags.h"

namespace m4a {

const int MAX_FRAMES = 2048;           // 1回の next で出る最大(1チャンネルあたり。SBR は 2048)

enum Codec : uint8_t { AAC = 0, ALAC = 1 };   // step108

// step108: ALAC の設定(stsd の alac の中の 24 バイト)
struct AlacConfig {
  uint32_t frameLength;                // 1かたまりのサンプル数(普通 4096)
  uint8_t  bitDepth;                   // 16 / 20 / 24 / 32
  uint8_t  pb, mb, kb;                 // 数の読み方の設定(普通 40・10・14)
  uint8_t  numChannels;
  uint16_t maxRun;
  uint32_t maxFrameBytes;
  uint32_t avgBitRate;
  uint32_t sampleRate;
};

struct Info {
  uint8_t  codec;                      // step108: AAC か ALAC
  AlacConfig alac;                     // step108: ALAC のとき
  // stsd の mp4a と esds の AudioSpecificConfig
  uint8_t  objType;                    // esds の objectTypeIndication(0x40 = MPEG-4 音声、0x66〜0x68 = MPEG-2 AAC)
  uint8_t  aot;                        // 2 = AAC-LC、5 = SBR、29 = PS
  uint8_t  coreAot;                    // SBR・PS のときの中身(普通 2)
  uint8_t  channels;                   // ASC の channelConfiguration(0 なら mp4a の数)
  uint32_t coreRate;                   // AAC の部分の周波数
  uint32_t extRate;                    // SBR を明示したときの出る周波数(無ければ 0)
  // mdhd・mvhd
  uint32_t timescale;                  // mdhd
  uint64_t duration;                   // mdhd(timescale 単位)
  uint32_t movieScale;                 // mvhd
  // stbl の表(ファイルの中の位置)
  uint32_t samples;                    // AAC のかたまり(AU)の数
  uint32_t stszFixed;                  // 0 でなければ全部この大きさ
  uint32_t stszPos;                    // 大きさの表の頭
  uint32_t chunks;                     // stco / co64 の数
  uint32_t stcoPos;
  bool     co64;
  uint32_t stscN, stscPos;
  uint32_t audioStart;                 // 最初の音のデータの位置(確かめる用)
  // 詰め物
  bool     hasElst;
  int64_t  elstMedia;                  // elst の media_time(mdhd 単位。-1 = 空)
  uint64_t elstDur;                    // elst の segment_duration(mvhd 単位)
  bool     hasSmpb;
  uint32_t smpbDelay, smpbPad;         // iTunSMPB(出る音のサンプル数)
  uint64_t smpbLen;
  bool     moovAfterMdat;              // moov が後ろ(確かめる用)
};

// 頭の情報を読む。true なら AAC か ALAC の M4A として読めた(周波数などが鳴らせるかは Decoder::open が見る)
bool parseInfo(tg::ReadAt rd, void* ctx, uint32_t size, Info* out);
const char* codecName(const Info& i);  // step108: "AAC" / "ALAC"

// step108: ALAC の 1かたまりを戻す(alac.cpp)。buf の後ろに 32 バイトの 0 が要る。
// 出すのはチャンネルが交互の 16bit(16bit より細かい所は切り捨て)。戻り値 = 1チャンネルのサンプル数、負 = 壊れている
struct AlacWork {
  int32_t* pred;                       // frameLength 個ずつ
  int32_t* mixU;
  int32_t* mixV;
  uint16_t* shift;                     // frameLength × 2
};
int alacDecode(const AlacConfig& c, const uint8_t* buf, uint32_t len, AlacWork& w, int16_t* out, int outCh);

class Decoder {
public:
  bool begin();                        // メモリを取る(PSRAM。libhelix は取れないと止まるので、呼ぶ前に空きを見ること)
  void end();
  // 表を読み、1つ目をデコードして本当の周波数・チャンネル数を確かめる。false なら非対応(why に理由)
  bool open(tg::ReadAt rd, void* ctx, uint32_t size, const Info& info);
  void close();                        // 表のメモリを返す
  uint32_t rate() const { return outRate; }
  int      channels() const { return outCh; }
  uint64_t total() const { return totalOut; }   // 曲の長さ(1チャンネルのサンプル数。詰め物を落とした後)
  void rewind() { seek(0); }
  // 次の音を出す。戻り値 = 1チャンネルのサンプル数、0 = 終わり、負 = 読めない所が続いた
  int  next();
  const int16_t* pcm() const { return outPtr; }   // チャンネルが交互に並んだ 16bit
  // target(詰め物を落とした後のサンプル数)から出るようにする
  bool seek(uint64_t target);
  uint32_t errors = 0;                 // 読めずに飛ばしたかたまりの数
  const char* why = "";
  bool alac() const { return isAlac; }   // step114: 今開いているのが ALAC か(スタックの記録の名前に使う)

private:
  static const int IN_BYTES = 8192;
  tg::ReadAt rd = nullptr;
  void*    ctx = nullptr;
  uint32_t fileSize = 0;
  Info     si = {};
  void*    dec = nullptr;              // HAACDecoder
  uint8_t* in = nullptr;               // 読み込みの窓
  uint32_t inPos = 0, inLen = 0;
  int16_t* out = nullptr;
  const int16_t* outPtr = nullptr;
  uint16_t* sizes = nullptr;           // かたまりごとの大きさ(stszFixed なら使わない)
  uint32_t* chunkOff = nullptr;
  uint32_t* stsc = nullptr;            // firstChunk, samplesPerChunk の組
  uint32_t outRate = 0;
  int      outCh = 0;
  uint32_t frameLen = 1024;            // 1かたまりで出るサンプル数
  uint32_t delay = 0;                  // 頭で落とす数
  uint64_t totalOut = 0;
  // 今の位置
  uint32_t au = 0, chunk = 0, inChunk = 0, auPos = 0;
  uint64_t outDone = 0;                // 出した数(詰め物を落とした後)
  uint32_t discard = 0;                // これから捨てる数
  // step108: ALAC
  bool     isAlac = false;
  uint8_t* frame = nullptr;            // 1かたまりを読む所(大きさ 64KB + 32)
  AlacWork aw = {};
  int16_t* apcm = nullptr;             // 戻した 1かたまり(frameLength × 2ch)
  uint32_t aLeft = 0, aAt = 0;         // まだ出していない数・その頭
  bool openAlac();
  int  decodeAlac();                   // 1かたまりを apcm に。戻り値 = サンプル数、0 = 終わり、負 = 無音にした
  int  nextAlac();

  uint32_t auSize(uint32_t i) const { return si.stszFixed ? si.stszFixed : sizes[i]; }
  uint32_t perChunk(uint32_t c) const; // そのチャンクのかたまりの数
  bool setAu(uint32_t target);         // かたまり target の位置にする
  bool readAu(uint8_t** p, uint32_t len);
  int  decodeOne();                    // 1かたまりを out にデコード。戻り値 = サンプル数、0 = 終わり、負 = 失敗
};

// タグ(ilst)。何か 1つでも読めたら true。work は tg::WORK_BYTES
bool readTags(tg::ReadAt rd, void* ctx, uint32_t size, tg::Info* out, uint8_t* work);
void readGain(tg::ReadAt rd, void* ctx, uint32_t size, tg::Gain* out, uint8_t* work);
// covr の JPEG を探す
bool findArt(tg::ReadAt rd, void* ctx, uint32_t size, uint32_t* off, uint32_t* len, uint8_t* work);

}  // namespace m4a
