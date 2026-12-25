// step60: リズムゲームの譜面ファイル(.osu のテキスト形式)を読んで、音に合わせて動く絵にする
// Arduino に依存しない。絵は 120×120 の「明るさ」(goom と同じ形。.ino の色の表で 2倍にして出す)
// 使うのは譜面の位置と時刻だけで、ゲームの画面は再現しない(このプレーヤー独自の見た目。操作もしない)
//   ・光の点が次のノーツへ動く、ノーツの時刻に波紋が広がる、スライダーは線、スピナーは回る光
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace ch {

const int W = 120, H = 120;
const int MAX_OBJS = 6000;             // これより多いノーツは読まない
const int MAX_POINTS = 16000;          // スライダーの折れ点の合計
const int MAX_TIMING = 2048;
const int MAX_CURVE = 16;              // 1本のスライダーの折れ点(多いときは途中を省く)

enum { K_CIRCLE = 0, K_SLIDER = 1, K_SPINNER = 2 };

struct Obj {
  int32_t  t, end;                     // 始まりと終わり(ms)
  int16_t  x, y;                       // 譜面の座標(512×384)
  uint16_t first;                      // pts の何組目から(スライダー)
  uint8_t  nPts, kind, slides;
};
struct Timing { int32_t t; float beat; };

struct Chart {
  Obj*     objs;                       // MAX_OBJS 個
  int16_t* pts;                        // MAX_POINTS 組(x, y)
  Timing*  tp;                         // MAX_TIMING 個(読むときの作業用)
  int      count, nPts;
  bool     falling;                    // step61: CtB の譜面(上から落ちる表示)。Mode: 2、または難易度名に CTB / Catch が入っているとき
};

// 読めるモード: 0・1・2(ノーツの書き方が同じ)。3 は列と長押しの形が違うので読まない
inline bool modeOk(int mode) { return mode >= 0 && mode <= 2; }
// s は n バイトで、s[n] = 0 にしておく。読めるモードでノーツがあれば true
bool parse(const char* s, size_t n, Chart* c);
// 頭から見て、曲のファイル名・モード・ノーツの数を返す
void inspect(const char* s, size_t n, char* audio, int audioMax, int* mode, int* objs);
// ms の時刻の絵を img(W*H バイト)に描く。前の絵を少し暗くしてから描くので、残像が付く
void render(const Chart* c, int32_t ms, uint8_t* img);

}  // namespace ch
