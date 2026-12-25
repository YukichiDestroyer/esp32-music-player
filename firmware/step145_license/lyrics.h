// step32: 歌詞・字幕(LRC・SRT)を読む
// ファイルの中身を buf に入れて parse を呼ぶと、buf をその場で '\0' で区切り、行の表(時間と字の位置)を作る。
// SD やメモリの確保は呼ぶ側(.ino)がする。ここは文字列だけを扱う(PC でも同じ動きを確かめやすいように)
#pragma once
#include <stdint.h>

namespace ly {

struct Line {
  uint32_t ms;      // 出す時間(曲の頭から。LRC の offset は引いてある)
  uint32_t endMs;   // 消す時間(SRT だけ。LRC は次の行まで出すので UINT32_MAX)
  int32_t  main;    // 1行目の字の位置(buf の中。空の行は "" を指す)
  int32_t  sub;     // 2行目(訳・読み仮名など)の位置。無ければ -1
};

// buf(n バイト、buf[n] は 0 にしておく)を読んで lines に入れる。srt なら SRT、そうでなければ LRC として読む。
// 戻り値は行の数(maxLines まで)。時間の順に並べ、LRC で同じ時間の行が続けば 2行目を sub にまとめる
int parse(char* buf, int n, bool srt, Line* lines, int maxLines);

// 時間 ms のときに出す行(lines の何番目か)。最初の行より前なら -1。
// blank には、その行を出さない(SRT で消す時間を過ぎた・字が空)なら true を入れる
int find(const Line* lines, int count, const char* buf, uint32_t ms, bool& blank);

}  // namespace ly
