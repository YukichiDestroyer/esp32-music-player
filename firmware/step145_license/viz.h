// step33: スペクトラム(FFT で周波数ごとの強さ)を出す。Arduino に依存しない(PC でも同じ計算を確かめやすいように)
// step35: 計算を軽くした(実数の音を半分の大きさの複素 FFT でまとめて計算・cos/sin を表に・棒の境目を覚えておく)
// step40: 作業用のメモリ(約5KB)は、呼ぶ側が視覚化を開いている間だけ用意して attach する(step35 は static で内蔵RAM を
//         いつも使っていた)。attach していないときの spectrum は、全部の棒を -120dB にする
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace viz {

const int N = 1024;                    // FFT の点の数(44.1kHz で約 23ms 分。1点 = 約 43Hz)
const float F_LO = 50.0f, F_HI = 16000.0f;   // 棒にする周波数の範囲(対数で等分する)
const int MAX_BARS = 64;               // 棒の数の上限

// x(N 個のモノラルの音、古い順)から、nb 本(MAX_BARS まで)の棒の強さ(dB)を out に入れる。
// 0dB = フルスケールのサイン波くらい。高い音ほど弱く見えないよう、1kHz を中心に 1オクターブ 3dB ずつ足してある。
// fs は標本化周波数(44100)。最初に呼んだときに表を作る(1回だけ)
void spectrum(const int16_t* x, int nb, float* out, float fs);

// step40: 作業用のメモリの大きさ(バイト)。呼ぶ側がこの大きさを確保して attach する(4 バイト境界)
size_t workBytes();
// 作業用のメモリを使い始める(nullptr でやめる。やめたら、呼ぶ側がメモリを返してよい)
void attach(void* mem);
bool attached();

}  // namespace viz
