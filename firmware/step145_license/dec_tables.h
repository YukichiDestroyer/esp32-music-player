// step115: tools/make_dec_tables.py が作る(手で直さない)。ハーフバンドの片側(真ん中から奇数離れた所)、Q15
#pragma once
#include <stdint.h>

static const int DEC_A_HALF = 30;   // タップ 119
static const int16_t DEC_A[30] = {
  10418, -3441, 2026, -1407, 1054, -823, 658, -533, 436, -357, 293, -240,
  195, -158, 127, -101, 80, -62, 48, -36, 27, -20, 14, -10,
  6, -4, 2, -1, 1, 0,
};

static const int DEC_B_HALF = 7;   // タップ 27
static const int16_t DEC_B[7] = {
  10186, -2803, 1131, -427, 129, -25, 1,
};

