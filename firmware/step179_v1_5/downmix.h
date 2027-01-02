// step164: 3〜8ch の音を左右の 2ch に混ぜる割合(Arduino に依存しない)
//   左 = 左 + 0.707×(真ん中・左後ろ・左横) + 0.5×真後ろ(右も同じ)。低音専用(LFE、「.1」)は混ぜない。
//   全部が最大の音でも割れないように、割合の合計が 1 になるまで下げる(5.1ch なら −7.7dB。ffmpeg の -ac 2 と同じ考え方)
#pragma once
#include <stdint.h>
#include <string.h>

namespace dm {

const int MAX_CH = 8;
const uint8_t B_FRONT = 0, B_MID = 1, B_REAR = 2;       // step177: サラウンドで、どのスピーカーの音とするか
struct Mix { int ch; int32_t l[MAX_CH], r[MAX_CH]; uint8_t bus[MAX_CH]; };   // 割合(32768 = 1)

// WAV の並びの印が無いとき・FLAC のときの並び(ビットは WAV の dwChannelMask と同じ)
inline uint32_t defMask(int ch) {
  static const uint32_t M[MAX_CH + 1] = { 0, 0x4, 0x3, 0x7, 0x33, 0x37, 0x3F, 0x70F, 0x63F };
  return ch >= 1 && ch <= MAX_CH ? M[ch] : 0;
}

inline void init(Mix& m, int ch, uint32_t mask) {
  memset(&m, 0, sizeof(m));
  m.ch = ch;
  if (ch < 1 || ch > MAX_CH) return;
  if (!(mask & 0x3FFFF)) mask = defMask(ch);
  //                            左 右 中    LFE 左後  右後   左寄 右寄 真後 左横   右横   天井 前左 前中   前右 後左 後中  後右
  static const float L[18] = { 1, 0, .7071f, 0, .7071f, 0,      1, 0, .5f, .7071f, 0,      0, .5f, .3536f, 0,  .5f, .3536f, 0 };
  static const float R[18] = { 0, 1, .7071f, 0, 0,      .7071f, 0, 1, .5f, 0,      .7071f, 0, 0,   .3536f, .5f, 0,  .3536f, .5f };
  float l[MAX_CH] = { 0 }, r[MAX_CH] = { 0 }, sl = 0, sr = 0;
  int c = 0;
  for (int b = 0; b < 18 && c < ch; b++) {
    if (!(mask >> b & 1)) continue;
    l[c] = L[b]; r[c] = R[b];
    m.bus[c] = (0x2004 >> b & 1) ? B_MID : (0x50C3 >> b & 1) ? B_FRONT : B_REAR;   // 真ん中・前中 / 左右・左寄・右寄・前左・前右 / ほかは後ろ・横
    sl += l[c]; sr += r[c];
    c++;
  }
  float s = sl > sr ? sl : sr;
  if (s < 1) s = 1;
  for (int i = 0; i < ch; i++) { m.l[i] = (int32_t)(l[i] / s * 32768.0f); m.r[i] = (int32_t)(r[i] / s * 32768.0f); }
}

// 混ぜた合計(16bit × 割合)を 16bit に。割合の合計が 1 以下なので、はみ出さない
inline int16_t out(int32_t a) { return (int16_t)((a + 16384) >> 15); }

// 左右のどちらにも入れないチャンネル(bit)
inline uint8_t unused(const Mix& m) {
  uint8_t b = 0;
  for (int i = 0; i < m.ch; i++) if (!m.l[i] && !m.r[i]) b |= 1 << i;
  return b;
}

}  // namespace dm
