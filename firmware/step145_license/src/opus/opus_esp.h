/* step107: libopus の作業用(疑似スタック)を渡す。未検証
 *   opus_decode などを呼ぶ前に、同じタスクで opus_esp_stack を呼ぶこと(タスクごとに別々に覚える) */
#ifndef OPUS_ESP_H
#define OPUS_ESP_H
#ifdef __cplusplus
extern "C" {
#endif

void opus_esp_stack(char* base);      /* この場所から使う(呼ぶたびに頭から) */
long opus_esp_peak(void);             /* 最後に渡した場所から、一番深く使った大きさ(バイト) */

#ifdef __cplusplus
}
#endif
#endif
