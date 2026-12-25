/* step107: libopus(1.5.2)を ESP32 で、デコードだけに使う設定。未検証
 *   ふつうは configure が作る config.h の代わり。tools/vendor_opus.py が各 .c の頭に入れる */
#ifndef OPUS_CONFIG_STEP107_H
#define OPUS_CONFIG_STEP107_H

#define OPUS_BUILD 1
#define FIXED_POINT 1                 /* ESP32 の FPU は単精度だけなので、固定小数点で */
#define DISABLE_FLOAT_API 1           /* opus_decode_float は使わない */
#define NONTHREADSAFE_PSEUDOSTACK 1   /* 作業用は呼ぶ側が渡す場所(PSRAM)。stack_alloc.h を __thread に直してある */
#define HAVE_LRINT 1
#define HAVE_LRINTF 1
#define PACKAGE_VERSION "1.5.2"

#endif
