// ESP32 携帯音楽プレーヤー(音楽のプログラム)
// https://github.com/YukichiDestroyer/esp32-music-player
// Copyright (C) 2026 YukichiDestroyer
// GNU General Public License v3 で公開しています(LICENSE)。ほかの部品の表示は NOTICES.md。
// AI の Claude(Anthropic)を使って作りました。
//
// SD カードの曲(MP3・AAC/ALAC・FLAC・WAV・AIFF・Ogg Vorbis・Opus)を、Bluetooth のイヤホン(A2DP)か
// 有線のヘッドホン(PCM5102)で鳴らします。液晶 ST7789、ボタンは MCP23017、時計は RV-3032。
// 使い方は docs/説明書.md、作り方(ボード・ライブラリ)は README.md。
//
// 版: SW_VERSION(step174_v1_4)
// 中のコメントの「stepNN」は、作っていったときの番号です。
//
// ボード: ESP32 Dev Module(ESP32-WROVER-E、フラッシュ 8MB、PSRAM 有効)
//   --fqbn esp32:esp32:esp32:PartitionScheme=default_8MB,FlashSize=8M,PSRAM=enabled
// ライブラリ: ESP32-A2DP(pschatzmann)、LovyanGFX(lovyan03)、arduino-libhelix(pschatzmann)。
//   Wi-Fi のツールは wifi_tool/ の別のスケッチ(作ったものを SD に /wifitool.bin で置く)

#include "BluetoothA2DPSource.h"
#include "BluetoothA2DPSink.h"     // step151: BT 受信機モード
#include "esp_avrc_api.h"
#include <SPI.h>
#include <SD.h>
#include <ESP_I2S.h>
#include "MP3DecoderHelix.h"
#include "mp3mem.h"                    // step105: MP3 デコーダの作業用を内蔵 RAM へ
#include <vector>
#include <algorithm>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "esp_mac.h"                   // step23: BT のアドレスを読む
#include <Preferences.h>
#include "nvs.h"                       // step144: 名前空間を丸ごと消す
#include <Wire.h>
#include <time.h>
#include "resample48.h"                // step16: 48kHz → 44.1kHz
#include "timestretch.h"               // step17: 速さを変える
#include "varresample.h"               // step19: 好きな割合で読み出す(高さを変える)
#include "decimate.h"                 // step115: 88.2k〜192kHz を半分ずつ
#include "equalizer.h"                 // step21: イコライザー
#include "icons.h"                     // step30: 16x16 のアイコン(tools/ の icons.py・preview.py で作る)
#include "lyrics.h"                    // step32: 歌詞・字幕(LRC・SRT)を読む
#include "viz.h"                       // step33: スペクトラム(FFT)
#include "loudness.h"                  // step95: 曲の大きさを測る
#include "loudscan.h"                  // step96: 測る所の形(LdEntry・LsFile・LsTools)
#include "aiff.h"                      // step109: AIFF の形(AiffFmt。.ino の関数の宣言より前に要る)
#include "goom.h"                      // step34: 画面いっぱいの音の絵
#include "chart.h"                     // step60: 譜面ファイルの表示
#include "sdformat.h"                  // step62: SD カードの初期化
#include "cassette.h"   // step166
#include "record.h"     // step172
#include "btpair.h"                    // step168
#include "downmix.h"                   // step164: 3ch 以上を左右に混ぜる
#include "flac.h"                      // step63: FLAC
#include "m4a.h"                       // step97: M4A(AAC)
#include "ogg.h"                       // step106: Ogg Vorbis
#include <MD5Builder.h>                // step63: flactest
#include "mp3trim.h"                   // step42: MP3 の頭と終わりの詰め物を落とす
#include "tags.h"                      // step45: 曲名・アーティストなどのタグを読む
#include "tagtest_data.h"              // step45: tags.cpp の試験のデータ(シリアルの tagtest で使う)
#include "catalog.h"
#include "jacket.h"                    // step163: ジャケットから選ぶ
#include "find.h"                      // step161                   // step46: 目録
#include "bpm_map.h"                   // step82: 途中で BPM が変わる .bpm の区間
#include "batshape.h"                  // step139: 電池の絵の形
#include "rv3032.h"                    // step135: 時計(RTC)RV-3032-C7
#include <sys/time.h>                  // step135: settimeofday
#include "alarm.h"                     // step141
#include <Update.h>                    // step50: SD からの更新
#include "esp_ota_ops.h"
#include "esp_flash.h"
// step15: 時刻の関数(mktime など)は time_override.cpp で置き換えている(IRAM を空けるため)
#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// ★自分のイヤホンのBluetooth名に書き換える(まだ1台も覚えていないときだけ使う。覚えた後はメニューの「BT機器」で選ぶ)
const char* BT_DEVICE_NAME = "JBL Live Beam 3";

// BT機器の一覧
const int BT_SAVED_MAX = 4;              // 覚えておく機器の数
const int BT_SCAN_MAX  = 8;              // 見つかった機器を一度に出す数
const uint32_t BT_SCAN_KEEP_MS = 60000;  // 見つかってからこの間に見つからなくなった機器は一覧から外す

// 出力先(enumにするとArduinoの自動関数宣言で型エラーになりやすいので int で持つ)
const int OUT_BT    = 0;
const int OUT_WIRED = 1;
const int START_OUTPUT = OUT_BT;     // 起動時の出力先
const bool AVRC_IN_WIRED = false;    // true なら有線出力中もイヤホンのボタンで操作できる

// リピート
const int REP_ALL = 0;               // 最後の曲の次は最初の曲へ
const int REP_ONE = 1;               // 同じ曲をくり返す(前/次のボタンでは曲が変わる)
const int REP_OFF = 2;               // 最後の曲が終わったら、最初の曲に戻って一時停止
const int START_REPEAT = REP_ALL;

// 一覧の大きさ
// step49: 名前を PSRAM に置くので、150 → 5000 項目、3KB → 256KB にした(日本語の曲名なら 5000曲でも足りる)。
//         PSRAM が無いときは今まで通り内蔵 RAM で 3KB まで
const int    MAX_ENTRIES     = 5000;    // 1つの一覧に入れる項目数の上限(order が uint16_t なので 65535 まで)
const size_t LIST_POOL_BYTES = 3072;    // PSRAM が無いとき: 1つの一覧の名前に使うメモリの上限
const size_t HEAP_RESERVE    = 10000;   // PSRAM が無いとき: 一覧を読んだあとも、これだけは空きメモリを残す(BT接続が使うため)
const size_t LIST_POOL_PS    = 256 * 1024;   // step49: PSRAM のとき: 名前に使うメモリの上限
const size_t PSRAM_RESERVE   = 512 * 1024;   // step49: 一覧を読んだあとも、これだけは PSRAM を残す(目録・歌詞・視覚化が使うため)
const char*  PLAYLIST_DIR    = "/Playlists";   // ルートの他に、ここにある m3u もプレイリストの一覧に出す

// microSD(VSPI)のピン
#define SD_SCK   18
#define SD_MISO  19
#define SD_MOSI  23
#define SD_CS     5
const uint32_t SD_SPI_HZ = 10000000;  // 不安定なら 4000000 に下げる。step115: 普段の速さは NVS "fw" の "sdhz"(sdHzMhz)。初期化(sdf)はこの値のまま
const uint8_t SD_HZ_CHOICES[] = { 4, 10, 16, 20, 27, 40 };   // MHz(SPI は 80MHz ÷ 整数なので 27 は 26.7)
uint8_t sdHzMhz = 20;                  // 今使っている SD の速さ(MHz)。普段は 20(NVS "fw" "sdmhz")
// 同時に開けるファイル数。ESP32のSDは1ファイルにつき約4KBを起動時に確保する(標準の5だと約20KB)。
// 曲のファイルと、m3u 1つが同時に開く。フォルダの一覧はファイルを開かずに名前だけ読む。
// m3u を書き直すときも、元のファイルと書き出し先を同時に開かない(少しずつ開いては閉じる)ので2のままでよい
const uint8_t  SD_MAX_FILES = 2;

// ST7789(HSPI)のピン
#define LCD_SCLK  14
#define LCD_MOSI  13
#define LCD_CS    15
#define LCD_DC    27
#define LCD_RST   -1        // RES は 3.3V に直結(起動時にソフトでリセットする)
#define LCD_BL    33        // BLK。明るさを変える(PWM)

// 電源・電池
#define POWER_HOLD 12       // HIGH の間、TPS61023 の5V出力をオンにしておく(ダイオード経由で En へ)
#define POWER_BTN  2        // 電源ボタン(押すと HIGH。電池の電圧を分圧して読む)
const uint32_t POWER_OFF_MS = 2000;    // 電源ボタンをこれだけ押し続けたら電源を切る

// 電源をできるだけ早く保持する。グローバル変数を作るとき(setup() やArduinoの準備より前)に動く。
// setup() の最初で HIGH にするより早いので、起動の途中で電源ボタンを離しても切れにくくなる
struct EarlyPowerHold {
  EarlyPowerHold() {
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << POWER_HOLD;
    io.mode = GPIO_MODE_OUTPUT;
    gpio_set_level((gpio_num_t)POWER_HOLD, 1);
    gpio_config(&io);
    gpio_set_level((gpio_num_t)POWER_HOLD, 1);
  }
};
EarlyPowerHold earlyPowerHold;
#define BAT_ADC   36        // 電池の電圧(抵抗で半分にしたもの)。ADC1なのでBT使用中も読める
const float    BAT_DIVIDER  = 2.0;     // 分圧の比(100kΩ + 100kΩ)
const float    BAT_CAL      = 1.0;     // テスターの値と合わないときに合わせる(テスター値 / 表示値)
const uint32_t BAT_NONE_MV  = 2500;    // これより低いときは電池がつながっていない(USB給電だけ)とみなす
const uint32_t BAT_WARN_MV  = 3450;    // これより下がったら知らせる(再生中の電圧なので、止めたときより低めに出る)
const uint32_t BAT_OFF_MV   = 3300;    // これより下が BAT_OFF_SEC 続いたら電源を切る
const uint32_t BAT_OFF_SEC  = 10;
// step134: USB の 5V(VBUS)を 100kΩ + 150kΩ で分けて GPIO39 で読む(新しい基板。ADC1 なので BT 使用中も読める)
#define USB_ADC   39
const bool     USB_SENSE    = true;    // false: ブレッドボード(GPIO39 に何もつながっていない。今まで通り「電池が読めない = USB」)
const float    USB_DIVIDER  = 250.0f / 150.0f;
const uint32_t USB_ON_MV    = 4000;    // VBUS がこれ以上で USB あり(5V で 約3.0V が GPIO39 に来る)
const uint32_t USB_OFF_MV   = 3000;    // これより下で USB なし(行ったり来たりしないように差をつける)
uint32_t       usbMv        = 0;       // VBUS の電圧(1秒ごと)
bool           usbOn        = false;
// step139: 充電の様子
const int      CHG_BAT = 0, CHG_WAIT = 1, CHG_ON = 2, CHG_FULL = 3, CHG_USB = 4;
const uint32_t CHG_FULL_MV  = 4050;    // 充電が止まっていて、これ以上なら満充電
const uint32_t CHG_AGAIN_MV = 3950;    // 満充電のあと、これを下回ったら充電中に戻す
int            chgReal      = CHG_BAT; // 読んで決めた様子
int            chgTest      = -1;      // シリアル chgtest で見た目だけ変える(-1 = しない)
int            chgTestPct   = 0;
uint32_t       chgTestAt    = 0;
int            chgMsg       = 0;       // 出すお知らせ(1 = つないだ、2 = 満充電)
// step42: fatal() で止まったとき
const uint32_t FATAL_DIM_MS = 20000;   // これだけたったら画面を暗くする
const uint32_t FATAL_OFF_MS = 180000;  // これだけたったら自分で電源を切る
// step23: 画面の明るさ・暗くする/消すまでの秒数・自動で電源を切るまでの分数は「設定」で選ぶ(0 = しない)。
// 下の表が選べる値、*_DEF が最初の値(表の何番目か)
const uint8_t  BL_LEVELS[]  = { 40, 80, 130, 200, 255 };   // 明るさ 1〜5(0〜255。4 が step22 までの明るさ)
const int      BL_LEVEL_DEF = 3;
const uint8_t  BL_DIM       = 20;      // 暗くしたときの明るさ(明るさの設定がこれより暗ければ、そちらに合わせる)
const uint16_t DIM_SECS[]   = { 0, 10, 15, 30, 60 };
const int      DIM_DEF      = 2;       // 15秒
const uint16_t OFF_SECS[]   = { 0, 30, 40, 60, 120 };
const int      OFF_DEF      = 2;       // 40秒
const uint16_t AUTO_MINS[]  = { 0, 5, 10, 20, 30, 60 };   // 一時停止(またはBT接続待ち)がこの分数続いたら電源を切る
const int      AUTO_DEF     = 2;       // 10分
// step27: ファンクションキーの「短く戻る/進む」「長く戻る/進む」で飛ぶ秒数(設定で選ぶ)
const uint16_t SEEK_S_SECS[] = { 5, 10, 15, 30 };
const int      SEEK_S_DEF    = 1;      // 10秒
const uint16_t SEEK_L_SECS[] = { 30, 60, 120, 180, 300, 600 };
const int      SEEK_L_DEF    = 1;      // 1分
const char*    SW_VERSION   = "v1.4";
volatile bool  rxMode       = false;   // step151: BT 受信機モードで動いている
// step154: 受信機モードの様子(LED・EQ・画面いっぱいの絵も見る)
volatile bool     rxConn     = false;  // スマホがつながっている
volatile bool     rxFlow     = false;  // 音が来ている
volatile uint32_t rxRate     = 44100;  // 受けている音の周波数
volatile uint32_t rxMetaVer  = 0;      // 曲の情報が変わったら増える
volatile uint32_t rxTrackVer = 0;      // 曲が変わったら増える
// step52: Wi-Fi モードは別のプログラム(wifi_tool)。SD の一番上に置いておく
const char*    WIFI_TOOL_FILE = "/wifitool.bin";
const char*    WIFI_TOOL_OLD  = "/wifitool.old";     // step159: Wi-Fi ツールが wifitool.bin を入れ替える間だけの名前
// step50: SD からの更新
const char*    FW_FILE      = "/update.bin";        // パソコンで SD の一番上に置く(ビルドの step50_sd_update.ino.bin の名前を変えたもの)
const char*    FW_DONE      = "/update.bin.done";   // 書き終わったら名前を変える(電源を入れ直しても、もう一度は書かない)
const uint32_t FW_ARM_MS    = 5000;                 // 1回目の決定から 2回目までの時間
const int      FW_MIN_BAT   = 30;                   // 電池がこれより少ない(%)と更新しない(USB 給電なら気にしない)
uint32_t       fwArmedAt    = 0;                    // 1回目の決定を押した時刻(0 = 押していない)
uint32_t       rstArmedAt   = 0;                    // step144: 「最初の状態に戻す」の 1回目の決定
uint32_t       sdfArmedAt   = 0;                    // step62: 「SD カードを初期化」の 1回目の決定
const uint32_t SDF_MIN_MV   = 3600;                 // step62: 電池がこれより低いと初期化を始めない
const uint32_t SDF_WAIT_MS  = 60000;                // step62: 確認の画面をこれだけ放置したらやめる
const uint32_t SDF_HOLD_MS  = 3000;                 // step62: 最後の確認の長押し
volatile bool  sdfBusy      = false;                // step62: 初期化中(経過時間を描くタスク用)
volatile bool  sdfTickEnd   = true;
bool           fwChanged    = false;                // 前に起きたときとソフトが変わった(起きたときに知らせる)
const char*    BT_LOCAL_NAME = "ESP32_A2DP_SRC";   // 本体の BT の名前(ライブラリの最初の値と同じ)

// step3a で確認した値に合わせる
const uint32_t LCD_SPI_HZ    = 40000000;
const int      LCD_SPI_MODE  = 0;
const bool     LCD_INVERT    = true;
const bool     LCD_RGB_ORDER = false;
const int      LCD_ROTATION  = 0;
const int      LCD_OFFSET_ROT = 2;   // step134: 新しい基板は液晶が上下逆さま(ピン列が下)なので 180° 回す。ブレッドボードは 0
// step136: 液晶の高さ。2.0インチ = 320、1.54インチ = 240(NVS "fw" の "lcdh"、lcd.init の前に lcdApplyH で決める)
int            LCD_H  = 320;
int            LCD_DY = 80;          // LCD_H − 240(240 の画面より下へずらす分)

// GY-PCM5102(I2S)のピン
#define I2S_BCK   26
#define I2S_LCK   25
#define I2S_DIN   22
const bool   SWAP_LR   = false;      // 有線で左右が逆なら true(この組み合わせでは false で正しい)
const size_t I2S_CHUNK = 1024;       // 1回にI2Sへ書くバイト数(約5.8ms分。4の倍数)

// ボタン(押すとLOW)
#define BTN_MENU  32        // ESP32 に直接(INPUT_PULLUP)
// I/Oエキスパンダー MCP23017(I2C)
#define I2C_SDA   21
#define I2C_SCL    4
const uint32_t I2C_HZ   = 400000;
const uint8_t  MCP_ADDR = 0x20;      // A0〜A2 を GND
// MCP23017 のピン番号(GPA0〜7 = 0〜7、GPB0〜7 = 8〜15)
const uint8_t EXP_PREV     = 0;      // GPA0
const uint8_t EXP_PLAY     = 1;      // GPA1
const uint8_t EXP_NEXT     = 2;      // GPA2
const uint8_t EXP_VOL_UP   = 3;      // GPA3
const uint8_t EXP_VOL_DOWN = 4;      // GPA4
const uint8_t EXP_BACK     = 5;      // GPA5
const uint8_t EXP_F1       = 8;      // step24: GPB0(ファンクションキー)
const uint8_t EXP_F2       = 9;      // step24: GPB1
const uint8_t EXP_F3       = 10;     // step24: GPB2
const uint8_t EXP_LED_BT   = 7;      // GPA7(出力専用)
const uint8_t EXP_LED_PLAY = 15;     // GPB7(出力専用)
const uint8_t EXP_AMP_EN   = 6;      // step41: GPA6 ヘッドホンアンプの ON/OFF(出力。新しい基板の TPA6130A2 の SD)
const uint8_t EXP_CHG      = 11;     // step134: GPB3 充電中(TP4056 の CHRG からダイオード。充電中は LOW)
const uint8_t EXP_LED_RED  = 12;     // step134: GPB4 3つめの LED(赤 D10、出力。今は使わない = 消したまま)
const uint8_t EXP_UP       = 13;     // step138: GPB5 十字の上
const uint8_t EXP_DOWN     = 14;     // step138: GPB6 十字の下
// step134: MCP23017 の入力・出力(1 = 入力)。GPA6・GPA7・GPB4・GPB7 が出力、ほかは入力でプルアップ
const uint16_t MCP_DIR     = 0x6F3F;
// step134: ヘッドホンアンプ TPA6130A2(I2C、MCP23017 と同じ線)。SD を HIGH にした直後はオフ・ミュート・−59.5dB なので毎回書く
const uint8_t  TPA_ADDR       = 0x60;
const uint8_t  TPA_REG_CTRL   = 1;   // bit7・6 = 左・右 ON、bit5:4 = 00 ステレオ、bit0 = ソフトで止める
const uint8_t  TPA_REG_VOL    = 2;   // bit7・6 = 左・右 ミュート、bit5:0 = 音量 0(−59.5dB)〜63(+4dB)
const uint8_t  TPA_CTRL_ON    = 0xC0;
const uint8_t  AMP_VOL_DEF    = 0x28;   // −6.1dB(前の TPA6132A2 と同じくらい。0x20 = −10.9dB)。音を聞いて決める(シリアル ampvol)
const uint32_t AMP_ON_WAIT_MS = 5;      // SD を HIGH にしてから I2C を書くまで
const uint8_t  AMP_REG_TRIES  = 5;      // 書けないとき、これだけやり直したらあきらめる(音は出す)
// step134: 有線の音量の上限(dBFS)。PCM5102A の最大 2.1Vrms(約 ±3V)はアンプの入力の絶対最大 −2.5V を超えるので、まず −10dBFS(約 ±0.94V)
const int      WIRED_CAP_DB   = -10;
const uint32_t MCP_RETRY_MS = 2000;  // step42: MCP23017 とつながっていない間、これごとに設定し直す
const uint8_t  MCP_FAIL_MAX = 10;    // step42: これだけ続けて読めなかったら、設定し直す
const uint32_t DEBOUNCE_MS    = 30;
const uint32_t LONG_MS        = 600;   // これ以上押し続けると長押し
const uint32_t REPEAT_MS      = 250;   // 長押し中の繰り返し間隔
const uint32_t LIST_REPEAT_MS = 90;    // 一覧で前/次を押し続けたときのカーソルの速さ
const uint32_t LIST_FAST_MS     = 3000;  // step49: 押し続けてこれだけたったら、LIST_FAST_STEP 行ずつ動かす
const int      LIST_FAST_STEP   = 4;
const uint32_t LIST_FASTER_MS   = 6000;  // step49: これだけたったら、LIST_FASTER_STEP 行ずつ動かす
const int      LIST_FASTER_STEP = 9;

// 音量(0〜127。BTは set_volume にそのまま渡し、有線は (音量/127)^2 倍にする)
const int VOL_START = 20;           // 小さめから
const int VOL_RESUME_MAX = 64;      // 続きから始めるとき、保存した音量がこれより大きければここまで下げる
const bool RESUME_PAUSED = true;    // 続きから始めるとき一時停止にしておく(false ならすぐ鳴る)
const int VOL_STEP  = 8;
const int VOL_MAX   = 127;
const uint32_t VOL_SEND_DELAY_MS = 1000;   // BT接続からこの時間後に、本体の音量をイヤホンへ送る
const uint32_t VOL_PASS_DELAY_MS = 300;    // イヤホンが音量を変え終わるのを待ってから、ESP32側の音量調整を止める
const uint32_t VOL_ECHO_MS       = 500;    // 音量を送ってからこの間にイヤホンから届いた値は、送った結果の知らせとみなして使わない

// step18: 音のバッファは PSRAM に置いて大きくした(step17 までは内蔵 RAM に 16KB = 約93ms分)
const size_t STREAM_BUF_BYTES = 64 * 1024;  // 約371ms分
// step75: バッファの本当の大きさ(約2.6秒)。ふだんは STREAM_BUF_BYTES までしかためず(速さ・高さを変えたときの遅れを今と同じにするため)、
//   クロスフェードの前だけ ここまでためる
const size_t XF_BUF_BYTES = 448 * 1024;
const size_t READ_CHUNK       = 6144;       // step18: 2048 → 6144(SD を一度にたくさん読む)。4 と 6 の倍数にすること
const uint32_t BYTES_PER_SEC  = 44100 * 4;  // 16bitステレオ
const uint32_t RESTART_SEC    = 3;          // 「前」で曲の頭に戻すか、前の曲へ行くかの境目
const size_t MP3_SAMPLES_PER_FRAME = 1152;  // MPEG1 Layer III の1フレームのサンプル数(1ch分)
const size_t MP3_HEAP_NEEDED  = 40000;      // MP3デコーダの準備に必要な空きメモリの目安
const int    MP3_SKIP_FRAMES  = 2;          // 曲の頭で捨てるフレーム数(前の曲のデコード状態が混ざるのを防ぐ)

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI      _bus;
  lgfx::Light_PWM    _light;
public:
  // step98: 書くときの SPI の速さを変える(次の startWrite から。送っている途中では呼ばないこと)
  void setWriteHz(uint32_t hz) {
    auto cfg = _bus.config();
    if (cfg.freq_write == hz) return;
    cfg.freq_write = hz;
    _bus.config(cfg);                  // 分周は次の beginTransaction で計算し直される
  }
  uint32_t writeHz() { return _bus.config().freq_write; }
  // step136: 液晶の高さ(240 / 320)。init の前に呼ぶ
  void setPanelH(int h) {
    auto cfg = _panel.config();
    cfg.panel_height = h;
    _panel.config(cfg);
  }
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host    = SPI2_HOST;     // HSPI(SDはVSPI)
      cfg.spi_mode    = LCD_SPI_MODE;
      cfg.freq_write  = LCD_SPI_HZ;
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = false;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = LCD_SCLK;
      cfg.pin_mosi    = LCD_MOSI;
      cfg.pin_miso    = -1;
      cfg.pin_dc      = LCD_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs          = LCD_CS;
      cfg.pin_rst         = LCD_RST;
      cfg.pin_busy        = -1;
      cfg.panel_width     = 240;
      cfg.panel_height    = 320;          // step136: 起動で lcdApplyH が NVS の値にする
      cfg.memory_width    = 240;
      cfg.memory_height   = 320;
      cfg.offset_x        = 0;
      cfg.offset_y        = 0;
      cfg.offset_rotation = LCD_OFFSET_ROT;   // step134
      cfg.readable        = false;
      cfg.invert          = LCD_INVERT;
      cfg.rgb_order       = LCD_RGB_ORDER;
      cfg.dlen_16bit      = false;
      cfg.bus_shared      = false;
      _panel.config(cfg);
    }
    {
      auto cfg = _light.config();
      cfg.pin_bl      = LCD_BL;
      cfg.invert      = false;
      cfg.freq        = 12000;
      cfg.pwm_channel = 7;
      _light.config(cfg);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};

// libhelix のデコーダ。begin() は呼ぶたびにメモリを解放・再確保するので、起動時に1回だけ呼び、
// 曲が変わったら入力バッファだけを空にして使い回す(再確保の間にBTがメモリを取ると確保に失敗するため)
extern uint32_t curRate;               // step54b: 下の decode で使う
class Mp3Decoder : public libhelix::MP3DecoderHelix {
public:
  uint32_t badSync = 0;                // step54b: 捨てた偽のフレームの頭の数
  // step54b: 今の曲と同じ形式のヘッダだけをデコーダに渡す(偽の頭だと mainBuf の外へ書くことがある)
  int decode() override {
    if (frame_buffer.available() < 4) return -1;   // もっとデータが要る
    const uint8_t* h = frame_buffer.data();
    int br = h[2] >> 4, sr = (h[2] >> 2) & 3;
    bool ok = h[0] == 0xFF && (h[1] & 0xFE) == 0xFA   // MPEG1 Layer III
              && br >= 1 && br <= 14 && sr == (curRate == 48000 ? 1 : 0);
    if (!ok) {
      badSync++;
      if (badSync <= 3) Serial.printf("MP3: 偽のフレームの頭を捨てました(%02X %02X %02X)\n", h[0], h[1], h[2]);
      return 1;                        // 1 バイト捨てて、次の頭を探す
    }
    return libhelix::MP3DecoderHelix::decode();
  }
  void resetInput() {
    frame_buffer.reset();
    parse_0_count = 0;
  }
  // step105: デコーダの作業用(約23KB)を内蔵 RAM へ・PSRAM へ動かす(mp3mem.h)。write の外から呼ぶ
  void moveMem(bool toInternal, uint32_t keep) { decoder = (HMP3Decoder)mm::move(decoder, toInternal, keep); }
  uint32_t memInternal() { return mm::internalBytes(decoder); }
  // step42: たまっている分を最後までデコードする(曲の最後まで読んだときに呼ぶ)。
  // ライブラリの write は 1024 バイトたまるまでデコードしないので、曲の終わりの 1024 バイト未満(128kbps で約2フレーム)が
  // 鳴らずに捨てられていた。中身はライブラリの writeChunk の繰り返しと同じで、「1024 バイト以上」の条件だけ外したもの。
  // データが足りなくなれば decode が負の値を返して終わる(念のため回数も区切る)
  void drain() {
    for (int i = 0; i < 64; i++) {
      if (!presync()) break;
      int rc = decode();
      if (!resynch(rc)) break;
    }
  }
};

// BTの音量調整。イヤホンが絶対音量に対応していたら、ESP32側では音を小さくしない
class BtVolumeControl : public A2DPDefaultVolumeControl {
public:
  volatile bool earphoneDoesVolume = false;
  using A2DPVolumeControl::update_audio_data;
  void update_audio_data(Frame* data, uint16_t frameCount) override {
    if (earphoneDoesVolume) return;    // そのままの大きさで送る
    A2DPDefaultVolumeControl::update_audio_data(data, frameCount);
  }
};

// ライブラリの音量の扱いを変えたBT送信クラス(step7 と同じ)。
// 元のライブラリは、イヤホンから音量の知らせや応答が届くたびに set_volume() でイヤホンへ送り返すため、
// 2つの値が往復し続けることがある。ライブラリの中から呼ばれる set_volume() は何もしないようにし、
// 送るのはスケッチ側(sendVolumeToEarphone)だけにしている
// step13: 接続・切断・探し直しも、ここで扱う。
//   ライブラリの中の状態(s_a2d_state など)はライブラリのタスクが書き換えるので、loop からは直接さわらず、
//   command() でライブラリのタスクへ頼み、そこで runCommand() を動かす
const uint16_t BT_CMD_CONNECT    = 1;   // この機器へつなぐ(つながっていれば切ってから)
const uint16_t BT_CMD_DISCONNECT = 2;   // 手動で切断する(探すのもやめる)
const uint16_t BT_CMD_SEARCH     = 3;   // 探し直す(手動の切断をやめる)
const uint16_t BT_HEART_BEAT_EVT = 0xff00;   // ライブラリの .cpp の中の BT_APP_HEART_BEAT_EVT と同じ値(10秒ごとに来る)
const uint16_t BT_CMD_STREAM     = 4;   // step92: streamHold に合わせて、音の流れを止める / 戻す
const uint16_t BT_CMD_REST       = 5;   // step146: restOn に合わせて、探すのを休む / 戻す
// step92: ライブラリの .cpp の中の APP_AV_MEDIA_STATE_xxx と同じ値。MS_HOLD はこちらで足した「止めてある」
//   (ライブラリは IDLE のときだけ 10秒ごとに流れを始め直すので、HOLD にしておけば勝手に始めない)
const int MS_IDLE = 0, MS_STARTED = 2, MS_HOLD = 10;

// step37: 覚えている機器の i 番目のアドレスを out に写して、覚えている台数を返す(定義は btSaved の後。BT のタスクから呼ぶ)
int btSavedAddr(int i, uint8_t* out);
void btNoteCod(const uint8_t* addr, uint32_t cod);   // step148

// step121: BT のイベントごとに内蔵 RAM の空きを記録する(定義は ramReport の近く。BT のタスクから呼ぶ)
void rwBtEvent(uint16_t ev, int media, int a2d, uint32_t freeBefore);
// step121: BT がつなぐ途中・つながった直後は、内蔵 RAM が一時的に 約20KB 減る(runner 0209)。その間はまとめて測るを休む(lsAllowed)
volatile bool     btLsConnecting = false;    // A2DP の知らせが「つないでいる」(イヤホンからつないできたときも)
volatile uint32_t btLsConnAt = 0;            // 最後に「つながった」の知らせが来た時刻(0 = まだ)

// step168: 記録と番号の画面(定義は btSaved の後。どれも BT のタスクから呼べる)
void btLogf(const char* fmt, ...);
bool btPairGap(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
bool btFoundCallback(const char* name, esp_bd_addr_t addr, int rssi);
volatile bool prBusy = false;                // 番号の画面を出している(つなぐのを途中でやめない)

class PlayerA2DPSource : public BluetoothA2DPSource {
public:
  // step37: 覚えている機器へつなぎに行った回数と、最後に行った機器の番号(loop がシリアルに出す)
  volatile uint32_t pageCount = 0;
  volatile int      pageIdx   = -1;
  volatile uint8_t  earphoneVolume = 0;       // イヤホンから最後に届いた音量
  volatile uint32_t earphoneVolumeCount = 0;  // 届いた回数(loop で変化を見る)
  volatile bool     manualOff = false;        // 手動で切断した(「接続する」を選ぶまで探さない)
  // step146: 有線なので探さない(loop → BT のタスク)。つながっているイヤホンは切らない。「探す」を選べば探す
  volatile bool     restOn = false;
  bool              forceSearch = false;     // step146: 「探す」で始めた検索(休み中でも止めない)
  // step92: 一時停止中などは音の流れ(A2DP のストリーム)を止める。つながったまま、イヤホンはほかの機器の音を鳴らせる。
  //   電波も休める(Bluedroid が sniff にし、BT の部分が眠る)
  volatile bool     streamHold = false;       // loop → BT のタスク: 流れを止めておいて
  volatile bool     streamHeld = false;       // BT のタスク → loop: 止めてある(止める・戻すを頼んだ時点で変わる)
  volatile uint32_t holdCount = 0, resumeCount = 0;   // 止めた回数・戻した回数(シリアルに出す)
  volatile int      linkMode = -1;            // 0 = 普通、2 = sniff(電波を休めている)。-1 = まだ知らせが無い
  // step168: 流れを戻すとき
  volatile bool     resumeWant = false;       // 戻している途中(loop が 250ms ごとにきっかけを送る)
  volatile uint32_t resumeMs = 0;             // 前に戻ったときにかかった時間
  bool              ctrlPend = false;         // esp_a2d_media_ctrl の返事を待っている
  uint32_t          ctrlAt = 0, resumeAt = 0;
  int               resumeTry = 0;

  PlayerA2DPSource() { self = this; }

  void set_volume(uint8_t) override {}        // ライブラリ内部からの呼び出しは無視する

  void setLocalVolume(uint8_t v) {
    volume_value = v > 0x7F ? 0x7F : v;
    volume_control()->set_volume(volume_value);
    volume_control()->set_enabled(true);
    is_volume_used = true;
  }

  // イヤホンが音量の変化を知らせられるか(= 絶対音量に対応しているか)。0: まだ分からない、1: できる、2: できない
  int volNotifyCap() {
    if (s_avrc_peer_rn_cap.bits == 0) return 0;
    return esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &s_avrc_peer_rn_cap,
                                              ESP_AVRC_RN_VOLUME_CHANGE) ? 1 : 2;
  }

  // step14: 今 BT の検索をしているか / 検索を始めた回数(シリアルに出して確かめる)
  bool searching() { return discovery_active; }
  // step121: 覚えている機器へつなぎに行っている途中か(connectNow が CONNECTING にする)
  bool connecting() { return s_a2d_state == APP_AV_STATE_CONNECTING; }
  volatile uint32_t searchCount = 0;

  // つないだ(つなごうとした)機器のアドレス
  void peerAddr(uint8_t* out) {
    memcpy(out, peer_bd_addr, ESP_BD_ADDR_LEN);
  }

  // loop から呼ぶ。addr は BT_CMD_CONNECT のときだけ使う(中身は写して渡すので、呼んだ後に消えてもよい)
  void command(uint16_t cmd, const uint8_t* addr = nullptr) {
    uint8_t a[ESP_BD_ADDR_LEN] = {0};
    if (addr) memcpy(a, addr, ESP_BD_ADDR_LEN);
    if (cmd == BT_CMD_DISCONNECT) manualOff = true;   // 画面にすぐ出せるよう、先に書いておく
    else if (cmd != BT_CMD_STREAM && cmd != BT_CMD_REST) manualOff = false;   // step92: 流れの止める・戻すでは変えない。step146: 休むも
    bt_app_work_dispatch(trampoline, cmd, a, ESP_BD_ADDR_LEN, nullptr);
  }

protected:
  inline static PlayerA2DPSource* self = nullptr;
  bool    pendingConnect = false;             // 切断が終わったら、pendingAddr へつなぐ
  uint8_t pendingAddr[ESP_BD_ADDR_LEN];

  static void trampoline(uint16_t event, void* param) {
    if (self) self->runCommand(event, (uint8_t*)param);
  }

  int pageTurn = 0;                           // step37: 今の回り(0〜2×台数-1 はつなぎに行く、その次は検索)

  // ここからはライブラリのタスクで動く
  // step37: allowPage なら、覚えている機器へ順につなぎに行き、2回り終えたら検索する。false なら検索だけ
  // step146: restOn(有線で休む)の間は、force(「探す」を選んだ)のときだけ探す
  void startSearch(bool allowPage = true, bool force = false) {
    if (manualOff || (restOn && !force) || discovery_active || is_connected()) return;   // step14: つながっていれば探さない
    if (prBusy) return;                       // step168: 番号を入れている間は、ほかへつなぎに行かない
    forceSearch = force;
    if (allowPage) {
      uint8_t a[ESP_BD_ADDR_LEN];
      int n = btSavedAddr(0, a);
      if (n > 0 && pageTurn < 2 * n) {
        int i = pageTurn % n;
        pageTurn++;
        btSavedAddr(i, a);
        pageIdx = i;
        pageCount = pageCount + 1;
        is_end = false;
        connectNow(a);
        s_a2d_state = APP_AV_STATE_CONNECTING;   // だめなら切断の知らせか、10秒の合図2回で UNCONNECTED に戻る
        s_connecting_heatbeat_count = 0;
        return;
      }
    }
    pageTurn = 0;
    is_end = false;
    s_a2d_state = APP_AV_STATE_DISCOVERING;
    esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);
  }

  void connectNow(const uint8_t* a) {
    btLogf("つなぎに行く " BTA_F, BTA(a));       // step168
    esp_bt_gap_cancel_discovery();            // 検索の途中だとつなぎにくい(止まっても app_gap_callback で再開させない)
    memcpy(peer_bd_addr, a, ESP_BD_ADDR_LEN);
    set_last_connection(peer_bd_addr);        // disconnect() はこのアドレスを切る
    connect_to(peer_bd_addr);                 // 状態は CONNECTING になる。つながらなければ、そのうち UNCONNECTED に戻る
  }

  void runCommand(uint16_t cmd, uint8_t* a) {
    switch (cmd) {
      case BT_CMD_CONNECT:
        manualOff = false;
        is_end = false;
        if (s_a2d_state == APP_AV_STATE_CONNECTED) {
          if (memcmp(a, last_connection, ESP_BD_ADDR_LEN) == 0) return;   // もうつながっている
          memcpy(pendingAddr, a, ESP_BD_ADDR_LEN);
          pendingConnect = true;
          disconnect();                       // 切れたら bt_app_av_state_connected_hdlr でつなぐ
        } else if (discovery_active) {
          // 探している途中: ライブラリが「見つけた」ときと同じにする(検索が止まったらライブラリがつなぐ)
          memcpy(peer_bd_addr, a, ESP_BD_ADDR_LEN);
          set_last_connection(peer_bd_addr);
          s_a2d_state = APP_AV_STATE_DISCOVERED;
          esp_bt_gap_cancel_discovery();
        } else {
          connectNow(a);
        }
        break;
      case BT_CMD_DISCONNECT:
        manualOff = true;
        pendingConnect = false;
        is_end = true;                        // 検索が止まっても、また始めないように
        if (discovery_active) esp_bt_gap_cancel_discovery();
        if (s_a2d_state == APP_AV_STATE_CONNECTED || s_a2d_state == APP_AV_STATE_CONNECTING) disconnect();
        esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);   // イヤホンからつなぎに来ないように
        break;
      case BT_CMD_SEARCH:
        manualOff = false;
        pageTurn = 0;
        if (s_a2d_state != APP_AV_STATE_CONNECTED && s_a2d_state != APP_AV_STATE_CONNECTING) startSearch(false, true);   // step37: 検索から
        break;
      case BT_CMD_REST:                       // step146
        if (restOn) {
          forceSearch = false;
          is_end = true;                      // 検索が止まっても、また始めないように
          if (discovery_active) esp_bt_gap_cancel_discovery();
          if (s_a2d_state == APP_AV_STATE_CONNECTING && !is_connected()) disconnect();   // つなぎに行っている途中ならやめる
        } else if (!manualOff && !is_connected() && s_a2d_state != APP_AV_STATE_CONNECTING && !discovery_active) {
          pageTurn = 0;                       // BT に戻した: 覚えている機器へつなぎに行くところから
          s_a2d_state = APP_AV_STATE_UNCONNECTED;
          startSearch(true);
        }
        break;
      case BT_CMD_STREAM:                     // step92
        syncStream();
        break;
    }
  }

  // step92: 音の流れを streamHold に合わせる(BT のタスクで動く。どのイベントの後にも通る)
  void syncStream() {
    uint32_t now = millis();
    if (s_a2d_state != APP_AV_STATE_CONNECTED || !is_connected()) {
      if (s_media_state == MS_HOLD) s_media_state = MS_IDLE;   // 切れたら、次につながったときにライブラリが始める
      streamHeld = false;
      resumeWant = false;
      ctrlPend = false;
      return;
    }
    if (resumeWant && s_media_state == MS_STARTED) {   // step168: 音の流れが戻った
      resumeWant = false;
      resumeMs = now - resumeAt;
      btLogf("音の流れが戻った %lums(頼んだ %d回)", (unsigned long)resumeMs, resumeTry);
    }
    if (streamHold && s_media_state == MS_STARTED) {
      streamHeld = true;
      s_media_state = MS_HOLD;
      esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
      ctrlPend = true;
      ctrlAt = now;
      holdCount = holdCount + 1;
    } else if (!streamHold && (s_media_state == MS_HOLD || (resumeWant && s_media_state == MS_IDLE))) {
      if (s_media_state == MS_HOLD) {
        streamHeld = false;
        s_media_state = MS_IDLE;              // 準備できたかを聞き、返事が来たらライブラリが START する
        resumeWant = true;
        resumeAt = now;
        resumeTry = 0;
        resumeCount = resumeCount + 1;
      }
      // step168: 前に頼んだこと(SUSPEND など)の返事が来る前に頼むと断られるので待つ。だめだったら 250ms 後に頼み直す(loop がきっかけを送る)
      if (ctrlPend && now - ctrlAt < 1500) return;
      if (resumeTry > 0 && now - ctrlAt < 250) return;
      if (resumeTry >= 30) { resumeWant = false; return; }   // あとは今まで通り 10秒ごとの合図に任せる
      esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
      ctrlPend = true;
      ctrlAt = now;
      resumeTry++;
    }
  }

  // step168: 番号の画面の間は、10秒ごとの合図で「つながらなかった」にしない
  void bt_app_av_state_connecting_hdlr(uint16_t event, void* param) override {
    if (event == BT_HEART_BEAT_EVT && prBusy) { s_connecting_heatbeat_count = 0; return; }
    BluetoothA2DPSource::bt_app_av_state_connecting_hdlr(event, param);
  }

  // step168: 見つかった機器を記録する(1回の検索で 1台 1行)。名前を知らせない古い機器(EIR なし)はライブラリが捨てるので、ここで一覧に入れる
  uint8_t logSeen[16][ESP_BD_ADDR_LEN];
  int     logSeenN = 0;
  bool noteFound(esp_bt_gap_cb_param_t* param, uint32_t cod) {
    uint8_t* eir = nullptr;
    int rssi = -127;
    char name[64] = "";
    for (int i = 0; i < param->disc_res.num_prop; i++) {
      esp_bt_gap_dev_prop_t* p = param->disc_res.prop + i;
      if (!p->val) continue;
      if (p->type == ESP_BT_GAP_DEV_PROP_EIR) eir = (uint8_t*)p->val;
      else if (p->type == ESP_BT_GAP_DEV_PROP_RSSI) rssi = *(int8_t*)p->val;
      else if (p->type == ESP_BT_GAP_DEV_PROP_BDNAME) {
        int n = min(p->len, (int)sizeof(name) - 1);
        memcpy(name, p->val, n);
        name[n] = 0;
      }
    }
    bool audio = esp_bt_gap_is_valid_cod(cod) && is_valid_cod_service(cod);
    bool seen = false;
    for (int i = 0; i < logSeenN; i++) if (memcmp(logSeen[i], param->disc_res.bda, ESP_BD_ADDR_LEN) == 0) seen = true;
    if (!seen && logSeenN < 16) {
      memcpy(logSeen[logSeenN++], param->disc_res.bda, ESP_BD_ADDR_LEN);
      char en[ESP_BT_GAP_MAX_BDNAME_LEN + 1] = "";
      if (eir) BluetoothA2DPSource::get_name_from_eir(eir, (uint8_t*)en, nullptr);
      en[40] = 0;
      btLogf("見つけた " BTA_F " 分類=0x%06lX 電波=%d %s%s「%s」", BTA(param->disc_res.bda), (unsigned long)cod, rssi,
             audio ? "" : "音の機器ではない ", eir ? "" : "EIRなし ", en[0] ? en : name);
    }
    if (eir || !audio) return false;
    if (btFoundCallback(name, param->disc_res.bda, rssi)) {   // 覚えている機器: ライブラリが「見つけた」ときと同じにする
      s_a2d_state = APP_AV_STATE_DISCOVERED;
      memcpy(peer_bd_addr, param->disc_res.bda, ESP_BD_ADDR_LEN);
      set_last_connection(peer_bd_addr);
      esp_bt_gap_cancel_discovery();
    }
    return true;
  }

  // step168: 接続・音の流れの出来事を記録する
  void logA2d(uint16_t event, void* param) {
    if (!param) return;
    esp_a2d_cb_param_t* a = (esp_a2d_cb_param_t*)param;
    if (event == ESP_A2D_CONNECTION_STATE_EVT) {
      static const char* const N[] = { "切れた", "つないでいる", "つながった", "切っている" };
      int st = a->conn_stat.state;
      btLogf("A2DP %s " BTA_F "%s", st >= 0 && st < 4 ? N[st] : "?", BTA(a->conn_stat.remote_bda),
             st == 0 ? (a->conn_stat.disc_rsn == ESP_A2D_DISC_RSN_NORMAL ? "(ふつうに)" : "(急に・つながらず)") : "");
    } else if (event == ESP_A2D_AUDIO_STATE_EVT) {
      btLogf("A2DP 音の流れの状態 %d", (int)a->audio_stat.state);
    } else if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT) {
      ctrlPend = false;
      if (a->media_ctrl_stat.status != ESP_A2D_MEDIA_CTRL_ACK_SUCCESS)
        btLogf("A2DP 頼んだこと %d は断られた(%d)", (int)a->media_ctrl_stat.cmd, (int)a->media_ctrl_stat.status);
    }
  }

  // 切れていて検索もしていないときは、10秒ごとに探し直す(ライブラリは自動再接続を使わないと探し直さない)
  void bt_app_av_state_unconnected_hdlr(uint16_t event, void* param) override {
    BluetoothA2DPSource::bt_app_av_state_unconnected_hdlr(event, param);
    if (event == BT_HEART_BEAT_EVT && s_a2d_state == APP_AV_STATE_UNCONNECTED) startSearch();
  }

  // つながっていた機器が切れたとき: 別の機器を選んでいたらそこへ、そうでなければすぐに探し直す
  void bt_app_av_state_connected_hdlr(uint16_t event, void* param) override {
    BluetoothA2DPSource::bt_app_av_state_connected_hdlr(event, param);
    if (event != ESP_A2D_CONNECTION_STATE_EVT || s_a2d_state != APP_AV_STATE_UNCONNECTED) return;
    if (pendingConnect) {
      pendingConnect = false;
      connectNow(pendingAddr);
    } else {
      pageTurn = 0;                           // step37: 切れたら、覚えている機器へつなぎに行くところから
      startSearch();
    }
  }

  // ライブラリは検索が止まると、見つけた機器が無ければ(つないでいる途中・つながった後でも)検索をまた始める。
  // つないでいる途中・つながった後は始めないようにする(検索が続くと音が途切れる)
  // step14: 状態がずれていても止まるよう、本当につながっているか(is_connected())でも判断する
  void app_gap_callback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) override {
    if (event == ESP_BT_GAP_MODE_CHG_EVT) {   // step92: 電波を休めているか(sniff)の知らせ
      linkMode = param->mode_chg.mode;
      return;
    }
    if (btPairGap(event, param)) return;      // step168: 番号の入力・確認はこちらで答える
    if (event == ESP_BT_GAP_DISC_STATE_CHANGED_EVT) {
      if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
        searchCount = searchCount + 1;
        logSeenN = 0;                         // step168
        btLogf("探し始めた");
        if (is_connected()) esp_bt_gap_cancel_discovery();   // つながっているのに始まった検索は、すぐ止める
        else if (restOn && !forceSearch) { is_end = true; esp_bt_gap_cancel_discovery(); }   // step146: 起動時にライブラリが始める検索も止める
      }
      if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
        bool block = false;
        if (is_connected()) {
          // もうつながっている: 「見つけたのでつなぐ」(DISCOVERED)でも、つなぎ直さない
          s_a2d_state = APP_AV_STATE_CONNECTED;
          block = true;
        } else if (s_a2d_state == APP_AV_STATE_CONNECTING || s_a2d_state == APP_AV_STATE_CONNECTED) {
          block = true;                         // つないでいる途中: 検索を始め直さない
        } else if (restOn && s_a2d_state == APP_AV_STATE_DISCOVERING) {
          block = true;                         // step146: 有線で休んでいる(「探す」の 1回だけ。何も選ばれなければくり返さない)
          s_a2d_state = APP_AV_STATE_UNCONNECTED;
        } else if (s_a2d_state == APP_AV_STATE_DISCOVERING && !manualOff) {
          // step37: 何も見つからずに終わった。覚えている機器があれば、検索をくり返さずにつなぎに行く
          uint8_t a[ESP_BD_ADDR_LEN];
          if (btSavedAddr(0, a) > 0) {
            bool keep = is_end;
            is_end = true;
            BluetoothA2DPSource::app_gap_callback(event, param);
            is_end = keep;
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
            startSearch(true);
            return;
          }
        }
        if (block) {
          bool keep = is_end;
          is_end = true;
          BluetoothA2DPSource::app_gap_callback(event, param);
          is_end = keep;
          return;
        }
      }
    }
    if (event == ESP_BT_GAP_DISC_RES_EVT && is_connected()) return;   // つながっている間は、見つけても何もしない
    if (event == ESP_BT_GAP_DISC_RES_EVT) {   // step148: Class of Device を覚えておく(このあとライブラリが btFoundCallback を呼ぶ)
      uint32_t cod = 0;
      for (int i = 0; i < param->disc_res.num_prop; i++) {
        esp_bt_gap_dev_prop_t* p = param->disc_res.prop + i;
        if (p->type == ESP_BT_GAP_DEV_PROP_COD && p->val) cod = *(uint32_t*)(p->val);
      }
      btNoteCod(param->disc_res.bda, cod);
      if (noteFound(param, cod)) return;      // step168
    }
    BluetoothA2DPSource::app_gap_callback(event, param);
  }

  // step14: ライブラリの状態を、本当の接続に合わせる(どのイベントの後にも、10秒ごとの合図の後にも通る)
  void bt_app_av_sm_hdlr(uint16_t event, void* param) override {
    uint32_t fb = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);   // step121
    if (event == ESP_A2D_CONNECTION_STATE_EVT && param) {           // step121: まとめて測るを休ませる目安
      esp_a2d_connection_state_t st = ((esp_a2d_cb_param_t*)param)->conn_stat.state;
      btLsConnecting = st == ESP_A2D_CONNECTION_STATE_CONNECTING;
      if (st == ESP_A2D_CONNECTION_STATE_CONNECTED) btLsConnAt = millis() | 1;
    }
    logA2d(event, param);                       // step168
    BluetoothA2DPSource::bt_app_av_sm_hdlr(event, param);
    rwBtEvent(event, s_media_state, s_a2d_state, fb);
    syncStream();                               // step92: 止める・戻すの頼みが、始まる途中などで残っていれば今する
    if (!is_connected()) return;
    if (discovery_active) {
      is_end = true;                            // 止まっても、また始めないように(探すときは startSearch が戻す)
      esp_bt_gap_cancel_discovery();
    }
    if (s_a2d_state == APP_AV_STATE_UNCONNECTED || s_a2d_state == APP_AV_STATE_DISCOVERING ||
        s_a2d_state == APP_AV_STATE_DISCOVERED) {
      s_a2d_state = APP_AV_STATE_CONNECTED;   // 音を送る準備がまだなら、10秒ごとの合図でライブラリが始める
      s_connecting_heatbeat_count = 0;
    }
  }

  // 名前を知らせない機器のとき、前の機器の名前が残らないよう空にする
  bool get_name_from_eir(uint8_t* eir, uint8_t* bdname, uint8_t* bdname_len) override {
    bool ok = BluetoothA2DPSource::get_name_from_eir(eir, bdname, bdname_len);
    if (!ok && bdname) bdname[0] = 0;
    return ok;
  }

  // イヤホンの音量が変わったという知らせ(BTのタスクから呼ばれる)
  void bt_av_notify_evt_handler(uint8_t event_id, esp_avrc_rn_param_t* param) override {
    if (event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
      earphoneVolume = param->volume > 0x7F ? 0x7F : param->volume;
      earphoneVolumeCount = earphoneVolumeCount + 1;
      bt_av_volume_changed();                 // 次の変化も知らせてもらうよう登録し直す
    }
  }
};

// 名前の一覧(フォルダの中身・再生キューで使う)。
// String を1つずつ持つとメモリの無駄が大きいので、1つの char 配列に「種類1バイト + 名前 + '\0'」を詰めて持つ。
// ※関数の引数に使う型は、最初の関数より前に書く(Arduinoが自動で作る関数宣言より前に必要なため)
const uint8_t K_DIR   = 0;   // フォルダ(並べたときに先に来るよう小さい値)
const uint8_t K_LIST  = 1;   // プレイリスト(.m3u / .m3u8)
const uint8_t K_AUDIO = 2;   // 曲(.wav / .mp3)
const uint8_t K_NEXT   = 3;  // step170: 「次に再生」で割り込ませた曲(まだ鳴っていない。queue だけ。名前は "/" から)
const uint8_t K_NEXTED = 4;  // step170: 割り込ませた曲で、もう鳴り始めた(ほかの曲に移ったら order から外す)

// step49: vector の中身を PSRAM に置くための入れ物(PSRAM が無ければ内蔵 RAM)
template <class T> struct PsAlloc {
  typedef T value_type;
  PsAlloc() = default;
  template <class U> PsAlloc(const PsAlloc<U>&) {}
  T* allocate(size_t n) {
    void* p = heap_caps_malloc(n * sizeof(T), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) p = heap_caps_malloc(n * sizeof(T), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!p) { Serial.printf("メモリが取れません(%u バイト)\n", (unsigned)(n * sizeof(T))); abort(); }
    return (T*)p;
  }
  void deallocate(T* p, size_t) { heap_caps_free(p); }
  // ※外に関数として書くと、Arduino が自動で作る関数宣言がここより前に入ってコンパイルできないので、中に書く
  template <class U> bool operator==(const PsAlloc<U>&) const { return true; }
  template <class U> bool operator!=(const PsAlloc<U>&) const { return false; }
};
#include "listen.h"                    // step173(PsAlloc を使うのでここ)

struct NameList {
  std::vector<char, PsAlloc<char>>         pool;   // step49: PSRAM に置く(150 項目の上限をなくすため)
  std::vector<uint32_t, PsAlloc<uint32_t>> offs;   // 各項目の pool 内の位置(step49: 64KB を超えてもよいよう 32ビットに)

  int size() const { return (int)offs.size(); }
  uint8_t kind(int i) const { return (uint8_t)pool[offs[i]]; }
  const char* name(int i) const { return &pool[offs[i] + 1]; }
  void reserve(size_t bytes, size_t count) {
    pool.reserve(bytes);
    offs.reserve(count);
  }
  void add(uint8_t k, const char* s) {
    offs.push_back((uint32_t)pool.size());
    pool.push_back((char)k);
    pool.insert(pool.end(), s, s + strlen(s) + 1);
  }
  // フォルダ → プレイリスト → 曲 の順、その中は名前順(英字の大文字・小文字は区別しない)
  void sort() {
    const char* p = pool.data();
    std::sort(offs.begin(), offs.end(), [p](uint32_t a, uint32_t b) {
      if (p[a] != p[b]) return p[a] < p[b];
      return strcasecmp(p + a + 1, p + b + 1) < 0;
    });
  }
  // メモリを返す(clear() だけでは確保した領域が残る)
  void release() {
    std::vector<char, PsAlloc<char>>().swap(pool);
    std::vector<uint32_t, PsAlloc<uint32_t>>().swap(offs);
  }
};
static_assert(MAX_ENTRIES < 65536, "order is uint16_t");

// BT機器(覚えている機器・見つかった機器・一覧の行)
const uint8_t AV_UNKNOWN = 0;        // 絶対音量: まだ分からない
const uint8_t AV_YES     = 1;        //           対応
const uint8_t AV_NO      = 2;        //           非対応
const int BT_NAME_BYTES = 40;        // 名前はここまで(UTF-8の文字の途中では切らない)

struct BtDev {
  uint8_t  addr[ESP_BD_ADDR_LEN];
  char     name[BT_NAME_BYTES];
  int8_t   rssi;                     // 電波の強さ(見つかった機器だけ)
  uint8_t  absVol;                   // AV_UNKNOWN / AV_YES / AV_NO(覚えている機器だけ)
  uint32_t seenAt;                   // 最後に見つかった時刻(見つかった機器だけ)
};

const uint8_t BR_ACTION = 0;         // 1行目(切断する / 接続する / 探しています)
const uint8_t BR_SAVED  = 1;         // 覚えている機器
const uint8_t BR_SCAN   = 2;         // 見つかった機器
struct BtRow {                       // メモリを節約するため、中身は写さず番号だけ持つ
  uint8_t kind;
  uint8_t idx;                       // btSaved / btScan の番号
};

LGFX lcd;
PlayerA2DPSource a2dp_source;
BtVolumeControl btVolume;
I2SClass i2s;
Mp3Decoder mp3;
StreamBufferHandle_t audioBuf;
size_t audioBufBytes = 16 * 1024;    // step18: 実際に作れたバッファの大きさ(PSRAM に作れたら STREAM_BUF_BYTES)
// step18: 読み込みタスクが何に時間を使ったか(µs の合計。loop が2秒ごとの差を % にして出す)
volatile uint32_t tmSd = 0, tmMp3 = 0, tmRs = 0, tmTs = 0, tmWait = 0;
// step105: MP3 デコーダの作業用を内蔵 RAM に置く(起動のときと、シリアル mp3int 0/1)。
//   48kHz の変換・速さ・高さの作業用は、取ったあとも dspKeepInternal 残るときだけ内蔵 RAM(足りなければ PSRAM)
const uint32_t MP3_INT_KEEP_BOOT = 60000;   // 起動のとき: 動かしたあとも内蔵 RAM がこれだけ残る塊だけ(このあと BT の接続・タスクで 約30KB 減る)
const uint32_t MP3_INT_KEEP_RUN  = 30000;   // 再生中に動かすとき(シリアル mp3int 1)
uint32_t dspKeepInternal = 20000;           // シリアル dspkeep N
volatile int mp3MemReq = -1;                // 1 = 内蔵 RAM へ、0 = PSRAM へ(読み込みタスクが write の外で動かす)
volatile uint32_t tmLd = 0, tmPush = 0;   // step103: 大きさを測る・バッファへ積む(待ちを除く)時間
bool cpuLog = false;                   // step103: 2秒ごとにタスクごとの CPU の使い方を出す(シリアル cpu 1)
QueueHandle_t avrcQueue;             // BT側 → loop: イヤホンから届いた命令
TaskHandle_t readerHandle = NULL;
TaskHandle_t i2sHandle = NULL;       // step42: スタックの残りを見るため
File audioFile;
static uint8_t ioBuf[READ_CHUNK];    // SDから読む作業用(読み込みタスクとMP3解析で共用。どちらも読み込みタスク内)

// 再生キュー。書き換えるのは loop だけ。読み込みタスクは queueLock を取ってから読む
NameList queue;                      // 曲のパス(queueBase からの相対)。フォルダから作ったときはフォルダやm3uも入っている
String   queueBase = "/";            // 最後に "/" を付ける
std::vector<uint16_t, PsAlloc<uint16_t>> order;   // 再生する順番(queue の番号。曲だけ)。シャッフル中は混ぜてある(step49: PSRAM)
SemaphoreHandle_t queueLock;
volatile uint32_t queueVersion = 0;  // キューを入れ替えるたびに増やす
volatile bool shuffleOn  = false;
volatile int  repeatMode = START_REPEAT;

// 再生状態(読み込みタスク・BTコールバック・I2Sタスク・loop で共有)
// audioBuf から読むのは「今の出力先」の1つだけ。出力先を変えるときは muting で両方止めてから切り替える
volatile uint32_t dataStart   = 0;   // ファイル内の音声データの開始位置
volatile uint32_t dataSize    = 0;   // ファイル内の音声データのバイト数(MP3なら圧縮データの量)
volatile uint32_t totalPcm    = 0;   // 曲全体をPCMにしたときのバイト数(曲の長さの表示用。MP3は推定)
volatile uint32_t underruns   = 0;
volatile uint32_t playedBytes = 0;   // 今の曲の先頭から出力したPCMのバイト数
// step39: すき間なくつないだとき、バッファに残っていた前の曲のバイト数(出力側が減らし、0 になった所で playedBytes を 0 にする)
volatile uint32_t boundaryLeft  = 0;
// step75: クロスフェード(全部 読み込みタスクだけが使う)
const int XF_OFF = 0, XF_ARMED = 1, XF_CAPTURE = 2, XF_MIX = 3;
int      xfState = XF_OFF;             // 準備(バッファを多めにためる)→ 取り込み(曲の終わりを xfTail へ)→ 混ぜる(次の曲の頭と)
bool     xfSkipTrack = false;          // この曲の終わりでは重ねない(条件に合わない・余裕が足りなかった)
int16_t* xfTail = nullptr;             // 前の曲の終わり(PSRAM、6秒分)
const size_t XF_TAIL_BYTES = 6UL * 44100 * 4 + 16384;
size_t   xfLen = 0, xfPos = 0;         // 取り込んだフレーム数・混ぜ終えたフレーム数
size_t   audioBufCap = 0;              // バッファの本当の大きさ(setup で決める)
size_t   fillLimit = 0;                // 今ためてよい量(ふだん audioBufBytes、準備の間 audioBufCap 近く)
uint32_t readPcm = 0;                  // 読み込みタスクが積んだ所(曲の中の位置。44.1kHz にしたバイト数)
uint32_t xfDone = 0, xfGiveUp = 0;     // 重ねた回数・余裕が足りずやめた回数(シリアルに出す)
// step79: BPM を使うクロスフェード
float    xfBpmA = 0, xfOffA = 0, xfBpmB = 0, xfOffB = 0;   // 今の曲・次の曲の BPM と最初の拍(秒)。.bpm が無ければ 0
uint32_t xfStartAt = 0;                // 取り込みを始める所(曲の中の位置。44.1kHz にしたバイト)
uint32_t xfPlanGen = 0;                // step170: xfPlan のときの nxGen
uint32_t xfSkip = 0;                   // 次の曲の頭で捨てる量(積む側のバイト。次の曲を最初の拍から入れる)
volatile uint32_t boundaryStart = 0;   // 前の曲を出し終えたときの playedBytes(ふだん 0。頭を捨てた分だけ進めておく)
// ---- step171: 区間リピート。位置は曲の中のバイト(playedBytes と同じ)。A・B を決めるのは loop、くり返すのは読み込みタスク
const uint32_t AB_NONE     = UINT32_MAX;
const uint32_t AB_MIN      = 44100UL * 4;     // 一番短い区間(1秒)
const uint32_t AB_BACK     = 44100UL * 4 / 5; // A は押した所より 0.2秒前から(聞いてから押すまでの分)
const uint32_t AB_FADE     = 128;             // つなぎ目の前と後を、このフレーム数(約3ms)で小さくする(プツッといわないように)
volatile bool     abSet = false, abOn = false;   // A を決めた / B も決めてくり返している
volatile uint32_t abA = 0, abB = 0;
volatile uint32_t abAOff = AB_NONE, abALabel = 0;   // MP3: A の少し前を読み始めるファイルの位置(dataStart から)と、そこから出る音の曲の位置
volatile uint32_t abVer = 0;           // 変わったら画面を描き直す
volatile uint32_t abLaps = 0;
volatile bool     abToA = false;       // 次の seekBy で A へ
bool     abKeep = false;               // 読み込みタスク: 同じ曲を開き直す間、区間をやめない
bool     abHit = false;                // 読み込みタスク: B まで積んだ(A へ戻るまで、来た音は捨てる)
uint32_t abSkipTo = 0;                 // 読み込みタスク: ここまでの音は捨てる(0 なら無し)
uint32_t abFadeIn = AB_FADE;           // 読み込みタスク: 戻ってから出したフレーム数(AB_FADE まで数える)
bool     seekKeep = false;             // 読み込みタスク: seekToPcm などで playedBytes を変えない(前の分がまだバッファにある)
const int AB_RING = 64;
uint32_t abRing[AB_RING][2];           // MP3 の { ファイルの位置, 曲の位置 }
int      abRingN = 0, abRingAt = 0;
portMUX_TYPE abMux = portMUX_INITIALIZER_UNLOCKED;
void abClear() {
  if (!abSet && !abOn) return;
  abOn = abSet = false;
  abVer = abVer + 1;
}
void abRingClear() {
  portENTER_CRITICAL(&abMux);
  abRingN = abRingAt = 0;
  portEXIT_CRITICAL(&abMux);
}
// a より前で一番近い「読み始める所」
void abFind(uint32_t a) {
  uint32_t off = AB_NONE, lab = 0;
  portENTER_CRITICAL(&abMux);
  for (int i = 0; i < abRingN; i++)
    if (abRing[i][1] <= a && (off == AB_NONE || abRing[i][1] > lab)) { off = abRing[i][0]; lab = abRing[i][1]; }
  portEXIT_CRITICAL(&abMux);
  if (off != AB_NONE && a - lab > 5UL * 44100 * 4) off = AB_NONE;   // 離れすぎ(捨てる分が多い)
  abALabel = lab;
  abAOff = off;
}
volatile bool     pendingSwitch = false;   // 前の曲を出し終えたら、画面の曲を pendingIdx に切り替える(読み込みタスクが見る)
int               pendingIdx    = -1;
uint32_t          playedRem     = 0;       // advancePlayed の端数(出力側だけが使う)
volatile int  curPos     = -1;       // 再生中の曲が order の何番目か(読み込みタスクが開いたら更新)
volatile int  curIdx     = -1;       // 再生中の曲の queue の番号
// step170: 次に再生(書き換えるのは queueLock の中)
const int NX_MAX = 200;                // 1回に割り込ませる曲の数の上限
volatile bool     nxAny    = false;    // このキューに割り込ませた曲がある
volatile int      nxAnchor = -1;       // 最後に鳴らした元のリストの曲(queue の番号)
volatile uint32_t nxGen    = 0;        // 割り込みが変わるたびに増やす(クロスフェードの次の曲の BPM を捨てる合図)
volatile int  switchReq  = -1;       // loop → 読み込みタスク: order のこの番目へ切り替えて
volatile int  seekReq    = 0;        // step24: loop → 読み込みタスク: 今の曲の中をこの秒数だけ飛んで(0 なら無し)
volatile int  switchDir  = 1;        // 切り替え先が再生できないとき、飛ばす向き(1: 次へ、-1: 前へ)。switchReq より先に書く
volatile int  outputMode = START_OUTPUT;
volatile int  modeReq    = -1;       // loop → 読み込みタスク: この出力先へ切り替えて
volatile bool paused     = false;
volatile bool muting     = false;    // 切り替え中。出力側は無音を出し、バッファに触らない
volatile bool muteAck    = false;    // 今の出力先が muting を見たら true
// step41: DAC(I2S)とアンプ
const uint32_t DAC_IDLE_MS  = 3000;   // 有線で一時停止がこれだけ続いたら I2S を止める
const uint32_t DAC_SETTLE_MS = 60;    // I2S を開いてからアンプを入れるまで(無音を出しておく)
const uint32_t AMP_WAIT_MS  = 300;    // アンプの ON/OFF を loop が書くのを待つ上限
volatile bool dacOn   = false;        // I2S が動いている
volatile bool ampWant = false;        // i2sTask の希望(loop が MCP23017 に書く)
volatile bool ampIs   = false;        // MCP23017 に書けた値(step134: 入れるときは TPA6130A2 のレジスターも書けたら)
// step134: TPA6130A2(loop だけが使う)
uint8_t  ampVol       = AMP_VOL_DEF;  // レジスター2 の音量(シリアル ampvol で変える。覚えない)
bool     ampRegsOk    = false;        // GPA6 を HIGH にしてから、レジスター1・2 を書けた
uint32_t ampEnAt      = 0;            // GPA6 を HIGH にした時刻
uint8_t  ampRegFails  = 0;            // 書けなかった回数(AMP_REG_TRIES であきらめる)
uint32_t ampRegWrites = 0;            // 書けた回数(シリアル amp で出す)
// step134: 有線の音量の上限(i2sTask が音量と一緒に掛ける。Q15、32768 = 0dB。シリアル wcap で変える。覚えない)
int32_t  wcapQ15(int db) { return (int32_t)lroundf(32768.0f * powf(10.0f, db / 20.0f)); }
int      wiredCapDb   = WIRED_CAP_DB;
volatile int32_t wiredCapQ15 = wcapQ15(WIRED_CAP_DB);   // −10dB = 10362
volatile uint32_t dacStops = 0, dacStarts = 0;
volatile bool noPlayable = false;    // 再生できる曲が1つもない(メニューから選び直せる)
volatile bool readerStop    = false; // loop → 読み込みタスク: ファイルを閉じて止まって(電源を切る前)
volatile bool readerStopped = false; // 読み込みタスクが止まった
volatile int  volume     = VOL_START;
// step166: カセットモード
//   始め・止めの音(出力側だけが使う)
cas::Glide casG;                       // casG.rate: 今の速さ(0〜cas::ONE)
volatile uint32_t casFillAt = 0;       // 出力側が最後に音を取りに来た時刻
cas::Hiss casZ;                        // step167: サー音
rec::Noise recZ;                       // step172: レコードのプチプチ
volatile bool casWound = false;        // step172: 手で回した後(針は落としていないので、針の音は出さない)
bool     casVaried = false;            // casG.h の後ろ 4フレームは、受け取ったがまだ出していない(そのまま流す前に出す)
bool     casPrime  = true;             // step167: casG.h の後ろ 4フレームがまだ無い(render の前に受け取る)
bool     casClear  = true;             // step167: 音が飛んだ(曲の切り替え・飛ぶ・巻き戻し)。前の音の残りは使わない
bool     casWaiting = false;           // 動き出す前に、バッファが少したまるのを待っている
uint32_t casWaitAt = 0;
//   巻き戻し・早送り
const uint32_t CAS_SNIP = 15876;       // 切れ端 1つのフレーム数(0.36秒)
int16_t* casSnip[2] = { nullptr, nullptr };   // PSRAM。初めて使うときに取って、持っておく
volatile int  casWind   = 0;           // loop → 読み込みタスク: −1 = 巻き戻し、1 = 早送り、0 = 離した
volatile bool casActive = false;       // 読み込みタスク: 巻き戻し・早送りの最中
volatile bool casOutOn  = false;       // 出力側は audioBuf でなく切れ端を鳴らす
volatile bool casQuiet  = false;       // 曲の端まで来た: 無音にする
volatile int  casNext   = -1;          // 読み込みタスク → 出力側: 次に鳴らす切れ端(出力側が取ると −1)
volatile uint32_t casNextStep = 2 << 16;      // その切れ端の速さ(Q16)
volatile bool casRev    = false;
int      casCur = -1;                  // 出力側: 今の切れ端
uint32_t casCurPos = 0, casCurStep = 2 << 16;
bool     casCapOn = false;             // 読み込みタスク: デコードした音を切れ端に取り込む
uint32_t casCapN = 0;
int      casCapTo = 0;
int      casState = 0;                 // 0 = 次の所を選ぶ、1 = 取り込み中、2 = 渡した(取られるのを待つ)
int      casDir = 0;
int64_t  casTarget = 0;                // 今の位置(曲の中。44.1kHz のバイト)
uint32_t casBeginAt = 0, casMoveAt = 0, casPieceAt = 0, casPubAt = 0;
uint32_t casCostMs = 0;                // 切れ端 1つの用意にかかる時間(ならした値)
uint32_t casPieces = 0, casCostSum = 0, casCostMax = 0;   // シリアル cas に出す
volatile uint32_t casRepeats = 0;      // 間に合わず、同じ切れ端をもう一度鳴らした回数
bool curIsMp3    = false;            // 読み込みタスクだけが使う
bool curIsFlac   = false;            // step63: 読み込みタスクだけが使う
fl::Decoder    flacDec;              // step63
fl::StreamInfo flacInfo;
uint32_t       flacSkip = 0;         // step63: 飛んだあと、これだけのサンプルを捨てる
int16_t*       flacOut  = nullptr;   // step63: 16bit ステレオにした音(PSRAM)
const int      FLAC_OUT_FRAMES = 1024;
bool curIsM4a    = false;            // step97: 読み込みタスクだけが使う
m4a::Decoder   m4aDec;               // step97(表とデコーダーは PSRAM。曲を開くたびに表を読み直す)
m4a::Info      m4aInfo;
bool           m4aReady = false;     // step97: m4aDec.begin が済んだ
bool curIsOgg    = false;            // step106: 読み込みタスクだけが使う
ogv::Decoder   oggDec;               // step106(作業用 256KB は PSRAM。曲を開くたびに表を作り直す)
ogv::Info      oggInfo;
bool           oggReady = false;     // step106: oggDec.begin が済んだ
int16_t*       oggOut   = nullptr;   // step106: モノラルを広げる所(PSRAM。ogv::MAX_FRAMES × 2ch)
uint32_t curRate  = 44100;          // step16: 今の曲のサンプリング周波数(44100 / 48000。読み込みタスクだけが使う)
                                    // step115: pushAudio に入る音の周波数(88.2k〜192k は半分にした後)。8k〜47.9k もある(vr で 44.1k に)
uint32_t fileRate = 44100;          // step115: ファイルの中の周波数
uint8_t  decimK   = 0;              // step115: 何回半分にするか(0・1・2)
bool rsReady      = false;           // step16: 48kHz の変換の準備ができた(できなければ 48kHz の曲は飛ばす)
int16_t* rsOut    = nullptr;         // step16: 変換した音を入れる所(MAX_IN フレーム分)
// step17: 再生の速さ(×100)。loop が変え、読み込みタスクが読む
const uint8_t SPEEDS[] = { 75, 90, 100, 110, 125, 150 };
const int SPEED_COUNT = sizeof(SPEEDS) / sizeof(SPEEDS[0]);
volatile int playSpeed = 100;
bool tsReady   = false;              // step17: 速さを変える準備ができた(できなければ 1.0倍のまま)
int16_t* tsOut = nullptr;            // step17: 速さを変えた音を入れる所(ts::OUT_FRAMES フレーム分)
// step19: 音の高さ(半音いくつ分)。loop が変え、読み込みタスクが読む
const int PITCH_MIN = -6, PITCH_MAX = 6;
volatile int pitchSemi = 0;
bool pitchReady = false;             // step19: 高さを変える準備ができた(速さの準備と vr の両方)
int16_t* vrOut  = nullptr;           // step19: 読み出した音を入れる所(vr::MAX_OUT フレーム分)
// 読み込みタスクだけが使う: 今かけている速さ・高さと、使っている変換
int  appliedSpeed = 100, appliedPitch = 0;
bool vrOn      = false;              // true なら vr で読み出す(高さが 0 以外)
bool rateDirty = true;               // 曲を開いた(曲の周波数が変わったかもしれない)ので、vr の割合を決め直す
// step21: イコライザー。loop が eqGain を書いてから eqVer を増やす。読み込みタスクは eqVer が変わったら係数を作り直す
const int EQ_CUSTOM = 6;               // 「カスタム」(自分で変えた値。プリセットとは別に覚えておく)
const int EQ_PRESET_COUNT = 7;
const char* const EQ_NAMES[EQ_PRESET_COUNT] = { "フラット", "低音強め", "高音強め", "ボーカル", "ドンシャリ", "小音量用", "カスタム" };
const int8_t EQ_PRESETS[EQ_CUSTOM][eq::BANDS] = {
  {  0, 0,  0, 0, 0 },                 // フラット(何もしない)
  {  6, 3,  0, 0, 0 },                 // 低音強め
  {  0, 0,  0, 3, 6 },                 // 高音強め
  { -2, 0,  3, 2, 0 },                 // ボーカル(声のあたりを持ち上げる)
  {  5, 2, -2, 2, 5 },                 // ドンシャリ(低音と高音を持ち上げる)
  {  6, 2,  0, 2, 4 },                 // 小音量用(音を小さくしたとき聞こえにくい低音・高音を足す)
};
volatile int8_t eqGain[eq::BANDS] = { 0, 0, 0, 0, 0 };
int8_t  eqCustom[eq::BANDS] = { 0, 0, 0, 0, 0 };
int     eqPreset = 0;
// step22: 係数は loop が作って eqSlot に置き、出力側(BT のコールバック・i2sTask。どちらもコア0)が使う
eq::Coefs eqSlot[2];                   // 交互に使う(出力側が読んでいる方には書かない)
volatile int eqSlotIdx = 0;            // 今出している方
volatile uint32_t eqVer = 0;           // 出しなおすたびに増やす(0 = まだ作っていない)
uint32_t eqUsedVer = 0;                // 出力側だけが使う
volatile uint32_t tmEq = 0;            // イコライザーにかかった時間(µs の合計、出力側)
bool eqEditing = false;                // イコライザーの一覧で、バンドの値を変えている途中(前/次で値が変わる)
// step23: 設定(loop だけが使う)。値はそれぞれの表の何番目か
int  setBl   = BL_LEVEL_DEF;           // 明るさ(BL_LEVELS)
int  setDim  = DIM_DEF;                // 暗くなるまで(DIM_SECS)。step78: 電池のとき
int  setOff  = OFF_DEF;                // 消えるまで(OFF_SECS)。step78: 電池のとき
int  setDimU = 0;                      // step78: USB 給電のとき 暗くなるまで(0 = 電池と同じ、k = DIM_SECS[k-1])
int  setOffU = 0;                      // step78: USB 給電のとき 消えるまで(0 = 電池と同じ、k = OFF_SECS[k-1])
int  setAuto = AUTO_DEF;               // 自動で電源を切るまで(AUTO_MINS)
int  setSkS  = SEEK_S_DEF;             // step27: 短く飛ぶ秒数(SEEK_S_SECS)
int  setSkL  = SEEK_L_DEF;             // step27: 長く飛ぶ秒数(SEEK_L_SECS)
// step48: 音量の上限(VOL_LIM_PCT の何番目か。0 = 上限なし)。有線と BT で別々
const int VOL_LIM_PCT[] = { 100, 90, 80, 70, 60, 50, 40, 30, 20 };
const int VOL_LIM_COUNT = sizeof(VOL_LIM_PCT) / sizeof(VOL_LIM_PCT[0]);
int  setVlW  = 0;                      // 有線
int  setVlB  = 0;                      // BT
const int RG_COUNT = 3, RG_DEF = 1;    // step57: 音量をそろえる
const char* const RG_NAMES[RG_COUNT] = { "オフ", "曲ごと", "アルバムごと" };
int  setRg   = RG_DEF;
const int ART_V_SMALL = 0, ART_V_FULL = 1, ART_V_TITLE = 2, ART_V_COUNT = 3;   // step59: アルバムアートの出し方
const char* const ART_V_NAMES[ART_V_COUNT] = { "小さく", "全画面", "曲名・時間のみ" };
int  setArtV = ART_V_SMALL;
const int BV_BAR = 0, BV_PCT = 1, BV_BLOCK = 2, BV_MV = 3, BV_COUNT = 4;   // step65: 電池の表示
const char* const BV_NAMES[BV_COUNT] = { "少しずつ減る", "%", "4ブロック", "電圧" };
int  setBatV = BV_BAR;
bool holdOn  = false;                  // step48: ボタンのロック(電源ボタンの短押しでかけ・外す。覚えない)
bool setEditing = false;              // 設定の一覧で、値を変えている途中(前/次で値が変わる)
bool setDirty   = false;               // 変えたが、まだ NVS に書いていない
// 「設定」の行
int  setStyle = 0;                     // step31: スタイル(STYLE_NAMES の何番目か)
int  setTheme = 0;                     // step28: 色。step31: 0 = スタイルに合わせる、k = THEMES[k - 1]
const int SET_ITEMS    = 57;           // step172: レコード(51〜56)。step168: BT の番号・記録(49・50)。step167: カセットの画面・ゆれ・サー音(46〜48)。step166: カセット(43〜45)。step149: 有線イヤホン(42)。step146: 有線のとき BT(41)
//                                          // step142: 鳴らすもの・アラーム音(39・40)。 step141: アラームの 4つ(35〜38)。 step140: LED の 4つ(31〜34)。 step138: 「十字キー」(29)・「戻る・メニュー」(30)。step135: 「上に出すもの」(28)。step128: 「動き」(27)           // step85: 「電池の記録」で 1つ増えた。step94: 「下がる速さ」(24)。step98: 「画面いっぱいの絵」(25)。step99: 「絵の広げ方」(26)
// step64: 画面(0〜6)・音(7〜9)・操作(10〜12)・本体(13〜15)の順に並べ替えた。
// step75: 音に「クロスフェード」(8)と「同じアルバムの見分け方」(9)を足して、後ろを 2つずらした
// step78: 画面に「USB 暗くなるまで」(4)と「USB 消えるまで」(6)を足して、後ろを 2つずらした
const int SET_BL       = 0;            // 明るさ
const int SET_STYLE    = 1;            // step31: スタイル
const int SET_THEME    = 2;            // step28: 色(step31 で「テーマ」から名前を変えた)
const int SET_DIM      = 3;            // 暗くなるまで(step78: 電池のとき)
const int SET_DIMU     = 4;            // step78: USB 給電のとき 暗くなるまで
const int SET_OFF      = 5;            // 消えるまで(step78: 電池のとき)
const int SET_OFFU     = 6;            // step78: USB 給電のとき 消えるまで
const int SET_ARTV     = 7;            // step59: アルバムアートの出し方
const int SET_BATV     = 8;            // step65: 電池の表示
const int SET_VZB      = 9;            // step79: 視覚化の拍(音で見る / BPM)
const int SET_RG       = 10;           // step57: 音量をそろえる
const int SET_XF       = 11;           // step75: クロスフェード
const int SET_XFA      = 12;           // step75: 同じアルバム(重ねない)の見分け方
const int SET_XFB      = 13;           // step79: 重ねる長さ(秒 / 拍)
const int SET_XFQ      = 14;           // step79: 拍の頭から重ねる
const int SET_VLW      = 15;           // step48: 音量の上限(有線)
const int SET_VLB      = 16;           // step48: 音量の上限(BT)
const int SET_SKS      = 17;           // step27: 短く飛ぶ秒数
const int SET_SKL      = 18;           // step27: 長く飛ぶ秒数
const int SET_FKEYS    = 19;           // step24: 「ファンクションキー >」
const int SET_AUTO     = 20;           // 自動で電源を切る
const int SET_BLOG     = 21;           // step85: 電池の記録(オフ / オン)
const int SET_WIFI     = 22;           // step51: 「Wi-Fi モード」(決定で再起動して入る)
const int SET_INFO     = 23;           // 「情報 >」
const int SET_VZF      = 24;           // step94: スペクトラムの棒の下がる速さ(NVS "vzf")
// step94: 棒がいっぱいから 0 まで下がる秒数・印がとどまる時間・印が下がる秒数(時間あたりで下げる)
const int VZF_COUNT = 3;  const char* const VZF_NAMES[VZF_COUNT] = { "ゆっくり", "普通", "速い" };
const float    VZF_BAR_SEC[VZF_COUNT]  = { 0.67f, 0.33f, 0.17f };   // ゆっくり = step92 までと同じ
const uint32_t VZF_HOLD_MS[VZF_COUNT]  = { 400, 250, 150 };
const float    VZF_PEAK_SEC[VZF_COUNT] = { 1.33f, 0.67f, 0.33f };
const int VZF_DEF = 1;                 // 普通
int setVzF = VZF_DEF;
const int SET_GMF      = 25;           // step98: 画面いっぱいの絵の速さ(NVS "gmf")
const int GMF_COUNT = 2;  const char* const GMF_NAMES[GMF_COUNT] = { "普通", "速い" };
const uint32_t GMF_MS[GMF_COUNT] = { 50, 33 };               // 描く間隔(20枚/秒 / 30枚/秒)
const uint32_t GMF_HZ[GMF_COUNT] = { 40000000, 80000000 };   // 絵を送る間だけの液晶の SPI の速さ(文字やメニューはいつも LCD_SPI_HZ)
int setGmF = 0;
const int SET_GMS      = 26;           // step99: 画面いっぱいの絵の広げ方(NVS "gms")
const int GMS_COUNT = 2;  const char* const GMS_NAMES[GMS_COUNT] = { "点のまま", "なめらか" };
int setGmS = 1;                        // step99: 最初は なめらか
const int SET_ANIM     = 27;           // step128: 一覧の動き(NVS "anim")
const int ANIM_COUNT = 2;  const char* const ANIM_NAMES[ANIM_COUNT] = { "なし", "なめらか" };
int setAnim = 1;                       // step128: 最初は なめらか
const int SET_TOPC     = 28;           // step135: 再生画面の上の真ん中に出すもの(NVS "topc")
const int TOPC_CLOCK = 0, TOPC_TRACK = 1, TOPC_COUNT = 2;
const char* const TOPC_NAMES[TOPC_COUNT] = { "時計", "曲番号" };
int setTopC = TOPC_CLOCK;              // step135: 最初は 時計(12-18 ユーザーが選んだ)
const int SET_KEYM     = 29;           // step138: 十字キーのプリセット(NVS "keym")
const int KEYM_STD = 0, KEYM_OLD = 1, KEYM_COUNT = 2;
const char* const KEYM_NAMES[KEYM_COUNT] = { "標準", "今まで通り" };
int setKeyM = KEYM_STD;                // step138: 最初は 標準(12-21 ユーザーが選んだ)
const int SET_BSWP     = 30;           // step138: 戻る・メニューの入れ替え(NVS "bswp")
const char* const BSWP_NAMES[2] = { "ふつう", "入れ替え" };
int setBswp = 0;
const int SET_BTW      = 41;           // step146: 有線のとき BT(NVS "btw")
const int BTW_COUNT = 2;
const char* const BTW_NAMES[BTW_COUNT] = { "今まで通り", "探さない" };
int setBtw = 1;                        // 最初は 探さない
const int SET_JACK     = 42;           // step149: 有線イヤホン(NVS "jack")
const int JACK_OFF = 0, JACK_PAUSE = 1, JACK_ALL = 2, JACK_COUNT = 3;
const char* const JACK_NAMES[JACK_COUNT] = { "使わない", "抜くと停止", "停止+ボタン" };
int setJack = JACK_ALL;                // 最初は 止める+ボタン
// step166: カセット(NVS "cas"・"casg"・"casw")
const int SET_CAS = 43, SET_CASG = 44, SET_CASW = 45;
const char* const CAS_NAMES[2] = { "オフ", "オン" };
int setCas = 0, setCasG = 1, setCasW = 1;   // カセットモードは最初 オフ。中の 2つは オン
// step167: カセットの画面(NVS "casv")・ゆれ("casf")・サー音("cash")
const int SET_CASV = 46, SET_CASF = 47, SET_CASH = 48;
const char* const CASF_NAMES[3] = { "オフ", "弱い", "強い" };
const char* const CASH_NAMES[3] = { "オフ", "小さい", "大きい" };
int setCasV = 1, setCasF = 1, setCasH = 1;
// step172: レコード(NVS "rec"・"recv"・"recg"・"recw"・"recf"・"recp")。カセットとは、どちらか片方だけ
const int SET_REC = 51, SET_RECV = 52, SET_RECG = 53, SET_RECW = 54, SET_RECF = 55, SET_RECP = 56;
int setRec = 0, setRecV = 1, setRecG = 1, setRecW = 1, setRecF = 1, setRecP = 1;
void modeExcl(bool recWins) {          // 両方オンなら、片方をオフに
  if (setCas && setRec) (recWins ? setCas : setRec) = 0;
}
bool windOn() { return (setCas && setCasW) || (setRec && setRecW); }   // 左・右を押し続けて巻き戻し・早送り(手で回す)
// step168: BT の番号の決め方(NVS "btio")・BT の記録("btlg")
const int SET_BTIO = 49, SET_BTL = 50;
const char* const BTIO_NAMES[3] = { "自動", "入力する", "聞かない" };
int setBtIo = 0, setBtL = 0;
// step140: LED が何を表すか
const int SET_LEDM = 31, SET_LEDB = 32, SET_LEDG = 33, SET_LEDR = 34;   // NVS "ledm"・"ledb"・"ledg"・"ledr"
const int LM_ALL = 0, LM_WARN = 1, LM_OFF = 2, LM_COUNT = 3;
const char* const LM_NAMES[LM_COUNT] = { "全部", "注意だけ", "消す" };
const int LR_NONE = 0, LR_BT = 1, LR_PLAY = 2, LR_WARN = 3, LR_BATT = 4, LR_LOCK = 5, LR_LOCKON = 6, LR_CHG = 7, LR_MUSIC = 8,
          LR_PAUSE = 9, LR_WIRED = 10, LR_SLEEP = 11, LR_ON = 12, LR_COUNT = 13;
const char* const LR_NAMES[LR_COUNT] = { "使わない", "BT", "再生中", "注意ランプ", "電池の注意", "ロックの合図", "ロック中", "充電中", "曲に合わせて",
                                         "一時停止中", "有線で出力", "スリープタイマー", "いつも点ける" };
const int LED_DEF[3] = { LR_BT, LR_PLAY, LR_WARN };   // 青・緑・赤
int setLedM = LM_ALL;
int setLed[3] = { LR_BT, LR_PLAY, LR_WARN };
volatile bool    ledTap  = false;      // 「曲に合わせて」を使っている(eqOutput が ledPeak を書く)
volatile int32_t ledPeak = 0;          // 低い音の一番大きい所(loop が読んだら 0 に戻す)
uint32_t         ledHoldAt = 0;        // ロック中にボタンを押した時刻(0 = なし)
// step141: アラーム
const int SET_ALM = 35, SET_ALH = 36, SET_ALT = 37, SET_ALV = 38;   // NVS "alm"・"alh"・"alt"・"alv"
const char* const ALM_NAMES[al::M_COUNT] = { "オフ", "1回だけ", "毎日", "平日", "土日" };
const int ALV_COUNT = 8, ALV_DEF = 3;
const int ALV_PCT[ALV_COUNT] = { 10, 20, 30, 40, 50, 60, 70, 80 };   // 鳴らす音量(%)。音量の上限も効く
const int AL_STEP_MIN = 5;             // 分は 5分ごと
int setAlm = al::M_OFF, setAlH = 7, setAlT = 0, setAlV = ALV_DEF;
const int      AL_PREP_SEC    = 120;       // これだけ前に起きて BT をつなぐ
const int      AL_LATE_SEC    = 600;       // これより遅れたら鳴らさない
const int      AL_SNOOZE_SEC  = 300;
const uint32_t AL_FADE_MS     = 40000;
const uint32_t AL_RING_MS     = 600000;    // 誰も止めなければ 10分で止める
volatile bool  alRing     = false;         // 鳴っている(読み込みタスクも見る)
uint32_t       alRingAt   = 0;
uint32_t       alFadeAt   = 0;             // 音が出始めた時刻(0 = まだ)
int            alVolWas   = 0;             // 鳴らす前の音量
int64_t        alSnoozeAt = 0;             // 「もう一度」・眠る前に決めた時刻(0 = なし)
int64_t        alFired    = 0;             // 最後に鳴らした時刻(同じ時刻に 2回鳴らさない)
// step142: 鳴らすもの・アラーム音
const int SET_ALS = 39, SET_ALK = 40;          // NVS "als"・"alk"(選んだ曲・フォルダは "alp")
const int ALS_RESUME = 0, ALS_PICK = 1, ALS_TONE = 2, ALS_COUNT = 3;
const char* const ALS_NAMES[ALS_COUNT] = { "続きの曲", "選んだ曲", "アラーム音" };
const int ALK_COUNT = 3;
const char* const ALK_NAMES[ALK_COUNT] = { "電子音", "チャイム", "やさしい" };
int            setAls     = ALS_RESUME, setAlK = 0;
String         alPath;                     // 選んだ曲("/a/b.mp3")かフォルダ("/a/"。最後に "/")
volatile bool  alTone     = false;         // アラーム音を出している(出力側が見る)
volatile uint32_t alToneN = 0;             // アラーム音の何フレーム目か(出している出力側だけが進める)
uint32_t       alPrevUntil = 0;            // 試しに鳴らすのをやめる時刻(0 = 試していない)
int            alRepWas   = -1;            // 選んだ曲の間 1曲リピートにした: 前のリピート(-1 = 変えていない)
const uint32_t AL_TONE_FALLBACK_MS = 4000; // 鳴らし始めてこれだけたっても曲を鳴らせなければアラーム音
const uint32_t AL_PREVIEW_MS       = 3000;
const int32_t  AL_TONE_AMP         = 16000; // アラーム音の大きさ(音量を掛ける前)
bool           alWoke     = false;         // アラームのために自分で起きた
// step143: アラーム待ちの間の電池の電圧(眠っている間も覚えている)
const int     AL_BAT_MAX = 96;
const uint8_t AB_SLEEP = 0, AB_TIMER = 1, AB_BUTTON = 2, AB_USB = 0x80;
RTC_DATA_ATTR uint8_t  alBatN = 0;
RTC_DATA_ATTR bool     alBatSaved = true;
RTC_DATA_ATTR int64_t  alBatT[AL_BAT_MAX];
RTC_DATA_ATTR uint16_t alBatMv[AL_BAT_MAX];
RTC_DATA_ATTR uint8_t  alBatK[AL_BAT_MAX];
bool alBatFlushDone = false;
RTC_DATA_ATTR int64_t alWake = 0;          // 眠っている間も覚えている: 鳴らす時刻(0 = アラーム待ちではない)
const int BLOG_COUNT = 2;  const char* const BLOG_NAMES[BLOG_COUNT] = { "オフ", "オン" };   // step85
int setBLog = 0;
// step79: 曲ごとの BPM(曲と同じ名前の .bpm)を試す設定
const int VZB_COUNT = 2;  const char* const VZB_NAMES[VZB_COUNT] = { "音で見る", "BPM" };
const int XFB_COUNT = 3;  const char* const XFB_NAMES[XFB_COUNT] = { "秒で", "4拍", "8拍" };
const uint8_t XFB_BEATS[XFB_COUNT] = { 0, 4, 8 };
const int XFQ_COUNT = 2;  const char* const XFQ_NAMES[XFQ_COUNT] = { "オフ", "オン" };
int setVzB = 0, setXfB = 0, setXfQ = 0;
// step75: クロスフェード(曲の終わりと次の曲の頭を重ねる秒数)
const int XF_COUNT = 4;
const uint8_t XF_SECS[XF_COUNT] = { 0, 2, 4, 6 };
const char* const XF_NAMES[XF_COUNT] = { "オフ", "2秒", "4秒", "6秒" };
const int XF_DEF = 0;
int setXf = XF_DEF;
// step75: 同じアルバムの曲どうしは重ねない。その見分け方(0 = 同じフォルダ、1 = タグのアルバム名。アルバム名が無い曲はフォルダで)
// step76: 2 = なし(フォルダもアルバムも見ず、いつも重ねる。長い曲・1曲リピートなどは今まで通り重ねない)
const int XFA_FOLDER = 0, XFA_ALBUM = 1, XFA_NONE = 2, XFA_COUNT = 3;
const char* const XFA_NAMES[XFA_COUNT] = { "同じフォルダ", "同じアルバム", "なし" };   // 設定の行は「重ねない曲」(1行に収まるよう短く)
int setXfA = XFA_FOLDER;
const int SEC_COUNT    = 4;            // step64: 設定の見出しの数
const int SEC_FIRST[SEC_COUNT] = { SET_BL, SET_RG, SET_SKS, SET_AUTO };
const char* const SEC_NAMES[SEC_COUNT] = { "画面", "音", "操作", "本体" };

// ---- step24: ファンクションキー ----
// ※ enum にすると、Arduino が自動で作る関数宣言が enum より前に置かれてエラーになるので、int の定数にしている
// 1つの操作
// step27: 4・5 は「短く戻る/進む」(秒数は設定で選ぶ)、19・20 に「長く戻る/進む」を足した。
// 番号は NVS に保存しているので、足すときはいつも最後に足す
const int FA_NONE = 0, FA_SHUFFLE = 1, FA_REPEAT = 2, FA_OUTPUT = 3, FA_BACK_S = 4, FA_FWD_S = 5, FA_ADDPL = 6,
          FA_SPEED = 7, FA_PITCH = 8, FA_EQNEXT = 9, FA_SOUNDRESET = 10,
          FA_OPEN_FOLDER = 11, FA_OPEN_M3U = 12, FA_OPEN_QUEUE = 13, FA_OPEN_BT = 14, FA_OPEN_EQ = 15, FA_OPEN_SET = 16,
          FA_SCREENOFF = 17, FA_SLEEP = 18, FA_BACK_L = 19, FA_FWD_L = 20, FA_DISPLAY = 21, FA_VIZ = 22, FA_CHART = 23, FA_BPM = 24, FA_FAV = 25, FA_CASS = 26, FA_AB = 27, FA_REC = 28, FA_COUNT = 29;   // step172: レコード   // step171: 区間リピート   // step166: カセット   // step80: BPM を決める   // step32: 歌詞、step33: 「表示」(時間・歌詞・スペクトラム・波形を回す)、step34: 視覚化
// 飛ぶ操作(4・5・19・20)の名前は秒数から作る(faName / faShort)ので、ここは使わない
const char* const FA_NAMES[FA_COUNT] = {
  "なし", "シャッフル", "リピート", "BT/有線", "", "", "プレイリストに追加",
  "速さ", "高さ", "EQ プリセット", "音を元に戻す",
  "フォルダ", "プレイリスト", "再生中のリスト", "BT機器", "イコライザー", "設定",   // step90: 「開く」を消した
  "画面を消す", "スリープタイマー", "", "", "表示", "視覚化", "譜面", "BPM", "お気に入り", "カセット", "区間リピート", "レコード" };
// step90: 操作のアイコン(-1 = 無し)。シャッフル・リピート・出力は今の値で変わる(faIcon)
const int8_t FA_ICONS[FA_COUNT] = {
  -1, IC_SHUFFLE, IC_REPEAT, IC_WIRED, IC_REWIND, IC_FFWD, IC_ADDPL,
  IC_SPEED, IC_PITCH, IC_SLIDERS, IC_UNDO,
  IC_FOLDER, IC_PLAYLIST, IC_QUEUE, IC_BT, IC_SLIDERS, IC_GEAR,
  IC_SCREEN, IC_MOON, IC_REWIND, IC_FFWD, IC_CLOCK, IC_BARS, IC_SCORE, IC_METRONOME, IC_HEART, IC_CASSETTE, IC_AB, IC_RECORD };
// 再生画面の下の段に出す短い名前。step32: 「F1」の後ろに収まるよう 12px の字で 4文字まで(英数字は半分の幅)
const char* const FA_SHORT[FA_COUNT] = {
  "なし", "SHUF", "リピート", "BT/有線", "", "", "曲を追加",
  "速さ", "高さ", "EQ", "音を戻す",
  "フォルダ", "m3u", "再生中", "BT機器", "EQ画面", "設定",
  "画面オフ", "タイマー", "", "", "表示", "視覚化", "譜面", "BPM", "お気に", "カセット", "区間", "レコード" };
// プルダウン
const int FG_PLAY = 0, FG_SOUND = 1, FG_OPEN = 2, FG_COUNT = 3;
const int PD_SLOTS = 8;                // step27: 1つのプルダウンの枠の数(画面の高さで 8行まで)
const char* const FG_NAMES[FG_COUNT] = { "再生", "エフェクト", "開く" };
const char* const FG_SHORT[FG_COUNT] = { "再生", "効果", "開く" };   // step32: 再生画面の下の段に出す名前
const int8_t FG_ICONS[FG_COUNT] = { IC_PLAY, IC_SLIDERS, IC_FOLDER };   // step90
// 最初の中身(step26 と同じ。step32: 再生 ▼ の最後に「歌詞」)。FA_NONE の枠は詰めて出す
const uint8_t PD_DEF[FG_COUNT][PD_SLOTS] = {
  { FA_SHUFFLE, FA_REPEAT, FA_OUTPUT, FA_BACK_S, FA_FWD_S, FA_ADDPL, FA_SLEEP, FA_DISPLAY },
  { FA_SPEED, FA_PITCH, FA_EQNEXT, FA_SOUNDRESET, FA_OPEN_EQ, FA_BPM, FA_FAV, FA_AB },   // step171: 区間リピート、step80: BPM を決める、step158: お気に入り
  { FA_OPEN_FOLDER, FA_OPEN_M3U, FA_OPEN_QUEUE, FA_OPEN_BT, FA_OPEN_SET, FA_SCREENOFF, FA_VIZ, FA_CHART },   // step34: 視覚化、step61: 譜面
};
uint8_t pdItems[FG_COUNT][PD_SLOTS];   // step27: 今の中身(設定で変える。NVS の "pd")。setup で PD_DEF を写す
int  pdEditGroup   = 0;                // step27: 中身を変えているプルダウン
bool pdItemEditing = false;            // step27: 中身の一覧で、枠の操作を変えている途中
// 割り当ての値(設定で選ぶ順): 0 = なし、1〜FG_COUNT = プルダウン、それより後 = 1つの操作(FA_SHUFFLE〜)
const int FK_CHOICES = FG_COUNT + FA_COUNT;
const int FK_SLOTS   = 6;              // F1短・F1長・F2短・F2長・F3短・F3長
const int FK_ROWS    = FK_SLOTS + FG_COUNT;   // step27: その下に「再生 ▼ の中身 >」など3行
const uint8_t FK_DEF[FK_SLOTS] = { 1 + FG_PLAY, FG_COUNT + FA_SHUFFLE, 1 + FG_SOUND, FG_COUNT + FA_SOUNDRESET,
                                   1 + FG_OPEN, FG_COUNT + FA_SCREENOFF };
uint8_t fkAssign[FK_SLOTS] = { 1 + FG_PLAY, FG_COUNT + FA_SHUFFLE, 1 + FG_SOUND, FG_COUNT + FA_SOUNDRESET,
                               1 + FG_OPEN, FG_COUNT + FA_SCREENOFF };
bool fkEditing = false;                // ファンクションキーの一覧で、割り当てを変えている途中
// step65: 割り当てを「種類 → 操作」で選ぶ。操作はどれか 1つの種類に入れる(足すときはここにも足す。uitest で確かめる)
const uint8_t PC_PLAY[]  = { FA_SHUFFLE, FA_REPEAT, FA_BACK_S, FA_FWD_S, FA_BACK_L, FA_FWD_L, FA_ADDPL, FA_SLEEP, FA_BPM, FA_FAV, FA_AB };   // step80: BPM、step158
const uint8_t PC_SOUND[] = { FA_OUTPUT, FA_SPEED, FA_PITCH, FA_EQNEXT, FA_SOUNDRESET };
const uint8_t PC_VIEW[]  = { FA_DISPLAY, FA_VIZ, FA_CHART, FA_SCREENOFF };
const uint8_t PC_OPEN[]  = { FA_OPEN_FOLDER, FA_OPEN_M3U, FA_OPEN_QUEUE, FA_OPEN_BT, FA_OPEN_EQ, FA_OPEN_SET };
const uint8_t PC_CAS[]   = { FA_CASS, FA_REC };   // step166: 「エフェクト」「音」とは別の種類
struct PickCat { const char* name; const uint8_t* items; uint8_t count; };
const int PC_COUNT = 5;
const PickCat PICK_CATS[PC_COUNT] = {
  { "再生", PC_PLAY, sizeof(PC_PLAY) }, { "音", PC_SOUND, sizeof(PC_SOUND) },
  { "表示", PC_VIEW, sizeof(PC_VIEW) }, { "開く", PC_OPEN, sizeof(PC_OPEN) }, { "カセット・レコード", PC_CAS, sizeof(PC_CAS) } };
bool pickPd   = false;                 // true なら「▼ の中身」の枠、false なら F キー
int  pickSlot = 0;                     // どの枠か
int  pickCat  = 0;                     // 選んでいる種類(-1 = プルダウン)
// プルダウン(loop だけが使う)
int  pdKey    = -1;                    // 開いているキー(0〜2)。-1 なら閉じている
int  pdGroup  = 0;
int  pdCursor = 0;
// 1つの操作をしたときの知らせ(再生画面の下の段か、一覧の見出しに 1.5秒出す)
String   fkMsg;
uint32_t fkMsgAt = 0;
bool     fkMsgShown = false;
bool     stEatBack = false;            // step173: 「戻る」を聴いた時間の画面が使った
bool     blForceOff = false;           // 「画面を消す」で消した(ボタンを押すまで消しておく)
// step158: お気に入り(loop だけが使う)
const char* FAV_LIST = "/Playlists/お気に入り.m3u8";
int      favNow  = -1;                 // 今の曲が入っているか(1 / 0、-1 = まだ見ていない)
uint32_t favVer  = 0;                  // プレイリストを書き換えたら増やす(見直す合図)
// step160: 聞いた曲の記録(loop だけが使う)
const char* const HIST_FILE   = "/.player/played.txt";       // 1行 = 回数・タブ・曲の場所(先頭 "/")。後の行ほど新しい
const char* const HIST_RECENT = "/.player/最近聞いた曲.m3u8";  // 一覧を開くたびに作り直す
const char* const HIST_MOST   = "/.player/よく聞く曲.m3u8";
const int      HIST_SHOW  = 100;                             // 一覧に出す曲の数
const int      HIST_MAX   = 2000;                            // 覚える曲の数(超えたら古い順に捨てる)
const uint32_t HIST_SLACK = 500;                             // 同じ曲の行がこれだけ増えたら、1曲 1行に書き直す
const uint32_t HIST_SEC   = 30;                              // これだけ聞いたら 1回
uint16_t histCnt[HIST_SHOW];           // 「よく聞く曲」の行の回数
int      histCntN = 0;
String   histPend;                     // まだ SD に書いていない行
bool histIs(const String& p) { return p == HIST_RECENT || p == HIST_MOST; }
// step173: 聴いた時間(loop だけが使う)
const char* const ST_FILE = "/.player/listen.txt";
const int ST_DAY = 0, ST_MON = 1, ST_HOUR = 2, ST_ART = 3, ST_VIEWS = 4;
int       stView = 0, stPage = 0;      // 出している画面と、いくつ前か(0 = 今)
bool      stAsk  = false;              // 「全部消しますか」を出している
bool      stDemo = false;              // 作り物の記録を出している
lt::Data* stD    = nullptr;            // 開いている間だけ
LGFX_Sprite* stSpr = nullptr;
String    stPend;                      // まだ SD に書いていない行
uint32_t  stMs = 0, stCompactAt = 200 * 1024;
int32_t   stDay = 0;                   // stMs の日(0 = 時計なし)・時・アーティスト
int       stHour = 0;
String    stArt;
bool      stBig = false;               // ファイルが大きくなった。止まっているときにまとめる
int      outWant = -1;                 // step25: ファンクションキーで切り替えを頼んだ出力先(outputMode が追いついたら -1)
// step26: スリープタイマー
const uint16_t SLEEP_MINS[] = { 0, 15, 30, 45, 60, 90, 120 };   // 0 = オフ。この後ろに「この曲の終わりまで」
const int      SLEEP_TIMED = sizeof(SLEEP_MINS) / sizeof(SLEEP_MINS[0]);
const int      SLEEP_TRACK = SLEEP_TIMED;          // 「この曲の終わりまで」の番号
const int      SLEEP_CHOICES = SLEEP_TIMED + 1;
const uint32_t SLEEP_FADE_MS = 30000;              // 最後のこの時間で、だんだん小さくする
int      sleepSel = 0;                 // 今の選択(loop だけが使う。電源を切ったら忘れる)
uint32_t sleepEndAt = 0;               // 時間のとき: 終わる時刻(millis)
volatile bool sleepAtTrackEnd = false; // loop → 読み込みタスク: 今の曲が終わったら、次へ進まずに止まって
volatile bool sleepTrackDone  = false; // 読み込みタスク → loop: 曲が終わったので止まっている
volatile int32_t sleepGain = 32768;    // 出力側で掛ける大きさ(Q15。32768 = そのまま)
// step23: 情報の画面で使う
int      songCount = 0;                // SD 全体の曲の数(数えている途中も入る)
bool     songCounted = false;          // 数え終わった
bool     songCounting = false;         // 数えている途中
bool     scanCut = false;              // フォルダが多すぎて、数えなかったフォルダがある
uint64_t sdUsed = 0;                   // SD の使っている量(調べたら入る)
bool     sdUsedKnown = false;
bool     sdUsedBusy = false;           // 調べている途中(画面に「調べています…」と出す)
bool decodeError = false;            // MP3の途中で非対応の形式が出てきた(読み込みタスクだけが使う)
// step42: MP3 の頭と終わりの詰め物(mp3trim。読み込みタスクだけが使う)
uint32_t mp3OpenSkip = MP3_SKIP_FRAMES * MP3_SAMPLES_PER_FRAME;   // 曲の頭で捨てるサンプル数(LAME タグがあれば 1152 + delay + 529)
uint32_t mp3Hold     = 0;             // 曲の終わりで落とすサンプル数(LAME タグの padding - 529。無ければ 0)
bool     mp3Drained  = false;         // 曲の最後まで読んで、残りをデコードし終えた
int  wavBits     = 16;               // WAVの1サンプルのビット数(16 / 24。読み込みタスクだけが使う)
bool wavBE       = false;            // step109: AIFF で、並びが大きい方から(読み込みタスクだけが使う)
int  wavCh       = 2;                // step111: WAV・AIFF のチャンネルの数(step164: 1〜8)
dm::Mix curMix = {};                 // step164: 今の曲(WAV・FLAC、3ch 以上)の混ぜ方。読み込みタスクだけが使う
uint8_t wavKind  = 0;                // step111: PK_INT / PK_FLOAT / PK_U8(aiff.h)

// 画面(loop だけが使う)
const int SCR_PLAYER = 0;
const int SCR_LIST   = 1;
const int L_MENU      = 0;
const int L_BROWSE    = 1;           // フォルダの中身
const int L_PLAYLISTS = 2;           // m3u の一覧
const int L_QUEUE     = 3;           // 再生中のリスト
const int L_ADDTO     = 4;           // 追加先のプレイリストを選ぶ
const int L_PLVIEW    = 5;           // プレイリストの中身
const int L_CONFIRM   = 6;           // 曲を外す・プレイリストを削除する前の確認
const int L_BTDEV     = 7;           // BT機器
const int L_SONGS     = 8;           // step20: 「曲を選ぶ」の中(フォルダ / プレイリスト / 再生中のリスト)
const int L_SOUND     = 9;           // step20: 「音の調整」の中(速さ / 高さ / イコライザー)
const int L_EQ        = 10;          // step21: イコライザー(プリセット / 5つのバンド / すべて 0 に戻す)
const int L_SETTINGS  = 11;          // step23: 設定
const int L_INFO      = 12;          // step23: 情報
const int L_FKEYS     = 13;          // step24: ファンクションキーの割り当て
const int L_PDITEMS   = 14;          // step27: プルダウンの中身
const int L_ARTISTS   = 15;          // step47: アーティストの一覧(目録から)
const int L_ALBUMS    = 16;          // step47: アルバムの一覧(libArtist のアルバム。-1 なら全部)
const int L_TRACKS    = 17;          // step47: アルバム libAlbum の曲
const int L_FKCAT     = 18;          // step65: 割り当ての種類を選ぶ
const int L_FKPICK    = 19;          // step65: 種類の中の操作を選ぶ
const int L_BPM       = 20;          // step80: BPM を決める
const int L_FIND      = 21;          // step161: 曲を探す(字のマス。listCursor = マスの番号、listTop = 一番上に見えるマスの段)
const int L_FOUND     = 22;          // step161: 見つかったもの
const int L_JACKET    = 23;          // step163: ジャケットのマス(listCursor = アルバムの番号、listTop = 一番上に見える段)
const int L_LISTEN    = 24;          // step173: 聴いた時間(行は無い。stDraw が全部描く)
// step80: BPM を決める画面の行と、その状態(loop だけが使う。tapQ〜 は割り込みも使う)
const int BPM_ROWS = 6, BR_TAP = 0, BR_BPM = 1, BR_HALF = 2, BR_OFF = 3, BR_BEAT = 4, BR_DEL = 5;   // step81: クリック音・保存は F キーへ
const float BPM_LAT_WIRED = 0.03f;     // 押した位置から引く、聞こえる音の遅れ(秒)。有線(I2S の DMA)
const float BPM_LAT_BT    = 0.18f;     // BT(イヤホン側のためる分。機器で違う。ずれはクリック音を聞いて「最初の拍」で直す)
bool     bpmToolOn   = false;          // 画面を開いている(出たら loop が bpmToolLeave)
bool     bpmEditing  = false;          // BPM・半分倍・最初の拍・1拍ずらす を 前/次で変えている途中
bool     bpmClick    = true;           // クリック音を出す(覚えない)
int      bpmToolIdx  = -1;             // 開いたときの曲(curIdx)。変わったら読み直す
String   bpmToolSong;                  // その曲のパス
float    bpmEdB = 0.0f, bpmEdOff = 0.0f;       // 画面の値(0 = BPM なし)
float    bpmFileB = 0.0f, bpmFileOff = 0.0f;   // .bpm の値
bool     bpmFileHave = false;          // .bpm がある
bool     bpmDirty    = false;          // 保存していない変更がある
uint32_t bpmDelArmedAt = 0;            // 「.bpm を消す」の 1回目を押した時刻(0 = 押していない)
const int TAP_MAX = 128;               // 叩いた位置を覚える数(約1分)
float    tapT[TAP_MAX];                // 押した曲の位置(秒)
int      tapK[TAP_MAX];                // 何拍目か(最初 = 0)
int      tapN = 0;
float    tapSdBpm = 0.0f;              // BPM のばらつき(± の目安)
volatile bool     tapArmed = false;    // 叩く行にカーソルがある(割り込みが位置を取る)
volatile uint32_t tapQ[8];             // 割り込み → loop: 押したときの playedBytes
volatile uint8_t  tapQW = 0, tapQR = 0;
volatile uint32_t tapRiseUs = 0, tapLastUs = 0;
// step81: 波形とメトロノームの絵
const int      ENV_BIN = 512;          // 波形の 1点(曲のフレーム数、約12ms)
const uint32_t ENV_MAX = 131072;       // 覚える点の数(約25分。越えた所は出さない)
uint8_t*       bpmEnv  = nullptr;      // 点ごとの音の大きさ(0 = まだ流れていない)。PSRAM
volatile bool  bpmEnvOn = false;       // 出力側が bpmEnv に書く
LGFX_Sprite*   bpmSpr  = nullptr;      // 絵の所を描く(PSRAM)
uint32_t       bpmGfxAt = 0;           // 最後に描いた時刻
float          bpmEnvGain = 30.0f;     // 波形の高さの目安(大きい音に合わせ、ゆっくり下げる)
const int      BPM_GFX_Y = 30;         // 絵の所の上端
// step82: BPM の区間(曲の途中で BPM が変わる)。形と計算は bpm_map.h
BpmMap bpmMapNow;                      // 今の曲(視覚化。BPM の画面の間は画面の値)
BpmMap bpmFileMap;                     // BPM の画面: .bpm の区間(保存で @ の行を書き直す)
BpmMap clickMap;                       // クリック音(出力側が読む。loop が書く間は clickOn を下ろす)
int  screen     = SCR_PLAYER;
bool playerDirty = true;             // 再生画面を全部描き直す
int  listKind   = L_MENU;
int  listCursor = 0;
int  listTop    = 0;                 // 画面の一番上に出ている項目
bool listFromPlayer = false;         // 再生中のリストを再生画面から開いた(戻るで再生画面へ)
NameList browse;                     // L_BROWSE / L_PLAYLISTS の中身(一覧を閉じたらメモリを返す)
String browseDir = "/";              // L_BROWSE で開いているフォルダ(最後に "/" を付ける)
bool browseHasAudio = false;         // 先頭に「このフォルダを再生」を出す
bool browseCut = false;              // 多すぎて途中までしか読めなかった
// プレイリストへの追加
String addPath;                      // 追加する曲(先頭に "/")。addIsFolder ならフォルダ(最後に "/")
bool   addIsFolder   = false;
int    addNxIdx      = -1;           // step170: 「割り込みをやめる」を出す曲(queue の番号。-1 なら「次に再生」)
int    addFromKind   = -1;           // 追加し終わったら戻る一覧(-1なら再生画面)
int    addFromCursor = 0;
// プレイリストの中身
String plPath;                       // 開いているプレイリスト(先頭に "/")
int    plFromKind   = L_PLAYLISTS;   // 戻るで帰る一覧
int    plFromCursor = 0;
// step168: 番号の画面・BT の記録(中身は casShot の前)
extern bool prOpen;
extern QueueHandle_t btLogQ;
// 確認
const int CF_REMOVE = 0;             // 曲を外す
const int CF_DELETE = 1;             // プレイリストを削除する
int    confirmAction = CF_REMOVE;
int    confirmIdx    = -1;           // 外す曲がプレイリストの何番目か
String confirmName;
String confirmPath;                  // step170: その曲(先頭に "/")
// BT機器。btSaved / btScan / btPeer は BT のタスクも使うので、btMux を取ってからさわる
portMUX_TYPE btMux = portMUX_INITIALIZER_UNLOCKED;
BtDev    btSaved[BT_SAVED_MAX];      // 覚えている機器(新しくつながった順)
int      btSavedCount = 0;
BtDev    btScan[BT_SCAN_MAX];        // 見つかった機器
int      btScanCount = 0;
uint32_t btScanCod[BT_SCAN_MAX];      // step148: 見つかった機器の Class of Device(btScan と同じ番号。BtDev は NVS の形なので変えない)
uint8_t  btDiscAddr[ESP_BD_ADDR_LEN]; // step148: 最後の DISC_RES のアドレスと分類(BT のタスクだけが書く)
uint32_t btDiscCod = 0;
uint8_t  btWarnAddr[ESP_BD_ADDR_LEN]; // step148: 「送る側」と知らせた機器(loop だけ)
uint32_t btWarnAt = 0;
volatile uint32_t btVersion = 0;     // 上の2つが変わるたびに増やす(一覧を描き直す)
BtDev    btPeer;                     // つなごうとしている機器(つながったら覚える)
// 以下は loop だけが使う
bool     btConnKnown = false;        // 今つながっている機器が分かっている
BtDev    btConn;                     // 今つながっている機器
BtRow    btRows[1 + BT_SAVED_MAX + BT_SCAN_MAX];   // 一覧の行(描くたびに作り直す)
int      btRowCount = 0;
// 電池・電源(loop だけが使う)
uint32_t batMv       = 0;           // 電池の電圧(なめらかにしたもの)。0ならまだ読んでいない
int      batPct      = 0;            // 画面に出す残量(%)。少しの揺れでは変えない
uint32_t lastInputAt = 0;            // 最後にボタン(イヤホンのボタンも)が押された時刻
uint8_t  blLevel     = 0;            // 今の画面の明るさ
// 続きから再生
const int SRC_FOLDER = 0;            // 再生キューはフォルダの曲(srcPath はフォルダ。最後に "/")
const int SRC_M3U    = 1;            // 再生キューはプレイリスト(srcPath は m3u のパス)
int      srcKind     = SRC_FOLDER;   // 今の再生キューをどこから作ったか(loop だけが使う)
String   srcPath     = "/";
int      resumeStartPos = 0;         // setup → 読み込みタスク: 最初に開く曲(order の番目)
int      resumeIdx      = -1;        // 続きから始める曲(queue の番号)。-1なら位置を戻さない
uint32_t resumeBytes    = 0;         // その曲の再生位置(PCMのバイト数)
// I/Oエキスパンダー(loop だけが使う)
bool     expOk  = false;             // MCP23017 とやりとりできた
uint16_t expIn  = 0xFFFF;            // 最後に読んだピンの状態(ボタンは押すと0)。読めないときは「どれも押していない」
uint16_t expOut = 0;                 // LED に出している値

static_assert(sizeof(Frame) == 4, "Frame is expected to be 4 bytes (L16 + R16)");

// loop() のスタック(標準8KB)を減らしてメモリを空ける。足りなくなったら増やす
// step114: 6KB → 8KB。step109 の runner 0187 で、loop で動く試験(oggtest の Opus)の後の残りが 336、step113 の pngtest の後で 1580
const uint32_t LOOP_STACK   = 8 * 1024;
const uint32_t READER_STACK = 7168;    // 読み込みタスク(step95 から)
SET_LOOP_TASK_STACK_SIZE(LOOP_STACK);

// ---- step114: スタックの残りが減ったら、そのとき何をしていたかをシリアルに出す ----
//   uxTaskGetStackHighWaterMark は「今までで一番減った所」なので、前に見た値より減ったときだけ出す。
//   loop は 1回まわるごと(その回にしたことを loopDid の印で)、読み込みタスクは 0.2秒ごと(今の曲の形)、まとめて測るは 1曲ごと
const int STK_LOOP = 0, STK_READER = 1, STK_LS = 2, STK_N = 3;
const char* const STK_NAMES[STK_N] = { "loop", "読込", "まとめて測る" };
uint32_t     stkLast[STK_N] = { 0, 0, 0 };
uint32_t     stkSize[STK_N] = { LOOP_STACK, READER_STACK, 0 };   // まとめて測るは LS_STACK(後ろで決まる。setup で入れる)
TaskHandle_t stkTask[STK_N] = { nullptr, nullptr, nullptr };
uint32_t     stkDrops = 0;             // 減った回数(シリアル stack)

// loop がその回にしたこと(印)
const uint32_t LD_CMD = 1, LD_ART = 2, LD_TAGS = 4, LD_LYRICS = 8, LD_CAT = 16, LD_GOOM = 32, LD_VIZ = 64, LD_LIST = 128, LD_PLAYER = 256;
uint32_t loopDid = 0;
char     loopCmd[24] = "";             // シリアルのコマンドの最初の言葉

void stkWatch(int k, const char* doing) {
  TaskHandle_t h = xTaskGetCurrentTaskHandle();
  uint32_t r = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
  if (stkTask[k] != h) {               // 初めて(まとめて測るは作り直すたび)
    stkTask[k] = h;
    stkLast[k] = r;
    Serial.printf("[スタック] %s: 大きさ %lu、今までで一番減った所の残り %lu(%s)\n", STK_NAMES[k], (unsigned long)stkSize[k], (unsigned long)r, doing);
    return;
  }
  if (r >= stkLast[k]) return;
  stkDrops++;
  Serial.printf("[スタック] %s: 残り %lu → %lu(使った最大 %lu / %lu)%s\n", STK_NAMES[k], (unsigned long)stkLast[k], (unsigned long)r,
                (unsigned long)(stkSize[k] - r), (unsigned long)stkSize[k], doing);
  stkLast[k] = r;
}

void stkWatchLoop() {
  uint32_t r = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
  if (stkTask[STK_LOOP] && r >= stkLast[STK_LOOP]) { loopDid = 0; return; }   // 減っていない(文字を作らない)
  String s = " ";
  if (loopDid & LD_CMD) s += String("シリアル ") + loopCmd + " ";
  if (loopDid & LD_ART) s += "絵 ";
  if (loopDid & LD_TAGS) s += "タグ ";
  if (loopDid & LD_LYRICS) s += "歌詞 ";
  if (loopDid & LD_CAT) s += "目録 ";
  if (loopDid & LD_GOOM) s += "画面いっぱいの絵 ";
  if (loopDid & LD_VIZ) s += "スペクトラム・波形 ";
  if (loopDid & LD_LIST) s += "一覧 ";
  if (loopDid & LD_PLAYER) s += "再生画面 ";
  if (s.length() == 1) s += "そのほか ";
  loopDid = 0;
  stkWatch(STK_LOOP, s.c_str());
}

// 読み込みタスクの今の曲の形(スタックの記録の名前)
const char* readerDoing();

// ---------------- 名前・パス ----------------

bool endsWithNoCase(const char* s, const char* ext) {
  size_t n = strlen(s), m = strlen(ext);
  return n >= m && strcasecmp(s + n - m, ext) == 0;
}

// step107: Ogg の入れ物(.ogg は Vorbis か Opus、.opus は Opus)
bool isOggName(const char* name) {
  return endsWithNoCase(name, ".ogg") || endsWithNoCase(name, ".opus");
}

// step109: AIFF
bool isAiffName(const char* name) {
  return endsWithNoCase(name, ".aif") || endsWithNoCase(name, ".aiff") || endsWithNoCase(name, ".aifc");
}

bool isAudioFile(const char* name) {
  return endsWithNoCase(name, ".wav") || endsWithNoCase(name, ".mp3") || endsWithNoCase(name, ".flac")   // step63
      || endsWithNoCase(name, ".m4a")    // step97
      || isOggName(name)                 // step106・step107(.opus)
      || isAiffName(name);               // step109
}

bool isListFile(const char* name) {
  return endsWithNoCase(name, ".m3u") || endsWithNoCase(name, ".m3u8");
}

// step42: プレイリストを書き直す途中で止まって残った「名前.m3u.tmp / 名前.m3u8.tmp」か
bool isLostM3uTmp(const char* name) {
  return endsWithNoCase(name, ".m3u.tmp") || endsWithNoCase(name, ".m3u8.tmp");
}

// step42: tmp(….m3u8.tmp など)の元のファイルが無ければ、元の名前に戻す。戻したら true。
// rewriteM3u は「元を消す → .tmp の名前を変える」の順なので、その間に止まると .tmp だけが残る
bool recoverM3uTmp(const String& tmp) {
  if (tmp.length() < 5) return false;
  String orig = tmp.substring(0, tmp.length() - 4);
  if (SD.exists(orig) || !SD.exists(tmp)) return false;
  if (!SD.rename(tmp, orig)) return false;
  Serial.printf("プレイリストを元に戻しました(書き直しの途中で止まっていた): %s\n", orig.c_str());
  return true;
}

// 一覧に出す項目の種類。出さないものは -1
int entryKind(const char* name, bool isDir) {
  if (name[0] == '.') return -1;                       // macOSの ._xxx などを除く
  if (isDir) return strcmp(name, "System Volume Information") ? K_DIR : -1;
  if (isAudioFile(name)) return K_AUDIO;
  if (isListFile(name)) return K_LIST;
  return -1;
}

// 表示用の名前: パスの最後の部分から拡張子を除く
String displayName(const char* path) {
  const char* base = strrchr(path, '/');
  String s = base ? base + 1 : path;
  int dot = s.lastIndexOf('.');
  if (dot > 0) s.remove(dot);
  return s;
}

// "a/./b/../c" → "a/c"。先頭の "/" は付けない(SDのルートからの相対にする)
String normalizePath(const String& p) {
  String out;
  int n = p.length();
  int i = 0;
  while (i <= n) {
    int j = p.indexOf('/', i);
    if (j < 0) j = n;
    String seg = p.substring(i, j);
    if (seg == "..") {
      int k = out.lastIndexOf('/');
      out = k < 0 ? String() : out.substring(0, k);
    } else if (seg.length() > 0 && seg != ".") {
      if (out.length() > 0) out += '/';
      out += seg;
    }
    i = j + 1;
  }
  return out;
}

bool validUtf8(const char* s) {
  const uint8_t* p = (const uint8_t*)s;
  while (*p) {
    int extra = *p < 0x80 ? 0 : (*p >> 5) == 6 ? 1 : (*p >> 4) == 14 ? 2 : (*p >> 3) == 30 ? 3 : -1;
    if (extra < 0) return false;
    p++;
    for (int i = 0; i < extra; i++, p++) {
      if ((*p >> 6) != 2) return false;
    }
  }
  return true;
}

// 一覧の名前に使ってよいメモリ。空きメモリが少ないときは減らす
size_t listByteLimit() {
  // step49: PSRAM があれば、そこに置く(最大のかたまりで見る。項目の位置の分 4バイト×数 も要るので半分弱を名前に)
  if (ESP.getPsramSize() > 0) {
    size_t freePs = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t big    = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    if (freePs <= PSRAM_RESERVE) return 0;
    return min(min(LIST_POOL_PS, freePs - PSRAM_RESERVE), big / 2);
  }
  size_t freeNow = ESP.getFreeHeap();
  if (freeNow <= HEAP_RESERVE) return 0;
  return min(LIST_POOL_BYTES, freeNow - HEAP_RESERVE);
}

// フォルダの中の項目を out に集めて並べる。mask は集める種類(1 << K_xxx)。
// fullPath なら名前をSDのルートからの相対パスで入れる(違えばファイル名だけ)。
// 必要な分だけメモリを取るため、1回目で数えて2回目で入れる。入りきらなかったら true を返す
bool collectEntries(const char* const dirs[], int ndirs, uint8_t mask, bool fullPath, NameList& out) {
  size_t limit = listByteLimit();
  size_t bytes = 0;
  int    count = 0;
  bool   cut   = false;
  bool   recovered = false;            // step42: .tmp を元に戻すのは1回だけ
  for (int pass = 0; pass < 2; pass++) {
    if (pass == 1) {
      if (count == 0) break;
      out.reserve(bytes, count);
    }
    int added = 0;
    bool stop = false;
    const int LOST_MAX = 4;
    String lost[LOST_MAX];             // step42: .tmp だけ残っているプレイリスト(フォルダを閉じてから戻す)
    int    nLost = 0;
    for (int d = 0; d < ndirs && !stop; d++) {
      String path = dirs[d];
      if (path.length() > 1 && path.endsWith("/")) path.remove(path.length() - 1);
      if (!SD.exists(path)) continue;
      File dir = SD.open(path);
      if (!dir || !dir.isDirectory()) continue;
      while (!stop) {
        bool isDir = false;
        String p = dir.getNextFileName(&isDir);   // ファイルを開かずに名前だけ読む(フルパスで返る)
        if (p.length() == 0) break;
        const char* base = p.c_str() + p.lastIndexOf('/') + 1;
        if (pass == 0 && !recovered && !isDir && nLost < LOST_MAX && (mask & (1 << K_LIST)) && isLostM3uTmp(base)) {
          lost[nLost++] = p;           // step42
        }
        int k = entryKind(base, isDir);
        if (k < 0 || !(mask & (1 << k))) continue;
        const char* nm = fullPath ? p.c_str() + 1 : base;
        size_t need = strlen(nm) + 2;            // 種類1バイト + 名前 + '\0'
        if (pass == 0) {
          if (count >= MAX_ENTRIES || bytes + need > limit) { cut = true; stop = true; break; }
          count++;
          bytes += need;
        } else {
          if (added >= count) { stop = true; break; }
          out.add(k, nm);
          added++;
        }
      }
      dir.close();
    }
    // step42: .tmp だけ残っていたプレイリストを元の名前に戻し、戻せたら数え直す
    if (pass == 0 && nLost > 0) {
      recovered = true;
      bool any = false;
      for (int i = 0; i < nLost; i++) any = recoverM3uTmp(lost[i]) || any;
      if (any) {
        bytes = 0;
        count = 0;
        cut = false;
        pass = -1;                     // もう一度 pass 0 から
      }
    }
  }
  out.sort();
  return cut;
}

// m3u の1行を、SDのルートからの相対パスにする。曲でない行・コメントは false
bool m3uLineToPath(char* s, const String& dir, String& out) {
  if ((uint8_t)s[0] == 0xEF && (uint8_t)s[1] == 0xBB && (uint8_t)s[2] == 0xBF) s += 3;   // UTF-8のBOM
  while (*s == ' ' || *s == '\t') s++;
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == '\r' || s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = 0;
  if (n == 0 || s[0] == '#') return false;      // 空行・#EXTINF などのコメント
  if (strstr(s, "://")) return false;           // URL は扱えない
  for (char* p = s; *p; p++) {
    if (*p == '\\') *p = '/';                   // Windowsの区切り文字
  }
  if (isalpha((uint8_t)s[0]) && s[1] == ':') s += 2;   // "C:" などのドライブ名は外し、SDのルートから探す
  out = normalizePath(s[0] == '/' ? String(s) : dir + s);
  return out.length() > 0 && isAudioFile(out.c_str());
}

// m3u / m3u8 を読んで、曲のパス(SDのルートからの相対)を list に入れる。入れた曲数を返す。
// 多すぎて途中までしか読めなかったら cut を true にする
int loadM3u(const String& path, NameList& list, bool& cut) {
  cut = false;
  if (!SD.exists(path)) recoverM3uTmp(path + ".tmp");   // step42: 書き直しの途中で止まっていたら、元に戻してから読む
  File f = SD.open(path);
  if (!f) return 0;
  String dir = path.substring(0, path.lastIndexOf('/') + 1);   // m3u のあるフォルダ
  size_t limit = listByteLimit();
  size_t bytes = 0;
  int    count = 0;
  int    badUtf8 = 0;
  char   line[256];
  for (int pass = 0; pass < 2; pass++) {
    if (pass == 1) {
      if (count == 0) break;
      list.reserve(bytes, count);
      f.seek(0);
    }
    int    added = 0;
    size_t len = 0;
    bool   tooLong = false;
    bool   stop = false;
    // 1行できるたびに呼ぶ
    auto handleLine = [&]() {
      line[len] = 0;
      String p;
      if (!tooLong && m3uLineToPath(line, dir, p)) {
        size_t need = p.length() + 2;
        if (pass == 0) {
          if (!validUtf8(p.c_str())) badUtf8++;
          if (count >= MAX_ENTRIES || bytes + need > limit) { cut = true; stop = true; }
          else { count++; bytes += need; }
        } else {
          if (added >= count) stop = true;
          else { list.add(K_AUDIO, p.c_str()); added++; }
        }
      }
      len = 0;
      tooLong = false;
    };
    uint8_t buf[64];
    int n;
    while (!stop && (n = f.read(buf, sizeof(buf))) > 0) {
      for (int i = 0; i < n && !stop; i++) {
        if (buf[i] == '\n') handleLine();
        else if (len < sizeof(line) - 1) line[len++] = buf[i];
        else tooLong = true;
      }
    }
    if (!stop && len > 0) handleLine();           // 最後の行(改行なし)
  }
  f.close();
  if (badUtf8) Serial.printf("UTF-8でない行が %d 行あります。m3u は UTF-8 で保存してください\n", badUtf8);
  if (cut) Serial.printf("曲が多すぎるので、先頭の %d 曲だけ読みました\n", count);
  return list.size();
}

// ---------------- プレイリストの書き込み ----------------

// fromDir(SDのルートからの相対。ルートは "")から見た target(SDのルートからの相対)のパス
String relativePath(const String& fromDir, const char* target) {
  String from = fromDir.length() > 0 ? fromDir + "/" : String();
  size_t common = 0;                   // 同じフォルダの部分の長さ("/" まで)
  for (size_t k = 0; k < from.length() && target[k] == from[k]; k++) {
    if (from[k] == '/') common = k + 1;
  }
  String out;
  for (size_t k = common; k < from.length(); k++) {
    if (from[k] == '/') out += "../";
  }
  out += target + common;
  // "#" や空白で始まると、読むときにコメント・空白として扱われてしまう
  if (out[0] == '#' || out[0] == ' ' || out[0] == '\t') out = "./" + out;
  return out;
}

// m3u のあるフォルダ(SDのルートからの相対。ルートは "")
String m3uDir(const String& path) {
  return normalizePath(path.substring(0, path.lastIndexOf('/')));
}

// 新しいプレイリストのパス(/Playlists/Playlist01.m3u8 から空いている番号)。作れなければ空
String newPlaylistPath() {
  if (!SD.exists(PLAYLIST_DIR) && !SD.mkdir(PLAYLIST_DIR)) return String();
  char buf[48];
  for (int n = 1; n <= 99; n++) {
    snprintf(buf, sizeof(buf), "%s/Playlist%02d.m3u8", PLAYLIST_DIR, n);
    if (!SD.exists(buf)) return String(buf);
  }
  return String();
}

// m3u にこの曲(SDのルートからの相対)がもう入っているか
bool m3uContains(const String& path, const char* track) {
  NameList list;
  bool cut;
  loadM3u(path, list, cut);
  for (int i = 0; i < list.size(); i++) {
    if (strcasecmp(list.name(i), track) == 0) return true;   // FATは大文字・小文字を区別しない
  }
  return false;
}

// tracks の曲(SDのルートからの相対)を m3u の最後に書き足す。無ければ作る。書いた曲数を返す(開けなければ -1)
int appendToM3u(const String& path, const NameList& tracks) {
  bool isNew = !SD.exists(path);
  bool needNewline = false;            // PCで書いた m3u は最後に改行が無いことがある
  if (!isNew) {
    File r = SD.open(path);
    if (r) {
      size_t sz = r.size();
      if (sz > 0) {
        r.seek(sz - 1);
        needNewline = r.read() != '\n';
      }
      r.close();
    }
  }
  File f = SD.open(path, FILE_APPEND);
  if (!f) return -1;
  if (isNew) f.print("#EXTM3U\n");
  if (needNewline) f.print("\n");
  String dir = m3uDir(path);
  int n = 0;
  for (int i = 0; i < tracks.size(); i++) {
    String line = relativePath(dir, tracks.name(i)) + "\n";
    if (f.print(line) != line.length()) break;
    n++;
  }
  f.close();
  Serial.printf("%s に %d 曲書き足しました%s\n", path.c_str(), n, isNew ? "(新規)" : "");
  return n;
}

// m3u の removeIdx 番目の曲(loadM3u で読んだ順)の行を消す。すぐ前の #EXTINF 行も一緒に消す。
// 他の行はそのまま写すので、PCで書いたコメントも残る。
// 曲のファイルが開いたままなので(SD_MAX_FILES=2)、元のファイルと書き出し先を同時には開かず、
// 少しずつ開いては閉じる。書き出し先 (名前.tmp) ができたら、元のファイルと入れ替える
bool rewriteM3u(const String& path, int removeIdx) {
  const size_t LINE_LEN = 255;         // loadM3u と同じ。これより長い行は曲として読まないので、そのまま写す
  const size_t IN_SZ = 256, OUT_SZ = 256, LBUF = LINE_LEN + 2;
  char* mem = (char*)malloc(IN_SZ + OUT_SZ + LBUF * 3);   // 終わったら返す
  if (!mem) return false;
  uint8_t* in = (uint8_t*)mem;
  char* out  = mem + IN_SZ;
  char* line = out + OUT_SZ;           // 今の行(改行まで含む)
  char* hold = line + LBUF;            // #EXTINF 行。次の行を見るまで書かずに持っておく
  char* work = hold + LBUF;            // m3uLineToPath が中身を書き換えるので、写して使う
  String tmp = path + ".tmp";
  String dir = path.substring(0, path.lastIndexOf('/') + 1);
  SD.remove(tmp);

  size_t outLen = 0, len = 0, holdLen = 0;
  uint32_t rpos = 0;
  int  idx = 0;
  bool ok = true, removed = false, passThrough = false;

  auto flush = [&]() {
    if (outLen == 0 || !ok) return;
    File w = SD.open(tmp, FILE_APPEND);
    if (!w || w.write((const uint8_t*)out, outLen) != outLen) ok = false;
    if (w) w.close();
    outLen = 0;
  };
  auto emit = [&](const char* s, size_t n) {
    for (size_t i = 0; i < n; i++) {
      if (outLen == OUT_SZ) flush();
      out[outLen++] = s[i];
    }
  };
  auto emitHold = [&]() {
    if (holdLen) emit(hold, holdLen);
    holdLen = 0;
  };
  // 1行(line[0..len))ができたら呼ぶ
  auto endLine = [&]() {
    size_t body = (len > 0 && line[len - 1] == '\n') ? len - 1 : len;
    memcpy(work, line, body);
    work[body] = 0;
    String p;
    if (m3uLineToPath(work, dir, p) && idx++ == removeIdx) {
      holdLen = 0;                     // この曲の #EXTINF も捨てる
      removed = true;
    } else {
      emitHold();
      if (strncmp(line, "#EXTINF", 7) == 0) {
        memcpy(hold, line, len);
        holdLen = len;
      } else {
        emit(line, len);
      }
    }
    len = 0;
  };

  while (ok) {
    File r = SD.open(path);
    if (!r) { ok = false; break; }
    r.seek(rpos);
    int n = r.read(in, IN_SZ);
    r.close();
    if (n <= 0) break;
    rpos += n;
    for (int i = 0; i < n; i++) {
      char c = (char)in[i];
      if (passThrough) {               // 長すぎる行の続き
        emit(&c, 1);
        if (c == '\n') passThrough = false;
      } else if (c == '\n') {
        line[len++] = c;
        endLine();
      } else if (len >= LINE_LEN) {    // 長すぎる行。曲としては読まないので、そのまま写す
        emitHold();
        emit(line, len);
        emit(&c, 1);
        len = 0;
        passThrough = true;
      } else {
        line[len++] = c;
      }
    }
  }
  if (len > 0) endLine();              // 最後の行(改行なし)
  emitHold();
  flush();
  free(mem);

  if (!ok || !removed) {
    SD.remove(tmp);
    return false;
  }
  if (!SD.exists(tmp)) {               // 中身が空になった
    File w = SD.open(tmp, FILE_WRITE);
    if (w) w.close();
  }
  if (!SD.remove(path)) {
    SD.remove(tmp);
    return false;
  }
  if (!SD.rename(tmp, path)) {
    Serial.printf("名前を変えられませんでした。中身は %s に残っています\n", tmp.c_str());
    return false;
  }
  return true;
}

// ---------------- 再生キュー ----------------

// 曲の再生位置(order の番目)を探す。無ければ -1
int findPos(int idx) {
  for (size_t k = 0; k < order.size(); k++) {
    if (order[k] == idx) return k;
  }
  return -1;
}

// queue の曲から再生順を作る(queueLock を取ってから呼ぶ)。
// シャッフル中は混ぜて、firstIdx(queue の番号。-1なら指定なし)を先頭にする
void buildOrder(int firstIdx) {
  // step170: 割り込ませた曲は、シャッフルを切り替えても今の曲の後に残す
  std::vector<uint16_t, PsAlloc<uint16_t>> wait;
  int ins = -1;
  if (nxAny) {
    for (size_t k = 0; k < order.size(); k++) if (queue.kind(order[k]) == K_NEXT) wait.push_back(order[k]);
    if (firstIdx >= 0 && firstIdx < queue.size() && queue.kind(firstIdx) != K_AUDIO) { ins = firstIdx; firstIdx = nxAnchor; }
  }
  order.clear();
  for (int i = 0; i < queue.size(); i++) {
    if (queue.kind(i) == K_AUDIO) order.push_back(i);
  }
  if (shuffleOn) {
    for (int i = (int)order.size() - 1; i > 0; i--) {
      int j = random(i + 1);
      std::swap(order[i], order[j]);
    }
    int k = findPos(firstIdx);
    if (k > 0) std::swap(order[0], order[k]);
  }
  int at = findPos(firstIdx) + 1;
  if (ins >= 0) order.insert(order.begin() + at++, (uint16_t)ins);
  if (!wait.empty()) order.insert(order.begin() + at, wait.begin(), wait.end());
}

// step170: queue の idx 番目の曲の SD のパス(割り込ませた曲は "/" から持っている)
String queueFull(int idx) {
  const char* nm = queue.name(idx);
  return nm[0] == '/' ? String(nm) : queueBase + nm;
}

// 読み込みタスクから呼ぶ: 再生順の pos 番目の曲のパス
bool queuePath(int pos, String& path, int& idx) {
  xSemaphoreTake(queueLock, portMAX_DELAY);
  bool ok = pos >= 0 && pos < (int)order.size();
  if (ok) {
    idx = order[pos];
    path = queueFull(idx);
  }
  xSemaphoreGive(queueLock);
  return ok;
}

int orderSize() {
  xSemaphoreTake(queueLock, portMAX_DELAY);
  int n = order.size();
  xSemaphoreGive(queueLock);
  return n;
}

// step170: 今の曲を idx に決める(queueLock を取ってから、読み込みタスクが呼ぶ)
void nowIs(int idx) {
  int p = findPos(idx);
  if (idx >= 0 && idx < queue.size()) {
    char& k = queue.pool[queue.offs[idx]];
    if (k == (char)K_AUDIO) nxAnchor = idx;
    else if (k == (char)K_NEXT) k = (char)K_NEXTED;
    if (p < 0 && k == (char)K_NEXTED) {   // 開いている間に外された: 元の曲の後に戻す
      p = findPos(nxAnchor) + 1;
      order.insert(order.begin() + p, (uint16_t)idx);
    }
  }
  curIdx = idx;
  curPos = p;
  if (!abKeep) abClear();              // step171
}

// step170: 開けなかった割り込みは、もう鳴らさない
void nxFailed(int idx) {
  xSemaphoreTake(queueLock, portMAX_DELAY);
  if (idx >= 0 && idx < queue.size() && queue.kind(idx) == K_NEXT) queue.pool[queue.offs[idx]] = (char)K_NEXTED;
  xSemaphoreGive(queueLock);
}

// step170: 今の曲が終わったら鳴らす曲(order の番目)。リストの終わりを越えて頭へ戻るなら wrap = true
int nextPos(bool& wrap) {
  xSemaphoreTake(queueLock, portMAX_DELAY);
  const int n = order.size(), pos = curPos;
  int next = pos + 1;
  wrap = false;
  if (repeatMode == REP_ONE && pos >= 0 && pos < n && !(pos + 1 < n && queue.kind(order[pos + 1]) == K_NEXT)) {
    int k = pos;                       // 同じ曲をもう一度。割り込ませた曲なら、その前の元の曲へ
    if (nxAny) while (k > 0 && queue.kind(order[k]) != K_AUDIO) k--;
    if (queue.kind(order[k]) == K_AUDIO) next = k;
  }
  if (next >= n) { next = 0; wrap = true; }
  xSemaphoreGive(queueLock);
  return next;
}

// step170: 割り込みを変えてよいか(曲の切り替えの途中は 1.5秒まで待つ。loop から)
bool nxReady() {
  uint32_t t0 = millis();
  while (switchReq >= 0 || muting || curPos < 0) {
    if (millis() - t0 > 1500) return false;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return true;
}

// step170: tracks(先頭の "/" なし)を今の曲の後に入れる。入れた数、だめなら 0(why に理由)
int nxInsert(NameList& tracks, const char*& why) {
  int n = min(tracks.size(), NX_MAX);
  if (n == 0) { why = "曲がありません"; return 0; }
  if (!nxReady()) { why = noPlayable || orderSize() == 0 ? "再生中の曲がありません" : "もう一度押してください"; return 0; }
  size_t bytes = 0;
  for (int i = 0; i < n; i++) bytes += strlen(tracks.name(i)) + 3;
  // vector は今の 2倍まで取り直すことがある。取れないと止まるので、先に確かめる
  const size_t need = 2 * (queue.pool.size() + bytes) + 32 * 1024;
  if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) < need || queue.size() + n > MAX_ENTRIES + 3000) { why = "これ以上入れられません"; return 0; }

  xSemaphoreTake(queueLock, portMAX_DELAY);
  const int base = pendingSwitch ? findPos(pendingIdx) : curPos;   // 次の曲をもう開いていれば、その後
  int at = base + 1;
  while (at < (int)order.size() && queue.kind(order[at]) == K_NEXT) at++;   // 前に入れた分の後ろ
  if (n == 1) {
    for (int k = base + 1; k < at; k++) {
      if (strcasecmp(queue.name(order[k]) + 1, tracks.name(0)) == 0) {
        xSemaphoreGive(queueLock);
        why = "もう入っています";
        return 0;
      }
    }
  }
  String nm;
  for (int i = 0; i < n; i++) {
    nm = "/";
    nm += tracks.name(i);
    queue.add(K_NEXT, nm.c_str());
    order.insert(order.begin() + at + i, (uint16_t)(queue.size() - 1));
  }
  nxAny = true;
  nxGen = nxGen + 1;
  xSemaphoreGive(queueLock);
  Serial.printf("次に再生: %d 曲を %d 番目から入れました(今は %d 番目)  %s\n", n, at + 1, base + 1, tracks.name(0));
  return n;
}

// step170: 割り込みをやめる(idx は queue の番号)
bool nxCancel(int idx) {
  if (!nxReady()) return false;
  bool ok = false;
  xSemaphoreTake(queueLock, portMAX_DELAY);
  int k = findPos(idx);
  if (k >= 0 && queue.kind(idx) == K_NEXT && !(pendingSwitch && pendingIdx == idx)) {
    order.erase(order.begin() + k);
    queue.pool[queue.offs[idx]] = (char)K_NEXTED;
    if (k < curPos) curPos = curPos - 1;
    nxGen = nxGen + 1;
    ok = true;
  }
  xSemaphoreGive(queueLock);
  Serial.printf("割り込みをやめる: %s\n", ok ? "OK" : "できません");
  return ok;
}

// list を新しい再生キューにして、firstIdx(list の番号。-1なら先頭)から再生する(loop から呼ぶ)。
// 中身を入れ替えるだけなので、list には前のキューが入り、ここでメモリを返す
void setQueue(NameList& list, const String& base, int firstIdx) {
  xSemaphoreTake(queueLock, portMAX_DELAY);
  std::swap(queue, list);
  queueBase = base;
  order.clear();                       // step170: 前のキューの割り込みは捨てる
  nxAny = false;
  nxAnchor = -1;
  buildOrder(firstIdx);
  int pos = max(findPos(firstIdx), 0);
  curPos = -1;
  curIdx = -1;
  queueVersion = queueVersion + 1;
  xSemaphoreGive(queueLock);
  list.release();
  switchDir = 1;
  switchReq = pos;
  paused = false;
  Serial.printf("再生キュー: %s から %u 曲  空きメモリ=%lu\n", base.c_str(), (unsigned)order.size(),
                (unsigned long)ESP.getFreeHeap());
}

// シャッフルを切り替える。今の曲はそのまま続け、オンなら残りを混ぜる
void setShuffle(bool on) {
  xSemaphoreTake(queueLock, portMAX_DELAY);
  shuffleOn = on;
  int idx = curIdx;
  buildOrder(idx);
  curPos = findPos(idx);
  xSemaphoreGive(queueLock);
}

// ---------------- step32: 歌詞・字幕(loop だけが使う) ----------------
// 曲と同じフォルダの、同じ名前の .lrc(なければ .srt)を、曲が変わったときに PSRAM へ読む
const int LY_MAX_BYTES = 64 * 1024;    // これより大きいファイルは頭の分だけ読む
const int LY_MAX_LINES = 1500;
char*     lyText   = nullptr;          // ファイルの中身(lyrics.cpp がその場で区切る)
ly::Line* lyLines  = nullptr;
int       lyCount  = 0;                // 行の数(0 なら歌詞なし)
bool      lyIsSrt  = false;
uint32_t  lyVer    = 0;                // 読み直すたびに増やす(画面の描き直しに使う)
// step33: 再生画面の時間の所に出すもの(F キーの「表示」で順に回す。NVS "dsp")。歌詞は、その曲に歌詞があるときだけ
const int DM_TIME = 0, DM_LYRICS = 1, DM_SPEC = 2, DM_WAVE = 3, DM_ART = 4, DM_COUNT = 5;   // step58: DM_ART
const int DM_CASS = 5;                 // step167: カセットの画面。「表示」では選べない(areaMode だけが返す)
bool casViewOn() { return setCas && setCasV; }
const int DM_REC = 6;                  // step172: レコードの画面(DM_CASS と同じ扱い)
bool recViewOn() { return setRec && setRecV; }
bool casShell = false;                 // step167: カセットの外側を描いてある
const char* const DM_NAMES[DM_COUNT] = { "時間", "歌詞", "スペクトラム", "波形", "アルバムアート" };
int       dispMode = DM_LYRICS;        // step32 の「歌詞: 出す」と同じ
// step58: アルバムアート
LGFX_Sprite* artSpr = nullptr;         // 縮めた絵(PSRAM)
int      artSprSize = 0;               // スプライトの一辺
int      artForSize = 0;               // この大きさで探した
int      artIdx = -2;                  // この曲を探した
uint32_t artQVer = 0;
bool     artReady = false;             // 今の曲の絵がスプライトにある
bool     artHave = false;              // スプライトに何かの絵が入っている
String   artCover;                     // スプライトの絵が cover.jpg などのとき、そのパス
uint32_t artVer = 0;                   // 絵が変わるたびに増える
bool     artViewOn = false;            // step59: 全画面・曲名と時間のみ の画面を出している
bool     artViewDirty = true;          // step59: 絵を送り直す
uint32_t artOverlayUntil = 0;          // step59: 全画面で、この時刻まで下に曲名と時間を出す

// ---------------- step33: スペクトラム・波形 ----------------
// 出力側(eqOutput、コア0)が出す直前の音をモノラルにして vizRing に書き、loop が後ろから N 個取って FFT する
const int VIZ_RING = 2048;             // 2 のべき乗(viz::N 以上)
int16_t*  vizRing = nullptr;           // step40: PSRAM(setup で取る。step33〜39 は内蔵RAM 4KB だった)
volatile uint32_t vizW = 0;            // 書いた数(出力側だけが増やす)
volatile bool vizTap = false;          // true の間だけ書く(スペクトラム・波形を出しているとき)
const int VIZ_BARS = 32;
int16_t*  vizIn   = nullptr;           // FFT に渡す N 個の音(PSRAM)
float     vizLevel[VIZ_BARS];          // 棒の高さ(点。ゆっくり下がる)
float     vizPeak[VIZ_BARS];           // てっぺんの印の高さ
uint32_t  vizPeakAt[VIZ_BARS];         // 印を上げた時刻(少しの間とどまる)
int16_t   vizShownH[VIZ_BARS];         // 画面に描いてある棒の高さ(-1 = まだ描いていない)
int16_t   vizShownP[VIZ_BARS];         // 画面に描いてある印の高さ(0 = 無し)
const int VIZ_WAVE_W = 224;
int16_t   vizWaveY[VIZ_WAVE_W];        // 画面に描いてある波形の y(-1 = まだ描いていない)
uint32_t  vizLastAt = 0;               // 最後に描いた時刻
uint32_t  vizFrames = 0, vizSkipped = 0;   // 描いた数・バッファが減って描かなかった数(シリアルに出す)

// step40: FFT の作業用メモリ(viz::workBytes())。視覚化を出している間だけ取る
void*       vizWork = nullptr;
bool        vizWorkInternal = false;
const size_t VIZ_KEEP_INTERNAL = 24 * 1024;   // 取った後も内蔵RAM がこれだけ残るときだけ内蔵RAM にする

bool vizWorkGet() {
  if (vizWork) return true;
  size_t n = viz::workBytes();
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= n + VIZ_KEEP_INTERNAL &&
      heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) >= n) {
    vizWork = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  vizWorkInternal = vizWork != nullptr;
  if (!vizWork) vizWork = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!vizWork) return false;
  viz::attach(vizWork);
  Serial.printf("視覚化の作業用メモリ: %s %uバイト\n", vizWorkInternal ? "内蔵RAM" : "PSRAM", (unsigned)n);
  return true;
}

void vizWorkFree() {
  if (!vizWork) return;
  viz::attach(nullptr);
  heap_caps_free(vizWork);
  vizWork = nullptr;
}

// ---------------- step34: 画面いっぱいの音の絵(goom.cpp) ----------------
// 再生画面の中の別の見え方(screen は SCR_PLAYER のまま)。F キーの「視覚化」で開き、戻るで閉じる
// step60: 譜面の表示(全画面の視覚化の中)
bool      chartOn = false;             // 譜面を出している
bool      chartReady = false;          // 今の曲の譜面を読めた
int       chartIdx = -2;               // この曲を探した
uint32_t  chartQVer = 0;
uint8_t*  chartImg = nullptr;          // 120×120 の明るさ(PSRAM)
ch::Chart chartData = {};
int       chartOfsMs = 0;              // 絵を音よりどれだけ進めるか(ms)
bool      chartOfsLoaded = false;
bool      goomOn   = false;
uint8_t*  goomA    = nullptr;          // 絵(120×120)2枚と、ゆがめ方の表(PSRAM。一度作ったら持っておく)
uint8_t*  goomB    = nullptr;
uint16_t* goomMap  = nullptr;          // step35: ゆがめ方の表 5つ分
uint8_t*  goomFrac = nullptr;          // step44: その小数部 5つ分(PSRAM 72KB)
uint16_t* goomLine[2] = { nullptr, nullptr };   // 液晶へ送る 240×4 点(内蔵RAM、DMA。開いている間だけ)
uint16_t  goomPal[256];                // 明るさ → 色(液晶へそのまま送れるよう上下のバイトを入れ替えてある)
uint32_t  goomPx[256];                 // step99: 同じ色を 8ビットで(R<<20 | G<<10 | B。各 0〜248)。4つ足しても 10ビットの枠からあふれない
// step99: 2×2 の色の段差ならし(ディザ)。液晶の点の (行&1, 列&1) ごとに足す量。4倍の値(0〜1020)に、RGB565 の 1段の (t+0.5)/4 を足す。
//   R・B の 1段は 8×4 = 32、G は 4×4 = 16。t は 2×2 の順番 [[0,2],[3,1]]
#define GOOM_BIAS(t) ((uint32_t)((2 * (t) + 1) * 4) << 20 | (uint32_t)((2 * (t) + 1) * 2) << 10 | (uint32_t)((2 * (t) + 1) * 4))
const uint32_t GOOM_DITH[2][2] = { { GOOM_BIAS(0), GOOM_BIAS(2) }, { GOOM_BIAS(3), GOOM_BIAS(1) } };
float     goomHue = 0.55f;             // 色合い(ゆっくり回り、拍で少し飛ぶ)
float     goomBassAvg = 0;
uint32_t  goomLastBeat = 0, goomPatAt = 0;
bool      goomFixed = false;           // step118: 模様を止めている(自動では替えない。開くたびに false)
uint8_t   goomBag[gm::PATTERNS];       // step118: 自動で替える順番(まぜた袋。全部出たらまぜ直す)
int       goomBagN = 0, goomBagI = 0;
uint32_t  goomOverlayUntil = 0;        // この時刻まで、下に曲名など(goomMsg)を出す
String    goomMsg;                     // 空なら曲名と時間
bool      goomOverlayDrawn = false;
uint32_t  goomOverlaySec = UINT32_MAX;
uint32_t  goomBusyUs = 0;              // 2秒の間に絵を作って送るのにかかった時間(シリアルに出す)
uint32_t  goomSpecUs = 0, goomFrameUs = 0, goomPalUs = 0, goomPushUs = 0;   // step35: その内訳(FFT・絵・色・送る)
uint32_t  goomWarpUs = 0;              // step43: 「送る」のうち、次の絵のゆがめに使った時間
uint32_t  goomYieldUs = 0;             // step98: 「送る」のうち、送り終えるのを待った時間(その間は読み込みタスクに譲る)
float     goomPalHue = -1.0f;          // step35: 色の表を作ったときの色合い(-1 = まだ作っていない)
uint8_t*  goomG1 = nullptr;            // step120: 残像 2枚(PSRAM。gm が入れ替えて使う)
uint8_t*  goomG2 = nullptr;
uint16_t* goomGPal = nullptr;          // step120: 残像の色(替える前の goomPal・goomPx の写し、PSRAM)
uint32_t* goomGPx = nullptr;
uint32_t  goomGhostAt = 0;             // step120: 残像を始めた時刻
uint16_t  goomGhostW = 0;              // step120: 残像の重み(0〜256。0 = 残像なし)
bool      goomGhostOn = true;          // step120: 残像を使う(シリアル gmghost 0 で使わない。覚えない)
const uint32_t GOOM_GHOST_MS = 2000;   // step120: 残像が消えるまで
const float GOOM_PAL_STEP = 0.01f;     // step35: 色合いがこれだけ動いたら色の表を作り直す
const int GOOM_STRIP_Y = 204;          // お知らせを出す所(この下は絵を送らない)
int       lyLastIdx = -2;              // 読んだ曲(curIdx・queueVersion で見る)
uint32_t  lyLastQVer = UINT32_MAX;

// ---------------- step45: タグ(tags.cpp)。loop だけが触る ----------------
tg::Info* tagInfo = nullptr;           // 今の曲のタグ(PSRAM。最初に読むときに取る)
uint8_t*  tagWork = nullptr;           // tags.cpp の作業用(PSRAM、tg::WORK_BYTES)
bool      tagOk = false;               // tagInfo に何か入っている
int       tagIdx = -2;                 // 読んだ曲(curIdx・queueVersion で見る)
uint32_t  tagQVer = UINT32_MAX;
uint32_t  tagVer = 0;                  // 読み直すたびに増える(再生画面が曲名を描き直す)

// ---------------- step46: 目録(catalog.cpp)。loop だけが触る ----------------
const char* const CAT_DIR  = "/.catalog";
const char* const CAT_FILE = "/.catalog/catalog.bin";
const char* const CAT_TMP  = "/.catalog/catalog.tmp";
const uint32_t CAT_MAX_TRACKS  = 8000;          // 曲の数の上限
const uint32_t CAT_MAX_DIRS    = 2000;          // 曲のあるフォルダの数の上限
const uint32_t CAT_POOL_BYTES  = 1024 * 1024;   // 文字(曲名・ファイル名など)の上限
const uint32_t CAT_NAMES_BYTES = 64 * 1024;     // 1つのフォルダの中の曲の名前
const uint32_t CAT_STACK_BYTES = 32 * 1024;     // まだ見ていないフォルダのパス
const uint32_t CAT_OLD_MAX     = 1400 * 1024;   // これより大きい目録は丸ごとは読まない
int8_t    catState = 0;                // 0 = 何もしていない、1 = フォルダを読む、2 = 曲を読む、3 = 並べて書く
bool      catChecked = false;          // SD に目録があるか、もう見た
bool      catKnown = false;            // 目録がある(下の数が分かっている)
uint32_t  catTracks = 0, catAlbums = 0, catArtists = 0;
cat::Builder cb = {};                  // 作っている途中の目録(中のメモリは PSRAM。作っている間だけ)
uint8_t*  catOld = nullptr;            // 前の目録(丸ごと)
uint32_t  catOldLen = 0;
cat::View catOldV;
bool      catOldOk = false;
// step130: Wi-Fi ツールが書いた「直してほしい曲」(/.catalog/dirty.txt。1行 1つのパス、"*" は作り直すだけ)
const char* const CAT_DIRTY = "/.catalog/dirty.txt";
const uint32_t CAT_DIRTY_MAX = 64 * 1024;
const uint32_t CAT_AUTO_MS = 8000;    // 起きてからこれだけ待って、dirty.txt を見る
char*     catDirtyBuf = nullptr;      // 行を '\0' で区切ったもの(PSRAM)
uint32_t  catDirtyLen = 0;
uint32_t  catDirtyN = 0;              // パスの行の数("*" を除く)
uint32_t  catDirtyHit = 0;            // そのうち、前の目録を使わずに読み直した数
bool      catDirtyHad = false;        // 作り始めたとき dirty.txt があった(書けたら消す)
bool      catAutoDone = false;
uint16_t* catOldByDir = nullptr;       // 前の目録の曲の番号を、フォルダごとに並べたもの
uint32_t* catOldDirStart = nullptr;    // フォルダ d の分は catOldByDir の [d] 〜 [d+1]
char*     catNames = nullptr;          // 今のフォルダの曲の名前('\0' 区切り)
uint32_t  catNamesLen = 0, catNamesPos = 0;
char*     catStack = nullptr;
uint32_t  catStackLen = 0;
int       catDir = -1, catOldDir = -1; // 今のフォルダの番号(新しい目録・前の目録)
String    catDirPath;
tg::Info* catInfo = nullptr;
uint32_t  catRead = 0, catReused = 0, catSkipped = 0, catStartAt = 0;
bool      catCut = false;              // 入りきらなかったものがある

// ---------------- step47: アーティスト別・アルバム別の一覧。loop だけが触る ----------------
uint8_t*  libBuf = nullptr;            // 目録を丸ごと読んだもの(PSRAM。一覧を開いている間だけ)
cat::View libV;
bool      libOk = false;
int       libArtist = -1;              // アルバムの一覧で見ているアーティスト(-1 = 全部のアルバム)
int       libAlbum = 0;                // 曲の一覧で見ているアルバム
int       libArtistCursor = 0, libAlbumCursor = 0;   // 戻ったときにカーソルを置く行
// step161: 曲を探す(目録 libV を開いている間だけ。中身は PSRAM)
const char* const FIND_LIST = "/.player/探した曲.m3u8";
const int FIND_Q_MAX = 24;             // 探す字の数
const int FIND_PLAY_MAX = 1000;        // 再生に入れる曲の数
template <class T> using PsVec = std::vector<T, PsAlloc<T>>;
PsVec<uint16_t> fdText;                // そろえた字(0 で終わるものが並ぶ)
PsVec<uint32_t> fdOff;                 // アーティスト・アルバム・曲の順の、fdText の中の位置
PsVec<uint32_t> fdHit;                 // 見つかったもの(fdOff の番号。同じ順)
PsVec<uint16_t> fdCand;                // 次に選べる字
PsVec<uint8_t>  fdSec;                 // その字の分け方(fd::SEC_xxx)
uint8_t*  fdNext = nullptr;            // 字の印(8KB)
uint16_t  fdQ[FIND_Q_MAX];
int       fdQn = 0;
int       fdHitA = 0, fdHitB = 0;      // 見つかったアーティスト・アルバムの数(残りが曲)
int       fdCursor = 0;                // 見つかったものの一覧で開いた行
int       fdVia = 0;                   // アルバム・曲の一覧をどこから開いたか(0 = ふつう、1 = 見つかったアーティスト、2 = 見つかったアルバム、3 = ジャケット)

const uint32_t ART_CHUNK = 8192;       // step58: 絵を 1回に読む量
uint32_t artChunk = ART_CHUNK;         // step163: ジャケットを作るときは 32KB ずつ(開き直す回数を減らす)
// step163: ジャケットから選ぶ(loop だけが触る。jktJob だけ、縮めるタスクと受け渡す)
const char* const JKT_IDX = "/.catalog/jacket.idx";
const char* const JKT_PIX = "/.catalog/jacket.pix";
const int JKT_COLS = 3, JKT_CELL = 78, JKT_Y0 = 30;
const int JKT_SLOTS_MAX = 30, JKT_SLOTS_MIN = 15;   // メモリに読んでおく枚数(見えている 6〜9 枚と、上下 1段ずつ)
PsVec<jkt::Ent>  jktEnt;               // jacket.idx の中身(一度読んだら持っておく)
bool             jktIdxOk = false;     // 読んだ
PsVec<int32_t>   jktOf;                // アルバム → jktEnt の番号(-1 = まだ作っていない、-2 = 今回はあきらめた)
PsVec<uint64_t>  jktRedo;              // 目録を直している間に集めた、絵も作り直すアルバム
jkt::Slot        jktSlot[JKT_SLOTS_MAX];
uint8_t*         jktPx = nullptr;      // jktSlots 枚分(PSRAM。画面を開いている間だけ)
int              jktSlots = 0;
uint32_t         jktUse = 0, jktGen = 0;
int              jktMade = 0;          // 絵が決まったアルバムの数(無いと分かったものも)
int              jktTop = 0;           // 曲の一覧から戻ったときの段
jkt::Job         jktJob = {};
bool             jktBusy = false;      // SD から元の絵を読んでいる(artQuit がボタンも見る)
bool             jktAbort = false;     // その途中でやめた
bool             jktBtn = false;       // やめたのはボタン・シリアルのため
uint32_t         jktRdN = 0, jktRdMax = 0;   // タグを読んだ回数と、1回で一番長かった時間(ms)
bool             jktPre = false;       // 上下の段も読んだ
bool             jktLate = false;      // 見えている絵を読めなかった(後でもう一度)
bool             catWasFresh = false;  // 目録を全部読み直した(絵も作り直す)
bool             jktStop = false;      // SD に書けないので、もう作らない
int              jktPlayAl = -1, jktPlayIdx = -2;   // 今の曲のアルバム

// ---------------- 表示 ----------------

// 再生画面のレイアウト(y座標)
const int Y_HEADER = 0;
const int Y_TITLE  = 44;
const int Y_STATE  = 92;
const int Y_TIME   = 124;
int       Y_BAR    = 186;              // step136: 下の段は LCD_DY 下げる(lcdApplyH)
int       Y_INFO   = 220;
const int BAR_X = 8, BAR_W = 224, BAR_H = 14;   // step66: 画面の幅いっぱいに

// 一覧画面のレイアウト
int LIST_Y0 = 30;                    // 1行目の上端。step81: BPM の画面は下へ(listGeom)
int ROW_H = 23;                      // step31: スタイルで変わる(大きい字は 35)
int ROWS  = 9;                       // 1画面の行数。step31: スタイルで変わる(大きい字は 6)
const int LIST_W  = 234;             // 行の幅(右端はスクロールバー)

// step31: スタイル(形)。色は別に選べる(設定の「色」。最初は「スタイルに合わせる」= STYLE_AUTO_THEME)
const int STY_CLASSIC = 0, STY_CYBER = 1, STY_GLASS = 2, STY_BIG = 3, STYLE_COUNT = 4;
const char* const STYLE_NAMES[STYLE_COUNT] = { "クラシック", "サイバー", "ガラス", "大きい字" };
const int STYLE_AUTO_THEME[STYLE_COUNT] = { 0, 5, 6, 0 };   // THEMES の何番目(ダーク・サイバー・ガラス・ダーク)
int curStyle = STY_CLASSIC;          // 今のスタイル(applyLook で変える)

// 色はRGB565(uint16_t)で持つ。LovyanGFXはuint32_tの色をRGB888として扱うので混ぜないこと
// step28: 色はテーマ(THEMES)から読む。COL_xxx は今のテーマの色(設定で変えるとすぐ変わる)
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
struct Theme {
  const char* name;
  uint16_t bg;       // 背景
  uint16_t header;   // 見出し・お知らせ・プルダウンの見出し
  uint16_t htext;    // 見出しの字
  uint16_t hwarn;    // 見出しの中の注意(電池が少ない)
  uint16_t text;     // ふつうの字
  uint16_t label;    // 薄い字(「曲名」・使えない行など)
  uint16_t bar;      // 再生位置のバー・EQ の棒
  uint16_t barbg;    // バーの下地・下の段の地
  uint16_t sel;      // 選んでいる行
  uint16_t edit;     // 値を変えている行
  uint16_t warn;     // 黄(フォルダ・変えている値・BT接続待ち)
  uint16_t link;     // 水色(プレイリスト・モード表示・F キーの名前)
  uint16_t ok;       // 緑(再生中・つながっている)
  uint16_t act;      // 黄緑(「新しいプレイリスト」など、押すと何かする行)
  uint16_t caution;  // 橙(一時停止・電源を切る・切断する)
  uint16_t err;      // 赤(削除・エラー)
  uint16_t border;   // プルダウンの枠
  bool     mono;     // true なら、選んでいる行・変えている行の字は全部 seltext にする(地が明るいテーマ)
  uint16_t seltext;
  uint16_t acc;      // step31: 差し色(サイバーの赤紫の線・F キーの名前・時間など)
};
const int THEME_COUNT = 11;            // step128: 桜・海・夜・セピア を足した(今までの番号は変えない)
const Theme THEMES[THEME_COUNT] = {
  // ダーク(step27 までと同じ色)
  { "ダーク", TFT_BLACK, 0x19CD, TFT_WHITE, TFT_YELLOW, TFT_WHITE, TFT_DARKGREY, TFT_CYAN, 0x3186, 0x1AF5, 0x8A00,
    TFT_YELLOW, TFT_CYAN, TFT_GREEN, TFT_GREENYELLOW, TFT_ORANGE, TFT_RED, TFT_WHITE, false, TFT_WHITE, TFT_MAGENTA },
  // ライト(白っぽい地に黒い字。差し色は白地で読めるよう濃く)
  { "ライト", RGB565(0xF4, 0xF4, 0xF0), RGB565(0x9C, 0xC3, 0xEB), TFT_BLACK, RGB565(0xA0, 0x60, 0x00),
    TFT_BLACK, RGB565(0x80, 0x80, 0x80), RGB565(0x20, 0x70, 0xD0), RGB565(0xD0, 0xD0, 0xD0),
    RGB565(0xC8, 0xDF, 0xF8), RGB565(0xFF, 0xD0, 0x90),
    RGB565(0x9A, 0x6A, 0x00), RGB565(0x00, 0x70, 0x90), RGB565(0x00, 0x88, 0x00), RGB565(0x48, 0x80, 0x00),
    RGB565(0xC0, 0x50, 0x00), RGB565(0xC0, 0x00, 0x00), RGB565(0x40, 0x40, 0x40), false, TFT_BLACK,
    RGB565(0x90, 0x20, 0xA0) },
  // 緑(黒地)
  { "緑", TFT_BLACK, RGB565(0x1E, 0x5A, 0x2A), TFT_WHITE, TFT_YELLOW, TFT_WHITE, TFT_DARKGREY,
    RGB565(0x40, 0xE0, 0x70), 0x3186, RGB565(0x2E, 0x80, 0x40), 0x8A00,
    TFT_YELLOW, TFT_CYAN, TFT_GREEN, TFT_GREENYELLOW, TFT_ORANGE, TFT_RED, TFT_WHITE, false, TFT_WHITE,
    RGB565(0xB0, 0xFF, 0x40) },
  // 橙(黒地)。値を変えている行は、選んでいる行と見分けられるよう赤紫
  { "橙", TFT_BLACK, RGB565(0x6B, 0x3A, 0x10), TFT_WHITE, TFT_YELLOW, TFT_WHITE, TFT_DARKGREY,
    RGB565(0xFF, 0xA0, 0x40), 0x3186, RGB565(0xA8, 0x5A, 0x1F), RGB565(0x7A, 0x1E, 0x50),
    TFT_YELLOW, TFT_CYAN, TFT_GREEN, TFT_GREENYELLOW, TFT_ORANGE, TFT_RED, TFT_WHITE, false, TFT_WHITE,
    RGB565(0xFF, 0xD0, 0x40) },
  // 高コントラスト(黒・白・黄)。見出しは白地に黒、選んでいる行は黄の地に黒、変えている行は水色の地に黒
  { "高コントラスト", TFT_BLACK, TFT_WHITE, TFT_BLACK, RGB565(0xC0, 0x00, 0x00), TFT_WHITE, RGB565(0xC0, 0xC0, 0xC0),
    TFT_YELLOW, RGB565(0x40, 0x40, 0x40), TFT_YELLOW, TFT_CYAN,
    TFT_YELLOW, TFT_CYAN, TFT_GREEN, TFT_GREEN, RGB565(0xFF, 0xA0, 0x00), RGB565(0xFF, 0x50, 0x50), TFT_WHITE,
    true, TFT_BLACK, TFT_YELLOW },
  // step31: サイバー(黒地にネオンの水色と赤紫)。見出しの地(header)はお知らせ・プルダウンの見出しにだけ使う
  { "サイバー", RGB565(0x05, 0x06, 0x0A), RGB565(0x0A, 0x28, 0x30), RGB565(0xCF, 0xFA, 0xFF), RGB565(0xFF, 0xE6, 0x00),
    RGB565(0xD8, 0xF8, 0xFF), RGB565(0x4F, 0x73, 0x80), RGB565(0x00, 0xE5, 0xFF), RGB565(0x0D, 0x2A, 0x33),
    RGB565(0x06, 0x30, 0x3A), RGB565(0x3A, 0x0A, 0x33),
    RGB565(0xFF, 0xE6, 0x00), RGB565(0x00, 0xE5, 0xFF), RGB565(0x39, 0xFF, 0x88), RGB565(0xB6, 0xFF, 0x3B),
    RGB565(0xFF, 0x8A, 0x00), RGB565(0xFF, 0x33, 0x55), RGB565(0x00, 0xE5, 0xFF), false, TFT_WHITE,
    RGB565(0xFF, 0x2B, 0xD6) },
  // step31: ガラス(紺の地に空色。header・sel・bar はつやのあるグラデーションのもとの色)
  // step32: 実機で白っぽく見えたので、地・見出し・選択・溝を濃くした
  { "ガラス", RGB565(0x06, 0x0E, 0x1C), RGB565(0x2A, 0x66, 0xAE), TFT_WHITE, RGB565(0xFF, 0xE0, 0x70),
    TFT_WHITE, RGB565(0x7A, 0x92, 0xB0), RGB565(0x2E, 0x9C, 0xE0), RGB565(0x10, 0x1C, 0x30),
    RGB565(0x26, 0x66, 0xB0), RGB565(0xA8, 0x5C, 0x18),
    RGB565(0xFF, 0xE0, 0x70), RGB565(0x9F, 0xD4, 0xFF), RGB565(0x7C, 0xFF, 0x9B), RGB565(0xB0, 0xFF, 0x60),
    RGB565(0xFF, 0xB0, 0x4A), RGB565(0xFF, 0x60, 0x60), RGB565(0x6F, 0x8F, 0xB8), false, TFT_WHITE,
    RGB565(0x9F, 0xD4, 0xFF) },
  // step128: 桜(濃い赤紫の地に桃色)。値を変えている行は紫
  { "桜", RGB565(0x1A, 0x0A, 0x14), RGB565(0x7A, 0x2E, 0x58), TFT_WHITE, RGB565(0xFF, 0xE0, 0x70),
    RGB565(0xFF, 0xF0, 0xF5), RGB565(0x9A, 0x70, 0x88), RGB565(0xFF, 0x8F, 0xC0), RGB565(0x3A, 0x20, 0x30),
    RGB565(0x8E, 0x3A, 0x6A), RGB565(0x5A, 0x2A, 0x8A),
    RGB565(0xFF, 0xE0, 0x70), RGB565(0x9F, 0xD8, 0xFF), RGB565(0x7C, 0xFF, 0xA0), RGB565(0xC8, 0xFF, 0x70),
    RGB565(0xFF, 0xB0, 0x60), RGB565(0xFF, 0x50, 0x60), RGB565(0xFF, 0x8F, 0xC0), false, TFT_WHITE,
    RGB565(0xFF, 0xB6, 0xD9) },
  // step128: 海(深い紺の地に青緑)
  { "海", RGB565(0x04, 0x14, 0x1C), RGB565(0x0E, 0x5A, 0x6A), TFT_WHITE, RGB565(0xFF, 0xE0, 0x70),
    RGB565(0xE8, 0xFB, 0xFF), RGB565(0x6A, 0x9A, 0xA8), RGB565(0x20, 0xD0, 0xC0), RGB565(0x0E, 0x2A, 0x34),
    RGB565(0x13, 0x7A, 0x82), RGB565(0x8A, 0x5A, 0x10),
    RGB565(0xFF, 0xE0, 0x70), RGB565(0x7F, 0xE0, 0xFF), RGB565(0x60, 0xFF, 0x9A), RGB565(0xB8, 0xFF, 0x60),
    RGB565(0xFF, 0xA8, 0x50), RGB565(0xFF, 0x5A, 0x5A), RGB565(0x40, 0xE0, 0xD0), false, TFT_WHITE,
    RGB565(0x40, 0xFF, 0xE0) },
  // step128: 夜(黒に近い紫の地に すみれ色、差し色は金)
  { "夜", RGB565(0x0C, 0x08, 0x18), RGB565(0x3A, 0x2A, 0x70), TFT_WHITE, RGB565(0xFF, 0xD8, 0x70),
    RGB565(0xF0, 0xEC, 0xFF), RGB565(0x8A, 0x80, 0xB0), RGB565(0xB0, 0x90, 0xFF), RGB565(0x24, 0x1C, 0x40),
    RGB565(0x4E, 0x3A, 0x9A), RGB565(0x80, 0x60, 0x10),
    RGB565(0xFF, 0xD0, 0x60), RGB565(0x9F, 0xC8, 0xFF), RGB565(0x70, 0xF0, 0xA0), RGB565(0xC0, 0xF0, 0x70),
    RGB565(0xFF, 0xA8, 0x60), RGB565(0xFF, 0x60, 0x70), RGB565(0xB0, 0x90, 0xFF), false, TFT_WHITE,
    RGB565(0xE8, 0xC0, 0x60) },
  // step128: セピア(こげ茶の地にクリーム色の字)。値を変えている行は青緑
  { "セピア", RGB565(0x1C, 0x13, 0x0C), RGB565(0x5A, 0x3E, 0x24), RGB565(0xFF, 0xF2, 0xDC), RGB565(0xFF, 0xD0, 0x70),
    RGB565(0xF4, 0xE6, 0xCC), RGB565(0x9A, 0x84, 0x68), RGB565(0xD8, 0xA8, 0x60), RGB565(0x3A, 0x2A, 0x1C),
    RGB565(0x7A, 0x5A, 0x34), RGB565(0x2E, 0x5A, 0x4A),
    RGB565(0xFF, 0xD0, 0x70), RGB565(0x9F, 0xD0, 0xC0), RGB565(0x9E, 0xD8, 0x70), RGB565(0xD0, 0xE0, 0x80),
    RGB565(0xFF, 0xA0, 0x50), RGB565(0xFF, 0x6A, 0x50), RGB565(0xD8, 0xA8, 0x60), false, RGB565(0xFF, 0xF2, 0xDC),
    RGB565(0xE8, 0xB0, 0x70) },
};
const Theme* TH = &THEMES[0];          // 今のテーマ(setTheme で変える)
#define COL_BG      (TH->bg)
#define COL_HEADER  (TH->header)
#define COL_HTEXT   (TH->htext)
#define COL_HWARN   (TH->hwarn)
#define COL_TEXT    (TH->text)
#define COL_LABEL   (TH->label)
#define COL_BAR     (TH->bar)
#define COL_BARBG   (TH->barbg)
#define COL_SEL     (TH->sel)
#define COL_EDIT    (TH->edit)
#define COL_WARN    (TH->warn)
#define COL_LINK    (TH->link)
#define COL_OK      (TH->ok)
#define COL_ACT     (TH->act)
#define COL_CAUTION (TH->caution)
#define COL_ERR     (TH->err)
#define COL_BORDER  (TH->border)

// step28: 地 bg の上に出す字の色。地が明るいテーマで、選んでいる行・変えている行なら seltext にする
uint16_t onBg(uint16_t c, uint16_t bg) {
  if (TH->mono && (bg == COL_SEL || bg == COL_EDIT)) return TH->seltext;
  return c;
}

#define COL_ACC     (TH->acc)

// step30: 16x16 のアイコンを fg の色で描く(点の無い所は bg で塗る)
void drawIcon(int id, int x, int y, uint16_t fg, uint16_t bg) {
  if (id < 0 || id >= IC_COUNT) return;
  lcd.drawBitmap(x, y, ICON_BITS[id], 16, 16, fg, bg);
}
// step128: 一覧の行を描く先(ふだんは液晶。動くときは PSRAM のスプライト)
LovyanGFX* gx = &lcd;
// step31: 点の無い所は描かない(グラデーションの上などに描く)。step128: gx へ
void drawIconT(int id, int x, int y, uint16_t fg) {
  if (id < 0 || id >= IC_COUNT) return;
  gx->drawBitmap(x, y, ICON_BITS[id], 16, 16, fg);
}

// ---------------- step31: スタイルの描き方 ----------------

// a と b を混ぜる(t = 0 なら a、256 なら b)
uint16_t mix565(uint16_t a, uint16_t b, int t) {
  int ar = a >> 11, ag = (a >> 5) & 63, ab = a & 31;
  int br = b >> 11, bg = (b >> 5) & 63, bb = b & 31;
  int r = ar + (br - ar) * t / 256, g = ag + (bg - ag) * t / 256, bl = ab + (bb - ab) * t / 256;
  return (uint16_t)((r << 11) | (g << 5) | bl);
}

// 角丸の、そこの行の左右の削り幅(r = 角の半径)
int roundInset(int j, int h, int r) {
  if (r <= 0) return 0;
  int d = j < r ? r - 1 - j : (j >= h - r ? j - (h - r) : -1);
  if (d < 0) return 0;
  float e = (float)r - sqrtf((float)r * r - (d + 0.5f) * (d + 0.5f));
  return (int)(e + 0.5f);
}

// ガラス: 上半分が光って見えるグラデーション(base がもとの色)。角は r で丸める(外は塗らないので先に地を塗っておく)
void glossRect(int x, int y, int w, int h, int r, uint16_t base) {
  // step32: 白っぽく見えたので、白の混ぜ方を 150・80 → 100・40 に減らした
  uint16_t top = mix565(base, 0xFFFF, 100), mid = mix565(base, 0xFFFF, 40), low = mix565(base, 0x0000, 70);
  int h1 = h / 2;
  for (int j = 0; j < h; j++) {
    uint16_t c = j < h1 ? mix565(top, mid, j * 256 / max(h1, 1)) : mix565(low, base, (j - h1) * 256 / max(h - h1, 1));
    int in = roundInset(j, h, r);
    gx->drawFastHLine(x + in, y + j, w - 2 * in, c);
  }
}

// サイバー: 左上と右下の角を斬った形
void chamferFill(int x, int y, int w, int h, int k, uint16_t c) {
  for (int j = 0; j < h; j++) {
    int l = j < k ? k - j : 0;
    int r = j >= h - k ? j - (h - k) + 1 : 0;
    gx->drawFastHLine(x + l, y + j, w - l - r, c);
  }
}
void chamferLine(int x, int y, int w, int h, int k, uint16_t c) {
  int x1 = x + w - 1, y1 = y + h - 1;
  gx->drawLine(x + k, y, x1, y, c);
  gx->drawLine(x1, y, x1, y1 - k, c);
  gx->drawLine(x1, y1 - k, x1 - k, y1, c);
  gx->drawLine(x1 - k, y1, x, y1, c);
  gx->drawLine(x, y1, x, y + k, c);
  gx->drawLine(x, y + k, x + k, y, c);
}

// 行の地を描く(kind: 0 = ふつう、1 = 選んでいる、2 = 値を変えている)。字はこのあと透明で(setTextColor(fg) だけで)描く
// step128: 地を塗ったあとの形は paintSel(動くときは選んだ帯だけを別に描く)
void paintSel(int x, int y, int w, int h, int kind);
void paintRowBg(int x, int y, int w, int h, int kind) {
  gx->fillRect(x, y, w, h, COL_BG);
  paintSel(x, y, w, h, kind);
}
void paintSel(int x, int y, int w, int h, int kind) {
  uint16_t c = kind == 2 ? COL_EDIT : COL_SEL;
  switch (curStyle) {
    case STY_CYBER:
      if (kind) {
        chamferFill(x + 2, y + 1, w - 4, h - 2, 6, c);
        chamferLine(x + 2, y + 1, w - 4, h - 2, 6, COL_LINK);
        gx->fillRect(x + 2, y + 6, 3, h - 12, COL_ACC);
      } else {
        gx->drawFastHLine(x + 24, y + h - 1, w - 30, mix565(COL_BG, COL_LINK, 40));   // 行の間の細い線
      }
      break;
    case STY_GLASS:
      if (kind) {
        glossRect(x + 2, y + 1, w - 4, h - 2, 6, c);
        gx->drawRoundRect(x + 2, y + 1, w - 4, h - 2, 6, mix565(c, 0xFFFF, 150));
      }
      break;
    default:
      if (kind) gx->fillRect(x, y, w, h, c);
      break;
  }
}

// 箱の見出し・お知らせの地(プルダウンの見出し・お知らせ・下の段の知らせ)
void paintBox(int x, int y, int w, int h, bool round) {
  switch (curStyle) {
    case STY_CYBER:
      gx->fillRect(x, y, w, h, COL_HEADER);
      chamferLine(x, y, w, h, 6, COL_LINK);
      break;
    case STY_GLASS:
      if (round) gx->fillRect(x, y, w, h, COL_BG);
      glossRect(x, y, w, h, round ? 6 : 0, COL_HEADER);
      break;
    default:
      if (round) gx->fillRoundRect(x, y, w, h, 6, COL_HEADER);
      else gx->fillRect(x, y, w, h, COL_HEADER);
      break;
  }
}

// 画面の一番上の見出しの地を、x から w だけ塗り直す(電池・曲番号などを描き直すとき)
void headerBg(int x, int w) {
  switch (curStyle) {
    case STY_CYBER: lcd.fillRect(x, 0, w, 19, COL_BG); break;   // 線(y=20〜26)には触らない
    case STY_GLASS:
      glossRect(x, 0, w, 28, 0, COL_HEADER);
      lcd.drawFastHLine(x, 27, w, mix565(COL_HEADER, 0x0000, 140));
      break;
    default: lcd.fillRect(x, 0, w, 28, COL_HEADER); break;
  }
}
// 見出しの字の色(サイバーは地を塗らないので水色)
uint16_t hdrText() { return curStyle == STY_CYBER ? COL_LINK : COL_HTEXT; }

// 一覧の字(大きい字は 24px)
const lgfx::IFont* listFont() {
  return curStyle == STY_BIG ? (const lgfx::IFont*)&fonts::lgfxJapanGothic_24 : (const lgfx::IFont*)&fonts::lgfxJapanGothic_16;
}

// 再生画面の y 座標(大きい字だけ違う)
int yState() { return curStyle == STY_BIG ? 98 : Y_STATE; }
// step64: クラシックの再生画面の位置
const int CL_TOP_Y = 4, CL_SMALL_Y = 98, CL_BAR_X = 8, CL_BAR_W = 224, CL_BAR_H = 6, CL_THUMB_R = 5;
int CL_ROW_Y = 200, CL_BAR_Y = 190;    // step136: LCD_DY 下げる(lcdApplyH)
int clThumb = -1;                      // 今の丸い印の x(-1 = 描いていない)
bool clLook() { return true; }         // step66: 全スタイルで同じ配置(形と色はスタイルごと)
// step66: スタイルごとの位置
bool clHdr()      { return curStyle == STY_GLASS || curStyle == STY_BIG; }   // 一番上に見出しの地がある
int  clTopMid()   { return clHdr() ? 14 : 12; }
int  clBodyTop()  { return curStyle == STY_CLASSIC ? 26 : 28; }
int  clRowY()     { return curStyle == STY_BIG ? 190 + LCD_DY : curStyle == STY_GLASS ? 201 + LCD_DY : CL_ROW_Y; }
int  clAreaEnd()  { return curStyle == STY_BIG ? 172 + LCD_DY : Y_BAR; }
int  clLyTitleY() { return curStyle == STY_CLASSIC ? 28 : 30; }
int  clLyRowY()   { return curStyle == STY_CLASSIC ? 48 : 50; }
int  clLyTop()    { return curStyle == STY_CLASSIC ? 68 : 70; }
uint16_t clTopText() { return curStyle == STY_CLASSIC ? COL_TEXT : hdrText(); }
// 一番上の段の x から w を消す(サイバーの線は消さない)
void clTopBg(int x, int w) {
  if (curStyle == STY_CLASSIC) lcd.fillRect(x, 2, w, 20, COL_BG);
  else if (curStyle == STY_CYBER) lcd.fillRect(x, 0, w, 23, COL_BG);
  else headerBg(x, w);
}
// step65: クラシックの歌詞の表示。曲名 y=28、アーティストと時間 y=48、歌詞は y=68 から
const int CL_LY_TITLE_Y = 28, CL_LY_ROW_Y = 48, CL_LY_Y = 68, CL_LY_AR_W = 112;
LGFX_Sprite* clSpr = nullptr;          // 流す字を描く所(PSRAM)
String   clScText[2];                  // 0 = 曲名、1 = アーティスト
int      clScOff[2] = { 0, 0 }, clScMax[2] = { 0, 0 };
uint32_t clScHold[2] = { 0, 0 };
bool     clScEnd[2] = { false, false };
uint32_t clScAt = 0;

// step64: 設定に見出しを出すか。見出しがあると listTop は「見出しも数えた行」になる
// step89: 設定をグループに分けたので見出しは出さない(下の見出しの仕組みは残してある)
bool secOn() { return false; }
// 項目 i の、見出しも数えた行
int visRow(int i) {
  if (!secOn()) return i;
  int h = 0;
  for (int k = 0; k < SEC_COUNT; k++) if (i >= SEC_FIRST[k]) h++;
  return i + h;
}
// 見出しも数えた行 v の項目。見出しなら -1 - 見出しの番号
int visItem(int v) {
  if (!secOn()) return v;
  for (int k = SEC_COUNT - 1; k >= 0; k--) {
    int hv = SEC_FIRST[k] + k;
    if (v == hv) return -1 - k;
    if (v > hv) return v - k - 1;
  }
  return v;
}
// 下の段(F キー)
int fkBarY() { return (curStyle == STY_BIG ? 212 : 218) + LCD_DY; }
int fkBarH() { return curStyle == STY_BIG ? 28 : 22; }

// step81: 一覧の行の位置と数。BPM の画面は、上に絵(88px 以上)・下に F キーの段を空ける
void listGeom() {
  if (listKind == L_BPM) {
    ROWS = max(2, (fkBarY() - 2 - BPM_GFX_Y - 88) / ROW_H);
    LIST_Y0 = fkBarY() - 2 - ROWS * ROW_H;
  } else {
    ROWS = (curStyle == STY_BIG ? 6 : 9) + LCD_DY / ROW_H;   // step136: 320 なら 12(大きい字 8)
    LIST_Y0 = 30;
  }
}

// step136: 液晶の高さを NVS "fw" の "lcdh" から決め、位置の変数を合わせる。lcd.init の前に 1回
void lcdApplyH() {
  Preferences p;
  p.begin("fw", true);
  int h = p.getUShort("lcdh", 240);    // step162: 覚えていなければ 240(1.54インチ)。前は 320
  p.end();
  if (h != 240 && h != 320) h = 240;
  LCD_H = h;
  LCD_DY = h - 240;
  Y_BAR = 186 + LCD_DY;
  Y_INFO = 220 + LCD_DY;
  CL_ROW_Y = 200 + LCD_DY;
  CL_BAR_Y = 190 + LCD_DY;
  lcd.setPanelH(h);
  listGeom();
  Serial.printf("液晶: 240x%d(シリアル lcdh 240|320 で変える)\n", h);
}

void formatTime(char* out, size_t n, uint32_t sec) {
  snprintf(out, n, "%lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
}

void drawHeader(const String& text) {
  headerBg(0, 240);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextColor(hdrText());
  lcd.setClipRect(4, Y_HEADER, 232, 28);
  if (curStyle == STY_CYBER) {         // step31: 地を塗らず、左寄せの字と右上がりの線
    lcd.setTextDatum(middle_left);
    lcd.drawString(text, 8, Y_HEADER + 11);
    lcd.clearClipRect();
    lcd.fillRect(0, 19, 240, 9, COL_BG);
    lcd.drawFastHLine(0, 26, 150, COL_LINK);
    lcd.drawLine(150, 26, 156, 20, COL_LINK);
    lcd.drawFastHLine(156, 20, 84, COL_LINK);
    lcd.fillRect(0, 25, 24, 3, COL_ACC);
    return;
  }
  lcd.setTextDatum(middle_center);
  lcd.drawString(text, 120, Y_HEADER + 14);
  lcd.clearClipRect();
}

// step31: サイバーのバーの目盛り(25区切り)
const int CY_SEGS = 25, CY_SEG_W = 9, CY_BAR_X = 8, CY_BAR_H = 10;

// 再生画面の動かない部分
void drawStaticParts() {
  if (goomOn) {                        // step34: 画面いっぱいの絵の間は黒くするだけ(下のお知らせも描き直す)
    lcd.fillScreen(TFT_BLACK);
    goomOverlayDrawn = false;
    return;
  }
  if (artViewOn) {                     // step59: 絵の画面は updateArtView が描く
    lcd.fillScreen(TFT_BLACK);
    artViewDirty = true;
    return;
  }
  lcd.fillScreen(COL_BG);
  casShell = false;                    // step167
  clThumb = -1;                        // step64
  // step66: 一番上の段の地。ガラス・大きい字は見出しの地、サイバーはネオンの線
  if (clHdr()) headerBg(0, 240);
  if (curStyle == STY_CYBER) {
    lcd.drawFastHLine(0, 24, 150, COL_LINK);
    lcd.drawLine(150, 24, 156, 23, COL_LINK);
    lcd.drawFastHLine(156, 23, 84, COL_LINK);
    lcd.fillRect(0, 23, 24, 3, COL_ACC);
  }
  drawBar(0, 0);
  drawFkBar();                         // step24: 一番下の段(F1〜F3 の割り当て)
}

// step31: s の頭から、幅 w に入るところまでのバイト数(UTF-8 の字の切れ目で)
int fitBytes(const String& s, int w) {
  int i = 0, n = s.length();
  while (i < n) {
    uint8_t c = (uint8_t)s[i];
    int k = c < 0x80 ? 1 : (c & 0xE0) == 0xC0 ? 2 : (c & 0xF0) == 0xE0 ? 3 : 4;
    if (lcd.textWidth(s.substring(0, i + k)) > w) break;
    i += k;
  }
  return i;
}

// step45: 液晶のフォント(lgfxJapanGothic)にその字があるか
bool hasGlyph(uint32_t cp) {
  if (cp < 0x80) return true;
  if (cp > 0xFFFF) return false;
  lgfx::FontMetrics fm;
  return fonts::lgfxJapanGothic_16.updateFontMetric(&fm, (uint16_t)cp);
}

// step45: フォントに無い字(豆腐になる)の代わりに出す字。{ 無い字, 代わり }。
// 人の名前の異体字(髙・﨑 など。Shift_JIS の IBM 拡張漢字)と、Shift_JIS(CP932)と JIS で Unicode の番号が違う記号(～ － など)
const uint16_t GLYPH_ALT[][2] = {
  { 0x9AD9, 0x9AD8 },   // 髙 → 高
  { 0xFA11, 0x5D0E },   // 﨑 → 崎
  { 0x5FB7, 0x5FB3 },   // 德 → 徳
  { 0x6FF5, 0x6D5C },   // 濵 → 浜
  { 0x7028, 0x702C },   // 瀨 → 瀬
  { 0x6801, 0x67F3 },   // 栁 → 柳
  { 0xFA10, 0x585A },   // 塚(異体字)→ 塚
  { 0x589E, 0x5897 },   // 增 → 増
  { 0x5BEC, 0x5BDB },   // 寬 → 寛
  { 0xFA12, 0x6674 },   // 晴(異体字)→ 晴
  { 0xFA16, 0x732A },   // 猪(異体字)→ 猪
  { 0xFA19, 0x795E },   // 神(異体字)→ 神
  { 0xFA1A, 0x7965 },   // 祥(異体字)→ 祥
  { 0xFA1B, 0x798F },   // 福(異体字)→ 福
  { 0xFA1C, 0x9756 },   // 靖(異体字)→ 靖
  { 0xFA1D, 0x7CBE },   // 精(異体字)→ 精
  { 0xFA1E, 0x7FBD },   // 羽(異体字)→ 羽
  { 0xF9DC, 0x9686 },   // 隆(異体字)→ 隆
  { 0xF929, 0x6717 },   // 朗(異体字)→ 朗
  { 0xFF5E, 0x301C },   // ～ → 〜
  { 0x301C, 0xFF5E },   // 〜 → ～(フォントにある方を使う)
  { 0xFF0D, 0x2212 },   // － → −
  { 0x2212, 0xFF0D },
  { 0x2225, 0x2016 },   // ∥ → ‖
  { 0xFFE0, 0x00A2 },   // ￠ → ¢
  { 0xFFE1, 0x00A3 },   // ￡ → £
  { 0xFFE2, 0x00AC },   // ￢ → ¬
  { 0x2015, 0x2014 },   // ― → —
  { 0x2014, 0x2015 },
};

// step45: s(UTF-8)の中の、フォントに無い字を代わりの字にする(代わりも無ければそのまま)
String glyphFix(const char* s) {
  String out;
  out.reserve(strlen(s) + 1);
  for (const uint8_t* p = (const uint8_t*)s; *p;) {
    int k = *p < 0x80 ? 1 : (*p & 0xE0) == 0xC0 ? 2 : (*p & 0xF0) == 0xE0 ? 3 : 4;
    uint32_t cp = k == 1 ? *p : k == 2 ? (*p & 0x1F) : k == 3 ? (*p & 0x0F) : (*p & 0x07);
    int n = 1;
    while (n < k && (p[n] & 0xC0) == 0x80) { cp = (cp << 6) | (p[n] & 0x3F); n++; }
    uint32_t alt = 0;
    if (n == k && k == 3 && !hasGlyph(cp)) {
      for (size_t i = 0; i < sizeof(GLYPH_ALT) / sizeof(GLYPH_ALT[0]); i++)
        if (GLYPH_ALT[i][0] == cp && hasGlyph(GLYPH_ALT[i][1])) { alt = GLYPH_ALT[i][1]; break; }
      if (rxMode && !alt) alt = 0x25A1;   // step156: 受信機では、無い字は先に □ にしておく(描くたびに探すと、描き直しに 1秒かかる曲名があった)
    }
    if (alt) {                         // 代わりの字(どれも 3バイトか 2バイト)
      if (alt < 0x800) { out += (char)(0xC0 | (alt >> 6)); out += (char)(0x80 | (alt & 0x3F)); }
      else { out += (char)(0xE0 | (alt >> 12)); out += (char)(0x80 | ((alt >> 6) & 0x3F)); out += (char)(0x80 | (alt & 0x3F)); }
    } else {
      for (int i = 0; i < n; i++) out += (char)p[i];
    }
    p += n;
  }
  return out;
}

// step45: s が幅 w に入らなければ、字の切れ目で切って「…」を付ける(字の途中で切れて見えないように)
String fitEllipsis(const String& s, int w) {
  if (lcd.textWidth(s) <= w) return s;
  int cut = fitBytes(s, w - lcd.textWidth("…"));
  return s.substring(0, cut) + "…";
}

// step45: 再生順の pos 番目の曲の、画面に出す名前。今の曲でタグに曲名があれば「曲名 / アーティスト」、無ければファイル名
String titleText(int pos) {
  if (pos < 0 || pos >= (int)order.size()) return String();
  if (tagOk && tagInfo && tagInfo->title[0] && order[pos] == tagIdx && tagQVer == queueVersion) {
    String s = glyphFix(tagInfo->title);
    if (tagInfo->artist[0]) { s += " / "; s += glyphFix(tagInfo->artist); }
    return s;
  }
  return displayName(queue.name(order[pos]));
}

// ---------------- step167: カセットの画面 ----------------
//   再生画面の真ん中(clBodyTop〜clAreaEnd)に 224 × casH() のカセット。下に小さな時間。320 の液晶では、間に大きな曲名とアーティスト
//   動くのは窓の中だけ(casReels が PSRAM のスプライトに描いて送る)
LGFX_Sprite* casSpr = nullptr;         // 窓の中(CAS_WW × CAS_WH、PSRAM)
LGFX_Sprite* casLbl = nullptr;         // ラベルの字を流す所(CAS_LW × 18、PSRAM)
float        casAng[2] = { 0, 0 };     // リールの向き(左・右)
uint32_t     casReelAt = 0;
int          casShownR[2] = { -1, -1 };
uint32_t     casReelUs = 0, casReelN = 0;   // シリアル cas に出す
String       casText[2];               // 曲名・アーティスト
int          casOff[2] = { 0, 0 }, casMax[2] = { 0, 0 };
uint32_t     casHold[2] = { 0, 0 }, casScAt = 0;
bool         casEnd[2] = { false, false };
const int CAS_X = 8, CAS_W = 224, CAS_WW = 150, CAS_WH = 46, CAS_WX = 45, CAS_LX = 24, CAS_LW = 192;
const uint16_t CAS_PAPER = RGB565(0xF2, 0xEA, 0xD4), CAS_INK = RGB565(0x28, 0x24, 0x20), CAS_INK2 = RGB565(0x6A, 0x5C, 0x4C),
               CAS_TAPE = RGB565(0x4A, 0x30, 0x22), CAS_TAPE2 = RGB565(0x78, 0x52, 0x3C), CAS_HUB = RGB565(0xEC, 0xEC, 0xE8), CAS_WIN = RGB565(0x14, 0x14, 0x18);
bool casTall() { return clAreaEnd() - clBodyTop() > 200; }
int  casH()    { return min(138, clAreaEnd() - clBodyTop() - 18); }
int  casY()    { return clBodyTop() + (casTall() ? 6 : 0); }
int  casTimeY() { return clAreaEnd() - (casTall() ? 22 : 17); }

void casDrawShell() {
  const int y = casY(), h = casH(), bot = y + h;
  const uint16_t body = RGB565(0x34, 0x38, 0x42), edge = RGB565(0x78, 0x80, 0x90), dark = RGB565(0x1C, 0x1E, 0x24);
  const uint16_t band = TH->mono ? RGB565(0xE0, 0xB0, 0x20) : mix565(COL_BAR, COL_ACC, 90);
  gx->fillRect(0, clBodyTop(), 240, clAreaEnd() - clBodyTop(), COL_BG);
  gx->fillRoundRect(CAS_X, y, CAS_W, h, 8, body);
  gx->drawRoundRect(CAS_X, y, CAS_W, h, 8, edge);
  gx->fillRoundRect(14, y + 7, 212, 103, 5, CAS_PAPER);     // ラベル
  gx->fillRect(14, y + 50, 212, 5, mix565(band, 0xFFFF, 110));
  gx->fillRect(14, y + 55, 212, 50, band);
  gx->drawFastHLine(22, y + 28, 196, mix565(CAS_PAPER, CAS_INK2, 90));   // 字の下の線
  gx->drawFastHLine(22, y + 47, 196, mix565(CAS_PAPER, CAS_INK2, 90));
  gx->fillRoundRect(CAS_WX - 3, y + 54, CAS_WW + 6, CAS_WH + 6, 5, dark);   // 窓の枠
  gx->setFont(&fonts::Font4);
  gx->setTextDatum(middle_center);
  gx->setTextColor(mix565(band, 0x0000, 190));
  gx->drawString("A", 28, y + 80);
  for (int k = 0; k < 4; k++) {                            // 四隅のねじ
    int sx = k & 1 ? 226 : 13, sy = k & 2 ? bot - 7 : y + 5;
    gx->fillCircle(sx, sy, 2, edge);
  }
  const int ty = y + 114, th = bot - ty - 1;               // 下の台形と穴
  gx->fillTriangle(50, bot - 2, 58, ty, 58, bot - 2, dark);
  gx->fillTriangle(190, bot - 2, 182, ty, 182, bot - 2, dark);
  gx->fillRect(58, ty, 125, th, dark);
  for (int k = 0; k < 4; k++) {
    static const int16_t HX[4] = { 74, 98, 142, 166 };
    gx->fillCircle(HX[k], ty + th / 2, k == 0 || k == 3 ? 4 : 3, COL_BG);
  }
  casShell = true;
  casShownR[0] = -1;
}

// ラベルの字(k = 0 曲名、1 アーティスト)
void casDrawText(int k) {
  if (recViewOn()) { recDrawText(k); return; }   // step172
  const int y = casY() + (k ? 30 : 11);
  const uint16_t col = k ? CAS_INK2 : CAS_INK;
  LovyanGFX* g = casLbl ? (LovyanGFX*)casLbl : gx;
  const int x0 = casLbl ? 0 : CAS_LX, y0 = casLbl ? 0 : y;
  g->fillRect(x0, y0, CAS_LW, 17, CAS_PAPER);
  g->setFont(&fonts::lgfxJapanGothic_16);
  g->setTextDatum(top_left);
  g->setTextColor(col);
  if (!casLbl) { g->drawString(fitEllipsis(casText[k], CAS_LW), x0, y0); return; }
  g->drawString(casText[k], casMax[k] ? -casOff[k] : 0, 0);
  casLbl->pushSprite(gx, CAS_LX, y);
}

// 曲が変わった・描き直すとき(drawTitle から)
void casDrawLabel(const String& title, const String& artist, bool ok) {
  if (!casShell) casDrawShell();
  if (!casLbl) {
    casLbl = new LGFX_Sprite(&lcd);
    casLbl->setPsram(true);
    casLbl->setColorDepth(16);
    if (!casLbl->createSprite(CAS_LW, 17)) { delete casLbl; casLbl = nullptr; }
  }
  casText[0] = title;
  casText[1] = artist;
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  for (int k = 0; k < 2; k++) {
    int over = lcd.textWidth(casText[k]) - CAS_LW;
    casMax[k] = over > 0 ? over + 4 : 0;
    casOff[k] = 0;
    casHold[k] = millis() + 1500;
    casEnd[k] = false;
    casDrawText(k);
  }
  if (!casTall()) return;
  const int y = casY() + casH() + 8;   // 320 の液晶: 下に大きな曲名とアーティスト
  gx->fillRect(0, y, 240, casTimeY() - y, COL_BG);
  gx->setTextDatum(top_center);
  gx->setFont(&fonts::lgfxJapanGothic_24);
  lcd.setFont(&fonts::lgfxJapanGothic_24);   // fitEllipsis は lcd の字の幅で測る
  gx->setTextColor(ok ? COL_TEXT : COL_ERR);
  gx->drawString(fitEllipsis(title, 228), 120, y);
  gx->setFont(&fonts::lgfxJapanGothic_16);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  gx->setTextColor(COL_LABEL);
  gx->drawString(fitEllipsis(artist, 228), 120, y + 28);
}

// ---------------- step172: レコードの画面 ----------------
//   台と盤(recBg)は 1回だけ描く。送る絵(recOut)に、回したラベルと針を重ねる。針が動かない間は、ラベルの所だけ送る
//   字の流し方はカセットと同じ(casText・casOff・casScroll)。240 の液晶は 1行に「曲名 / アーティスト」
LGFX_Sprite* recBg  = nullptr;         // 台と盤(REC_W × recH()、PSRAM)
LGFX_Sprite* recOut = nullptr;         // 送る絵(同じ大きさ)
LGFX_Sprite* recLab = nullptr;         // ラベルの元の絵(recLabD() の四角)
LGFX_Sprite* recTxt = nullptr;         // 字を流す所(228 × 25)
const int REC_X = 8, REC_W = 224, REC_TW = 228;
const uint16_t REC_BODY = RGB565(0x34, 0x38, 0x42), REC_EDGE = RGB565(0x78, 0x80, 0x90), REC_SILVER = RGB565(0xD0, 0xD4, 0xDC);
float    recAng = 0, recArmR = -1;     // ラベルの向き・針の所(盤の真ん中からの長さ)
float    recArmNx = 0;                 // 描いてある針の x
bool     recLamp = false, recLabArt = false;
uint32_t recAt = 0, recArmAt = 0, recLabVer = UINT32_MAX;
int      recLabIdx = -2;
uint32_t recUs = 0, recN = 0, recArmN = 0, recMaxUs = 0, recBgUs = 0;   // シリアル rec に出す
int   recH()    { int h = clAreaEnd() - clBodyTop(); return casTall() ? min(160, h - 76) : h - 36; }
int   recY()    { return clBodyTop() + (casTall() ? 2 : 0); }
int   recR()    { return recH() / 2 - 5; }
float recK()    { return recR() / 75.0f; }
int   recLabD() { return recR() * 84 / 100 / 2 * 2; }
int   recCx()   { int a = recH() / 2 + 3; return a + max(0, (int)((REC_W - (a + 134 * recK())) / 2)); }

void recFree() {                       // レコードの画面をやめたら返す(約190KB)
  LGFX_Sprite** s[4] = { &recBg, &recOut, &recLab, &recTxt };
  for (int i = 0; i < 4; i++) {
    if (!*s[i]) continue;
    (*s[i])->deleteSprite();
    delete *s[i];
    *s[i] = nullptr;
  }
}
bool recSprite(LGFX_Sprite*& s, int w, int h) {   // 無ければ・大きさが違えば作る
  if (s && s->width() == w && s->height() == h) return true;
  if (!s) {
    s = new LGFX_Sprite(&lcd);
    s->setPsram(true);
    s->setColorDepth(16);
  }
  s->deleteSprite();
  if (s->createSprite(w, h)) return true;
  delete s;
  s = nullptr;
  return false;
}

void recMakeBg() {
  uint32_t t0 = micros();
  const int H = recH(), R = recR(), cx = recCx(), cy = H / 2, lr = recLabD() / 2;
  recBg->fillSprite(COL_BG);
  recBg->fillRoundRect(0, 0, REC_W, H, 8, REC_BODY);
  recBg->drawRoundRect(0, 0, REC_W, H, 8, REC_EDGE);
  recBg->fillSmoothCircle(cx, cy, R + 3, REC_EDGE);
  const uint16_t c0 = RGB565(0x10, 0x10, 0x12), c1 = RGB565(0xC8, 0xD0, 0xE0);
  for (int v = -R; v <= R; v++) {
    for (int u = -R; u <= R; u++) {
      int d2 = u * u + v * v;
      if (d2 > R * R) continue;
      float r = sqrtf((float)d2) + 0.01f;
      float t = r < lr + 5 || r > R - 2 ? 26 : (int)(r * 1.3f) % 3 ? 6 : 18;   // みぞ
      float c = (u * 0.5f + v * 0.866f) / r, q = (u * 0.9f - v * 0.436f) / r;  // 光の筋(2本。盤が回っても動かない)
      c *= c; c *= c; c *= c;
      q *= q; q *= q; q *= q;
      recBg->drawPixel(cx + u, cy + v, mix565(c0, c1, (int)(t + c * 85 + q * 34)));
    }
  }
  recBg->setFont(&fonts::Font2);
  recBg->setTextDatum(middle_right);
  recBg->setTextColor(REC_EDGE);
  recBg->drawString("33", REC_W - 22, H - 12);
  recBgUs = micros() - t0;
}

// ラベルの元の絵: ジャケットの絵があれば、それ。無ければ色の紙
void recMakeLab() {
  const int d = recLabD(), c = d / 2;
  recLabArt = artReady && artSpr && artSprSize == d;
  if (recLabArt) { artSpr->pushSprite(recLab, 0, 0); return; }
  const uint16_t band = TH->mono ? RGB565(0xE0, 0xB0, 0x20) : mix565(COL_BAR, COL_ACC, 90), ink = RGB565(0x28, 0x24, 0x20);
  recLab->fillSprite(band);
  recLab->fillSmoothCircle(c, c, c - 4, mix565(band, 0xFFFF, 70));
  recLab->fillRect(8, c - 1, c / 2, 2, band);
  recLab->fillRect(d - 8 - c / 2, c - 1, c / 2, 2, band);
  recLab->setTextColor(ink);
  recLab->setTextDatum(middle_center);
  if (d >= 56) recLab->setFont(&fonts::Font4);
  else recLab->setFont(&fonts::Font2);
  recLab->drawString("A", c, c * 11 / 20 + 1);
  recLab->setFont(&fonts::Font2);
  recLab->drawString("33", c, c * 3 / 2);
}

void recDrawArm() {                    // recOut に針を描く。recArmR の所まで
  const float k = recK(), px = recCx() + 114 * k, py = recH() / 2 - 56 * k, L = 118 * k, D = 127.01f * k;
  const float a = atan2f(56, -114) - acosf(constrain((D * D + L * L - recArmR * recArmR) / (2 * D * L), -1.0f, 1.0f));
  const float ca = cosf(a), sa = sinf(a), nx = px + L * ca, ny = py + L * sa;
  LGFX_Sprite* s = recOut;
  s->fillSmoothCircle((int)px, (int)py, (int)(13 * k), REC_EDGE);
  s->fillSmoothCircle((int)px, (int)py, (int)(9 * k), REC_BODY);
  s->drawWideLine(px, py, px - 17 * k * ca, py - 17 * k * sa, 1.5f, REC_SILVER);
  s->drawWideLine(px - 12 * k * ca, py - 12 * k * sa, px - 18 * k * ca, py - 18 * k * sa, 4.5f * k, REC_SILVER);   // おもり
  s->drawWideLine(px, py, nx, ny, 1.4f, REC_SILVER);
  s->fillSmoothCircle((int)px, (int)py, (int)(4 * k), REC_SILVER);
  s->drawWideLine(nx - 13 * k * ca, ny - 13 * k * sa, nx - 2 * k * ca, ny - 2 * k * sa, 3.6f * k, REC_SILVER);
  s->drawWideLine(nx - 10 * k * ca, ny - 10 * k * sa, nx - 4 * k * ca, ny - 4 * k * sa, 2 * k, RGB565(0x28, 0x28, 0x30));
  s->fillCircle(REC_W - 14, recH() - 12, 3, recLamp ? RGB565(0xFF, 0x3C, 0x28) : RGB565(0x58, 0x20, 0x1C));
  recArmNx = nx;
}

// ラベルを recAng だけ回して recOut に書く(右回り)
void recTurn() {
  const int d = recLabD(), lr = d / 2, cx = recCx(), cy = recH() / 2;
  const uint16_t* src = (const uint16_t*)recLab->getBuffer();
  uint16_t* out = (uint16_t*)recOut->getBuffer();
  if (!src || !out) return;
  const int32_t ca = (int32_t)(cosf(recAng) * 65536), sa = (int32_t)(sinf(recAng) * 65536);
  for (int v = -lr; v < lr; v++) {
    uint16_t* o = out + (cy + v) * REC_W + cx;
    for (int u = -lr; u < lr; u++) {
      if ((u * 2 + 1) * (u * 2 + 1) + (v * 2 + 1) * (v * 2 + 1) > d * d) continue;
      int x = lr + ((u * ca + v * sa) >> 16), y = lr + ((v * ca - u * sa) >> 16);
      if (x < 0) x = 0; else if (x >= d) x = d - 1;
      if (y < 0) y = 0; else if (y >= d) y = d - 1;
      o[u] = src[y * d + x];
    }
  }
  recOut->fillCircle(cx, cy, 2, REC_SILVER);
}
void recPush(int x, int y, int w, int h) {   // recOut のこの所だけ送る
  gx->setClipRect(REC_X + x, recY() + y, w, h);
  recOut->pushSprite(gx, REC_X, recY());
  gx->clearClipRect();
}
// 針・ランプまで全部作り直す
void recCompose() {
  memcpy(recOut->getBuffer(), recBg->getBuffer(), (size_t)REC_W * recH() * 2);
  recTurn();
  recDrawArm();
}
// 針のあるべき所。曲の頭は外、終わりは内。曲が無ければ盤の外
float recArmTo() {
  if (noPlayable || totalPcm == 0) return recR() * 1.16f;
  return recR() * (0.95f - 0.39f * min(1.0f, playedBytes / (float)totalPcm));
}

void recDrawShell() {
  const int H = recH();
  gx->fillRect(0, clBodyTop(), 240, clAreaEnd() - clBodyTop(), COL_BG);
  if (!recSprite(recBg, REC_W, H) || !recSprite(recOut, REC_W, H) || !recSprite(recLab, recLabD(), recLabD())) { recFree(); return; }
  recMakeBg();
  recMakeLab();
  recLabVer = artVer;
  recLabIdx = curIdx;
  recArmR = recArmTo();
  recCompose();
  recPush(0, 0, REC_W, H);
  casShell = true;
}

void recDrawText(int k) {
  const bool tall = casTall(), big = tall && k == 0;
  if (!recTxt || (!tall && k)) return;
  recTxt->fillSprite(COL_BG);
  recTxt->setFont(big ? (const lgfx::IFont*)&fonts::lgfxJapanGothic_24 : (const lgfx::IFont*)&fonts::lgfxJapanGothic_16);
  recTxt->setTextColor(tall && k ? COL_LABEL : COL_TEXT);
  recTxt->setTextDatum(casMax[k] ? top_left : top_center);
  recTxt->drawString(casText[k], casMax[k] ? -casOff[k] : REC_TW / 2, 0);
  const int y = recY() + recH() + (tall ? (k ? 31 : 4) : 1);
  gx->setClipRect(6, y, REC_TW, big ? 25 : 17);
  recTxt->pushSprite(gx, 6, y);
  gx->clearClipRect();
}

// 曲が変わった・描き直すとき(drawTitle から)
void recDrawLabel(const String& title, const String& artist, bool ok) {
  if (!casShell) recDrawShell();
  recSprite(recTxt, REC_TW, 25);
  const bool tall = casTall();
  casText[0] = tall || !artist.length() ? title : title + " / " + artist;
  casText[1] = tall ? artist : String();
  for (int k = 0; k < 2; k++) {
    lcd.setFont(tall && k == 0 ? (const lgfx::IFont*)&fonts::lgfxJapanGothic_24 : (const lgfx::IFont*)&fonts::lgfxJapanGothic_16);
    int over = lcd.textWidth(casText[k]) - REC_TW;
    casMax[k] = over > 0 ? over + 4 : 0;
    casOff[k] = 0;
    casHold[k] = millis() + 1500;
    casEnd[k] = false;
    recDrawText(k);
  }
  (void)ok;
}

// 曲名(拡張子を除く)と「何曲目/曲数」
void drawTitle(int pos) {
  String name;
  char buf[16] = "";
  bool ok = pos >= 0 && pos < (int)order.size();
  if (ok) {
    name = titleText(pos);               // step45: タグの曲名があればそれを
    snprintf(buf, sizeof(buf), curStyle == STY_CYBER ? "TRK %02d/%02u" : curStyle == STY_BIG ? "%d / %u" : "%d/%u",
             pos + 1, (unsigned)order.size());
  } else {
    name = "再生できる曲がありません";
  }
  if (clLook()) {                      // step64: 曲名は 24px で 2行まで、アーティストは別の行、曲番号は一番上
    String t = name, ar;
    if (ok && tagOk && tagInfo && tagInfo->title[0] && order[pos] == tagIdx && tagQVer == queueVersion) {
      t = glyphFix(tagInfo->title);
      ar = glyphFix(tagInfo->artist);
    }
    if (casViewOn()) {                 // step167: カセットのラベルに
      casDrawLabel(t, ar, ok);
    } else if (recViewOn()) {          // step172
      recDrawLabel(t, ar, ok);
    } else if (clLyLayout()) {         // step65: 歌詞の間は曲名 1行、アーティストと時間を同じ行に(長ければ流す)
      clScrollSet(t, ar);
    } else {
      int bt = clBodyTop(), dy = bt - 26;   // step66: 見出しのあるスタイルは 2 下げる
      lcd.fillRect(0, bt, 240, CL_SMALL_Y - bt, COL_BG);
      lcd.setFont(&fonts::lgfxJapanGothic_24);
      lcd.setTextDatum(top_left);
      lcd.setTextColor(ok ? COL_TEXT : COL_ERR);
      int cut = fitBytes(t, 224);
      bool two = cut < (int)t.length();
      lcd.drawString(t.substring(0, cut), 8, (two ? 28 : 36) + dy);
      if (two) lcd.drawString(fitEllipsis(t.substring(cut), 224), 8, 54 + dy);
      if (ar.length()) {
        lcd.setFont(&fonts::lgfxJapanGothic_16);
        lcd.setTextColor(COL_LABEL);
        lcd.drawString(fitEllipsis(ar, 224), 8, two ? 81 : 66 + dy);
      }
    }
    if (setTopC == TOPC_CLOCK) return; // step135: 上の真ん中は時計(updatePlayerScreen が 1分ごとに描く)
    clTopBg(72, 84);                   // step66: 曲番号(サイバーは「TRK 03/19」を赤紫で)
    lcd.setFont(curStyle == STY_CYBER ? (const lgfx::IFont*)&fonts::Font2 : (const lgfx::IFont*)&fonts::lgfxJapanGothic_16);
    if (ok && lcd.textWidth(buf) > 84) snprintf(buf, sizeof(buf), "%d/%u", pos + 1, (unsigned)order.size());
    lcd.setTextDatum(middle_center);
    lcd.setTextColor(curStyle == STY_CLASSIC ? COL_LABEL : curStyle == STY_CYBER ? COL_ACC : hdrText());
    lcd.drawString(buf, 114, clTopMid());
    return;
  }
  if (curStyle == STY_BIG) {           // step31: 曲名は 24px で 2行まで、曲番号は見出しの左
    lcd.fillRect(0, 32, 240, 60, COL_BG);
    lcd.setFont(&fonts::lgfxJapanGothic_24);
    lcd.setTextDatum(top_left);
    lcd.setTextColor(ok ? COL_TEXT : COL_ERR);
    int cut = fitBytes(name, 224);
    lcd.drawString(name.substring(0, cut), 8, 36);
    if (cut < (int)name.length()) {
      lcd.setClipRect(8, 64, 224, 26);
      lcd.drawString(fitEllipsis(name.substring(cut), 224), 8, 64);   // step45: 入りきらなければ「…」
      lcd.clearClipRect();
    }
    headerBg(0, 140);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextDatum(middle_left);
    lcd.setTextColor(hdrText());
    lcd.drawString(buf, 8, 14);
    return;
  }
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(top_left);
  lcd.setTextColor(ok ? COL_TEXT : COL_ERR, COL_BG);
  lcd.setTextPadding(240 - 8);             // 画面の右端(x=240)まで消す。前の長い曲名を残さないため
  lcd.drawString(fitEllipsis(name, 224), 8, Y_TITLE + 16);   // step45: 長い名前は字の切れ目で切って「…」(今までは右端で字の途中から切れていた)
  if (curStyle == STY_CYBER) {             // step31: 「TRK 03/42」を左に赤紫で
    lcd.setFont(&fonts::Font2);
    lcd.setTextColor(COL_ACC, COL_BG);
    lcd.setTextPadding(84);
    if (lcd.textWidth(buf) > 84) {         // step49: 「TRK 1999/2000」は入らないので、「1999/2000」だけにする
      snprintf(buf, sizeof(buf), "%d/%u", pos + 1, (unsigned)order.size());
    }
    lcd.drawString(buf, 8, Y_TITLE - 4);
    lcd.setTextPadding(0);
    return;
  }
  lcd.setTextDatum(top_right);
  lcd.setTextColor(COL_LABEL, COL_BG);
  // step19: 80 → 60(左の SHUF・速さ・高さの欄を広げた)
  // step49: 「1999/2000」は 16px の字だと 60 より広く、消す幅からはみ出した左端の字が残って「22000」のように見えた。
  //         左は SHUF などの欄なので広げられない。入らないときは 12px の字にする(欄は 60 のまま。先に欄を消す)
  lcd.fillRect(232 - 60, Y_TITLE - 4, 60, 16, COL_BG);
  if (lcd.textWidth(buf) > 60) lcd.setFont(&fonts::lgfxJapanGothic_12);
  lcd.setTextPadding(60);
  lcd.drawString(buf, 232, Y_TITLE - 4 + (lcd.fontHeight() < 16 ? 2 : 0));
  lcd.setTextPadding(0);
}

// シャッフル・リピートの状態(「曲名」の右)
// step17: 速さ(×100)を「1.25」のような文字にする
String speedText(int sp) {
  char b[8];
  if (sp % 10 == 0) snprintf(b, sizeof(b), "%d.%d", sp / 100, (sp / 10) % 10);
  else              snprintf(b, sizeof(b), "%d.%02d", sp / 100, sp % 100);
  return String(b);
}

// step19: 高さを「+3」「-2」「0」のような文字にする
String pitchText(int pt) {
  if (pt > 0) return "+" + String(pt);
  return String(pt);
}

// step17: 速さも出す(1.0倍以外のとき)。入りきるよう SHUFFLE は SHUF にした
// step19: 高さも出す(0 以外のとき「P+3」)。曲番号の欄を少し狭くして場所を空け、それでも入らなければ短く書く
const int MODES_W = 124;
// step30: シャッフル・リピートはアイコンで出すので、文字は速さ・高さ・EQ だけ
String modesText(bool shortForm) {
  String s;
  if (abSet) s += abOn ? "A-B " : "A- ";   // step171
  if (playSpeed != 100) s += "x" + speedText(playSpeed) + " ";
  if (pitchSemi != 0) s += "P" + pitchText(pitchSemi) + " ";
  if (!eqIsFlat()) s += "EQ";          // step21
  s.trim();
  return s;
}

void drawModes() {
  if (curStyle == STY_BIG) {           // step31: 大きい字は見出しにアイコンだけ
    headerBg(146, 48);
    int x = 150;
    if (shuffleOn) { drawIconT(IC_SHUFFLE, x, 6, hdrText()); x += 20; }
    if (repeatMode != REP_OFF) drawIconT(repeatMode == REP_ONE ? IC_REPEAT1 : IC_REPEAT, x, 6, hdrText());
    lcd.fillRect(8, clRowY(), 16, 16, COL_BG);   // step158: 見出しには入らないので、バーの下の左(音量の行)
    if (favNow == 1) drawIcon(IC_HEART, 8, clRowY(), COL_ERR, COL_BG);
    return;
  }
  // サイバーは「TRK 03/42」の右から、ほかは「曲名」の右から
  // step64: クラシックはバーの下の左
  const int x0 = clLook() ? 8 : curStyle == STY_CYBER ? 96 : 48, w0 = clLook() ? 140 : curStyle == STY_CYBER ? 136 : MODES_W, y = clLook() ? clRowY() : Y_TITLE - 4;
  lcd.fillRect(x0, y, w0, 16, COL_BG);
  int x = x0;
  if (shuffleOn) { drawIcon(IC_SHUFFLE, x, y, COL_LINK, COL_BG); x += 18; }   // step30
  if (repeatMode != REP_OFF) {
    drawIcon(repeatMode == REP_ONE ? IC_REPEAT1 : IC_REPEAT, x, y, COL_LINK, COL_BG);
    x += 18;
  }
  if (favNow == 1) { drawIcon(IC_HEART, x, y, COL_ERR, COL_BG); x += 18; }   // step158
  String s = modesText(false);
  if (s.length() == 0) return;
  lcd.setFont(&fonts::Font2);
  lcd.setTextDatum(top_left);
  lcd.setTextColor(COL_LINK, COL_BG);
  lcd.setClipRect(x, y, x0 + w0 - x, 16);   // 入りきらなければ右で切る
  lcd.drawString(s, x + 2, y);
  lcd.clearClipRect();
}

// 再生状態と出力先。有線のときはBTの接続状態に関係なく再生できる
// step30: 「[▶] 再生中 [BT]」「[‖] 一時停止 [ヘッドホン]」「[砂時計] 接続待ち [BT]」(アイコン + 字 + 出力のアイコン)
// step31: サイバーは字を「PLAY」「PAUSE」「WAIT」(等幅の太字)に
void drawState(int mode, bool connected, bool isPaused) {
  int y = yState();
  if (!clLook()) lcd.fillRect(8, y, 140, 18, COL_BG);
  uint16_t c;
  int ic;
  const char* t;
  bool cy = curStyle == STY_CYBER;
  if (mode == OUT_BT && !connected) { c = COL_WARN;    ic = IC_WAIT;  t = cy ? "WAIT" : "接続待ち"; }
  else if (isPaused)                { c = COL_CAUTION; ic = IC_PAUSE; t = cy ? "PAUSE" : "一時停止"; }
  else                              { c = COL_OK;      ic = IC_PLAY;  t = cy ? "PLAY" : "再生中"; }
  if (clLook()) {                      // step64: 一番上の左にアイコンだけ
    clTopBg(0, 72);                    // step66: 全スタイル。地の上に透明で描く
    int iy = clTopMid() - 8;
    if (cy && !holdOn) {               // サイバーは「PLAY」などの字を残す(ロック中はアイコンだけ)
      lcd.setFont(&fonts::Font2);
      lcd.setTextDatum(middle_left);
      lcd.setTextColor(c);
      lcd.drawString(t, 8, clTopMid());
      drawIconT(mode == OUT_BT ? IC_BT : IC_WIRED, 12 + lcd.textWidth(t), iy, c);
      return;
    }
    drawIconT(ic, 8, iy, c);
    drawIconT(mode == OUT_BT ? IC_BT : IC_WIRED, 28, iy, c);
    if (holdOn) drawIconT(IC_LOCK, 48, iy, COL_WARN);
    return;
  }
  drawIcon(ic, 8, y, c, COL_BG);
  lcd.setFont(cy ? (const lgfx::IFont*)&fonts::FreeMonoBold9pt7b : (const lgfx::IFont*)&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(cy ? middle_left : top_left);
  lcd.setTextColor(c, COL_BG);
  lcd.drawString(t, 28, cy ? y + 8 : y);
  int xo = 28 + lcd.textWidth(t) + 6;
  drawIcon(mode == OUT_BT ? IC_BT : IC_WIRED, xo, y, c, COL_BG);
  if (holdOn) drawIcon(IC_LOCK, xo + 20, y, COL_WARN, COL_BG);   // step48: ボタンのロック中
}

// step30: 「[スピーカー] 35%」
void drawVolume(int vol) {
  char buf[16];
  snprintf(buf, sizeof(buf), "%d%%", vol * 100 / VOL_MAX);
  int y = clLook() ? clRowY() : yState();   // step64: バーの下の右。step66: 全スタイル
  lcd.fillRect(150, y, 82, 18, COL_BG);
  bool cy = curStyle == STY_CYBER;
  lcd.setFont(cy ? (const lgfx::IFont*)&fonts::FreeMonoBold9pt7b : (const lgfx::IFont*)&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(cy ? middle_right : top_right);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(buf, 232, cy ? y + 8 : y);
  drawIcon(IC_SPEAKER, 232 - lcd.textWidth(buf) - 20, y, COL_TEXT, COL_BG);
}

// step31: サイバーの時間は、影を付けるため一度スプライト(PSRAM)に描いてから出す(ちらつかないように)
LGFX_Sprite* timeSpr = nullptr;
const int TIME_SPR_W = 160, TIME_SPR_H = 52;

void drawTime(uint32_t sec, uint32_t totalSec) {
  char buf[16];
  char total[20];
  if (curStyle == STY_CYBER) {
    snprintf(buf, sizeof(buf), "%02lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
    if (!timeSpr) {
      timeSpr = new LGFX_Sprite(&lcd);
      timeSpr->setPsram(true);
      timeSpr->setColorDepth(16);
      if (!timeSpr->createSprite(TIME_SPR_W, TIME_SPR_H)) { delete timeSpr; timeSpr = nullptr; }
    }
    if (timeSpr) {
      timeSpr->fillSprite(COL_BG);
      timeSpr->setFont(&fonts::Font7);
      timeSpr->setTextDatum(top_left);
      timeSpr->setTextColor(mix565(COL_BG, COL_ACC, 90));   // 影(右下に 2点ずらす)
      timeSpr->drawString(buf, 2, 3);
      timeSpr->setTextColor(COL_ACC);
      timeSpr->drawString(buf, 0, 1);
      timeSpr->pushSprite(8, Y_TIME - 1);
    } else {                                  // PSRAM が取れなければ影なし
      lcd.setFont(&fonts::Font7);
      lcd.setTextDatum(top_left);
      lcd.setTextColor(COL_ACC, COL_BG);
      lcd.setTextPadding(150);
      lcd.drawString(buf, 8, Y_TIME);
    }
    snprintf(total, sizeof(total), "/%02lu:%02lu", (unsigned long)(totalSec / 60), (unsigned long)(totalSec % 60));
    lcd.setFont(&fonts::Font2);
  } else {
    formatTime(buf, sizeof(buf), sec);
    lcd.setFont(&fonts::Font7);            // 7セグ風の数字(高さ48px)
    lcd.setTextDatum(top_left);
    lcd.setTextColor(COL_TEXT, COL_BG);
    lcd.setTextPadding(150);
    lcd.drawString(buf, 8, curStyle == STY_BIG ? 120 : Y_TIME);   // step66: 大きい字はバーを上げたので時間も上へ
    formatTime(buf, sizeof(buf), totalSec);   // step65: 「残り」をやめて曲の長さに戻した
    snprintf(total, sizeof(total), "/ %s", buf);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
  }
  lcd.setTextDatum(bottom_right);
  lcd.setTextColor(COL_LABEL, COL_BG);
  lcd.setTextPadding(70);
  lcd.drawString(total, 232, (curStyle == STY_BIG ? 120 : Y_TIME) + 48);
  lcd.setTextPadding(0);
}

void drawBarBase(uint32_t pos, uint32_t total) {
  if (curStyle == STY_CLASSIC) {       // step64: 細いバーと丸い印(動いたときだけ前の印を消す)
    int bw = total ? (int)((uint64_t)pos * CL_BAR_W / total) : 0;
    if (bw > CL_BAR_W) bw = CL_BAR_W;
    int tx = CL_BAR_X + bw, cy = CL_BAR_Y + CL_BAR_H / 2;
    if (clThumb >= 0 && clThumb != tx) lcd.fillRect(clThumb - CL_THUMB_R - 1, cy - CL_THUMB_R - 1, CL_THUMB_R * 2 + 3, CL_THUMB_R * 2 + 3, COL_BG);
    lcd.fillRect(CL_BAR_X, CL_BAR_Y, bw, CL_BAR_H, COL_BAR);
    lcd.fillRect(CL_BAR_X + bw, CL_BAR_Y, CL_BAR_W - bw, CL_BAR_H, COL_BARBG);
    lcd.fillCircle(tx, cy, CL_THUMB_R, COL_TEXT);
    clThumb = tx;
    return;
  }
  if (curStyle == STY_CYBER) {         // step31: 25 に区切った目盛り
    int n = total ? (int)((uint64_t)pos * CY_SEGS / total) : 0;
    if (n > CY_SEGS) n = CY_SEGS;
    for (int k = 0; k < CY_SEGS; k++)
      lcd.fillRect(CY_BAR_X + k * CY_SEG_W, Y_BAR, CY_SEG_W - 2, CY_BAR_H, k < n ? COL_BAR : COL_BARBG);
    return;
  }
  int w = total ? (int)((uint64_t)pos * BAR_W / total) : 0;
  if (w > BAR_W) w = BAR_W;              // MP3の長さは推定なので、超えても右端で止める
  if (curStyle == STY_GLASS) {         // step31: 丸い溝の中に光る棒(1行ずつ、進んだ所と残りを一度に描く)
    const int r = BAR_H / 2, h1 = BAR_H / 2;
    uint16_t top = mix565(COL_BAR, 0xFFFF, 100), mid = mix565(COL_BAR, 0xFFFF, 40), low = mix565(COL_BAR, 0x0000, 60);   // step32: 150・60 → 100・40
    for (int j = 0; j < BAR_H; j++) {
      int in = roundInset(j, BAR_H, r);
      uint16_t c = j < h1 ? mix565(top, mid, j * 256 / h1) : mix565(low, COL_BAR, (j - h1) * 256 / (BAR_H - h1));
      uint16_t t = mix565(mix565(COL_BARBG, 0x0000, 120), COL_BARBG, j * 256 / BAR_H);   // 溝は上が暗い
      int x0 = BAR_X + in, x1 = BAR_X + BAR_W - in;     // この行の左右の端
      int xf = constrain(BAR_X + w, x0, x1);
      if (xf > x0) lcd.drawFastHLine(x0, Y_BAR + j, xf - x0, c);
      if (x1 > xf) lcd.drawFastHLine(xf, Y_BAR + j, x1 - xf, t);
    }
    return;
  }
  const int yb = curStyle == STY_BIG ? 174 + LCD_DY : Y_BAR;   // step136: LCD_DY 下げる。step66: 大きい字は下に状態の段を空ける
  lcd.fillRect(BAR_X, yb, w, BAR_H, COL_BAR);
  lcd.fillRect(BAR_X + w, yb, BAR_W - w, BAR_H, COL_BARBG);
}

// step171: 進行バーと、区間リピートの A・B の印
int abBarY(int& h) {
  if (curStyle == STY_CLASSIC) { h = CL_BAR_H + 4; return CL_BAR_Y - 2; }
  h = curStyle == STY_CYBER ? CY_BAR_H : BAR_H;
  return curStyle == STY_BIG ? 174 + LCD_DY : Y_BAR;
}
void drawBar(uint32_t pos, uint32_t total) {
  static uint32_t shown = 0;
  int h, y = abBarY(h);
  if (shown != abVer) {                // 印が変わった: 前の印を消してから
    shown = abVer;
    lcd.fillRect(BAR_X, y, BAR_W, h, COL_BG);
  }
  drawBarBase(pos, total);
  if (!abSet || total == 0) return;
  for (int k = 0; k < (abOn ? 2 : 1); k++) {
    uint32_t v = k ? abB : abA;
    if (v > total) v = total;
    lcd.fillRect(BAR_X + (int)((uint64_t)v * (BAR_W - 3) / total), y, 3, h, COL_WARN);
  }
}

void drawInfo(size_t filled, uint32_t under) {
  char buf[48];
  snprintf(buf, sizeof(buf), "buf %3u%%  underrun %lu",
           (unsigned)(filled * 100 / audioBufBytes), (unsigned long)under);
  lcd.setFont(&fonts::Font2);
  lcd.setTextDatum(top_left);
  lcd.setTextColor(COL_LABEL, COL_BG);
  lcd.setTextPadding(224);
  lcd.drawString(buf, 8, Y_INFO);
  lcd.setTextPadding(0);
}

// 致命的なエラー: シリアルと液晶に出して停止
void fatal(const char* msg) {
  Serial.println(msg);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(top_left);
  lcd.setTextColor(COL_ERR, COL_BG);
  lcd.fillRect(0, Y_STATE, 240, LCD_H - Y_STATE, COL_BG);
  lcd.setCursor(8, Y_STATE);
  lcd.setTextWrap(true);
  lcd.print(msg);                        // 長い文は折り返す
  // step42: 止まったままにしない。電源ボタンの長押しか、しばらくたったら電源を切る。
  //   今までは while(true) で止まるだけで、電源を保持したまま(GPIO12 = HIGH)画面もついたままになり、
  //   スライドスイッチでしか切れなかった。
  //   ここに来るのは setup の途中(読み込みタスクを作る前)だけ。再生状態は保存しない(まだ読んでいないので、保存すると前の続きが消える)
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.setCursor(8, lcd.getCursorY() + 28);
  lcd.print("電源ボタンの長押しで切れます");
  lcd.setCursor(8, lcd.getCursorY() + 20);
  lcd.print("3分たつと自動で切れます");
  uint32_t t0 = millis(), downAt = 0;
  bool released = digitalRead(POWER_BTN) == LOW;   // 電源を入れたときのボタンを離すまでは、押したことにしない
  bool down = false, dimmed = false;
  for (;;) {
    uint32_t now = millis();
    if (digitalRead(POWER_BTN) == LOW) {
      released = true;
      down = false;
    } else if (released) {
      if (!down) { down = true; downAt = now; }
      else if (now - downAt >= POWER_OFF_MS) break;
    }
    if (now - t0 >= FATAL_OFF_MS) break;
    if (!dimmed && now - t0 >= FATAL_DIM_MS) {
      dimmed = true;
      lcd.setBrightness(BL_DIM);
    }
    delay(20);
  }
  Serial.println("電源を切ります(エラーで止まっていた)");
  setLeds(0);
  lcd.setBrightness(BL_LEVELS[BL_LEVEL_DEF]);
  lcd.fillRect(0, Y_STATE, 240, LCD_H - Y_STATE, COL_BG);
  lcd.setTextDatum(middle_center);
  lcd.drawString("電源を切ります", 120, 130);
  SD.end();
  delay(1000);
  lcd.setBrightness(0);
  digitalWrite(POWER_HOLD, LOW);       // ここで電源が止まる
  delay(5000);                         // En にコンデンサーを付けたときは、切れるまで2秒ほどかかる
  goDeepSleep();                       // まだ動いている = USB から給電されている。眠る(ボタンで起きたら最初からやり直す)
  while (true) delay(1000);            // ここには来ない
}

// 画面の真ん中に短いお知らせを出す(少し待ってから戻る)
void showToast(const char* msg) {
  if (toastAnim(msg)) return;          // step129: 真ん中から広がって出る(動きなしなら今まで通り)
  paintBox(16, 96, 208, 48, true);     // step31: スタイルの箱
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_HTEXT);
  lcd.drawString(msg, 120, 120);
  delay(1200);
}

// ---------------- 電池・電源 ----------------

// 電池の電圧(mV)を読む。何回か読んで平均する。
// ※ESP32はADCを使うとGPIO39(戻るボタン)の入力が一瞬(約80ns)LOWになることがある(チップの既知の問題)。
//   ボタンはチャタリング除去で30ms続かないと押したことにしないので、影響はない
uint32_t readBatteryMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 64; i++) sum += analogReadMilliVolts(BAT_ADC);
  return (uint32_t)(sum / 64.0f * BAT_DIVIDER * BAT_CAL);
}

bool batteryPresent() {
  return batMv >= BAT_NONE_MV;
}

// step134: USB の 5V を読む(setup と updateBattery から 1秒ごと)
void readUsb() {
  if (!USB_SENSE) return;
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(USB_ADC);
  usbMv = (uint32_t)(sum / 16.0f * USB_DIVIDER);
  bool was = usbOn;
  if (usbOn ? usbMv < USB_OFF_MV : usbMv >= USB_ON_MV) usbOn = !usbOn;
  if (usbOn != was) Serial.printf("USB: %s(VBUS %lumV)\n", usbOn ? "つながった" : "外れた", (unsigned long)usbMv);
}

// 電圧から残量(%)のおおよそ。step147: 12-27 の電池の記録(BT で再生・画面消灯、10時間25分)の
// 「ならし」の電圧と、終わりまでの残り時間の割合で決めた。3650mV より下は急に下がる
int batteryPercent(uint32_t mv) {
  static const uint16_t MV[]  = { 3300, 3400, 3500, 3600, 3650, 3665, 3700, 3750, 3800, 3850, 3900, 3950, 4000, 4050, 4100, 4150 };
  static const uint8_t  PCT[] = {    0,    1,    3,    5,    7,   10,   19,   33,   51,   61,   70,   81,   86,   92,   98,  100 };
  const int n = sizeof(MV) / sizeof(MV[0]);
  if (mv <= MV[0]) return 0;
  if (mv >= MV[n - 1]) return 100;
  int i = 1;
  while (mv > MV[i]) i++;
  return PCT[i - 1] + (int)(mv - MV[i - 1]) * (PCT[i] - PCT[i - 1]) / (MV[i] - MV[i - 1]);
}

// step139: 画面に出す充電の様子と %(chgtest の間はその値)
int chgState() { return chgTest >= 0 ? chgTest : batteryPresent() ? chgReal : CHG_BAT; }
int batShown() {
  int p = constrain(chgTest >= 0 ? chgTestPct : batPct, 0, 100);
  if (chgState() == CHG_FULL) return 100;
  if (chgState() == CHG_ON) return min(p, 99);   // 充電が終わるまで 100% にしない
  return p;
}
// 「74%」か、充電中なら「約74%」
void batPctText(char* b, size_t n) { snprintf(b, n, "%s%d%%", chgState() == CHG_ON ? "約" : "", batShown()); }

// 稲妻。まわり 1点を地の色で抜いて、下の絵と離す
void drawBolt(int x, int y, uint16_t col, uint16_t bg) {
  for (int j = -1; j <= bs::BOLT_H; j++)
    for (int i = -1; i <= bs::BOLT_W; i++) {
      int k = bs::bolt(i, j);
      if (k) lcd.drawPixel(x + i, y + j, k == 1 ? col : bg);
    }
}

// 色のテーマの形の電池を、右の端 xr・縦の真ん中 cy に描く。左の端の x を返す
int drawBatShape(int xr, int cy, int pct, bool blocks, uint16_t col, bool bolt, uint16_t boltCol, uint16_t bg) {
  int t = constrain((int)(TH - THEMES), 0, bs::COUNT - 1);
  int w = bs::BODY_W[t], h = bs::BODY_H[t], x0 = xr - w - bs::NUB_W[t], y0 = cy - h / 2;
  uint16_t hi = mix565(col, 0xFFFF, 80), lo = mix565(col, 0x0000, 72);
  lcd.startWrite();
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w + bs::NUB_W[t]; x++) {
      int k = bs::pix(t, x, y, pct, blocks ? 1 : 0);
      if (k == bs::EDGE) lcd.drawPixel(x0 + x, y0 + y, col);
      else if (k == bs::FILL) lcd.drawPixel(x0 + x, y0 + y, t != 6 ? col : y < h / 2 ? hi : lo);   // ガラスはつや
    }
  if (bolt) drawBolt(x0 + (w - bs::BOLT_W) / 2, y0 + (h - bs::BOLT_H) / 2, boltCol, bg);
  lcd.endWrite();
  return x0;
}

// 再生画面の右上に残量を出す
// step30: 電池の形で出す(中の長さが残量)。step139: 形は色のテーマごと、充電中は稲妻を重ねて左に「約74%」
void drawBattery() {
  if (clLook()) {                      // step64: 見出しの地なし。step65: 表示を 4種類から選ぶ
    clTopBg(156, 84);
    int st = chgState();
    if (!batteryPresent() && chgTest < 0) { drawIconT(IC_USB, 214, clTopMid() - 8, clTopText()); return; }
    uint16_t bg = clHdr() ? COL_HEADER : COL_BG, warn = clHdr() ? COL_HWARN : COL_WARN;
    uint16_t okc = clHdr() && TH->mono ? RGB565(0x00, 0x80, 0x00) : COL_OK;   // 白い見出しでは濃い緑
    int pct = batShown();
    uint16_t col = st == CHG_FULL ? okc : chgTest < 0 && batMv < BAT_WARN_MV ? COL_ERR : pct <= 20 ? warn : clTopText();
    char b[20];
    if (setBatV == BV_PCT || setBatV == BV_MV) {
      if (setBatV == BV_PCT) batPctText(b, sizeof(b));
      else snprintf(b, sizeof(b), "%lumV(%d%%)", (unsigned long)batMv, pct);
      lcd.setFont(setBatV == BV_PCT ? (const lgfx::IFont*)&fonts::lgfxJapanGothic_16 : (const lgfx::IFont*)&fonts::Font2);
      bool ic = st == CHG_ON || st == CHG_USB;
      if (ic && 236 - lcd.textWidth(b) - 18 < 156) snprintf(b, sizeof(b), "%lumV", (unsigned long)batMv);   // 印が入らなければ % を外す
      lcd.setTextDatum(middle_right);
      lcd.setTextColor(col);
      lcd.drawString(b, 236, clTopMid());
      int x = 236 - lcd.textWidth(b);
      if (st == CHG_ON) drawBolt(x - 13, clTopMid() - 5, warn, bg);
      else if (st == CHG_USB) drawIconT(IC_USB, x - 18, clTopMid() - 8, clTopText());
      return;
    }
    int x = drawBatShape(236, clTopMid(), pct, setBatV == BV_BLOCK, col, st == CHG_ON, warn, bg);
    if (st == CHG_ON) {
      batPctText(b, sizeof(b));
      lcd.setFont(&fonts::lgfxJapanGothic_16);
      lcd.setTextDatum(middle_right);
      lcd.setTextColor(clTopText());
      lcd.drawString(b, x - 3, clTopMid());
    } else if (st == CHG_USB) drawIconT(IC_USB, x - 18, clTopMid() - 8, clTopText());
    return;
  }
  // step31: サイバーは線より上(y=4)に、地はスタイルに合わせて塗り直す
  const int x = 210, y = curStyle == STY_CYBER ? 4 : Y_HEADER + 8, w = 22, h = 12;   // 本体(右に 2x6 の出っ張り)
  headerBg(x - 4, 240 - (x - 4));
  if (!batteryPresent()) {
    drawIconT(IC_USB, x + 4, y - 2, hdrText());
    return;
  }
  uint16_t col = hdrText();
  if (batMv < BAT_WARN_MV) col = COL_ERR;
  else if (batPct <= 20) col = COL_HWARN;
  lcd.drawRect(x, y, w, h, col);
  lcd.fillRect(x + w, y + 3, 2, h - 6, col);
  int fw = (w - 4) * constrain(batPct, 0, 100) / 100;
  if (batPct > 0 && fw == 0) fw = 1;                    // 少しでも残っていれば1点は出す
  lcd.fillRect(x + 2, y + 2, fw, h - 4, col);
}

// 眠る(USBから給電されていて電源が切れないとき)。電源ボタンかメニューボタンで起きる(起きたら最初から起動し直す)
void goDeepSleep() {
  Serial.println("眠ります。電源ボタンかメニューボタンで起きます");
  lcd.setBrightness(0);
  lcd.sleep();
  // 眠っている間もバックライトを消しておく
  gpio_config_t io = {};
  io.pin_bit_mask = 1ULL << LCD_BL;
  io.mode = GPIO_MODE_OUTPUT;
  gpio_config(&io);
  gpio_set_level((gpio_num_t)LCD_BL, 0);
  gpio_hold_en((gpio_num_t)LCD_BL);
  gpio_deep_sleep_hold_en();
  // 押したままだとすぐ起きてしまうので、離すまで待つ
  while (digitalRead(BTN_MENU) == LOW || digitalRead(POWER_BTN) == HIGH) delay(10);
  delay(50);
  rtc_gpio_pullup_en((gpio_num_t)BTN_MENU);
  rtc_gpio_pulldown_dis((gpio_num_t)BTN_MENU);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BTN_MENU, 0);                       // メニューボタン(押すとLOW)
  esp_sleep_enable_ext1_wakeup(1ULL << POWER_BTN, ESP_EXT1_WAKEUP_ANY_HIGH);    // 電源ボタン(押すとHIGH)
  esp_deep_sleep_start();
}

// ---------------- 続きから再生 ----------------

// 今の再生状態を NVS(ESP32の中のフラッシュ)に保存する(電源を切る前に loop から呼ぶ)
void saveResume() {
  String track, anchor;
  xSemaphoreTake(queueLock, portMAX_DELAY);
  int idx = curIdx;
  if (idx >= 0 && idx < queue.size()) {
    track = queueFull(idx);
    if (queue.kind(idx) == K_NEXTED && nxAnchor >= 0) anchor = queueFull(nxAnchor);   // step170
  }
  xSemaphoreGive(queueLock);
  histFlush(true);                     // step160: まだ書いていない「聞いた曲」
  stCommit();                          // step173: まだ書いていない「聴いた時間」
  stFlush(true);
  // 聞いていた所が少し前から鳴るよう、2秒戻しておく
  uint32_t played = playedBytes;
  uint32_t pos = (track.length() > 0 && played > 2 * BYTES_PER_SEC) ? played - 2 * BYTES_PER_SEC : 0;

  Preferences pref;
  if (!pref.begin("resume", false)) {
    Serial.println("再生状態を保存できませんでした");
    return;
  }
  pref.putUChar("kind", srcKind);
  pref.putString("src", srcPath);
  pref.putString("track", track);
  if (anchor.length()) pref.putString("nxa", anchor);   // step170: 割り込ませた曲の途中。元のリストのこの曲の後へ戻る
  else if (pref.isKey("nxa")) pref.remove("nxa");
  pref.putULong("pos", pos);
  pref.putBool("shuf", shuffleOn);
  pref.putUChar("rep", repeatMode);
  pref.putUChar("vol", volume);
  pref.putUChar("out", outputMode);
  pref.putUChar("spd", playSpeed);     // step17
  pref.putChar("pit", pitchSemi);      // step19
  pref.putUChar("eqp", eqPreset);      // step21: プリセット
  pref.putBytes("eqc", eqCustom, sizeof(eqCustom));   // step21: カスタムの値
  pref.end();
  Serial.printf("保存: %s %s / %s %lu秒\n", srcKind == SRC_M3U ? "プレイリスト" : "フォルダ", srcPath.c_str(),
                track.c_str(), (unsigned long)(pos / BYTES_PER_SEC));
}

// 保存しておいた状態から再生キューを作る(setup から、BTを起動する前に呼ぶ)。
// 保存が無い・リストが読めないときは false(今まで通りルートの曲にする)
bool loadResume() {
  Preferences pref;
  if (!pref.begin("resume", true)) return false;   // まだ一度も保存していない
  // step62: 初期化で続きの場所(src)だけ消しても、音量・EQ などは戻す。前はここで帰っていて、初期値になっていた
  bool     hasSrc = pref.isKey("src");
  int      kind  = pref.getUChar("kind", SRC_FOLDER);
  String   src   = pref.getString("src", "/");
  String   track = pref.getString("track", "");
  String   nxa   = pref.isKey("nxa") ? pref.getString("nxa", "") : String();   // step170
  uint32_t pos   = pref.getULong("pos", 0);
  bool     shuf  = pref.getBool("shuf", false);
  int      rep   = pref.getUChar("rep", START_REPEAT);
  int      vol   = pref.getUChar("vol", VOL_START);
  int      out   = pref.getUChar("out", START_OUTPUT);
  int      spd   = pref.getUChar("spd", 100);   // step17
  int      pit   = pref.getChar("pit", 0);      // step19
  int      eqp   = pref.getUChar("eqp", 0);     // step21
  int8_t   eqc[eq::BANDS] = { 0, 0, 0, 0, 0 };
  if (pref.getBytesLength("eqc") == sizeof(eqc)) pref.getBytes("eqc", eqc, sizeof(eqc));
  pref.end();
  pitchSemi = constrain(pit, PITCH_MIN, PITCH_MAX);
  for (int k = 0; k < eq::BANDS; k++) eqCustom[k] = constrain(eqc[k], -eq::GAIN_MAX, eq::GAIN_MAX);
  eqPreset = eqp < EQ_PRESET_COUNT ? eqp : 0;
  eqApply(eqPreset == EQ_CUSTOM ? eqCustom : EQ_PRESETS[eqPreset]);

  // 設定はリストが読めなくても戻す
  playSpeed = 100;
  for (int i = 0; i < SPEED_COUNT; i++) if (SPEEDS[i] == spd) playSpeed = spd;   // 知らない値なら 1.0倍
  shuffleOn  = shuf;
  repeatMode = constrain(rep, 0, 2);
  volume     = constrain(vol, 0, VOL_RESUME_MAX);
  outputMode = (out == OUT_WIRED) ? OUT_WIRED : OUT_BT;
  if (!hasSrc) return false;           // step62: 続きの場所が無い(設定だけ戻して、ルートの曲にする)

  bool cut = false;
  if (kind == SRC_M3U) {
    loadM3u(src, queue, cut);
    queueBase = "/";
  } else {
    const char* dirs[] = { src.c_str() };
    cut = collectEntries(dirs, 1, 1 << K_AUDIO, false, queue);
    queueBase = src;
  }
  int idx = -1;
  const String& want = nxa.length() ? nxa : track;   // step170: 割り込ませた曲の途中なら、先に元の曲を探す
  for (int i = 0; i < queue.size(); i++) {
    if (queue.kind(i) == K_AUDIO && want == queueBase + queue.name(i)) { idx = i; break; }
  }
  buildOrder(idx);
  if (order.empty()) {
    Serial.printf("続きのリスト %s が読めないので、ルートの曲にします\n", src.c_str());
    queue.release();
    return false;
  }
  srcKind = kind;
  srcPath = src;
  if (nxa.length()) {                  // step170: 割り込ませた曲を、元の曲の後に入れ直す
    nxAnchor = idx;
    if (track.length() > 1 && SD.exists(track)) {
      queue.add(K_NEXTED, track.c_str());
      int at = findPos(idx) + 1;
      idx = queue.size() - 1;
      order.insert(order.begin() + at, (uint16_t)idx);
      nxAny = true;
      Serial.printf("続きから: 割り込ませた曲。終わったら %s の次へ\n", nxa.c_str());
    } else {
      pos = 0;                         // 割り込ませた曲が無い: 元の曲の頭から
      track = nxa;
    }
  }
  resumeStartPos = max(findPos(idx), 0);
  if (idx >= 0) {
    resumeIdx   = idx;
    resumeBytes = pos;
  }
  if (RESUME_PAUSED) paused = true;
  Serial.printf("続きから: %s %u 曲%s / %s %lu秒\n", src.c_str(), (unsigned)order.size(), cut ? "(一部)" : "",
                idx >= 0 ? track.c_str() : "(曲が無いので最初から)", (unsigned long)(pos / BYTES_PER_SEC));
  return true;
}

// ---------------- 設定(step23) ----------------

const int BL_COUNT   = sizeof(BL_LEVELS) / sizeof(BL_LEVELS[0]);
const int DIM_COUNT  = sizeof(DIM_SECS) / sizeof(DIM_SECS[0]);
const int OFF_COUNT  = sizeof(OFF_SECS) / sizeof(OFF_SECS[0]);
const int AUTO_COUNT = sizeof(AUTO_MINS) / sizeof(AUTO_MINS[0]);

uint8_t  blNormal()   { return BL_LEVELS[setBl]; }
uint8_t  blDim()      { return min(BL_DIM, blNormal()); }
uint32_t dimSec()     { return DIM_SECS[setDim]; }
uint32_t offSec()     { return OFF_SECS[setOff]; }
// step78: USB 給電か。今のブレッドボードは USB を見る線が無いので「電池がつながっていない = USB」で決める
//   (電池と USB を両方つないでいるときは分からず、電池のときの時間になる)。step134: 新しい基板では GPIO39(VBUS の分圧)を読む
// step134: 新しい基板は GPIO39(電池はいつもつながっているので「電池が読めない」では分からない)
bool usbPowered()     { return USB_SENSE ? usbOn : !batteryPresent(); }
// step78: 今の給電に合わせた時間(画面の明るさを決めるのに使う)
uint32_t dimSecNow()  { return usbPowered() && setDimU > 0 ? DIM_SECS[setDimU - 1] : dimSec(); }
uint32_t offSecNow()  { return usbPowered() && setOffU > 0 ? OFF_SECS[setOffU - 1] : offSec(); }
String secOrNever(uint32_t s) { return s == 0 ? String("しない") : String(s) + "秒"; }
uint32_t autoOffMin() { return AUTO_MINS[setAuto]; }
const int SEEK_S_COUNT = sizeof(SEEK_S_SECS) / sizeof(SEEK_S_SECS[0]);   // step27
const int SEEK_L_COUNT = sizeof(SEEK_L_SECS) / sizeof(SEEK_L_SECS[0]);
int seekShortSec() { return SEEK_S_SECS[setSkS]; }
int seekLongSec()  { return SEEK_L_SECS[setSkL]; }
// 「10秒」「1分」(1分より長いのは分で)
String seekText(int sec) { return sec >= 60 && sec % 60 == 0 ? String(sec / 60) + "分" : String(sec) + "秒"; }

// step27: 設定の値を指す(i は SET_BL〜SET_SKL)
int* setVar(int i) {
  switch (i) {
    case SET_BL:  return &setBl;
    case SET_THEME: return &setTheme;  // step28
    case SET_STYLE: return &setStyle;  // step31
    case SET_DIM: return &setDim;
    case SET_OFF: return &setOff;
    case SET_SKS: return &setSkS;
    case SET_SKL: return &setSkL;
    case SET_VLW: return &setVlW;      // step48
    case SET_VLB: return &setVlB;
    case SET_RG:  return &setRg;       // step57
    case SET_ARTV: return &setArtV;    // step59
    case SET_BATV: return &setBatV;    // step65
    case SET_XF:  return &setXf;       // step75
    case SET_XFA: return &setXfA;
    case SET_DIMU: return &setDimU;    // step78
    case SET_OFFU: return &setOffU;
    case SET_VZB: return &setVzB;      // step79
    case SET_XFB: return &setXfB;
    case SET_XFQ: return &setXfQ;
    case SET_BLOG: return &setBLog;    // step85
    case SET_VZF: return &setVzF;      // step94
    case SET_GMF: return &setGmF;      // step98
    case SET_GMS: return &setGmS;      // step99
    case SET_ANIM: return &setAnim;    // step128
    case SET_TOPC: return &setTopC;    // step135
    case SET_KEYM: return &setKeyM;    // step138
    case SET_BSWP: return &setBswp;    // step138
    case SET_LEDM: return &setLedM;    // step140
    case SET_LEDB: return &setLed[0];
    case SET_LEDG: return &setLed[1];
    case SET_LEDR: return &setLed[2];
    case SET_ALM: return &setAlm;      // step141
    case SET_ALH: return &setAlH;
    case SET_ALT: return &setAlT;
    case SET_ALV: return &setAlV;
    case SET_ALS: return &setAls;      // step142
    case SET_ALK: return &setAlK;
    case SET_BTW: return &setBtw;      // step146
    case SET_JACK: return &setJack;    // step149
    case SET_CAS: return &setCas;      // step166
    case SET_CASG: return &setCasG;
    case SET_CASW: return &setCasW;
    case SET_CASV: return &setCasV;    // step167
    case SET_CASF: return &setCasF;
    case SET_CASH: return &setCasH;
    case SET_REC: return &setRec;      // step172
    case SET_RECV: return &setRecV;
    case SET_RECG: return &setRecG;
    case SET_RECW: return &setRecW;
    case SET_RECF: return &setRecF;
    case SET_RECP: return &setRecP;
    case SET_BTIO: return &setBtIo;    // step168
    case SET_BTL: return &setBtL;
    default:      return &setAuto;
  }
}
int setCount(int i) {
  switch (i) {
    case SET_BL:  return BL_COUNT;
    case SET_THEME: return THEME_COUNT + 1;   // step31: 先頭は「スタイルに合わせる」
    case SET_STYLE: return STYLE_COUNT;
    case SET_DIM: return DIM_COUNT;
    case SET_OFF: return OFF_COUNT;
    case SET_SKS: return SEEK_S_COUNT;
    case SET_SKL: return SEEK_L_COUNT;
    case SET_VLW:
    case SET_VLB: return VOL_LIM_COUNT;   // step48
    case SET_RG:  return RG_COUNT;     // step57
    case SET_ARTV: return ART_V_COUNT; // step59
    case SET_BATV: return BV_COUNT;    // step65
    case SET_XF:  return XF_COUNT;     // step75
    case SET_XFA: return XFA_COUNT;
    case SET_DIMU: return DIM_COUNT + 1;   // step78: 先頭は「電池と同じ」
    case SET_OFFU: return OFF_COUNT + 1;
    case SET_VZB: return VZB_COUNT;    // step79
    case SET_XFB: return XFB_COUNT;
    case SET_XFQ: return XFQ_COUNT;
    case SET_BLOG: return BLOG_COUNT;  // step85
    case SET_VZF: return VZF_COUNT;    // step94
    case SET_GMF: return GMF_COUNT;    // step98
    case SET_GMS: return GMS_COUNT;    // step99
    case SET_ANIM: return ANIM_COUNT;  // step128
    case SET_TOPC: return TOPC_COUNT;  // step135
    case SET_KEYM: return KEYM_COUNT;  // step138
    case SET_BSWP: return 2;           // step138
    case SET_LEDM: return LM_COUNT;    // step140
    case SET_LEDB: case SET_LEDG: case SET_LEDR: return LR_COUNT;
    case SET_ALM: return al::M_COUNT;  // step141
    case SET_ALH: return 24;
    case SET_ALT: return 60 / AL_STEP_MIN;
    case SET_ALV: return ALV_COUNT;
    case SET_ALS: return ALS_COUNT;    // step142
    case SET_ALK: return ALK_COUNT;
    case SET_BTW: return BTW_COUNT;    // step146
    case SET_JACK: return JACK_COUNT;  // step149
    case SET_CAS: case SET_CASG: case SET_CASW: return 2;   // step166
    case SET_CASV: return 2;           // step167
    case SET_CASF: case SET_CASH: return 3;
    case SET_REC: case SET_RECV: case SET_RECG: case SET_RECW: return 2;   // step172
    case SET_RECF: case SET_RECP: return 3;
    case SET_BTIO: return 3;           // step168
    case SET_BTL: return 2;
    default:      return AUTO_COUNT;
  }
}
int setDefault(int i) {
  switch (i) {
    case SET_BL:  return BL_LEVEL_DEF;
    case SET_THEME: return 0;          // スタイルに合わせる
    case SET_STYLE: return STY_CLASSIC;
    case SET_DIM: return DIM_DEF;
    case SET_OFF: return OFF_DEF;
    case SET_SKS: return SEEK_S_DEF;
    case SET_SKL: return SEEK_L_DEF;
    case SET_VLW:
    case SET_VLB: return 0;            // step48: 上限なし
    case SET_RG:  return RG_DEF;       // step57
    case SET_ARTV: return ART_V_SMALL; // step59
    case SET_BATV: return BV_BAR;      // step65
    case SET_XF:  return XF_DEF;       // step75
    case SET_XFA: return XFA_FOLDER;
    case SET_DIMU:
    case SET_OFFU: return 0;           // step78: 電池と同じ
    case SET_VZB:
    case SET_XFB:
    case SET_XFQ: return 0;            // step79: 今まで通り
    case SET_BLOG: return 0;           // step85: オフ
    case SET_VZF: return VZF_DEF;      // step94: 普通
    case SET_GMF: return 0;            // step98: 普通
    case SET_GMS: return 1;            // step99: なめらか
    case SET_ANIM: return 1;           // step128: なめらか
    case SET_TOPC: return TOPC_CLOCK;  // step135: 時計
    case SET_KEYM: return KEYM_STD;    // step138: 標準
    case SET_BSWP: return 0;           // step138: ふつう
    case SET_LEDM: return LM_ALL;      // step140
    case SET_LEDB: case SET_LEDG: case SET_LEDR: return LED_DEF[i - SET_LEDB];
    case SET_ALM: return al::M_OFF;    // step141
    case SET_ALH: return 7;
    case SET_ALT: return 0;
    case SET_ALV: return ALV_DEF;
    case SET_ALS: return ALS_RESUME;   // step142
    case SET_ALK: return 0;
    case SET_BTW: return 1;            // step146: 探さない
    case SET_JACK: return JACK_ALL;    // step149: 止める+ボタン
    case SET_CAS: return 0;            // step166: オフ
    case SET_CASG: case SET_CASW: case SET_CASV: case SET_CASF: case SET_CASH: return 1;   // step167
    case SET_REC: return 0;            // step172: オフ
    case SET_RECV: case SET_RECG: case SET_RECW: case SET_RECF: case SET_RECP: return 1;
    case SET_BTIO: case SET_BTL: return 0;   // step168
    default:      return AUTO_DEF;
  }
}

// 起動時に読む(液晶を明るくする前に)
void loadSettings() {
  memcpy(pdItems, PD_DEF, sizeof(pdItems));      // step27: まず最初の中身
  Preferences pref;
  if (!pref.begin("settings", true)) {           // まだ一度も保存していない
    Serial.println("設定: 最初の値を使います");
    return;
  }
  int bl = pref.getUChar("bl", BL_LEVEL_DEF);
  int dm = pref.getUChar("dim", DIM_DEF);
  int of = pref.getUChar("off", OFF_DEF);
  int au = pref.getUChar("auto", AUTO_DEF);
  uint8_t fk[FK_SLOTS];                          // step24: ファンクションキーの割り当て
  bool fkOk = pref.getBytesLength("fk") == sizeof(fk) && pref.getBytes("fk", fk, sizeof(fk)) == sizeof(fk);
  // step31: 色は "col"(0 = スタイルに合わせる)。まだ無ければ step28〜30 の "thm"(0 = ダーク …)から決める
  int col = pref.isKey("col") ? pref.getUChar("col", 0) : (pref.getUChar("thm", 0) == 0 ? 0 : pref.getUChar("thm", 0) + 1);
  int sty = pref.getUChar("sty", STY_CLASSIC);
  // step33: 時間の所に出すもの。"dsp" が無ければ step32 の "lyr"(歌詞を出す = 1)から
  int dsp = pref.isKey("dsp") ? pref.getUChar("dsp", DM_LYRICS) : (pref.getUChar("lyr", 1) ? DM_LYRICS : DM_TIME);
  dispMode = dsp < DM_COUNT ? dsp : DM_LYRICS;
  int sks = pref.getUChar("sks", SEEK_S_DEF);    // step27
  int skl = pref.getUChar("skl", SEEK_L_DEF);
  int vlw = pref.getUChar("vlw", 0);             // step48
  int vlb = pref.getUChar("vlb", 0);
  int rg  = pref.getUChar("rg", RG_DEF);         // step57
  int artv = pref.getUChar("artv", ART_V_SMALL); // step59
  int batv = pref.getUChar("batv", BV_BAR);      // step65
  int xf = pref.getUChar("xf", XF_DEF);          // step75
  int xfa = pref.getUChar("xfa", XFA_FOLDER);
  int dmu = pref.getUChar("dimu", 0);            // step78
  int ofu = pref.getUChar("offu", 0);
  int vzb = pref.getUChar("vzb", 0);             // step79
  int xfb = pref.getUChar("xfb", 0);
  int xfq = pref.getUChar("xfq", 0);
  int blog = pref.getUChar("blog", 0);           // step85
  int vzf = pref.getUChar("vzf", VZF_DEF);       // step94
  int gmf = pref.getUChar("gmf", 0);            // step98
  int gms = pref.getUChar("gms", 1);            // step99
  int anim = pref.getUChar("anim", 1);          // step128
  int topc = pref.getUChar("topc", TOPC_CLOCK); // step135
  int keym = pref.getUChar("keym", KEYM_STD);   // step138
  int bswp = pref.getUChar("bswp", 0);          // step138
  int btw = pref.getUChar("btw", 1);            // step146
  int jack = pref.getUChar("jack", JACK_ALL);  // step149
  int cass = pref.getUChar("cas", 0), casg = pref.getUChar("casg", 1), casw = pref.getUChar("casw", 1);   // step166
  int casv = pref.getUChar("casv", 1), casf = pref.getUChar("casf", 1), cash = pref.getUChar("cash", 1);   // step167
  int recm = pref.getUChar("rec", 0), recv = pref.getUChar("recv", 1), recg = pref.getUChar("recg", 1);   // step172
  int recw = pref.getUChar("recw", 1), recf = pref.getUChar("recf", 1), recp = pref.getUChar("recp", 1);
  int btio = pref.getUChar("btio", 0), btlg = pref.getUChar("btlg", 0);   // step168
  int ledm = pref.getUChar("ledm", LM_ALL);     // step140
  int alm = pref.getUChar("alm", al::M_OFF), alh = pref.getUChar("alh", 7), alt = pref.getUChar("alt", 0), alv = pref.getUChar("alv", ALV_DEF);   // step141
  int als = pref.getUChar("als", ALS_RESUME), alk = pref.getUChar("alk", 0);   // step142
  String alp = pref.isKey("alp") ? pref.getString("alp", "") : String();
  int ledv[3] = { pref.getUChar("ledb", LED_DEF[0]), pref.getUChar("ledg", LED_DEF[1]), pref.getUChar("ledr", LED_DEF[2]) };
  uint8_t pd[FG_COUNT][PD_SLOTS];               // step27: プルダウンの中身
  bool pdOk = pref.getBytesLength("pd") == sizeof(pd) && pref.getBytes("pd", pd, sizeof(pd)) == sizeof(pd);
  bool chartMoved = pref.getBool("chm", false);  // step61: 「譜面」をプルダウンに入れた(1回だけ。外したら戻さない)
  bool favMoved = pref.getBool("favm", false);   // step158: 「お気に入り」を空き枠に入れた(1回だけ)
  bool abMoved = pref.getBool("abm", false);     // step171: 「区間リピート」を空き枠に入れた(1回だけ)
  bool bpmMoved = pref.getBool("bpmm", false);   // step80: 「BPM を決める」を「効果 ▼」に入れた(1回だけ)
  pref.end();
  if (fkOk) for (int k = 0; k < FK_SLOTS; k++) fkAssign[k] = fk[k] < FK_CHOICES ? fk[k] : FK_DEF[k];
  if (pdOk) {
    for (int g = 0; g < FG_COUNT; g++)
      for (int r = 0; r < PD_SLOTS; r++) pdItems[g][r] = pd[g][r] < FA_COUNT ? pd[g][r] : FA_NONE;
    if (!chartMoved) {                           // step61: 今までの設定の「開く ▼」の空き枠に足す
      bool have = false;
      for (int g = 0; g < FG_COUNT; g++) for (int r = 0; r < PD_SLOTS; r++) if (pdItems[g][r] == FA_CHART) have = true;
      for (int r = 0; r < PD_SLOTS && !have; r++)
        if (pdItems[FG_OPEN][r] == FA_NONE) { pdItems[FG_OPEN][r] = FA_CHART; have = true; }
    }
    if (!bpmMoved) {                             // step80: 今までの設定の「効果 ▼」の空き枠に足す
      bool have = false;
      for (int g = 0; g < FG_COUNT; g++) for (int r = 0; r < PD_SLOTS; r++) if (pdItems[g][r] == FA_BPM) have = true;
      for (int r = 0; r < PD_SLOTS && !have; r++)
        if (pdItems[FG_SOUND][r] == FA_NONE) { pdItems[FG_SOUND][r] = FA_BPM; have = true; }
    }
    if (!favMoved) {                             // step158: 「再生 ▼」、いっぱいなら「効果 ▼」、「開く ▼」の空き枠に足す
      bool have = false;
      for (int g = 0; g < FG_COUNT; g++) for (int r = 0; r < PD_SLOTS; r++) if (pdItems[g][r] == FA_FAV) have = true;
      for (int g = 0; g < FG_COUNT && !have; g++) for (int r = 0; r < PD_SLOTS && !have; r++)
        if (pdItems[g][r] == FA_NONE) { pdItems[g][r] = FA_FAV; have = true; }
    }
    if (!abMoved) {                              // step171: どれかの空き枠に
      bool have = false;
      for (int g = 0; g < FG_COUNT; g++) for (int r = 0; r < PD_SLOTS; r++) if (pdItems[g][r] == FA_AB) have = true;
      for (int g = 0; g < FG_COUNT && !have; g++) for (int r = 0; r < PD_SLOTS && !have; r++)
        if (pdItems[g][r] == FA_NONE) { pdItems[g][r] = FA_AB; have = true; }
    }
  }
  if (!chartMoved || !bpmMoved || !favMoved || !abMoved) setDirty = true; // step61・step80: 次に設定を書くときに "chm"・"bpmm" も書く
  setBl   = bl < BL_COUNT   ? bl : BL_LEVEL_DEF;   // 知らない値なら最初の値
  setDim  = dm < DIM_COUNT  ? dm : DIM_DEF;
  setOff  = of < OFF_COUNT  ? of : OFF_DEF;
  setAuto = au < AUTO_COUNT ? au : AUTO_DEF;
  setSkS  = sks < SEEK_S_COUNT ? sks : SEEK_S_DEF;
  setSkL  = skl < SEEK_L_COUNT ? skl : SEEK_L_DEF;
  setVlW  = vlw < VOL_LIM_COUNT ? vlw : 0;
  setVlB  = vlb < VOL_LIM_COUNT ? vlb : 0;
  setRg   = rg < RG_COUNT ? rg : RG_DEF;         // step57
  setArtV = artv < ART_V_COUNT ? artv : ART_V_SMALL;   // step59
  setBatV = batv < BV_COUNT ? batv : BV_BAR;     // step65
  setXf   = xf < XF_COUNT ? xf : XF_DEF;         // step75
  setXfA  = xfa < XFA_COUNT ? xfa : XFA_FOLDER;
  setDimU = dmu <= DIM_COUNT ? dmu : 0;          // step78
  setOffU = ofu <= OFF_COUNT ? ofu : 0;
  setVzB  = vzb < VZB_COUNT ? vzb : 0;           // step79
  setXfB  = xfb < XFB_COUNT ? xfb : 0;
  setXfQ  = xfq < XFQ_COUNT ? xfq : 0;
  setBLog = blog < BLOG_COUNT ? blog : 0;        // step85
  setVzF  = vzf < VZF_COUNT ? vzf : VZF_DEF;     // step94
  setGmF  = gmf < GMF_COUNT ? gmf : 0;           // step98
  setGmS  = gms < GMS_COUNT ? gms : 1;           // step99
  setAnim = anim < ANIM_COUNT ? anim : 1;        // step128
  setTopC = topc < TOPC_COUNT ? topc : TOPC_CLOCK;   // step135
  setKeyM = keym < KEYM_COUNT ? keym : KEYM_STD; // step138
  setBswp = bswp < 2 ? bswp : 0;                 // step138
  setBtw  = btw < BTW_COUNT ? btw : 1;           // step146
  setJack = jack < JACK_COUNT ? jack : JACK_ALL;  // step149
  setCas  = cass < 2 ? cass : 0;                 // step166
  setCasG = casg < 2 ? casg : 1;
  setCasW = casw < 2 ? casw : 1;
  setCasV = casv < 2 ? casv : 1;                 // step167
  setCasF = casf < 3 ? casf : 1;
  setCasH = cash < 3 ? cash : 1;
  setRec  = recm < 2 ? recm : 0;                 // step172
  setRecV = recv < 2 ? recv : 1;
  setRecG = recg < 2 ? recg : 1;
  setRecW = recw < 2 ? recw : 1;
  setRecF = recf < 3 ? recf : 1;
  setRecP = recp < 3 ? recp : 1;
  modeExcl(false);
  setBtIo = btio < 3 ? btio : 0;                 // step168
  setBtL  = btlg < 2 ? btlg : 0;
  setLedM = ledm < LM_COUNT ? ledm : LM_ALL;     // step140
  setAlm = alm < al::M_COUNT ? alm : al::M_OFF;  // step141
  setAlH = alh < 24 ? alh : 7;
  setAlT = alt < 60 / AL_STEP_MIN ? alt : 0;
  setAlV = alv < ALV_COUNT ? alv : ALV_DEF;
  setAls = als < ALS_COUNT ? als : ALS_RESUME;   // step142
  setAlK = alk < ALK_COUNT ? alk : 0;
  alPath = alp.startsWith("/") ? alp : String();
  for (int k = 0; k < 3; k++) setLed[k] = ledv[k] < LR_COUNT ? ledv[k] : LED_DEF[k];
  setTheme = col <= THEME_COUNT ? col : 0;
  setStyle = sty < STYLE_COUNT ? sty : STY_CLASSIC;
  applyLook();                                   // step31: まだ何も描いていないので、描き直しはしない
  printSettings();
}

// step31: 設定のスタイルと色を画面に使う。変わったら今の一覧を全部描き直す(再生画面はまだ出ていない)
void applyLook() {
  const Theme* th = &THEMES[setTheme == 0 ? STYLE_AUTO_THEME[setStyle] : setTheme - 1];
  if (th == TH && setStyle == curStyle) return;
  TH = th;
  curStyle = setStyle;
  ROW_H = curStyle == STY_BIG ? 35 : 23;
  listGeom();                                    // step81: 行の数(BPM の画面は少ない)
  Serial.printf("スタイル: %s  色: %s\n", STYLE_NAMES[curStyle], TH->name);
  artIdx = -2;                                   // step58: 絵の周りの色・大きさが変わるので作り直す
  artHave = false;
  artReady = false;
  if (screen == SCR_LIST) {
    // 1画面の行数が変わったので、カーソルが見えるよう合わせる。step64: 設定の見出しも数える(スタイルで出たり消えたりする)
    listTop = constrain(visRow(listCursor) - ROWS / 2, 0, max(visCount() - ROWS, 0));
    listTop = visTopFor(listCursor, listTop);
    drawListAll();
  }
}

void printSettings() {
  Serial.printf("設定: 明るさ=%d 暗くなるまで=%lu秒 消えるまで=%lu秒 自動で切る=%lu分 短く飛ぶ=%d秒 長く飛ぶ=%d秒 音量の上限 有線=%d%% BT=%d%%\n",
                setBl + 1, (unsigned long)dimSec(), (unsigned long)offSec(), (unsigned long)autoOffMin(),
                seekShortSec(), seekLongSec(), VOL_LIM_PCT[setVlW], VOL_LIM_PCT[setVlB]);
  Serial.printf("設定(step78): USB のとき 暗くなるまで=%s 消えるまで=%s  今は %s(暗くなるまで %lu秒・消えるまで %lu秒。0 はしない)\n",
                setDimU == 0 ? "電池と同じ" : secOrNever(DIM_SECS[setDimU - 1]).c_str(),
                setOffU == 0 ? "電池と同じ" : secOrNever(OFF_SECS[setOffU - 1]).c_str(),
                usbPowered() ? "USB 給電" : "電池", (unsigned long)dimSecNow(), (unsigned long)offSecNow());
  Serial.printf("設定(step138): 十字キー=%s 戻る・メニュー=%s\n", KEYM_NAMES[setKeyM], BSWP_NAMES[setBswp]);
  Serial.printf("設定(step146): 有線のとき BT=%s\n", BTW_NAMES[setBtw]);
  Serial.printf("設定(step149): 有線イヤホン=%s\n", JACK_NAMES[setJack]);
  Serial.printf("設定(step166): カセットモード=%s 始め・止めの音=%s 巻き戻し・早送り=%s\n", CAS_NAMES[setCas], CAS_NAMES[setCasG], CAS_NAMES[setCasW]);
  Serial.printf("設定(step167): カセットの画面=%s ゆれ=%s サー音=%s\n", CAS_NAMES[setCasV], CASF_NAMES[setCasF], CASH_NAMES[setCasH]);
  Serial.printf("設定(step172): レコードモード=%s 画面=%s 回り始め・止まる音=%s 手で回す=%s ゆれ=%s プチプチ音=%s\n", CAS_NAMES[setRec], CAS_NAMES[setRecV],
                CAS_NAMES[setRecG], CAS_NAMES[setRecW], CASF_NAMES[setRecF], CASH_NAMES[setRecP]);
  Serial.printf("設定(step168): BT の番号の決め方=%s BT の記録=%s\n", BTIO_NAMES[setBtIo], CAS_NAMES[setBtL]);
  Serial.printf("設定(step140): LED=%s 青=%s 緑=%s 赤=%s\n", LM_NAMES[setLedM], LR_NAMES[setLed[0]], LR_NAMES[setLed[1]], LR_NAMES[setLed[2]]);
  Serial.printf("設定(step141): アラーム=%s %d:%02d 音量 %d%%\n", ALM_NAMES[setAlm], setAlH, setAlT * AL_STEP_MIN, ALV_PCT[setAlV]);
  Serial.printf("設定(step142): 鳴らすもの=%s(%s)アラーム音=%s\n", ALS_NAMES[setAls], alPath.length() ? alPath.c_str() : "選んでいない", ALK_NAMES[setAlK]);
}

// 設定の i 行目の値を d だけ動かす(端で止まる)。明るさは次の updateBacklight ですぐ画面に出る
void setStep(int i, int d) {
  int* v = setVar(i);
  int nv = constrain(*v + d, 0, setCount(i) - 1);
  if ((i == SET_ALH || i == SET_ALT) && (d == 1 || d == -1)) nv = (*v + d + setCount(i)) % setCount(i);   // step141: 時・分は端の次が反対側
  if (nv == *v) return;
  *v = nv;
  if (i == SET_CAS || i == SET_REC) modeExcl(i == SET_REC);   // step172
  setDirty = true;
  printSettings();
  if (i == SET_THEME || i == SET_STYLE) applyLook();   // step28、step31
  if (i == SET_RG) rgCompute();        // step57: これから積む音に効く
  if (i == SET_ALK) alPreview(AL_PREVIEW_MS);   // step142: 試しに鳴らす
}

// 設定の i 行目を最初の値に戻す
void setReset(int i) {
  int* v  = setVar(i);
  int def = setDefault(i);
  if (*v == def) return;
  setStep(i, def - *v);
}

// 変えていれば NVS に書く(フラッシュを傷めないよう、値を変え終わったときにまとめて書く)
void saveSettings() {
  if (!setDirty) return;
  setDirty = false;
  Preferences pref;
  if (!pref.begin("settings", false)) {
    Serial.println("設定を保存できませんでした");
    return;
  }
  pref.putUChar("bl", setBl);
  pref.putUChar("dim", setDim);
  pref.putUChar("off", setOff);
  pref.putUChar("auto", setAuto);
  pref.putBytes("fk", fkAssign, sizeof(fkAssign));   // step24
  pref.putUChar("col", setTheme);                    // step31: 色("thm" は step28〜30 の形のまま残す)
  pref.putUChar("sty", setStyle);
  pref.putUChar("dsp", dispMode);                    // step33("lyr" は step32 の形のまま残す)
  pref.putUChar("sks", setSkS);                      // step27
  pref.putUChar("skl", setSkL);
  pref.putUChar("vlw", setVlW);                      // step48
  pref.putUChar("vlb", setVlB);
  pref.putUChar("rg", setRg);                        // step57
  pref.putUChar("artv", setArtV);                    // step59
  pref.putUChar("batv", setBatV);                    // step65
  pref.putUChar("xf", setXf);                        // step75
  pref.putUChar("xfa", setXfA);
  pref.putUChar("dimu", setDimU);                    // step78
  pref.putUChar("offu", setOffU);
  pref.putUChar("vzb", setVzB);                      // step79
  pref.putUChar("xfb", setXfB);
  pref.putUChar("xfq", setXfQ);
  pref.putUChar("blog", setBLog);                    // step85
  pref.putUChar("vzf", setVzF);                      // step94
  pref.putUChar("gmf", setGmF);                      // step98
  pref.putUChar("gms", setGmS);                      // step99
  pref.putUChar("anim", setAnim);                    // step128
  pref.putUChar("topc", setTopC);                    // step135
  pref.putUChar("keym", setKeyM);                    // step138
  pref.putUChar("bswp", setBswp);                    // step138
  pref.putUChar("btw", setBtw);                      // step146
  pref.putUChar("jack", setJack);                    // step149
  pref.putUChar("cas", setCas);                      // step166
  pref.putUChar("casg", setCasG);
  pref.putUChar("casw", setCasW);
  pref.putUChar("casv", setCasV);                    // step167
  pref.putUChar("casf", setCasF);
  pref.putUChar("cash", setCasH);
  pref.putUChar("rec", setRec);                      // step172
  pref.putUChar("recv", setRecV);
  pref.putUChar("recg", setRecG);
  pref.putUChar("recw", setRecW);
  pref.putUChar("recf", setRecF);
  pref.putUChar("recp", setRecP);
  pref.putUChar("btio", setBtIo);                    // step168
  pref.putUChar("btlg", setBtL);
  pref.putUChar("ledm", setLedM);                    // step140
  pref.putUChar("ledb", setLed[0]);
  pref.putUChar("ledg", setLed[1]);
  pref.putUChar("ledr", setLed[2]);
  pref.putUChar("alm", setAlm);                      // step141
  pref.putUChar("alh", setAlH);
  pref.putUChar("alt", setAlT);
  pref.putUChar("alv", setAlV);
  pref.putUChar("als", setAls);                      // step142
  pref.putUChar("alk", setAlK);
  pref.putString("alp", alPath);
  pref.putBytes("pd", pdItems, sizeof(pdItems));
  pref.putBool("chm", true);                         // step61
  pref.putBool("favm", true);                        // step158
  pref.putBool("abm", true);                         // step171
  pref.putBool("bpmm", true);                        // step80
  pref.end();
  Serial.println("設定を保存しました");
}

// ---------------- step85: 電池の記録 ----------------
// 設定「電池の記録」がオンで、電池で動いている間、1分ごとに /.batlog/bat_NNNN.csv に 1行足す。
// 電源を入れるたびに新しい番号のファイル(最初の行を書くときに作る)。1行ごとに開いて閉じるので、急に切れても残る
const char* const BLOG_DIR = "/.batlog";
const uint32_t BLOG_EVERY_MS = 60000;
uint32_t batRawMv  = 0;                // 最後に読んだ電圧(ならす前)
String   blogPath;                     // 今のファイル。空 = まだ作っていない
bool     blogOn    = false;            // 今 記録している(オンで、電池で動いている)
bool     blogFail  = false;            // ファイルを作れなかった(何度も試さない)
uint32_t blogLast  = 0;                // 最後に書いた時刻(millis)
uint32_t blogLines = 0;                // このファイルに書いた行の数

bool blogOpenNew() {
  if (blogFail) return false;
  if (!SD.exists(BLOG_DIR) && !SD.mkdir(BLOG_DIR)) {
    blogFail = true;
    Serial.println("電池の記録: フォルダ /.batlog を作れません");
    return false;
  }
  int maxN = 0;                        // 今ある bat_NNNN.csv の一番大きい番号
  File d = SD.open(BLOG_DIR);
  if (d) {
    for (File e = d.openNextFile(); e; e = d.openNextFile()) {
      const char* nm = strrchr(e.name(), '/');
      nm = nm ? nm + 1 : e.name();
      int n = 0;
      if (sscanf(nm, "bat_%d.csv", &n) == 1 && n > maxN) maxN = n;
      e.close();
    }
    d.close();
  }
  char p[40];
  snprintf(p, sizeof(p), "%s/bat_%04d.csv", BLOG_DIR, maxN + 1);
  File f = SD.open(p, FILE_WRITE);
  if (!f) {
    blogFail = true;
    Serial.printf("電池の記録: %s を作れません\n", p);
    return false;
  }
  f.print("\xEF\xBB\xBF");             // BOM(Excel で開いても字が化けないように)
  f.print("経過(秒),経過(時:分),電圧(ならし mV),電圧(今 mV),残量(%),再生中,出力,BT接続,音量,画面の明るさ,メモ\n");
  f.close();
  blogPath = p;
  blogLines = 0;
  Serial.printf("電池の記録: %s に書きます\n", p);
  return true;
}

void blogWrite(const char* memo) {
  if (!blogPath.length() && !blogOpenNew()) return;
  File f = SD.open(blogPath, FILE_APPEND);
  if (!f) { Serial.printf("電池の記録: %s に書けません\n", blogPath.c_str()); return; }
  uint32_t s = millis() / 1000;
  f.printf("%lu,%lu:%02lu,%lu,%lu,%d,%d,%s,%d,%d,%d,\"%s\"\n", (unsigned long)s, (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60),
           (unsigned long)batMv, (unsigned long)batRawMv, batPct, paused ? 0 : 1, outputMode == OUT_BT ? "BT" : "有線",
           a2dp_source.is_connected() ? 1 : 0, (int)volume, (int)blLevel, memo ? memo : "");
  f.close();
  blogLines++;
}

// 電源を切る前など: 記録している間なら、理由をメモにして 1行書く
void blogNote(const char* why) {
  if (blogOn) blogWrite(why);
}

// updateBattery から 1秒ごとに呼ぶ
void blogTick(uint32_t now) {
  bool want = setBLog && batteryPresent() && !usbPowered();   // step134: USB の間(充電中)は休む
  if (!want) {
    if (blogOn) blogWrite(setBLog ? "USB 給電になったので休む" : "記録をオフにした");
    blogOn = false;
    return;
  }
  if (!blogOn) {
    blogOn = true;
    blogLast = now;
    String m = blogPath.length() ? String("また始めた") : String("始めた ") + SW_VERSION;
    blogWrite(m.c_str());
    return;
  }
  if (now - blogLast >= BLOG_EVERY_MS) {
    blogLast = now - blogLast < 2 * BLOG_EVERY_MS ? blogLast + BLOG_EVERY_MS : now;   // ずれないように。大きく遅れたら今から
    blogWrite(nullptr);
  }
}

// 電源を切る。why は画面に出す理由
void powerOff(const char* why) {
  if (alRing) alStop(false);           // step141: 音量を戻してから保存する
  Serial.printf("電源を切ります: %s\n", why);
  paused = true;
  saveResume();
  saveSettings();                      // step23: 値を変えている途中で切ったとき
  blogNote(why);                       // step85: 電池の記録に理由を書く
  btLogf("電源を切る: %s", why);       // step168
  btLogTick(true);
  setLeds(0);
  lcd.setBrightness(blNormal());
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(why, 120, 100);
  lcd.drawString("電源を切ります", 120, 130);
  // 読み込みタスクに曲のファイルを閉じて止まってもらってから、SDを終える。
  // プレイリストの書き込みは loop の中で終わっているので、ここに来たときに書きかけのファイルは無い
  readerStop = true;
  uint32_t t0 = millis();
  while (readerHandle && !readerStopped && millis() - t0 < 2000) delay(10);
  SD.end();
  delay(1500);
  lcd.setBrightness(0);
  digitalWrite(POWER_HOLD, LOW);       // ここで5Vが止まる
  delay(5000);                         // En にコンデンサーを付けたときは、切れるまで2秒ほどかかる
  // まだ動いている = USBから給電されている(または電源ボタンの配線が無い)
  goDeepSleep();
}

// step139: 充電の様子を決める(updateBattery から 1秒ごと)。同じ読みが 2回続いたら変える
void updateCharge() {
  static int  cand = -1;
  static bool first = true, connected = false, fullSaid = false;   // first: 起動してまだ決めていない
  int now;
  if (!batteryPresent() || !usbPowered()) {
    chgReal = CHG_BAT;
    cand = -1;
    connected = fullSaid = false;
    if (chgMsg) chgMsg = 0;            // 出す前に抜いた
    first = false;
    return;
  }
  bool on = expOk && !((expIn >> EXP_CHG) & 1);
  now = on ? CHG_ON : batMv >= CHG_FULL_MV ? CHG_FULL : CHG_USB;
  if (chgReal == CHG_FULL && batMv >= CHG_AGAIN_MV) now = CHG_FULL;   // 少し足し直しても 満充電のまま
  if (!connected) {
    connected = true;
    chgReal = CHG_WAIT;
    cand = now;
    if (!first && !blForceOff) lastInputAt = millis();   // つないだら画面をつける
    return;
  }
  if (now != cand) { cand = now; return; }
  if (now == chgReal) return;
  int was = chgReal;
  chgReal = now;
  Serial.printf("充電: %s(電池 %lumV %d%%)\n", now == CHG_ON ? "充電中" : now == CHG_FULL ? "満充電" : "USB だけ(充電していない)",
                (unsigned long)batMv, batPct);
  if (was == CHG_WAIT) { if (!first) chgMsg = 1; }
  else if (now == CHG_FULL && !fullSaid) chgMsg = 2;
  if (now == CHG_FULL) fullSaid = true;
  first = false;
}

// step139: USB をつないだとき・満充電になったときのお知らせ(loop で updateBacklight のあと)
void chgNotice() {
  if (!chgMsg) return;
  int m = chgMsg;
  chgMsg = 0;
  if (blForceOff || blLevel == 0) return;   // 画面が消えている間は、わざわざつけない
  char p[12], b[48];
  batPctText(p, sizeof(p));
  if (m == 2 || chgState() == CHG_FULL) snprintf(b, sizeof(b), "充電が終わりました");
  else if (chgState() == CHG_ON) snprintf(b, sizeof(b), "充電しています %s", p);
  else snprintf(b, sizeof(b), "USB につながりました %s", p);
  if (screen == SCR_PLAYER && (goomOn || artViewOn)) { fkNotice(b); return; }   // 画面いっぱいの絵は止めない
  lcd.setBrightness(blNormal());
  showToast(b);
  if (screen == SCR_PLAYER) { drawStaticParts(); playerDirty = true; }
  else drawListAll();
  if (pdKey >= 0) drawPulldown();
  lcd.setBrightness(blLevel);
}

// 電池の電圧を読み(1秒ごと)、少なければ知らせる・電源を切る
void updateBattery() {
  static uint32_t lastRead = 0;
  static bool     low      = false;    // 電源を切る電圧より低い状態を数えているか
  static uint32_t lowSince = 0;
  static bool     warned   = false;
  static uint32_t acc      = 0;        // batMv の16倍(ならすときに端数を捨てないように)
  uint32_t now = millis();
  if (lastRead != 0 && (int32_t)(now - lastRead) < 1000) return;   // lastRead は now より1大きいことがあるので符号付きで比べる
  lastRead = now | 1;
  readUsb();                           // step134
  uint32_t mv = readBatteryMv();
  batRawMv = mv;                       // step85: 電池の記録に「今」の値も書く
  // ゆっくり変わるようにならす(1秒ごとに新しい値を1/16だけ混ぜる。BTの送信などで流れる電流が変わっても揺れにくい)
  if (acc == 0 || mv < BAT_NONE_MV || batMv < BAT_NONE_MV) acc = mv * 16;
  else acc = acc - acc / 16 + mv;
  batMv = (acc + 8) / 16;
  if (chgTest >= 0 && now - chgTestAt > 30000) { chgTest = -1; Serial.println("[シリアル] chgtest 終わり"); }
  if (!batteryPresent()) { updateCharge(); blogTick(now); return; }   // step85: USB 給電になったら休む

  // 画面の%: 2%以上下がったとき、または5%以上上がったとき(充電したとき)だけ変える
  int p = batteryPercent(batMv);
  if (batPct == 0 || p <= batPct - 2 || p >= batPct + (chgReal == CHG_ON ? 2 : 5) || p == 0) batPct = p;   // step139: 充電中は 2 上がるごと
  updateCharge();                      // step139
  blogTick(now);                       // step85: 電池の記録(1分ごと)
  // step134: USB の間は電池の低下で切らない・知らせない(充電している。USB の 5V で動いている)
  if (usbPowered()) { low = false; return; }

  if (batMv < BAT_OFF_MV) {
    if (!low) { low = true; lowSince = now; }   // now | 1 にすると now より大きくなり、すぐ切れることがある
    if (now - lowSince >= BAT_OFF_SEC * 1000) powerOff("電池がなくなりました");
  } else {
    low = false;
  }
  if (batMv < BAT_WARN_MV && !warned) {
    warned = true;
    Serial.printf("電池が少なくなりました: %lumV\n", (unsigned long)batMv);
    lcd.setBrightness(blNormal());
    showToast("電池が少なくなりました");
    if (screen == SCR_PLAYER) { drawStaticParts(); playerDirty = true; }
    else drawListAll();
    if (pdKey >= 0) drawPulldown();    // step24: 開いていたプルダウンを描き直す
    lcd.setBrightness(blLevel);
  } else if (batMv > BAT_WARN_MV + 100) {
    warned = false;                    // 充電したらまた知らせる
  }
}

// 画面の明るさ: 最後にボタンを押してからの時間で決める
void updateBacklight() {
  uint32_t idle = millis() - lastInputAt;
  uint8_t level = blNormal();          // step23: 時間と明るさは設定から
  if (blForceOff) level = 0;           // step24: 「画面を消す」
  else if (offSecNow() > 0 && idle >= offSecNow() * 1000) level = 0;   // step78: USB 給電なら USB の時間
  else if (dimSecNow() > 0 && idle >= dimSecNow() * 1000) level = blDim();
  if (level != blLevel) {
    blLevel = level;
    lcd.setBrightness(level);
  }
}

// 一時停止(またはBT接続待ち・曲が無い)が続いたら電源を切る
extern volatile bool lsActive;         // step96: 下の「充電中にまとめて測る」
void updateAutoOff() {
  // 「0なら数えていない」とすると、時刻を now | 1 にしたとき now より1大きくなることがあり、
  // now - idleSince が負(uint32_t では巨大な数)になってすぐ電源が切れていた。数えているかは別の変数で持つ
  static bool     counting  = false;
  static uint32_t idleSince = 0;
  if (autoOffMin() == 0) { counting = false; return; }   // step23: 分数は設定から
  if (alBusy()) { counting = false; return; }   // step141: もうすぐ鳴る・鳴っている
  if (lsActive) { counting = false; return; }   // step96: 充電中にまとめて測っている間は切らない(終わってから数え始める)
  bool idle = paused || noPlayable || (outputMode == OUT_BT && !a2dp_source.is_connected());
  uint32_t now = millis();
  if (!idle) { counting = false; return; }
  if (!counting) { counting = true; idleSince = now; }
  uint32_t from = (int32_t)(lastInputAt - idleSince) > 0 ? lastInputAt : idleSince;   // ボタンを押したらそこから数え直す
  if (now - from >= autoOffMin() * 60000UL) alOffOrWait("しばらく使われていません");
}

// ---------------- ボタン ----------------

enum BtnEvent { EV_NONE, EV_SHORT, EV_LONG };   // EV_LONG は押している間 repeatMs ごとに来る

// ※ poll() を普通の関数にすると、Arduinoが自動で作る関数宣言が enum より前に置かれて
//    コンパイルエラーになるため、メンバ関数にしている
struct Button {
  uint8_t  pin;
  bool     repeat    = true;    // false なら長押しは1回だけ(押し続けても繰り返さない)
  uint32_t repeatMs  = REPEAT_MS;
  bool     pressed   = false;   // チャタリング除去後の状態
  bool     lastRaw   = false;
  bool     longFired = false;
  uint32_t changedAt = 0;
  uint32_t repeatAt  = 0;
  bool     activeHigh = false;      // true なら押すと HIGH(電源ボタン)
  uint32_t longMs    = LONG_MS;     // これ以上押し続けると長押し
  bool     onExp     = false;       // true なら pin は MCP23017 のピン番号(expIn から読む。押すと0)

  BtnEvent poll() {
    uint32_t now = millis();
    bool raw = onExp ? (expIn & (1u << pin)) == 0 : digitalRead(pin) == (activeHigh ? HIGH : LOW);
    if (raw != lastRaw) {
      lastRaw = raw;
      changedAt = now;
    }
    // DEBOUNCE_MS の間変化がなければ、状態が変わったとみなす
    if (raw != pressed && now - changedAt >= DEBOUNCE_MS) {
      pressed = raw;
      if (raw) {                       // 押した
        longFired = false;
        repeatAt = now + longMs;
        return EV_NONE;
      }
      return longFired ? EV_NONE : EV_SHORT;   // 離した(長押し後なら何もしない)
    }
    if (pressed && !(longFired && !repeat) && (int32_t)(now - repeatAt) >= 0) {
      longFired = true;
      repeatAt = now + repeatMs;
      return EV_LONG;
    }
    return EV_NONE;
  }
};

// 前・次は一覧でカーソルを速く動かすため、長押しの繰り返しを速くしている(再生画面では短押しだけ使う)
// MCP23017 のボタンは setup で onExp を true にする
Button btnPrev{EXP_PREV, true, LIST_REPEAT_MS}, btnPlay{EXP_PLAY, false}, btnNext{EXP_NEXT, true, LIST_REPEAT_MS};
Button btnVolUp{EXP_VOL_UP}, btnVolDown{EXP_VOL_DOWN}, btnBack{EXP_BACK, false};
Button btnMenu{BTN_MENU, false};
Button btnF[3] = { {EXP_F1, false}, {EXP_F2, false}, {EXP_F3, false} };   // step24: 長押しは1回だけ
Button btnPower{POWER_BTN, false};     // setup で activeHigh と longMs を設定する
// step138: 十字の上・下(GPB5・GPB6)。一覧では前/次と同じ速さで繰り返し、再生画面(音量)では loop が REPEAT_MS にする
Button btnUp{EXP_UP, true, LIST_REPEAT_MS}, btnDown{EXP_DOWN, true, LIST_REPEAT_MS};

// step36: シリアルから押すボタン(loop で、読んだボタンの代わりに使う)。0 = なし、1 = 短押し、2 = 長押し
// step138: up / down を最後に足した
enum { SB_PREV, SB_NEXT, SB_MENU, SB_BACK, SB_PLAY, SB_VOLUP, SB_VOLDOWN, SB_F1, SB_F2, SB_F3, SB_UP, SB_DOWN, SB_COUNT };
const char* const SB_NAMES[SB_COUNT] = { "prev", "next", "menu", "back", "play", "vol+", "vol-", "f1", "f2", "f3", "up", "down" };
uint8_t serialBtn[SB_COUNT];
char    serialLine[48];
int     serialLen = 0;

// ---------------- I/Oエキスパンダー(MCP23017) ----------------
// レジスタの番号(IOCON.BANK=0 のとき。A の次が B なので、2バイト続けて読み書きすると A・B の順になる)
const uint8_t MCP_IODIRA = 0x00;     // 1: 入力 / 0: 出力
const uint8_t MCP_GPPUA  = 0x0C;     // 1: プルアップ(約100kΩ)
const uint8_t MCP_GPIOA  = 0x12;     // ピンの状態
const uint8_t MCP_OLATA  = 0x14;     // 出力の値

// A・B の2つのレジスタに続けて書く(v の下位8ビットが A)
bool mcpWrite16(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(v & 0xFF));
  Wire.write((uint8_t)(v >> 8));
  return Wire.endTransmission() == 0;
}

bool mcpRead16(uint8_t reg, uint16_t& v) {
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MCP_ADDR, (uint8_t)2) != 2) return false;
  uint8_t a = Wire.read();
  uint8_t b = Wire.read();
  v = a | ((uint16_t)b << 8);
  return true;
}

// MCP23017 のレジスタを設定する(step42: 設定し直せるよう、Wire.begin と分けた)
bool expanderConfig() {
  // 先に出力を0(LEDを消す)にしてから、7番(GPA7・GPB7、出力専用)だけ出力にする。
  // ほかは入力。空きのピンもプルアップして、浮いて勝手に変わらないようにする
  // step41: GPA6(アンプの ON/OFF)も出力にする(最初は 0 = オフ)
  // step134: GPB4(赤い LED)も出力に(MCP_DIR)
  expOk = mcpWrite16(MCP_OLATA, 0) && mcpWrite16(MCP_IODIRA, MCP_DIR) && mcpWrite16(MCP_GPPUA, MCP_DIR);
  expOut = 0;                          // 出力は 0 に戻した。次の updateLeds が LED・アンプを書き直す
  return expOk;
}

bool expanderBegin() {
  Wire.begin(I2C_SDA, I2C_SCL, I2C_HZ);
  return expanderConfig();
}

// ボタンの状態を読む(loop の最初に1回)
// step42: つながっていない間は MCP_RETRY_MS ごとに設定し直す(今までは起動時に失敗すると、再起動するまでボタンが効かなかった)。
//   MCP_FAIL_MAX 回続けて読めなくなったときも、つながっていない扱いにして設定し直す
void expanderRead() {
  static uint32_t retryAt = 0;
  static uint8_t  fails   = 0;
  uint16_t v;
  if (!expOk) {
    expIn = 0xFFFF;                    // 読めないときは「どれも押していない」にする
    uint32_t now = millis();
    if ((int32_t)(now - retryAt) < 0) return;
    retryAt = now + MCP_RETRY_MS;
    if (expanderConfig()) Serial.println("MCP23017 とつながりました(設定し直しました)");
    return;
  }
  if (mcpRead16(MCP_GPIOA, v)) {
    expIn = v;
    fails = 0;
    return;
  }
  expIn = 0xFFFF;
  if (++fails >= MCP_FAIL_MAX) {
    fails = 0;
    expOk = false;
    retryAt = millis() + MCP_RETRY_MS;
    Serial.println("MCP23017 が読めません。設定し直します");
  }
}

// LED に出す(変わったときだけ書く)
void setLeds(uint16_t bits) {
  if (!expOk || bits == expOut) return;
  if (mcpWrite16(MCP_OLATA, bits)) expOut = bits;
}

// step134: TPA6130A2 のレジスターに 1つ書く・読む(loop だけ)
bool tpaWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(TPA_ADDR);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

bool tpaRead(uint8_t reg, uint8_t& v) {
  Wire.beginTransmission(TPA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(TPA_ADDR, (uint8_t)1) != 1) return false;
  v = Wire.read();
  return true;
}

// ---- step140: LED の役目 ----
// ロック中にボタンを押した(押し続けても、2回光り終わるまでは始め直さない)
void ledHoldFlash() {
  uint32_t now = millis();
  if (ledHoldAt == 0 || now - ledHoldAt > 600) ledHoldAt = now | 1;
}
bool ledLock() {                       // 0.12秒ずつ 2回
  if (ledHoldAt == 0) return false;
  int32_t d = (int32_t)(millis() - ledHoldAt);   // now | 1 なので、すぐは -1 のことがある
  return d < 120 || (d >= 240 && d < 360);
}
bool ledBatt() {                       // 電池が少ない: 3秒に 1回。もうすぐ切れる: 速い点滅。USB の間は光らない
  if (chgState() != CHG_BAT || (chgTest < 0 && (!batteryPresent() || usbPowered()))) return false;
  if (chgTest >= 0 ? chgTestPct <= 5 : batMv < BAT_WARN_MV) return millis() % 400 < 200;
  return batShown() <= 20 && millis() % 3000 < 100;
}
extern BpmMap bpmMapNow;              // 下の「曲ごとの BPM」で作る
bool ledMusic() {                      // 拍(.bpm がある曲)か、低い音の強さ
  static uint32_t at = 0, onUntil = 0;
  static float avg = 0;
  static bool on = false;
  if (rxMode ? !rxFlow : (paused || noPlayable || !consumerActive())) { on = false; onUntil = 0; return false; }   // step154: 受信機
  if (!rxMode && bpmMapNow.n > 0) {
    float t = (float)playedBytes / BYTES_PER_SEC;
    if (t < bpmMapNow.t[0]) return false;
    int32_t bi = 0, bar = 0;
    int inBar = 0;
    bpmBeatInfo(bpmMapNow, t, bi, bar, inBar);
    float f = bpmBeatAt(bpmMapNow, t);
    f -= floorf(f);
    return f < (inBar == 0 ? 0.5f : 0.25f);
  }
  uint32_t now = millis();
  if (now - at >= 30) {
    at = now;
    float p = (float)ledPeak;
    ledPeak = 0;
    if (p > avg * 1.35f && p > 3000.0f) onUntil = now + 90;
    avg += (p - avg) * 0.06f;
  }
  on = (int32_t)(onUntil - now) > 0;
  return on;
}
bool ledRole(int r) {
  if (rxMode) {                        // step154: 受信機モード(ほかの役目は同じ)
    if (r == LR_BT) return rxConn || (millis() / 500) % 2;
    if (r == LR_PLAY) return rxFlow;
    if (r == LR_PAUSE) return rxConn && !rxFlow;
    if (r == LR_WIRED) return true;
  }
  switch (r) {
    // BT: つながっていれば点灯、探している間は点滅、手動で切断したら消灯
    case LR_BT:     return a2dp_source.is_connected() || (!a2dp_source.manualOff && btState() != 3 && (millis() / 500) % 2);   // step146: 休みは消灯
    case LR_PLAY:   return !paused && !noPlayable && consumerActive();
    case LR_WARN:   return ledLock() || ledBatt();
    case LR_BATT:   return ledBatt();
    case LR_LOCK:   return ledLock();
    case LR_LOCKON: return holdOn;
    case LR_CHG:    return chgState() == CHG_ON;
    case LR_MUSIC:  return ledMusic();
    case LR_PAUSE:  return paused && !noPlayable;
    case LR_WIRED:  return outputMode == OUT_WIRED;
    case LR_SLEEP:  return sleepSel > 0;
    case LR_ON:     return true;
    default:        return false;
  }
}

// step140: 青・緑・赤がそれぞれ何を表すかは設定から
void updateLeds() {
  static const uint8_t PIN[3] = { EXP_LED_BT, EXP_LED_PLAY, EXP_LED_RED };
  uint16_t bits = 0;
  bool music = false, musicOn = false;
  for (int k = 0; k < 3; k++) {
    int r = setLed[k];
    if (setLedM == LM_OFF || (setLedM == LM_WARN && r != LR_WARN && r != LR_BATT && r != LR_LOCK)) continue;
    bool on;
    if (r == LR_MUSIC) {               // 2つに付けても、調べるのは 1回
      if (!music) { music = true; musicOn = ledMusic(); }
      on = musicOn;
    } else on = ledRole(r);
    if (on) bits |= 1u << PIN[k];
  }
  ledTap = music;
  if (alRing && setLedM != LM_OFF) bits = (millis() / 250) % 2 ? (1u << EXP_LED_BT) | (1u << EXP_LED_PLAY) | (1u << EXP_LED_RED) : 0;   // step141
  if (ampWant) bits |= 1u << EXP_AMP_EN;   // step41: アンプ(LED と同じレジスタなので一緒に書く)
  bool had = expOk && (expOut & (1u << EXP_AMP_EN));
  setLeds(bits);
  bool has = expOk && (expOut & (1u << EXP_AMP_EN));
  // step134: SD(GPA6)を HIGH にしたら AMP_ON_WAIT_MS 待ってレジスターを書く。L にしたらレジスターは消える
  if (has && !had) { ampEnAt = millis(); ampRegsOk = false; ampRegFails = 0; }
  if (!has) ampRegsOk = false;
  if (has && !ampRegsOk && ampRegFails < AMP_REG_TRIES && millis() - ampEnAt >= AMP_ON_WAIT_MS) {
    if (tpaWrite(TPA_REG_CTRL, TPA_CTRL_ON) && tpaWrite(TPA_REG_VOL, ampVol & 0x3F)) {
      ampRegsOk = true;
      ampRegWrites++;
    } else if (++ampRegFails >= AMP_REG_TRIES) {
      Serial.println("アンプ(TPA6130A2、I2C 0x60)に書けません。有線の音は出ないかもしれません");
    }
  }
  // 書けたら ampIs を合わせる。MCP23017 が無いときも合わせる(i2sTask を待たせないため)
  // step134: 入れるときは、アンプのレジスターを書けたら(書けずにあきらめたときも)
  if (!expOk) ampIs = ampWant;
  else if (expOut == bits) ampIs = ampWant ? (ampRegsOk || ampRegFails >= AMP_REG_TRIES) : false;
}

// ---------------- step135: 時計(RTC RV-3032-C7、I2C 0x51。MCP23017 と同じ線なので loop からだけ触る) ----------------
// ESP32 の時計(time())は「日本の時刻を 1970-01-01 からの秒にしたもの」で持つ(time_override.cpp の localtime_r は時差なし)。
// なので SD に書くファイルの日時も日本の時刻になる。RTC にも日本の時刻を入れる。
// 起動で読み、PORF(電源が切れた)・VLF(電圧が下がった)なら「合っていない」。合わせるのは Wi-Fi ツールのページ(スマホの時刻)と
// シリアルの rtc set。電池への切り替え(PMU)は起動のたびに確かめ、違えば EEPROM に書く(1回だけ)
const uint32_t RTC_RESYNC_MS = 600000;   // 10分ごとに RTC から ESP32 の時計を合わせ直す(ESP32 の時計は少しずれる)
bool     rtcFound  = false;            // 0x51 が答えた
bool     rtcValid  = false;            // 時刻を信じてよい
int      rtcPmu    = -2;               // 起動の ensurePmu: 0 もう設定済み、1 書いた、-1 失敗、-2 まだ
uint8_t  rtcPmuWas = 0;                // 起動で読んだ PMU(C0h)
uint8_t  rtcStatus = 0;                // 最後に読んだ状態(0Dh)
uint32_t rtcSyncAt = 0;                // 最後に RTC から合わせた millis

// RTC を読んで ESP32 の時計に入れる。合っていなければ入れない
bool rtcLoad(const char* why) {
  rv::Time t;
  uint8_t st = 0;
  rtcSyncAt = millis();
  if (!rv::readTime(t, &st)) {
    Serial.printf("時計: 読めません(%s)\n", why);
    return false;
  }
  rtcStatus = st;
  bool ok = !rv::lost(st) && rv::timeOk(t);
  char b[24];
  rv::format(t, b, sizeof(b));
  if (ok) {
    struct timeval tv = { (time_t)rv::toEpoch(t), (suseconds_t)t.cs * 10000 };
    settimeofday(&tv, nullptr);
  }
  if (ok != rtcValid || strcmp(why, "合わせ直し") != 0)
    Serial.printf("時計: %s %s(%s。状態 0x%02X%s%s)\n", b, ok ? "" : "は合っていません", why, st,
                  (st & rv::ST_PORF) ? " 電源が切れた" : "", (st & rv::ST_VLF) ? " 電圧が下がった" : "");
  rtcValid = ok;
  return ok;
}

// 起動で 1回(Wire.begin の後)
void rtcBegin() {
  rv::use(Wire);
  rtcFound = rv::present();
  if (!rtcFound) { Serial.println("時計(RTC 0x51)が見つかりません"); return; }
  rtcPmu = rv::ensurePmu(&rtcPmuWas);
  if (rtcPmu == 1) Serial.printf("時計: 電池への切り替えを設定しました(PMU 0x%02X → 0x%02X、EEPROM に書いた)\n", rtcPmuWas, rv::PMU_WANT);
  else if (rtcPmu < 0) Serial.printf("時計: 電池への切り替えを設定できません(PMU 0x%02X)\n", rtcPmuWas);
  rtcLoad("起動");
}

// 日時の文字。full = "2026/12/18 21:30:05"、そうでなければ "21:30"
void rtcText(char* out, size_t n, bool full) {
  time_t now = time(nullptr);
  struct tm tm;
  gmtime_r(&now, &tm);                 // 日本の時刻をそのまま持っているので時差は足さない
  if (full) snprintf(out, n, "%04d/%02d/%02d %02d:%02d:%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
  else snprintf(out, n, "%d:%02d", tm.tm_hour, tm.tm_min);
}

// 再生画面の上の真ん中(曲番号の所)に時計
void drawTopClock() {
  char b[12] = "--:--";
  if (rtcValid) rtcText(b, sizeof(b), false);
  clTopBg(72, 84);
  lcd.setFont(curStyle == STY_CYBER ? (const lgfx::IFont*)&fonts::Font2 : (const lgfx::IFont*)&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(curStyle == STY_CLASSIC ? COL_LABEL : curStyle == STY_CYBER ? COL_ACC : hdrText());
  lcd.drawString(b, 114, clTopMid());
}

// 合わせる(シリアル rtc set)。s は "2026-12-18t21:30:05" や "20261218213005"
bool rtcSetText(const char* s) {
  rv::Time t;
  if (!rv::parse(s, t)) return false;
  if (!rv::writeTime(t)) { Serial.println("時計: 書けませんでした"); return false; }
  return rtcLoad("合わせた");
}

// loop から: 10分ごとに RTC から合わせ直す
void rtcTick() {
  if (!rtcFound || millis() - rtcSyncAt < RTC_RESYNC_MS) return;
  rtcLoad("合わせ直し");
}

// シリアル rtc / rtc set 日時 / rtc pmu
void rtcCmd(const char* a, const char* b) {
  if (!rtcFound) rtcFound = rv::present();
  if (!rtcFound) { Serial.println("[シリアル] 時計(0x51)が答えません"); return; }
  if (a && strcmp(a, "set") == 0) {
    if (!b || !rtcSetText(b)) Serial.println("[シリアル] rtc set 2026-12-18t21:30:05(または 20261218213005。日本の時刻)");
    return;
  }
  if (a && strcmp(a, "pmu") == 0) {
    uint8_t ee = 0;
    bool eok = rv::eeRead(0xC0, ee);   // 写し(RAM)ではなく EEPROM そのもの。電源が入り直すとこの値が写しに入る
    uint8_t was = 0;
    int r = rv::ensurePmu(&was);
    Serial.printf("[シリアル] PMU 写し 0x%02X・EEPROM %s0x%02X → %s\n", was, eok ? "" : "(読めない)", ee,
                  r == 0 ? "そのまま(設定済み)" : r == 1 ? "0x60 を書いた" : "失敗");
    if (eok && (ee & 0x7F) != rv::PMU_WANT && r == 0) {   // 写しだけ 0x60 で EEPROM が違う: 書き直す
      uint8_t c0 = 0;
      rv::writeReg(0xC0, 0x00);        // ensurePmu に書かせる
      r = rv::ensurePmu(&c0);
      rv::eeRead(0xC0, ee);
      Serial.printf("  EEPROM が違ったので書き直しました: %s、EEPROM 0x%02X\n", r == 1 ? "OK" : "失敗", ee);
    }
    return;
  }
  rv::Time t;
  uint8_t st = 0, pmu = 0, c1 = 0, tl = 0;
  if (!rv::readTime(t, &st)) { Serial.println("[シリアル] 時計を読めません"); return; }
  rv::readRegs(0xC0, &pmu, 1);
  rv::readRegs(0x10, &c1, 1);
  rv::readRegs(0x0E, &tl, 1);
  float c = 0;
  rv::readTemp(c);
  char b1[24], b2[24];
  rv::format(t, b1, sizeof(b1));
  rtcText(b2, sizeof(b2), true);
  Serial.printf("[シリアル] 時計 %s.%02u(曜日 %u)%s  ESP32 の時計 %s%s\n", b1, t.cs, t.wday, rv::lost(st) ? " 合っていない" : "",
                b2, rtcValid ? "" : "(使っていない)");
  Serial.printf("  状態 0x%02X(PORF %d・VLF %d) 温度 %.1f℃  PMU 0x%02X(CLKOUT %s・電池への切り替え %s・充電 %s) 起動のとき 0x%02X → %d  Control1 0x%02X  BSF %d EEF %d\n",
                st, (st >> 1) & 1, st & 1, c, pmu, (pmu & 0x40) ? "止めた" : "出ている",
                ((pmu >> 4) & 3) == 2 ? "LSM" : ((pmu >> 4) & 3) == 1 ? "DSM" : "しない", (pmu & 3) ? "する" : "しない",
                rtcPmuWas, rtcPmu, c1, tl & 1, (tl >> 3) & 1);
}

// step48: 今の出力先の音量の上限(0〜VOL_MAX)。% は切り上げて、画面の「%」が設定と同じ数になるようにする
int volLimit() {
  int p = VOL_LIM_PCT[outputMode == OUT_WIRED ? setVlW : setVlB];
  return p >= 100 ? VOL_MAX : (p * VOL_MAX + 99) / 100;
}

void setVolume(int v) {
  volume = constrain(v, 0, volLimit());   // step48: 上限まで
  sendVolumeToEarphone();            // ESP32側の設定と、BT接続中ならイヤホンへの送信
}

// step48: 音量が上限を超えていたら下げる(loop から毎回)。出力先を変えたとき・上限を下げたとき・続きから始めたとき
void enforceVolLimit() {
  int lim = volLimit();
  if (volume <= lim) return;
  Serial.printf("音量 %d を上限 %d まで下げます(%s)\n", (int)volume, lim, outputMode == OUT_WIRED ? "有線" : "BT");
  setVolume(lim);
}

// 本体ボタン・イヤホンの両方から使う操作
void goPrev() {
  int pos = curPos;
  int n = order.size();
  if (pos < 0 || n == 0) return;
  bool restart = playedBytes / BYTES_PER_SEC >= RESTART_SEC;
  switchDir = -1;                      // 前の曲が再生できなければ、さらに前へ
  switchReq = restart ? pos : (pos - 1 + n) % n;
}

void goNext() {
  int pos = curPos;
  int n = order.size();
  if (pos < 0 || n == 0) return;
  switchDir = 1;
  switchReq = (pos + 1) % n;
}

// ---------------- イヤホンのボタン(AVRCP) ----------------

// イヤホンから届く命令の番号(ESP-IDF の ESP_AVRC_PT_CMD_xxx と同じ値)
const uint8_t AVRC_VOL_UP   = 0x41;
const uint8_t AVRC_VOL_DOWN = 0x42;
const uint8_t AVRC_PLAY     = 0x44;
const uint8_t AVRC_STOP     = 0x45;
const uint8_t AVRC_PAUSE    = 0x46;
const uint8_t AVRC_REWIND   = 0x48;
const uint8_t AVRC_FFWD     = 0x49;
const uint8_t AVRC_FORWARD  = 0x4B;   // 次の曲
const uint8_t AVRC_BACKWARD = 0x4C;   // 前の曲
const uint32_t AVRC_CONN_QUIET_MS = 10000;   // step122: つながってからこの間の「一時停止」は止めるだけ

const char* avrcName(uint8_t key) {
  switch (key) {
    case AVRC_VOL_UP:   return "音量+";
    case AVRC_VOL_DOWN: return "音量-";
    case AVRC_PLAY:     return "再生";
    case AVRC_STOP:     return "停止";
    case AVRC_PAUSE:    return "一時停止";
    case AVRC_REWIND:   return "巻き戻し";
    case AVRC_FFWD:     return "早送り";
    case AVRC_FORWARD:  return "次へ";
    case AVRC_BACKWARD: return "前へ";
    default:            return "その他";
  }
}

// BTのタスクから呼ばれる。ここで重い処理はせず、キューに入れて loop() で処理する。
// 押したとき・離したときの2回来るので、押したときだけ積む
void avrcCallback(uint8_t key, bool isReleased) {
  if (isReleased) return;
  xQueueSend(avrcQueue, &key, 0);    // キューがいっぱいなら捨てる
}

// イヤホンの命令を処理する(loop から呼ぶ)
void handleAvrc(uint8_t key) {
  bool ignore = outputMode == OUT_WIRED && !AVRC_IN_WIRED;
  Serial.printf("イヤホン命令: %s(0x%02X)%s\n", avrcName(key), key, ignore ? " → 有線中なので無視" : "");
  if (alRing) {                        // step141: 耳に付けたときの「再生」と、つながった直後の「一時停止」では止めない
    uint32_t ca = btLsConnAt;
    if (key == AVRC_PLAY || (key == AVRC_PAUSE && ca && millis() - ca < AVRC_CONN_QUIET_MS)) return;
    alStop(false);
    return;
  }
  if (ignore) return;
  // step122: つながった直後の「一時停止」はイヤホンが自分で送ってくるもの。止めるだけにする(鳴り出さない)
  uint32_t connAt = btLsConnAt;
  if (key == AVRC_PAUSE && connAt && millis() - connAt < AVRC_CONN_QUIET_MS) {
    Serial.printf("  → つながって %lu ms なので、止めるだけにします(%s)\n", (unsigned long)(millis() - connAt),
                  paused ? "もう止まっている" : "止めます");
    paused = true;
    return;
  }
  switch (key) {
    // イヤホンはこちらの再生状態を知らないので、「再生」と「一時停止」のどちらが来ても切り替える
    case AVRC_PLAY:
    case AVRC_PAUSE:    paused = !paused; break;
    case AVRC_STOP:     paused = true; break;
    case AVRC_FORWARD:  goNext(); break;
    case AVRC_BACKWARD: goPrev(); break;
    case AVRC_VOL_UP:   setVolume(volume + VOL_STEP); break;
    case AVRC_VOL_DOWN: setVolume(volume - VOL_STEP); break;
    default: break;                    // 早送り・巻き戻しなどは表示だけ
  }
}

// ---------------- 有線イヤホンのリモコン・抜き差し(step149) ----------------
// 4極ジャックのマイクの線 HP_MIC(R20 2.2kΩ で 3.3V、R40 1kΩ + C45 100nF)を IO35(ADC1。BT 中も読める)で読む。
// 値は見込み(pcb/DESIGN.md)。実物で違えば jack log で測って JACK_xxx_MV を直す
#define JACK_ADC 35
const uint32_t JACK_NONE_MV = 2800;    // これ以上: 何も挿していない(基板の点検で 約3160mV)
const uint32_t JACK_MIC_MV  = 900;     // これ以上: 4極(マイクに流れる分で 1〜2V くらい)
const uint32_t JACK_VDN_MV  = 450;     // これ以上: 音量−(約470Ω → 約0.58V)
const uint32_t JACK_VUP_MV  = 150;     // これ以上: 音量+(約240Ω → 約0.32V)。これ未満: 1つボタン(約0Ω)か 3極
const uint32_t JACK_TICK_MS = 10;      // 読む間隔
const int      JACK_SAME    = 3;       // 続けて同じならその値に決める(30ms)
const uint32_t JACK_SETTLE_MS = 500;   // 挿してから落ち着くまで(挿す途中は接点がこすれて値が飛ぶ)
const uint32_t JACK_OUT_MS  = 300;     // 「挿していない」がこれだけ続いたら抜いた
const uint32_t JACK_MULTI_MS = 400;    // 1つボタン: 離してからこの間に次が無ければ、押した数で決める
const uint32_t JACK_LONG_MS = 1000;    // 1つボタン: これより長く押したのは数えない
const uint32_t JACK_REP_FIRST_MS = 400, JACK_REP_MS = 150;   // 音量: 押し続けたときの繰り返し
const int JC_NONE = 0, JC_MIC = 1, JC_VDN = 2, JC_VUP = 3, JC_LOW = 4;
const char* const JC_NAMES[] = { "なし", "4極(ふだん)", "音量-", "音量+", "ボタン/3極" };
const int JK_NONE = 0, JK_SETTLE = 1, JK_4 = 2, JK_3 = 3;
const char* const JK_NAMES[] = { "挿していない", "挿した(落ち着くのを待つ)", "4極", "3極" };
const int JA_PLAY = 0, JA_NEXT = 1, JA_PREV = 2, JA_VUP = 3, JA_VDN = 4;
const char* const JA_NAMES[] = { "再生・一時停止", "次の曲", "前の曲", "音量+", "音量-" };
int      jackKind = JK_NONE;
int      jackCls = JC_NONE, jackCand = JC_NONE, jackCandN = 0;
uint32_t jackMv = 0, jackAt = 0, jackClsAt = 0, jackKindAt = 0;
uint32_t jackDownAt = 0, jackRelAt = 0, jackRepAt = 0;
int      jackPress = 0;
uint32_t jackLogUntil = 0, jackLogAt = 0;
uint32_t jackMinMv = UINT32_MAX, jackMaxMv = 0;   // jack log の間の最小・最大
uint32_t jackKeys = 0, jackPauses = 0;

int jackClassify(uint32_t mv) {
  if (mv >= JACK_NONE_MV) return JC_NONE;
  if (mv >= JACK_MIC_MV)  return JC_MIC;
  if (mv >= JACK_VDN_MV)  return JC_VDN;
  if (mv >= JACK_VUP_MV)  return JC_VUP;
  return JC_LOW;
}

void jackReport() {
  Serial.printf("[シリアル] 有線イヤホン=%s 出力=%s  IO35=%lu mV(%s) ジャック=%s  ボタン %lu 回・抜いて止めた %lu 回\n",
                JACK_NAMES[setJack], outputMode == OUT_WIRED ? "有線" : "BT", (unsigned long)jackMv, JC_NAMES[jackCls],
                JK_NAMES[jackKind], (unsigned long)jackKeys, (unsigned long)jackPauses);
  Serial.printf("  見分ける値: なし ≥%lu / 4極 ≥%lu / 音量- ≥%lu / 音量+ ≥%lu / それ未満 ボタン・3極(mV)\n",
                (unsigned long)JACK_NONE_MV, (unsigned long)JACK_MIC_MV, (unsigned long)JACK_VDN_MV, (unsigned long)JACK_VUP_MV);
}

// ボタンで決まった操作(BT イヤホンのボタン handleAvrc と同じ動き。ロック中も効く)
void jackKey(int a) {
  bool on = setJack == JACK_ALL, wired = rxMode || outputMode == OUT_WIRED;   // step154: 受信機はいつも有線
  Serial.printf("有線イヤホン: %s%s\n", JA_NAMES[a], !on ? " → 設定で使わない" : (!wired && !alRing) ? " → 出力が BT なので無視" : "");
  if (!on) return;
  if (!wired && !alRing) return;
  jackKeys++;
  lastInputAt = millis();
  if (alRing) { alStop(false); return; }   // step141 のアラームを止める
  if (rxMode) { rxRemote(a); return; }     // step154: スマホへ
  switch (a) {
    case JA_PLAY: paused = !paused; break;
    case JA_NEXT: goNext(); break;
    case JA_PREV: goPrev(); break;
    case JA_VUP:  setVolume(volume + VOL_STEP); break;
    case JA_VDN:  setVolume(volume - VOL_STEP); break;
  }
}

void jackUnplug() {
  int was = jackKind;
  jackKind = JK_NONE;
  jackPress = 0;
  bool act = setJack != JACK_OFF && (rxMode ? rxPlaying() : outputMode == OUT_WIRED && !paused) && !alRing;   // step154: 受信機
  Serial.printf("有線イヤホン: 抜きました(%s)%s\n", JK_NAMES[was], act ? " → 一時停止" : "");
  if (!act) return;
  if (rxMode) rxRemote(JA_PLAY);       // step154: スマホの再生を止める(鳴っているときだけ来る)
  else paused = true;
  jackPauses++;
  lastInputAt = millis();
}

// 4極のときのボタン(c = 決まった値、changed = 今変わった、prev = 前の値)
void jackButtons(int c, int prev, bool changed, uint32_t now) {
  if (changed) {
    if (c == JC_LOW) jackDownAt = now;
    else if (prev == JC_LOW && c == JC_MIC) {   // 1つボタンを離した(NONE へは抜く途中なので数えない)
      if (now - jackDownAt < JACK_LONG_MS) { jackPress++; jackRelAt = now; }
      else Serial.println("有線イヤホン: ボタンの長押し(何もしない)");
    }
    if (c == JC_VUP || c == JC_VDN) {
      jackKey(c == JC_VUP ? JA_VUP : JA_VDN);
      jackRepAt = now + JACK_REP_FIRST_MS;
    }
  } else if ((c == JC_VUP || c == JC_VDN) && (int32_t)(now - jackRepAt) >= 0) {
    jackKey(c == JC_VUP ? JA_VUP : JA_VDN);
    jackRepAt = now + JACK_REP_MS;
  }
  if (jackPress > 0 && c == JC_MIC && now - jackRelAt >= JACK_MULTI_MS) {
    int k = jackPress;
    jackPress = 0;
    jackKey(k == 1 ? JA_PLAY : k == 2 ? JA_NEXT : JA_PREV);   // 4回以上も 前の曲
  }
}

// loop から毎回呼ぶ(中で 10ms ごとに読む)
void jackTick() {
  uint32_t now = millis();
  if (now - jackAt < JACK_TICK_MS) return;
  jackAt = now;
  jackMv = analogReadMilliVolts(JACK_ADC);
  if (jackLogUntil) {
    if (jackMv < jackMinMv) jackMinMv = jackMv;
    if (jackMv > jackMaxMv) jackMaxMv = jackMv;
    if (now - jackLogAt >= 100) {
      jackLogAt = now;
      Serial.printf("[jack] %lu mV(%s) 最小 %lu 最大 %lu  %s\n", (unsigned long)jackMv, JC_NAMES[jackClassify(jackMv)],
                    (unsigned long)jackMinMv, (unsigned long)jackMaxMv, JK_NAMES[jackKind]);
      jackMinMv = UINT32_MAX; jackMaxMv = 0;
    }
    if ((int32_t)(now - jackLogUntil) >= 0) { jackLogUntil = 0; Serial.println("[jack] 終わり"); }
  }
  int c = jackClassify(jackMv);
  if (c != jackCand) { jackCand = c; jackCandN = 1; }
  else if (jackCandN < JACK_SAME) jackCandN++;
  if (jackCandN < JACK_SAME) return;   // まだ決まらない
  int prev = jackCls;
  bool changed = c != prev;
  if (changed) { jackCls = c; jackClsAt = now; }
  if (c == JC_NONE) {
    if (jackKind != JK_NONE && now - jackClsAt >= JACK_OUT_MS) jackUnplug();
    return;
  }
  if (jackKind == JK_NONE) {           // 挿した
    jackKind = JK_SETTLE;
    jackKindAt = now;
    jackPress = 0;
    return;
  }
  if (jackKind == JK_SETTLE) {
    if (changed) jackKindAt = now;      // 落ち着くまで待ち直す
    if (now - jackKindAt < JACK_SETTLE_MS) return;
    jackKind = c == JC_LOW ? JK_3 : JK_4;
    Serial.printf("有線イヤホン: 挿しました(%s、%lu mV)\n", JK_NAMES[jackKind], (unsigned long)jackMv);
    return;
  }
  if (jackKind == JK_3) {               // 3極は 0V のまま。ボタンを押したまま挿した 4極なら、離すとマイクの値になる
    if (c == JC_MIC) { jackKind = JK_4; Serial.println("有線イヤホン: 4極でした(ボタンを押したまま挿した)"); }
    return;
  }
  jackButtons(c, prev, changed, now);
}

// ---------------- BT機器 ----------------

bool sameAddr(const uint8_t* a, const uint8_t* b) {
  return memcmp(a, b, ESP_BD_ADDR_LEN) == 0;
}

// 名前を写す。入りきらなければ UTF-8 の文字の切れ目で切る
void copyBtName(char* dst, const char* src) {
  size_t n = strlen(src);
  if (n >= (size_t)BT_NAME_BYTES) {
    n = BT_NAME_BYTES - 1;
    while (n > 0 && ((uint8_t)src[n] & 0xC0) == 0x80) n--;   // 続きのバイトなら、文字の頭まで戻る
  }
  memcpy(dst, src, n);
  dst[n] = 0;
}

// 覚えている機器の番号(無ければ -1)。btMux を取ってから呼ぶ
int btSavedIndex(const uint8_t* addr) {
  for (int i = 0; i < btSavedCount; i++) {
    if (sameAddr(btSaved[i].addr, addr)) return i;
  }
  return -1;
}

// step37: 覚えている機器の i 番目のアドレスを out に写して、覚えている台数を返す(BT のタスクから呼ぶ)
int btSavedAddr(int i, uint8_t* out) {
  portENTER_CRITICAL(&btMux);
  int n = btSavedCount;
  if (i >= 0 && i < n) memcpy(out, btSaved[i].addr, ESP_BD_ADDR_LEN);
  portEXIT_CRITICAL(&btMux);
  return n;
}

// 画面に出す名前(名前を知らせない機器はアドレスの後ろ半分)
String btLabel(const BtDev& d) {
  if (d.name[0]) return String(d.name);
  char buf[32];
  snprintf(buf, sizeof(buf), "(名前なし) %02X:%02X:%02X", d.addr[3], d.addr[4], d.addr[5]);
  return String(buf);
}

const char* absVolText(uint8_t v) {
  return v == AV_YES ? "対応" : v == AV_NO ? "非対応" : "まだ分からない";
}

// step148: BT のタスクから(app_gap_callback の DISC_RES)。続けて呼ばれる btFoundCallback が使う
void btNoteCod(const uint8_t* addr, uint32_t cod) {
  portENTER_CRITICAL(&btMux);
  memcpy(btDiscAddr, addr, ESP_BD_ADDR_LEN);
  btDiscCod = cod;
  portEXIT_CRITICAL(&btMux);
}

// step148: 音を送る側の機器か(Class of Device の大きな分類 1 = PC、2 = 電話)。0 = ちがう、1 = PC、2 = スマホ
int btSenderKind(uint32_t cod) {
  if (cod == 0 || !esp_bt_gap_is_valid_cod(cod)) return 0;
  uint32_t major = esp_bt_gap_get_cod_major_dev(cod);
  if (major == ESP_BT_COD_MAJOR_DEV_COMPUTER) return 1;
  if (major == ESP_BT_COD_MAJOR_DEV_PHONE) return 2;
  return 0;
}

const char* btCodText(uint32_t cod) {
  if (cod == 0) return "不明";
  switch (esp_bt_gap_get_cod_major_dev(cod)) {
    case ESP_BT_COD_MAJOR_DEV_COMPUTER: return "PC";
    case ESP_BT_COD_MAJOR_DEV_PHONE:    return "スマホ";
    case ESP_BT_COD_MAJOR_DEV_AV:       return "オーディオ";
    case ESP_BT_COD_MAJOR_DEV_WEARABLE: return "身につける";
    default:                            return "そのほか";
  }
}

// BT のタスクから呼ばれる: 機器が見つかった(ペアリング待ちの、音を出す機器だけ)。
// 見つかった機器の一覧に入れ、つなぐ機器なら true を返す(ライブラリがつなぐ)
bool btFoundCallback(const char* name, esp_bd_addr_t addr, int rssi) {
  bool want = false;
  portENTER_CRITICAL(&btMux);
  uint32_t now = millis();
  int k = -1;
  for (int i = 0; i < btScanCount; i++) {
    if (sameAddr(btScan[i].addr, addr)) { k = i; break; }
  }
  if (k < 0) {
    if (btScanCount < BT_SCAN_MAX) {
      k = btScanCount++;
    } else {
      k = 0;                             // いっぱいなら、一番前に見つかったものと入れ替える
      for (int i = 1; i < btScanCount; i++) {
        if ((int32_t)(btScan[i].seenAt - btScan[k].seenAt) < 0) k = i;
      }
    }
    memcpy(btScan[k].addr, addr, ESP_BD_ADDR_LEN);
    btScan[k].absVol = AV_UNKNOWN;
    btScanCod[k] = 0;
  }
  if (sameAddr(btDiscAddr, addr)) btScanCod[k] = btDiscCod;   // step148: 直前の DISC_RES の分類
  copyBtName(btScan[k].name, name);
  btScan[k].rssi = (int8_t)constrain(rssi, -127, 0);
  btScan[k].seenAt = now;
  btVersion = btVersion + 1;
  if (!a2dp_source.manualOff) {
    if (btSavedCount > 0) want = btSavedIndex(addr) >= 0;                        // 覚えている機器のどれか
    else want = strncmp(name, BT_DEVICE_NAME, strlen(BT_DEVICE_NAME)) == 0;    // まだ覚えていなければ名前で
  }
  if (want) btPeer = btScan[k];
  portEXIT_CRITICAL(&btMux);
  return want;
}

// 覚えている機器を ESP32 の中のフラッシュに書く
void saveBtDevices() {
  BtDev copy[BT_SAVED_MAX];
  portENTER_CRITICAL(&btMux);
  int n = btSavedCount;
  memcpy(copy, btSaved, sizeof(BtDev) * n);
  portEXIT_CRITICAL(&btMux);
  Preferences pref;
  if (!pref.begin("btdev", false)) {
    Serial.println("BT機器を保存できませんでした");
    return;
  }
  pref.putUChar("n", n);
  for (int i = 0; i < n; i++) {
    char key[4];
    snprintf(key, sizeof(key), "d%d", i);
    pref.putBytes(key, &copy[i], sizeof(BtDev));
  }
  pref.end();
}

// 起動時(BT を始める前)に読む
void loadBtDevices() {
  Preferences pref;
  if (!pref.begin("btdev", true)) {      // まだ一度も保存していない
    Serial.printf("覚えている BT 機器はありません(%s を探します)\n", BT_DEVICE_NAME);
    return;
  }
  int n = min((int)pref.getUChar("n", 0), BT_SAVED_MAX);
  int c = 0;
  for (int i = 0; i < n; i++) {
    char key[4];
    snprintf(key, sizeof(key), "d%d", i);
    if (pref.getBytesLength(key) != sizeof(BtDev)) continue;
    if (pref.getBytes(key, &btSaved[c], sizeof(BtDev)) != sizeof(BtDev)) continue;
    btSaved[c].name[BT_NAME_BYTES - 1] = 0;
    c++;
  }
  pref.end();
  btSavedCount = c;
  Serial.printf("覚えている BT 機器: %d 台\n", c);
  for (int i = 0; i < c; i++) {
    Serial.printf("  %s(絶対音量: %s)\n", btLabel(btSaved[i]).c_str(), absVolText(btSaved[i].absVol));
  }
}

// つながった機器を覚える(一番前に置く。いっぱいなら一番古い機器を忘れる)
void rememberBtDevice(const BtDev& d) {
  portENTER_CRITICAL(&btMux);
  BtDev e = d;
  int k = btSavedIndex(d.addr);
  if (k >= 0) {
    e.absVol = btSaved[k].absVol;       // 前に調べた結果は残す
    if (!d.name[0]) memcpy(e.name, btSaved[k].name, BT_NAME_BYTES);
  } else {
    e.absVol = AV_UNKNOWN;
    k = min(btSavedCount, BT_SAVED_MAX - 1);
    if (btSavedCount < BT_SAVED_MAX) btSavedCount++;
  }
  for (int i = k; i > 0; i--) btSaved[i] = btSaved[i - 1];
  btSaved[0] = e;
  btVersion = btVersion + 1;
  portEXIT_CRITICAL(&btMux);
  saveBtDevices();
}

void forgetBtDevice(const uint8_t* addr) {
  portENTER_CRITICAL(&btMux);
  int k = btSavedIndex(addr);
  if (k >= 0) {
    for (int i = k; i < btSavedCount - 1; i++) btSaved[i] = btSaved[i + 1];
    btSavedCount--;
    btVersion = btVersion + 1;
  }
  portEXIT_CRITICAL(&btMux);
  if (k >= 0) {
    saveBtDevices();
    esp_bd_addr_t a;                   // step168: ペアリングの鍵も消す(次は番号からやり直せる)
    memcpy(a, addr, ESP_BD_ADDR_LEN);
    esp_bt_gap_remove_bond_device(a);
  }
}

// 今つながっている機器の、絶対音量の対応を覚える
void setConnAbsVol(uint8_t v) {
  if (!btConnKnown || btConn.absVol == v) return;
  btConn.absVol = v;
  bool changed = false;
  portENTER_CRITICAL(&btMux);
  int k = btSavedIndex(btConn.addr);
  if (k >= 0 && btSaved[k].absVol != v) {
    btSaved[k].absVol = v;
    btVersion = btVersion + 1;
    changed = true;
  }
  portEXIT_CRITICAL(&btMux);
  if (changed) {
    saveBtDevices();
    Serial.printf("%s は絶対音量に%sと覚えました\n", btLabel(btConn).c_str(), absVolText(v));
  }
}

uint8_t connAbsVol() {
  return btConnKnown ? btConn.absVol : AV_UNKNOWN;
}

// 0: 探している / つなごうとしている、1: 手動で切断中、2: つながっている、3: 有線なので休んでいる(step146)
int btState() {
  if (a2dp_source.is_connected()) return 2;
  if (a2dp_source.restOn && !a2dp_source.manualOff && !a2dp_source.searching() && !a2dp_source.connecting()) return 3;
  return a2dp_source.manualOff ? 1 : 0;
}

// つながった・切れたを見て、つながった機器を覚える(loop から呼ぶ。updateBtVolume より前に)
void updateBtDevices() {
  static bool wasConn = false;
  bool conn = a2dp_source.is_connected();
  if (conn == wasConn) return;
  wasConn = conn;
  if (!conn) {
    if (btConnKnown) Serial.printf("BT が切れました: %s\n", btLabel(btConn).c_str());
    btConnKnown = false;
    return;
  }
  uint8_t addr[ESP_BD_ADDR_LEN];
  a2dp_source.peerAddr(addr);
  BtDev d;
  memset(&d, 0, sizeof(d));
  memcpy(d.addr, addr, ESP_BD_ADDR_LEN);
  // 名前は、つなごうとした機器 → 覚えている機器 → 見つかった機器 の順に探す
  portENTER_CRITICAL(&btMux);
  if (sameAddr(btPeer.addr, addr)) {
    memcpy(d.name, btPeer.name, BT_NAME_BYTES);
  } else {
    int k = btSavedIndex(addr);
    if (k >= 0) memcpy(d.name, btSaved[k].name, BT_NAME_BYTES);
    for (int i = 0; k < 0 && i < btScanCount; i++) {
      if (sameAddr(btScan[i].addr, addr)) { memcpy(d.name, btScan[i].name, BT_NAME_BYTES); break; }
    }
  }
  portEXIT_CRITICAL(&btMux);
  rememberBtDevice(d);
  portENTER_CRITICAL(&btMux);
  btConn = btSaved[0];
  portEXIT_CRITICAL(&btMux);
  btConnKnown = true;
  Serial.printf("BT 接続: %s(絶対音量: %s)\n", btLabel(btConn).c_str(), absVolText(btConn.absVol));
}

// 一覧の行を作り直す(1行目・覚えている機器・見つかった機器(電波の強い順))
void refreshBtRows() {
  btRowCount = 0;
  btRows[btRowCount++] = BtRow{BR_ACTION, 0};
  portENTER_CRITICAL(&btMux);
  uint32_t now = millis();
  for (int i = 0; i < btScanCount; ) {   // しばらく見つからない機器を外す
    if ((int32_t)(now - btScan[i].seenAt) > (int32_t)BT_SCAN_KEEP_MS) {
      btScanCount--;
      btScan[i] = btScan[btScanCount];
      btScanCod[i] = btScanCod[btScanCount];   // step148
    } else i++;
  }
  for (int i = 0; i < btSavedCount; i++) btRows[btRowCount++] = BtRow{BR_SAVED, (uint8_t)i};
  int first = btRowCount;
  for (int i = 0; i < btScanCount; i++) {
    if (btSavedIndex(btScan[i].addr) >= 0) continue;   // 覚えている機器は上に出ているので出さない
    int j = btRowCount++;
    // step148: 送る側(スマホ・PC)は下にまとめる。同じ組の中は電波の強い順
    bool snd = btSenderKind(btScanCod[i]) != 0;
    while (j > first) {
      int p = btRows[j - 1].idx;
      bool ps = btSenderKind(btScanCod[p]) != 0;
      if (!(ps && !snd) && !(ps == snd && btScan[p].rssi < btScan[i].rssi)) break;
      btRows[j] = btRows[j - 1];
      j--;
    }
    btRows[j] = BtRow{BR_SCAN, (uint8_t)i};
  }
  portEXIT_CRITICAL(&btMux);
}

// i 行目の機器を写す(機器の行でなければ false)
bool btRowDev(int i, BtDev& out) {
  if (i < 0 || i >= btRowCount || btRows[i].kind == BR_ACTION) return false;
  portENTER_CRITICAL(&btMux);
  out = btRows[i].kind == BR_SAVED ? btSaved[btRows[i].idx] : btScan[btRows[i].idx];
  portEXIT_CRITICAL(&btMux);
  return true;
}

uint32_t lastVolSendAt = 0;            // 最後にイヤホンへ音量を送った時刻(loop だけが使う)

// 本体の音量をESP32側に設定し、BT接続中ならイヤホンへも送る(絶対音量に対応していないイヤホンでは無視される)
void sendVolumeToEarphone() {
  a2dp_source.setLocalVolume(volume);
  if (a2dp_source.is_connected()) {
    esp_avrc_ct_send_set_absolute_volume_cmd(0, volume);
    lastVolSendAt = millis();
  }
}

// BTの音量の管理(loop から呼ぶ。step7 と同じ)。
// 絶対音量に対応したイヤホンは、自分の音量が変わるとその値を知らせてくる(earphoneVolumeCount が増える)
void updateBtVolume() {
  static bool     wasConn = false;
  static uint32_t connAt  = 0;
  static bool     volSent = false;
  static uint32_t passAt  = 0;         // 0以外なら、この時刻にESP32側の音量調整を止める
  static uint32_t lastCount = 0;
  static bool     gotFirst = false;    // この接続で、イヤホンから音量が届いた
  static bool     capChecked = false;  // この接続で、イヤホンができることを調べた
  bool conn = a2dp_source.is_connected();
  uint32_t now = millis();
  if (conn != wasConn) {
    wasConn = conn;
    connAt = now;
    volSent = false;
    passAt = 0;
    gotFirst = false;
    capChecked = false;
    btVolume.earphoneDoesVolume = false;   // 別のイヤホンかもしれないので、つながるたびに判断し直す
  }
  if (!conn) return;

  // 接続が落ち着いたら本体の音量を送る(イヤホンが前回の大きい音量のままでも、小さく始めるため)
  if (!volSent && now - connAt >= VOL_SEND_DELAY_MS) {
    volSent = true;
    sendVolumeToEarphone();
    // step13: 前に絶対音量に対応していた機器なら、イヤホンからの知らせを待たずに ESP32 側の音量調整を止める
    if (!gotFirst && passAt == 0 && connAbsVol() == AV_YES) {
      Serial.println("絶対音量に対応していると覚えている機器なので、知らせを待たずにイヤホン側の音量に任せます");
      passAt = (now + VOL_PASS_DELAY_MS) | 1;   // 0は「予定なし」なので避ける(1ms遅れるだけ)
    }
  }
  if (passAt != 0 && (int32_t)(now - passAt) >= 0) {
    passAt = 0;
    btVolume.earphoneDoesVolume = true;
    Serial.println("イヤホンが絶対音量に対応しています。音量はイヤホン側で変え、ESP32側では音を小さくしません");
  }
  // イヤホンができることの返事が来たら、音量の知らせに対応していない機器を「非対応」と覚える
  if (!capChecked) {
    int cap = a2dp_source.volNotifyCap();
    if (cap != 0) {
      capChecked = true;
      if (cap == 2) setConnAbsVol(AV_NO);
    }
  }

  uint32_t count = a2dp_source.earphoneVolumeCount;
  if (count == lastCount) return;
  lastCount = count;
  int btVol = a2dp_source.earphoneVolume;

  if (!gotFirst) {
    // 初めて値が届いた = 絶対音量に対応している。届いた値(イヤホンの今の音量)は使わず、本体の音量を送り返す
    gotFirst = true;
    setConnAbsVol(AV_YES);
    Serial.printf("イヤホンから音量 %d が届きました。本体の音量 %d をイヤホンへ送ります\n", btVol, (int)volume);
    sendVolumeToEarphone();
    if (!btVolume.earphoneDoesVolume && passAt == 0) passAt = (now + VOL_PASS_DELAY_MS) | 1;
    return;
  }
  // 送った直後の知らせは、こちらが送った値への反応なので使わない
  if (now - lastVolSendAt < VOL_ECHO_MS) return;
  if (outputMode == OUT_WIRED && !AVRC_IN_WIRED) return;   // 有線中は無視する
  if (btVol == volume) return;
  if (btVol > volLimit()) {            // step48: 上限より上げられたら、上限で止めてイヤホンへ送り返す
    Serial.printf("イヤホン側で音量が %d に上げられましたが、上限 %d にします\n", btVol, volLimit());
    setVolume(volLimit());
    return;
  }
  Serial.printf("イヤホン側で音量が変わりました: %d → %d\n", (int)volume, btVol);
  volume = btVol;
  a2dp_source.setLocalVolume(volume);  // イヤホンへは送り返さない
}

// ---------------- イコライザー(step21、loop から呼ぶ) ----------------

bool eqIsFlat() {
  for (int k = 0; k < eq::BANDS; k++) if (eqGain[k] != 0) return false;
  return true;
}

// この値にする。step22: 係数をここ(loop)で作り、出力側が次に音を出すときから効く(バッファの遅れはない)
void eqApply(const int8_t* g) {
  for (int k = 0; k < eq::BANDS; k++) eqGain[k] = g[k];
  int8_t gg[eq::BANDS];
  for (int k = 0; k < eq::BANDS; k++) gg[k] = g[k];
  int next = 1 - eqSlotIdx;
  uint32_t t0 = micros();
  eq::design(gg, eqSlot[next], rxMode ? (double)rxRate : 44100.0);   // step154: 受信機は受けている周波数で
  uint32_t us = micros() - t0;
  eqSlotIdx = next;                    // 書いてから切り替え、
  eqVer = eqVer + 1;                   // そのあと増やす
  Serial.printf("イコライザーを変えました: %d %d %d %d %d dB  プリアンプ %.1fdB(%luµs)\n", gg[0], gg[1], gg[2], gg[3], gg[4],
                eqSlot[next].preDb10 / 10.0f, (unsigned long)us);
}

// step22: 出力側(BT のコールバック・i2sTask)で、出す直前の音にイコライザーをかける
void eqOutput(int16_t* lr, size_t frames) {
  uint32_t v = eqVer;
  if (v != eqUsedVer) {                // loop が係数を作り直した
    eq::Coefs c;
    do {                               // 写している間に loop がまた変えたら、写し直す
      v = eqVer;
      c = eqSlot[eqSlotIdx];
    } while (v != eqVer);
    eq::use(c);
    eqUsedVer = v;
  }
  if (frames == 0) return;
  uint32_t t0 = micros();
  eq::process(lr, frames);
  tmEq = tmEq + (micros() - t0);
  // step26: スリープタイマーの最後の30秒は、だんだん小さくする(音量の設定は変えない)
  int32_t g = sleepGain;
  if (g < 32768) {
    for (size_t i = 0; i < frames * 2; i++) lr[i] = (int16_t)(((int32_t)lr[i] * g) >> 15);
  }
  // step33: スペクトラム・波形のため、出す音をモノラルにして写す(出しているときだけ)
  if (vizTap && vizRing) {             // step40: vizRing は PSRAM
    uint32_t w = vizW;
    for (size_t i = 0; i < frames; i++)
      vizRing[(w + i) & (VIZ_RING - 1)] = (int16_t)(((int32_t)lr[2 * i] + lr[2 * i + 1]) >> 1);
    vizW = w + frames;
  }
  // step140: LED の「曲に合わせて」のため、低い音の大きさを見る(4フレームに 1つ。その役目があるときだけ)
  if (ledTap) {
    static int32_t lp = 0;
    int32_t pk = 0;
    for (size_t i = 0; i < frames; i += 4) {
      lp += ((((int32_t)lr[2 * i] + lr[2 * i + 1]) << 3) - lp) >> 4;   // 約 110Hz より上を落とす(16倍の値)
      int32_t a = lp < 0 ? -lp : lp;
      if (a > pk) pk = a;
    }
    if (pk > ledPeak) ledPeak = pk;
  }
}

// step80: BPM を決める画面のクリック音。出力側(BT のコールバック・i2sTask)で、出す直前の音に混ぜる。
//   拍の位置は曲の位置(playedBytes)から作るので、BT の遅れがあっても曲の音とずれない
volatile bool  clickOn  = false;       // loop が決める(BPM の画面で、クリック音がオンで、BPM があるとき)
const int   CLICK_LEN = 900;           // 1回の長さ(フレーム、約20ms)
const float CLICK_AMP = 9000.0f;       // 大きさ(音量を掛ける前)
// lr: 今 出す frames フレーム。advancePlayed の後に呼ぶ(playedBytes = このかたまりの終わりの位置)
// step81: BPM の画面の波形。出す音の、曲の位置 ENV_BIN フレームごとの一番大きい音を bpmEnv に書く
//   (同じ点に 2回かかったら大きい方。値は √ で縮めて 1〜255)
void bpmEnvCapture(const int16_t* lr, size_t frames) {
  uint8_t* e = bpmEnv;
  if (!e || frames == 0) return;
  const uint32_t step = (uint32_t)playSpeed * 65536u / 100u;   // 出す 1フレームで曲が進む量(16ビットの小数)
  const uint64_t end = (uint64_t)(playedBytes / 4) << 16;
  const uint64_t span = (uint64_t)step * frames;
  uint64_t pos = end > span ? end - span : 0;
  uint32_t bin = (uint32_t)(pos >> 16) / ENV_BIN;
  int pk = 0;
  for (size_t i = 0; i < frames; i++, pos += step) {
    uint32_t b = (uint32_t)(pos >> 16) / ENV_BIN;
    if (b != bin) {
      if (bin < ENV_MAX) { uint8_t q = (uint8_t)min(255, 1 + (int)(sqrtf((float)pk) * 1.4f)); if (q > e[bin]) e[bin] = q; }
      bin = b;
      pk = 0;
    }
    int v = ((int)lr[2 * i] + lr[2 * i + 1]) / 2;
    if (v < 0) v = -v;
    if (v > pk) pk = v;
  }
  if (bin < ENV_MAX) { uint8_t q = (uint8_t)min(255, 1 + (int)(sqrtf((float)pk) * 1.4f)); if (q > e[bin]) e[bin] = q; }
}

void clickMix(int16_t* lr, size_t frames) {
  if (bpmEnvOn) bpmEnvCapture(lr, frames);   // step81: クリックを混ぜる前の音で波形
  if (!clickOn || frames == 0) return;
  const BpmMap& m = clickMap;                      // step82: 区間ごとの BPM
  if (m.n <= 0) return;
  const float sp = playSpeed / 100.0f;             // 出す 1フレームで曲が進む量
  const float end = (float)(playedBytes / 4);
  const float start = end - frames * sp;
  const float from0 = start - CLICK_LEN * sp;      // ここより後に始まる拍は、このかたまりにかかる
  for (int sg = 0; sg < m.n; sg++) {
   const float st = m.t[sg] * 44100.0f;           // 区間の始まり(曲のフレーム)
   const float en = sg + 1 < m.n ? m.t[sg + 1] * 44100.0f : 3.0e9f;
   if (sg > 0 && st >= end) break;
   if (en <= from0) continue;
   const float per = 44100.0f * 60.0f / m.b[sg];  // 1拍のフレーム数(曲の中)
   const float lo = sg == 0 ? from0 : max(from0, st);
   for (long b = (long)ceilf((lo - st) / per);; b++) {
    float bp = st + b * per;                       // この拍の曲の位置
    if (bp >= end || bp >= en - 0.5f) break;
    int i0 = (int)ceilf((bp - start) / sp);        // この拍が鳴り始める出力のフレーム(負なら前のかたまりから続いている)
    if (i0 + CLICK_LEN <= 0) continue;
    const int mt = m.m[sg];
    bool bar = ((b % mt) + mt) % mt == 0;          // 区間の始まりは小節の頭(拍子ごと)
    float w = 2.0f * (float)M_PI * (bar ? 2000.0f : 1000.0f) / 44100.0f;
    int from = i0 < 0 ? 0 : i0, to = i0 + CLICK_LEN < (int)frames ? i0 + CLICK_LEN : (int)frames;
    for (int i = from; i < to; i++) {
      int d = i - i0;
      float e = 1.0f - (float)d / CLICK_LEN;
      int32_t s = (int32_t)(CLICK_AMP * e * e * sinf(w * d));
      for (int c = 0; c < 2; c++) {
        int32_t v = lr[2 * i + c] + s;
        lr[2 * i + c] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
      }
    }
   }
  }
}

void eqSetPreset(int p) {
  eqPreset = constrain(p, 0, EQ_PRESET_COUNT - 1);
  eqApply(eqPreset == EQ_CUSTOM ? eqCustom : EQ_PRESETS[eqPreset]);
  Serial.printf("イコライザー: %s\n", EQ_NAMES[eqPreset]);
}

// バンド k を d だけ変える(-12〜+12dB)。変えたら「カスタム」になる
void eqStep(int k, int d) {
  int v = constrain((int)eqGain[k] + d, -eq::GAIN_MAX, eq::GAIN_MAX);
  if (v == eqGain[k]) return;
  for (int j = 0; j < eq::BANDS; j++) eqCustom[j] = eqGain[j];
  eqCustom[k] = v;
  eqPreset = EQ_CUSTOM;
  eqApply(eqCustom);
  Serial.printf("イコライザー: %uHz %+ddB\n", eq::FREQS[k], v);
}

// ---------------- 一覧画面 ----------------

// step20: 一番上のメニュー
// step90: シャッフル・リピート・スリープタイマーは 設定 > 再生 へ移した
const int MENU_ITEMS   = 6;
const int MENU_SONGS   = 0;            // 「曲を選ぶ >」
const int MENU_SOUND   = 1;            // 「音の調整 >」
const int MENU_BT      = 2;            // 「BT機器 >」
const int MENU_LISTEN  = 3;            // step173: 「聴いた時間 >」
const int MENU_SETTINGS = 4;           // step23: 「設定 >」
const int MENU_POWER   = 5;            // 「電源を切る」
// step23: 「情報」の行
const int INFO_ITEMS   = 14;
const int INFO_SDFMT   = 13;           // step62: SD カードを初期化(決定を 2回。一番下)
const int INFO_VER     = 0;
const int INFO_FWUP    = 1;            // step50: SD から更新(決定を 2回)
const int INFO_BAT     = 2;
const int INFO_SDSIZE  = 3;
const int INFO_SDUSED  = 4;            // 決定で調べる
const int INFO_SONGS   = 5;
const int INFO_CAT     = 6;            // step46: 目録(決定で作る・作り直す)
const int INFO_CATALL  = 7;            // step47: 目録を全部読み直す
const int INFO_RAM     = 8;
const int INFO_PSRAM   = 9;
const int INFO_BTNAME  = 10;
const int INFO_BTADDR  = 11;
const int INFO_BTCONN  = 12;
const int INFO_WIFI    = 14;           // step89: 「Wi-Fi モード」(SD と更新のページ。前は設定の行 SET_WIFI)
const int INFO_CLOCK   = 15;           // step135: 時計(RTC)の日時
const int INFO_RESET   = 16;           // step144: 最初の状態に戻す(決定を 2回。SD と更新の一番下)
const int INFO_LIC0    = 20;           // step145: ライセンスの行(INFO_LIC0 + k = LIC_LINES[k]、見るだけ)
// step145: ソースの場所(GitHub)。RPSL 2.1(e) と Exhibit A の Object Code Notice
const char* const LIC_URL_A = "github.com/";
const char* const LIC_URL_B = "YukichiDestroyer/";
const char* const LIC_URL_C = "esp32-music-player";
const char* const LIC_LINES[] = {
  "GPL v3 で配っています", "ソース(GPL v3・RPSL):", nullptr, nullptr, nullptr,
  "Helix DNA Client", "technology included.", "(c) RealNetworks, Inc.,", "1995-2002.", "All rights reserved.",
  "ほかの部品の著作権の表示は", "ソースの NOTICES.md に",
};
const int LIC_N = sizeof(LIC_LINES) / sizeof(LIC_LINES[0]);

// step89: 設定を小さなグループに分けた(前は 24行が 1列)。行の値は今までの SET_xxx(保存の仕方は変わらない)。
//   グループの行: SET_xxx の番号 / SE_GROUP + グループ(下のグループを開く)/ SE_INFO + ページ(情報の画面を開く)
//   step90: SE_PLAY + PR_xxx = 再生の行(シャッフル・リピート・スリープタイマー。決定で次の値へ)
const int SE_GROUP = 100, SE_INFO = 200, SE_PLAY = 300, SE_CLK = 400, SE_RX = 500;   // step151: SE_RX = BT 受信機モードに入る行   // step150: SE_CLK + CK_xxx = 時計の行
const int PR_SHUF = 0, PR_REP = 1, PR_SLEEP = 2, PR_AB = 3;   // step171
const int GS_TOP = 0, GS_SCREEN = 1, GS_SCRTIME = 2, GS_SOUND = 3, GS_XF = 4, GS_CTRL = 5, GS_POWER = 6, GS_PLAY = 7, GS_VIZ = 8, GS_LED = 9, GS_ALM = 10, GS_CLOCK = 11, GS_CAS = 12, GS_BT = 13, GS_REC = 14, GS_COUNT = 15;   // step172: レコード   // step168: Bluetooth   // step166: カセット   // step150: 時計   // step141: アラーム。   // step140: LED
const int IP_SDUP = 0, IP_INFO = 1, IP_LIC = 2, IP_COUNT = 3;   // step145: ライセンス
const int SG_MAX = 15;                 // step168: 14行。step166: 13行
//                 // step150: 一番上が 11行。step151: 12行
struct SetGroup { const char* name; int8_t parent; int8_t icon; uint8_t n; int16_t rows[SG_MAX]; };
const SetGroup SET_GROUPS[GS_COUNT] = {
  { "設定", -1, IC_GEAR, 15, { SE_GROUP + GS_PLAY, SE_GROUP + GS_ALM, SE_GROUP + GS_CLOCK, SE_RX, SE_GROUP + GS_SCREEN, SE_GROUP + GS_VIZ, SE_GROUP + GS_SOUND, SE_GROUP + GS_CAS, SE_GROUP + GS_REC, SE_GROUP + GS_BT, SE_GROUP + GS_CTRL,
                              SE_GROUP + GS_POWER, SE_INFO + IP_SDUP, SE_INFO + IP_INFO, SE_INFO + IP_LIC } },   // step145: ライセンス   // step90: 再生 > を一番上に。step94: 視覚化 >
  { "画面", GS_TOP, IC_SCREEN, 9, { SET_BL, SET_STYLE, SET_THEME, SET_ANIM, SET_ARTV, SET_BATV, SET_TOPC, SE_GROUP + GS_SCRTIME, SE_GROUP + GS_LED } },   // step140: LED >   // step135: 上に出すもの。step128: 動き   // step94: 視覚化の拍は「視覚化」へ
  { "画面の時間", GS_SCREEN, IC_MOON, 4, { SET_DIM, SET_OFF, SET_DIMU, SET_OFFU } },
  { "音", GS_TOP, IC_SPEAKER, 4, { SET_RG, SET_VLW, SET_VLB, SE_GROUP + GS_XF } },
  { "クロスフェード", GS_SOUND, IC_SPEAKER, 4, { SET_XF, SET_XFA, SET_XFB, SET_XFQ } },
  { "操作", GS_TOP, IC_KEYS, 6, { SET_KEYM, SET_BSWP, SET_SKS, SET_SKL, SET_FKEYS, SET_JACK } },   // step149: 有線イヤホン。step138: 十字キー・戻る・メニュー
  { "電源", GS_TOP, IC_POWER, 3, { SET_AUTO, SET_BLOG, SET_BTW } },   // step146: 有線のとき BT
  { "再生", GS_TOP, IC_PLAY, 4, { SE_PLAY + PR_SHUF, SE_PLAY + PR_REP, SE_PLAY + PR_AB, SE_PLAY + PR_SLEEP } },   // step90: メニューから移した
  { "視覚化", GS_TOP, IC_BARS, 4, { SET_VZF, SET_VZB, SET_GMF, SET_GMS } },   // step94: 棒の下がる速さ・拍の取り方。step98: 画面いっぱいの絵。step99: 絵の広げ方
  { "LED", GS_SCREEN, IC_SUN, 4, { SET_LEDM, SET_LEDB, SET_LEDG, SET_LEDR } },   // step140
  { "アラーム", GS_TOP, IC_CLOCK, 6, { SET_ALM, SET_ALH, SET_ALT, SET_ALV, SET_ALS, SET_ALK } },   // step141。step142: 鳴らすもの・アラーム音
  { "時計", GS_TOP, IC_CLOCK, 6, { SE_CLK + 0, SE_CLK + 1, SE_CLK + 2, SE_CLK + 3, SE_CLK + 4, SE_CLK + 5 } },   // step150: 年・月・日・時・分・合わせる
  { "カセット", GS_TOP, IC_CASSETTE, 6, { SET_CAS, SET_CASV, SET_CASG, SET_CASW, SET_CASF, SET_CASH } },   // step166。step167: 画面・ゆれ・サー音
  { "Bluetooth", GS_TOP, IC_BT, 2, { SET_BTIO, SET_BTL } },   // step168
  { "レコード", GS_TOP, IC_RECORD, 6, { SET_REC, SET_RECV, SET_RECG, SET_RECW, SET_RECF, SET_RECP } },   // step172
};
// 情報の画面の 2ページ(行は INFO_xxx)。SD と更新 = 決定で何かが起きる行、情報 = 見るだけの行
const int IP_MAX = 12;                 // step135: 時計の行で 1つ増えた
struct InfoPage { const char* name; int8_t icon; uint8_t n; int8_t rows[IP_MAX]; };
const InfoPage INFO_PAGES[IP_COUNT] = {
  { "SD と更新", IC_FOLDER, 6, { INFO_CAT, INFO_CATALL, INFO_FWUP, INFO_SDFMT, INFO_WIFI, INFO_RESET } },   // step144: 最初の状態に戻す
  { "情報", IC_INFO, 11, { INFO_VER, INFO_CLOCK, INFO_BAT, INFO_SDSIZE, INFO_SDUSED, INFO_SONGS, INFO_RAM, INFO_PSRAM,
                          INFO_BTNAME, INFO_BTADDR, INFO_BTCONN } },   // step135: 時計
  { "ライセンス", IC_INFO, 12, { INFO_LIC0, INFO_LIC0 + 1, INFO_LIC0 + 2, INFO_LIC0 + 3, INFO_LIC0 + 4, INFO_LIC0 + 5,
                                INFO_LIC0 + 6, INFO_LIC0 + 7, INFO_LIC0 + 8, INFO_LIC0 + 9, INFO_LIC0 + 10, INFO_LIC0 + 11 } },   // step145
};
int setGroup = GS_TOP;                 // 今開いている設定のグループ
int infoPage = IP_INFO;                // 今開いている情報のページ
int setRowId(int row) { return row >= 0 && row < SET_GROUPS[setGroup].n ? SET_GROUPS[setGroup].rows[row] : -1; }
int setRowOf(int id) {
  for (int r = 0; r < SET_GROUPS[setGroup].n; r++) if (SET_GROUPS[setGroup].rows[r] == id) return r;
  return 0;
}
// ---------------- step150: 本体で時刻を合わせる(設定 > 時計) ----------------
// 値は clkEd に持っておき、「この時刻に合わせる」で RTC と ESP32 の時計に書く(それまでは何も変えない)
const int CK_YEAR = 0, CK_MON = 1, CK_DAY = 2, CK_HOUR = 3, CK_MIN = 4, CK_SET = 5, CK_ROWS = 6;
rv::Time clkEd = { 2026, 1, 1, 0, 0, 0, 4, 0 };

int clkDays(int y, int m) {
  static const uint8_t D[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
  bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
  return D[m - 1] + (m == 2 && leap ? 1 : 0);
}

// グループを開いたとき: 今の時刻を写す(合っていなければ 2026/01/01 0:00)
void clkLoad() {
  if (rtcValid) {
    rv::fromEpoch((int64_t)time(nullptr), clkEd);
  } else {
    clkEd.year = 2026; clkEd.mon = 1; clkEd.day = 1; clkEd.hour = 0; clkEd.min = 0;
  }
  if (clkEd.year < 2000 || clkEd.year > 2099) clkEd.year = 2026;
  clkEd.sec = 0;
  clkEd.cs = 0;
  clkEd.wday = rv::weekday(clkEd.year, clkEd.mon, clkEd.day);
}

// k の行の値を d だけ動かす(年は端で止まる、ほかは反対側へ)
void clkStep(int k, int d) {
  switch (k) {
    case CK_YEAR: clkEd.year = constrain((int)clkEd.year + d, 2000, 2099); break;
    case CK_MON:  clkEd.mon  = (uint8_t)(((int)clkEd.mon - 1 + d + 1200) % 12 + 1); break;
    case CK_DAY: {
      int n = clkDays(clkEd.year, clkEd.mon);
      clkEd.day = (uint8_t)(((int)clkEd.day - 1 + d + n * 100) % n + 1);
      break;
    }
    case CK_HOUR: clkEd.hour = (uint8_t)(((int)clkEd.hour + d + 2400) % 24); break;
    case CK_MIN:  clkEd.min  = (uint8_t)(((int)clkEd.min + d + 6000) % 60); break;
    default: return;
  }
  int n = clkDays(clkEd.year, clkEd.mon);
  if (clkEd.day > n) clkEd.day = n;      // 3/31 → 2月 は 2/28(29)
  clkEd.wday = rv::weekday(clkEd.year, clkEd.mon, clkEd.day);
}

// 行の値の文字
String clkValueText(int k) {
  static const char* const WD[7] = { "日", "月", "火", "水", "木", "金", "土" };
  char b[24];
  switch (k) {
    case CK_YEAR: snprintf(b, sizeof(b), "%d", clkEd.year); break;
    case CK_MON:  snprintf(b, sizeof(b), "%d", clkEd.mon); break;
    case CK_DAY:  snprintf(b, sizeof(b), "%d(%s)", clkEd.day, WD[clkEd.wday % 7]); break;
    case CK_HOUR: snprintf(b, sizeof(b), "%d", clkEd.hour); break;
    case CK_MIN:  snprintf(b, sizeof(b), "%02d", clkEd.min); break;
    default: b[0] = 0; break;
  }
  return String(b);
}

// 「この時刻に合わせる」: 秒 0 で RTC に書いて、ESP32 の時計も合わせる
void clkApply() {
  if (!rtcFound) rtcFound = rv::present();
  if (!rtcFound) { showToast("時計が見つかりません"); return; }
  rv::Time w = clkEd;
  w.sec = 0;
  w.cs = 0;
  w.wday = rv::weekday(w.year, w.mon, w.day);
  if (!rv::writeTime(w) || !rtcLoad("本体で合わせた")) {
    showToast("時刻を合わせられませんでした");
    return;
  }
  char b[48];
  snprintf(b, sizeof(b), "時刻を合わせました %d:%02d", w.hour, w.min);
  showToast(b);
  clkLoad();
}

// シリアル clk
void clkCmd() {
  char a[24], b[24] = "-";
  rv::format(clkEd, a, sizeof(a));
  if (rtcValid) rtcText(b, sizeof(b), true);
  Serial.printf("[シリアル] 合わせる値 %s(曜日 %d)/ 今の時計 %s(時計 %s・%s)\n", a, clkEd.wday, b,
                rtcFound ? "あり" : "なし", rtcValid ? "合っている" : "合っていない");
}

int infoRowId(int row) { return row >= 0 && row < INFO_PAGES[infoPage].n ? INFO_PAGES[infoPage].rows[row] : -1; }
int infoRowOf(int id) {                // そのページに無ければ -1
  for (int r = 0; r < INFO_PAGES[infoPage].n; r++) if (INFO_PAGES[infoPage].rows[r] == id) return r;
  return -1;
}
// 「曲を選ぶ」の中
const int SONGS_ITEMS  = 10;
const int SONGS_FOLDER = 0;
const int SONGS_M3U    = 1;
const int SONGS_FAV    = 2;            // step158: お気に入り
const int SONGS_RECENT = 3;            // step160: 最近聞いた曲
const int SONGS_MOST   = 4;            // step160: よく聞く曲
const int SONGS_QUEUE  = 5;
const int SONGS_ARTIST = 6;            // step47: アーティストから選ぶ
const int SONGS_ALBUM  = 7;            // step47: アルバムから選ぶ
const int SONGS_JACKET = 8;            // step163: ジャケットから選ぶ
const int SONGS_FIND   = 9;            // step161: 曲を探す
// 「音の調整」の中
const int SOUND_ITEMS  = 3;
const int SOUND_SPEED  = 0;
const int SOUND_PITCH  = 1;
const int SOUND_EQ     = 2;            // step21: 「イコライザー >」
// step21: イコライザーの一覧
const int EQ_ROWS      = 2 + eq::BANDS;
const int EQ_ROW_PRESET = 0;           // 1〜5 行目がバンド、最後が「すべて 0 に戻す」
// step28: COL_EDIT(値を変えている行の背景)はテーマへ移した
const char* SUB_MARK   = ">";          // 下の階層がある行の右端に出す

String rowTag;                         // 行の右端に出す短い文字(rowText が入れる。無ければ空)
uint16_t rowTagCol = COL_LABEL;        // step23: rowTag の色(rowText が入れる)
int rowIcon = -1;                      // step30: 行の左に出すアイコン(IC_xxx。rowText が入れる。-1 なら無し)

int listCount() {
  switch (listKind) {
    case L_MENU:      return MENU_ITEMS;
    case L_SETTINGS:  return SET_GROUPS[setGroup].n;   // step89: 今のグループの行
    case L_INFO:      return INFO_PAGES[infoPage].n;   // step89: 今のページの行
    case L_FKEYS:     return FK_ROWS;    // step24、step27: 中身の3行を足した
    case L_PDITEMS:   return PD_SLOTS;   // step27
    case L_FKCAT:     return PC_COUNT + (pickPd ? 1 : 2);   // step65: なし・(プルダウン)・種類
    case L_FKPICK:    return pickCat < 0 ? FG_COUNT : PICK_CATS[pickCat].count;
    case L_BPM:       return BPM_ROWS;   // step80
    case L_SONGS:     return SONGS_ITEMS;
    case L_SOUND:     return SOUND_ITEMS;
    case L_EQ:        return EQ_ROWS;
    case L_BTDEV:     return btRowCount;
    case L_BROWSE:    return browse.size() + (browseHasAudio ? 1 : 0);
    case L_PLAYLISTS: return browse.size();
    case L_ADDTO:     return browse.size() + 3;    // 「次に再生」(step170)・「アラームで鳴らす」(step142)・「新しいプレイリスト」が先頭
    case L_PLVIEW:    return browse.size() + 2;    // 先頭は「再生」、最後は「削除」
    case L_CONFIRM:   return confirmAction == CF_REMOVE ? 3 : 2;   // step170: 曲なら「次に再生」も
    case L_ARTISTS:   return libOk ? (int)libV.nArtists : 0;   // step47
    case L_FIND:      return libOk ? (int)fdCand.size() + (fdQn > 0 ? 1 : 0) : 0;   // step161: 字があれば、0 番は「見つかったもの」
    case L_LISTEN:    return 1;          // step173: 行は無いが、ボタンを受けるため
    case L_JACKET:    return libOk ? (int)libV.nAlbums : 0;    // step163
    case L_FOUND:     return libOk ? (int)fdHit.size() + (findSongs() > 1 ? 1 : 0) : 0;
    case L_ALBUMS: {
      if (!libOk) return 0;
      if (libArtist < 0) return (int)libV.nAlbums;
      cat::Artist ar;
      return cat::artist(libV, libArtist, ar) ? (int)ar.nAlbums + 1 : 0;   // 先頭は「全部の曲を再生」
    }
    case L_TRACKS: {
      cat::Album al;
      return libOk && cat::album(libV, libAlbum, al) ? (int)al.nTracks + 1 : 0;   // 先頭は「このアルバムを頭から」
    }
    default:          return order.size();
  }
}

String listTitle() {
  switch (listKind) {
    case L_MENU:      return "メニュー";
    case L_SONGS:     return "曲を選ぶ";
    case L_SOUND:     return "音の調整";
    case L_EQ:        return eqEditing ? "イコライザー(前/次で変える)" : "イコライザー";
    case L_SETTINGS:  return String(SET_GROUPS[setGroup].name) + (setEditing ? "(前/次で変える)" : "");   // step23。step89: グループの名前
    case L_INFO:      return INFO_PAGES[infoPage].name;   // step89
    case L_FKEYS:     return fkEditing ? "ファンクションキー(前/次で変える)" : "ファンクションキー";   // step24
    case L_PDITEMS:   return String(FG_NAMES[pdEditGroup]) + (pdItemEditing ? " ▼(前/次で変える)" : " ▼ の中身");   // step27
    case L_FKCAT:     return pickPd ? String(FG_NAMES[pdEditGroup]) + " ▼ " + String(pickSlot + 1) + "番"   // step65
                                    : "F" + String(pickSlot / 2 + 1) + (pickSlot % 2 ? " 長押し" : " 短押し");
    case L_FKPICK:    return pickCat < 0 ? String("プルダウン") : String(PICK_CATS[pickCat].name);
    case L_BPM:       return bpmEditing ? String(bpmFileMap.n > 1 ? "区間1 BPM(前/次で変える)" : "BPM(前/次で変える)")
                                        : (bpmFileMap.n > 1 ? "BPM[区間" + String(bpmFileMap.n) + "] " : String("BPM ")) + titleText(curPos);   // step80。step82: 区間があれば数
    case L_BTDEV:     return "BT機器";
    case L_PLAYLISTS: return "プレイリスト";
    case L_QUEUE:     return String(shuffleOn ? "再生中のリスト(シャッフル) " : "再生中のリスト ") + order.size() + "曲";
    case L_ADDTO:     return addIsFolder ? "追加先を選ぶ(フォルダ)" : "追加先を選ぶ";
    case L_PLVIEW:    return displayName(plPath.c_str()) + " " + browse.size() + "曲" + (browseCut ? "(一部)" : "");
    case L_CONFIRM:   if (histIs(plPath)) return confirmAction == CF_REMOVE ? "この曲をどうしますか?" : "聞いた記録を全部消しますか?";   // step160
                      return confirmAction == CF_REMOVE ? "この曲をどうしますか?" : "プレイリストを削除しますか?";
    case L_FIND:      return "曲を探す";   // step161
    case L_LISTEN:    return stDemo ? "聴いた時間(見本)" : "聴いた時間";   // step173
    case L_JACKET:    return "ジャケットから選ぶ";   // step163
    case L_FOUND:     return "「" + findText() + "」 " + (int)fdHit.size() + "件";
    case L_ARTISTS:   return String("アーティスト ") + (libOk ? (int)libV.nArtists : 0);   // step47
    case L_ALBUMS: {
      cat::Artist ar;
      if (libOk && libArtist >= 0 && cat::artist(libV, libArtist, ar)) return glyphFix(ar.name);
      return String("アルバム ") + (libOk ? (int)libV.nAlbums : 0);
    }
    case L_TRACKS: {
      cat::Album al;
      return libOk && cat::album(libV, libAlbum, al) ? glyphFix(al.name) : String("アルバム");
    }
    default: {
      String t;
      if (browseDir == "/") {
        t = "SDカード";
      } else {
        String d = browseDir.substring(0, browseDir.length() - 1);
        t = d.substring(d.lastIndexOf('/') + 1);
      }
      if (browseCut) t += " (一部)";
      return t;
    }
  }
}

// 今再生している曲のSD上のパス(無ければ空)
String nowPlayingPath() {
  int idx = curIdx;
  if (idx < 0 || idx >= queue.size()) return String();
  return queueFull(idx);
}

// step23: バイト数を短く(1.2GB / 345MB / 12KB)
String bytesText(uint64_t b) {
  char buf[16];
  if (b >= 1000000000ULL) snprintf(buf, sizeof(buf), "%.1fGB", b / 1e9);
  else if (b >= 1000000ULL) snprintf(buf, sizeof(buf), "%luMB", (unsigned long)(b / 1000000ULL));
  else snprintf(buf, sizeof(buf), "%luKB", (unsigned long)(b / 1000ULL));
  return buf;
}

// step23: 設定の i 行目の値
String setValueText(int i) {
  switch (i) {
    case SET_BL: {
      String t;                        // 「■■■■□ 4」
      for (int k = 0; k < BL_COUNT; k++) t += k <= setBl ? "■" : "□";
      return t + " " + String(setBl + 1);
    }
    case SET_DIM:  return dimSec()  == 0 ? String("しない") : String(dimSec()) + "秒";
    case SET_OFF:  return offSec()  == 0 ? String("しない") : String(offSec()) + "秒";
    case SET_THEME: return setTheme == 0 ? "スタイルに合わせる" : THEMES[setTheme - 1].name;   // step31
    case SET_STYLE: return STYLE_NAMES[setStyle];     // step31
    case SET_SKS:  return seekText(seekShortSec());   // step27
    case SET_SKL:  return seekText(seekLongSec());
    case SET_VLW:                      // step48
    case SET_VLB: {
      int p = VOL_LIM_PCT[*setVar(i)];
      return p >= 100 ? String("なし") : String(p) + "%";
    }
    case SET_RG:   return RG_NAMES[setRg];   // step57
    case SET_ARTV: return ART_V_NAMES[setArtV];   // step59
    case SET_BATV: return BV_NAMES[setBatV];      // step65
    case SET_XF:   return XF_NAMES[setXf];        // step75
    case SET_XFA:  return XFA_NAMES[setXfA];
    case SET_DIMU: return setDimU == 0 ? String("電池と同じ") : secOrNever(DIM_SECS[setDimU - 1]);   // step78
    case SET_OFFU: return setOffU == 0 ? String("電池と同じ") : secOrNever(OFF_SECS[setOffU - 1]);
    case SET_VZB:  return VZB_NAMES[setVzB];      // step79
    case SET_VZF:  return VZF_NAMES[setVzF];      // step94
    case SET_GMF:  return GMF_NAMES[setGmF];      // step98
    case SET_GMS:  return GMS_NAMES[setGmS];      // step99
    case SET_ANIM: return ANIM_NAMES[setAnim];    // step128
    case SET_TOPC: return TOPC_NAMES[setTopC];    // step135
    case SET_KEYM: return KEYM_NAMES[setKeyM];    // step138
    case SET_BSWP: return BSWP_NAMES[setBswp];    // step138
    case SET_LEDM: return LM_NAMES[setLedM];      // step140
    case SET_LEDB: case SET_LEDG: case SET_LEDR: return LR_NAMES[*setVar(i)];
    case SET_ALM:  return String(ALM_NAMES[setAlm]) + (rtcValid || setAlm == al::M_OFF ? "" : "(時計×)");   // step141
    case SET_ALH:  return String(setAlH) + "時";
    case SET_ALT:  return String(setAlT * AL_STEP_MIN) + "分";
    case SET_ALV:  return String(ALV_PCT[setAlV]) + "%";
    case SET_ALS:  return setAls == ALS_PICK ? alPickLabel() : String(ALS_NAMES[setAls]);   // step142
    case SET_ALK:  return ALK_NAMES[setAlK];
    case SET_XFB:  return XFB_NAMES[setXfB];
    case SET_XFQ:  return XFQ_NAMES[setXfQ];
    case SET_BLOG: return BLOG_NAMES[setBLog];    // step85
    case SET_BTW:  return BTW_NAMES[setBtw];      // step146
    case SET_JACK: return JACK_NAMES[setJack];    // step149
    case SET_CAS: case SET_CASG: case SET_CASW: return CAS_NAMES[*setVar(i)];   // step166
    case SET_CASV: return CAS_NAMES[setCasV];   // step167
    case SET_CASF: return CASF_NAMES[setCasF];
    case SET_CASH: return CASH_NAMES[setCasH];
    case SET_REC: case SET_RECV: case SET_RECG: case SET_RECW: return CAS_NAMES[*setVar(i)];   // step172
    case SET_RECF: return CASF_NAMES[setRecF];
    case SET_RECP: return CASH_NAMES[setRecP];
    case SET_BTIO: return BTIO_NAMES[setBtIo];   // step168
    case SET_BTL: return CAS_NAMES[setBtL];
    default:       return autoOffMin() == 0 ? String("しない") : String(autoOffMin()) + "分";
  }
}

// step23: 情報の i 行目
void infoText(int i, String& s) {
  char buf[48];
  switch (i) {
    case INFO_VER:    s = "ソフト"; rowTag = SW_VERSION; break;
    case INFO_FWUP: {                  // step50
      s = "SD から更新";
      int32_t sz = fwFileSize();
      if (sz < 0) rowTag = "update.bin なし";
      else if (fwArmed()) rowTag = "もう一度 決定";
      else rowTag = "決定 " + bytesText(sz);
      break;
    }
    case INFO_WIFI: s = "Wi-Fi モード"; rowTag = "決定で入る"; break;   // step89: 設定の行から移した
    case INFO_CLOCK:                   // step135: 時計(合わせるのは Wi-Fi ツールのページを開いたとき)
      s = "時計";
      if (!rtcFound) rowTag = "見つかりません";
      else if (!rtcValid) rowTag = "合っていません";
      else { rtcText(buf, sizeof(buf), true); rowTag = buf; }
      break;
    case INFO_LIC0 + 0: case INFO_LIC0 + 1: case INFO_LIC0 + 2: case INFO_LIC0 + 3: case INFO_LIC0 + 4: case INFO_LIC0 + 5:
    case INFO_LIC0 + 6: case INFO_LIC0 + 7: case INFO_LIC0 + 8: case INFO_LIC0 + 9: case INFO_LIC0 + 10: case INFO_LIC0 + 11: {   // step145
      int k = i - INFO_LIC0;
      s = k == 2 ? LIC_URL_A : k == 3 ? LIC_URL_B : k == 4 ? LIC_URL_C : (k < LIC_N && LIC_LINES[k] ? LIC_LINES[k] : "");
      rowTag = "";
      rowIcon = -1;
      break;
    }
    case INFO_RESET:                   // step144
      s = "最初の状態に戻す";
      rowTag = rstArmed() ? "もう一度 決定" : "決定";
      break;
    case INFO_SDFMT:                   // step62
      s = "SD カードを初期化";
      rowTag = sdfArmed() ? "もう一度 決定" : "決定";
      break;
    case INFO_BAT:
      s = "電池";
      if (!batteryPresent()) rowTag = "なし(USB給電)";
      else {                             // step139: 充電の様子も
        char p[12];
        batPctText(p, sizeof(p));
        int st = chgState();
        snprintf(buf, sizeof(buf), "%.2fV %s%s", batMv / 1000.0f, st == CHG_FULL ? "" : p,
                 st == CHG_ON ? " 充電中" : st == CHG_FULL ? "満充電" : st == CHG_BAT ? "" : " USB");
        rowTag = buf;
      }
      break;
    case INFO_SDSIZE: s = "SD 容量"; rowTag = bytesText(SD.cardSize()); break;
    case INFO_SDUSED: s = "SD 使用"; rowTag = sdUsedBusy ? String("調べています…") : sdUsedKnown ? bytesText(sdUsed) : String("決定で調べる"); break;
    case INFO_SONGS:
      s = "曲の数";
      rowTag = songCounted ? String(songCount) + (scanCut ? "曲以上" : "曲") : "数えています " + String(songCount);
      break;
    case INFO_CAT:                     // step46
      s = "目録";
      if (catState == 3) rowTag = "書いています…";
      else if (catState) rowTag = "読んでいます " + String(cb.nTracks) + "曲";
      else if (catKnown) rowTag = String(catTracks) + "曲 " + String(catAlbums) + "枚";
      else rowTag = "決定で作る";
      break;
    case INFO_CATALL:                  // step47
      s = "目録を全部読み直す";
      rowTag = catState ? "…" : "決定";
      break;
    case INFO_RAM:
      s = "内蔵RAM";
      snprintf(buf, sizeof(buf), "空き%luKB 最小%luKB",
               (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
               (unsigned long)(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024));
      rowTag = buf;
      break;
    case INFO_PSRAM:
      s = "PSRAM";
      snprintf(buf, sizeof(buf), "空き%luKB / %luKB", (unsigned long)(ESP.getFreePsram() / 1024),
               (unsigned long)(ESP.getPsramSize() / 1024));
      rowTag = buf;
      break;
    case INFO_BTNAME: s = "BT 名前"; rowTag = BT_LOCAL_NAME; break;
    case INFO_BTADDR: {
      uint8_t m[6];
      esp_read_mac(m, ESP_MAC_BT);
      snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
      s = "アドレス";
      rowTag = buf;
      break;
    }
    default: {                         // 名前が長いことがあるので、右に寄せず左から書く(右端で切る)
      int st = btState();
      if (st == 2 && btConnKnown) s = "接続: " + btLabel(btConn);
      else if (st == 2)           s = "接続: (名前が分かりません)";
      else                        s = "接続: なし";
      break;
    }
  }
}

// i 行目の文字と色
void rowText(int i, String& s, uint16_t& col) {
  col = COL_TEXT;
  rowTag = "";
  rowTagCol = COL_LABEL;
  rowIcon = -1;                        // step30
  if (listKind == L_SETTINGS) {        // step23
    int row = i;                       // step89: 行 → 設定の番号(SET_xxx)か、下のグループ・情報のページ
    i = setRowId(row);
    if (i == SE_RX) {                  // step151
      s = "BT 受信機モード"; rowIcon = IC_BT; rowTag = "決定で入る";
      return;
    }
    if (i >= SE_CLK) {                 // step150: 時計を合わせる行
      static const char* const CK_NAMES[CK_ROWS] = { "年", "月", "日", "時", "分", "この時刻に合わせる" };
      int k = i - SE_CLK;
      s = CK_NAMES[k];
      rowIcon = IC_CLOCK;
      if (k == CK_SET) {
        rowTag = rtcFound ? "決定" : "時計なし";
        rowTagCol = COL_LABEL;
        return;
      }
      bool editing = setEditing && row == listCursor;
      String v = clkValueText(k);
      rowTag = editing ? "< " + v + " >" : v;
      rowTagCol = editing || curStyle == STY_CLASSIC ? COL_WARN : COL_TEXT;
      return;
    }
    if (i >= SE_PLAY) {                // step90: メニューから移した 3行(決定で次の値へ)
      rowTagCol = curStyle == STY_CLASSIC ? COL_WARN : COL_TEXT;
      switch (i - SE_PLAY) {
        case PR_SHUF: s = "シャッフル"; rowIcon = IC_SHUFFLE; rowTag = shuffleOn ? "オン" : "オフ"; break;
        case PR_REP:
          s = "リピート"; rowIcon = repeatMode == REP_ONE ? IC_REPEAT1 : IC_REPEAT;
          rowTag = repeatMode == REP_ALL ? "全曲" : repeatMode == REP_ONE ? "1曲" : "しない";
          break;
        case PR_AB:                    // step171
          s = "区間リピート"; rowIcon = IC_AB; rowTag = abText();
          rowTagCol = abSet ? COL_WARN : COL_LABEL;
          break;
        default:
          s = "スリープタイマー"; rowIcon = IC_MOON; rowTag = sleepText();
          rowTagCol = sleepSel == 0 ? COL_LABEL : COL_WARN;
          break;
      }
      return;
    }
    if (i >= SE_INFO) {
      s = INFO_PAGES[i - SE_INFO].name; rowIcon = INFO_PAGES[i - SE_INFO].icon; rowTag = SUB_MARK; return;
    }
    if (i >= SE_GROUP) {
      s = SET_GROUPS[i - SE_GROUP].name; rowIcon = SET_GROUPS[i - SE_GROUP].icon; rowTag = SUB_MARK;
      if (i == SE_GROUP + GS_ALM && setAlm != al::M_OFF) {   // step141: 時刻も出す
        char a[16];
        snprintf(a, sizeof(a), "%d:%02d ", setAlH, setAlT * AL_STEP_MIN);
        rowTag = String(a) + SUB_MARK;
        rowTagCol = COL_WARN;
      }
      if (i == SE_GROUP + GS_CLOCK) {  // step150: 今の時刻も出す
        char a[16] = "未設定";
        if (rtcValid) rtcText(a, sizeof(a), false);
        rowTag = String(a) + " " + SUB_MARK;
      }
      return;
    }
    if (i < 0) { s = ""; return; }
    static const int8_t SET_ICONS[SET_ITEMS] = { IC_SUN, IC_SCREEN, IC_PALETTE, IC_MOON, IC_USB, IC_SCREEN, IC_USB, IC_SCREEN, IC_USB, IC_SCREEN,
                                                 IC_SPEAKER, IC_SPEAKER, IC_SPEAKER, IC_SPEAKER, IC_SPEAKER, IC_WIRED,
                                                 IC_BT, IC_FFWD, IC_FFWD, IC_KEYS, IC_CLOCK, IC_POWER, IC_WIFI, IC_INFO, IC_BARS, IC_BARS, IC_BARS, IC_SCREEN, IC_CLOCK,
                                                 IC_KEYS, IC_KEYS, IC_SUN, IC_SUN, IC_SUN, IC_SUN, IC_CLOCK, IC_CLOCK, IC_CLOCK, IC_SPEAKER,
                                                 0, 0, IC_BT, IC_KEYS, IC_CASSETTE, IC_PLAY, IC_REWIND, IC_SCREEN, IC_SPEAKER, IC_SPEAKER, IC_BT, IC_BT,
                                                 IC_RECORD, IC_SCREEN, IC_PLAY, IC_REWIND, IC_SPEAKER, IC_SPEAKER };   // step172: レコード。   // step168: BT の番号・記録。   // step167: 画面・ゆれ・サー音。step166: カセット。step149: 有線イヤホン。step146: 有線のとき BT(39・40 は step142 から 0 のまま)   // step141: アラーム。step140: LED。step138: 十字キー・戻る・メニュー   // step135: 上に出すもの。step128: 動き   // step99: 絵の広げ方。step98: 画面いっぱいの絵。step94: 下がる速さ   // step85: 電池の記録   // step30: SET_BL〜SET_INFO の順(step64 で並べ替え、step65 で電池、step75 でクロスフェード)
    rowIcon = SET_ICONS[i];
    switch (i) {
      case SET_BL:   s = "明るさ"; break;
      case SET_STYLE: s = "スタイル"; break;   // step31
      case SET_THEME: s = "色"; break;         // step28、step31 で「テーマ」から変えた
      case SET_DIM:  s = "暗くなるまで"; break;
      case SET_OFF:  s = "消えるまで"; break;
      case SET_AUTO: s = "自動で電源を切る"; break;
      case SET_SKS:  s = "短く飛ぶ秒数"; break;   // step27
      case SET_SKL:  s = "長く飛ぶ秒数"; break;
      case SET_VLW:  s = "音量の上限 有線"; break;   // step48
      case SET_VLB:  s = "音量の上限 BT"; break;
      case SET_RG:   s = "音量をそろえる"; break;   // step57
      case SET_ARTV: s = "アート表示"; break;       // step59
      case SET_BATV: s = "電池の表示"; break;       // step65
      case SET_XF:   s = "クロスフェード"; break;   // step75
      case SET_XFA:  s = "重ねない曲"; break;
      case SET_DIMU: s = "USB 暗くなる"; break;   // step78(「電池と同じ」と並んでも収まるよう短く)
      case SET_OFFU: s = "USB 消える"; break;
      case SET_VZB:  s = "拍の取り方"; break;     // step79。step94: 「視覚化」のグループに移したので短く
      case SET_VZF:  s = "棒の下がる速さ"; break; // step94
      case SET_GMF:  s = "画面いっぱいの絵"; break; // step98
      case SET_GMS:  s = "絵の広げ方"; break;     // step99
      case SET_ANIM: s = "動き"; break;           // step128
      case SET_TOPC: s = "上に出すもの"; break;   // step135: 再生画面の上の真ん中(時計 / 曲番号)
      case SET_KEYM: s = "十字キー"; break;       // step138
      case SET_BSWP: s = "戻る・メニュー"; break; // step138
      case SET_LEDM: s = "LED"; break;            // step140
      case SET_LEDB: s = "青"; break;
      case SET_LEDG: s = "緑"; break;
      case SET_LEDR: s = "赤"; break;
      case SET_ALM: s = "アラーム"; break;        // step141
      case SET_ALH: s = "時"; break;
      case SET_ALT: s = "分"; break;
      case SET_ALV: s = "鳴らす音量"; break;
      case SET_ALS: s = "鳴らすもの"; break;      // step142
      case SET_ALK: s = "アラーム音"; break;
      case SET_XFB:  s = "重ねる長さ"; break;
      case SET_XFQ:  s = "拍の頭から"; break;
      case SET_BLOG: s = "電池の記録"; break;     // step85
      case SET_BTW:  s = "有線のとき BT"; break;  // step146
      case SET_JACK: s = "有線イヤホン"; break;   // step149
      case SET_CAS:  s = "カセットモード"; break;   // step166
      case SET_CASG: s = "始め・止めの音"; break;
      case SET_CASW: s = "巻き戻し・早送り"; break;
      case SET_CASV: s = "カセットの画面"; break;   // step167
      case SET_CASF: s = "ゆれ"; break;
      case SET_CASH: s = "サー音"; break;
      case SET_REC:  s = "レコードモード"; break;   // step172
      case SET_RECV: s = "レコードの画面"; break;
      case SET_RECG: s = "回り始め・止まる音"; break;
      case SET_RECW: s = "手で回す"; break;
      case SET_RECF: s = "ゆれ"; break;
      case SET_RECP: s = "プチプチ音"; break;
      case SET_BTIO: s = "番号の決め方"; break;   // step168
      case SET_BTL:  s = "BT の記録"; break;
      case SET_FKEYS: s = "ファンクションキー"; rowTag = SUB_MARK; return;   // step24
      case SET_WIFI: s = "Wi-Fi モード"; rowTag = "決定で入る"; return;     // step51
      default:       s = "情報"; rowTag = SUB_MARK; return;
    }
    bool editing = setEditing && row == listCursor;
    rowTag = editing ? "< " + setValueText(i) + " >" : setValueText(i);
    rowTagCol = editing || curStyle == STY_CLASSIC ? COL_WARN : COL_TEXT;   // step64: クラシックは値の色をそろえる
    return;
  }
  if (listKind == L_BPM) {             // step80
    bpmRowText(i, s, col);
    return;
  }
  if (listKind == L_FKCAT) {           // step65: なし / プルダウン / 種類(今の割り当てがある行は緑)
    int c = pickRowCat(i);
    s = c == -2 ? String("なし") : c == -1 ? String("プルダウン") : String(PICK_CATS[c].name);
    rowIcon = c == -2 ? -1 : c == -1 ? IC_QUEUE : c == 0 ? IC_PLAY : c == 1 ? IC_SPEAKER : c == 2 ? IC_SCREEN : IC_FOLDER;
    bool cur = pickCurRow() == i;
    if (cur) col = COL_OK;
    rowTag = c == -2 ? (cur ? "使用中" : "") : (cur ? "使用中 >" : SUB_MARK);
    rowTagCol = cur ? COL_OK : COL_LABEL;
    return;
  }
  if (listKind == L_FKPICK) {          // step65: 種類の中の操作
    s = pickCat < 0 ? String(FG_NAMES[i]) + " ▼" : faName(PICK_CATS[pickCat].items[i]);
    rowIcon = pickCat < 0 ? FG_ICONS[i] : faIcon(PICK_CATS[pickCat].items[i]);   // step90
    if (pickItemCur(i)) { col = COL_OK; rowTag = "使用中"; rowTagCol = COL_OK; }
    return;
  }
  if (listKind == L_PDITEMS) {         // step27: 「3   BT/有線」
    s = String(i + 1);
    bool editing = pdItemEditing && i == listCursor;
    int a = pdItems[pdEditGroup][i];
    rowIcon = faIcon(a);               // step90
    String v = faName(a);
    rowTag = editing ? "< " + v + " >" : v;
    rowTagCol = editing ? COL_WARN : a == FA_NONE ? COL_LABEL : COL_TEXT;
    return;
  }
  if (listKind == L_FKEYS && i >= FK_SLOTS) {   // step27: 「再生 ▼ の中身  >」
    s = String(FG_NAMES[i - FK_SLOTS]) + " ▼ の中身";
    rowIcon = FG_ICONS[i - FK_SLOTS];  // step90
    rowTag = SUB_MARK;
    return;
  }
  if (listKind == L_FKEYS) {           // step24: 「F1 短      再生 ▼」(値が長いので、左は短く)
    s = "F" + String(i / 2 + 1) + (i % 2 ? " 長" : " 短");
    rowIcon = fkIcon(fkAssign[i]);     // step90: 割り当ての絵
    bool editing = fkEditing && i == listCursor;
    String v = fkChoiceName(fkAssign[i]);
    rowTag = editing ? "< " + v + " >" : v;
    rowTagCol = editing ? COL_WARN : COL_TEXT;
    return;
  }
  if (listKind == L_INFO) {            // step23
    i = infoRowId(i);                  // step89: 行 → INFO_xxx
    infoText(i, s);
    rowTagCol = COL_TEXT;
    col = COL_LABEL;
    if (i == INFO_BTCONN || infoPage == IP_SDUP) col = COL_TEXT;   // step89: 決定で何かが起きる行は普通の色
    return;
  }
  if (listKind == L_MENU) {
    switch (i) {
      case MENU_SONGS:   s = "曲を選ぶ"; rowTag = SUB_MARK; rowIcon = IC_NOTE; break;
      case MENU_SOUND: {
        rowIcon = IC_SLIDERS;
        // 変えているものだけ右に出す(例「x1.25 P+3 EQ >」)
        s = "音の調整";
        String t;
        if (playSpeed != 100) t = "x" + speedText(playSpeed);
        if (pitchSemi != 0)   t += (t.length() ? " P" : "P") + pitchText(pitchSemi);
        if (!eqIsFlat())      t += t.length() ? " EQ" : "EQ";   // step21
        rowTag = t.length() ? t + " " + SUB_MARK : String(SUB_MARK);
        break;
      }
      case MENU_BT: {
        rowIcon = IC_BT;
        int st = btState();
        if (st == 2 && btConnKnown) s = "BT機器: " + btLabel(btConn);
        else if (st == 2)           s = "BT機器: 接続中";
        else if (st == 1)           s = "BT機器: 切断中";
        else if (st == 3)           s = "BT機器: 休み(有線)";   // step146
        else                        s = "BT機器: 探しています";
        rowTag = SUB_MARK;
        break;
      }
      case MENU_LISTEN:  s = "聴いた時間"; rowTag = SUB_MARK; rowIcon = IC_BARS; break;   // step173
      case MENU_SETTINGS: s = "設定"; rowTag = SUB_MARK; rowIcon = IC_GEAR; break;   // step23
      default: s = "電源を切る"; col = COL_CAUTION; rowIcon = IC_POWER; break;
    }
    return;
  }
  if (listKind == L_SONGS) {
    switch (i) {
      case SONGS_FOLDER: s = "フォルダから選ぶ"; rowIcon = IC_FOLDER; break;
      case SONGS_M3U:    s = "プレイリスト(m3u)"; rowIcon = IC_PLAYLIST; break;
      case SONGS_FAV:    s = "お気に入り"; rowIcon = IC_HEART; break;            // step158
      case SONGS_RECENT: s = "最近聞いた曲"; rowIcon = IC_CLOCK; break;          // step160
      case SONGS_MOST:   s = "よく聞く曲"; rowIcon = IC_BARS; break;             // step160
      case SONGS_ARTIST: s = "アーティストから選ぶ"; rowIcon = IC_NOTE; break;   // step47
      case SONGS_ALBUM:  s = "アルバムから選ぶ"; rowIcon = IC_QUEUE; break;      // step47
      case SONGS_JACKET: s = "ジャケットから選ぶ"; rowIcon = IC_JACKET; break;   // step163
      case SONGS_FIND:   s = "曲を探す"; rowIcon = IC_FIND; break;               // step161
      default:           s = "再生中のリスト"; rowIcon = IC_QUEUE; break;
    }
    rowTag = SUB_MARK;
    return;
  }
  if (listKind == L_EQ) {                      // step21(バンドの行は drawListRow が描く)
    if (i == EQ_ROW_PRESET) s = String("プリセット: ") + EQ_NAMES[eqPreset];
    else                    s = "すべて 0 に戻す";
    return;
  }
  if (listKind == L_SOUND) {
    if (i == SOUND_EQ) {                       // step21
      s = String("イコライザー: ") + (eqIsFlat() ? "オフ" : EQ_NAMES[eqPreset]);
      rowTag = SUB_MARK;
      rowIcon = IC_SLIDERS;
    } else if (i == SOUND_SPEED) {
      rowIcon = IC_SPEED;
      s = "速さ: " + speedText(playSpeed) + "倍";
      if (!tsReady) { s += "(使えません)"; col = COL_LABEL; }
    } else {
      rowIcon = IC_PITCH;
      s = "高さ: " + pitchText(pitchSemi) + (pitchSemi != 0 ? "(半音)" : "");
      if (!pitchReady) { s += "(使えません)"; col = COL_LABEL; }
    }
    return;
  }
  if (listKind == L_BTDEV) {
    if (i >= btRowCount) return;
    if (btRows[i].kind == BR_ACTION) {
      int st = btState();
      if (st == 2)      { s = "× 切断する"; col = COL_CAUTION; }
      else if (st == 1) { s = "→ 接続する(探す)"; col = COL_ACT; }
      else if (st == 3) { s = "→ 探す(有線の間は休み)"; col = COL_ACT; }   // step146
      else              { s = "… 探しています"; col = COL_LABEL; }
      return;
    }
    BtDev d;
    if (!btRowDev(i, d)) return;
    rowIcon = IC_BT;                           // step30
    if (btRows[i].kind == BR_SAVED) {
      bool isConn = btConnKnown && sameAddr(d.addr, btConn.addr) && btState() == 2;
      s = (isConn ? "● " : "★ ") + btLabel(d);
      col = isConn ? COL_OK : COL_TEXT;
      rowTag = d.absVol == AV_YES ? "絶対○" : d.absVol == AV_NO ? "絶対×" : "絶対?";
    } else if (int sk = btSenderKind(btScanCod[btRows[i].idx])) {   // step148: 音を送る側(つながらない)
      s = "－ " + btLabel(d);
      col = COL_LABEL;
      rowTag = sk == 1 ? "PC" : "スマホ";
    } else {
      s = "＋ " + btLabel(d);
      col = COL_LINK;
      rowTag = d.rssi >= -60 ? "強" : d.rssi >= -75 ? "中" : "弱";
    }
    return;
  }
  if (listKind == L_FOUND) { findRowText(i, s, col); return; }   // step161
  if (listKind == L_ARTISTS) {                 // step47
    cat::Artist ar;
    if (!libOk || !cat::artist(libV, i, ar)) return;
    s = glyphFix(ar.name);
    rowIcon = IC_FOLDER;
    col = COL_WARN;
    rowTag = String((int)ar.nAlbums) + "枚";
    return;
  }
  if (listKind == L_ALBUMS) {                  // step47
    int a = libAlbumAt(i);
    if (a < 0) { s = "全部の曲を再生"; rowIcon = IC_PLAY; col = COL_ACT; return; }
    cat::Album al;
    if (!libOk || !cat::album(libV, a, al)) return;
    s = glyphFix(al.name);
    rowIcon = IC_PLAYLIST;
    col = COL_LINK;
    rowTag = String((int)al.nTracks) + "曲";
    return;
  }
  if (listKind == L_TRACKS) {                  // step47
    if (i == 0) { s = "このアルバムを頭から"; rowIcon = IC_PLAY; col = COL_ACT; return; }
    cat::Album al;
    cat::Track t;
    if (!libOk || !cat::album(libV, libAlbum, al) || !cat::track(libV, al.firstTrack + i - 1, t)) return;
    s = t.track ? String((int)t.track) + ". " + glyphFix(t.title) : glyphFix(t.title);
    rowIcon = IC_NOTE;
    if (nowPlayingPath() == libTrackPath(al.firstTrack + i - 1)) { rowIcon = IC_PLAY; col = COL_OK; }
    return;
  }
  if (listKind == L_QUEUE) {
    // step30: 「●」「◆」「■」「♪」の記号はアイコンにした
    s = displayName(queue.name(order[i]));
    rowIcon = IC_NOTE;
    if (i == curPos) { rowIcon = IC_PLAY; col = COL_OK; }
    else if (queue.kind(order[i]) == K_NEXT) { rowTag = "次に"; rowTagCol = COL_WARN; }   // step170
    return;
  }
  if (listKind == L_PLAYLISTS) {
    s = displayName(browse.name(i));
    rowIcon = IC_PLAYLIST;
    col = COL_LINK;
    return;
  }
  if (listKind == L_ADDTO) {
    if (i == 0)      { s = addNxIdx >= 0 ? "割り込みをやめる" : "次に再生"; rowIcon = addNxIdx >= 0 ? IC_UNDO : IC_PLAY; col = COL_OK; }   // step170
    else if (i == 1) { s = "アラームで鳴らす"; rowIcon = IC_CLOCK; col = COL_WARN; }   // step142
    else if (i == 2) { s = "＋ 新しいプレイリスト"; col = COL_ACT; }
    else             { s = displayName(browse.name(i - 3)); rowIcon = IC_PLAYLIST; col = COL_LINK; }
    return;
  }
  if (listKind == L_PLVIEW) {
    bool hist = histIs(plPath);         // step160
    if (i == 0) { s = hist ? "この順で再生" : "このプレイリストを再生"; rowIcon = IC_PLAY; col = COL_ACT; return; }
    if (i == listCount() - 1) { s = hist ? "× 聞いた記録を全部消す" : "× このプレイリストを削除"; col = COL_ERR; return; }
    if (hist && plPath == HIST_MOST && i - 1 < histCntN) rowTag = String(histCnt[i - 1]) + "回";
    const char* nm = browse.name(i - 1);
    s = displayName(nm);
    rowIcon = IC_NOTE;
    if (nowPlayingPath() == String("/") + nm) { rowIcon = IC_PLAY; col = COL_OK; }
    return;
  }
  if (listKind == L_CONFIRM) {
    if (i == 0) { s = (confirmAction == CF_REMOVE ? "外す: " : "削除する: ") + confirmName; col = COL_ERR; }
    else if (i == 1) { s = "やめる"; }
    else        { s = "次に再生"; rowIcon = IC_PLAY; col = COL_OK; }   // step170
    return;
  }
  // L_BROWSE
  int off = browseHasAudio ? 1 : 0;
  if (i < off) {
    s = "このフォルダを再生";
    rowIcon = IC_PLAY;
    col = COL_ACT;
    return;
  }
  int e = i - off;
  const char* nm = browse.name(e);
  switch (browse.kind(e)) {
    case K_DIR:  s = nm; rowIcon = IC_FOLDER; col = COL_WARN; break;
    case K_LIST: s = displayName(nm); rowIcon = IC_PLAYLIST; col = COL_LINK; break;
    default:
      s = displayName(nm);
      rowIcon = IC_NOTE;
      if (nowPlayingPath() == browseDir + nm) { rowIcon = IC_PLAY; col = COL_OK; }
      break;
  }
}

// step21: イコライザーのバンドの行。「60Hz  +6dB  [棒]」。棒は真ん中が 0dB、右が +、左が -
void drawEqRow(int i, int y, uint16_t bg) {
  int k = i - 1;
  int g = eqGain[k];
  bool editing = eqEditing && i == listCursor;
  gx->setFont(&fonts::lgfxJapanGothic_16);
  gx->setTextDatum(middle_left);
  gx->setTextColor(onBg(COL_TEXT, bg));   // step31: 字は透明で(地はスタイルの形)
  uint16_t f = eq::FREQS[k];
  gx->drawString(f >= 1000 ? String(f / 1000) + "kHz" : String(f) + "Hz", 6, y + ROW_H / 2);
  gx->setTextDatum(middle_right);
  gx->setTextColor(onBg(editing ? COL_WARN : COL_TEXT, bg));
  gx->drawString(g == 0 ? String("0dB") : (g > 0 ? "+" : "") + String(g) + "dB", 100, y + ROW_H / 2);
  // 棒: x0〜x1 が -12〜+12dB
  const int x0 = 108, x1 = LIST_W - 8, mid = (x0 + x1) / 2;
  const int bh = 8, by = y + (ROW_H - bh) / 2;
  gx->fillRect(x0, by, x1 - x0, bh, COL_BARBG);
  int w = (x1 - mid) * (g < 0 ? -g : g) / eq::GAIN_MAX;
  uint16_t c = editing ? COL_WARN : COL_BAR;
  if (g > 0) gx->fillRect(mid, by, w, bh, c);
  if (g < 0) gx->fillRect(mid - w, by, w, bh, c);
  gx->drawFastVLine(mid, by - 2, bh + 4, COL_TEXT);   // 0dB の線
  if (editing) {                                        // 前/次で変えられる印
    gx->setTextDatum(middle_center);
    gx->setTextColor(onBg(COL_WARN, bg));
    gx->drawString("<", x0 - 3, y + ROW_H / 2);
    gx->drawString(">", x1 + 4, y + ROW_H / 2);
  }
}

// step64: 見出しも数えた行の数
int visCount() { return secOn() ? listCount() + SEC_COUNT : listCount(); }

// step64: カーソルが見える一番上の行(項目の頭なら見出しも見えるように)
int visTopFor(int cursor, int top) {
  int v = visRow(cursor);
  int first = v;
  if (secOn() && visItem(v - 1) < 0) first = v - 1;
  if (first < top) top = first;
  if (v >= top + ROWS) top = v - ROWS + 1;
  return constrain(top, 0, max(visCount() - ROWS, 0));
}

// step64: 設定の見出しの行
void drawSecHead(int k, int y) {
  gx->fillRect(0, y, LIST_W, ROW_H, COL_BG);
  gx->setFont(&fonts::lgfxJapanGothic_12);
  gx->setTextDatum(bottom_left);
  gx->setTextColor(COL_LINK);
  gx->drawString(SEC_NAMES[k], 6, y + ROW_H - 3);
  gx->drawFastHLine(4, y + ROW_H - 1, LIST_W - 8, COL_BARBG);
}

// step64: 設定の右上に「今の項目 / 全部」(値を変えている間は見出しの字が長いので出さない)
void drawSetPos() {
  if (!secOn() || setEditing) return;
  char b[12];
  snprintf(b, sizeof(b), "%d / %d", listCursor + 1, SET_ITEMS);
  headerBg(176, 64);
  lcd.setFont(&fonts::Font2);
  lcd.setTextDatum(middle_right);
  lcd.setTextColor(hdrText());
  lcd.drawString(b, 234, Y_HEADER + 14);
}

// step128: 値を変えている最中か(変えている行は COL_EDIT の形)
bool listEditing() {
  return (eqEditing && listKind == L_EQ) || (setEditing && listKind == L_SETTINGS) ||
         (fkEditing && listKind == L_FKEYS) ||   // step23: 設定も、step24: ファンクションキーも
         (pdItemEditing && listKind == L_PDITEMS);   // step27: プルダウンの中身も
}

// step128: i 行目を gx の y に描く。kind: -1 = 今のカーソルで決める、0/1/2 = その形の字の色で。
//   bgDone = 地と選んだ形はもう描いてある(動きの絵で、選んだ帯を別に描くとき)
void drawListRowAt(int i, int y, int kind, bool bgDone) {
  if (kind < 0) kind = i != listCursor ? 0 : listEditing() ? 2 : 1;
  uint16_t bg = kind == 2 ? COL_EDIT : kind == 1 ? COL_SEL : COL_BG;
  int n = listCount();
  if (i >= n) {                               // step31: 行の無い所は地だけ(空の一覧の1行目は選んでいる形にして「何もありません」を出す)
    if (bgDone) return;
    if (n == 0 && i == listCursor) paintRowBg(0, y, LIST_W, ROW_H, 1);
    else gx->fillRect(0, y, LIST_W, ROW_H, COL_BG);
    return;
  }
  if (!bgDone) paintRowBg(0, y, LIST_W, ROW_H, kind);   // step31: スタイルの形
  if (listKind == L_EQ && i > EQ_ROW_PRESET && i <= eq::BANDS) { drawEqRow(i, y, bg); return; }
  String s;
  uint16_t col;
  rowText(i, s, col);
  gx->setFont(&fonts::lgfxJapanGothic_16);   // 右端の短い文字は、大きい字でも 16px
  int right = LIST_W - 2;
  if (rowTag.length() > 0) {                  // 右端の短い文字(BT機器の絶対音量・電波の強さ)
    gx->setTextDatum(middle_right);
    gx->setTextColor(onBg(rowTagCol, bg));
    gx->drawString(rowTag, LIST_W - (curStyle == STY_CYBER || curStyle == STY_GLASS ? 8 : 4), y + ROW_H / 2);
    right = LIST_W - 8 - gx->textWidth(rowTag);
  }
  int ix = curStyle == STY_CYBER ? 8 : curStyle == STY_GLASS ? 7 : 4;   // step31: 枠の分だけ右へ
  int tx = ix + 2;
  if (rowIcon >= 0) {                         // step30: 行の左にアイコン(字と同じ色)
    drawIconT(rowIcon, ix, y + (ROW_H - 16) / 2, onBg(col, bg));
    tx = ix + (curStyle == STY_BIG ? 22 : 20);
  }
  gx->setFont(listFont());                    // step31: 大きい字は 24px
  gx->setTextDatum(middle_left);
  gx->setTextColor(onBg(col, bg));
  gx->setClipRect(0, y, right, ROW_H);        // 長い名前は右端で切る
  gx->drawString(s, tx, y + ROW_H / 2);
  gx->clearClipRect();
}

// ---- step128: 一覧のなめらかな動き ----
// 動く所の行を、PSRAM のスプライト anA(ふつうの形)と anB(選んだ形)に 1回だけ描いておき、
// 1枚ごとに anA の窓(off)をずらし、選んだ帯(b から ROW_H)の所だけ anB を写して液晶へ送る。
// 送るのは loop の animTick で 1枚ずつ(動いている間もボタンを読む)。ほかの描き方の前に animFinish で終わりの絵にする
const uint32_t ANIM_MS = 120;          // ふつうの動きの長さ
const uint32_t ANIM_FAST_MS = 60;      // 前の動きのすぐ後(続けて押した・押し続けた)
const uint32_t ANIM_QUICK_GAP = 250;   // これより短い間なら ANIM_FAST_MS
LGFX_Sprite* anA = nullptr;
LGFX_Sprite* anB = nullptr;
int      anH = 0;                      // 作ったスプライトの高さ
bool     animActive = false;
bool     animSkip = false;             // listPage(押し続けで何行も)は動かさない
bool     animScroll = false;           // 一覧が流れた(終わったらスクロールバーを描く)
int      anSy = 0, anRegionH = 0, anOffO = 0, anOffN = 0, anBO = 0, anBN = 0;
uint32_t anStart = 0, anDur = 0, animEndAt = 0;
uint32_t animCount = 0, animFrames = 0, animRenderUs = 0, animPushUs = 0, animRenderMax = 0;   // シリアル anim

void animFree() {
  animActive = false;
  if (anA) { anA->deleteSprite(); delete anA; anA = nullptr; }
  if (anB) { anB->deleteSprite(); delete anB; anB = nullptr; }
  anH = 0;
}

bool animAlloc(int h) {
  if (anA && anB && anH >= h) return true;
  animFree();
  anA = new LGFX_Sprite(&lcd);
  anB = new LGFX_Sprite(&lcd);
  bool ok = true;
  for (LGFX_Sprite* s : { anA, anB }) {
    s->setPsram(true);
    s->setColorDepth(16);
    if (!s->createSprite(LIST_W, h)) ok = false;
  }
  if (!ok) {
    Serial.printf("動き: スプライト %dx%d を作れません(PSRAM 空き %lu)。動きなしで描きます\n", LIST_W, h,
                  (unsigned long)ESP.getFreePsram());
    animFree();
    return false;
  }
  anH = h;
  return true;
}

// 見た目の行 v0 + k(k0 ≦ k < k1)を spr の y = k × ROW_H に描く。sel なら選んだ形(字の色も)
void animRender(LGFX_Sprite* spr, int v0, int k0, int k1, bool sel) {
  gx = spr;
  int vc = visCount();
  for (int k = k0; k < k1; k++) {
    int v = v0 + k, y = k * ROW_H;
    int it = v < vc ? visItem(v) : listCount();
    if (it < 0) drawSecHead(-1 - it, y);
    else drawListRowAt(it, y, sel ? (listEditing() ? 2 : 1) : 0, false);
  }
  gx = &lcd;
}

// 1枚送る。off = 中身のずれ(px)、b = 選んだ帯の上(動く所の中の px)
void animPush(int off, int b) {
  const lgfx::swap565_t* A = (const lgfx::swap565_t*)anA->getBuffer();
  const lgfx::swap565_t* B = (const lgfx::swap565_t*)anB->getBuffer();
  int H = anRegionH;
  int b0 = constrain(b, 0, H), b1 = constrain(b + ROW_H, 0, H);
  uint32_t t1 = micros();
  lcd.startWrite();
  if (b0 > 0) lcd.pushImage(0, anSy, LIST_W, b0, A + (size_t)off * LIST_W);
  if (b1 > b0) lcd.pushImage(0, anSy + b0, LIST_W, b1 - b0, B + (size_t)(off + b0) * LIST_W);
  if (H > b1) lcd.pushImage(0, anSy + b1, LIST_W, H - b1, A + (size_t)(off + b1) * LIST_W);
  lcd.endWrite();
  animPushUs += micros() - t1;
  animFrames++;
}

// step129: 動きの種類(AM_ROWS = 一覧の中で上下、AM_SLIDE = 一覧の入れ替え(横))
const int AM_ROWS = 0, AM_SLIDE = 1;
int  anMode = AM_ROWS;
int  anSlideDir = 1;                   // 1 = 新しい一覧が右から(入る)、-1 = 左から(戻る)
const uint32_t ANIM_SLIDE_MS = 180;

// 動きの p(0〜1)の所を送る。だんだんゆっくり止まる(1 − (1 − p)³)
void animFrameAt(float p) {
  float e = 1.0f - (1.0f - p) * (1.0f - p) * (1.0f - p);
  if (anMode == AM_SLIDE) {            // step129: 前の一覧(anA)が押し出され、新しい一覧(anB)が入る
    int x = (int)lroundf(LIST_W * e);
    uint32_t t1 = micros();
    lcd.startWrite();
    lcd.setClipRect(0, anSy, LIST_W, anRegionH);
    if (x < LIST_W) anA->pushSprite(&lcd, -anSlideDir * x, anSy);
    anB->pushSprite(&lcd, anSlideDir * (LIST_W - x), anSy);
    lcd.clearClipRect();
    lcd.endWrite();
    animPushUs += micros() - t1;
    animFrames++;
    return;
  }
  animPush(anOffO + (int)lroundf((anOffN - anOffO) * e), anBO + (int)lroundf((anBN - anBO) * e));
}

void animDone() {
  animActive = false;
  animEndAt = millis();
  if (animScroll) drawScrollBar();
}

// 動いていれば終わりの絵にする(ほかの描き方の前に呼ぶ)
void animFinish() {
  if (!animActive) return;
  if (screen == SCR_LIST && pdKey < 0) animFrameAt(1.0f);
  animDone();
}

// loop から: 次の 1枚
void animTick() {
  if (!animActive) return;
  if (screen != SCR_LIST) { animActive = false; return; }
  uint32_t el = millis() - anStart;
  float p = el >= anDur ? 1.0f : (float)el / anDur;
  animFrameAt(p);
  if (p >= 1.0f) animDone();
}

// listMove の後: カーソル oldCur・一番上 oldTop から今の形へ動かし始める。動かさないなら false(呼んだ側が描く)
bool animList(int oldCur, int oldTop) {
  bool skip = animSkip;
  animSkip = false;
  if (!setAnim || skip || screen != SCR_LIST || pdKey >= 0 || listCount() == 0) return false;
  int newTop = listTop, d = newTop - oldTop;
  if (abs(d) > ROWS) return false;     // 端から反対の端へなど、遠くへ飛んだときは動かさない
  if (d == 0 && oldCur == listCursor) return false;
  int vo = visRow(oldCur), vn = visRow(listCursor), v0, cnt;
  if (d == 0) {                        // カーソルがすべる: 古い行から新しい行までの所だけ
    int r0 = min(vo, vn) - oldTop, r1 = max(vo, vn) - oldTop;
    v0 = oldTop + r0;
    cnt = r1 - r0 + 1;
    anSy = LIST_Y0 + r0 * ROW_H;
    anRegionH = cnt * ROW_H;
    anOffO = anOffN = 0;
    anBO = (vo - v0) * ROW_H;
    anBN = (vn - v0) * ROW_H;
  } else {                             // 一覧が流れる: 前と後の行を全部
    v0 = min(oldTop, newTop);
    cnt = ROWS + abs(d);
    anSy = LIST_Y0;
    anRegionH = ROWS * ROW_H;
    anOffO = (oldTop - v0) * ROW_H;
    anOffN = (newTop - v0) * ROW_H;
    anBO = (vo - oldTop) * ROW_H;
    anBN = (vn - newTop) * ROW_H;
  }
  if (!animAlloc(2 * ROWS * ROW_H)) return false;
  uint32_t t0 = micros();
  animRender(anA, v0, 0, cnt, false);
  int p0 = min(anOffO + anBO, anOffN + anBN), p1 = max(anOffO + anBO, anOffN + anBN) + ROW_H;   // 選んだ帯が通る所
  animRender(anB, v0, max(0, p0 / ROW_H), min(cnt, (p1 - 1) / ROW_H + 1), true);
  uint32_t us = micros() - t0;
  animRenderUs += us;
  if (us > animRenderMax) animRenderMax = us;
  animCount++;
  animScroll = d != 0;
  anDur = millis() - animEndAt < ANIM_QUICK_GAP ? ANIM_FAST_MS : ANIM_MS;
  anStart = millis();
  anMode = AM_ROWS;                    // step129
  animActive = true;                   // 1枚目は loop の animTick から(0 の所は今の絵と同じ)
  return true;
}

// ---- step129: 一覧の入れ替え(横に流れる) ----
// 決定・戻るの前に animCapture で今の見えている行を anA に描いておく。そのあと openList が呼ばれたら
// animSlideStart が新しい行を anB に描いて動かし始める。openList が呼ばれなければ(値を変えた・再生した)捨てる
bool animOldOk = false;
int  animOldRows = 0, animOldRowH = 0;

void animCapture(int dir) {
  animOldOk = false;
  if (!setAnim || screen != SCR_LIST || pdKey >= 0 || listKind == L_BPM || listKind == L_FIND || listKind == L_JACKET || listKind == L_LISTEN || listCount() == 0) return;
  animFinish();
  if (!animAlloc(2 * ROWS * ROW_H)) return;
  uint32_t t0 = micros();
  animRender(anA, listTop, 0, ROWS, false);
  // 今のカーソルの行は選んだ形で描き直す(animRender の anA はふつうの形だけ)
  int k = visRow(listCursor) - listTop;
  if (k >= 0 && k < ROWS) { gx = anA; drawListRowAt(listCursor, k * ROW_H, -1, false); gx = &lcd; }
  animRenderUs += micros() - t0;
  animOldOk = true;
  animOldRows = ROWS;
  animOldRowH = ROW_H;
  anSlideDir = dir;
}

// openList の終わり: 横に流して入れ替えるなら true(drawListAll の代わり)
bool animSlideStart() {
  bool ok = animOldOk;
  animOldOk = false;
  if (!ok || !setAnim || screen != SCR_LIST || pdKey >= 0 || listKind == L_BPM || listKind == L_FIND || listKind == L_JACKET || listKind == L_LISTEN || listCount() == 0) return false;
  if (ROWS != animOldRows || ROW_H != animOldRowH || !anA || !anB) return false;
  int H = ROWS * ROW_H;
  // 一覧の所の外は今まで通りすぐ描く(見出し・すき間・下の余り・スクロールバーの列)
  lcd.fillRect(0, 28, 240, LIST_Y0 - 28, COL_BG);
  lcd.fillRect(0, LIST_Y0 + H, 240, LCD_H - (LIST_Y0 + H), COL_BG);
  lcd.fillRect(LIST_W, LIST_Y0, 240 - LIST_W, H, COL_BG);
  drawHeader(listTitle());
  uint32_t t0 = micros();
  gx = anB;
  for (int k = 0; k < ROWS; k++) {
    int v = listTop + k, y = k * ROW_H;
    int it = v < visCount() ? visItem(v) : listCount();
    if (it < 0) drawSecHead(-1 - it, y);
    else drawListRowAt(it, y, -1, false);
  }
  gx = &lcd;
  uint32_t us = micros() - t0;
  animRenderUs += us;
  if (us > animRenderMax) animRenderMax = us;
  animCount++;
  anMode = AM_SLIDE;
  anSy = LIST_Y0;
  anRegionH = H;
  animScroll = true;                   // 終わったらスクロールバー
  anDur = ANIM_SLIDE_MS;
  anStart = millis();
  animActive = true;
  return true;
}

// ---- step129: プルダウン・お知らせ(画面と同じ大きさのスプライトに描いて、少しずつ見せる) ----
LGFX_Sprite* anFull = nullptr;         // 240×240(PSRAM 約 113KB。一度作ったら持っておく)
const uint32_t PD_OPEN_MS = 130, TOAST_OPEN_MS = 140;
const uint16_t TOAST_KEY = 0x0821;     // お知らせの箱の外(透明にする色)

bool animFullAlloc() {
  if (anFull) return true;
  anFull = new LGFX_Sprite(&lcd);
  anFull->setPsram(true);
  anFull->setColorDepth(16);
  if (!anFull->createSprite(240, LCD_H)) {   // step136: 240×LCD_H(320 なら 約150KB)
    Serial.printf("動き: 画面のスプライトを作れません(PSRAM 空き %lu)\n", (unsigned long)ESP.getFreePsram());
    delete anFull;
    anFull = nullptr;
    return false;
  }
  return true;
}

// お知らせの箱を真ん中から広げて出し、今まで通り 1.2秒待つ。動かさないなら false
bool toastAnim(const char* msg) {
  if (!setAnim || !animFullAlloc()) return false;
  animFinish();
  const int bx = 16, by = 96, bw = 208, bh = 48;
  gx = anFull;
  gx->fillRect(bx, by, bw, bh, TOAST_KEY);   // 角の外は透明(下の画面のまま)
  paintBox(bx, by, bw, bh, true);
  gx->setFont(&fonts::lgfxJapanGothic_16);
  gx->setTextDatum(middle_center);
  gx->setTextColor(COL_HTEXT);
  gx->drawString(msg, 120, 120);
  gx = &lcd;
  uint32_t st = millis();
  for (;;) {
    uint32_t el = millis() - st;
    float p = el >= TOAST_OPEN_MS ? 1.0f : (float)el / TOAST_OPEN_MS;
    float e = 1.0f - (1.0f - p) * (1.0f - p) * (1.0f - p);
    int w = 40 + (int)lroundf((bw - 40) * e), h = 12 + (int)lroundf((bh - 12) * e);
    uint32_t t1 = micros();
    lcd.setClipRect(120 - w / 2, 120 - h / 2, w, h);
    anFull->pushSprite(&lcd, 0, 0, TOAST_KEY);
    lcd.clearClipRect();
    animPushUs += micros() - t1;
    animFrames++;
    if (p >= 1.0f) break;
    vTaskDelay(1);
  }
  animCount++;
  delay(1200);
  return true;
}

void drawListRow(int i) {
  if (listKind == L_FIND) { findDrawCell(i); return; }   // step161
  if (listKind == L_JACKET) { jktDrawCell(i); return; }  // step163
  if (listKind == L_LISTEN) return;    // step173
  animFinish();                        // step128
  int y = LIST_Y0 + (visRow(i) - listTop) * ROW_H;   // step64: 見出しの分も数える
  if (i == listCursor) drawSetPos();
  drawListRowAt(i, y, -1, false);
}

// step23: i 行目が画面に出ていれば描き直す
void drawRowIfShown(int i) {
  int v = visRow(i);                   // step64
  if (v >= listTop && v < listTop + ROWS) drawListRow(i);
}

// step89: 情報の画面で、INFO_xxx の行が今のページにあって見えていれば描き直す
void drawInfoIfShown(int id) {
  int r = infoRowOf(id);
  if (r >= 0) drawRowIfShown(r);
}

void drawScrollBar() {
  int n = visCount();                  // step64: 見出しも数える
  int x = LIST_W + 2, h = ROWS * ROW_H;
  lcd.fillRect(x, LIST_Y0, 240 - x, h, COL_BG);
  if (n <= ROWS) return;
  int th = max(h * ROWS / n, 8);
  int ty = LIST_Y0 + (h - th) * listTop / (n - ROWS);
  lcd.fillRect(x, LIST_Y0, 240 - x, h, COL_BARBG);
  lcd.fillRect(x, ty, 240 - x, th, COL_LABEL);
}

void drawListRows() {
  animActive = false;                  // step128: 全部描き直すので動きはやめる
  if (listKind == L_FIND) { findDraw(); return; }   // step161
  if (listKind == L_JACKET) { jktDraw(); return; }  // step163
  if (listKind == L_LISTEN) { stDraw(); return; }   // step173
  for (int r = 0; r < ROWS; r++) {
    int it = visItem(listTop + r);     // step64: 設定は見出しの行が入る
    if (it < 0) drawSecHead(-1 - it, LIST_Y0 + r * ROW_H);
    else drawListRow(it);
  }
  drawScrollBar();
  if (listCount() == 0) {
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextDatum(middle_left);
    lcd.setTextColor(onBg(COL_LABEL, COL_SEL));
    lcd.drawString(listKind == L_PLAYLISTS ? "(m3u がありません)" : "(何もありません)", 10, LIST_Y0 + ROW_H / 2);
  }
}

void drawListAll() {
  animActive = false;                  // step128
  lcd.fillRect(0, 28, 240, LCD_H - 28, COL_BG);
  drawHeader(listTitle());
  drawListRows();
  if (listKind == L_BPM) { bpmDrawFkBar(); bpmDrawGfx(); }   // step81
  if (listKind == L_FIND) findDrawFkBar();   // step161
}

// ---- step23: SD 全体の曲の数を、loop の中で少しずつ数える(情報の画面を開いている間だけ) ----
// 開けるファイルは同時に SD_MAX_FILES(2)個まで。読み込みタスクが曲を1つ、ここがフォルダを1つ開く。
// プレイリストの書き換え(2つ開く)と重ならないよう、情報の画面を閉じたら数えるのをやめる(次に開いたら数え直す)
// まだ見ていないフォルダのパスは、PSRAM の 32KB に '\0' 区切りで積む(フォルダが多くても内蔵 RAM を使わない)
const size_t SCAN_BUF_BYTES = 32 * 1024;
char*    scanBuf = nullptr;
size_t   scanLen = 0;                  // 積んである量
File     scanDir;                      // 今見ているフォルダ
uint32_t scanStartAt = 0;

void scanPush(const char* p) {
  size_t n = strlen(p) + 1;
  if (scanLen + n > SCAN_BUF_BYTES) { scanCut = true; return; }
  memcpy(scanBuf + scanLen, p, n);
  scanLen += n;
}

// 一番最後に積んだパスを out に取り出す。空なら false
bool scanPop(String& out) {
  if (scanLen == 0) return false;
  size_t end = scanLen - 1;            // 最後の '\0'
  size_t st = end;
  while (st > 0 && scanBuf[st - 1] != 0) st--;
  out = scanBuf + st;
  scanLen = st;
  return true;
}

void startSongCount() {
  if (songCounted || songCounting) return;
  if (catState) return;                // step46: 目録を作っている間は数えない(フォルダを開いたままにするので、ぶつかる)
  scanBuf = (char*)heap_caps_malloc(SCAN_BUF_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!scanBuf) { Serial.println("曲の数: メモリが足りず数えられません"); return; }
  songCounting = true;
  songCount = 0;
  scanCut = false;
  scanLen = 0;
  scanPush("/");
  scanStartAt = millis();
}

void stopSongCount() {
  if (scanDir) scanDir.close();
  if (scanBuf) { heap_caps_free(scanBuf); scanBuf = nullptr; }
  scanLen = 0;
  songCounting = false;
}

// ms ミリ秒だけ数える。数え終わったら true
bool stepSongCount(uint32_t ms) {
  if (!songCounting) return false;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (!scanDir) {
      String p;
      if (!scanPop(p)) {
        stopSongCount();
        songCounted = true;
        Serial.printf("曲の数: %d曲%s(%lums)\n", songCount, scanCut ? "(数えなかったフォルダあり)" : "",
                      (unsigned long)(millis() - scanStartAt));
        return true;
      }
      scanDir = SD.open(p);
      if (scanDir && !scanDir.isDirectory()) scanDir.close();
      continue;
    }
    bool isDir = false;
    String p = scanDir.getNextFileName(&isDir);   // ファイルを開かずに名前だけ読む(フルパスで返る)
    if (p.length() == 0) { scanDir.close(); continue; }
    const char* base = p.c_str() + p.lastIndexOf('/') + 1;
    int k = entryKind(base, isDir);
    if (k == K_DIR) {
      scanPush(p.c_str());
    } else if (k == K_AUDIO) {
      songCount++;
    }
  }
  return false;
}

// 一覧を開く。selectName があれば、その名前の行にカーソルを置く
void openList(int kind, int cursor, const char* selectName) {
  if (goomOn) goomClose(false);          // step34: 画面いっぱいの絵を閉じてから
  if (kind != L_INFO) stopSongCount();   // step23
  String sel = selectName ? selectName : "";   // browse の中を指していても消えないよう先に写す
  screen = SCR_LIST;
  listKind = kind;
  if (kind != L_LISTEN) stFree();        // step173
  listGeom();                          // step81: BPM の画面は行の所が狭い
  eqEditing = false;                   // step21
  setEditing = false;                  // step23
  fkEditing = false;                   // step24
  pdItemEditing = false;               // step27
  bpmEditing = false;                  // step80
  pdKey = -1;                          // step24: 一覧を描くので、プルダウンは消える
  saveSettings();                      // step23: 変えた値があれば書く
  if (kind == L_INFO && !catChecked) catInfoLoad();   // step46: SD に目録があるか見る(最初の1回)
  if (kind == L_INFO) startSongCount();   // step23: まだ数えていなければ数え始める
  browse.release();
  browseHasAudio = false;
  browseCut = false;
  if (kind == L_BROWSE) {
    const char* dirs[] = { browseDir.c_str() };
    browseCut = collectEntries(dirs, 1, (1 << K_DIR) | (1 << K_LIST) | (1 << K_AUDIO), false, browse);
    for (int i = 0; i < browse.size(); i++) {
      if (browse.kind(i) == K_AUDIO) { browseHasAudio = true; break; }
    }
    Serial.printf("フォルダ %s: %d 項目%s  空きメモリ=%lu\n", browseDir.c_str(), browse.size(),
                  browseCut ? "(一部)" : "", (unsigned long)ESP.getFreeHeap());
    if (sel.length() > 0) {
      for (int i = 0; i < browse.size(); i++) {
        if (sel == browse.name(i)) { cursor = i + (browseHasAudio ? 1 : 0); break; }
      }
    }
  } else if (kind == L_PLAYLISTS || kind == L_ADDTO) {
    const char* dirs[] = { "/", PLAYLIST_DIR };
    browseCut = collectEntries(dirs, 2, 1 << K_LIST, true, browse);
  } else if (kind == L_BTDEV) {
    refreshBtRows();
  } else if (kind == L_PLVIEW) {
    loadM3u(plPath, browse, browseCut);
    Serial.printf("プレイリスト %s: %d 曲  空きメモリ=%lu\n", plPath.c_str(), browse.size(),
                  (unsigned long)ESP.getFreeHeap());
  }
  int n = listCount();
  listCursor = constrain(cursor, 0, max(n - 1, 0));
  listTop = constrain(visRow(listCursor) - ROWS / 2, 0, max(visCount() - ROWS, 0));   // step64
  listTop = visTopFor(listCursor, listTop);
  if (kind == L_JACKET) listTop = jktTop;   // step163: 段。見える所に入れるのは jktFixTop
  if (!animSlideStart()) drawListAll();   // step129: 決定・戻るで来たときは横に流して入れ替える
}

void listMove(int delta) {
  int n = listCount();
  if (n == 0) return;
  animFinish();                                   // step128: 前の動きを終わりの絵にしてから
  int old = listCursor, oldTop = listTop;
  listCursor = (listCursor + delta + n) % n;      // 端まで行ったら反対側へ
  int top = visTopFor(listCursor, listTop);       // step64: 設定は見出しも数える
  listTop = top;
  if (animList(old, oldTop)) {                    // step128: なめらかに動かす(絵は loop の animTick で送る)
    if (old != listCursor && listCursor >= 0) drawSetPos();
  } else if (top != oldTop) {
    drawListRows();
  } else {
    drawListRow(old);
    drawListRow(listCursor);
  }
}

// step49: step 行ずつ動かす(押し続けている間だけ使う)。端で止まる(反対側へは、離してもう一度押す)
void listPage(int dir, int step) {
  int n = listCount();
  if (n == 0) return;
  int c = dir > 0 ? min(listCursor + step, n - 1) : max(listCursor - step, 0);
  if (c == listCursor) return;
  animSkip = true;                     // step128: 何行も飛ぶときは動かさない
  listMove(c - listCursor);
}

// 再生画面に戻る(一覧のメモリは返す)
void enterPlayer() {
  animFree();                          // step128: 動きのスプライトを返す
  screen = SCR_PLAYER;
  eqEditing = false;
  setEditing = false;                  // step23
  fkEditing = false;                   // step24
  pdItemEditing = false;               // step27
  bpmEditing = false;                  // step80
  pdKey = -1;
  saveSettings();
  stopSongCount();
  browse.release();
  libFree();                           // step47: 読んでいた目録を返す
  stFree();                            // step173
  drawStaticParts();
  playerDirty = true;
}

// 一覧の list(フォルダの中身)から再生する。firstIdx は list の番号(-1ならフォルダの最初から)
void playFolder(int firstIdx) {
  srcKind = SRC_FOLDER;
  srcPath = browseDir;
  setQueue(browse, browseDir, firstIdx);
  enterPlayer();
}

void playM3u(const String& path) {
  browse.release();                            // 先にメモリを返してから読む
  NameList list;
  bool cut;
  int n = loadM3u(path, list, cut);
  Serial.printf("プレイリスト %s: %d 曲\n", path.c_str(), n);
  if (n == 0) {
    showToast("曲が見つかりません");
    openList(listKind, listCursor, nullptr);   // 一覧を読み直す
    return;
  }
  srcKind = SRC_M3U;
  srcPath = path;
  setQueue(list, "/", -1);
  enterPlayer();
}

// 追加先を選ぶ画面を開く。path は曲(先頭 "/")、isFolder ならフォルダ(最後に "/")
void startAdd(const String& path, bool isFolder) {
  addPath = path;
  addIsFolder = isFolder;
  addFromKind = screen == SCR_PLAYER ? -1 : listKind;
  addFromCursor = listCursor;
  if (addFromKind != L_QUEUE) addNxIdx = -1;             // step170: 「割り込みをやめる」は再生中のリストからだけ
  openList(L_ADDTO, addFromKind < 0 ? 2 : 0, nullptr);   // step170: 一覧からは「次に再生」、再生画面からは「新しいプレイリスト」に合わせる
}

// step170: path(先頭 "/"。フォルダなら最後に "/")を今の曲の後に入れて、知らせを出す
void nxAddPath(const String& path, bool isFolder) {
  NameList tracks;
  if (isFolder) {
    const char* dirs[] = { path.c_str() };
    collectEntries(dirs, 1, 1 << K_AUDIO, true, tracks);
  } else {
    tracks.reserve(path.length() + 1, 1);
    tracks.add(K_AUDIO, path.c_str() + 1);
  }
  const char* why = "";
  const int all = tracks.size(), n = nxInsert(tracks, why);
  tracks.release();
  char msg[48];
  if (n == 0) snprintf(msg, sizeof(msg), "%s", why);
  else if (!isFolder) snprintf(msg, sizeof(msg), "次に再生します");
  else snprintf(msg, sizeof(msg), n < all ? "次に再生(%d曲まで)" : "次に再生(%d曲)", n);
  showToast(msg);
}

// step170: 追加先の一番上の行
void nxPicked() {
  const int nx = addNxIdx;
  addNxIdx = -1;
  browse.release();
  if (nx >= 0) showToast(nxCancel(nx) ? "やめました" : "やめられませんでした");
  else nxAddPath(addPath, addIsFolder);
  returnFromAdd();
}

// step170: loop から毎回。割り込ませた曲からほかの曲へ移って 1秒たったら、鳴らし終えた分をリストから外す
void nxTick() {
  static int seen = -2;
  static uint32_t seenVer = 0, at = 0;
  static bool done = false;
  if (curIdx != seen || queueVersion != seenVer) { seen = curIdx; seenVer = queueVersion; at = millis(); done = false; }
  if (done || !nxAny || curIdx < 0 || millis() - at < 1000) return;
  if (switchReq >= 0 || pendingSwitch || muting) return;
  int dropped = 0;
  xSemaphoreTake(queueLock, portMAX_DELAY);
  if (curIdx == seen && !pendingSwitch && !muting) {
    for (int k = (int)order.size() - 1; k >= 0; k--) {
      if (queue.kind(order[k]) != K_NEXTED || order[k] == curIdx) continue;
      order.erase(order.begin() + k);
      if (k < curPos) curPos = curPos - 1;
      if (screen == SCR_LIST && listKind == L_QUEUE && k < listCursor) listCursor--;
      dropped++;
    }
    done = true;
  }
  xSemaphoreGive(queueLock);
  if (!dropped) return;
  Serial.printf("次に再生: 鳴らし終えた %d 曲を外しました(今は %d/%u)\n", dropped, curPos + 1, (unsigned)order.size());
  if (screen == SCR_LIST && listKind == L_QUEUE) {
    listCursor = constrain(listCursor, 0, max((int)order.size() - 1, 0));
    listTop = constrain(visTopFor(listCursor, listTop), 0, max(visCount() - ROWS, 0));
    if (pdKey < 0) drawListAll();      // プルダウンを開いていれば、閉じたときに描く
  }
}

// step170: シリアル nx
void nxSerial(char* const* w, int n) {
  const char* why = "";
  if (n >= 3 && strcmp(w[1], "del") == 0) {
    int k = atoi(w[2]) - 1;
    if (k >= 0 && k < (int)order.size()) nxCancel(order[k]);
  } else if (n >= 2) {
    String p;
    bool folder = false;
    if (strcmp(w[1], "dir") == 0) { p = nowPlayingPath(); p = p.substring(0, p.lastIndexOf('/') + 1); folder = true; }
    else if (n >= 3 && strcmp(w[1], "cat") == 0) {
      const bool had = libOk;
      if (!had) libLoad();
      uint32_t k = (uint32_t)atoi(w[2]);
      if (libOk && k < libV.nTracks) p = libTrackPath(k);
      if (!had) libFree();
    } else {
      int k = atoi(w[1]) - 1;
      if (k >= 0 && k < (int)order.size()) p = queueFull(order[k]);
    }
    if (p.length() < 2) { Serial.println("[シリアル] nx [N|cat N|dir|del N]"); return; }
    NameList tracks;
    if (folder) {
      const char* dirs[] = { p.c_str() };
      collectEntries(dirs, 1, 1 << K_AUDIO, true, tracks);
    } else tracks.add(K_AUDIO, p.c_str() + 1);
    if (nxInsert(tracks, why) == 0) Serial.printf("[シリアル] nx: %s\n", why);
  }
  Serial.printf("[シリアル] 再生中のリスト %u 曲、今 %d 番目、割り込み=%d、元の曲=%d\n", (unsigned)order.size(), curPos + 1, nxAny, nxAnchor);
  for (int k = max(curPos - 2, 0); k < (int)order.size() && k < curPos + 8; k++) {
    const uint8_t kd = queue.kind(order[k]);
    Serial.printf("  %d: %s%s%s\n", k + 1, k == curPos ? "[今] " : "", kd == K_NEXT ? "[次に] " : kd == K_NEXTED ? "[割り込み] " : "", queue.name(order[k]));
  }
}

// 追加を始めた画面へ戻る
void returnFromAdd() {
  addNxIdx = -1;                       // step170
  if (addFromKind < 0) enterPlayer();
  else openList(addFromKind, addFromCursor, nullptr);
}

// target(先頭 "/"。空なら新しく作る)に addPath の曲を追加する
void doAdd(String target) {
  browse.release();                    // 追加先の一覧はもう使わないので、先にメモリを返す
  bool isNew = target.length() == 0;
  if (isNew) {
    target = newPlaylistPath();
    if (target.length() == 0) {
      showToast("作れませんでした");
      returnFromAdd();
      return;
    }
  }
  NameList tracks;
  if (addIsFolder) {
    const char* dirs[] = { addPath.c_str() };
    collectEntries(dirs, 1, 1 << K_AUDIO, true, tracks);
  } else {
    tracks.reserve(addPath.length() + 1, 1);
    tracks.add(K_AUDIO, addPath.c_str() + 1);   // 先頭の "/" を除く
  }
  char msg[48];
  if (tracks.size() == 0) {
    snprintf(msg, sizeof(msg), "曲がありません");
  } else if (!isNew && !addIsFolder && m3uContains(target, tracks.name(0))) {
    snprintf(msg, sizeof(msg), "もう入っています");
  } else {
    int n = appendToM3u(target, tracks);
    favVer++;                          // step158
    if (n < 0) snprintf(msg, sizeof(msg), "書き込めませんでした");
    else if (isNew) snprintf(msg, sizeof(msg), "%s を作成(%d曲)", displayName(target.c_str()).c_str(), n);
    else snprintf(msg, sizeof(msg), "追加しました(%d曲)", n);
  }
  tracks.release();
  showToast(msg);
  returnFromAdd();
}

// プレイリストの中身を開く(path は先頭 "/")
void openPlView(const String& path) {
  plPath = path;
  plFromKind = listKind;
  plFromCursor = listCursor;
  openList(L_PLVIEW, 0, nullptr);
}

// 確認画面を開く。idx は外す曲の番号(削除なら -1)
void startConfirm(int action, int idx) {
  confirmAction = action;
  confirmIdx = idx;
  confirmPath = action == CF_REMOVE ? String("/") + browse.name(idx) : String();   // step170
  confirmName = action == CF_REMOVE ? displayName(browse.name(idx)) : histIs(plPath) ? String("最近・よく聞く曲") : displayName(plPath.c_str());
  openList(L_CONFIRM, 1, nullptr);     // 間違えて決定しないよう「やめる」から
}

// 確認画面から、プレイリストの中身へ戻る(カーソルは操作した行に置く)
void backToPlView() {
  openList(L_PLVIEW, confirmAction == CF_REMOVE ? confirmIdx + 1 : 9999, nullptr);
}

void doConfirm() {
  if (histIs(plPath)) {                // step160: 一覧のファイルではなく、聞いた記録の方を消す
    bool rm = confirmAction == CF_REMOVE;
    bool ok = rm ? histRemoveAt(confirmIdx) : histClear();
    showToast(ok ? (rm ? "外しました" : "消しました") : "書き込めませんでした");
    if (ok && !rm) openList(plFromKind, plFromCursor, nullptr);
    else backToPlView();
    return;
  }
  if (confirmAction == CF_REMOVE) {
    bool ok = rewriteM3u(plPath, confirmIdx);
    favVer++;                          // step158
    Serial.printf("%s の %d 曲目を外す: %s\n", plPath.c_str(), confirmIdx + 1, ok ? "OK" : "失敗");
    showToast(ok ? "外しました" : "書き込めませんでした");
    backToPlView();
  } else {
    bool ok = SD.remove(plPath);
    favVer++;                          // step158
    Serial.printf("%s を削除: %s\n", plPath.c_str(), ok ? "OK" : "失敗");
    showToast(ok ? "削除しました" : "削除できませんでした");
    if (ok) openList(plFromKind, plFromCursor, nullptr);
    else backToPlView();
  }
}

// 再生画面でメニューを長押し: 再生中の曲を追加
void addNowPlaying() {
  addNxIdx = -1;                       // step170
  String p = nowPlayingPath();
  if (p.length() == 0) {
    showToast("再生中の曲がありません");
    enterPlayer();
    return;
  }
  startAdd(p, false);
}

// ---------------- お気に入り(step158) ----------------
// 中身はふつうの m3u8(FAV_LIST)。読み書きはプレイリストと同じ関数

// お気に入りの曲の数(無ければ 0)
int favCount() {
  if (songCounting || !favSdLock()) return 0;
  NameList list;
  bool cut;
  int n = loadM3u(FAV_LIST, list, cut);
  favSdUnlock();
  return n;
}

// 今の曲を入れる・外す。msg に知らせる言葉。できたら true
bool favToggle(String& msg) {
  String p = nowPlayingPath();
  if (p.length() < 2) { msg = "再生中の曲がありません"; return false; }
  if (songCounting) { msg = "曲を数えています"; return false; }          // フォルダを開いたままなので、ファイルを開けない
  if (!favSdLock()) { msg = "もう一度押してください"; return false; }
  const char* track = p.c_str() + 1;   // プレイリストの中の形(先頭の "/" なし)
  // 読み込みタスクが次の曲を見ている間は開けないことがある。「無い」と間違えないよう、少し待って確かめる
  for (int t = 0; t < 10; t++) {
    File f = SD.open(FAV_LIST);
    if (f) { f.close(); break; }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  NameList list;
  bool cut, ok = true, had = false;
  loadM3u(FAV_LIST, list, cut);
  for (int i = list.size() - 1; i >= 0 && ok; i--) {     // 後ろから外す(前の番号がずれない)
    if (strcasecmp(list.name(i), track) != 0) continue;  // FAT は大文字・小文字を区別しない
    had = true;
    ok = rewriteM3u(FAV_LIST, i);
  }
  if (had) {
    msg = ok ? "お気に入りから外しました" : "書き込めませんでした";
  } else if (cut) {
    ok = false;
    msg = "お気に入りがいっぱいです";
  } else if (relativePath(m3uDir(FAV_LIST), track).length() > 250) {   // loadM3u は 255 バイトより長い行を読まない
    ok = false;
    msg = "曲の場所が長すぎます";
  } else {
    if (!SD.exists(PLAYLIST_DIR)) SD.mkdir(PLAYLIST_DIR);
    NameList one;
    one.reserve(p.length() + 1, 1);
    one.add(K_AUDIO, track);
    ok = appendToM3u(FAV_LIST, one) == 1;
    msg = ok ? "お気に入りに入れました" : "書き込めませんでした";
  }
  favSdUnlock();
  if (ok) favNow = had ? 0 : 1;
  favVer++;                            // 曲が変わっていたかもしれないので、loop の favUpdate で見直す
  Serial.printf("お気に入り: %s → %s\n", p.c_str(), msg.c_str());
  return ok;
}

// loop から毎回: 曲が変わったとき・リストを書き換えたときに、今の曲が入っているか見る
void favUpdate() {
  static int      seenIdx  = -2;
  static uint32_t seenQVer = 0, seenVer = 0;
  int idx = curIdx;
  uint32_t qv = queueVersion;
  if (idx < 0 || songCounting || (idx == seenIdx && qv == seenQVer && favVer == seenVer)) return;
  if (favSdBusy()) return;             // まとめて測るタスクが SD を使っている。次の回に
  seenIdx = idx;
  seenQVer = qv;
  seenVer = favVer;
  loopDid |= LD_TAGS;
  String p = nowPlayingPath();
  favNow = p.length() > 1 && m3uContains(FAV_LIST, p.c_str() + 1) ? 1 : 0;
}

// ---------------- 最近聞いた曲・よく聞く曲(step160) ----------------
// 読み込みタスクが次の曲を見ている間は開けないことがあるので、少し待ってやり直す
File histOpen(const char* path, const char* mode) {
  File f;
  for (int t = 0; t < 10 && !f; t++) {
    f = SD.open(path, mode);
    if (!f) vTaskDelay(pdMS_TO_TICKS(20));
  }
  return f;
}

// 記録を読んで、同じ曲の行を足し合わせたもの(PSRAM)。it は古い順
struct HistData {
  struct Item { uint32_t off, cnt, last, hash; };
  char* buf = nullptr;
  std::vector<Item, PsAlloc<Item>> it;
  uint32_t lines = 0;
  ~HistData() { free(buf); }
  const char* path(const Item& a) const { return buf + a.off; }

  static uint32_t hashOf(const char* s) {        // FAT と同じく、英字の大文字・小文字は区別しない
    uint32_t h = 2166136261u;
    for (; *s; s++) h = (h ^ (uint8_t)tolower((uint8_t)*s)) * 16777619u;
    return h;
  }

  // 無ければ空のまま true。読めなければ false(このときは書き直さないこと)
  bool load(const char* file) {
    String tmp = String(file) + ".tmp";
    if (!SD.exists(file)) {
      if (!SD.exists(tmp)) return true;
      SD.rename(tmp, file);                      // 書き直しの途中で止まっていた
    }
    File f = histOpen(file, FILE_READ);
    if (!f) return false;
    size_t size = f.size();
    if (size > 2 * 1024 * 1024) { f.close(); return false; }
    buf = (char*)heap_caps_malloc(size + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t got = 0;
    while (buf && got < size) {
      int n = f.read((uint8_t*)buf + got, size - got < 16384 ? size - got : 16384);
      if (n <= 0) break;
      got += n;
    }
    f.close();
    if (!buf || got != size) return false;
    buf[size] = 0;
    size_t guess = 0;
    for (size_t i = 0; i < size; i++) if (buf[i] == '\n') guess++;
    it.reserve(guess + 1);
    for (char* p = buf; p < buf + size;) {
      char* e = (char*)memchr(p, '\n', buf + size - p);
      char* next = e ? e + 1 : buf + size;
      if (e) *e = 0;
      size_t n = strlen(p);
      if (n && p[n - 1] == '\r') p[n - 1] = 0;
      char* q = p;
      uint32_t c = 0;
      while (isdigit((uint8_t)*q) && c < 100000) c = c * 10 + (*q++ - '0');
      // 途中で電源が切れてつながった行(タブが 2つ)などは捨てる
      if (c > 0 && *q == '\t' && q[1] == '/' && q[2] && !strchr(q + 1, '\t')) it.push_back({ (uint32_t)(q + 1 - buf), c, lines, hashOf(q + 1) });
      lines++;
      p = next;
    }
    merge();
    return true;
  }

  void merge() {
    const char* b = buf;
    std::sort(it.begin(), it.end(), [b](const Item& x, const Item& y) {
      if (x.hash != y.hash) return x.hash < y.hash;
      int k = strcasecmp(b + x.off, b + y.off);
      return k ? k < 0 : x.last < y.last;
    });
    size_t w = 0;
    for (size_t i = 0; i < it.size(); i++) {
      if (w && it[w - 1].hash == it[i].hash && strcasecmp(b + it[w - 1].off, b + it[i].off) == 0) {
        uint32_t c = it[w - 1].cnt + it[i].cnt;
        it[w - 1] = it[i];                       // 新しい方の書き方・順番
        it[w - 1].cnt = c;
      } else it[w++] = it[i];
    }
    it.resize(w);
    std::sort(it.begin(), it.end(), [](const Item& x, const Item& y) { return x.last < y.last; });
  }

  // 1曲 1行で書き直す(.tmp に書いてから入れ替える)
  bool save(const char* file) {
    size_t from = it.size() > (size_t)HIST_MAX ? it.size() - HIST_MAX : 0;
    if (from) it.erase(it.begin(), it.begin() + from);
    String tmp = String(file) + ".tmp";
    SD.remove(tmp);
    File f = histOpen(tmp.c_str(), FILE_WRITE);
    if (!f) return false;
    std::vector<char, PsAlloc<char>> o;
    o.reserve(16384 + 600);
    bool ok = true;
    for (size_t i = 0; i < it.size() && ok; i++) {
      char num[12];
      int k = snprintf(num, sizeof(num), "%lu\t", (unsigned long)it[i].cnt);
      const char* p = path(it[i]);
      o.insert(o.end(), num, num + k);
      o.insert(o.end(), p, p + strlen(p));
      o.push_back('\n');
      if (o.size() >= 16384 || i + 1 == it.size()) {
        ok = f.write((const uint8_t*)o.data(), o.size()) == o.size();
        o.clear();
      }
    }
    f.close();
    if (!ok) { SD.remove(tmp); return false; }
    if (SD.exists(file) && !SD.remove(file)) return false;
    return SD.rename(tmp, file);
  }

  // 出す曲を選ぶ。most = 2回から、多い順(同じなら新しい順)、そうでなければ新しい順
  void pick(bool most, std::vector<Item, PsAlloc<Item>>& out) const {
    out.clear();
    for (size_t i = it.size(); i-- > 0;) if (!most || it[i].cnt >= 2) out.push_back(it[i]);
    if (most) std::sort(out.begin(), out.end(), [](const Item& x, const Item& y) { return x.cnt != y.cnt ? x.cnt > y.cnt : x.last > y.last; });
    if (out.size() > (size_t)HIST_SHOW) out.resize(HIST_SHOW);
  }
};

// まだ書いていない行を足す。SD をほかが使っていれば次の回に(force = 電源を切る前など)
void histFlush(bool force) {
  static uint32_t triedAt = 0;
  static int fails = 0;
  if (!histPend.length() || songCounting || favSdBusy()) return;
  if (!force && (catState != 0 || millis() - triedAt < 1000)) return;
  triedAt = millis();
  loopDid |= LD_TAGS;
  if (!SD.exists("/.player")) SD.mkdir("/.player");
  if (!SD.exists(HIST_FILE)) {         // 書き直しの途中で止まっていたら、先に戻す(空のファイルを作ると前の記録が消える)
    String tmp = String(HIST_FILE) + ".tmp";
    if (SD.exists(tmp)) SD.rename(tmp, HIST_FILE);
  }
  File f = SD.open(HIST_FILE, FILE_APPEND);
  bool ok = f && f.write((const uint8_t*)histPend.c_str(), histPend.length()) == histPend.length();
  if (f) f.close();
  if (!ok && ++fails < 10) return;
  if (!ok) Serial.println("聞いた曲: 書けませんでした");
  fails = 0;
  histPend = "";
}

// loop から毎回: 今の曲を HIST_SEC 聞いたら 1回と数える
void histTick() {
  static String   path;
  static int      seenIdx  = -2;
  static uint32_t seenQVer = 0, lastPb = 0, heard = 0;       // heard = 本当に進んだ分(曲の時間、バイト)
  static bool     counted  = false;
  if (rxMode) return;
  histFlush(false);
  int idx = curIdx;
  uint32_t qv = queueVersion, pb = playedBytes;
  if (idx < 0) return;
  if (idx != seenIdx || qv != seenQVer) {
    seenIdx = idx;
    seenQVer = qv;
    String p = nowPlayingPath();
    if (p != path) {                   // リストが変わっただけで同じ曲なら、続きとして数える
      path = p;
      heard = 0;
      counted = false;
      lastPb = pb;
      return;
    }
  }
  if (casActive) { lastPb = pb; return; }   // step166: 巻き戻し・早送りで動いた分は、聞いた時間に数えない
  if (pb < lastPb) {
    if (pb < 5 * BYTES_PER_SEC) { heard = 0; counted = false; }   // 頭に戻った(1曲リピート・前へ)
  } else if (pb - lastPb < 2 * BYTES_PER_SEC) {
    heard += pb - lastPb;              // 大きく進んだときは早送りなので数えない
  }
  lastPb = pb;
  if (counted || alRing || path.length() < 2) return;
  uint32_t need = HIST_SEC * BYTES_PER_SEC, total = totalPcm;
  if (total > 0 && total / 2 < need) need = total / 2;
  if (heard < need || heard == 0) return;
  counted = true;
  if (path.length() > 250 || path.indexOf('\t') >= 0 || histPend.length() > 4000) return;   // loadM3u は 255 バイトより長い行を読まない
  histPend += "1\t" + path + "\n";
  Serial.printf("聞いた曲: %s\n", path.c_str());
}

// 一覧のファイルを作る。曲の数を返す(SD が使えなければ -1)
int histMake(bool most) {
  uint32_t t0 = millis();
  histCntN = 0;
  if (songCounting || !favSdLock()) return -1;
  histFlush(true);
  int n = -1;
  {
    HistData d;
    if (d.load(HIST_FILE)) {
      if (d.lines > d.it.size() + HIST_SLACK || d.it.size() > (size_t)HIST_MAX) {
        bool ok = d.save(HIST_FILE);
        Serial.printf("聞いた曲: %lu 行を %u 曲に書き直し %s\n", (unsigned long)d.lines, (unsigned)d.it.size(), ok ? "OK" : "失敗");
      }
      std::vector<HistData::Item, PsAlloc<HistData::Item>> v;
      d.pick(most, v);
      n = (int)v.size();
      std::vector<char, PsAlloc<char>> o;
      const char* head = "#EXTM3U\n";
      o.insert(o.end(), head, head + strlen(head));
      for (int i = 0; i < n; i++) {
        const char* p = d.path(v[i]);
        o.insert(o.end(), p, p + strlen(p));     // "/" から始まる場所は、loadM3u がそのまま SD の一番上から見る
        o.push_back('\n');
        histCnt[i] = v[i].cnt > 65535 ? 65535 : v[i].cnt;
      }
      if (n > 0) {
        File f = histOpen(most ? HIST_MOST : HIST_RECENT, FILE_WRITE);
        if (!f || f.write((const uint8_t*)o.data(), o.size()) != o.size()) n = -1;
        if (f) f.close();
      } else SD.remove(most ? HIST_MOST : HIST_RECENT);
      if (most && n > 0) histCntN = n;
      Serial.printf("聞いた曲: %s %d 曲(覚えている %u 曲・%lu 行、%lu ms)\n", most ? "よく聞く曲" : "最近聞いた曲", n, (unsigned)d.it.size(),
                    (unsigned long)d.lines, (unsigned long)(millis() - t0));
    }
  }
  favSdUnlock();
  return n;
}

// 開いている一覧の idx 番目の曲の記録を消して、一覧を作り直す
bool histRemoveAt(int idx) {
  if (songCounting || !favSdLock()) return false;
  histFlush(true);
  bool ok = false;
  {
    NameList list;
    bool cut;
    loadM3u(plPath, list, cut);
    HistData d;
    if (idx >= 0 && idx < list.size() && d.load(HIST_FILE)) {
      String p = String("/") + list.name(idx);
      for (size_t i = 0; i < d.it.size(); i++) {
        if (strcasecmp(d.path(d.it[i]), p.c_str()) != 0) continue;
        d.it.erase(d.it.begin() + i);
        ok = d.save(HIST_FILE);
        break;
      }
      Serial.printf("聞いた曲: %s の記録を消す: %s\n", p.c_str(), ok ? "OK" : "失敗");
    }
  }
  favSdUnlock();
  if (ok) histMake(plPath == HIST_MOST);
  return ok;
}

bool histClear() {
  if (songCounting || !favSdLock()) return false;
  histPend = "";
  SD.remove(String(HIST_FILE) + ".tmp");
  bool ok = !SD.exists(HIST_FILE) || SD.remove(HIST_FILE);
  if (ok) { SD.remove(HIST_RECENT); SD.remove(HIST_MOST); histCntN = 0; }
  favSdUnlock();
  Serial.printf("聞いた曲: 記録を全部消す: %s\n", ok ? "OK" : "失敗");
  return ok;
}

// ---------------- step173: 聴いた時間 ----------------
// 数えた分(stMs)を、行にして stPend へ
void stCommit() {
  uint32_t sec = stMs / 1000;
  if (sec == 0) return;
  stMs -= sec * 1000;
  int y = 0, m = 0, d = 0;
  if (stDay > 0) lt::civil(stDay, y, m, d);
  char b[64];
  snprintf(b, sizeof(b), "T\t%d\t%d\t%lu\nA\t%d\t%lu\t", y * 10000 + m * 100 + d, stHour, (unsigned long)sec, y * 100 + m, (unsigned long)sec);
  if (stPend.length() < 16000) stPend += String(b) + stArt + "\n";
}

// SD に足す。ほかが SD を使っていれば次の回に(force = 電源を切る前・画面を開くとき)
void stFlush(bool force) {
  static uint32_t triedAt = 0;
  if (!stPend.length() || songCounting || favSdBusy()) return;
  if (!force && (catState != 0 || millis() - triedAt < 2000)) return;
  triedAt = millis();
  loopDid |= LD_TAGS;
  if (!SD.exists("/.player")) SD.mkdir("/.player");
  if (!SD.exists(ST_FILE)) {           // まとめて書き直す途中で止まっていたら、先に戻す
    String tmp = String(ST_FILE) + ".tmp";
    if (SD.exists(tmp)) SD.rename(tmp, ST_FILE);
  }
  File f = SD.open(ST_FILE, FILE_APPEND);
  bool ok = f && f.write((const uint8_t*)stPend.c_str(), stPend.length()) == stPend.length();
  if (f) { stBig = f.size() > stCompactAt; f.close(); }
  if (ok) stPend = "";                 // 書けなければ、次の回にもう一度(stCommit が 16000 字で止める)
}

// loop から毎回。音が進んでいる間の時間を足す
void stTick() {
  static uint32_t last = 0, pb = 0, movedAt = 0, seenTag = UINT32_MAX;
  uint32_t now = millis(), dt = min(now - last, (uint32_t)3000);
  last = now;
  if (rxMode) return;
  uint32_t p = playedBytes;
  if (p != pb) { pb = p; movedAt = now; }
  bool on = !paused && !noPlayable && !casActive && !alRing && now - movedAt < 500;
  if (on) {
    int32_t day = 0;
    int hour = 0;
    if (rtcValid) { int64_t s = time(nullptr); day = (int32_t)(s / 86400); hour = (int)(s % 86400 / 3600); }
    if (day != stDay || hour != stHour) { stCommit(); stDay = day; stHour = hour; }
    if (tagVer != seenTag) {           // 曲が変わった
      seenTag = tagVer;
      String a = tagOk && tagInfo ? String(tagInfo->artist) : String();
      a.replace('\t', ' ');
      a.replace('\n', ' ');
      a.replace('\r', ' ');
      a.trim();
      if (a != stArt) { stCommit(); stArt = a; }
    }
    stMs += dt;
  }
  if (stMs >= 300000 || (!on && stMs >= 1000 && now - movedAt > 10000)) stCommit();
  stFlush(false);
  if (stBig && paused && now - movedAt > 15000 && !stD && !songCounting && catState == 0 && favSdLock()) {   // 大きくなったらまとめる
    stBig = false;
    stLoad();
    stCompactAt = max((uint32_t)(200 * 1024), stD ? (uint32_t)stD->size * 2 : 0);
    stFree();
    favSdUnlock();
  }
}

void stFree() {
  delete stD;
  stD = nullptr;
  stAsk = stDemo = false;
  if (stSpr) { stSpr->deleteSprite(); delete stSpr; stSpr = nullptr; }
}

bool stSave(const char* file, lt::Data& d) {
  String tmp = String(file) + ".tmp";
  std::vector<char, PsAlloc<char>> o;
  d.text(o);
  SD.remove(tmp);
  File f = histOpen(tmp.c_str(), FILE_WRITE);
  if (!f) return false;
  bool ok = true;
  for (size_t k = 0; k < o.size() && ok; k += 16384) {
    size_t n = min(o.size() - k, (size_t)16384);
    ok = f.write((const uint8_t*)o.data() + k, n) == n;
  }
  f.close();
  if (!ok) { SD.remove(tmp); return false; }
  if (SD.exists(file) && !SD.remove(file)) return false;
  return SD.rename(tmp, file);
}

// ファイルを読む(無ければ空)。読めなければ false。呼ぶ前に favSdLock
bool stRead(const char* file, lt::Data& d) {
  if (!SD.exists(file)) {
    String tmp = String(file) + ".tmp";
    if (SD.exists(tmp)) SD.rename(tmp, file);
  }
  size_t size = 0, got = 0;
  File f;
  if (SD.exists(file)) {
    f = histOpen(file, FILE_READ);
    if (!f) return false;
    size = f.size();
  }
  // 中身のほかに、表と書き直す分もいる(PsAlloc は取れないと止まるので、先に見る)
  if (heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) > size * 3 + 65536) d.buf = (char*)heap_caps_malloc(size + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  while (d.buf && got < size) {
    int n = f.read((uint8_t*)d.buf + got, min(size - got, (size_t)16384));
    if (n <= 0) break;
    got += n;
  }
  if (f) f.close();
  if (!d.buf || got != size) return false;
  d.size = size;
  d.parse();
  return true;
}

// 本物の記録を stD へ。行が余っていれば書き直す
bool stLoad() {
  uint32_t t0 = millis();
  delete stD;
  stD = new lt::Data;
  if (!stRead(ST_FILE, *stD)) { delete stD; stD = nullptr; return false; }
  size_t keep = stD->t.size() + stD->a.size();
  bool tidy = stD->lines > keep + 500, ok = tidy && stSave(ST_FILE, *stD);
  Serial.printf("聴いた時間: %lu 行(%u バイト)→ %u 行%s、%lu ms\n", (unsigned long)stD->lines, (unsigned)stD->size, (unsigned)keep,
                !tidy ? "" : ok ? " に書き直し" : " 書き直せません", (unsigned long)(millis() - t0));
  return true;
}

bool stOpen() {
  if (songCounting || !favSdLock()) return false;
  stCommit();
  stFlush(true);
  bool ok = stLoad();
  favSdUnlock();
  if (!ok) return false;
  stView = stPage = 0;
  stAsk = stDemo = false;
  openList(L_LISTEN, 0, nullptr);
  return true;
}

String stDur(uint32_t sec) {
  uint32_t m = sec / 60;
  if (m == 0) return sec ? "1分未満" : "0分";
  if (m < 60) return String(m) + "分";
  return String(m / 60) + "時間" + (m % 60 ? String(m % 60) + "分" : String());
}

int32_t stToday() { return rtcValid ? (int32_t)((int64_t)time(nullptr) / 86400) : 0; }

// もっと前の記録があるか
bool stOlder() {
  if (!stD || !rtcValid) return false;
  int32_t f = stD->first(), d = stToday();
  if (f == 0) return false;
  if (stView == ST_DAY) return f < d - 6 - 7 * stPage;
  if (stView == ST_MON) return lt::monOf(f) < lt::monOf(d) - 11 - 12 * stPage;
  return lt::monOf(f) < lt::monOf(d) - stPage;
}

// dx = 画面を替える、dy > 0 = 前へ、決定(ok)= 前へ・無ければ今へ、del = 消すか聞く
void stKeys(int dx, int dy, bool ok, bool del, bool back) {
  stEatBack = false;
  if (!dx && !dy && !ok && !del && !back) return;
  if (stAsk) {
    stAsk = false;
    stEatBack = back;
    if (ok) {
      bool done = false;
      if (stDemo) done = true;
      else if (!songCounting && favSdLock()) {
        stPend = "";
        stMs = 0;
        SD.remove(String(ST_FILE) + ".tmp");
        done = !SD.exists(ST_FILE) || SD.remove(ST_FILE);
        if (done) stLoad();
        favSdUnlock();
      }
      Serial.printf("聴いた時間: 記録を全部消す: %s\n", done ? "OK" : "失敗");
      showToast(done ? "消しました" : "消せませんでした");
      stPage = 0;
      drawListAll();
      return;
    }
  } else if (back) return;             // ふつうの「戻る」(listBack)
  else if (del) stAsk = true;
  else if (dx) { stView = (stView + dx + ST_VIEWS) % ST_VIEWS; stPage = 0; }
  else if (dy > 0) { if (!stOlder()) return; stPage++; }
  else if (dy < 0) { if (stPage == 0) return; stPage--; }
  else if (stOlder()) stPage++;
  else if (stPage) stPage = 0;
  else return;
  stDraw();
}

// 棒グラフ。n 本、cell = 1本の幅、mark = 色を変える棒(-1 なし)。上の線は切りのよい時間
void stBars(int top, int base, const uint32_t* v, int n, int cell, int bar, int mark) {
  static const uint16_t NICE[] = { 10, 20, 30, 60, 120, 180, 240, 360, 480, 600, 720, 1200, 1440, 1800, 3000, 4800, 6000, 12000, 18000, 30000, 45000 };
  uint32_t mx = 0;
  for (int i = 0; i < n; i++) mx = max(mx, v[i]);
  uint32_t lim = 45000;
  for (uint16_t k : NICE) if ((uint32_t)k * 60 >= mx) { lim = k; break; }
  const int h = base - top, x0 = 120 - n * cell / 2;
  gx->drawFastHLine(8, top, 224, COL_BARBG);
  gx->drawFastHLine(8, top + h / 2, 224, COL_BARBG);
  gx->setFont(&fonts::lgfxJapanGothic_12);
  gx->setTextColor(COL_LABEL);
  gx->setTextDatum(top_left);
  gx->drawString(stDur(lim * 60), 8, top - 14);
  for (int i = 0; i < n; i++) {
    int bh = v[i] ? max(2, (int)((uint64_t)v[i] * h / (lim * 60))) : 0;
    if (bh) gx->fillRect(x0 + i * cell + (cell - bar) / 2, base - bh, bar, bh, i == mark ? COL_ACC : COL_BAR);
  }
  gx->drawFastHLine(8, base, 224, COL_LABEL);
}

void stDraw() {
  if (!stD) return;
  const int H = LCD_H - 28;
  if (!stSpr) {
    stSpr = new LGFX_Sprite(&lcd);
    stSpr->setPsram(true);
    stSpr->setColorDepth(16);
    if (!stSpr->createSprite(240, H)) { delete stSpr; stSpr = nullptr; Serial.println("聴いた時間: メモリが足りません"); return; }
  }
  gx = stSpr;
  gx->fillScreen(COL_BG);
  static const char* const WD[7] = { "日", "月", "火", "水", "木", "金", "土" };
  const int top = 90, base = H - 62;   // グラフの上と下
  const int32_t today = stToday(), mon = today ? lt::monOf(today) : 0;
  String range, sub;
  uint32_t sum = 0;
  char b[48];
  if (!today && stView != ST_ART) {
    range = "時計が合っていません";
    sum = stD->total();
    sub = "時計を合わせると、日ごと・月ごとに出ます";
  } else if (stView == ST_DAY) {
    int32_t from = today - 6 - 7 * stPage;
    uint32_t v[7];
    int y, m, d, y2, m2, d2;
    lt::civil(from, y, m, d);
    lt::civil(from + 6, y2, m2, d2);
    snprintf(b, sizeof(b), "%d/%d 〜 %d/%d", m, d, m2, d2);
    range = b;
    for (int i = 0; i < 7; i++) sum += v[i] = stD->range(from + i, from + i + 1);
    int32_t f = stD->first();
    int days = f > from ? from + 7 - f : 7;                   // 記録を始めた日から数える
    sub = "1日平均 " + stDur(sum / max(days, 1));
    if (stPage == 0) sub += "  今日 " + stDur(v[6]);
    stBars(top, base, v, 7, 32, 20, stPage == 0 ? 6 : -1);
    gx->setTextDatum(top_center);
    for (int i = 0; i < 7; i++) {
      lt::civil(from + i, y, m, d);
      int wd = lt::weekday(from + i);
      gx->setTextColor(stPage == 0 && i == 6 ? COL_TEXT : COL_LABEL);
      gx->drawString(String(d), 24 + i * 32, base + 4);
      gx->drawString(WD[wd], 24 + i * 32, base + 18);
    }
  } else if (stView == ST_MON) {
    int32_t from = mon - 11 - 12 * stPage;
    uint32_t v[12];
    snprintf(b, sizeof(b), "%d年%d月 〜 %d年%d月", (int)(from / 12), (int)(from % 12 + 1), (int)((from + 11) / 12), (int)((from + 11) % 12 + 1));
    range = b;
    for (int i = 0; i < 12; i++) sum += v[i] = stD->range(lt::monStart(from + i), lt::monStart(from + i + 1));
    sub = "これまでの合計 " + stDur(stD->total());
    stBars(top, base, v, 12, 18, 12, stPage == 0 ? 11 : -1);
    gx->setTextDatum(top_center);
    for (int i = 0; i < 12; i++) {
      gx->setTextColor(stPage == 0 && i == 11 ? COL_TEXT : COL_LABEL);
      gx->drawString(String((int)((from + i) % 12 + 1)), 21 + i * 18, base + 4);
    }
    gx->setTextDatum(top_right);
    gx->setTextColor(COL_LABEL);
    gx->drawString("月", 232, base + 18);
  } else {
    int32_t mo = mon - stPage;
    if (today) { snprintf(b, sizeof(b), "%d年%d月", (int)(mo / 12), (int)(mo % 12 + 1)); range = b; }
    else range = "これまで全部";
    if (stView == ST_HOUR) {
      uint32_t v[24];
      int best = 0;
      stD->hours(lt::monStart(mo), lt::monStart(mo + 1), v);
      for (int i = 0; i < 24; i++) { sum += v[i]; if (v[i] > v[best]) best = i; }
      if (sum) sub = String("いちばん聴くのは ") + best + "時台";
      stBars(top, base, v, 24, 9, 7, sum ? best : -1);
      gx->setTextColor(COL_LABEL);
      for (int i = 0; i <= 24; i += 6) {
        gx->setTextDatum(i == 0 ? top_left : i == 24 ? top_right : top_center);
        gx->drawString(String(i) + (i == 24 ? "時" : ""), 12 + i * 9, base + 4);
      }
    } else {
      std::vector<lt::A, PsAlloc<lt::A>> v;
      stD->artists(today ? mo : -1, v);
      for (size_t i = 0; i < v.size(); i++) sum += v[i].sec;
      sub = v.size() ? String((unsigned)v.size()) + "組" : String();
      lcd.setFont(&fonts::lgfxJapanGothic_12);                // fitEllipsis が字の幅を見る
      gx->setFont(&fonts::lgfxJapanGothic_12);
      for (int i = 0, y = 78; i < (int)v.size() && y + 26 <= H - 24; i++, y += 27) {
        String dur = stDur(v[i].sec);
        const char* nm = stD->buf + v[i].name;
        int w = lcd.textWidth(dur);
        gx->setTextDatum(top_left);
        gx->setTextColor(COL_TEXT);
        gx->drawString(fitEllipsis(String(i + 1) + " " + (*nm ? glyphFix(nm) : String("(タグなし)")), 216 - w), 8, y);
        gx->setTextDatum(top_right);
        gx->setTextColor(COL_LABEL);
        gx->drawString(dur, 232, y);
        gx->fillRect(8, y + 16, 224, 5, COL_BARBG);
        gx->fillRect(8, y + 16, max(2, (int)((uint64_t)v[i].sec * 224 / v[0].sec)), 5, i ? COL_BAR : COL_ACC);
      }
    }
  }
  // 上の 3行: 期間・合計・ひとこと
  gx->setTextDatum(top_center);
  gx->setFont(&fonts::lgfxJapanGothic_16);
  gx->setTextColor(COL_LABEL);
  gx->drawString(range, 120, 4);
  if (stOlder()) gx->fillTriangle(8, 16, 20, 16, 14, 7, COL_LINK);          // ▲ 前がある
  if (stPage > 0) gx->fillTriangle(220, 7, 232, 7, 226, 16, COL_LINK);      // ▼ 新しい方へ
  gx->setFont(&fonts::lgfxJapanGothic_24);
  gx->setTextColor(COL_TEXT);
  gx->drawString(stDur(sum), 120, 24);
  gx->setFont(&fonts::lgfxJapanGothic_12);
  gx->setTextColor(COL_LABEL);
  gx->drawString(sub, 120, 53);
  if (sum == 0) gx->drawString(stD->total() ? "この間の記録はありません" : "曲を聴くと、ここに出ます", 120, (top + base) / 2 - 6);
  // 下: 画面の名前
  static const char* const TAB[ST_VIEWS] = { "日", "月", "時間帯", "アーティスト" };
  static const uint8_t TX[ST_VIEWS] = { 4, 44, 84, 144 }, TW[ST_VIEWS] = { 36, 36, 56, 92 };
  gx->setTextDatum(middle_center);
  for (int i = 0; i < ST_VIEWS; i++) {
    bool on = i == stView;
    gx->fillRoundRect(TX[i], H - 21, TW[i], 19, 4, on ? COL_SEL : COL_BARBG);
    gx->setTextColor(on ? onBg(COL_TEXT, COL_SEL) : COL_LABEL);
    gx->drawString(TAB[i], TX[i] + TW[i] / 2, H - 11);
  }
  if (stAsk) {
    gx->fillRoundRect(14, H / 2 - 38, 212, 76, 6, COL_BG);
    gx->drawRoundRect(14, H / 2 - 38, 212, 76, 6, COL_CAUTION);
    gx->setFont(&fonts::lgfxJapanGothic_16);
    gx->setTextColor(COL_TEXT);
    gx->drawString("記録を全部消しますか?", 120, H / 2 - 16);
    gx->setFont(&fonts::lgfxJapanGothic_12);
    gx->setTextColor(COL_LABEL);
    gx->drawString("決定: 消す   戻る: やめる", 120, H / 2 + 14);
  }
  gx = &lcd;
  stSpr->pushSprite(&lcd, 0, 28);
}

// 作り物の記録(画面の見本用。SD には書かない)
void stMakeDemo(std::vector<char, PsAlloc<char>>& o) {
  static const char* const NAME[] = { "見本バンド", "Sample Artist", "サンプル楽団", "テスト太郎", "Example Trio", "とても長い名前のアーティストの見本その一", "", "歌う人", "Demo & The Players", "十番目" };
  int32_t day = rtcValid ? stToday() : lt::daysOf(2027, 1, 2);
  char b[96];
  for (int i = 0; i < 500; i++) {      // 500日分
    int y, m, d;
    lt::civil(day - i, y, m, d);
    for (int k = 0; k < 3; k++) {
      static const uint8_t HH[] = { 7, 8, 12, 18, 21, 22, 23 };
      int h = HH[(i * 5 + k * 3) % 7], s = (i * 37 + k * 911) % 41 * 60 + 7;
      if ((i * 7 + k) % 9 == 0) continue;
      int n = snprintf(b, sizeof(b), "T\t%d\t%d\t%d\nA\t%d\t%d\t%s\n", y * 10000 + m * 100 + d, h, s, y * 100 + m, s, NAME[(i * i + k) % 10]);
      o.insert(o.end(), b, b + n);
    }
  }
}

// 仮の記録(別のファイル)で、読む・足す・書き直すを確かめる。本物の記録は触らない
void stTest() {
  const char* F = "/.player/listentest.txt";
  if (songCounting || !favSdLock()) { Serial.println("[試験] SD を使っています"); return; }
  int bad = 0;
  auto ck = [&](bool ok, const char* what) { if (!ok) { bad++; Serial.printf("[試験] ちがう: %s\n", what); } };
  for (int32_t z = lt::daysOf(2000, 1, 1); z <= lt::daysOf(2099, 12, 31); z++) {
    int y, m, d;
    lt::civil(z, y, m, d);
    if (lt::daysOf(y, m, d) != z || lt::weekday(z) != rv::weekday(y, m, d) || lt::monStart(lt::monOf(z)) != z - d + 1) { ck(false, "日付の計算"); break; }
  }
  std::vector<char, PsAlloc<char>> o;
  const char* fix = "T\t20270102\t22\t100\nT\t20270102\t22\t50\nT\t20270102\t7\t30\nT\t20261231\t23\t1000\nT\t0\t0\t7\n"
                    "A\t202701\t180\tあ い\nA\t202612\t1000\tB\r\nA\t202701\t5\tB\nA\t0\t7\t\nA\t202701\t1\tあ い\n"
                    "x\nT\t20271301\t1\t5\nT\t20270102\t24\t5\nT\t20270102\t1\t0\nT\t20270102\t1\nA\t202701\t5\nA\t202701\t5\tA\t2\nT\t2027A\t202701\t3\tC\n\nT\t20270102\t1\t99";
  o.insert(o.end(), fix, fix + strlen(fix));
  for (int pass = 0; pass < 2; pass++) {
    SD.remove(F);
    File f = histOpen(F, FILE_WRITE);
    ck(f && f.write((const uint8_t*)o.data(), o.size()) == o.size(), "仮の記録を書く");
    if (f) f.close();
    lt::Data d;
    ck(stRead(F, d), "読む");
    int32_t j2 = lt::daysOf(2027, 1, 2), j = 2027 * 12;
    uint32_t h[24];
    std::vector<lt::A, PsAlloc<lt::A>> v;
    ck(d.t.size() == 4 && d.a.size() == 4, "行の数");
    ck(d.total() == 1187 && d.range(j2, j2 + 1) == 180 && d.range(lt::monStart(j - 1), lt::monStart(j)) == 1000, "合計");
    ck(d.first() == lt::daysOf(2026, 12, 31), "一番古い日");
    d.hours(lt::monStart(j), lt::monStart(j + 1), h);
    ck(h[22] == 150 && h[7] == 30 && h[1] == 0 && h[23] == 0, "時間帯");
    d.artists(j, v);
    ck(v.size() == 2 && v[0].sec == 181 && !strcmp(d.buf + v[0].name, "あ い") && v[1].sec == 5, "アーティスト");
    d.artists(-1, v);
    ck(v.size() == 3 && v[0].sec == 1005 && !strcmp(d.buf + v[0].name, "B"), "アーティスト(全部)");
    o.clear();
    d.text(o);                         // 2回目は、書き直したもので同じ答えになるか
  }
  o.clear();
  o.reserve(400 * 1024);
  for (int i = 0; i < 4; i++) stMakeDemo(o);                  // 大きい記録(まとめる目安の 200KB より大きく)の時間
  uint32_t t0 = millis(), t1, t2;
  SD.remove(F);
  File f = histOpen(F, FILE_WRITE);
  ck(f && f.write((const uint8_t*)o.data(), o.size()) == o.size(), "大きい記録を書く");
  if (f) f.close();
  lt::Data d;
  t0 = millis();
  ck(stRead(F, d), "大きい記録を読む");
  t1 = millis();
  ck(stSave(F, d), "まとめて書く");
  t2 = millis();
  uint32_t sum = d.total();
  lt::Data e;
  ck(stRead(F, e) && e.total() == sum && e.lines == d.t.size() + d.a.size() && e.t.size() == d.t.size() && e.a.size() == d.a.size(), "書き直したものを読む");
  SD.remove(F);
  favSdUnlock();
  Serial.printf("[試験] 聴いた時間: %s(ちがう所 %d)。%u バイト・%lu 行 → %u 行: 読む %lu ms、書き直す %lu ms\n", bad ? "不合格" : "合格", bad, (unsigned)o.size(),
                (unsigned long)d.lines, (unsigned)(d.t.size() + d.a.size()), (unsigned long)(t1 - t0), (unsigned long)(t2 - t1));
}

void stSerial(const char* a) {
  if (strcmp(a, "test") == 0) { stTest(); return; }
  if (strcmp(a, "open") == 0) { if (!stOpen()) Serial.println("[シリアル] SD を使っています"); }
  else if (strcmp(a, "flush") == 0) { stCommit(); stFlush(true); }
  else if (strcmp(a, "demo") == 0) {
    std::vector<char, PsAlloc<char>> o;
    stMakeDemo(o);
    stFree();
    stD = new lt::Data;
    stD->buf = (char*)heap_caps_malloc(o.size() + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!stD->buf) { stFree(); return; }
    memcpy(stD->buf, o.data(), o.size());
    stD->size = o.size();
    stD->parse();
    stView = stPage = 0;
    stDemo = true;
    openList(L_LISTEN, 0, nullptr);
  } else if (strcmp(a, "shot") == 0) {
    if (!stSpr) { Serial.println("[写し] 聴いた時間の画面を出してから"); return; }
    LGFX_Sprite s(&lcd);
    s.setPsram(true);
    s.setColorDepth(16);
    if (!s.createSprite(240, LCD_H)) return;
    s.fillSprite(COL_BG);
    stSpr->pushSprite(&s, 0, 28);
    shotDump(&s);
    s.deleteSprite();
    return;
  }
  Serial.printf("[シリアル] 聴いた時間: まだ行にしていない %lu.%lu秒(日 %ld 時 %d「%s」)、まだ書いていない %u バイト、画面 %d 前 %d\n", (unsigned long)(stMs / 1000), (unsigned long)(stMs % 1000 / 100),
                (long)stDay, stHour, stArt.c_str(), (unsigned)stPend.length(), stD ? stView : -1, stPage);
}

// シリアル histtest: 仮の記録(別のファイル)で、足し合わせ・順番・書き直しを確かめて時間を測る。本物の記録は触らない
void histTest() {
  const char* T = "/.player/histtest.txt";
  const int SONGS = 2300, LINES = 3000;
  if (songCounting || !favSdLock()) { Serial.println("[試験] SD を使っています"); return; }
  int bad = 0;
  auto ck = [&](bool ok, const char* what) { if (!ok) { bad++; Serial.printf("[試験] ちがう: %s\n", what); } };
  std::vector<uint32_t, PsAlloc<uint32_t>> cnt(SONGS, 0), last(SONGS, 0);
  std::vector<char, PsAlloc<char>> o;
  for (int i = 0; i < LINES; i++) {
    int s = i < SONGS ? i : (i * 7) % 50;        // 後ろの 700 行は 50 曲のくり返し
    char b[120];
    int k = snprintf(b, sizeof(b), "%d\t/%s/アルバム %02d/%04d 曲の名前 Song Title.mp3\n", i % 3 + 1, i & 1 ? "MUSIC" : "Music", s / 100, s);
    o.insert(o.end(), b, b + k);
    cnt[s] += i % 3 + 1;
    last[s] = i + 1;
  }
  const char* junk = "x\n0\t/a.mp3\n3\tno.mp3\n1\t/a1\t/b.mp3\n\n2\t/last.mp3";   // 捨てる行と、改行の無い最後の行
  o.insert(o.end(), junk, junk + strlen(junk));
  SD.remove(T);
  File f = histOpen(T, FILE_WRITE);
  ck(f && f.write((const uint8_t*)o.data(), o.size()) == o.size(), "仮の記録を書く");
  if (f) f.close();
  uint32_t t0 = millis(), t1, t2, t3;
  {
    HistData d;
    ck(d.load(T), "読む");
    t1 = millis();
    ck((int)d.it.size() == SONGS + 1, "曲の数");
    ck(d.it.size() && strcmp(d.path(d.it.back()), "/last.mp3") == 0 && d.it.back().cnt == 2, "最後の行");
    for (size_t i = 0; i + 1 < d.it.size(); i++) {
      const char* q = strrchr(d.path(d.it[i]), '/');
      int s = q ? atoi(q + 1) : -1;
      if (s < 0 || s >= SONGS || d.it[i].cnt != cnt[s] || d.it[i].last + 1 != last[s]) { ck(false, "回数・順番"); break; }
    }
    std::vector<HistData::Item, PsAlloc<HistData::Item>> v;
    d.pick(true, v);
    ck(v.size() == (size_t)HIST_SHOW, "よく聞く曲の数");
    for (size_t i = 1; i < v.size(); i++) if (v[i].cnt > v[i - 1].cnt || (v[i].cnt == v[i - 1].cnt && v[i].last > v[i - 1].last)) { ck(false, "よく聞く曲の順"); break; }
    d.pick(false, v);
    for (size_t i = 1; i < v.size(); i++) if (v[i].last >= v[i - 1].last) { ck(false, "最近の順"); break; }
    t2 = millis();
    ck(d.save(T), "書き直す");
    t3 = millis();
  }
  {
    HistData d;
    ck(d.load(T) && d.it.size() == (size_t)HIST_MAX && d.lines == (uint32_t)HIST_MAX, "書き直したあとの数");
    ck(d.it.size() && strcmp(d.path(d.it.back()), "/last.mp3") == 0, "書き直したあとの最後");
  }
  SD.rename(T, String(T) + ".tmp");              // 入れ替えの途中で電源が切れた形
  { HistData d; ck(d.load(T) && d.it.size() == (size_t)HIST_MAX, ".tmp から戻す"); }
  SD.remove(T);
  favSdUnlock();
  Serial.printf("[試験] 聞いた曲: %s(ちがう所 %d)。%u バイト・%d 行: 読む %lu ms、選ぶ %lu ms、書き直す %lu ms\n", bad ? "不合格" : "合格", bad, (unsigned)o.size(), LINES,
                (unsigned long)(t1 - t0), (unsigned long)(t2 - t1), (unsigned long)(t3 - t2));
}

// 決定ボタン
void listSelect() {
  int n = listCount();
  if (n == 0) return;
  int i = listCursor;
  if (listKind == L_BPM) {             // step80
    bpmSelect(i);
    return;
  }
  if (listKind == L_MENU) {
    if (i == MENU_SONGS) {
      openList(L_SONGS, 0, nullptr);
    } else if (i == MENU_SOUND) {
      openList(L_SOUND, 0, nullptr);
    } else if (i == MENU_BT) {
      openList(L_BTDEV, 0, nullptr);
    } else if (i == MENU_LISTEN) {
      if (!stOpen()) { showToast("もう一度押してください"); drawListAll(); }   // step173
    } else if (i == MENU_SETTINGS) {
      setGroup = GS_TOP;               // step89: 設定の一番上(グループの一覧)
      openList(L_SETTINGS, 0, nullptr);  // step23
    } else if (i == MENU_POWER) {
      alAskOff("メニューから");          // step141
    }
  } else if (listKind == L_SONGS) {
    if (i == SONGS_FOLDER) {
      // 今の曲のフォルダを開き、カーソルをその曲に置く
      String now = nowPlayingPath();
      int k = now.lastIndexOf('/');
      browseDir = k >= 0 ? now.substring(0, k + 1) : String("/");
      String name = k >= 0 ? now.substring(k + 1) : String();
      openList(L_BROWSE, 0, name.c_str());
    } else if (i == SONGS_M3U) {
      openList(L_PLAYLISTS, 0, nullptr);
    } else if (i == SONGS_FAV) {         // step158
      if (favCount() > 0) openPlView(FAV_LIST);
      else { showToast("まだ曲がありません"); drawListAll(); }
    } else if (i == SONGS_RECENT || i == SONGS_MOST) {    // step160
      bool most = i == SONGS_MOST;
      int k = histMake(most);
      if (k > 0) openPlView(most ? HIST_MOST : HIST_RECENT);
      else { showToast(k < 0 ? "もう一度押してください" : most ? "まだありません(2回から)" : "まだ曲がありません"); drawListAll(); }
    } else if (i == SONGS_ARTIST || i == SONGS_ALBUM) {   // step47
      libOpen(i == SONGS_ARTIST);
    } else if (i == SONGS_JACKET) {      // step163
      jktOpen();
    } else if (i == SONGS_FIND) {        // step161
      findOpen();
    } else {
      listFromPlayer = false;
      openList(L_QUEUE, curPos, nullptr);
    }
  } else if (listKind == L_SOUND) {
    if (i == SOUND_SPEED) {
      // step17: 次の速さへ(最後まで行ったら最初に戻る)。読み込みタスクが次に積むときから変わる
      if (!tsReady) return;
      int k = 0;
      for (int j = 0; j < SPEED_COUNT; j++) if (SPEEDS[j] == playSpeed) k = j;
      playSpeed = SPEEDS[(k + 1) % SPEED_COUNT];
      Serial.printf("速さ: %s倍\n", speedText(playSpeed).c_str());
      drawListRow(i);
    } else if (i == SOUND_PITCH) {
      // step19: 半音 1 つ上げる(+6 の次は -6)
      if (!pitchReady) return;
      pitchSemi = pitchSemi >= PITCH_MAX ? PITCH_MIN : pitchSemi + 1;
      Serial.printf("高さ: %s\n", pitchText(pitchSemi).c_str());
      drawListRow(i);
    } else {
      openList(L_EQ, 0, nullptr);      // step21
    }
  } else if (listKind == L_EQ) {
    // step21
    if (i == EQ_ROW_PRESET) {
      eqSetPreset((eqPreset + 1) % EQ_PRESET_COUNT);   // 次のプリセットへ
      drawListRows();
    } else if (i <= eq::BANDS) {
      eqEditing = !eqEditing;          // 値を変え始める / 終わる
      drawHeader(listTitle());
      drawListRow(i);
    } else {
      eqSetPreset(0);                  // すべて 0 に戻す(フラット)
      drawListRows();
    }
  } else if (listKind == L_SETTINGS) {
    // step23: 値の行は、値を変え始める / 終わる。step89: グループ・情報のページの行は開く
    int id = setRowId(i);
    if (id == SE_RX) {                 // step151: 受信機モードへ(再起動する)
      rxRequest("設定");
    } else if (id >= SE_CLK) {         // step150: 時計の行は値を変え始める / 終わる、最後の行は合わせる
      if (id - SE_CLK == CK_SET) {
        clkApply();
        drawListAll();
      } else {
        setEditing = !setEditing;
        drawHeader(listTitle());
        drawListRow(i);
      }
    } else if (id >= SE_PLAY) {        // step90: 前のメニューの行と同じ(決定で次の値へ)
      if (id == SE_PLAY + PR_SHUF)     setShuffle(!shuffleOn);
      else if (id == SE_PLAY + PR_REP) repeatMode = (repeatMode + 1) % 3;
      else if (id == SE_PLAY + PR_AB) { String m; if (!abPress(m)) fkNotice(m); }   // step171
      else                             sleepSet(sleepSel + 1);   // step26: 次の時間へ(変えたときから数え直す)
      drawListRow(i);
    } else if (id >= SE_INFO) {
      infoPage = id - SE_INFO;
      openList(L_INFO, 0, nullptr);
    } else if (id >= SE_GROUP) {
      setGroup = id - SE_GROUP;
      if (setGroup == GS_CLOCK) clkLoad();   // step150: 今の時刻から
      openList(L_SETTINGS, setGroup == GS_CLOCK ? CK_HOUR : 0, nullptr);
    } else if (id == SET_FKEYS) {
      openList(L_FKEYS, 0, nullptr);   // step24
    } else if (id < 0) {
      return;
    } else {
      setEditing = !setEditing;
      if (!setEditing) saveSettings();
      drawHeader(listTitle());
      drawListRow(i);
    }
  } else if (listKind == L_FKEYS) {
    if (i >= FK_SLOTS) {               // step27: プルダウンの中身を開く
      pdEditGroup = i - FK_SLOTS;
      openList(L_PDITEMS, 0, nullptr);
      return;
    }
    pickPd = false;                    // step65: 種類 → 操作の順に選ぶ
    pickSlot = i;
    openList(L_FKCAT, max(pickCurRow(), 0), nullptr);
  } else if (listKind == L_PDITEMS) {
    pickPd = true;                     // step65
    pickSlot = i;
    openList(L_FKCAT, max(pickCurRow(), 0), nullptr);
  } else if (listKind == L_FKCAT) {    // step65
    int c = pickRowCat(i);
    if (c == -2) {                     // なし
      if (pickPd) pdItems[pdEditGroup][pickSlot] = FA_NONE;
      else fkAssign[pickSlot] = 0;
      pickDone();
    } else {
      pickCat = c;
      int at = 0;
      for (int k = 0; k < listCountFor(); k++) if (pickItemCur(k)) at = k;
      openList(L_FKPICK, at, nullptr);
    }
  } else if (listKind == L_FKPICK) {   // step65
    if (pickCat < 0) fkAssign[pickSlot] = 1 + i;
    else if (pickPd) pdItems[pdEditGroup][pickSlot] = PICK_CATS[pickCat].items[i];
    else fkAssign[pickSlot] = FG_COUNT + PICK_CATS[pickCat].items[i];
    pickDone();
  } else if (listKind == L_INFO) {
    int row = i;                       // step89: 行 → INFO_xxx
    i = infoRowId(row);
    // step23: SD の使っている量は、決定を押したときだけ調べる(空きの数え直しで時間がかかることがある)
    if (i == INFO_WIFI) {              // step89: 設定の行から移した
      wifiEnter("設定");               // step52: Wi-Fi ツールに切り替えて再起動する(できなければ知らせて戻る)
    } else if (i == INFO_SDUSED && !sdUsedKnown) {
      sdUsedBusy = true;
      drawListRow(row);                // 「調べています…」
      uint32_t t0 = millis();
      sdUsed = SD.usedBytes();
      sdUsedKnown = true;
      sdUsedBusy = false;
      Serial.printf("SD の使っている量: %s / %s(%lums)\n", bytesText(sdUsed).c_str(),
                    bytesText(SD.totalBytes()).c_str(), (unsigned long)(millis() - t0));
      drawListRow(row);
    } else if (i == INFO_FWUP) {       // step50: 1回目で「もう一度 決定」、5秒以内の 2回目で更新する
      if (fwFileSize() < 0) { showToast("SD に update.bin がありません"); drawListAll(); }
      else if (fwArmed()) fwUpdate("画面");
      else { fwArmedAt = millis() | 1; drawListRow(row); }
    } else if (i == INFO_RESET) {      // step144: 2回目で再起動して、確認の画面へ(ここではまだ消さない)
      if (rstArmed()) rstRequest("画面");
      else { rstArmedAt = millis() | 1; drawListRow(row); }
    } else if (i == INFO_SDFMT) {      // step62: 2回目で再起動して、確認の画面へ(ここではまだ消さない)
      if (sdfArmed()) sdfRequest("画面");
      else { sdfArmedAt = millis() | 1; drawListRow(row); }
    } else if (i == INFO_CAT) {        // step46: 目録を作る(作っている途中ならやめる)
      if (catState) catBuildCancel("決定を押した");
      else catBuildStart(false);
      drawInfoIfShown(INFO_CATALL);
    } else if (i == INFO_CATALL) {     // step47: 全部のタグを読み直す(作っている途中なら何もしない)
      if (!catState) catBuildStart(true);
      drawInfoIfShown(INFO_CATALL);
    }
  } else if (listKind == L_BROWSE) {
    int off = browseHasAudio ? 1 : 0;
    if (i < off) { playFolder(-1); return; }
    int e = i - off;
    String name = browse.name(e);
    uint8_t k = browse.kind(e);
    if (k == K_DIR) {
      browseDir = browseDir + name + "/";
      openList(L_BROWSE, 0, nullptr);
    } else if (k == K_LIST) {
      playM3u(browseDir + name);
    } else {
      playFolder(e);
    }
  } else if (listKind == L_PLAYLISTS) {
    playM3u(String("/") + browse.name(i));
  } else if (listKind == L_ADDTO) {
    if (i == 0) nxPicked();              // step170
    else if (i == 1) alSetPick();        // step142
    else doAdd(i == 2 ? String() : String("/") + browse.name(i - 3));
  } else if (listKind == L_PLVIEW) {
    if (i == n - 1) {
      startConfirm(CF_DELETE, -1);
    } else if (browse.size() == 0) {
      showToast("曲がありません");
      drawListAll();
    } else {
      srcKind = SRC_M3U;
      srcPath = plPath;
      setQueue(browse, "/", i == 0 ? -1 : i - 1);
      enterPlayer();
    }
  } else if (listKind == L_CONFIRM) {
    if (i == 0) doConfirm();
    else {
      if (i == 2) nxAddPath(confirmPath, false);   // step170
      backToPlView();
    }
  } else if (listKind == L_BTDEV) {
    btSelect(i);
  } else if (listKind == L_LISTEN) {   // step173: ボタンは loop の stKeys が先に使う
    return;
  } else if (listKind == L_FIND) {     // step161
    findSelect(i);
  } else if (listKind == L_JACKET) {   // step163: そのアルバムの曲へ
    libAlbum = i;
    libArtist = -1;
    fdVia = 3;
    jktTop = listTop;
    openList(L_TRACKS, 0, nullptr);
  } else if (listKind == L_FOUND) {
    foundSelect(i);
  } else if (listKind == L_ARTISTS) {  // step47: そのアーティストのアルバムへ
    libArtist = i;
    libArtistCursor = i;
    openList(L_ALBUMS, 0, nullptr);
  } else if (listKind == L_ALBUMS) {   // step47
    int a = libAlbumAt(i);
    if (a < 0) {                       // 全部の曲を再生
      uint32_t f, c;
      libArtistRange(libArtist, f, c);
      if (!libPlay(f, c, -1)) { showToast("再生できません"); drawListAll(); }
    } else {
      libAlbum = a;
      libAlbumCursor = i;
      openList(L_TRACKS, 0, nullptr);
    }
  } else if (listKind == L_TRACKS) {   // step47: アルバムの曲を再生リストに入れて、選んだ曲から
    cat::Album al;
    if (!libOk || !cat::album(libV, libAlbum, al) ||
        !libPlay(al.firstTrack, al.nTracks, i == 0 ? -1 : (int)(al.firstTrack + i - 1))) { showToast("再生できません"); drawListAll(); }
  } else {   // L_QUEUE
    switchDir = 1;
    switchReq = i;
    paused = false;
    enterPlayer();
  }
}

// メニューボタンの長押し: プレイリストに追加する・中身を見る・曲を外す
void listLongSelect() {
  int n = listCount();
  if (n == 0) return;
  int i = listCursor;
  if (listKind == L_SETTINGS && setRowId(i) >= SE_CLK) return;   // step150: 時計の行は何もしない
  if (listKind == L_SETTINGS && setRowId(i) >= SE_PLAY) {   // step90: 長押しで最初の値(オフ・全曲・オフ)に戻す
    int id = setRowId(i);
    if (id == SE_PLAY + PR_SHUF) { if (shuffleOn) setShuffle(false); }
    else if (id == SE_PLAY + PR_REP) repeatMode = START_REPEAT;
    else if (id == SE_PLAY + PR_AB) abClear();   // step171
    else if (sleepSel != 0) sleepSet(0);
    drawListRow(i);
    return;
  }
  if (listKind == L_MENU || listKind == L_SONGS || listKind == L_INFO || listKind == L_FKCAT || listKind == L_FKPICK || listKind == L_BPM) return;
  if (listKind == L_PDITEMS) {         // step27: その枠を最初の中身に戻す
    if (pdItems[pdEditGroup][i] != PD_DEF[pdEditGroup][i]) {
      pdItems[pdEditGroup][i] = PD_DEF[pdEditGroup][i];
      setDirty = true;
      saveSettings();
      drawListRow(i);
    }
    return;
  }
  if (listKind == L_FKEYS && i >= FK_SLOTS) {   // step27: そのプルダウンの中身を全部最初に戻す
    int g = i - FK_SLOTS;
    if (memcmp(pdItems[g], PD_DEF[g], PD_SLOTS) != 0) {
      memcpy(pdItems[g], PD_DEF[g], PD_SLOTS);
      setDirty = true;
      saveSettings();
      fkNotice("中身を元に戻しました");
    }
    return;
  }
  if (listKind == L_FKEYS) {           // step24: 最初の割り当てに戻す
    if (fkAssign[i] != FK_DEF[i]) {
      fkAssign[i] = FK_DEF[i];
      setDirty = true;
      saveSettings();
      drawListRow(i);
    }
    return;
  }
  if (listKind == L_SETTINGS) {        // step23: 最初の値に戻す
    int id = setRowId(i);              // step89: 行 → SET_xxx(グループ・情報の行は何もしない)
    if (id >= 0 && id < SET_ITEMS && id != SET_INFO && id != SET_FKEYS && id != SET_WIFI) {
      setReset(id);
      saveSettings();
      drawListRow(i);
    }
    return;
  }
  if (listKind == L_EQ) {
    // step21: プリセットの行・「すべて 0 に戻す」の行 → フラット、バンドの行 → そのバンドを 0dB に
    if (i > EQ_ROW_PRESET && i <= eq::BANDS) {
      eqStep(i - 1, -eqGain[i - 1]);
      drawListRow(i);
      drawListRow(EQ_ROW_PRESET);
    } else if (!eqIsFlat() || eqPreset != 0) {
      eqSetPreset(0);
      drawListRows();
    }
    return;
  }
  if (listKind == L_SOUND && i == SOUND_EQ) {  // step21: イコライザーをオフ(フラット)に
    if (!eqIsFlat() || eqPreset != 0) { eqSetPreset(0); drawListRow(i); }
    return;
  }
  if (listKind == L_SOUND) {
    // step19: 「速さ」「高さ」の行で長押しすると、元(1.0倍・0)に戻す
    if (i == SOUND_SPEED && playSpeed != 100) {
      playSpeed = 100;
      Serial.println("速さ: 1.0倍に戻しました");
      drawListRow(i);
    } else if (i == SOUND_PITCH && pitchSemi != 0) {
      pitchSemi = 0;
      Serial.println("高さ: 0 に戻しました");
      drawListRow(i);
    }
    return;
  }
  if (listKind == L_JACKET) { jktRedoOne(i); return; }   // step163: 絵を読み直す
  if (listKind == L_LISTEN) return;    // step173
  if (listKind == L_FIND) {            // step161: 見つかったものを出す
    if (fdQn > 0) openList(L_FOUND, 0, nullptr);
    return;
  }
  if (listKind == L_FOUND) {           // step161: 曲ならプレイリストに追加
    int t = foundTrack(i);
    if (t >= 0) startAdd(libTrackPath(t), false);
    return;
  }
  if (listKind == L_BROWSE) {
    int off = browseHasAudio ? 1 : 0;
    if (i < off) { startAdd(browseDir, true); return; }    // 「このフォルダを再生」の行
    int e = i - off;
    String path = browseDir + browse.name(e);
    uint8_t k = browse.kind(e);
    if (k == K_DIR)       startAdd(path + "/", true);
    else if (k == K_LIST) openPlView(path);
    else                  startAdd(path, false);
  } else if (listKind == L_TRACKS) {   // step170: アルバムの曲も(「頭から」の行は何もしない)
    cat::Album al;
    if (i > 0 && libOk && cat::album(libV, libAlbum, al)) startAdd(libTrackPath(al.firstTrack + i - 1), false);
  } else if (listKind == L_QUEUE) {
    addNxIdx = queue.kind(order[i]) == K_NEXT ? order[i] : -1;   // step170
    startAdd(queueFull(order[i]), false);
  } else if (listKind == L_PLAYLISTS) {
    openPlView(String("/") + browse.name(i));
  } else if (listKind == L_PLVIEW) {
    if (i == n - 1) startConfirm(CF_DELETE, -1);
    else if (i > 0) startConfirm(CF_REMOVE, i - 1);
  } else if (listKind == L_BTDEV) {
    // 覚えている機器を忘れる(つながっていても切らない。次からは自動でつながなくなる)
    BtDev d;
    if (btRows[i].kind != BR_SAVED || !btRowDev(i, d)) return;
    forgetBtDevice(d.addr);
    Serial.printf("BT機器を忘れました: %s\n", btLabel(d).c_str());
    showToast("忘れました");
    openList(L_BTDEV, i, nullptr);
  }
}

// BT機器の一覧で決定
void btSelect(int i) {
  if (btRows[i].kind == BR_ACTION) {
    int st = btState();
    if (st == 0) return;                       // 探している間は何もしない
    if (st == 2) {
      Serial.println("BT を手動で切断します");
      a2dp_source.command(BT_CMD_DISCONNECT);
      showToast("切断しました");
    } else {
      Serial.println("BT 機器を探します");
      a2dp_source.command(BT_CMD_SEARCH);
      showToast("探します");
    }
    openList(L_BTDEV, i, nullptr);
    return;
  }
  BtDev d;
  if (!btRowDev(i, d)) return;
  if (btState() == 2 && btConnKnown && sameAddr(d.addr, btConn.addr)) {
    showToast("つながっています");
    openList(L_BTDEV, i, nullptr);
    return;
  }
  // step148: 送る側(スマホ・PC)は 1回目は知らせるだけ。5秒以内にもう一度押したらつなぎに行く
  if (btRows[i].kind == BR_SCAN && btSenderKind(btScanCod[btRows[i].idx]) != 0) {
    if (!(sameAddr(btWarnAddr, d.addr) && millis() - btWarnAt < 5000)) {
      memcpy(btWarnAddr, d.addr, ESP_BD_ADDR_LEN);
      btWarnAt = millis();
      Serial.printf("BT機器: %s は音を送る側(%s)なので、たぶんつながりません\n", btLabel(d).c_str(), btCodText(btScanCod[btRows[i].idx]));
      showToast("送る側(もう一度で試す)");
      openList(L_BTDEV, i, nullptr);
      return;
    }
    btWarnAt = 0;
  }
  portENTER_CRITICAL(&btMux);
  btPeer = d;                                  // つながったら、この名前で覚える
  portEXIT_CRITICAL(&btMux);
  Serial.printf("BT機器へつなぎます: %s\n", btLabel(d).c_str());
  a2dp_source.command(BT_CMD_CONNECT, d.addr);
  showToast("つなぎます");
  openList(L_BTDEV, i, nullptr);
}

// 戻るボタン
void listBack() {
  if (listKind == L_BPM) {             // step80: 値を変えるのをやめる / 再生画面へ(出たときの片付けは loop の bpmToolLeave)
    if (bpmEditing) {
      bpmEditing = false;
      drawHeader(listTitle());
      drawListRow(listCursor);
    } else {
      enterPlayer();
    }
    return;
  }
  if (listKind == L_FIND) {            // step161: 1字消す。無ければ「曲を選ぶ」へ
    findBack();
  } else if (listKind == L_FOUND) {
    openList(L_FIND, 0, nullptr);
  } else if (listKind == L_JACKET) {   // step163
    libFree();
    openList(L_SONGS, SONGS_JACKET, nullptr);
  } else if (listKind == L_TRACKS && fdVia == 3) {
    fdVia = 0;
    openList(L_JACKET, libAlbum, nullptr);
  } else if ((listKind == L_TRACKS && fdVia == 2) || (listKind == L_ALBUMS && fdVia == 1)) {   // step161: 見つかったものから開いた
    fdVia = 0;
    libArtist = -1;
    openList(L_FOUND, fdCursor, nullptr);
  } else if (listKind == L_TRACKS) {   // step47: 1つずつ戻る(カーソルは元の行へ)
    openList(L_ALBUMS, libAlbumCursor, nullptr);
  } else if (listKind == L_ALBUMS) {
    if (libArtist >= 0) { libArtist = -1; openList(L_ARTISTS, libArtistCursor, nullptr); }
    else { libFree(); openList(L_SONGS, SONGS_ALBUM, nullptr); }
  } else if (listKind == L_ARTISTS) {
    libFree();
    openList(L_SONGS, SONGS_ARTIST, nullptr);
  } else if (listKind == L_ADDTO) {
    returnFromAdd();
  } else if (listKind == L_PLVIEW) {
    openList(plFromKind, plFromCursor, nullptr);
  } else if (listKind == L_CONFIRM) {
    backToPlView();
  } else if (listKind == L_MENU) {
    enterPlayer();
  } else if (listKind == L_LISTEN) {   // step173
    openList(L_MENU, MENU_LISTEN, nullptr);
  } else if (listKind == L_SONGS) {
    openList(L_MENU, MENU_SONGS, nullptr);
  } else if (listKind == L_SOUND) {
    openList(L_MENU, MENU_SOUND, nullptr);
  } else if (listKind == L_EQ) {
    if (eqEditing) {                   // step21: 値を変えるのをやめるだけ
      eqEditing = false;
      drawHeader(listTitle());
      drawListRow(listCursor);
    } else {
      openList(L_SOUND, SOUND_EQ, nullptr);
    }
  } else if (listKind == L_BTDEV) {
    openList(L_MENU, MENU_BT, nullptr);
  } else if (listKind == L_SETTINGS) {   // step23
    if (setEditing) {                  // 値を変えるのをやめるだけ
      setEditing = false;
      saveSettings();
      drawHeader(listTitle());
      drawListRow(listCursor);
    } else if (SET_GROUPS[setGroup].parent >= 0) {   // step89: 上のグループへ(開いた行にカーソル)
      int g = setGroup;
      setGroup = SET_GROUPS[g].parent;
      openList(L_SETTINGS, setRowOf(SE_GROUP + g), nullptr);
    } else {
      openList(L_MENU, MENU_SETTINGS, nullptr);
    }
  } else if (listKind == L_INFO) {
    setGroup = GS_TOP;                 // step89: 情報のページは設定の一番上から開く
    openList(L_SETTINGS, setRowOf(SE_INFO + infoPage), nullptr);
  } else if (listKind == L_FKPICK) {     // step65: 種類へ戻る
    openList(L_FKCAT, pickPd ? pickCat + 1 : pickCat + 2, nullptr);
  } else if (listKind == L_FKCAT) {      // step65: 枠の一覧へ戻る(何も変えない)
    openList(pickPd ? L_PDITEMS : L_FKEYS, pickSlot, nullptr);
  } else if (listKind == L_FKEYS) {      // step24
    if (fkEditing) {
      fkEditing = false;
      saveSettings();
      drawHeader(listTitle());
      drawListRow(listCursor);
    } else {
      setGroup = GS_CTRL;              // step89: ファンクションキーは「操作」の中
      openList(L_SETTINGS, setRowOf(SET_FKEYS), nullptr);
    }
  } else if (listKind == L_PDITEMS) {    // step27
    if (pdItemEditing) {
      pdItemEditing = false;
      saveSettings();
      drawHeader(listTitle());
      drawListRow(listCursor);
    } else {
      openList(L_FKEYS, FK_SLOTS + pdEditGroup, nullptr);
    }
  } else if (listKind == L_BROWSE) {
    if (browseDir == "/") {
      openList(L_SONGS, SONGS_FOLDER, nullptr);
    } else {
      // 1つ上のフォルダへ。カーソルは今いたフォルダに置く
      String cur = browseDir.substring(0, browseDir.length() - 1);
      int k = cur.lastIndexOf('/');
      String name = cur.substring(k + 1);
      browseDir = cur.substring(0, k + 1);
      openList(L_BROWSE, 0, name.c_str());
    }
  } else if (listKind == L_PLAYLISTS) {
    openList(L_SONGS, SONGS_M3U, nullptr);
  } else if (listFromPlayer) {
    enterPlayer();
  } else {
    openList(L_SONGS, SONGS_QUEUE, nullptr);
  }
}

// ---------------- ファンクションキー(step24) ----------------

int fkGroup(int c)  { return (c >= 1 && c <= FG_COUNT) ? c - 1 : -1; }   // プルダウンでなければ -1
int fkAction(int c) { return c > FG_COUNT ? c - FG_COUNT : FA_NONE; }

// step27: プルダウンに出る行の数(「なし」の枠は数えない)
int pdCount(int g) {
  int n = 0;
  for (int k = 0; k < PD_SLOTS; k++) if (pdItems[g][k] != FA_NONE) n++;
  return n;
}

// step27: プルダウンの r 行目の操作(「なし」の枠を詰めて数える)
int pdItem(int g, int r) {
  for (int k = 0; k < PD_SLOTS; k++) {
    if (pdItems[g][k] == FA_NONE) continue;
    if (r-- == 0) return pdItems[g][k];
  }
  return FA_NONE;
}

// step27: 飛ぶ操作の秒数(戻るは負)。飛ぶ操作でなければ 0
int seekSecOf(int a) {
  switch (a) {
    case FA_BACK_S: return -seekShortSec();
    case FA_FWD_S:  return  seekShortSec();
    case FA_BACK_L: return -seekLongSec();
    case FA_FWD_L:  return  seekLongSec();
    default:        return 0;
  }
}

// ---- step65: 割り当てを種類から選ぶ ----
// 種類の一覧の行 r: -2 = なし、-1 = プルダウン(F キーのときだけ)、0〜 = PICK_CATS
int pickRowCat(int r) {
  if (r == 0) return -2;
  if (pickPd) return r - 1;
  return r == 1 ? -1 : r - 2;
}
// 今の割り当てが入っている種類の行
int pickCurRow() {
  int a;
  if (pickPd) a = pdItems[pdEditGroup][pickSlot];
  else {
    int c = fkAssign[pickSlot];
    if (fkGroup(c) >= 0) return 1;
    a = fkAction(c);
  }
  if (a == FA_NONE) return 0;
  for (int k = 0; k < PC_COUNT; k++)
    for (int n = 0; n < PICK_CATS[k].count; n++)
      if (PICK_CATS[k].items[n] == a) return k + (pickPd ? 1 : 2);
  return 0;
}
int listCountFor() { return pickCat < 0 ? FG_COUNT : PICK_CATS[pickCat].count; }
// 今の種類の i 番目が、今の割り当てか
bool pickItemCur(int i) {
  if (pickCat < 0) return !pickPd && fkGroup(fkAssign[pickSlot]) == i;
  int a = PICK_CATS[pickCat].items[i];
  return pickPd ? pdItems[pdEditGroup][pickSlot] == a : fkGroup(fkAssign[pickSlot]) < 0 && fkAction(fkAssign[pickSlot]) == a;
}
// 決めたので保存して、枠の一覧へ戻る
void pickDone() {
  setDirty = true;
  saveSettings();
  openList(pickPd ? L_PDITEMS : L_FKEYS, pickSlot, nullptr);
}

// step27: 操作の名前(飛ぶ操作は「10秒戻る」「1分進む」のように秒数から作る)
String faName(int a) {
  int s = seekSecOf(a);
  if (rxMode && s != 0) return String(s < 0 ? "巻き戻し" : "早送り") + (a == FA_BACK_L || a == FA_FWD_L ? "(長め)" : "");   // step156: 秒数はスマホのアプリしだい
  if (s != 0) return seekText(abs(s)) + (s < 0 ? "戻る" : "進む");
  return FA_NAMES[a];
}
String faShort(int a) {
  int s = seekSecOf(a);                      // step32: 「-10秒」「+1分」(下の段に収まるよう短く)
  if (rxMode && s != 0) return String(s < 0 ? "巻戻し" : "早送り") + (a == FA_BACK_L || a == FA_FWD_L ? "+" : "");   // step156
  if (s != 0) return String(s < 0 ? "-" : "+") + seekText(abs(s));
  return FA_SHORT[a];
}

// step90: 操作のアイコン(シャッフル・リピート・出力は今の値で変わる)
int faIcon(int a) {
  if (a < 0 || a >= FA_COUNT) return -1;
  if (rxMode) return a == FA_REPEAT && rxRepeatOne() ? IC_REPEAT1 : FA_ICONS[a];   // step156
  if (a == FA_REPEAT && repeatMode == REP_ONE) return IC_REPEAT1;
  if (a == FA_OUTPUT) return shownOutput() == OUT_BT ? IC_BT : IC_WIRED;
  return FA_ICONS[a];
}
// 割り当てのアイコン(プルダウンならその種類の絵)
int fkIcon(int c) {
  int g = fkGroup(c);
  if (g >= 0) return FG_ICONS[g];
  return faIcon(fkAction(c));
}

// 割り当ての名前(設定の一覧に出す)
String fkChoiceName(int c) {
  int g = fkGroup(c);
  if (g >= 0) return String(FG_NAMES[g]) + " ▼";
  return faName(fkAction(c));
}

// 再生画面の下の段に出す短い名前
String fkShortName(int c) {
  int g = fkGroup(c);
  if (g >= 0) return FG_SHORT[g];             // step32: 「エフェクト」は「効果」に
  return faShort(fkAction(c));
}

// step25: 画面に出す出力先。切り替えを頼んでから outputMode が変わるまで(最大 0.5秒)は、頼んだ方を出す
int shownOutput() {
  if (outWant >= 0 && outWant == outputMode) outWant = -1;   // 追いついた
  return outWant >= 0 ? outWant : outputMode;
}

// step25: プルダウンに出ている値をまとめた数。変わったら行を描き直す
uint32_t pdSignature() {
  if (rxMode) return rxPdSig();        // step156
  return (uint32_t)shownOutput() | (shuffleOn ? 2u : 0u) | ((uint32_t)repeatMode << 2) | ((uint32_t)playSpeed << 4) |
         ((uint32_t)(pitchSemi + 8) << 12) | ((uint32_t)eqPreset << 17) |
         ((uint32_t)sleepSel << 20) ^ (sleepShownNum() << 24) ^   // step26: タイマーの残り(出している数が変わったら)
         ((uint32_t)dispMode << 28) ^                            // step33: 時間の所に出すもの
         (favNow == 1 ? 1u << 31 : 0u) ^ (setCas ? 0x00A50000u : 0u) ^ (setRec ? 0x005A0000u : 0u) ^ (abVer * 2654435761u);   // step158、step166、step171
}

// ---------------- step171: 区間リピート(loop 側) ----------------
String abTime(uint32_t b) {
  char s[16];
  uint32_t v = b / BYTES_PER_SEC;
  snprintf(s, sizeof(s), "%lu:%02lu", (unsigned long)(v / 60), (unsigned long)(v % 60));
  return s;
}
String abText() { return abOn ? abTime(abA) + "〜" + abTime(abB) : abSet ? abTime(abA) + "〜" : String("オフ"); }

// 区間を決めて、A から鳴らす
void abStart(uint32_t a, uint32_t b) {
  abA = a;
  abB = b;
  abLaps = 0;
  abSet = true;
  abToA = true;
  abOn = true;
  seekReq = -1;                        // 今の位置が B をすぎているので、A へ(seekBy)
  abVer = abVer + 1;
  Serial.printf("区間リピート: %.2f〜%.2f秒\n", a / (float)BYTES_PER_SEC, b / (float)BYTES_PER_SEC);
}

// 1回押すごとに A → B → やめる。できなければ false と理由
bool abPress(String& m) {
  if (noPlayable || curIdx < 0 || totalPcm == 0) { m = "再生中の曲がありません"; return false; }
  if (abOn) {
    abClear();
    Serial.printf("区間リピート: やめました(%lu回 戻った)\n", (unsigned long)abLaps);
    return true;
  }
  if (pendingSwitch && !abSet) { m = "曲の変わり目です"; return false; }   // もう次の曲を開いている
  uint32_t p = playedBytes;
  if (!paused) {                       // 聞こえている所は、出した所より少し前
    uint32_t back = (uint32_t)((outputMode == OUT_BT ? 0.18f : 0.03f) * BYTES_PER_SEC * playSpeed / 100) + (abSet ? 0 : AB_BACK);
    p = p > back ? p - back : 0;
  }
  p &= ~3UL;
  if (!abSet) {
    if (p < BYTES_PER_SEC / 2) p = 0;  // 頭の近く = 曲の頭から
    abA = p;
    abFind(p);
    abSet = true;
    abVer = abVer + 1;
    Serial.printf("区間リピート: A = %.2f秒(MP3 の読み始め %ld、%.2f秒)\n", p / (float)BYTES_PER_SEC, (long)abAOff, abALabel / (float)BYTES_PER_SEC);
    return true;
  }
  uint32_t a = abA;
  if ((p > a ? p - a : a - p) < AB_MIN) { m = "短すぎます(1秒から)"; return false; }
  if (p < a) { abFind(p); uint32_t x = a; a = p; p = x; }   // A より前で押した: 入れ替える
  abStart(a, p);
  return true;
}

void abSerial(char** w, int n) {
  if (n >= 3) {
    uint32_t a = (uint32_t)(atof(w[1]) * 44100) * 4, b = (uint32_t)(atof(w[2]) * 44100) * 4;
    if (pendingSwitch || noPlayable || b < a + AB_MIN || b > totalPcm) { Serial.println("[シリアル] ab 始まり 終わり(秒。1秒以上、曲の中)"); return; }
    abAOff = AB_NONE;
    abStart(a, b);
  } else if (n == 2 && strcmp(w[1], "off") == 0) {
    abClear();
  } else if (n == 2 && strcmp(w[1], "press") == 0) {
    String m;
    if (!abPress(m)) Serial.printf("[シリアル] %s\n", m.c_str());
  }
  Serial.printf("[シリアル] 区間リピート: %s  A=%.3f B=%.3f 秒  戻った %lu回  今 %.3f秒  積んだ所 %.3f秒  underrun=%lu\n", abText().c_str(),
                abA / (float)BYTES_PER_SEC, abB / (float)BYTES_PER_SEC, (unsigned long)abLaps, playedBytes / (float)BYTES_PER_SEC,
                readPcm / (float)BYTES_PER_SEC, (unsigned long)underruns);
}

// 今の値つきの名前(プルダウンの行・知らせに出す)
String actionText(int a) {
  if (rxMode) return rxActionText(a);  // step156
  switch (a) {
    case FA_SHUFFLE: return shuffleOn ? "シャッフル: オン" : "シャッフル: オフ";
    case FA_REPEAT:
      return repeatMode == REP_ALL ? "リピート: 全曲" : repeatMode == REP_ONE ? "リピート: 1曲" : "リピート: しない";
    case FA_OUTPUT: return shownOutput() == OUT_BT ? "出力: BT" : "出力: 有線";   // step25
    case FA_SPEED:  return tsReady ? "速さ: " + speedText(playSpeed) + "倍" : String("速さ(使えません)");
    case FA_PITCH:  return pitchReady ? "高さ: " + pitchText(pitchSemi) : String("高さ(使えません)");
    case FA_EQNEXT: return String("EQ: ") + EQ_NAMES[eqPreset];
    case FA_SLEEP:  return "タイマー: " + sleepText();   // step26
    case FA_FAV:    return favNow == 1 ? "お気に入り: 入" : "お気に入り: なし";   // step158
    case FA_CASS:   return setCas ? "カセット: オン" : "カセット: オフ";   // step166
    case FA_REC:    return setRec ? "レコード: オン" : "レコード: オフ";   // step172
    case FA_AB:     return "区間: " + abText();   // step171
    case FA_DISPLAY:                                       // step33: 時間の所に出すもの
      if (casViewOn()) return String("表示: ") + DM_NAMES[dispMode] + "(カセット中)";   // step167: 今は出ない
      if (recViewOn()) return String("表示: ") + DM_NAMES[dispMode] + "(レコード中)";   // step172
      return String("表示: ") + DM_NAMES[dispMode] + ((dispMode == DM_LYRICS && lyCount == 0) ||
             (dispMode == DM_ART && artIdx == curIdx && artQVer == queueVersion && !artReady) ? "(この曲は無し)" : "");
    default:        return faName(a);   // step27
  }
}

// ---- 再生画面の下の段: 「F1 再生 | F2 エフェクト | F3 開く」(知らせがあれば、その間は知らせ) ----
const int FK_CELL_W = 80;              // step31: 段の高さと位置は fkBarY()・fkBarH()(大きい字は高い)

// step31: 1つのキーの地(open = そのキーのプルダウンが開いている)。字の地の色を返す(onBg 用)
uint16_t paintKey(int x, int y, int w, int h, bool open) {
  uint16_t bg = open ? COL_SEL : COL_BARBG;
  switch (curStyle) {
    case STY_CYBER:                    // 枠だけ(開いているときは中を塗る)
      if (open) chamferFill(x + 1, y + 1, w - 2, h - 2, 6, COL_SEL);
      chamferLine(x + 1, y + 1, w - 2, h - 2, 6, COL_LINK);
      return open ? COL_SEL : COL_BG;
    case STY_GLASS:                    // つやのある角丸のボタン
      glossRect(x + 2, y + 1, w - 4, h - 2, 6, bg);
      gx->drawRoundRect(x + 2, y + 1, w - 4, h - 2, 6, mix565(bg, 0xFFFF, 110));   // step156: lcd → gx(シリアル shot で写すため)
      return bg;
    default:
      gx->fillRect(x + 1, y, w - 2, h, bg);
      return bg;
  }
}

void drawFkBar() {
  if (screen != SCR_PLAYER || goomOn) return;   // step34: 画面いっぱいの絵の間は出さない
  if (rxMode && rxBarOff()) return;             // step156: 受信機のメニュー・ジャケットの画面
  if (artViewOn && pdKey < 0) return;           // step59: 絵の画面では、知らせは updateArtView が出す(プルダウンの間だけ下の段を出す)
  int by = fkBarY(), bh = fkBarH();
  gx->fillRect(0, by, 240, bh, COL_BG);
  if (fkMsgShown) {
    paintBox(0, by, 240, bh, false);   // step31: スタイルの箱
    gx->setFont(&fonts::lgfxJapanGothic_16);
    gx->setTextDatum(middle_center);
    gx->setTextColor(COL_HTEXT);
    gx->drawString(fkMsg, 120, by + bh / 2);
    return;
  }
  bool big = curStyle == STY_BIG;
  for (int k = 0; k < 3; k++) {
    int x = k * FK_CELL_W;
    int c = fkAssign[k * 2];
    uint16_t bg = paintKey(x, by, FK_CELL_W, bh, pdKey == k);   // 開いているプルダウンのキーは明るく
    int tx = x + (curStyle == STY_CYBER || curStyle == STY_GLASS ? 7 : 4);
    uint16_t kc = onBg(curStyle == STY_CYBER ? COL_ACC : COL_LINK, bg);
    int ic = fkIcon(c);                // step90: 「F1」の文字の代わりにアイコン(割り当てが無ければ今まで通り「F1」)
    int nx;
    gx->setTextDatum(middle_left);
    if (ic >= 0) {
      drawIconT(ic, tx, by + (bh - 16) / 2, kc);
      nx = tx + 16 + 3;
    } else {
      gx->setFont(&fonts::Font2);
      gx->setTextColor(kc);
      String fk = "F" + String(k + 1);
      gx->drawString(fk, tx, by + bh / 2);
      nx = tx + gx->textWidth(fk) + 3;
    }
    String nm = fkShortName(c);
    gx->setFont(big ? &fonts::lgfxJapanGothic_16 : &fonts::lgfxJapanGothic_12);
    if (big && gx->textWidth(nm) > x + FK_CELL_W - 4 - nx) gx->setFont(&fonts::lgfxJapanGothic_12);   // step32: 入らなければ小さく
    gx->setTextColor(onBg(c == 0 || (rxMode && rxCant(fkAction(c))) ? COL_LABEL : COL_TEXT, bg));   // step156: 受信機で使えないものは薄く
    gx->setClipRect(nx, by, x + FK_CELL_W - 4 - nx, bh);
    gx->drawString(nm, nx, by + bh / 2);
    gx->clearClipRect();
  }
}

// 1つの操作の結果を 1.5秒出す(再生画面なら下の段、一覧なら見出し)
void fkNotice(const String& m) {
  if (prOpen || alRing) return;                  // step141: アラームの画面の上には出さない
  if (rxMode) { rxNotice(m); return; } // step156
  fkMsg = m;
  fkMsgAt = millis();
  fkMsgShown = true;
  if (screen == SCR_PLAYER && goomOn) goomOverlay(m);   // step34: 画面いっぱいの絵の間は下のお知らせに
  else if (screen == SCR_PLAYER) drawFkBar();
  else drawHeader(m);
}

// step48: ボタンのロックをかける・外す(電源ボタンの短押し、シリアルの hold)。覚えないので、電源を入れたときは外れている
void holdToggle() {
  holdOn = !holdOn;
  Serial.printf("ボタンのロック: %s\n", holdOn ? "かけました(電源ボタンの短押しで外す)" : "外しました");
  lastInputAt = millis();
  blForceOff = false;
  updateBacklight();
  if (pdKey >= 0) closePulldown();     // プルダウンを開いたままロックしない
  fkNotice(holdOn ? "ロックしました" : "ロックを外しました");
}

// step48: ロック中にボタンを押したとき。押し続けても描き直さず、出す時間だけ延ばす
void holdNotice() {
  const char* m = "ロック中(電源ボタンで外す)";
  if (fkMsgShown && fkMsg == m) { fkMsgAt = millis(); return; }
  fkNotice(m);
}

// 知らせを出し終えたら元に戻す(loop から毎回)
void updateFkNotice() {
  if (!fkMsgShown || millis() - fkMsgAt < 1500) return;
  fkMsgShown = false;
  if (pdKey >= 0) return;                    // プルダウンを閉じたときに全部描き直す
  if (screen == SCR_PLAYER) drawFkBar();
  else drawHeader(listTitle());
}

// ---- プルダウン ----
const int PD_W = 168, PD_ROW = 22;    // step31: 下端は下の段のすぐ上(fkBarY() - 2)。step91: PD_W は一番狭いときの幅
int pdW = PD_W;                       // step91: 今の幅(中の文字が一番長い行に合わせる。開いている間は狭くしない)

int pdX() { return pdKey * (240 - pdW) / 2; }         // F1 は左端、F2 は真ん中、F3 は右端

// step91: 中の行が全部入る幅(PD_W〜240)。行は 左の余白・アイコン 20・字・右の余白 8
int pdNeedW() {
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  int w = (int)lcd.textWidth("F" + String(pdKey + 1) + " " + FG_NAMES[pdGroup]) + 16;
  int pad = (curStyle == STY_CYBER ? 10 : 8) + 8;
  for (int r = 0; r < pdCount(pdGroup); r++) {
    int a = pdItem(pdGroup, r);
    w = max(w, (int)lcd.textWidth(actionText(a)) + (faIcon(a) >= 0 ? 20 : 0) + pad);
  }
  return constrain(w, PD_W, 240);
}

// step91: 値が変わった行を描き直す。字が長くなって入らなければ、広げて全部描き直す
void pdRedrawRows() {
  if (pdNeedW() > pdW) { drawPulldown(); return; }
  for (int r = 0; r < pdCount(pdGroup); r++) drawPdRow(r);
}
int pdY() { return fkBarY() - 2 - (PD_ROW * (pdCount(pdGroup) + 1) + 4); }

void drawPdRow(int r) {
  int x = pdX(), y = pdY() + 2 + PD_ROW * (r + 1);
  uint16_t bg = r == pdCursor ? COL_SEL : COL_BG;
  paintRowBg(x + 2, y, pdW - 4, PD_ROW, r == pdCursor ? 1 : 0);   // step31: スタイルの形
  gx->setFont(&fonts::lgfxJapanGothic_16);
  gx->setTextDatum(middle_left);
  int a = pdItem(pdGroup, r);
  gx->setTextColor(onBg(rxMode && rxCant(a) ? COL_LABEL : COL_TEXT, bg));   // step156
  gx->setClipRect(x + 2, y, pdW - 8, PD_ROW);
  int tx = x + (curStyle == STY_CYBER ? 10 : 8);
  int ic = faIcon(a);                  // step90: 行の左にアイコン
  if (ic >= 0) { drawIconT(ic, tx, y + (PD_ROW - 16) / 2, onBg(COL_LINK, bg)); tx += 20; }
  gx->drawString(actionText(a), tx, y + PD_ROW / 2);   // step27
  gx->clearClipRect();
}

// step129: プルダウンの箱を gx に描く(液晶か anFull。どちらも画面と同じ位置)
int pdH() { return PD_ROW * (pdCount(pdGroup) + 1) + 4; }
void drawPulldownBox() {
  int n = pdCount(pdGroup);
  int x = pdX(), y = pdY(), h = pdH();
  gx->fillRect(x, y, pdW, h, COL_BG);
  if (curStyle == STY_CYBER) chamferLine(x, y, pdW, h, 8, COL_BORDER);   // step31
  else gx->drawRect(x, y, pdW, h, COL_BORDER);
  paintBox(x + 1, y + 1, pdW - 2, PD_ROW + 1, false);
  gx->setFont(&fonts::lgfxJapanGothic_16);
  gx->setTextDatum(middle_left);
  gx->setTextColor(COL_HTEXT);
  gx->drawString("F" + String(pdKey + 1) + " " + FG_NAMES[pdGroup], x + 8, y + 2 + PD_ROW / 2);
  for (int r = 0; r < n; r++) drawPdRow(r);
}

void drawPulldown() {
  pdW = max(pdW, pdNeedW());                 // step91: 開いている間は狭くしない(前の絵が残らないように)
  drawPulldownBox();
  drawFkBar();                               // 開いたキーを明るく
}

// 閉じて、下の画面を描き直す
void closePulldown() {
  if (pdKey < 0) return;
  pdKey = -1;
  if (rxMode) { rxPdClosed(); return; }      // step156
  if (screen == SCR_PLAYER) {
    drawStaticParts();
    playerDirty = true;
    updatePlayerScreen();
  } else {
    drawListAll();
  }
}

// プルダウンを見出しから下へ伸ばして開く。動かさないなら false(呼んだ側が drawPulldown)
bool pdOpenAnim() {
  if (!setAnim || !animFullAlloc()) return false;
  animFinish();
  pdW = max(pdW, pdNeedW());
  uint32_t t0 = micros();
  gx = anFull;
  drawPulldownBox();
  gx = &lcd;
  animRenderUs += micros() - t0;
  drawFkBar();                         // 開いたキーを明るく
  int x = pdX(), y = pdY(), h = pdH(), h0 = PD_ROW + 3;
  uint32_t st = millis();
  for (;;) {
    uint32_t el = millis() - st;
    float p = el >= PD_OPEN_MS ? 1.0f : (float)el / PD_OPEN_MS;
    float e = 1.0f - (1.0f - p) * (1.0f - p) * (1.0f - p);
    int hh = h0 + (int)lroundf((h - h0) * e);
    uint32_t t1 = micros();
    lcd.setClipRect(x, y, pdW, hh);
    anFull->pushSprite(&lcd, 0, 0);
    lcd.clearClipRect();
    animPushUs += micros() - t1;
    animFrames++;
    if (p >= 1.0f) break;
    vTaskDelay(1);
  }
  animCount++;
  return true;
}

void openPulldown(int k, int g) {
  if (pdKey >= 0) closePulldown();           // ほかのプルダウンが開いていたら、先に閉じる
  if (rxMode) rxNoticeEnd();                 // step156: 知らせの箱を片づけてから
  pdKey = k;
  pdGroup = g;
  pdCursor = 0;
  pdW = PD_W;                                // step91: 中身に合わせて drawPulldown が広げる
  if (!pdOpenAnim()) drawPulldown();         // step129: 見出しから下へ伸びて開く(動きなしなら今まで通り)
}

void pdMove(int d) {
  int n = pdCount(pdGroup);
  if (n == 0) return;                        // step27
  int old = pdCursor;
  pdCursor = (pdCursor + d + n) % n;
  drawPdRow(old);
  drawPdRow(pdCursor);
}

// 今の曲のフォルダを開き、カーソルをその曲に置く(「曲を選ぶ > フォルダから選ぶ」と同じ)
void openNowFolder() {
  String now = nowPlayingPath();
  int k = now.lastIndexOf('/');
  browseDir = k >= 0 ? now.substring(0, k + 1) : String("/");
  String name = k >= 0 ? now.substring(k + 1) : String();
  openList(L_BROWSE, 0, name.c_str());
}

// 1つの操作をする。画面を開いたら true(プルダウンは閉じてある)
bool runAction(int a) {
  if (rxMode) return rxRunAction(a);         // step156
  switch (a) {
    case FA_SHUFFLE: setShuffle(!shuffleOn); break;
    case FA_REPEAT:  repeatMode = (repeatMode + 1) % 3; break;
    case FA_OUTPUT:                          // step25: 表示している方から切り替え、頼んだ方を覚えておく
      outWant = shownOutput() == OUT_BT ? OUT_WIRED : OUT_BT;
      modeReq = outWant;
      break;
    case FA_BACK_S: case FA_FWD_S: case FA_BACK_L: case FA_FWD_L:   // step27: 秒数は設定から
      seekReq = seekReq + seekSecOf(a);      // 続けて押したら足していく
      break;
    case FA_SPEED:
      if (tsReady) {
        int k = 0;
        for (int j = 0; j < SPEED_COUNT; j++) if (SPEEDS[j] == playSpeed) k = j;
        playSpeed = SPEEDS[(k + 1) % SPEED_COUNT];
      }
      break;
    case FA_PITCH:
      if (pitchReady) pitchSemi = pitchSemi >= PITCH_MAX ? PITCH_MIN : pitchSemi + 1;
      break;
    case FA_EQNEXT:  eqSetPreset((eqPreset + 1) % EQ_PRESET_COUNT); break;
    case FA_SOUNDRESET:
      playSpeed = 100;
      pitchSemi = 0;
      eqSetPreset(0);
      break;
    case FA_SCREENOFF: blForceOff = true; break;
    case FA_SLEEP:   sleepSet(sleepSel + 1); break;   // step26: 次の時間へ
    case FA_DISPLAY:                                    // step33: 時間 → 歌詞 → スペクトラム → 波形 → 時間(覚えておく)
      dispMode = (dispMode + 1) % DM_COUNT;
      setDirty = true;
      saveSettings();
      break;
    case FA_CASS:                                       // step166(覚えておく)
      setCas = !setCas;
      modeExcl(false);                 // step172
      setDirty = true;
      saveSettings();
      break;
    case FA_REC:                                        // step172(覚えておく)
      setRec = !setRec;
      modeExcl(true);
      setDirty = true;
      saveSettings();
      break;
    case FA_AB: {                                       // step171
      String m;
      if (abPress(m)) break;
      closePulldown();
      fkNotice(m);
      return true;
    }
    case FA_FAV: {                                      // step158
      String m;
      bool ok = favToggle(m);
      // お気に入りの中身を見ている間に変えたら、一覧を読み直す(番号がずれたまま「外す」と違う曲が消えるため)
      bool stale = ok && screen == SCR_LIST && (listKind == L_PLVIEW || listKind == L_CONFIRM) && plPath.equalsIgnoreCase(FAV_LIST);
      if (ok && pdKey >= 0 && !stale) break;            // プルダウンの中: 行の値が変わる
      closePulldown();
      if (stale) openList(L_PLVIEW, listKind == L_PLVIEW ? listCursor : 0, nullptr);
      fkNotice(m);
      return true;
    }
    case FA_NONE:    break;
    default:
      // 画面を開く操作
      pdKey = -1;                            // 開く画面が全体を描き直すので、プルダウンの描き直しは要らない
      switch (a) {
        case FA_ADDPL:       addNowPlaying(); break;
        case FA_OPEN_FOLDER: openNowFolder(); break;
        case FA_OPEN_M3U:    openList(L_PLAYLISTS, 0, nullptr); break;
        case FA_OPEN_QUEUE:  listFromPlayer = true; openList(L_QUEUE, curPos, nullptr); break;   // 戻るで再生画面へ
        case FA_OPEN_BT:     openList(L_BTDEV, 0, nullptr); break;
        case FA_OPEN_EQ:     openList(L_EQ, 0, nullptr); break;
        case FA_OPEN_SET:    setGroup = GS_TOP; openList(L_SETTINGS, 0, nullptr); break;   // step89
        case FA_VIZ:                                   // step34: 画面いっぱいの絵(開いていれば閉じる)
          if (goomOn && chartOn) {                     // step61: 譜面を出していたら Goom に替える
            chartOn = false;
            goomOverlay(String("ゆがめ方: ") + gm::PATTERN_NAMES[gm::pattern()]);
            break;
          }
          if (goomOn) { goomClose(true); break; }
          if (screen != SCR_PLAYER) enterPlayer();
          goomOpen();
          break;
        case FA_CHART:                                 // step61: 譜面(開いていれば閉じる。Goom を出していたら譜面に替える)
          if (goomOn && chartOn) { goomClose(true); break; }
          chartOpen();
          break;
        case FA_BPM:                                   // step80: BPM を決める画面
          bpmToolOpen();
          break;
      }
      return true;
  }
  Serial.printf("ファンクションキー: %s\n", actionText(a).c_str());
  return false;
}

// プルダウンで決定
void pdSelect() {
  int a = pdItem(pdGroup, pdCursor);         // step27
  if (a == FA_NONE) return;
  if (a == FA_SCREENOFF) closePulldown();    // 消す前に閉じておく(つけたときに元の画面が出るように)
  if (runAction(a)) return;
  if (pdKey >= 0) {
    pdRedrawRows();                            // 値が変わった行を描き直す(音を元に戻すは3つ変わる。step91: 入らなければ広げる)
  }
}

// F キー(k = 0〜2)が押された
void fkPress(int k, bool isLong) {
  int c = fkAssign[k * 2 + (isLong ? 1 : 0)];
  int g = fkGroup(c);
  if (g >= 0) {
    if (pdCount(g) == 0) {                   // step27: 中身が全部「なし」
      closePulldown();
      fkNotice(String(FG_NAMES[g]) + " ▼ は空です");
      return;
    }
    if (pdKey == k && pdGroup == g) pdMove(1);   // 同じキー: カーソルを1つ下へ(最後の次は最初)
    else openPulldown(k, g);
    return;
  }
  int a = fkAction(c);
  if (a == FA_NONE) return;
  closePulldown();
  if (runAction(a)) return;
  if (a == FA_SCREENOFF) return;
  if (screen == SCR_LIST) drawListRows();    // 一覧に出ている値(シャッフルなど)を描き直す
  fkNotice(actionText(a));                   // step27: 飛ぶ操作は faName(「10秒戻る」)になる
}

// ---------------- 歌詞・字幕(step32) ----------------

// 曲 song(SD のパス)の歌詞を読む。同じ名前の .lrc、なければ .srt。無ければ lyCount = 0
void loadLyrics(const String& song) {
  loopDid |= LD_LYRICS;                // step114
  lyCount = 0;
  lyVer++;
  if (song.length() == 0) return;
  if (!lyText)  lyText  = (char*)heap_caps_malloc(LY_MAX_BYTES + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!lyLines) lyLines = (ly::Line*)heap_caps_malloc(sizeof(ly::Line) * LY_MAX_LINES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!lyText || !lyLines) { Serial.println("歌詞: メモリが足りません"); return; }
  int dot = song.lastIndexOf('.'), slash = song.lastIndexOf('/');
  String base = dot > slash ? song.substring(0, dot) : song;
  for (int k = 0; k < 2; k++) {
    String p = base + (k == 0 ? ".lrc" : ".srt");
    if (!SD.exists(p)) continue;
    uint32_t t0 = millis();
    File f = SD.open(p);
    if (!f) continue;
    size_t size = f.size();
    int n = f.read((uint8_t*)lyText, min(size, (size_t)LY_MAX_BYTES));
    f.close();
    if (n <= 0) continue;
    lyIsSrt = k == 1;
    lyCount = ly::parse(lyText, n, lyIsSrt, lyLines, LY_MAX_LINES);
    Serial.printf("歌詞: %s %d行%s(%lums)\n", p.c_str(), lyCount, size > (size_t)LY_MAX_BYTES ? "(大きいので頭だけ)" : "",
                  (unsigned long)(millis() - t0));
    if (lyCount > 0) return;
  }
}

// ---------------- タグ(step45) ----------------

// tags.cpp にファイルを読ませる(ctx は File*)
int tagReadFile(void* ctx, uint32_t pos, uint8_t* buf, int n) {
  File* f = (File*)ctx;
  if (f->position() != pos && !f->seek(pos)) return 0;
  return f->read(buf, n);
}

// tags.cpp にメモリの上のデータを読ませる(試験用。ctx は TagTest*)
int tagReadMem(void* ctx, uint32_t pos, uint8_t* buf, int n) {
  const TagTest* t = (const TagTest*)ctx;
  if (pos >= t->len) return 0;
  if ((uint32_t)n > t->len - pos) n = (int)(t->len - pos);
  memcpy(buf, t->data + pos, n);
  return n;
}

bool tagAlloc() {
  if (!tagInfo) tagInfo = (tg::Info*)heap_caps_malloc(sizeof(tg::Info), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!tagWork) tagWork = (uint8_t*)heap_caps_malloc(tg::WORK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return tagInfo && tagWork;
}

// 曲 song(SD のパス)のタグを tagInfo に読む。無ければ tagOk = false
void loadTags(const String& song) {
  tagOk = false;
  tagVer++;
  if (song.length() == 0) return;
  if (!tagAlloc()) { Serial.println("タグ: メモリが足りません"); return; }
  uint32_t t0 = millis();
  File f = SD.open(song);
  if (!f) return;
  bool isMp3 = endsWithNoCase(song.c_str(), ".mp3");
  if (endsWithNoCase(song.c_str(), ".flac")) tagOk = fl::readTags(tagReadFile, &f, f.size(), tagInfo, tagWork);   // step63
  else if (endsWithNoCase(song.c_str(), ".m4a")) tagOk = m4a::readTags(tagReadFile, &f, f.size(), tagInfo, tagWork);   // step97
  else if (isOggName(song.c_str())) tagOk = ogv::readTags(tagReadFile, &f, f.size(), tagInfo, tagWork);   // step106
  else tagOk = isMp3 ? tg::readMp3(tagReadFile, &f, f.size(), tagInfo, tagWork) : tg::readWav(tagReadFile, &f, f.size(), tagInfo, tagWork);
  f.close();
  if (tagOk) Serial.printf("タグ: %s / %s / %s / アルバムの人 %s / 曲順 %u ディスク %u(元 %u、%lums)\n", tagInfo->title, tagInfo->artist, tagInfo->album,
                           tagInfo->albumArtist, tagInfo->track, tagInfo->disc, tagInfo->source, (unsigned long)(millis() - t0));
  else Serial.printf("タグ: なし(%lums)\n", (unsigned long)(millis() - t0));
}

// loop から毎回: 曲が変わったら読み直す(歌詞と同じ。曲の数を数えている間は SD のファイルを開けないので、終わってから)
void updateTags() {
  int idx = curIdx;
  uint32_t qv = queueVersion;
  if (idx < 0 || (idx == tagIdx && qv == tagQVer) || songCounting) return;
  tagIdx = idx;
  tagQVer = qv;
  loopDid |= LD_TAGS;                  // step114
  loadTags(nowPlayingPath());
}

// シリアルの tagtest: tagtest_data.h のデータを tags.cpp に読ませて、答えと比べる
void tagSelfTest() {
  if (!tagAlloc()) { Serial.println("タグの試験: メモリが足りません"); return; }
  tg::Info* in = (tg::Info*)heap_caps_malloc(sizeof(tg::Info), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);   // 今の曲の tagInfo は壊さない
  if (!in) { Serial.println("タグの試験: メモリが足りません"); return; }
  int pass = 0;
  uint32_t t0 = micros();
  for (int i = 0; i < TAGTEST_COUNT; i++) {
    const TagTest& t = TAGTESTS[i];
    bool got = t.wav ? tg::readWav(tagReadMem, (void*)&t, t.len, in, tagWork) : tg::readMp3(tagReadMem, (void*)&t, t.len, in, tagWork);
    bool want = t.title[0] || t.artist[0] || t.album[0] || t.albumArtist[0] || t.track || t.disc;
    bool ok = got == want && !strcmp(in->title, t.title) && !strcmp(in->artist, t.artist) && !strcmp(in->album, t.album) &&
              !strcmp(in->albumArtist, t.albumArtist) && in->track == t.track && in->disc == t.disc;
    if (ok) pass++;
    Serial.printf("タグの試験 %d %s: %s\n", i, ok ? "合格" : "ちがう", t.name);
    if (!ok) {
      Serial.printf("  答え: [%s] [%s] [%s] [%s] %u %u\n", t.title, t.artist, t.album, t.albumArtist, t.track, t.disc);
      Serial.printf("  読んだ: [%s] [%s] [%s] [%s] %u %u(戻り値 %d)\n", in->title, in->artist, in->album, in->albumArtist, in->track, in->disc, got);
    }
  }
  Serial.printf("タグの試験: %d/%d 合格(%luus)\n", pass, TAGTEST_COUNT, (unsigned long)(micros() - t0));
  // フォントに無い字の置き換え(髙 﨑 ～ － あ 🐑 の順に、フォントにあるか)
  const char* fixIn = "\xe9\xab\x99\xe6\xa9\x8b \xef\xa8\x91 \xef\xbd\x9e \xef\xbc\x8d \xe3\x81\x82 \xf0\x9f\x90\x91";
  Serial.printf("字の置き換え: [%s] → [%s] フォントにある: 髙=%d 高=%d 﨑=%d ～=%d 〜=%d －=%d …=%d ｶ=%d\n", fixIn, glyphFix(fixIn).c_str(),
                hasGlyph(0x9AD9), hasGlyph(0x9AD8), hasGlyph(0xFA11), hasGlyph(0xFF5E), hasGlyph(0x301C), hasGlyph(0xFF0D), hasGlyph(0x2026), hasGlyph(0xFF76));
  heap_caps_free(in);
}

// ---------------- 目録(step46) ----------------
// SD 全体の曲のタグを読んで、/.catalog/catalog.bin に書く(catalog.cpp)。loop の中で少しずつ進める(再生は止めない)。
// 開けるファイルは同時に SD_MAX_FILES(2)個までで、読み込みタスクが曲を 1つ開いている。そこで
//   ・フォルダは 1回で終わりまで読んで閉じる(曲の名前は catNames に、下のフォルダは catStack に積む)
//   ・曲は 1つずつ開いて、読んで、閉じる
// の形にして、1回の catBuildStep の外へは何も開いたまま持ち越さない(歌詞・タグ・プレイリストの読み書きとぶつからない)。
// 前の目録に同じフォルダ・同じ名前の曲があれば、ファイルを開かずに前の中身を使う(増えた曲・名前の変わった曲だけ読む)

int catReadFileAll(const char* path, uint8_t** out, uint32_t maxBytes) {   // ファイルを丸ごと PSRAM に読む。読めたバイト数(だめなら 0)
  *out = nullptr;
  File f = SD.open(path);
  if (!f) return 0;
  uint32_t n = f.size();
  uint8_t* p = (n > 0 && n <= maxBytes) ? (uint8_t*)heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : nullptr;
  uint32_t got = 0;
  while (p && got < n) {
    int k = f.read(p + got, min((uint32_t)16384, n - got));
    if (k <= 0) break;
    got += k;
  }
  f.close();
  if (!p || got != n) { if (p) heap_caps_free(p); return 0; }
  *out = p;
  return (int)n;
}

// 今ある目録の数を読む(頭の 40 バイトだけ)
void catInfoLoad() {
  catChecked = true;
  catKnown = false;
  File f = SD.open(CAT_FILE);
  if (!f) return;
  uint8_t h[cat::HEADER_BYTES];
  bool ok = f.read(h, sizeof(h)) == (int)sizeof(h) && !memcmp(h, cat::CATALOG_MAGIC, 8);
  f.close();
  if (!ok) return;
  memcpy(&catArtists, h + 16, 4);
  memcpy(&catAlbums, h + 20, 4);
  memcpy(&catTracks, h + 24, 4);
  catKnown = true;
}

// step130: dirty.txt を読む(無ければ何もしない)。行の終わりの \r も捨てる
void catDirtyFree() {
  if (catDirtyBuf) heap_caps_free(catDirtyBuf);
  catDirtyBuf = nullptr;
  catDirtyLen = catDirtyN = 0;
}
void catDirtyLoad() {
  catDirtyFree();
  catDirtyHad = SD.exists(CAT_DIRTY);
  if (!catDirtyHad) return;
  uint8_t* p = nullptr;
  uint32_t n = (uint32_t)catReadFileAll(CAT_DIRTY, &p, CAT_DIRTY_MAX);
  if (!n) { Serial.println("目録: dirty.txt が読めない(大きすぎる?)ので、全部読み直すのと同じにします"); catDirtyN = UINT32_MAX; return; }
  catDirtyBuf = (char*)p;
  catDirtyLen = n;
  for (uint32_t i = 0; i < n; i++) if (p[i] == '\n' || p[i] == '\r') p[i] = 0;
  for (uint32_t i = 0; i < n; ) {
    const char* s = catDirtyBuf + i;
    size_t k = strnlen(s, n - i);
    if (k && strcmp(s, "*")) catDirtyN++;
    i += k + 1;
  }
}
bool catIsDirty(const char* path) {
  if (catDirtyN == UINT32_MAX) return true;   // 読めなかった: 全部読み直す
  if (!catDirtyBuf || !catDirtyN) return false;
  for (uint32_t i = 0; i < catDirtyLen; ) {
    const char* s = catDirtyBuf + i;
    size_t k = strnlen(s, catDirtyLen - i);
    if (k && !strcasecmp(s, path)) return true;
    i += k + 1;
  }
  return false;
}

void catFree() {
  void* ps[] = { cb.pool, cb.tracks, cb.dirs, cb.order, catOld, catOldByDir, catOldDirStart, catNames, catStack, catInfo };
  for (size_t i = 0; i < sizeof(ps) / sizeof(ps[0]); i++) if (ps[i]) heap_caps_free(ps[i]);
  cb.pool = nullptr; cb.tracks = nullptr; cb.dirs = nullptr; cb.order = nullptr;
  catOld = nullptr; catOldByDir = nullptr; catOldDirStart = nullptr; catNames = nullptr; catStack = nullptr; catInfo = nullptr;
  catOldOk = false;
  catDirtyFree();                      // step130
}

void catShowRow() {
  if (screen == SCR_LIST && listKind == L_INFO && pdKey < 0) { drawInfoIfShown(INFO_CAT); drawInfoIfShown(INFO_CATALL); }
}

void catBuildCancel(const char* why) {
  if (!catState) return;
  catFree();
  catState = 0;
  Serial.printf("目録: やめました(%s)\n", why);
  catShowRow();
}

void* catAlloc(size_t n) { return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }

// 作り始める(もう作っていれば何もしない)。fresh なら前の目録を使わず、全部のタグを読み直す
void catBuildStart(bool fresh) {
  if (catState) return;
  stopSongCount();                     // 曲の数を数えるのはフォルダを開いたままにするので、やめてもらう
  catFree();
  cb.poolCap = CAT_POOL_BYTES; cb.maxTracks = CAT_MAX_TRACKS; cb.maxDirs = CAT_MAX_DIRS;
  cb.pool = (char*)catAlloc(cb.poolCap);
  cb.tracks = (cat::BTrack*)catAlloc(sizeof(cat::BTrack) * cb.maxTracks);
  cb.dirs = (uint32_t*)catAlloc(sizeof(uint32_t) * cb.maxDirs);
  cb.order = (uint16_t*)catAlloc(sizeof(uint16_t) * cb.maxTracks);
  catNames = (char*)catAlloc(CAT_NAMES_BYTES);
  catStack = (char*)catAlloc(CAT_STACK_BYTES);
  catInfo = (tg::Info*)catAlloc(sizeof(tg::Info));
  if (!cb.pool || !cb.tracks || !cb.dirs || !cb.order || !catNames || !catStack || !catInfo || !tagAlloc()) {
    catFree();
    Serial.println("目録: メモリが足りません");
    fkNotice("メモリが足りません");
    return;
  }
  cat::begin(cb);
  catStartAt = millis();
  catRead = catReused = catSkipped = 0;
  catCut = false;
  catDirtyLoad();                      // step130: Wi-Fi ツールでタグを変えた曲
  catDirtyHit = 0;
  if (catDirtyHad) Serial.printf("目録: dirty.txt に 曲 %s(読み直す)\n", catDirtyN == UINT32_MAX ? "全部" : String(catDirtyN).c_str());
  // 前の目録(あれば、変わっていない曲のタグを読まずに済ませる)。フォルダごとに曲の番号を並べておく
  catWasFresh = fresh;                 // step163
  jktRedo.clear();
  catOldLen = fresh ? 0 : (uint32_t)catReadFileAll(CAT_FILE, &catOld, CAT_OLD_MAX);
  catOldOk = catOldLen > 0 && cat::open(catOldV, catOld, catOldLen) && cat::check(catOldV) == nullptr;
  if (catOldOk) {
    catOldByDir = (uint16_t*)catAlloc(sizeof(uint16_t) * (catOldV.nTracks + 1));
    catOldDirStart = (uint32_t*)catAlloc(sizeof(uint32_t) * (catOldV.nDirs + 2));
    if (!catOldByDir || !catOldDirStart) catOldOk = false;
  }
  if (catOldOk) {
    memset(catOldDirStart, 0, sizeof(uint32_t) * (catOldV.nDirs + 2));
    cat::Track t;
    for (uint32_t i = 0; i < catOldV.nTracks; i++) { cat::track(catOldV, i, t); catOldDirStart[t.dir + 2]++; }
    for (uint32_t d = 0; d < catOldV.nDirs; d++) catOldDirStart[d + 2] += catOldDirStart[d + 1];   // [d+1] = フォルダ d の頭
    for (uint32_t i = 0; i < catOldV.nTracks; i++) { cat::track(catOldV, i, t); catOldByDir[catOldDirStart[t.dir + 1]++] = (uint16_t)i; }
    // これで [d] がフォルダ d の頭、[d+1] が終わり
  }
  catStackLen = 0;
  catStackPush("/");
  catNamesLen = catNamesPos = 0;
  catState = 1;
  Serial.printf("目録: 作り始めます(前の目録 %s、%lu曲)\n", catOldOk ? "あり" : "なし", (unsigned long)(catOldOk ? catOldV.nTracks : 0));
  catShowRow();
}

void catStackPush(const char* p) {
  size_t n = strlen(p) + 1;
  if (catStackLen + n > CAT_STACK_BYTES) { catCut = true; return; }
  memcpy(catStack + catStackLen, p, n);
  catStackLen += n;
}

bool catStackPop(String& out) {
  if (catStackLen == 0) return false;
  size_t st = catStackLen - 1;         // 最後の '\0'
  while (st > 0 && catStack[st - 1] != 0) st--;
  out = catStack + st;
  catStackLen = st;
  return true;
}

// フォルダ p を終わりまで読む: 下のフォルダは catStack へ、曲の名前は catNames へ
void catListDir(const String& p) {
  catNamesLen = catNamesPos = 0;
  catDir = -1;
  File d = SD.open(p);
  if (!d) return;
  if (d.isDirectory()) {
    for (;;) {
      bool isDir = false;
      String e = d.getNextFileName(&isDir);          // ファイルを開かずに名前だけ読む(フルパスで返る)
      if (e.length() == 0) break;
      const char* base = e.c_str() + e.lastIndexOf('/') + 1;
      int k = entryKind(base, isDir);
      if (k == K_DIR) catStackPush(e.c_str());
      else if (k == K_AUDIO) {
        size_t n = strlen(base) + 1;
        if (catNamesLen + n > CAT_NAMES_BYTES) { catCut = true; continue; }
        memcpy(catNames + catNamesLen, base, n);
        catNamesLen += n;
      }
    }
  }
  d.close();
  if (catNamesLen == 0) return;
  catDirPath = p;
  catDir = cat::addDir(cb, p.c_str());
  catOldDir = -1;
  if (catOldOk) {
    for (uint32_t i = 0; i < catOldV.nDirs; i++) if (!strcmp(cat::dirPath(catOldV, i), p.c_str())) { catOldDir = (int)i; break; }
  }
}

// 今のフォルダ(catDirPath)の曲 name を 1つ足す。入りきらなくなったら false
bool catAddFile(const char* name) {
  String path = catDirPath;
  if (!path.endsWith("/")) path += "/";
  path += name;
  // 前の目録に同じフォルダ・同じ名前の曲があれば、ファイルを開かずにそれを使う。
  // (ファイルを開くだけで 1つ 約50ms かかる(実機で 490曲 24秒)ので、大きさや日時は比べない。
  //   名前を変えずにタグだけ書き換えた曲は、全部読み直す(catBuildStart(true))まで前のまま)
  bool dirty = catIsDirty(path.c_str());   // step130: Wi-Fi ツールでタグを変えた曲は読み直す
  if (dirty) catDirtyHit++;
  if (catOldDir >= 0 && !dirty) {
    for (uint32_t k = catOldDirStart[catOldDir]; k < catOldDirStart[catOldDir + 1]; k++) {
      cat::Track t;
      cat::Album al;
      cat::Artist ar;
      if (!cat::track(catOldV, catOldByDir[k], t) || strcmp(t.name, name)) continue;
      if (!cat::album(catOldV, t.album, al) || !cat::artist(catOldV, al.artist, ar)) break;
      catReused++;
      return cat::addTrack(cb, catDir, name, t.size, t.mtime, t.title, t.artist, ar.name, al.name, t.disc, t.track);
    }
  }
  File f = SD.open(path);
  if (!f) { catSkipped++; return true; }
  uint32_t size = f.size(), mtime = 0;   // 更新日時は使っていない(調べるとフォルダをもう1回たどるので遅くなる)。0 を入れておく
  if (endsWithNoCase(name, ".mp3")) tg::readMp3(tagReadFile, &f, size, catInfo, tagWork);
  else if (endsWithNoCase(name, ".flac")) fl::readTags(tagReadFile, &f, size, catInfo, tagWork);   // step63
  else if (endsWithNoCase(name, ".m4a")) m4a::readTags(tagReadFile, &f, size, catInfo, tagWork);   // step97
  else if (isOggName(name)) ogv::readTags(tagReadFile, &f, size, catInfo, tagWork);   // step106
  else tg::readWav(tagReadFile, &f, size, catInfo, tagWork);
  f.close();
  catRead++;
  // タグに無いものを補う: 曲名 = ファイル名、アルバム = フォルダの名前、アーティスト = 「不明」
  String title = catInfo->title[0] ? String(catInfo->title) : displayName(name);
  String album = catInfo->album;
  if (album.length() == 0) {
    int sl = catDirPath.lastIndexOf('/');
    album = catDirPath.length() > 1 ? catDirPath.substring(sl + 1) : String("(SD の一番上)");
  }
  // step163: Wi-Fi ツールでタグを変えた曲のアルバムは、絵も作り直す(同じ大きさのまま書き換わることがあるので)
  if (dirty) jktRedo.push_back(jkt::key(catInfo->albumArtist[0] ? catInfo->albumArtist : catInfo->artist[0] ? catInfo->artist : "不明", album.c_str()));
  const char* g = catInfo->albumArtist[0] ? catInfo->albumArtist : catInfo->artist[0] ? catInfo->artist : "不明";
  return cat::addTrack(cb, catDir, name, size, mtime, title.c_str(), catInfo->artist, g, album.c_str(), catInfo->disc, catInfo->track);
}

uint32_t catWrote = 0;                 // catWriteFile が書いたバイト数(File.size() は閉じるまで正しい大きさにならないので、自分で数える)
bool catWriteFile(void* ctx, const void* data, uint32_t n) {
  if (((File*)ctx)->write((const uint8_t*)data, n) != n) return false;
  catWrote += n;
  return true;
}

// 並べて、ファイルに書く
void catFinish() {
  catState = 3;
  catShowRow();                        // 「書いています」
  uint32_t t0 = millis();
  if (catOld) { heap_caps_free(catOld); catOld = nullptr; }
  catOldOk = false;
  cat::sort(cb);
  uint32_t tSort = millis() - t0;
  bool ok = SD.exists(CAT_DIR) || SD.mkdir(CAT_DIR);
  if (ok) {
    SD.remove(CAT_TMP);
    File out = SD.open(CAT_TMP, FILE_WRITE);
    const char* why = out ? nullptr : "catalog.tmp を開けない";
    catWrote = 0;
    if (!why && !cat::write(cb, catWriteFile, &out)) why = "書き込みに失敗";
    if (out) out.close();
    if (!why && catWrote != cat::fileBytes(cb)) why = "書いた大きさが合わない";
    if (!why) {                        // 閉じた後のファイルの大きさも確かめてから、名前を変える
      File chk = SD.open(CAT_TMP);
      uint32_t sz = chk ? chk.size() : 0;
      if (chk) chk.close();
      if (sz != cat::fileBytes(cb)) why = "ファイルの大きさが合わない";
    }
    if (!why) {
      SD.remove(CAT_FILE);
      if (!SD.rename(CAT_TMP, CAT_FILE)) why = "名前を変えられない";
    }
    ok = !why;
    if (why) Serial.printf("目録: 書けません(%s。書いた %lu / %lu バイト)\n", why, (unsigned long)catWrote, (unsigned long)cat::fileBytes(cb));
  } else {
    Serial.println("目録: 書けません(/.catalog を作れない)");
  }
  bool cut = catCut || cb.full;
  Serial.printf("目録: %s %lu曲 / アルバム %lu / アーティスト %lu / フォルダ %lu%s。タグを読んだ %lu・前の目録を使った %lu・開けなかった %lu。"
                "%lu バイト、全部で %lums(並べる %lums、書く %lums)\n",
                ok ? "できました" : "書けませんでした", (unsigned long)cb.nTracks, (unsigned long)cb.nAlbums, (unsigned long)cb.nArtists,
                (unsigned long)cb.nDirs, cut ? "(入りきらなかった分あり)" : "", (unsigned long)catRead, (unsigned long)catReused,
                (unsigned long)catSkipped, (unsigned long)cat::fileBytes(cb), (unsigned long)(millis() - catStartAt),
                (unsigned long)tSort, (unsigned long)(millis() - t0 - tSort));
  if (catDirtyHad) Serial.printf("目録: dirty.txt の曲のうち読み直した %lu\n", (unsigned long)catDirtyHit);
  if (ok && catDirtyHad) { SD.remove(CAT_DIRTY); catDirtyHad = false; Serial.println("目録: dirty.txt を消しました"); }   // step130
  if (ok) {
    jktCatDone();                      // step163
    catKnown = true;
    catTracks = cb.nTracks; catAlbums = cb.nAlbums; catArtists = cb.nArtists;
    if (!cut) { songCount = (int)cb.nTracks; songCounted = true; }   // 曲の数も分かった
  }
  catFree();
  catState = 0;
  catShowRow();
  if (screen == SCR_LIST && listKind == L_INFO && pdKey < 0) drawInfoIfShown(INFO_SONGS);
}

// loop から毎回: 目録を少し進める(1回 約25ms まで。フォルダ 1つ、または曲をいくつか)
void catBuildStep() {
  if (!catState) return;
  loopDid |= LD_CAT;                   // step114
  // 音を優先: 再生中にバッファが半分を切っていたら、今回は休む
  if (!paused && audioBuf && xStreamBufferBytesAvailable(audioBuf) < audioBufBytes / 2) return;
  static uint32_t lastShow = 0;
  uint32_t t0 = millis();
  if (catState == 1) {
    String p;
    if (!catStackPop(p)) { catFinish(); return; }
    catListDir(p);
    if (cb.full) { catFinish(); return; }
    if (catDir >= 0) catState = 2;
  } else if (catState == 2) {
    while (catNamesPos < catNamesLen && millis() - t0 < 25) {
      const char* name = catNames + catNamesPos;
      catNamesPos += strlen(name) + 1;
      if (!catAddFile(name)) { catCut = true; catFinish(); return; }
    }
    if (catNamesPos >= catNamesLen) catState = 1;
  }
  if (t0 - lastShow > 300) { lastShow = t0; catShowRow(); }
}

// step130: 起きて CAT_AUTO_MS 後に 1回、dirty.txt があれば目録を作り直す(loop から)
void catAutoCheck(bool now) {
  if (catAutoDone && !now) return;
  if (!now && millis() < CAT_AUTO_MS) return;
  catAutoDone = true;
  if (catState) return;
  if (!SD.exists(CAT_DIRTY)) { if (now) Serial.println("[シリアル] 目録: dirty.txt はありません"); return; }
  if (!SD.exists(CAT_FILE)) {          // 目録がまだ無い: 直す物が無い
    SD.remove(CAT_DIRTY);
    Serial.println("目録: 目録が無いので dirty.txt を消しました");
    return;
  }
  Serial.println("目録: Wi-Fi ツールで変えた曲があるので、目録を直します");
  catBuildStart(false);
}

// step130: シリアル catmark N: 目録の N 番目の曲のパスを dirty.txt に足す(Wi-Fi ツールの代わり。試験用)
void catMark(uint32_t idx) {
  uint8_t* p = nullptr;
  uint32_t n = (uint32_t)catReadFileAll(CAT_FILE, &p, CAT_OLD_MAX);
  cat::View v;
  if (!n || !cat::open(v, p, n) || idx >= v.nTracks) { Serial.println("[シリアル] catmark: 目録が無いか、番号が違います"); if (p) heap_caps_free(p); return; }
  cat::Track t;
  cat::track(v, idx, t);
  String path = cat::dirPath(v, t.dir);
  if (!path.endsWith("/")) path += "/";
  path += t.name;
  heap_caps_free(p);
  if (!SD.exists("/.catalog")) SD.mkdir("/.catalog");
  File f = SD.open(CAT_DIRTY, FILE_APPEND);
  if (!f) { Serial.println("[シリアル] catmark: dirty.txt に書けません"); return; }
  f.print(path);
  f.print("\n");
  f.close();
  Serial.printf("[シリアル] catmark: %lu 番目 %s(曲名 [%s])\n", (unsigned long)idx, path.c_str(), t.title);
}

void catDirtyPrint() {
  uint8_t* p = nullptr;
  uint32_t n = (uint32_t)catReadFileAll(CAT_DIRTY, &p, CAT_DIRTY_MAX);
  if (!n) { Serial.println("[シリアル] dirty.txt: ありません"); return; }
  Serial.printf("[シリアル] dirty.txt: %lu バイト\n", (unsigned long)n);
  Serial.write(p, min((uint32_t)1500, n));
  Serial.println();
  heap_caps_free(p);
}

// シリアルの cat: 今の目録を読んで、つじつまを確かめ、from 番目の曲から 25曲を出す
void catDump(uint32_t from) {
  uint8_t* p = nullptr;
  uint32_t t0 = millis();
  uint32_t n = (uint32_t)catReadFileAll(CAT_FILE, &p, CAT_OLD_MAX);
  cat::View v;
  if (!n || !cat::open(v, p, n)) { Serial.println("[シリアル] 目録: ありません(または読めません)"); if (p) heap_caps_free(p); return; }
  const char* bad = cat::check(v);
  Serial.printf("[シリアル] 目録: %lu曲 / アルバム %lu / アーティスト %lu / フォルダ %lu、%lu バイト(読むのに %lums)。つじつま: %s\n",
                (unsigned long)v.nTracks, (unsigned long)v.nAlbums, (unsigned long)v.nArtists, (unsigned long)v.nDirs, (unsigned long)n,
                (unsigned long)(millis() - t0), bad ? bad : "合っている");
  for (uint32_t i = from; i < v.nTracks && i < from + 25; i++) {
    cat::Track t;
    cat::Album al;
    cat::Artist ar;
    if (!cat::track(v, i, t) || !cat::album(v, t.album, al) || !cat::artist(v, al.artist, ar)) break;
    Serial.printf("  %lu: [%s] / [%s] / %lu-%lu [%s](曲の人 [%s])%s/%s\n", (unsigned long)i, ar.name, al.name, (unsigned long)t.disc,
                  (unsigned long)t.track, t.title, t.artist, cat::dirPath(v, t.dir), t.name);
  }
  heap_caps_free(p);
}

struct CatTestBuf { uint8_t* p; uint32_t n, cap; };
bool catWriteMem(void* ctx, const void* data, uint32_t n) {
  CatTestBuf* b = (CatTestBuf*)ctx;
  if (b->n + n > b->cap) return false;
  memcpy(b->p + b->n, data, n);
  b->n += n;
  return true;
}

// シリアルの cattest: catalog.cpp の試験(SD は使わない)。ばらばらの順に 7曲足して、並び・まとまり・書いて読み戻した中身を答えと比べる
void catSelfTest() {
  if (catState) { Serial.println("目録の試験: 目録を作っている途中なので、できません"); return; }
  cat::Builder t;
  t.poolCap = 2048; t.maxTracks = 16; t.maxDirs = 4;
  t.pool = (char*)catAlloc(t.poolCap);
  t.tracks = (cat::BTrack*)catAlloc(sizeof(cat::BTrack) * t.maxTracks);
  t.dirs = (uint32_t*)catAlloc(sizeof(uint32_t) * t.maxDirs);
  t.order = (uint16_t*)catAlloc(sizeof(uint16_t) * t.maxTracks);
  CatTestBuf out = { (uint8_t*)catAlloc(4096), 0, 4096 };
  int bad = 0;
  if (t.pool && t.tracks && t.dirs && t.order && out.p) {
    cat::begin(t);
    int a = cat::addDir(t, "/A"), b = cat::addDir(t, "/B");
    const char* UNK = "\xe4\xb8\x8d\xe6\x98\x8e";   // 不明
    bool ok = cat::addTrack(t, a, "b.mp3", 11, 21, "Song B", "beta", "Beta", "Zed", 1, 2) &&
              cat::addTrack(t, a, "a.mp3", 12, 22, "Song A", "Beta", "Beta", "Zed", 1, 1) &&
              cat::addTrack(t, b, "x.wav", 13, 23, "X", "", UNK, "B", 0, 0) &&
              cat::addTrack(t, b, "c.mp3", 14, 24, "C", "Alpha feat. Z", "alpha", "First", 0, 3) &&
              cat::addTrack(t, a, "d.mp3", 15, 25, "D", "Alpha", "Alpha", "First", 0, 1) &&
              cat::addTrack(t, b, "e.mp3", 16, 26, "E", "Beta", "Beta", "Apple", 2, 1) &&
              cat::addTrack(t, b, "f.mp3", 17, 27, "F", "Beta", "Beta", "Apple", 1, 9);
    if (!ok) { bad++; Serial.println("目録の試験: 足せなかった"); }
    if (cat::addTrack(t, 5, "z.mp3", 1, 1, "Z", "", "Z", "Z", 0, 0)) { bad++; Serial.println("目録の試験: 無いフォルダに足せてしまった"); }
    cat::sort(t);
    if (t.nArtists != 3 || t.nAlbums != 4) { bad++; Serial.printf("目録の試験: 数がちがう アーティスト %lu アルバム %lu\n", (unsigned long)t.nArtists, (unsigned long)t.nAlbums); }
    cat::View v;
    if (!cat::write(t, catWriteMem, &out) || out.n != cat::fileBytes(t) || !cat::open(v, out.p, out.n)) {
      bad++;
      Serial.printf("目録の試験: 書く・読むがだめ(%lu バイト、見込み %lu)\n", (unsigned long)out.n, (unsigned long)cat::fileBytes(t));
    } else {
      const char* why = cat::check(v);
      if (why) { bad++; Serial.printf("目録の試験: つじつまが合わない(%s)\n", why); }
      // 並んだ順の答え: 曲名・アルバム・アーティスト・フォルダ・ファイル名・大きさ
      static const char* const WANT[7][5] = {
        { "D", "First", "Alpha", "/A", "d.mp3" }, { "C", "First", "Alpha", "/B", "c.mp3" },
        { "F", "Apple", "Beta", "/B", "f.mp3" }, { "E", "Apple", "Beta", "/B", "e.mp3" },
        { "Song A", "Zed", "Beta", "/A", "a.mp3" }, { "Song B", "Zed", "Beta", "/A", "b.mp3" },
        { "X", "B", "\xe4\xb8\x8d\xe6\x98\x8e", "/B", "x.wav" } };
      static const uint32_t WANT_SIZE[7] = { 15, 14, 17, 16, 12, 11, 13 };
      static const char* const WANT_TA[7] = { "Alpha", "Alpha feat. Z", "Beta", "Beta", "Beta", "beta", "" };
      if (v.nTracks != 7 || v.nAlbums != 4 || v.nArtists != 3 || v.nDirs != 2) { bad++; Serial.println("目録の試験: 読み戻した数がちがう"); }
      for (uint32_t i = 0; i < 7 && i < v.nTracks; i++) {
        cat::Track tr;
        cat::Album al;
        cat::Artist ar;
        bool got = cat::track(v, i, tr) && cat::album(v, tr.album, al) && cat::artist(v, al.artist, ar);
        bool same = got && !strcmp(tr.title, WANT[i][0]) && !strcmp(al.name, WANT[i][1]) && !strcmp(ar.name, WANT[i][2]) &&
                    !strcmp(cat::dirPath(v, tr.dir), WANT[i][3]) && !strcmp(tr.name, WANT[i][4]) && tr.size == WANT_SIZE[i] &&
                    tr.mtime == WANT_SIZE[i] + 10 && !strcmp(tr.artist, WANT_TA[i]);
        if (!same) {
          bad++;
          if (got) Serial.printf("目録の試験: %lu 番目がちがう [%s] [%s] [%s] %s/%s(答え [%s] [%s] [%s] %s/%s)\n", (unsigned long)i, tr.title, al.name, ar.name,
                                 cat::dirPath(v, tr.dir), tr.name, WANT[i][0], WANT[i][1], WANT[i][2], WANT[i][3], WANT[i][4]);
          else Serial.printf("目録の試験: %lu 番目が読めない\n", (unsigned long)i);
        }
      }
      cat::Artist a1;
      cat::Album l2;
      if (!cat::artist(v, 1, a1) || a1.firstAlbum != 1 || a1.nAlbums != 2) { bad++; Serial.println("目録の試験: Beta のアルバムの範囲がちがう"); }
      if (!cat::album(v, 2, l2) || l2.firstTrack != 4 || l2.nTracks != 2 || l2.artist != 1) { bad++; Serial.println("目録の試験: Zed の曲の範囲がちがう"); }
      out.p[out.n - 1] = 1;            // 壊したものは開けないはず
      if (cat::open(v, out.p, out.n)) { bad++; Serial.println("目録の試験: 壊れたものを開けてしまった"); }
    }
    if (cat::compareNames("abc", "ABD") >= 0 || cat::compareNames("Zz", "zZ") != 0 || cat::compareNames("a", "\xe3\x81\x82") >= 0) { bad++; Serial.println("目録の試験: 比べ方がちがう"); }
  } else {
    bad++;
    Serial.println("目録の試験: メモリが足りません");
  }
  void* ps[] = { t.pool, t.tracks, t.dirs, t.order, out.p };
  for (size_t i = 0; i < 5; i++) if (ps[i]) heap_caps_free(ps[i]);
  Serial.printf("目録の試験: %s(ちがい %d)\n", bad ? "ちがう所あり" : "合格", bad);
}

// ---------------- アーティスト別・アルバム別の一覧(step47) ----------------
// 目録(/.catalog/catalog.bin)を丸ごと PSRAM に読んで、そこから行を出す(一覧の名前を内蔵 RAM に持たないので、数の上限は無い)。
// 一覧を開いている間だけ持ち、再生画面へ戻る・「曲を選ぶ」へ戻るときに返す

void libFree() {
  if (libBuf) { heap_caps_free(libBuf); libBuf = nullptr; }
  findFree();                          // step161
  jktFree();                           // step163
  libOk = false;
}

bool libLoad() {
  libFree();
  uint32_t t0 = millis();
  // step161: まとめて測るタスクがファイルを開いている間は、目録を開けない(開けるファイルは 2個まで)。止まるのを待って、だめならやり直す
  bool lock = favSdLock();
  uint32_t n = 0;
  for (int k = 0; k < 10 && n == 0; k++) {
    if (k) vTaskDelay(pdMS_TO_TICKS(20));
    n = (uint32_t)catReadFileAll(CAT_FILE, &libBuf, CAT_OLD_MAX);
  }
  if (lock) favSdUnlock();
  libOk = n > 0 && cat::open(libV, libBuf, n) && cat::check(libV) == nullptr && libV.nTracks > 0;
  if (!libOk) libFree();
  else Serial.printf("目録を読みました: %lu曲 / アルバム %lu / アーティスト %lu(%lums)\n", (unsigned long)libV.nTracks,
                     (unsigned long)libV.nAlbums, (unsigned long)libV.nArtists, (unsigned long)(millis() - t0));
  return libOk;
}

// 目録の曲 i の SD 上のパス
String libTrackPath(uint32_t i) {
  cat::Track t;
  if (!libOk || !cat::track(libV, i, t)) return String();
  String p = cat::dirPath(libV, t.dir);
  if (!p.endsWith("/")) p += "/";
  return p + t.name;
}

// アーティスト a の曲の範囲(目録の中の番号)
void libArtistRange(uint32_t a, uint32_t& first, uint32_t& count) {
  first = count = 0;
  cat::Artist ar;
  cat::Album al;
  if (!libOk || !cat::artist(libV, a, ar)) return;
  for (uint32_t k = 0; k < ar.nAlbums; k++) {
    if (!cat::album(libV, ar.firstAlbum + k, al)) return;
    if (k == 0) first = al.firstTrack;
    count += al.nTracks;
  }
}

// 目録の first 番目から count 曲を再生リストにして、sel(目録の中の番号。-1 なら頭)から鳴らす。
//   全部が 1つのフォルダにある → フォルダから再生するときと同じ形(基準 = そのフォルダ、名前 = ファイル名)
//   またがっている           → プレイリストと同じ形(基準 = "/"、名前 = フォルダからのパス)
// 再生リストの名前は内蔵 RAM に持つので、入る分だけ入れる(sel が入らないときは sel から)
bool libPlay(uint32_t first, uint32_t count, int sel) {
  if (!libOk || count == 0 || first + count > libV.nTracks) return false;
  cat::Track t;
  bool oneDir = true;
  uint32_t dir0 = 0;
  for (uint32_t i = 0; i < count; i++) {
    if (!cat::track(libV, first + i, t)) return false;
    if (i == 0) dir0 = t.dir;
    else if (t.dir != dir0) { oneDir = false; break; }
  }
  const size_t limit = listByteLimit();
  uint32_t start = first, n = 0;
  size_t bytes = 0;
  for (int pass = 0; pass < 2; pass++) {
    n = 0;
    bytes = 0;
    for (uint32_t i = start; i < first + count && n < (uint32_t)MAX_ENTRIES; i++) {   // step49: 150 → MAX_ENTRIES
      cat::track(libV, i, t);
      size_t need = 2 + strlen(t.name) + (oneDir ? 0 : strlen(cat::dirPath(libV, t.dir)) + 1);
      if (bytes + need > limit) break;
      bytes += need;
      n++;
    }
    if (sel < 0 || (uint32_t)sel < start + n) break;
    start = (uint32_t)sel;             // 選んだ曲まで入らなかった: 選んだ曲から入れ直す
  }
  if (n == 0) return false;
  NameList list;
  list.reserve(bytes + 16, n);
  int firstIdx = -1;
  String name;
  for (uint32_t i = start; i < start + n; i++) {
    cat::track(libV, i, t);
    if (oneDir) name = t.name;
    else {
      const char* d = cat::dirPath(libV, t.dir);
      name = d[0] == '/' ? d + 1 : d;  // 頭の "/" を除く
      if (name.length() > 0 && !name.endsWith("/")) name += "/";
      name += t.name;
    }
    if (sel >= 0 && i == (uint32_t)sel) firstIdx = list.size();
    list.add(K_AUDIO, name.c_str());
  }
  cat::track(libV, firstIdx >= 0 ? (uint32_t)sel : start, t);
  String dir = cat::dirPath(libV, t.dir);
  if (!dir.endsWith("/")) dir += "/";
  srcKind = SRC_FOLDER;                // 続きから再生は「そのフォルダ」として覚える(目録の並びは覚えない)
  srcPath = dir;
  bool cut = n < count;
  Serial.printf("目録から再生: %lu 曲のうち %lu 曲%s(%s)\n", (unsigned long)count, (unsigned long)n, cut ? "(入る分だけ)" : "",
                oneDir ? "1つのフォルダ" : "フォルダをまたぐ");
  setQueue(list, oneDir ? dir : String("/"), firstIdx);
  enterPlayer();
  if (cut) fkNotice(String(n) + "曲だけ入れました");
  return true;
}

// 「曲を選ぶ」から開く。artists なら アーティストの一覧、違えば 全部のアルバムの一覧
void libOpen(bool artists) {
  if (!libLoad()) {
    showToast("目録がありません(設定>情報で作る)");
    drawListAll();
    return;
  }
  libArtist = -1;
  libArtistCursor = libAlbumCursor = 0;
  fdVia = 0;                           // step161
  openList(artists ? L_ARTISTS : L_ALBUMS, 0, nullptr);
}

// アルバムの一覧の i 行目のアルバムの番号(「全部の曲を再生」の行は -1)
int libAlbumAt(int i) {
  if (libArtist < 0) return i;
  if (i == 0) return -1;
  cat::Artist ar;
  if (!cat::artist(libV, libArtist, ar)) return -1;
  return (int)ar.firstAlbum + i - 1;
}

// シリアルの lib: アーティストを 40 まで出す。libplay album 番号 [曲] / libplay artist 番号 で再生
void libSerial(char** w, int n) {
  if (!libLoad()) { Serial.println("[シリアル] 目録がありません"); return; }
  if (strcmp(w[0], "lib") == 0) {
    for (uint32_t i = 0; i < libV.nArtists && i < 40; i++) {
      cat::Artist ar;
      uint32_t f, c;
      cat::artist(libV, i, ar);
      libArtistRange(i, f, c);
      Serial.printf("  アーティスト %lu: [%s] アルバム %lu〜(%lu枚) 曲 %lu〜(%lu曲)\n", (unsigned long)i, ar.name, (unsigned long)ar.firstAlbum,
                    (unsigned long)ar.nAlbums, (unsigned long)f, (unsigned long)c);
    }
    libFree();
    return;
  }
  uint32_t k = n >= 3 ? (uint32_t)atoi(w[2]) : 0;
  bool ok = false;
  if (n >= 3 && strcmp(w[1], "album") == 0) {
    cat::Album al;
    if (cat::album(libV, k, al)) {
      Serial.printf("[シリアル] アルバム %lu [%s] を再生(%lu曲)\n", (unsigned long)k, al.name, (unsigned long)al.nTracks);
      ok = libPlay(al.firstTrack, al.nTracks, -1);
    }
  } else if (n >= 3 && strcmp(w[1], "artist") == 0) {
    uint32_t f, c;
    libArtistRange(k, f, c);
    Serial.printf("[シリアル] アーティスト %lu の全部の曲を再生(%lu曲)\n", (unsigned long)k, (unsigned long)c);
    ok = libPlay(f, c, -1);
  } else if (n >= 3 && strcmp(w[1], "track") == 0) {   // 目録の k 番目の曲を、そのアルバムの中で選んだことにする
    cat::Track t;
    cat::Album al;
    if (cat::track(libV, k, t) && cat::album(libV, t.album, al)) {
      Serial.printf("[シリアル] 曲 %lu [%s] をアルバム [%s] の中で再生\n", (unsigned long)k, t.title, al.name);
      ok = libPlay(al.firstTrack, al.nTracks, (int)k);
    }
  }
  if (!ok) { Serial.println("[シリアル] libplay album 番号 / libplay artist 番号 / libplay track 番号(番号は lib・cat で見る)"); libFree(); }
}

// ---------------- 曲を探す(step161) ----------------
// 目録の名前を全部そろえて(find.cpp)PSRAM に並べ、字を選ぶたびに頭から探す。索引は作らない(数千曲でも数十 ms)

void findFree() {
  PsVec<uint16_t>().swap(fdText);
  PsVec<uint32_t>().swap(fdOff);
  PsVec<uint32_t>().swap(fdHit);
  PsVec<uint16_t>().swap(fdCand);
  PsVec<uint8_t>().swap(fdSec);
  if (fdNext) { heap_caps_free(fdNext); fdNext = nullptr; }
  fdQn = 0;
  fdHitA = fdHitB = 0;
  fdVia = 0;
}

int findSongs() { return (int)fdHit.size() - fdHitA - fdHitB; }

String findText() {
  String s;
  char b[4];
  for (int i = 0; i < fdQn; i++) { fd::utf8(fdQ[i], b); s += b; }
  return s;
}

// k 番目(アーティスト → アルバム → 曲)の名前をそろえて buf へ(終わりに 0)。字の数(0 も入れる)を返す
int findFoldItem(uint32_t k, uint16_t* buf, int max) {
  int n = 0;
  if (k < libV.nArtists) {
    cat::Artist ar;
    if (cat::artist(libV, k, ar)) n = fd::fold(ar.name, buf, max - 1);
  } else if (k < libV.nArtists + libV.nAlbums) {
    cat::Album al;
    if (cat::album(libV, k - libV.nArtists, al)) n = fd::fold(al.name, buf, max - 1);
  } else {
    cat::Track t;
    cat::Album al;
    cat::Artist ar;
    if (cat::track(libV, k - libV.nArtists - libV.nAlbums, t)) {
      n = fd::fold(t.title, buf, max - 1);
      // 並べるときのアーティストと違うときだけ(コンピレーションなど)、曲のアーティストでも見つかるように
      if (n < max - 3 && cat::album(libV, t.album, al) && cat::artist(libV, al.artist, ar) && cat::compareNames(ar.name, t.artist) != 0) {
        buf[n++] = 1;
        n += fd::fold(t.artist, buf + n, max - 1 - n);
      }
    }
  }
  buf[n] = 0;
  return n + 1;
}

// 目録を読んだ後に 1回。メモリが足りなければ false
bool findBuild() {
  uint32_t t0 = millis(), items = libV.nArtists + libV.nAlbums + libV.nTracks, total = 0;
  uint16_t buf[200];
  for (uint32_t k = 0; k < items; k++) total += findFoldItem(k, buf, 200);
  size_t need = total * 2 + items * 8 + 8192 + 65536;
  if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < need + 200000 || heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM) < total * 2 + 4096) {
    Serial.printf("探す: メモリが足りません(要る %u、空き %u)\n", (unsigned)need, (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return false;
  }
  fdNext = (uint8_t*)heap_caps_calloc(1, 8192, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!fdNext) return false;
  fdText.reserve(total);
  fdOff.reserve(items);
  fdHit.reserve(items);
  for (uint32_t k = 0; k < items; k++) {
    int n = findFoldItem(k, buf, 200);
    fdOff.push_back(fdText.size());
    fdText.insert(fdText.end(), buf, buf + n);
  }
  Serial.printf("探す: 準備 %lu 件・%lu 字(%lu ms)\n", (unsigned long)items, (unsigned long)total, (unsigned long)(millis() - t0));
  return true;
}

void findAddCand(void*, uint16_t c, uint8_t sec) { fdCand.push_back(c); fdSec.push_back(sec); }

// 今の字(fdQ)で探し直す
void findSearch() {
  uint32_t t0 = millis();
  fdHit.clear();
  fdCand.clear();
  fdSec.clear();
  fdHitA = fdHitB = 0;
  if (!libOk || !fdNext) return;
  for (uint32_t k = 0; k < fdOff.size(); k++) {
    if (!fd::scan(fdText.data() + fdOff[k], fdQ, fdQn, fdNext)) continue;
    fdHit.push_back(k);
    if (k < libV.nArtists) fdHitA++;
    else if (k < libV.nArtists + libV.nAlbums) fdHitB++;
  }
  fd::order(fdNext, findAddCand, nullptr);
  Serial.printf("探す: 「%s」 アーティスト %d・アルバム %d・曲 %d、次の字 %u(%lu ms)\n", findText().c_str(), fdHitA, fdHitB, findSongs(),
                (unsigned)fdCand.size(), (unsigned long)(millis() - t0));
}

void findOpen() {
  if (!libLoad()) {
    showToast("目録がありません(設定>情報で作る)");
    drawListAll();
    return;
  }
  if (!findBuild()) {
    libFree();
    showToast("メモリが足りません");
    drawListAll();
    return;
  }
  findSearch();
  openList(L_FIND, 0, nullptr);
}

// ---- 字のマスの画面 ----
//   30〜 探している字、56〜 見つかった数と今の所、FIND_ROW_Y〜「見つかったものを見る」、その下がマス、一番下が F キーの段
const int FIND_ROW_Y = 72;
int findBig()  { return curStyle == STY_BIG ? 1 : 0; }
int findCols() { return findBig() ? 6 : 8; }
int findCw()   { return LIST_W / findCols(); }
int findCh()   { return findBig() ? 34 : 26; }
int findRowH() { return findBig() ? 30 : 24; }
int findGridY() { return FIND_ROW_Y + findRowH() + 3; }
int findRows() { return max(1, (fkBarY() - 2 - findGridY()) / findCh()); }
int findOff()  { return fdQn > 0 ? 1 : 0; }            // マスの前にある行(見つかったものを見る)の数
int findGridRows() { return ((int)fdCand.size() + findCols() - 1) / findCols(); }

// カーソルが見えるように listTop(マスの段)を合わせる。変わったら true
bool findFixTop() {
  int c = listCursor - findOff(), top = listTop;
  if (c >= 0) {
    int r = c / findCols();
    if (r < top) top = r;
    if (r >= top + findRows()) top = r - findRows() + 1;
  } else top = 0;
  top = constrain(top, 0, max(0, findGridRows() - findRows()));
  bool ch = top != listTop;
  listTop = top;
  return ch;
}

void findDrawInfo() {
  lcd.fillRect(0, 55, 240, FIND_ROW_Y - 56, COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_12);
  int c = listCursor - findOff(), right = 234;
  if (c >= 0 && c < (int)fdSec.size()) {
    const char* s = fd::SEC_NAMES[fdSec[c]];
    lcd.setTextDatum(middle_right);
    lcd.setTextColor(COL_LINK);
    lcd.drawString(s, right, 63);
    right -= lcd.textWidth(s) + 6;
  }
  String s = "曲" + String(findSongs()) + " アルバム" + fdHitB;
  if (fdQn > 0) s += " アーティスト" + String(fdHitA);
  lcd.setTextDatum(middle_left);
  lcd.setTextColor(COL_LABEL);
  lcd.setClipRect(0, 55, right, 17);
  lcd.drawString(s, 6, 63);
  lcd.clearClipRect();
}

// i = 0 番の行(字があるとき)か、マス。見えていなければ描かない
void findDrawCell(int i) {
  bool sel = i == listCursor;
  gx = &lcd;
  if (i < findOff()) {
    int h = findRowH();
    paintRowBg(0, FIND_ROW_Y, LIST_W, h, sel ? 1 : 0);
    uint16_t bg = sel ? COL_SEL : COL_BG;
    drawIconT(IC_FIND, 8, FIND_ROW_Y + (h - 16) / 2, onBg(COL_ACT, bg));
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextDatum(middle_left);
    lcd.setTextColor(onBg(COL_ACT, bg));
    lcd.drawString("見つかった " + String((int)fdHit.size()) + "件を見る", 30, FIND_ROW_Y + h / 2);
    return;
  }
  int c = i - findOff();
  if (c < 0 || c >= (int)fdCand.size()) return;
  int r = c / findCols() - listTop;
  if (r < 0 || r >= findRows()) return;
  int x = c % findCols() * findCw(), y = findGridY() + r * findCh();
  uint16_t bg = sel ? COL_SEL : COL_BG;
  lcd.fillRect(x, y, findCw(), findCh(), COL_BG);
  if (sel) lcd.fillRoundRect(x + 1, y + 1, findCw() - 2, findCh() - 2, 4, COL_SEL);
  else lcd.drawRoundRect(x + 1, y + 1, findCw() - 2, findCh() - 2, 4, COL_BARBG);
  char b[4];
  fd::utf8(fdCand[c], b);
  lcd.setFont(listFont());
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(onBg(fd::group(fdSec[c]) == 1 ? COL_LINK : COL_TEXT, bg));   // かなだけ色を変えて、境を分かりやすく
  lcd.drawString(glyphFix(b), x + findCw() / 2, y + findCh() / 2);
}

void findDrawGrid() {
  int y = findGridY();
  lcd.fillRect(0, y, 240, fkBarY() - y, COL_BG);
  for (int k = 0; k < findRows() * findCols(); k++) findDrawCell(findOff() + listTop * findCols() + k);
  int n = findGridRows(), h = findRows() * findCh();
  if (n > findRows()) {                // 右端の、今の位置
    int th = max(h * findRows() / n, 8);
    lcd.fillRect(LIST_W + 2, y, 4, h, COL_BARBG);
    lcd.fillRect(LIST_W + 2, y + (h - th) * listTop / (n - findRows()), 4, th, COL_LABEL);
  }
}

void findDraw() {
  findFixTop();
  lcd.fillRect(0, 29, 240, 26, COL_BG);
  lcd.drawRoundRect(3, 30, 234, 24, 4, COL_LINK);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_left);
  if (fdQn > 0) {
    String s = glyphFix(findText().c_str());
    int w = lcd.textWidth(s), x = min(10, 224 - w);   // 長ければ終わりの方を見せる
    lcd.setClipRect(6, 32, 228, 20);
    lcd.setTextColor(COL_TEXT);
    lcd.drawString(s, x, 42);
    lcd.fillRect(x + w + 2, 34, 2, 16, COL_LINK);
    lcd.clearClipRect();
  } else {
    lcd.setTextColor(COL_LABEL);
    lcd.drawString("名前の中の字を選んでください", 9, 42);
  }
  findDrawInfo();
  lcd.fillRect(0, FIND_ROW_Y, 240, findRowH() + 3, COL_BG);
  if (fdQn > 0) findDrawCell(0);
  else {
    lcd.setFont(&fonts::lgfxJapanGothic_12);
    lcd.setTextDatum(middle_left);
    lcd.setTextColor(COL_LABEL);
    lcd.drawString("ひらがなはカタカナ、漢字は音読みの順", 6, FIND_ROW_Y + findRowH() / 2);
  }
  findDrawGrid();
}

void findDrawFkBar() {
  int by = fkBarY(), bh = fkBarH();
  gx = &lcd;
  lcd.fillRect(0, by, 240, bh, COL_BG);
  const char* names[3] = { "英数", "かな", "漢字" };
  for (int k = 0; k < 3; k++) {
    int x = k * FK_CELL_W;
    uint16_t bg = paintKey(x, by, FK_CELL_W, bh, false);
    int tx = x + (curStyle == STY_CYBER || curStyle == STY_GLASS ? 7 : 4);
    lcd.setFont(&fonts::Font2);
    lcd.setTextDatum(middle_left);
    lcd.setTextColor(onBg(curStyle == STY_CYBER ? COL_ACC : COL_LINK, bg));
    String fk = "F" + String(k + 1);
    lcd.drawString(fk, tx, by + bh / 2);
    int nx = tx + lcd.textWidth(fk) + 3;
    lcd.setFont(curStyle == STY_BIG ? &fonts::lgfxJapanGothic_16 : &fonts::lgfxJapanGothic_12);
    bool any = false;
    for (uint8_t s : fdSec) if (fd::group(s) == k) { any = true; break; }
    lcd.setTextColor(onBg(any ? COL_TEXT : COL_LABEL, bg));   // その種類の字が無ければ薄く
    lcd.drawString(names[k], nx, by + bh / 2);
  }
}

void findGo(int to) {
  int old = listCursor;
  if (to == old) return;
  listCursor = to;
  if (findFixTop()) { findDrawGrid(); if (findOff()) findDrawCell(0); }
  else { findDrawCell(old); findDrawCell(to); }
  findDrawInfo();
}

// dx = 左右 1つ(端では次の段へ、全部の終わりでは頭へ)、dy = 上下(段の数)
void findMove(int dx, int dy) {
  int n = listCount(), off = findOff(), cols = findCols(), m = (int)fdCand.size();
  if (n == 0) return;
  if (dx != 0) { findGo((listCursor + dx + n) % n); return; }
  int c = listCursor - off;
  if (m == 0) return;
  if (c < 0) { findGo(dy > 0 ? off : n - 1); return; }   // 一番上の行から
  int rows = findGridRows(), r = c / cols, r2 = r + dy;
  if (abs(dy) > 1) r2 = constrain(r2, 0, rows - 1);       // 速く動いているときは端で止まる
  if (r2 < 0) { if (off) { findGo(0); return; } r2 = rows - 1; }
  if (r2 >= rows) { if (off) { findGo(0); return; } r2 = 0; }
  findGo(off + min(r2 * cols + c % cols, m - 1));
}

// F1〜F3: その種類の頭へ。もうその種類にいれば、次の分け方の頭へ(最後まで行ったら頭へ)
void findJump(int g) {
  int m = (int)fdCand.size(), off = findOff(), c = listCursor - off, first = -1;
  for (int k = 0; k < m && first < 0; k++) if (fd::group(fdSec[k]) == g) first = k;
  if (first < 0) { fkNotice("その種類の字はありません"); return; }
  int to = first;
  if (c >= 0 && fd::group(fdSec[c]) == g)
    for (int k = c + 1; k < m && fd::group(fdSec[k]) == g; k++) if (fdSec[k] != fdSec[c]) { to = k; break; }
  Serial.printf("探す: F%d → %s\n", g + 1, fd::SEC_NAMES[fdSec[to]]);
  findGo(off + to);
}

void findSelect(int i) {
  if (i < findOff()) { openList(L_FOUND, 0, nullptr); return; }
  int c = i - findOff();
  if (c < 0 || c >= (int)fdCand.size()) return;
  if (fdQn >= FIND_Q_MAX) { fkNotice("字はここまでです"); return; }
  fdQ[fdQn++] = fdCand[c];
  findSearch();
  listCursor = 0;                      // 「見つかったものを見る」に置く
  listTop = 0;
  findDraw();
  findDrawFkBar();
}

void findBack() {
  if (fdQn == 0) {
    libFree();
    openList(L_SONGS, SONGS_FIND, nullptr);
    return;
  }
  uint16_t was = fdQ[--fdQn];
  findSearch();
  listCursor = 0;
  listTop = 0;
  for (size_t k = 0; k < fdCand.size(); k++) if (fdCand[k] == was) { listCursor = findOff() + (int)k; break; }   // 消した字の所へ
  findDraw();
  findDrawFkBar();
}

// ---- 見つかったもの ----
// 行 → fdHit の番号(「見つかった曲を全部再生」の行は -1)
int foundHit(int i) {
  int h = fdHitA + fdHitB;
  if (findSongs() > 1) {
    if (i == h) return -1;
    if (i > h) return i - 1;
  }
  return i;
}
// 行 → 目録の曲の番号(曲の行でなければ -1)
int foundTrack(int i) {
  int k = foundHit(i);
  if (k < fdHitA + fdHitB || k >= (int)fdHit.size()) return -1;
  return (int)(fdHit[k] - libV.nArtists - libV.nAlbums);
}

void findRowText(int i, String& s, uint16_t& col) {
  int k = foundHit(i);
  if (k < 0) { s = "見つかった曲を全部再生"; rowTag = String(findSongs()) + "曲"; rowIcon = IC_PLAY; col = COL_ACT; return; }
  if (!libOk || k >= (int)fdHit.size()) return;
  cat::Artist ar;
  cat::Album al;
  if (k < fdHitA) {
    if (!cat::artist(libV, fdHit[k], ar)) return;
    s = glyphFix(ar.name);
    rowTag = String((int)ar.nAlbums) + "枚";
    rowIcon = IC_FOLDER;
    col = COL_LINK;
  } else if (k < fdHitA + fdHitB) {
    if (!cat::album(libV, fdHit[k] - libV.nArtists, al)) return;
    s = glyphFix(al.name);
    rowTag = String((int)al.nTracks) + "曲";
    rowIcon = IC_QUEUE;
    col = COL_LINK;
  } else {
    int id = foundTrack(i);
    cat::Track t;
    if (id < 0 || !cat::track(libV, id, t)) return;
    s = glyphFix(t.title);
    if (t.artist[0]) s += " / " + glyphFix(t.artist);
    rowIcon = IC_NOTE;
    if (nowPlayingPath() == libTrackPath(id)) { rowIcon = IC_PLAY; col = COL_OK; }
  }
}

// 見つかった曲を並べて再生する。k = fdHit の番号(-1 なら頭から)
bool foundPlay(int k) {
  int h = fdHitA + fdHitB, n = findSongs(), sel = k < 0 ? 0 : k - h;
  if (n <= 0 || sel < 0 || sel >= n || songCounting) return false;
  int from = sel < FIND_PLAY_MAX ? 0 : sel;             // 選んだ曲が入らないときは、その曲から
  int cnt = min(n - from, FIND_PLAY_MAX);
  String want;
  PsVec<char> o;
  const char* head = "#EXTM3U\n";
  o.insert(o.end(), head, head + strlen(head));
  for (int i = 0; i < cnt; i++) {
    String p = libTrackPath(fdHit[h + from + i] - libV.nArtists - libV.nAlbums);
    if (from + i == sel) want = p;
    o.insert(o.end(), p.c_str(), p.c_str() + p.length());
    o.push_back('\n');
  }
  if (!favSdLock()) return false;
  if (!SD.exists("/.player")) SD.mkdir("/.player");
  File f = histOpen(FIND_LIST, FILE_WRITE);
  bool ok = f && f.write((const uint8_t*)o.data(), o.size()) == o.size();
  if (f) f.close();
  NameList list;
  bool cut = false;
  if (ok) loadM3u(FIND_LIST, list, cut);
  favSdUnlock();
  if (!ok || list.size() == 0) { Serial.println("探す: 一覧を書けませんでした"); return false; }
  int idx = -1;
  for (int i = 0; i < list.size() && idx < 0; i++) if (want == String("/") + list.name(i)) idx = i;
  if (k >= 0 && idx < 0) return false;                  // 場所の名前が長すぎて読めないなど
  Serial.printf("探す: 見つかった %d 曲のうち %d 曲を並べて %d 番目から: %s\n", n, list.size(), idx + 1, want.c_str());
  int put = list.size();
  srcKind = SRC_M3U;
  srcPath = FIND_LIST;
  setQueue(list, "/", k < 0 ? -1 : idx);
  enterPlayer();
  if (put < n) fkNotice(String(put) + "曲だけ入れました");
  return true;
}

void foundSelect(int i) {
  int k = foundHit(i);
  if (k >= (int)fdHit.size()) return;
  fdCursor = i;
  if (k >= 0 && k < fdHitA) {          // アーティスト → そのアルバムの一覧
    libArtist = (int)fdHit[k];
    libArtistCursor = libArtist;
    fdVia = 1;
    openList(L_ALBUMS, 0, nullptr);
  } else if (k >= 0 && k < fdHitA + fdHitB) {
    libAlbum = (int)(fdHit[k] - libV.nArtists);
    fdVia = 2;
    openList(L_TRACKS, 0, nullptr);
  } else if (!foundPlay(k)) {
    showToast("再生できません");
    drawListAll();
  }
}

// シリアル find 文字: 画面を使わずに探して、頭の 20 件と次の字を出す
void findSerial(const char* q) {
  if (screen == SCR_LIST && libOk) { Serial.println("[シリアル] 目録の一覧を開いている間は使えません"); return; }
  if (!libLoad() || !findBuild()) { Serial.println("[シリアル] 目録がありません"); libFree(); return; }
  fdQn = fd::fold(q, fdQ, FIND_Q_MAX);
  findSearch();
  for (int k = 0; k < (int)fdHit.size() && k < 20; k++) {
    uint32_t v = fdHit[k];
    cat::Artist ar;
    cat::Album al;
    cat::Track t;
    if (k < fdHitA) { cat::artist(libV, v, ar); Serial.printf("  アーティスト %s\n", ar.name); }
    else if (k < fdHitA + fdHitB) { cat::album(libV, v - libV.nArtists, al); Serial.printf("  アルバム %s\n", al.name); }
    else { cat::track(libV, v - libV.nArtists - libV.nAlbums, t); Serial.printf("  曲 %s / %s\n", t.title, t.artist); }
  }
  String s;
  char b[4];
  for (size_t k = 0; k < fdCand.size() && k < 60; k++) { fd::utf8(fdCand[k], b); s += b; }
  Serial.printf("  次の字: %s\n", s.c_str());
  libFree();
}

// ---------------- ジャケットから選ぶ(step163) ----------------
// 目録のアルバムを、小さくした絵のマスで出す。絵は SD に残し(jacket.h)、見える所と上下 1段だけをメモリに読む

int jktRows() { return max(1, (LCD_H - JKT_Y0 - 50) / JKT_CELL); }   // 240 なら 2段、320 なら 3段
int jktInfoY() { return JKT_Y0 + jktRows() * JKT_CELL; }
int jktGridRows() { return (listCount() + JKT_COLS - 1) / JKT_COLS; }

void jktFree() {
  if (jktPx) { heap_caps_free(jktPx); jktPx = nullptr; }
  jktSlots = 0;
  PsVec<int32_t>().swap(jktOf);
  jktMade = 0;
  jktGen++;                            // 縮めている途中の絵は、SD に書くだけにする
}

// ---- SD に残した絵 ----
void jktWipe(const char* why) {
  SD.remove(JKT_IDX);
  SD.remove(JKT_PIX);
  jktEnt.clear();
  std::fill(jktOf.begin(), jktOf.end(), -1);   // 一覧を開いている間に目録を直し終えたとき
  jktMade = 0;
  jktIdxOk = true;
  Serial.printf("ジャケット: 残した絵を消しました(%s)\n", why);
}

// jacket.idx を読む(一度だけ)。読めないとき false(後でやり直す)
bool jktLoadIdx() {
  if (jktIdxOk) return true;
  jktEnt.clear();
  if (!SD.exists(JKT_IDX)) { jktIdxOk = true; return true; }
  File f = histOpen(JKT_IDX, FILE_READ);
  if (!f) return false;
  uint32_t size = f.size(), n = size >= jkt::HEAD_BYTES ? (size - jkt::HEAD_BYTES) / sizeof(jkt::Ent) : 0;
  uint8_t h[jkt::HEAD_BYTES];
  uint32_t side = 0;
  bool ok = n < 65000 && f.read(h, sizeof(h)) == sizeof(h) && !memcmp(h, jkt::MAGIC, 8);
  if (ok) { memcpy(&side, h + 8, 4); ok = side == (uint32_t)jkt::SIZE; }
  if (ok && n) {
    jktEnt.resize(n);
    ok = f.read((uint8_t*)jktEnt.data(), n * sizeof(jkt::Ent)) == n * sizeof(jkt::Ent);
  }
  f.close();
  if (!ok) { jktWipe("形がちがう"); return true; }
  jktIdxOk = true;
  return true;
}

// path の at から n バイトを書く(無ければ作る)
bool jktWriteAt(const char* path, uint32_t at, const void* d, uint32_t n) {
  if (!SD.exists(path)) { File c = histOpen(path, FILE_WRITE); if (!c) return false; c.close(); }
  File f = histOpen(path, "r+");
  if (!f) return false;
  bool ok = f.seek(at) && f.write((const uint8_t*)d, n) == n;
  f.close();
  return ok;
}

// 1枚分を残す。px が無ければ「絵は無い」。jktEnt の番号を返す(書けなければ -1)。絵を先に、印を後に書く(途中で切れても作り直しになるだけ)
int jktPut(uint64_t key, uint32_t sig, const uint8_t* px) {
  if (!jktLoadIdx()) return -1;
  int at = -1;
  uint32_t next = 0;
  for (size_t i = 0; i < jktEnt.size(); i++) {
    if (jktEnt[i].key == key) at = (int)i;
    if (jktEnt[i].slot != jkt::NO_ART && jktEnt[i].slot >= next) next = jktEnt[i].slot + 1;
  }
  jkt::Ent e = { key, sig, jkt::NO_ART };
  if (px) {
    e.slot = at >= 0 && jktEnt[at].slot != jkt::NO_ART ? jktEnt[at].slot : next;
    if (!jktWriteAt(JKT_PIX, e.slot * jkt::PX_BYTES, px, jkt::PX_BYTES)) return -1;
    jktRoom();
  }
  if (jktEnt.empty()) {
    uint8_t h[jkt::HEAD_BYTES] = { 0 };
    uint32_t side = jkt::SIZE;
    memcpy(h, jkt::MAGIC, 8);
    memcpy(h + 8, &side, 4);
    if (!jktWriteAt(JKT_IDX, 0, h, sizeof(h))) return -1;
  }
  int to = at >= 0 ? at : (int)jktEnt.size();
  if (!jktWriteAt(JKT_IDX, jkt::HEAD_BYTES + to * sizeof(jkt::Ent), &e, sizeof(e))) return -1;
  if (at >= 0) jktEnt[at] = e; else jktEnt.push_back(e);
  return to;
}

// 目録を書き終えた: 変えた曲のアルバムの絵を作り直しにする
void jktCatDone() {
  if (catWasFresh) {
    if (SD.exists(JKT_IDX) || SD.exists(JKT_PIX)) jktWipe("目録を全部読み直した");
  } else if (!jktRedo.empty() && jktLoadIdx()) {
    int c = 0;
    for (size_t i = 0; i < jktEnt.size(); i++) {
      if (!jktEnt[i].sig || std::find(jktRedo.begin(), jktRedo.end(), jktEnt[i].key) == jktRedo.end()) continue;
      jktEnt[i].sig = 0;
      if (jktWriteAt(JKT_IDX, jkt::HEAD_BYTES + i * sizeof(jkt::Ent), &jktEnt[i], sizeof(jkt::Ent))) c++;
    }
    Serial.printf("ジャケット: タグを変えたアルバム %d 枚の絵を作り直します\n", c);
  }
  PsVec<uint64_t>().swap(jktRedo);
}

// アルバム a の印
bool jktIds(int a, uint64_t* key, uint32_t* sig) {
  cat::Album al;
  cat::Artist ar;
  cat::Track t;
  if (!libOk || !cat::album(libV, a, al) || !cat::artist(libV, al.artist, ar) || !cat::track(libV, al.firstTrack, t)) return false;
  *key = jkt::key(ar.name, al.name);
  *sig = jkt::sig(libTrackPath(al.firstTrack).c_str(), t.size);
  return true;
}

// アルバムごとに、残した絵があるかを調べる
void jktMap() {
  uint32_t t0 = millis();
  jktOf.assign(libV.nAlbums, -1);
  jktMade = 0;
  int art = 0;
  for (int a = 0; a < (int)libV.nAlbums; a++) {
    uint64_t k;
    uint32_t s;
    if (!jktIds(a, &k, &s)) continue;
    for (size_t i = 0; i < jktEnt.size(); i++) {
      if (jktEnt[i].key != k) continue;
      if (jktEnt[i].sig == s) { jktOf[a] = (int)i; jktMade++; if (jktEnt[i].slot != jkt::NO_ART) art++; }
      break;
    }
  }
  Serial.printf("ジャケット: アルバム %lu 枚。絵あり %d・なし %d・これから作る %d(%lu ms)\n", (unsigned long)libV.nAlbums, art, jktMade - art,
                (int)libV.nAlbums - jktMade, (unsigned long)(millis() - t0));
}

// 今の曲のアルバム(無ければ -1)
int jktNowAlbum() {
  String now = nowPlayingPath();
  int sl = now.lastIndexOf('/');
  if (!libOk || sl < 0) return -1;
  const char* name = now.c_str() + sl + 1;
  cat::Track t;
  for (uint32_t i = 0; i < libV.nTracks; i++)
    if (cat::track(libV, i, t) && !strcmp(t.name, name) && libTrackPath(i) == now) return (int)t.album;
  return -1;
}

void jktOpen() {
  if (!libLoad()) {
    showToast("目録がありません(設定>情報で作る)");
    drawListAll();
    return;
  }
  for (jktSlots = JKT_SLOTS_MAX; jktSlots >= JKT_SLOTS_MIN && !jktPx; ) {
    jktPx = (uint8_t*)heap_caps_malloc(jktSlots * jkt::PX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!jktPx) jktSlots -= 5;
  }
  if (!jktPx) {
    libFree();
    showToast("メモリが足りません");
    drawListAll();
    return;
  }
  for (int i = 0; i < JKT_SLOTS_MAX; i++) jktSlot[i] = { -1, 0 };
  if (!jktLoadIdx()) Serial.println("ジャケット: jacket.idx を開けません");
  if (jktEnt.size() > 2 * libV.nAlbums + 64 && !jktJob.state) jktWipe("もう無いアルバムが多い");
  jktMap();
  jktStop = !jktIdxOk;
  jktPre = jktLate = false;
  jktTop = 0;
  jktPlayIdx = curIdx;
  jktPlayAl = jktNowAlbum();
  openList(L_JACKET, max(jktPlayAl, 0), nullptr);
}

// ---- メモリに読む ----
uint8_t* jktGet(int a) {
  for (int i = 0; i < jktSlots; i++) if (jktSlot[i].album == a) { jktSlot[i].use = ++jktUse; return jktPx + i * jkt::PX_BYTES; }
  return nullptr;
}
int jktFreeSlot() {                    // 一番使っていない所
  int k = 0;
  for (int i = 1; i < jktSlots; i++) if (jktSlot[i].use < jktSlot[k].use) k = i;
  return k;
}
void jktDrop(int a) {
  for (int i = 0; i < jktSlots; i++) if (jktSlot[i].album == a) jktSlot[i] = { -1, 0 };
}

// アルバム from〜to−1 の絵を読む(もうある分は読まない)。ファイルを開けなければ false
bool jktLoad(int from, int to) {
  from = max(from, 0);
  to = min(to, (int)jktOf.size());
  if (!jktPx) return true;
  File f;
  for (int a = from; a < to; a++) {
    if (jktOf[a] < 0) continue;
    uint32_t slot = jktEnt[jktOf[a]].slot;
    if (slot == jkt::NO_ART || jktGet(a)) continue;
    if (!f) { f = histOpen(JKT_PIX, FILE_READ); if (!f) return false; }
    int k = jktFreeSlot();
    jktSlot[k] = { -1, 0 };
    if (!f.seek(slot * jkt::PX_BYTES) || f.read(jktPx + k * jkt::PX_BYTES, jkt::PX_BYTES) != jkt::PX_BYTES) {
      jktOf[a] = -1;                   // 読めない: 作り直す
      jktMade--;
      continue;
    }
    jktSlot[k] = { a, ++jktUse };
  }
  if (f) f.close();
  return true;
}
bool jktLoadVisible() {
  int a = listTop * JKT_COLS;
  return jktLoad(a, a + jktRows() * JKT_COLS);
}

// ---- 画面 ----
bool jktFixTop() {
  int r = listCursor / JKT_COLS, top = listTop;
  if (r < top) top = r;
  if (r >= top + jktRows()) top = r - jktRows() + 1;
  top = constrain(top, 0, max(0, jktGridRows() - jktRows()));
  bool ch = top != listTop;
  listTop = top;
  return ch;
}

// 絵の無いアルバム: 名前から決めた色の板に、名前を 4行まで
void jktDrawPlate(int a, int x, int y) {
  cat::Album al;
  cat::Artist ar;
  if (!cat::album(libV, a, al) || !cat::artist(libV, al.artist, ar)) return;
  static const uint8_t C[8][3] = { { 38, 70, 110 }, { 95, 45, 70 }, { 40, 85, 65 }, { 100, 65, 30 }, { 70, 50, 110 }, { 30, 85, 95 }, { 85, 80, 35 }, { 75, 75, 80 } };
  const uint8_t* c = C[jkt::key(ar.name, al.name) >> 13 & 7];
  lcd.fillRect(x, y, jkt::SIZE, jkt::SIZE, lcd.color565(c[0], c[1], c[2]));
  lcd.setFont(&fonts::lgfxJapanGothic_12);
  lcd.setTextDatum(top_left);
  lcd.setTextColor(TFT_WHITE);
  String s = glyphFix(al.name);
  for (int k = 0; k < 4 && s.length(); k++) {
    int n = k == 3 ? (int)s.length() : fitBytes(s, jkt::SIZE - 8);
    if (n <= 0) break;
    lcd.drawString(k == 3 ? fitEllipsis(s, jkt::SIZE - 8) : s.substring(0, n), x + 4, y + 5 + k * 16);
    s = s.substring(n);
    s.trim();
  }
}

void jktDrawCell(int a) {
  if (!libOk || a < 0 || a >= listCount()) return;
  int r = a / JKT_COLS - listTop;
  if (r < 0 || r >= jktRows()) return;
  int x = a % JKT_COLS * JKT_CELL, y = JKT_Y0 + r * JKT_CELL;
  uint16_t fc = a == listCursor ? COL_LINK : COL_BG;
  for (int k = 0; k < 3; k++) lcd.drawRect(x + k, y + k, JKT_CELL - 2 * k, JKT_CELL - 2 * k, fc);
  uint8_t* px = jktGet(a);
  if (px) lcd.pushImage(x + 3, y + 3, jkt::SIZE, jkt::SIZE, (const lgfx::swap565_t*)px);
  else jktDrawPlate(a, x + 3, y + 3);
  if (a == jktPlayAl) {                // 今の曲のアルバム
    lcd.fillRect(x + 55, y + 55, 20, 20, TFT_BLACK);
    lcd.drawBitmap(x + 57, y + 57, ICON_BITS[IC_PLAY], 16, 16, TFT_GREEN);
  }
}

void jktDrawProgress() {
  int y = jktInfoY() + 40, n = listCount();
  lcd.fillRect(0, y, 240, LCD_H - y, COL_BG);
  if (jktMade >= n) return;
  lcd.setFont(&fonts::lgfxJapanGothic_12);
  lcd.setTextDatum(top_left);
  lcd.setTextColor(COL_LABEL);
  lcd.drawString(jktStop ? String("絵を SD に書けません") : "絵を準備しています " + String(jktMade) + " / " + n, 6, y);
}

void jktDrawInfo() {
  int y = jktInfoY();
  lcd.fillRect(0, y, 240, LCD_H - y, COL_BG);
  cat::Album al;
  cat::Artist ar;
  if (!libOk || !cat::album(libV, listCursor, al) || !cat::artist(libV, al.artist, ar)) return;
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(top_left);
  lcd.setTextColor(COL_TEXT);
  lcd.drawString(fitEllipsis(glyphFix(al.name), 228), 6, y + 3);
  lcd.setFont(&fonts::lgfxJapanGothic_12);
  String pos = String(listCursor + 1) + "/" + listCount();
  int w = lcd.textWidth(pos);
  lcd.setTextColor(COL_LABEL);
  lcd.drawString(pos, 234 - w, y + 23);
  String tail = " " + String((int)al.nTracks) + "曲";
  lcd.setTextColor(COL_LINK);
  lcd.drawString(fitEllipsis(glyphFix(ar.name), 218 - w - lcd.textWidth(tail)) + tail, 6, y + 23);
  jktDrawProgress();
}

void jktDrawGrid() {
  gx = &lcd;
  jktLate = !jktLoadVisible();
  jktPre = false;
  int n = listCount(), first = listTop * JKT_COLS, h = jktRows() * JKT_CELL, gr = jktGridRows();
  for (int k = 0; k < jktRows() * JKT_COLS; k++) {
    if (first + k < n) jktDrawCell(first + k);
    else lcd.fillRect(k % JKT_COLS * JKT_CELL, JKT_Y0 + k / JKT_COLS * JKT_CELL, JKT_CELL, JKT_CELL, COL_BG);
  }
  lcd.fillRect(LIST_W, JKT_Y0, 240 - LIST_W, h, COL_BG);
  if (gr > jktRows()) {
    int th = max(h * jktRows() / gr, 8);
    lcd.fillRect(LIST_W + 2, JKT_Y0, 4, h, COL_BARBG);
    lcd.fillRect(LIST_W + 2, JKT_Y0 + (h - th) * listTop / (gr - jktRows()), 4, th, COL_LABEL);
  }
}

void jktDraw() {
  jktFixTop();
  jktDrawGrid();
  jktDrawInfo();
}

void jktMove(int dx, int dy) {
  int n = listCount(), old = listCursor, rows = jktGridRows(), to;
  if (n == 0) return;
  if (dx != 0) to = (old + dx + n) % n;
  else {
    int r = old / JKT_COLS + dy;
    if (abs(dy) > 1) r = constrain(r, 0, rows - 1);   // 速く動いているときは端で止まる
    r = (r + rows) % rows;
    to = min(r * JKT_COLS + old % JKT_COLS, n - 1);
  }
  if (to == old) return;
  listCursor = to;
  if (jktFixTop()) jktDrawGrid();
  else { jktDrawCell(old); jktDrawCell(to); }
  jktDrawInfo();
}

// ---- 絵を作る ----
// SD を使ってよいか(音のバッファが 3/4 たまっている、または鳴らしていない)
bool jktRoomy() { return paused || noPlayable || xStreamBufferBytesAvailable(audioBuf) >= audioBufBytes / 4 * 3; }
void jktRoom() { for (uint32_t t0 = millis(); !jktRoomy() && millis() - t0 < 500; ) vTaskDelay(pdMS_TO_TICKS(10)); }   // 書く前に少し待つ

// 元の絵を読むのをやめるか(ボタン・シリアル)。押したボタンは、次の loop がふつうに読む
bool jktQuit() {
  if (jktAbort) return true;
  const uint16_t MASK = 0x003F | (7 << EXP_F1) | (1 << EXP_UP) | (1 << EXP_DOWN);
  expanderRead();
  if ((expIn & MASK) != MASK || digitalRead(BTN_MENU) == LOW || digitalRead(POWER_BTN) == HIGH || Serial.available()) jktAbort = jktBtn = true;
  // 音を優先: バッファ(64KB = 約0.4秒)が減っていたら、たまるまで SD を使わない。2秒待ってもたまらなければ、後でやり直す
  for (uint32_t t0 = millis(); !jktAbort && !jktRoomy(); ) {
    vTaskDelay(pdMS_TO_TICKS(10));
    expanderRead();
    if ((expIn & MASK) != MASK || digitalRead(BTN_MENU) == LOW || digitalRead(POWER_BTN) == HIGH || Serial.available() || millis() - t0 > 2000) jktAbort = jktBtn = true;
  }
  return jktAbort;
}

// アルバムの元の絵を PSRAM に読む(使ったら heap_caps_free)。jktAbort なら途中でやめた
uint8_t* jktFind(int a, uint32_t* n) {
  cat::Album al;
  if (!cat::album(libV, a, al)) return nullptr;
  int idx = curIdx;
  for (uint32_t k = 0; k < al.nTracks && k < 3; k++) {
    String song = libTrackPath(al.firstTrack + k);
    if (jktQuit()) return nullptr;
    uint8_t* d = artFromSong(song, idx, n);   // 今は開けない(ほかで 2個使っている)なら jktAbort になり、後でやり直す
    if (d || jktAbort) return d;
    if (k) continue;
    // 画像はフォルダを 1回だけ見て探す(名前ごとに SD.exists をすると、そのたびにフォルダを頭からたどるので音が途切れる)
    int sl = song.lastIndexOf('/'), dot = song.lastIndexOf('.');
    String dir = song.substring(0, sl + 1), stem = song.substring(sl + 1, dot > sl ? dot : song.length());
    const String names[] = { stem + ".jpg", stem + ".jpeg", stem + ".png", "cover.jpg", "cover.png", "folder.jpg", "folder.png",
                             "front.jpg", "front.png", "albumart.jpg", "albumart.png" };
    const int N = sizeof(names) / sizeof(names[0]);
    int hit = N;
    String hitName;
    File fd = SD.open(sl > 0 ? song.substring(0, sl) : String("/"));
    if (!fd) { jktAbort = true; return nullptr; }
    for (int c = 0; ; c++) {
      if (c % 8 == 7 && jktQuit()) break;
      bool isDir = false;
      String e = fd.getNextFileName(&isDir);
      if (e.length() == 0) break;
      if (isDir) continue;
      const char* base = e.c_str() + e.lastIndexOf('/') + 1;
      for (int i = 0; i < hit; i++) if (!strcasecmp(base, names[i].c_str())) { hit = i; hitName = base; }
    }
    fd.close();
    if (jktAbort) return nullptr;
    if (hit < N) {
      String p = dir + hitName;
      if (jktQuit()) return nullptr;
      File c = SD.open(p);
      if (!c) { jktAbort = true; return nullptr; }
      uint32_t sz = c.size();
      c.close();
      if (artRead(p, 0, sz, &d, idx)) { *n = sz; return d; }
      if (jktAbort) return nullptr;
    }
  }
  return nullptr;
}

// 2倍の大きさに縮めて描き、4点の平均で小さくする(点を間引くだけより、細かい絵がきれい)
bool jktShrink() {
  LGFX_Sprite* s = new LGFX_Sprite(&lcd);
  s->setPsram(true);
  s->setColorDepth(16);
  bool ok = s->createSprite(jkt::SIZE * 2, jkt::SIZE * 2) != nullptr;
  if (ok) {
    s->fillSprite(TFT_BLACK);
    ok = artDrawTo(s, jktJob.data, jktJob.n, jkt::SIZE * 2);
    if (ok) jkt::half((const uint16_t*)s->getBuffer(), (uint16_t*)jktJob.px);
    s->deleteSprite();
  }
  delete s;
  return ok;
}
void jktTask(void*) {
  uint32_t t0 = millis();
  bool ok = jktShrink();
  jktJob.ms = millis() - t0;
  jktJob.stack = uxTaskGetStackHighWaterMark(NULL);
  jktJob.state = ok ? 2 : 3;
  vTaskDelete(NULL);
}

void jktFail(int a, const char* why) {
  Serial.printf("ジャケット: %d 枚目は今回はあきらめます(%s)\n", a + 1, why);
  if (a >= 0 && a < (int)jktOf.size() && jktOf[a] == -1) { jktOf[a] = -2; jktMade++; }
}

// 決まった(絵あり・なし)アルバムを画面に出す
void jktSettle(int a, int ent, const uint8_t* px) {
  if (jktOf[a] == -1) jktMade++;
  jktOf[a] = ent;
  jktDrop(a);
  int first = listTop * JKT_COLS;
  bool here = screen == SCR_LIST && listKind == L_JACKET;
  if (px && here && a >= first && a < first + jktRows() * JKT_COLS) {
    int k = jktFreeSlot();
    memcpy(jktPx + k * jkt::PX_BYTES, px, jkt::PX_BYTES);
    jktSlot[k] = { a, ++jktUse };
  }
  if (!here || pdKey >= 0) return;
  gx = &lcd;
  jktDrawCell(a);
  jktDrawProgress();
}

void jktFinishJob() {
  bool ok = jktJob.state == 2;
  heap_caps_free(jktJob.data);
  jktJob.data = nullptr;
  jktRoom();
  int ent = jktPut(jktJob.key, jktJob.sig, ok ? jktJob.px : nullptr);
  Serial.printf("ジャケット: %d 枚目 %s 縮める %lums スタック残り %lu%s\n", jktJob.album + 1, ok ? "OK" : "出せない絵(板にします)", (unsigned long)jktJob.ms,
                (unsigned long)jktJob.stack, ent < 0 ? " SD に書けません" : "");
  if (jktJob.gen == jktGen && jktPx && libOk) {
    if (ent >= 0) jktSettle(jktJob.album, ent, ok ? jktJob.px : nullptr);
    else { jktStop = true; if (screen == SCR_LIST && listKind == L_JACKET && pdKey < 0) jktDrawProgress(); }
  }
  heap_caps_free(jktJob.px);
  jktJob.px = nullptr;
  jktJob.state = 0;
}

// アルバム a の絵を作り始める
void jktStart(int a) {
  static int failA = -1, failN = 0;
  uint64_t key;
  uint32_t sig;
  if (!jktIds(a, &key, &sig)) { jktFail(a, "目録"); return; }
  if (!favSdLock()) return;
  loopDid |= LD_ART;
  uint32_t t0 = millis(), n = 0;
  jktBusy = true;
  jktAbort = jktBtn = false;
  artChunk = 32768;
  jktRdN = jktRdMax = 0;
  uint8_t* d = jktFind(a, &n);
  artChunk = ART_CHUNK;
  jktBusy = false;
  favSdUnlock();
  if (jktAbort) {
    if (d) heap_caps_free(d);
    if (jktBtn) return;                // ボタンのため: 手が止まったら、もう一度
    if (failA != a) { failA = a; failN = 0; }
    if (++failN >= 5) jktFail(a, "ファイルを開けない");
    return;
  }
  if (millis() - t0 > 2000) {
    cat::Album al;
    if (cat::album(libV, a, al)) Serial.printf("ジャケット: 遅い %lums(タグを読んだ回数 %lu、1回で一番長い %lums)%s\n", (unsigned long)(millis() - t0),
                                               (unsigned long)jktRdN, (unsigned long)jktRdMax, libTrackPath(al.firstTrack).c_str());
  }
  if (!d) {                            // 絵が無い
    jktRoom();
    int ent = jktPut(key, sig, nullptr);
    Serial.printf("ジャケット: %d 枚目 絵なし(探す %lums)\n", a + 1, (unsigned long)(millis() - t0));
    if (ent >= 0) jktSettle(a, ent, nullptr);
    else { jktStop = true; jktDrawProgress(); }
    return;
  }
  uint8_t* px = (uint8_t*)heap_caps_malloc(jkt::PX_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!px) { heap_caps_free(d); jktFail(a, "メモリ"); return; }
  jktJob.data = d; jktJob.n = n; jktJob.px = px;
  jktJob.key = key; jktJob.sig = sig; jktJob.album = a; jktJob.gen = jktGen;
  jktJob.stack = 0;
  jktJob.state = 1;
  Serial.printf("ジャケット: %d 枚目 %s %lu バイト(読む %lums)\n", a + 1, artIsPng(d, n) ? "PNG" : "JPEG", (unsigned long)n, (unsigned long)(millis() - t0));
  // 鳴らしている間は優先度 0(音の読み込みに先に使ってもらう)。内蔵 RAM が少なければ、タスクを作らずここで
  const uint32_t STACK = 7168;
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < STACK + 16000 || heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) < STACK + 1024 ||
      xTaskCreatePinnedToCore(jktTask, "jacket", STACK, nullptr, paused || noPlayable ? 1 : 0, nullptr, 1) != pdPASS) {
    uint32_t t1 = millis();
    bool ok = jktShrink();
    jktJob.ms = millis() - t1;
    jktJob.state = ok ? 2 : 3;
  }
}

// loop から毎回
void jktTick() {
  if (jktJob.state >= 2) jktFinishJob();
  if (screen != SCR_LIST || listKind != L_JACKET || !libOk || !jktPx || pdKey >= 0) return;
  if (curIdx != jktPlayIdx) {          // 曲が変わった: 再生中の印を移す
    int was = jktPlayAl;
    jktPlayIdx = curIdx;
    jktPlayAl = jktNowAlbum();
    if (was != jktPlayAl) { jktDrawCell(was); jktDrawCell(jktPlayAl); }
  }
  static uint32_t lateAt = 0;
  if (jktLate && millis() - lateAt > 200) { lateAt = millis(); jktDrawGrid(); }
  if (jktJob.state || millis() - lastInputAt < 400) return;
  if (!jktRoomy()) return;             // 音を優先: バッファがたまってから
  int first = listTop * JKT_COLS, vis = jktRows() * JKT_COLS, n = (int)jktOf.size();
  if (!jktPre) { jktPre = true; jktLoad(first - JKT_COLS, first); jktLoad(first + vis, first + vis + JKT_COLS); jktLoadVisible(); return; }
  if (jktStop || jktMade >= n) return;
  for (int a = first; a < min(first + vis, n); a++) if (jktOf[a] == -1) { jktStart(a); return; }
  for (int k = 0; k < n; k++) { int a = (first + vis + k) % n; if (jktOf[a] == -1) { jktStart(a); return; } }
}

// メニュー長押し: このアルバムの絵を読み直す
void jktRedoOne(int a) {
  if (a < 0 || a >= (int)jktOf.size() || jktJob.state) return;
  if (jktOf[a] != -1) jktMade--;
  jktOf[a] = -1;
  jktDrop(a);
  fkNotice("絵を読み直します");
  jktDrawCell(a);
  jktDrawProgress();
}

// シリアル jacket / jacket open / jacket clear / jacket check
void jktSerial(const char* c) {
  if (!strcmp(c, "open")) { jktOpen(); return; }
  if (!strcmp(c, "clear")) {
    if (jktJob.state || (screen == SCR_LIST && libOk)) Serial.println("[シリアル] ジャケット・目録の一覧を閉じてから");
    else jktWipe("シリアル");
    return;
  }
  if (!jktLoadIdx()) { Serial.println("[シリアル] jacket.idx を開けません"); return; }
  int art = 0;
  for (size_t i = 0; i < jktEnt.size(); i++) if (jktEnt[i].slot != jkt::NO_ART) art++;
  Serial.printf("[シリアル] ジャケット: 残した絵 %d・なし %d、画面 %d/%d、メモリ %d 枚分、作業 %d、カーソル %d 段 %d\n", art, (int)jktEnt.size() - art, jktMade,
                (int)jktOf.size(), jktSlots, jktJob.state, listCursor, listTop);
  if (strcmp(c, "check")) return;
  // 残した絵のつじつま: 印が重ならない・置き場所が重ならない・ファイルの大きさに入る。計算(half・key・sig)も
  int bad = 0;
  File f = histOpen(JKT_PIX, FILE_READ);
  uint32_t size = f ? f.size() : 0;
  if (f) f.close();
  File g = histOpen(JKT_IDX, FILE_READ);
  uint32_t isz = g ? g.size() : 0;
  if (g) g.close();
  if (!jktEnt.empty() && isz != jkt::HEAD_BYTES + jktEnt.size() * sizeof(jkt::Ent)) { bad++; Serial.println("[試験] ジャケット: idx の大きさがちがう"); }
  for (size_t i = 0; i < jktEnt.size(); i++) {
    if (jktEnt[i].slot != jkt::NO_ART && (jktEnt[i].slot + 1) * jkt::PX_BYTES > size) { bad++; Serial.printf("[試験] ジャケット: %u 番の絵がファイルの外\n", (unsigned)i); }
    for (size_t k = 0; k < i; k++)
      if (jktEnt[i].key == jktEnt[k].key || (jktEnt[i].slot != jkt::NO_ART && jktEnt[i].slot == jktEnt[k].slot)) { bad++; Serial.printf("[試験] ジャケット: %u と %u が重なる\n", (unsigned)k, (unsigned)i); }
  }
  if (jkt::key("ab", "c") == jkt::key("a", "bc") || jkt::sig("/a", 1) == jkt::sig("/a", 2) || jkt::sig("/a", 1) != jkt::sig("/a", 1)) { bad++; Serial.println("[試験] ジャケット: 印"); }
  uint16_t* a = (uint16_t*)heap_caps_malloc(jkt::PX_BYTES * 5, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (a) {                             // 左上の 4点 = 赤・赤・黒・黒 → 赤の半分。ほかは白のまま
    uint16_t* o = a + jkt::PX_BYTES * 2;
    memset(a, 0xFF, jkt::PX_BYTES * 4);
    a[0] = a[1] = __builtin_bswap16(0xF800);
    a[jkt::SIZE * 2] = a[jkt::SIZE * 2 + 1] = 0;
    jkt::half(a, o);
    if (__builtin_bswap16(o[0]) != (16 << 11) || o[1] != 0xFFFF || o[jkt::SIZE * jkt::SIZE - 1] != 0xFFFF) { bad++; Serial.printf("[試験] ジャケット: 縮める計算 %04X %04X\n", __builtin_bswap16(o[0]), o[1]); }
    heap_caps_free(a);
  }
  Serial.printf("[試験] ジャケット: %s(ちがい %d)\n", bad ? "不合格" : "合格", bad);
}

// シリアル findtest: 字のそろえ方・探し方・並べ方(目録は使わない)
void findTest() {
  if (screen == SCR_LIST && libOk) { Serial.println("[シリアル] 目録の一覧を開いている間は使えません"); return; }
  const char* what;
  int bad = fd::selfTest(&what);
  if (bad) Serial.printf("[試験] 探す: そろえ方がちがう: %s\n", what);
  auto ck = [&](bool ok, const char* w) { if (!ok) { bad++; Serial.printf("[試験] 探す: ちがう: %s\n", w); } };
  uint8_t* nx = (uint8_t*)heap_caps_calloc(1, 8192, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!nx) return;
  auto run = [&](const char* text, const char* q, bool hit, const char* next) {
    uint16_t t[64], k[16];
    int n = fd::fold(text, t, 63), m = fd::fold(q, k, 16);
    t[n] = 0;
    findFree();
    bool h = fd::scan(t, k, m, nx);
    fd::order(nx, findAddCand, nullptr);
    String s;
    char b[4];
    for (uint16_t c : fdCand) { fd::utf8(c, b); s += b; }
    ck(h == hit && s == next, text);
    if (s != next) Serial.printf("  出た字: %s\n", s.c_str());
  };
  run("バナナ", "ナ", true, "ナ");
  run("abcabd", "AB", true, "CD");
  run("aab", "ab", true, "");
  run("さくら", "ラク", false, "");
  run("和左亜下 弌羅2Bんあ1ア", "", true, "12Bアン亜下左羅和弌");   // 並べる順
  findFree();
  for (int i = 0; i < 8192; i++) if (nx[i]) { ck(false, "印が残った"); break; }
  heap_caps_free(nx);
  Serial.printf("[試験] 探す: %s(ちがう所 %d)\n", bad ? "不合格" : "合格", bad);
}

// loop から毎回: 曲が変わったら読み直す(曲の数を数えている間は SD のファイルを開けないので、終わってから)
// ---------------- step79: 曲ごとの BPM(曲と同じ名前の .bpm) ----------------
// 中身はテキスト。「128」「128 0.35」「bpm=128 offset=0.35」のどれでもよい(, ; = も区切り。# から行の終わりは読まない)。
//   1つ目の数 = BPM(step82 から 1〜1000)、2つ目の数 = 最初の拍の位置(秒、0〜30。無ければ 0)。名前を付けるときは bpm / offset(first・start も可)、step82: beats=3(拍子)
// loop(視覚化)と読み込みタスク(クロスフェード)の両方から呼ぶ。作業用は呼んだ側のスタック(200 バイト)
// step82: 「@ 始まり(秒) BPM」の行(行の頭の空白の後が @)は区間。読んだら空白にしてから、今まで通り読む。
//   区間は始まりの順に並べ、前の区間より 0.5秒以上 後で BPM が 1〜1000 のものだけ使う。3つ目の数は拍子(1〜12、無ければ 4)。読む所は 2KB まで(ヒープ)
bool bpmReadMap(const String& song, BpmMap& m) {
  m.n = 0;
  int dot = song.lastIndexOf('.'), slash = song.lastIndexOf('/');
  String p = (dot > slash ? song.substring(0, dot) : song) + ".bpm";
  if (!SD.exists(p)) return false;
  File f = SD.open(p);
  if (!f) return false;
  const int BUF = 2048;
  char* buf = (char*)malloc(BUF);
  if (!buf) { f.close(); return false; }
  int n = f.read((uint8_t*)buf, BUF - 1);
  f.close();
  if (n <= 0) { free(buf); return false; }
  buf[n] = 0;
  float et[BPM_SEG_MAX], eb[BPM_SEG_MAX];          // @ の行(まだ並べていない)
  uint8_t em[BPM_SEG_MAX];                         // その拍子(3つ目の数。無ければ 4)
  int en = 0;
  for (char* ln = buf; *ln;) {
    char* s = ln;
    while (*s == ' ' || *s == '\t') s++;
    char* nl = strchr(ln, '\n');
    char* lineEnd = nl ? nl : ln + strlen(ln);
    if (*s == '@') {
      char* e1;
      float t = strtof(s + 1, &e1);
      char* e2;
      float b = strtof(e1, &e2);
      char* e3;
      long mt = strtol(e2, &e3, 10);
      if (e3 == e2 || mt < 1 || mt > METER_MAX) mt = 4;
      if (e1 != s + 1 && e2 != e1 && en < BPM_SEG_MAX && bpmOk(b) && t > 0.0f) { et[en] = t; eb[en] = b; em[en] = (uint8_t)mt; en++; }
      for (char* q = ln; q < lineEnd; q++) *q = ' ';
    }
    ln = nl ? nl + 1 : lineEnd;
  }
  float v[3] = { 0, 0, 4 };                        // BPM・最初の拍・拍子(beats= / meter=)
  int pos = 0, key = -1;
  for (char* s = buf; *s;) {
    if (*s == '#') { while (*s && *s != '\n') s++; continue; }
    if (isalpha((unsigned char)*s)) {   // 名前
      char w[12];
      int k = 0;
      while (isalpha((unsigned char)*s)) { if (k < 11) w[k++] = tolower((unsigned char)*s); s++; }
      w[k] = 0;
      key = !strcmp(w, "bpm") || !strcmp(w, "tempo") ? 0 : !strcmp(w, "offset") || !strcmp(w, "first") || !strcmp(w, "start") ? 1 : !strcmp(w, "beats") || !strcmp(w, "meter") ? 2 : -2;
      continue;
    }
    if (isdigit((unsigned char)*s) || *s == '.') {
      char* e;
      float x = strtof(s, &e);
      if (e == s) { s++; continue; }
      s = e;
      int slot = key >= 0 ? key : key == -1 ? pos : -1;
      if (slot >= 0 && slot < 3 && (key >= 0 || slot < 2)) v[slot] = x;   // 拍子は名前を付けたときだけ
      if (key == -1) pos++;
      key = -1;
      continue;
    }
    s++;
  }
  free(buf);
  if (!bpmOk(v[0])) { Serial.printf("BPM: %s の BPM が読めません(%.0f〜%.0f)\n", p.c_str(), BPM_MIN, BPM_MAX); return false; }
  m.n = 1;
  m.b[0] = v[0];
  m.m[0] = (v[2] >= 1.0f && v[2] <= METER_MAX) ? (uint8_t)lroundf(v[2]) : 4;
  m.t[0] = (v[1] >= 0.0f && v[1] <= 30.0f) ? v[1] : 0.0f;
  for (int i = 1; i < en; i++) {                   // 始まりの順に並べる(数が少ないので挿入)
    float t = et[i], b = eb[i];
    uint8_t mt = em[i];
    int j = i - 1;
    while (j >= 0 && et[j] > t) { et[j + 1] = et[j]; eb[j + 1] = eb[j]; em[j + 1] = em[j]; j--; }
    et[j + 1] = t;
    eb[j + 1] = b;
    em[j + 1] = mt;
  }
  for (int i = 0; i < en && m.n < BPM_SEG_MAX; i++) {
    if (et[i] < m.t[m.n - 1] + 0.5f) continue;
    m.t[m.n] = et[i];
    m.b[m.n] = eb[i];
    m.m[m.n] = em[i];
    m.n++;
  }
  bpmMapFix(m);
  return true;
}

// 最初の区間だけ(次の曲のクロスフェード・BPM の画面の .bpm の値)
bool bpmRead(const String& song, float& bpm, float& offSec) {
  BpmMap m;
  bpm = 0;
  offSec = 0;
  if (!bpmReadMap(song, m)) return false;
  bpm = m.b[0];
  offSec = m.t[0];
  return true;
}

// 区間をシリアルに出す
void bpmPrintMap(const char* head, const BpmMap& m) {
  if (m.n <= 0) { Serial.printf("%s: なし\n", head); return; }
  Serial.printf("%s: %.2f %d拍子 最初の拍 %.3f秒", head, m.b[0], m.m[0], m.t[0]);
  for (int i = 1; i < m.n; i++) Serial.printf("、%.2f秒(%ld小節目)から %.2f %d拍子", m.t[i], (long)m.bar0[i] + 1, m.b[i], m.m[i]);
  Serial.println();
}

// 今の曲の BPM(loop が曲が変わったときに読む。視覚化で使う。0 = 無い)。step82: 区間は bpmMapNow
float bpmNow = 0.0f, bpmOffNow = 0.0f;
void loadBpm(const String& song) {
  if (song.length() && bpmReadMap(song, bpmMapNow)) { bpmNow = bpmMapNow.b[0]; bpmOffNow = bpmMapNow.t[0]; bpmPrintMap("BPM", bpmMapNow); }
  else { bpmMapNow.n = 0; bpmNow = 0.0f; bpmOffNow = 0.0f; }
}

// ---------------- step80: 本体で BPM を決める画面 ----------------
// メニューボタン(GPIO32)の割り込み。押した瞬間の曲の位置を取る(loop が画面を描いていても遅れない)。
//   離すときのはね返り(LOW に戻る)は、HIGH になってから 30ms 以内なので捨てる。押すときのはね返りは 150ms 以内なので捨てる
void IRAM_ATTR tapIsr() {
  uint32_t now = micros();
  bool low = ((REG_READ(GPIO_IN1_REG) >> (BTN_MENU - 32)) & 1) == 0;
  if (!low) { tapRiseUs = now; return; }
  if (!tapArmed) return;
  if (now - tapRiseUs < 30000 || now - tapLastUs < 150000) return;
  tapLastUs = now;
  uint8_t w = tapQW;
  if ((uint8_t)(w - tapQR) >= 8) return;
  tapQ[w & 7] = playedBytes;
  tapQW = w + 1;
}

String bpmFmt(float v, int digits) {
  char b[16];
  snprintf(b, sizeof(b), "%.*f", digits, v);
  return b;
}

// step82: BPM の画面の最初の区間の拍子(.bpm に書いてあれば。無ければ 4)
int bpmEdMeter() { return bpmFileMap.n > 0 ? bpmFileMap.m[0] : 4; }

// 最初の拍を 1小節の中へ(BPM が無ければ 0〜30秒)
float bpmWrapOff(float o) {
  if (bpmEdB <= 0.0f) return constrain(o, 0.0f, 30.0f);
  float bar = bpmEdMeter() * 60.0f / bpmEdB;       // step82: 拍子
  o = fmodf(o, bar);
  if (o < 0.0f) o += bar;
  while (bpmFileMap.n > 1 && o > bpmFileMap.t[1] - 0.5f && o - bar >= 0.0f) o -= bar;   // step82: 区間 2 の始まりより前に
  return roundf(o * 1000.0f) / 1000.0f;
}

// step82: 画面の値の区間(最初の区間を画面の値に替え、2つ目から後は .bpm のまま)
void bpmEditMap(BpmMap& m) {
  m.n = 0;
  if (bpmEdB <= 0.0f) return;
  if (bpmFileMap.n > 0) m = bpmFileMap;
  else { m.n = 1; m.m[0] = 4; }
  m.t[0] = bpmEdOff;
  m.b[0] = bpmEdB;
  while (m.n > 1 && m.t[1] < m.t[0] + 0.5f) {      // 最初の拍が区間 2 にかかった(ふつうは起きない): その区間を落とす
    for (int i = 1; i + 1 < m.n; i++) { m.t[i] = m.t[i + 1]; m.b[i] = m.b[i + 1]; m.m[i] = m.m[i + 1]; }
    m.n--;
  }
  bpmMapFix(m);
}

// 画面の値を、今の視覚化(bpmMapNow)とクリック音に使う
void bpmApplyLive() {
  bpmNow = bpmEdB;
  bpmOffNow = bpmEdOff;
  clickOn = false;                     // step82: 書き換える間は出力側に読ませない
  bpmEditMap(bpmMapNow);
  clickMap = bpmMapNow;
  clickOn = bpmToolOn && bpmClick && bpmMapNow.n > 0;
}

// 今の曲の .bpm を読んで、画面の値にする(叩いたのも忘れる)
void bpmToolLoad() {
  bpmToolIdx = curIdx;
  bpmToolSong = nowPlayingPath();
  bpmFileHave = bpmToolSong.length() && bpmReadMap(bpmToolSong, bpmFileMap);   // step82: 区間も
  if (!bpmFileHave) bpmFileMap.n = 0;
  bpmFileB = bpmFileHave ? bpmFileMap.b[0] : 0.0f;
  bpmFileOff = bpmFileHave ? bpmFileMap.t[0] : 0.0f;
  bpmEdB = bpmFileB;
  bpmEdOff = bpmFileOff;
  bpmDirty = false;
  bpmDelArmedAt = 0;
  tapN = 0;
  tapSdBpm = 0.0f;
  if (bpmEnv) memset(bpmEnv, 0, ENV_MAX);   // step81: 前の曲の波形を消す
  bpmEnvGain = 30.0f;
  bpmApplyLive();
}

void bpmToolOpen() {
  if (!bpmEnv) bpmEnv = (uint8_t*)heap_caps_calloc(ENV_MAX, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);   // step81
  if (!bpmEnv) Serial.println("BPM の画面: 波形のメモリが取れません(波形なし)");
  if (curIdx < 0 || noPlayable || nowPlayingPath().length() == 0) {
    if (screen == SCR_PLAYER) { drawStaticParts(); playerDirty = true; } else drawListAll();   // 閉じたプルダウンの跡を消す
    fkNotice("曲がありません");
    return;
  }
  bpmToolOn = true;
  bpmToolLoad();
  bpmEnvOn = bpmEnv != nullptr;        // step81
  Serial.printf("BPM の画面: %s  .bpm %s %.2f %.3f(区間 %d)\n", bpmToolSong.c_str(), bpmFileHave ? "あり" : "なし", bpmFileB, bpmFileOff, bpmFileMap.n);
  openList(L_BPM, BR_TAP, nullptr);
}

// 画面から出た(loop が見つける)。保存していなければ .bpm の値に戻す
void bpmToolLeave() {
  bpmToolOn = false;
  tapArmed = false;
  bpmEditing = false;
  clickOn = false;
  bpmEnvOn = false;                    // step81
  if (bpmSpr) bpmSpr->deleteSprite();  // step81: 絵の所のメモリを返す(波形の bpmEnv は取っておく)
  if (bpmDirty) {
    Serial.println("BPM の画面: 保存しないで出たので、.bpm の値に戻します");
    fkNotice("BPM は保存していません");
  }
  bpmEdB = bpmFileB;
  bpmEdOff = bpmFileOff;
  bpmDirty = false;
  bpmNow = bpmFileB;
  bpmOffNow = bpmFileOff;
  bpmMapNow = bpmFileMap;              // step82
}

void bpmRedrawValues() {
  drawRowIfShown(BR_TAP);
  drawRowIfShown(BR_BPM);
  drawRowIfShown(BR_OFF);
  bpmDrawFkBar();                      // step81: F3 の「保存」に まだ の印
}

// 何拍目かと押した位置の直線(最小二乗)から、BPM と最初の拍を出す
void bpmTapFit() {
  if (tapN < 4) return;
  double km = 0, tm = 0;
  for (int i = 0; i < tapN; i++) { km += tapK[i]; tm += tapT[i]; }
  km /= tapN;
  tm /= tapN;
  double sxx = 0, sxy = 0;
  for (int i = 0; i < tapN; i++) { sxx += (tapK[i] - km) * (tapK[i] - km); sxy += (tapK[i] - km) * (tapT[i] - tm); }
  if (sxx <= 0) return;
  double p = sxy / sxx;
  double a = tm - p * km;              // 0拍目(最初に押した = 小節の頭)の位置
  double ssr = 0;
  for (int i = 0; i < tapN; i++) { double r = tapT[i] - (a + p * tapK[i]); ssr += r * r; }
  double sp = tapN > 2 ? sqrt(ssr / (tapN - 2) / sxx) : 0;   // p のばらつき
  if (p <= 0) return;
  float bpm = 60.0f / (float)p;
  if (!bpmOk(bpm)) return;                         // step82: 1〜1000
  bpmEdB = roundf(bpm * 100.0f) / 100.0f;
  tapSdBpm = (float)(60.0 / (p * p) * sp);
  float lat = outputMode == OUT_BT ? BPM_LAT_BT : BPM_LAT_WIRED;
  bpmEdOff = bpmWrapOff((float)a - lat);
  bpmDirty = true;
  bpmApplyLive();
}

// 叩いた 1回(pos = そのときの playedBytes)
void bpmTap(uint32_t pos) {
  if (paused) { fkNotice("再生しながら叩いてください"); return; }
  float t = (float)pos / BYTES_PER_SEC;
  if (bpmFileMap.n > 1 && t - (outputMode == OUT_BT ? BPM_LAT_BT : BPM_LAT_WIRED) >= bpmFileMap.t[1]) {   // step82
    fkNotice("区間 2 から後は PC の道具で");
    return;
  }
  bool restart = tapN == 0;
  int k = 0;
  if (tapN > 0) {
    float dt = t - tapT[tapN - 1];
    if (dt <= 0.0f) restart = true;                        // 戻した
    else if (tapN < 4) {
      float prev = tapN >= 2 ? tapT[tapN - 1] - tapT[tapN - 2] : 0.0f;
      if (dt > 2.0f || (prev > 0.0f && (dt > prev * 1.5f || dt < prev * 0.67f))) restart = true;   // 間が空いた・速さが違う
      else k = tapK[tapN - 1] + 1;
    } else if (bpmEdB <= 0.0f) {
      restart = true;
    } else {
      float p = 60.0f / bpmEdB;
      float m = dt / p;
      long r = lroundf(m);
      if (r < 1) return;                                   // 速すぎる(はね返りなど)は捨てる
      // ばらつきから、何拍目か決められるか(p の ± × 拍の数 が 0.12拍より小さい)
      float sp = tapSdBpm * p * p / 60.0f;
      if (fabsf(m - r) > 0.3f || (r > 2 && m * sp > 0.12f * p)) restart = true;
      else k = tapK[tapN - 1] + (int)r;
    }
  }
  if (restart) { tapN = 0; k = 0; tapSdBpm = 0.0f; }
  if (tapN >= TAP_MAX) { fkNotice("もう十分です(保存してください)"); return; }
  tapT[tapN] = t;
  tapK[tapN] = k;
  tapN++;
  bpmTapFit();
  Serial.printf("[BPM] 叩いた %d回目 %.3f秒 %d拍目%s  BPM %.2f ±%.2f 最初の拍 %.3f\n", tapN, t, k, restart && tapN == 1 ? "(数え直し)" : "",
                bpmEdB, tapSdBpm, bpmEdOff);
  bpmRedrawValues();
}

// 割り込みがためた分を処理する(loop から毎回)
void bpmTapPoll() {
  while (tapQR != tapQW) {
    uint32_t pos = tapQ[tapQR & 7];
    tapQR = tapQR + 1;
    lastInputAt = millis();
    if (holdOn) continue;
    bpmTap(pos);
  }
}

void bpmRowText(int i, String& s, uint16_t& col) {
  bool editing = bpmEditing && i == listCursor;
  rowTagCol = editing ? COL_WARN : COL_TEXT;
  switch (i) {
    case BR_TAP:
      s = "叩く";
      rowTag = tapN == 0 ? String("決定を拍に") : tapN < 4 ? String(tapN) + "回 あと" + (4 - tapN)
                                                          : String(tapN) + "回 ±" + bpmFmt(tapSdBpm, 2);
      if (i == listCursor) rowTagCol = COL_WARN;
      break;
    case BR_BPM:
      s = "BPM";
      rowTag = bpmEdB > 0.0f ? bpmFmt(bpmEdB, 2) : String("なし");
      break;
    case BR_HALF:  s = "半分・倍";   rowTag = editing ? "÷2      ×2" : "決定で"; break;
    case BR_OFF:
      s = "最初の拍";
      rowTag = bpmFmt(bpmEdOff, 3) + "秒";
      break;
    case BR_BEAT:  s = "1拍ずらす"; rowTag = editing ? "前      後" : "決定で"; break;
    default:
      s = ".bpm を消す";
      rowTag = !bpmFileHave ? "ありません" : (bpmDelArmedAt && millis() - bpmDelArmedAt < 5000) ? "もう一度 決定" : "";
      rowTagCol = COL_WARN;
      break;
  }
  if (editing) rowTag = "< " + rowTag + " >";
}

void bpmSelect(int i) {
  switch (i) {
    case BR_TAP: break;                                    // 叩くのは割り込み(loop で決定は捨てる)
    case BR_BPM: case BR_HALF: case BR_OFF: case BR_BEAT:
      bpmEditing = !bpmEditing;
      if (bpmEditing && i != BR_OFF && bpmEdB <= 0.0f) { bpmEdB = 120.0f; bpmDirty = true; bpmApplyLive(); bpmRedrawValues(); }
      drawHeader(listTitle());
      drawListRow(i);
      break;
    default: {                                             // .bpm を消す(5秒以内に 2回)
      if (!bpmFileHave) break;
      if (!(bpmDelArmedAt && millis() - bpmDelArmedAt < 5000)) { bpmDelArmedAt = millis() | 1; drawListRow(i); break; }
      bpmDelArmedAt = 0;
      int dot = bpmToolSong.lastIndexOf('.'), slash = bpmToolSong.lastIndexOf('/');
      String p = (dot > slash ? bpmToolSong.substring(0, dot) : bpmToolSong) + ".bpm";
      bool ok = SD.remove(p);
      Serial.printf("BPM: %s を消しました: %s\n", p.c_str(), ok ? "できた" : "できません");
      if (!ok) { fkNotice("消せません"); drawListRow(i); break; }
      bpmFileHave = false;
      bpmFileMap.n = 0;                // step82
      bpmFileB = bpmFileOff = 0.0f;
      bpmEdB = bpmEdOff = 0.0f;
      bpmDirty = false;
      tapN = 0;
      bpmApplyLive();
      fkNotice("消しました");
      drawListAll();
      break;
    }
  }
}

// step81: 保存(F3。step80 では「保存」の行)
void bpmSave() {
  if (bpmEdB <= 0.0f) { fkNotice("BPM がありません"); return; }
  int dot = bpmToolSong.lastIndexOf('.'), slash = bpmToolSong.lastIndexOf('/');
  String p = (dot > slash ? bpmToolSong.substring(0, dot) : bpmToolSong) + ".bpm";
  File f = SD.open(p, FILE_WRITE);
  if (!f) { fkNotice("保存できません"); Serial.printf("BPM: %s を書けません\n", p.c_str()); return; }
  BpmMap m;                            // step82: 区間 2 から後(@ の行)と拍子も書く
  bpmEditMap(m);
  if (m.m[0] != 4) f.printf("%.2f %.3f beats=%d  # tap(本体)\n", bpmEdB, bpmEdOff, m.m[0]);
  else f.printf("%.2f %.3f  # tap(本体)\n", bpmEdB, bpmEdOff);
  if (m.n > 1) f.print("# @ 始まり(秒) BPM 拍子 = その所(小節の頭)から BPM・拍子が変わる\n");
  for (int i = 1; i < m.n; i++) f.printf("@ %.3f %.2f %d\n", m.t[i], m.b[i], m.m[i]);
  f.close();
  bpmFileMap = m;
  bpmFileHave = true;
  bpmFileB = bpmEdB;
  bpmFileOff = bpmEdOff;
  bpmDirty = false;
  Serial.printf("BPM: %s に保存しました(%.2f %.3f)\n", p.c_str(), bpmEdB, bpmEdOff);
  fkNotice("保存しました");
  drawRowIfShown(BR_DEL);
  bpmDrawFkBar();
}

// step81: この画面の F キー(割り当てより先)
//   F1 = 5秒戻る(長押し: 曲の頭へ)、F2 = クリック音 オン/オフ(長押し: 数え直す)、F3 = 保存(長押し: .bpm の値に戻す)
void bpmFkey(int k, bool isLong) {
  Serial.printf("[BPM] F%d%s\n", k + 1, isLong ? " 長押し" : "");
  switch (k * 2 + (isLong ? 1 : 0)) {
    case 0:
      seekReq = seekReq - 5;
      fkNotice("5秒戻る");
      break;
    case 1:
      seekReq = -100000;                 // 曲の頭より前 = 頭へ(seekBy)
      fkNotice("曲の頭へ");
      break;
    case 2:
      bpmClick = !bpmClick;
      bpmApplyLive();
      fkNotice(bpmClick ? "クリック音 オン" : "クリック音 オフ");
      break;
    case 3:
      tapN = 0;
      tapSdBpm = 0.0f;
      fkNotice("数え直します(小節の頭から)");
      drawRowIfShown(BR_TAP);
      break;
    case 4:
      bpmSave();
      break;
    default:
      bpmEdB = bpmFileB;
      bpmEdOff = bpmFileOff;
      bpmDirty = false;
      tapN = 0;
      tapSdBpm = 0.0f;
      bpmApplyLive();
      fkNotice(bpmFileHave ? ".bpm の値に戻しました" : "BPM なしに戻しました");
      drawListRows();
      break;
  }
  bpmDrawFkBar();
}

// step81: この画面の F キーの段(短押しの名前。F2 はクリック音の今の状態、F3 は保存していなければ「保存*」)
void bpmDrawFkBar() {
  if (screen != SCR_LIST || listKind != L_BPM) return;
  int by = fkBarY(), bh = fkBarH();
  lcd.fillRect(0, by, 240, bh, COL_BG);
  const char* names[3] = { "5秒戻る", bpmClick ? "音 オン" : "音 オフ", bpmDirty ? "保存*" : "保存" };
  for (int k = 0; k < 3; k++) {
    int x = k * FK_CELL_W;
    uint16_t bg = paintKey(x, by, FK_CELL_W, bh, false);
    int tx = x + (curStyle == STY_CYBER || curStyle == STY_GLASS ? 7 : 4);
    lcd.setFont(&fonts::Font2);
    lcd.setTextDatum(middle_left);
    lcd.setTextColor(onBg(curStyle == STY_CYBER ? COL_ACC : COL_LINK, bg));
    String fk = "F" + String(k + 1);
    lcd.drawString(fk, tx, by + bh / 2);
    int nx = tx + lcd.textWidth(fk) + 3;
    lcd.setFont(curStyle == STY_BIG ? &fonts::lgfxJapanGothic_16 : &fonts::lgfxJapanGothic_12);
    if (lcd.textWidth(names[k]) > x + FK_CELL_W - 4 - nx) lcd.setFont(&fonts::lgfxJapanGothic_12);
    lcd.setTextColor(onBg(k == 2 && bpmDirty ? COL_WARN : COL_TEXT, bg));
    lcd.setClipRect(nx, by, x + FK_CELL_W - 4 - nx, bh);
    lcd.drawString(names[k], nx, by + bh / 2);
    lcd.clearClipRect();
  }
}

// step81: 絵の所(見出しと行の間)。左にメトロノーム、右に波形。loop から約 30回/秒
void bpmDrawGfx() {
  if (screen != SCR_LIST || listKind != L_BPM) return;
  int h = LIST_Y0 - 2 - BPM_GFX_Y;
  if (h < 40) return;
  if (!bpmSpr) {
    bpmSpr = new LGFX_Sprite(&lcd);
    bpmSpr->setPsram(true);
    bpmSpr->setColorDepth(16);
  }
  if (bpmSpr->width() != 240 || bpmSpr->height() != h) {
    bpmSpr->deleteSprite();
    if (!bpmSpr->createSprite(240, h)) return;
  }
  LGFX_Sprite& s = *bpmSpr;
  s.fillSprite(COL_BG);
  const float sp = playSpeed / 100.0f;
  const float lat = outputMode == OUT_BT ? BPM_LAT_BT : BPM_LAT_WIRED;
  const float now = (float)playedBytes / BYTES_PER_SEC - lat * sp;   // 今 聞こえている曲の位置(秒)
  const float binSec = (float)ENV_BIN / 44100.0f;
  const BpmMap& bm = bpmMapNow;                                        // step82: 区間ごとの BPM(画面の値)
  const bool haveB = bm.n > 0;
  const float per = haveB ? 60.0f / bm.b[bpmSegAt(bm, now)] : 0.0f;
  const float beatF = haveB ? bpmBeatAt(bm, now) : 0.0f;              // 通しで何拍目か(小数)
  const long beatN = (long)floorf(beatF + 0.5f);                       // 一番近い拍
  const float nearS = haveB ? fabsf(beatF - beatN) * per : 1.0f;        // その拍からの秒
  const bool flash = haveB && !paused && nearS < 0.07f;
  int32_t nbBeat = 0, nbBar = 0;
  int inBar = 0;                                                       // step82: 一番近い拍が小節の何拍目か(拍子)
  if (haveB) bpmBeatInfo(bm, now + per * 0.5f, nbBeat, nbBar, inBar);
  const int meter = haveB ? bm.m[bpmSegAt(bm, now + per * 0.5f)] : 4;
  const bool barHead = inBar == 0;

  // ---- メトロノーム(左 64px) ----
  {
    const int cx = 31, baseY = h - 13, topY = 3;
    const int bw = 25, tw = 9;                                         // 下と上の半分の幅
    s.fillTriangle(cx - bw, baseY, cx + bw, baseY, cx - tw, topY, COL_BARBG);
    s.fillTriangle(cx + bw, baseY, cx + tw, topY, cx - tw, topY, COL_BARBG);
    s.drawLine(cx - bw, baseY, cx - tw, topY, COL_LABEL);
    s.drawLine(cx + bw, baseY, cx + tw, topY, COL_LABEL);
    s.drawLine(cx - tw, topY, cx + tw, topY, COL_LABEL);
    s.drawLine(cx - bw - 3, baseY, cx + bw + 3, baseY, COL_LABEL);
    const int py = baseY - 7;                                          // 振り子の軸
    const float L = (float)(py - topY - 1);
    float th = 0.0f;
    if (haveB) th = 0.45f * cosf((float)M_PI * beatF);                // 拍の所で端(1拍で反対の端へ)
    float sx = sinf(th), cy = cosf(th);
    uint16_t armCol = flash ? (barHead ? COL_WARN : COL_ACC) : COL_TEXT;
    int ex = cx + (int)lroundf(L * sx), ey = py - (int)lroundf(L * cy);
    s.drawWideLine(cx, py, ex, ey, 1.3f, armCol);
    int wx = cx + (int)lroundf(L * 0.62f * sx), wy = py - (int)lroundf(L * 0.62f * cy);
    s.fillRect(wx - 5, wy - 3, 11, 7, armCol);                        // おもり
    s.fillCircle(cx, py, 3, COL_LABEL);
    if (flash) s.fillCircle(ex, ey, 3, armCol);
    const int gap = meter <= 5 ? 12 : 56 / meter;                     // step82: 拍子の数の点(多いと詰める)
    const int r = gap >= 8 ? 3 : 2;
    for (int j = 0; j < meter; j++) {                                  // 今の拍
      int dx = cx - (meter - 1) * gap / 2 + j * gap, dy = h - 5;
      bool cur = haveB && inBar == j;
      if (cur) s.fillCircle(dx, dy, r, j == 0 ? COL_WARN : COL_ACC);
      else s.drawCircle(dx, dy, r, COL_LABEL);
    }
  }

  // ---- 波形(右) ----
  const int wx0 = 66, ww = 240 - wx0 - 1, nowX = wx0 + ww - 24;
  const int top = 7, mid = top + (h - top) / 2, amp = (h - top) / 2 - 2;
  s.drawRect(wx0 - 1, 0, ww + 2, h, COL_BARBG);
  long nowBin = (long)floorf(now / binSec);
  int mx = 0;
  if (bpmEnv) {
    for (int x = wx0; x <= nowX; x++) {
      long b = nowBin + (x - nowX);
      if (b < 0 || b >= (long)ENV_MAX) continue;
      if (bpmEnv[b] > mx) mx = bpmEnv[b];
    }
  }
  bpmEnvGain = max(max((float)mx, 30.0f), bpmEnvGain * 0.98f);
  if (bpmEnv) {
    for (int x = wx0; x <= nowX; x++) {
      long b = nowBin + (x - nowX);
      if (b < 0 || b >= (long)ENV_MAX) continue;
      int q = bpmEnv[b];
      if (q == 0) continue;
      int a = (int)(q * amp / bpmEnvGain);
      s.drawFastVLine(x, mid - a, 2 * a + 1, COL_LINK);
    }
  }
  if (haveB) {                                                         // 拍の縦線(step82: 区間ごと)
    float t0 = now - (nowX - wx0) * binSec, t1 = now + (wx0 + ww - nowX) * binSec;
    for (int sg = 0; sg < bm.n; sg++) {
      const float st = bm.t[sg], en = sg + 1 < bm.n ? bm.t[sg + 1] : 1.0e9f, p = 60.0f / bm.b[sg];
      if (en <= t0) continue;
      if (sg > 0 && st > t1) break;
      const float lo = sg == 0 ? t0 : max(t0, st);
      for (long k = (long)ceilf((lo - st) / p);; k++) {
        const float bt = st + k * p;
        if (bt > t1 || bt >= en - 0.001f) break;
        int x = nowX + (int)lroundf((bt - now) / binSec);
        if (x < wx0 || x >= wx0 + ww) continue;
        const int mt = bm.m[sg];
        bool bar = ((k % mt) + mt) % mt == 0;                          // step82: 拍子
        if (bar) s.fillRect(x, top, 2, h - top - 1, COL_WARN);
        else for (int y = top; y < h - 1; y += 3) s.drawFastVLine(x, y, 2, COL_LABEL);
      }
    }
  } else {
    s.setFont(&fonts::lgfxJapanGothic_12);
    s.setTextDatum(middle_center);
    s.setTextColor(COL_LABEL);
    s.drawString("BPM なし(決定を拍に)", wx0 + ww / 2, mid);
  }
  for (int i = 0; i < tapN; i++) {                                     // 叩いた所(上の三角)
    int x = nowX + (int)lroundf((tapT[i] - lat * sp - now) / binSec);
    if (x < wx0 + 3 || x > wx0 + ww - 4) continue;
    s.fillTriangle(x - 3, 0, x + 3, 0, x, 5, COL_ACC);
  }
  s.drawFastVLine(nowX, 0, h, COL_TEXT);                               // 今 聞こえている所
  s.pushSprite(0, BPM_GFX_Y);
}

// 前/次で値を変える(lv: 押し続けた長さ 0〜2 で大きく)
void bpmStep(int i, int d, int lv) {
  switch (i) {
    case BR_BPM: {
      static const float S[3] = { 0.01f, 0.1f, 1.0f };
      bpmEdB = constrain(roundf((bpmEdB + d * S[lv]) * 100.0f) / 100.0f, BPM_MIN, BPM_MAX);   // step82: 1〜1000
      break;
    }
    case BR_HALF:
      if (d < 0 && bpmEdB >= 2.0f * BPM_MIN) bpmEdB = roundf(bpmEdB * 50.0f) / 100.0f;
      else if (d > 0 && bpmEdB <= BPM_MAX / 2.0f) bpmEdB = bpmEdB * 2.0f;
      else { fkNotice("1〜1000 の外になります"); return; }
      break;
    case BR_OFF: {
      static const float S[3] = { 0.005f, 0.02f, 0.1f };
      bpmEdOff += d * S[lv];
      break;
    }
    case BR_BEAT:
      if (bpmEdB <= 0.0f) return;
      bpmEdOff += d * 60.0f / bpmEdB;
      break;
    default: return;
  }
  bpmEdOff = bpmWrapOff(bpmEdOff);
  bpmDirty = true;
  bpmApplyLive();
  drawListRow(i);
  bpmRedrawValues();
}

// loop から毎回: 出たか・曲が変わったか・叩いたか
void bpmToolLoop() {
  bool in = screen == SCR_LIST && listKind == L_BPM;
  if (bpmToolOn && !in) bpmToolLeave();
  tapArmed = bpmToolOn && in && listCursor == BR_TAP && !bpmEditing && pdKey < 0;
  if (!bpmToolOn) { tapQR = tapQW; return; }
  if (curIdx != bpmToolIdx && !songCounting) {
    bool was = bpmDirty;
    bpmToolLoad();
    Serial.printf("BPM の画面: 曲が変わりました: %s\n", bpmToolSong.c_str());
    drawListAll();
    if (was) fkNotice("曲が変わりました(保存していません)");
  }
  bpmTapPoll();
  static bool armedShown = false;                          // 「もう一度 決定」を 5秒で消す
  bool armed = bpmDelArmedAt && millis() - bpmDelArmedAt < 5000;
  if (armedShown && !armed) { bpmDelArmedAt = 0; drawRowIfShown(BR_DEL); }
  armedShown = armed;
  if (in && blLevel != 0 && millis() - bpmGfxAt >= 33) {   // step81: 波形とメトロノーム(画面が消えていれば描かない)
    bpmGfxAt = millis();
    bpmDrawGfx();
  }
}

void updateLyrics() {
  int idx = curIdx;
  uint32_t qv = queueVersion;
  if (idx < 0 || (idx == lyLastIdx && qv == lyLastQVer) || songCounting) return;
  lyLastIdx = idx;
  lyLastQVer = qv;
  String song = nowPlayingPath();
  loadLyrics(song);
  loadBpm(song);                       // step79
}

// 再生画面に歌詞を出すか
bool lyShown() { return dispMode == DM_LYRICS && lyCount > 0; }

// step33: 時間の所に今出しているもの(DM_xxx)。歌詞を選んでいても、その曲に歌詞が無ければ時間
int areaMode() {
  if (casViewOn()) return DM_CASS;     // step167
  if (recViewOn()) return DM_REC;      // step172
  if (dispMode == DM_LYRICS) return lyCount > 0 ? DM_LYRICS : DM_TIME;
  if (dispMode == DM_ART)              // step58: 絵が無い曲・読んでいる間は時間。step59: 小さく出すときだけ DM_ART
    return artReady && setArtV == ART_V_SMALL && artSprSize == artWantSize() ? DM_ART : DM_TIME;
  return dispMode;
}

// ---------------- スペクトラム・波形(step33) ----------------

// 棒の色(下から上へ)。スタイルで変える
uint16_t vizBarColor(int row, int h) {
  int t = h > 1 ? row * 256 / (h - 1) : 0;               // 0 = 下、256 = 上
  switch (curStyle) {
    case STY_CYBER: if (row % 3 == 2) return COL_BG;     // 3点ごとに隙間(目盛りのように)
                    return mix565(COL_BAR, COL_ACC, t);
    case STY_GLASS: return mix565(COL_BAR, mix565(COL_BAR, 0xFFFF, 140), t);
    default:        return mix565(COL_BAR, COL_WARN, t);
  }
}

// 描いてあるものを忘れる(次はすべて描き直す)
void vizReset() {
  for (int b = 0; b < VIZ_BARS; b++) { vizShownH[b] = -1; vizShownP[b] = 0; vizLevel[b] = 0; vizPeak[b] = 0; }
  for (int x = 0; x < VIZ_WAVE_W; x++) vizWaveY[x] = -1;
}

// 棒 b を、高さ nh・印の高さ np に描き直す(変わった所だけ)。base は棒の下端の y、h は場所の高さ
void vizDrawBar(int b, int nh, int np, int base, int h) {
  const int bw = 6, x = 8 + b * 7;
  int oh = vizShownH[b], op = vizShownP[b];
  if (oh < 0) { lcd.fillRect(x, base - h - 2, bw, h + 2, COL_BG); oh = 0; op = 0; }
  // 前の印を消す。step34: 印の上の 1行は棒が同じ高さまで伸びても覆わないので、棒が印に届いたときも消す
  // (step33 では「印が棒より上のときだけ」消していたので、曲を変えて棒が一度下がってから伸びると 1行残っていた)
  bool keepPeak = op > 0 && op == np && np > nh + 1;   // 同じ所に描き直すなら消さない
  if (op > 0 && !keepPeak) lcd.fillRect(x, base - op - 1, bw, 2, COL_BG);
  if (nh > oh) {
    for (int r = oh; r < nh; r++) lcd.drawFastHLine(x, base - 1 - r, bw, vizBarColor(r, h));
  } else if (nh < oh) {
    lcd.fillRect(x, base - oh, bw, oh - nh, COL_BG);
  }
  if (np > nh + 1) lcd.fillRect(x, base - np - 1, bw, 2, curStyle == STY_GLASS ? 0xFFFF : COL_ACC);
  vizShownH[b] = nh;
  vizShownP[b] = np > nh + 1 ? np : 0;
}

// step38: 視覚化を描く間隔(ms)。音のバッファが減るほど間をあけ、1/4 を切ったら描かない(UINT32_MAX)。
// 曲の終わりの数秒も描かない(次の曲を開く前にバッファを満たしておく)。base はふだんの間隔
const uint32_t VIZ_END_QUIET_SEC = 4;
uint32_t vizEvery(uint32_t base, bool isPaused) {
  if (isPaused) return base;                         // 止めている間は読み込みも止まるので減らさない
  uint32_t tp = totalPcm, pb = playedBytes;
  int sp = playSpeed > 0 ? playSpeed : 100;
  if (tp > pb && (uint64_t)(tp - pb) * 100 / sp < (uint64_t)VIZ_END_QUIET_SEC * BYTES_PER_SEC) return UINT32_MAX;
  size_t fill = audioBuf ? xStreamBufferBytesAvailable(audioBuf) : audioBufBytes;
  if (fill * 4 >= audioBufBytes * 3) return base;
  if (fill * 2 >= audioBufBytes) return 125;        // 8枚/秒
  if (fill * 4 >= audioBufBytes) return 250;        // 4枚/秒
  return UINT32_MAX;
}

// スペクトラムと波形を描く(loop から。描く時が来ていなければ何もしない)
void updateViz(int am, bool isPaused) {
  loopDid |= LD_VIZ;                  // step114
  bool on = screen == SCR_PLAYER && pdKey < 0 && (am == DM_SPEC || am == DM_WAVE);
  vizTap = on;
  if (!on) {
    if (!goomOn) vizWorkFree();        // step40: どちらの視覚化も出していなければ、作業用メモリを返す
    return;
  }
  if (!vizIn)   vizIn   = (int16_t*)heap_caps_malloc(sizeof(int16_t) * viz::N, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!vizIn || !vizRing || !vizWorkGet()) return;
  // 音が途切れないよう、バッファが減ったら描く回数を減らし、もっと減ったら描かない(step38: vizEvery)
  uint32_t now = millis();
  uint32_t every = vizEvery(40, isPaused);
  if (now - vizLastAt < every) {
    if (every == UINT32_MAX && now - vizLastAt >= 40) { vizSkipped++; vizLastAt = now; }
    return;
  }
  uint32_t dt = min(now - vizLastAt, (uint32_t)250);   // step94: 前に描いてからの時間(棒を時間あたりで下げる。久しぶりでも一気に下げすぎない)
  vizLastAt = now;
  vizFrames++;
  // 後ろから N 個取る(止めている間は無音にして、棒を下げる)
  uint32_t w = vizW;
  for (int i = 0; i < viz::N; i++) vizIn[i] = isPaused ? 0 : vizRing[(w - viz::N + i) & (VIZ_RING - 1)];
  bool big = curStyle == STY_BIG;
  const int top = 118, h = (big ? 50 : 66) + LCD_DY, base = top + h;   // step136: 下へ伸ばす
  lcd.startWrite();
  if (am == DM_SPEC) {
    float db[VIZ_BARS];
    viz::spectrum(vizIn, VIZ_BARS, db, 44100.0f);
    // step94: 下がる量は時間から(前は 1枚ごとに 6% / 3% で、描く回数が減ると下がり方も遅くなっていた)。速さは設定で選ぶ
    const float barFall  = h * dt / (VZF_BAR_SEC[setVzF] * 1000.0f);
    const float peakFall = h * dt / (VZF_PEAK_SEC[setVzF] * 1000.0f);
    const uint32_t hold  = VZF_HOLD_MS[setVzF];
    for (int b = 0; b < VIZ_BARS; b++) {
      float t = (db[b] + 60.0f) / 60.0f * h;             // -60dB〜0dB を 0〜h に
      if (t < 0) t = 0;
      if (t > h) t = h;
      if (t >= vizLevel[b]) vizLevel[b] = t;             // 上がるときはすぐ、
      else vizLevel[b] = max(t, vizLevel[b] - barFall);  // 下がるときは時間をかけて
      if (vizLevel[b] >= vizPeak[b]) { vizPeak[b] = vizLevel[b]; vizPeakAt[b] = now; }
      else if (now - vizPeakAt[b] > hold) vizPeak[b] = max(vizLevel[b], vizPeak[b] - peakFall);   // 印は少しとどまってから下がる
      vizDrawBar(b, (int)vizLevel[b], (int)vizPeak[b], base, h);
    }
  } else {
    // 波形: 上がりながら 0 を横切る所から 2点おきに 224点(毎回同じ形の所から描くと、止まって見えやすい)
    int start = 0;
    for (int i = 1; i < viz::N - 2 * VIZ_WAVE_W; i++) {
      if (vizIn[i - 1] < 0 && vizIn[i] >= 0) { start = i; break; }
    }
    const int mid = top + h / 2;
    uint16_t c = curStyle == STY_CYBER ? COL_ACC : COL_BAR;
    int16_t ny[VIZ_WAVE_W];
    for (int x = 0; x < VIZ_WAVE_W; x++) {
      int v = vizIn[start + 2 * x];
      ny[x] = (int16_t)constrain(mid - v * (h / 2) / 16384, top, base - 1);   // -6dB でいっぱい(大きいと端で切る)
    }
    if (vizWaveY[0] < 0) {
      lcd.fillRect(0, top, 240, h, COL_BG);               // はじめて描くときは場所を消す
    } else {
      for (int x = 0; x < VIZ_WAVE_W; x++) {              // 前の線を消す(前の y 同士で)
        int oy = vizWaveY[x], py = x > 0 ? vizWaveY[x - 1] : oy;
        lcd.drawFastVLine(8 + x, min(oy, py), abs(oy - py) + 1, COL_BG);
      }
    }
    lcd.drawFastHLine(8, mid, VIZ_WAVE_W, mix565(COL_BG, COL_LABEL, 110));   // 真ん中の線
    for (int x = 0; x < VIZ_WAVE_W; x++) {                // 新しい線(となりの点とつなぐ)
      int y = ny[x], py = x > 0 ? ny[x - 1] : y;
      lcd.drawFastVLine(8 + x, min(y, py), abs(y - py) + 1, c);
      vizWaveY[x] = ny[x];
    }
  }
  lcd.endWrite();
}

// 歌詞の場所(再生画面)。大きい字は 116〜170(下に小さな時間)、ほかは 116〜186(時間は下の段の上)
int lyAreaH() { return (curStyle == STY_BIG ? 54 : 70) + LCD_DY; }   // step136: 下へ伸ばす

// step65: 幅 w に入る所で切る位置。英数字の単語の途中なら、その単語の前で切る(1語で幅を超えるときだけ途中で切る)
int wrapCut(const String& s, int w) {
  int cut = fitBytes(s, w);
  if (cut <= 0 || cut >= (int)s.length()) return cut;
  uint8_t a = (uint8_t)s[cut - 1], b = (uint8_t)s[cut];
  if (a <= 0x20 || a >= 0x80 || b <= 0x20 || b >= 0x80) return cut;
  int i = cut;
  while (i > 0) {
    uint8_t c = (uint8_t)s[i - 1];
    if (c <= 0x20 || c >= 0x80) break;
    i--;
  }
  return i > 0 ? i : cut;
}

// step65: in を幅 w で最大 maxN 行に分ける。行数を返す。入りきらなければ -1(out には maxN 行入っている)
int wrapLines(const String& in, int w, String* out, int maxN) {
  String r = in;
  r.trim();
  int n = 0;
  while (r.length()) {
    if (n >= maxN) return -1;
    int c = wrapCut(r, w);
    if (c <= 0) return -1;
    out[n] = r.substring(0, c);
    out[n].trim();
    n++;
    r = r.substring(c);
    r.trim();
  }
  return n;
}

// s を幅 w に入るところで切って、中央に描く。描いた残り(入らなかった所)を返す
String drawCentered(const String& s, int y, int w) {
  int cut = wrapCut(s, w);             // step65: 英語の単語の途中で切らない
  String line = s.substring(0, cut);
  line.trim();
  lcd.drawString(line, 120, y);
  String rest = s.substring(cut);
  rest.trim();
  return rest;
}

// step65: クラシックで歌詞を出しているとき(曲名 1行・アーティストと時間が同じ行)
bool clLyLayout() { return clLook() && areaMode() == DM_LYRICS; }

// step65: 流す字を 1つ描く(k = 0 曲名、1 アーティスト)
void clScrollDraw(int k) {
  int y = k ? clLyRowY() : clLyTitleY(), w = k ? CL_LY_AR_W : 224;   // step66
  uint16_t col = k ? COL_LABEL : COL_TEXT;
  if (!clSpr) {                        // PSRAM が取れなければ流さず「…」で切る
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextDatum(top_left);
    lcd.setTextColor(col, COL_BG);
    lcd.fillRect(8, y, w, 18, COL_BG);
    lcd.drawString(fitEllipsis(clScText[k], w), 8, y);
    return;
  }
  clSpr->fillSprite(COL_BG);
  clSpr->setFont(&fonts::lgfxJapanGothic_16);
  clSpr->setTextDatum(top_left);
  clSpr->setTextColor(col);
  clSpr->drawString(clScText[k], -clScOff[k], 1);
  lcd.setClipRect(8, y, w, 18);
  clSpr->pushSprite(8, y);
  lcd.clearClipRect();
}

// step65: 曲が変わったとき。入りきらない字だけ流す
void clScrollSet(const String& title, const String& artist) {
  lcd.fillRect(0, clBodyTop(), 240, clLyTop() - clBodyTop(), COL_BG);   // step66
  if (!clSpr) {
    clSpr = new LGFX_Sprite(&lcd);
    clSpr->setPsram(true);
    clSpr->setColorDepth(16);
    if (!clSpr->createSprite(224, 18)) { delete clSpr; clSpr = nullptr; }
  }
  clScText[0] = title;
  clScText[1] = artist;
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  uint32_t now = millis();
  for (int k = 0; k < 2; k++) {
    int over = lcd.textWidth(clScText[k]) - (k ? CL_LY_AR_W : 224);
    clScMax[k] = over > 0 ? over + 4 : 0;
    clScOff[k] = 0;
    clScHold[k] = now + 1500;
    clScEnd[k] = false;
    clScrollDraw(k);
  }
}

// step65: 長い曲名・アーティストを流す。端で止まって、頭に戻る(音が足りないときは動かす回数を減らす)
void updateClScroll(bool isPaused) {
  if (!clLyLayout() || !clSpr) return;
  uint32_t now = millis();
  uint32_t every = vizEvery(100, isPaused);
  if (now - clScAt < every) return;
  clScAt = now;
  for (int k = 0; k < 2; k++) {
    if (clScMax[k] == 0 || (int32_t)(now - clScHold[k]) < 0) continue;
    if (clScEnd[k]) {
      clScOff[k] = 0;
      clScEnd[k] = false;
      clScHold[k] = now + 1500;
    } else {
      clScOff[k] += 3;
      if (clScOff[k] >= clScMax[k]) {
        clScOff[k] = clScMax[k];
        clScEnd[k] = true;
        clScHold[k] = now + 1200;
      }
    }
    clScrollDraw(k);
  }
}

// step65: シリアル uitest。全部の操作が種類にちょうど 1回ずつ入っているか、単語の途中で切らないか
void uiSelfTest() {
  int bad = 0;
  for (int a = 1; a < FA_COUNT; a++) {
    int found = 0;
    for (int k = 0; k < PC_COUNT; k++)
      for (int n = 0; n < PICK_CATS[k].count; n++) if (PICK_CATS[k].items[n] == a) found++;
    if (found != 1) { bad++; Serial.printf("[UI試験] 操作 %d が %d 回入っています\n", a, found); }
  }
  static const char* const T[] = { "We can make it through the extraordinary night together", "夜明けの街で hello beautiful world を歌う",
                                   "supercalifragilisticexpialidociousandmorewordsthatnevercanfit" };
  lcd.setFont(&fonts::lgfxJapanGothic_24);
  for (int t = 0; t < 2; t++) {
    String L[6];
    int n = wrapLines(T[t], 228, L, 6);
    String joined;
    bool ok = n > 0;
    for (int i = 0; i < n; i++) {
      Serial.printf("[UI試験] %d-%d: %s\n", t, i, L[i].c_str());
      if (lcd.textWidth(L[i]) > 228) ok = false;
      joined += L[i];
    }
    String want = T[t];
    want.replace(" ", "");
    joined.replace(" ", "");
    if (joined != want) ok = false;
    if (t == 0) for (int i = 0; i < n; i++) if (L[i].endsWith("extra") || L[i].startsWith("ordinary")) ok = false;
    if (!ok) bad++;
  }
  String L[6];
  if (wrapLines(T[2], 228, L, 6) <= 0) bad++;   // 1語で幅を超えても止まらず切れる
  Serial.printf("[UI試験] %s(ちがう所 %d)\n", bad ? "NG" : "合格", bad);
}

// 今の行(大きく、2行まで折り返す)・訳の行(小さく水色)・次の行(小さく薄く)
void drawLyrics(int idx, bool blank) {
  const int y0 = 116;
  String main = (!blank && idx >= 0) ? String(lyText + lyLines[idx].main) : String();
  String sub  = (!blank && idx >= 0 && lyLines[idx].sub >= 0) ? String(lyText + lyLines[idx].sub) : String();
  String next;
  for (int k = idx + 1; k < lyCount; k++) {
    if (lyText[lyLines[k].main]) { next = lyText + lyLines[k].main; break; }
  }
  if (clLyLayout()) {                  // step65: 広げた場所に 24px で 3行まで。長い行は 16px で 5行まで
    const int ly0 = clLyTop(), lyEnd = clAreaEnd();   // step66
    lcd.fillRect(0, ly0, 240, lyEnd - ly0, COL_BG);
    String L[10];
    const int maxBig = 3 + LCD_DY / 26, maxSmall = 5 + LCD_DY / 19;   // step136: 320 なら 6行 / 9行
    lcd.setFont(&fonts::lgfxJapanGothic_24);
    int lh = 26, n = wrapLines(main, 228, L, maxBig);
    if (n < 0) {
      lcd.setFont(&fonts::lgfxJapanGothic_16);
      lh = 19;
      n = wrapLines(main, 228, L, maxSmall);
      if (n < 0) { n = maxSmall; L[n - 1] = fitEllipsis(L[n - 1] + " …", 228); }
    }
    lcd.setTextDatum(top_center);
    lcd.setTextColor(curStyle == STY_CYBER ? COL_ACC : COL_TEXT);
    int y = ly0 + 2;
    for (int i = 0; i < n; i++) { lcd.drawString(L[i], 120, y); y += lh; }
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    if (sub.length() && y <= lyEnd - 19) {
      lcd.setTextColor(COL_LINK);
      drawCentered(sub, y + 1, 228);
      y += 19;
    }
    if (curStyle != STY_BIG && next.length() && y <= lyEnd - 19) {   // step66: 大きい字は次の行を出さない
      lcd.setTextColor(COL_LABEL);
      drawCentered(next, lyEnd - 18, 228);
    }
    return;
  }
  lcd.fillRect(0, y0, 240, lyAreaH(), COL_BG);
  lcd.setTextDatum(top_center);
  if (curStyle == STY_BIG) {                 // 大きい字: 今の行を 24px で 2行まで(1行で済めば下に訳)
    lcd.setFont(&fonts::lgfxJapanGothic_24);
    lcd.setTextColor(COL_TEXT, COL_BG);
    String rest = drawCentered(main, y0 + 2, 228);
    if (rest.length()) {
      drawCentered(rest, y0 + 28, 228);
    } else if (sub.length()) {
      lcd.setFont(&fonts::lgfxJapanGothic_16);
      lcd.setTextColor(COL_LINK, COL_BG);
      drawCentered(sub, y0 + 32, 228);
    }
    return;
  }
  int y = y0 + 2;
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextColor(curStyle == STY_CYBER ? COL_ACC : COL_TEXT, COL_BG);
  String rest = drawCentered(main, y, 228);
  y += 18;
  if (rest.length()) { drawCentered(rest, y, 228); y += 18; }
  lcd.setFont(&fonts::lgfxJapanGothic_12);
  if (sub.length()) {
    lcd.setTextColor(COL_LINK, COL_BG);
    drawCentered(sub, y + 1, 228);
  }
  if (next.length()) {
    lcd.setTextColor(COL_LABEL, COL_BG);
    drawCentered(next, y0 + 54, 228);
  }
}

// 歌詞を出しているときの小さな時間「1:23 / 4:05」
void drawTimeSmall(uint32_t sec, uint32_t totalSec) {
  char a[12], b[12], buf[28];
  formatTime(a, sizeof(a), sec);
  formatTime(b, sizeof(b), totalSec);
  snprintf(buf, sizeof(buf), "%s / %s", a, b);
  lcd.setFont(&fonts::Font2);
  lcd.setTextDatum(top_right);
  lcd.setTextColor(COL_LABEL, COL_BG);
  if (casViewOn() || recViewOn()) {    // step167: カセットの下の真ん中。step172: レコードも
    gx->setFont(&fonts::Font2);
    gx->setTextDatum(top_center);
    gx->setTextColor(COL_LABEL, COL_BG);
    gx->setTextPadding(130);
    gx->drawString(buf, 120, casTimeY());
    gx->setTextPadding(0);
    return;
  }
  lcd.setTextPadding(clLyLayout() ? 108 : 110);   // step65: 歌詞の間はアーティストと同じ行
  lcd.drawString(buf, 232, clLyLayout() ? clLyRowY() + 1 : clLook() ? CL_SMALL_Y : curStyle == STY_BIG ? 170 : 202);   // step64: クラシックは歌詞などのすぐ上
  lcd.setTextPadding(0);
}

// 歌詞を出す/出さないを変えたとき、時間の場所と歌詞の場所を消す
void clearLyricsArea() {
  casShell = false;                    // step167
  // step64: バーの下の段は消さない。step65: 歌詞の間は曲名の形も変わるので上も消す。step66: 見出しとバーは消さない
  if (clLook()) lcd.fillRect(0, clBodyTop(), 240, clAreaEnd() - clBodyTop(), COL_BG);
  else if (curStyle != STY_BIG) lcd.fillRect(0, 202, 240, 16, COL_BG);
}

// ---------------- スリープタイマー(step26) ----------------

uint32_t sleepLeftMs() {
  int32_t d = (int32_t)(sleepEndAt - millis());
  return d > 0 ? (uint32_t)d : 0;
}

// 画面に出している数(分か秒)。変わったら描き直すのに使う
uint32_t sleepShownNum() {
  if (sleepSel == 0 || sleepSel == SLEEP_TRACK) return 0;
  uint32_t left = sleepLeftMs();
  return left >= 60000 ? (left + 59999) / 60000 : 200 + (left + 999) / 1000;
}

// 「オフ」「残り 23分」「残り 45秒」「曲の終わり」
String sleepText() {
  if (sleepSel == 0) return "オフ";
  if (sleepSel == SLEEP_TRACK) return "曲の終わり";
  uint32_t left = sleepLeftMs();
  if (left >= 60000) return "残り " + String((left + 59999) / 60000) + "分";
  return "残り " + String((left + 999) / 1000) + "秒";
}

// 選ぶ(sel は 0 = オフ、1〜 = SLEEP_MINS、SLEEP_TRACK = この曲の終わりまで。範囲の外は回る)。選んだときから数える
void sleepSet(int sel) {
  sleepSel = (sel % SLEEP_CHOICES + SLEEP_CHOICES) % SLEEP_CHOICES;
  sleepGain = 32768;
  sleepTrackDone = false;
  sleepAtTrackEnd = sleepSel == SLEEP_TRACK;
  if (sleepSel > 0 && sleepSel < SLEEP_TIMED) sleepEndAt = millis() + SLEEP_MINS[sleepSel] * 60000UL;
  Serial.printf("スリープタイマー: %s\n", sleepSel == 0 ? "オフ" : sleepSel == SLEEP_TRACK ? "この曲の終わりまで" :
                (String(SLEEP_MINS[sleepSel]) + "分").c_str());
}

// loop から毎回: 時間が来たら電源を切る。最後の30秒は音をだんだん小さくする
void updateSleep() {
  static uint32_t lastShown = 0;
  if (sleepSel == 0) return;
  if (sleepSel == SLEEP_TRACK) {
    if (sleepTrackDone) alOffOrWait("スリープタイマー");
    return;
  }
  uint32_t left = sleepLeftMs();
  if (left == 0) {
    sleepGain = 0;
    delay(50);                         // 小さくした音が出ていくのを待つ
    alOffOrWait("スリープタイマー");   // step141: アラームがオンなら、アラーム待ちで眠る
    return;
  }
  if (left < SLEEP_FADE_MS) {
    uint32_t q = (uint32_t)((uint64_t)left * 32768 / SLEEP_FADE_MS);   // 残りの割合(Q15)
    sleepGain = (int32_t)((q * q) >> 15);                              // 2乗にすると、耳で聞いて自然に小さくなる
  } else {
    sleepGain = 32768;
  }
  // メニューを開いていれば、残りの行を描き直す
  uint32_t shown = sleepShownNum();
  if (shown != lastShown) {
    lastShown = shown;
    if (screen == SCR_LIST && listKind == L_SETTINGS && setGroup == GS_PLAY && pdKey < 0) {   // step90: 設定 > 再生 の行
      int r = setRowOf(SE_PLAY + PR_SLEEP);
      if (r >= listTop && r < listTop + ROWS) drawListRow(r);
    }
  }
}

// ---------------- WAV ----------------

// WAVの1フレーム(左右1組)のバイト数。step111: モノラル・8/32bit も(1組 = チャンネルの数 × 1サンプルのバイト数)
uint32_t wavFrameBytes() {
  return (uint32_t)wavCh * ((wavBits + 7) / 8);
}

// step111: 1サンプルを 16bit にする。整数は上の 16bit(24bit・32bit は下を切り捨て。今までの 24bit と同じ)、
//   浮動小数点は ×32768 して一番近い整数、はみ出したら端(ffmpeg が 16bit にするときと同じ)。8bit は 256 倍
int16_t pcmSample16(const uint8_t* s, int bytes, uint8_t kind, bool be) {
  if (kind == PK_U8) return (int16_t)((s[0] - 128) << 8);
  if (kind == PK_FLOAT) {
    uint32_t u = be ? ((uint32_t)s[0] << 24 | (uint32_t)s[1] << 16 | (uint32_t)s[2] << 8 | s[3])
                    : ((uint32_t)s[3] << 24 | (uint32_t)s[2] << 16 | (uint32_t)s[1] << 8 | s[0]);
    float f;
    memcpy(&f, &u, 4);
    if (f != f) return 0;              // NaN
    float v = f * 32768.0f;
    if (v >= 32767.0f) return 32767;
    if (v <= -32768.0f) return -32768;
    return (int16_t)lrintf(v);
  }
  if (bytes == 1) return (int16_t)(s[0] << 8);   // AIFF の 8bit(符号つき)
  if (be) return (int16_t)(s[0] << 8 | s[1]);
  return (int16_t)(s[bytes - 1] << 8 | s[bytes - 2]);
}

// step111: 読んだ n バイト(1組の倍数)を、その場で 16bit ステレオ(小さい方から)にする。戻り値 = 直した後のバイト数(組の数 × 4)。
//   モノラルは左右に同じ値。1組が 4 バイトより小さい(モノラル 8/16/24bit)と大きくなるので、p は組の数 × 4 バイト入る大きさにしておく
//   step164: 3ch 以上は mx の割合で左右に混ぜる
void pcmMixFrame(const uint8_t* s, int sb, uint8_t kind, bool be, const dm::Mix& mx, int16_t* o) {
  int32_t l = 0, r = 0;
  for (int c = 0; c < mx.ch; c++, s += sb) {
    int32_t v = pcmSample16(s, sb, kind, be);
    l += v * mx.l[c];
    r += v * mx.r[c];
  }
  o[0] = dm::out(l);
  o[1] = dm::out(r);
}
size_t pcmTo16St(uint8_t* p, size_t n, int ch, int bits, uint8_t kind, bool be, const dm::Mix& mx) {
  int sb = (bits + 7) / 8, fb = ch * sb;
  if (fb <= 0) return 0;
  size_t frames = n / fb;
  if (ch > 2) {
    if (fb >= 4) for (size_t f = 0; f < frames; f++) pcmMixFrame(p + f * fb, sb, kind, be, mx, (int16_t*)(p + f * 4));
    else for (size_t f = frames; f-- > 0;) pcmMixFrame(p + f * fb, sb, kind, be, mx, (int16_t*)(p + f * 4));   // 8bit の 3ch
    return frames * 4;
  }
  if (kind == PK_INT && sb == 2 && ch == 2 && !be) return frames * 4;   // 16bit ステレオの WAV はそのまま
  if (fb >= 4) {                       // 前から(書く所は、まだ読んでいない所より前)
    for (size_t f = 0; f < frames; f++) {
      const uint8_t* s = p + f * fb;
      int16_t l = pcmSample16(s, sb, kind, be);
      int16_t r = ch >= 2 ? pcmSample16(s + sb, sb, kind, be) : l;
      int16_t* o = (int16_t*)(p + f * 4);
      o[0] = l; o[1] = r;
    }
  } else {                             // 後ろから(書く所は、まだ読んでいない所より後ろ)
    for (size_t f = frames; f-- > 0;) {
      int16_t l = pcmSample16(p + f * fb, sb, kind, be);
      int16_t* o = (int16_t*)(p + f * 4);
      o[0] = l; o[1] = l;
    }
  }
  return frames * 4;
}

// ---------------- step115: 44.1k・48k 以外の周波数 ----------------
//   ・88.2k・96k・176.4k・192k: 読み込みタスクが pushAudio の頭で半分(2回)にして 44.1k・48k にする(decimate.cpp)。
//     そのあとは 44.1k・48k の曲と同じ(48k は rs48、速さ・高さ・クロスフェード・大きさを測るもそのまま)
//   ・8k〜47.9k(44.1k・48k 以外): 高さを変える vr を、高さ 0 でも使い、曲の周波数 × 高さ / 44100 の割合で読み出す
//   curRate は pushAudio に入る音の周波数、fileRate はファイルの中の周波数。ファイルの位置は inFramesOf、長さは outFramesOf で直す
dc::State decMain;                     // 読み込みタスクの半分にする所
int16_t*  decOut = nullptr;            // 半分にした音(DEC_IN / 2 + 1 フレーム、PSRAM)
const size_t DEC_IN = 1152;            // pushAudio で 1回に半分にする入力のフレーム数

bool rateSupported(uint32_t r) {
  return (r >= 8000 && r <= 48000) || r == 88200 || r == 96000 || r == 176400 || r == 192000;
}

// 開いた曲の周波数を決める(読み込みタスク)。半分にする所の用意ができなければ false
bool setRate(uint32_t r) {
  if (!rateSupported(r)) { Serial.printf("非対応の周波数です(%luHz)\n", (unsigned long)r); return false; }
  fileRate = r;
  decimK = (r == 176400 || r == 192000) ? 2 : (r == 88200 || r == 96000) ? 1 : 0;
  curRate = r >> decimK;
  if (decimK) {
    if (!decOut) decOut = (int16_t*)heap_caps_malloc((DEC_IN / 2 + 2) * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint32_t before = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (!decOut || !dc::init(decMain, decimK)) {
      Serial.println("半分にする所: メモリが足りません");
      dc::release(decMain);
      return false;
    }
    Serial.printf("周波数: %luHz を %d 回半分にして %luHz に(作業用は %s、内蔵RAM %u → %u)\n", (unsigned long)r, decimK, (unsigned long)curRate,
                  dc::internalNow(decMain) ? "内蔵RAM" : "PSRAM", (unsigned)before, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  } else if (decMain.stages) {
    dc::release(decMain);              // 使わない間は返す
  }
  if (!decimK && curRate != 44100 && curRate != 48000)
    Serial.printf("周波数: %luHz を高さの部品(vr)で 44100Hz にします\n", (unsigned long)r);
  return true;
}

bool rateOther() { return curRate != 44100 && curRate != 48000; }   // vr で 44.1k にする

// ファイルの中のフレーム数 → 44.1kHz にした後のフレーム数
uint64_t outFramesOf(uint64_t fileFrames) {
  uint64_t f = fileFrames >> decimK;
  if (curRate == 44100) return f;
  if (curRate == 48000) return rs48::outFrames(f);
  return f * 44100 / curRate;
}

// 44.1kHz にした後のフレーム数 → ファイルの中のフレーム数
uint64_t inFramesOf(uint64_t outFrames) {
  uint64_t f = curRate == 44100 ? outFrames : curRate == 48000 ? rs48::inFrames(outFrames) : outFrames * curRate / 44100;
  return f << decimK;
}

// 曲の頭・飛んだとき: 前の音の残りを消す
void rateReset() {
  if (curRate == 48000) rs48::reset();
  if (decimK) dc::reset(decMain);
}

// step111: 鳴らせる形か(WAV・AIFF 共通)。だめなら理由
const char* pcmWhy(const AiffFmt& a) {
  static const char* const COMP[] = { "WAV ", "NONE", "twos", "sowt", "fl32", "FL32" };
  bool compOk = false;
  for (const char* c : COMP) if (!memcmp(a.comp, c, 4)) compOk = true;
  if (!compOk) return "圧縮した AIFC";
  if (a.kind == PK_FLOAT ? a.bits != 32 : a.kind == PK_U8 ? a.bits != 8 : (a.bits != 8 && a.bits != 16 && a.bits != 24 && a.bits != 32))
    return a.kind == PK_FLOAT ? "32bit 以外の浮動小数点" : "8・16・24・32bit 以外";
  if (a.ch < 1 || a.ch > dm::MAX_CH) return "9ch 以上";   // step164: 3〜8ch の WAV は混ぜて鳴らす
  if (a.ch > 2 && memcmp(a.comp, "WAV ", 4)) return "3ch 以上の AIFF";
  if (!rateSupported(a.rate)) return "対応していない周波数(8000〜48000Hz と 88200・96000・176400・192000Hz)";   // step115
  if (!a.bytes) return "音が無い";
  return nullptr;
}

// step111: WAV のチャンクをたどる(aiffParse と同じ形)。fmt の形式 1(PCM)・3(浮動小数点)・0xFFFE(中の番号で 1 か 3)
bool wavParseInfo(tg::ReadAt rd, void* ctx, uint32_t size, AiffFmt* o) {
  memset(o, 0, sizeof(*o));
  memcpy(o->comp, "WAV ", 4);
  uint8_t h[26];
  if (size < 12 || rd(ctx, 0, h, 12) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) return false;
  bool gotFmt = false;
  uint32_t pos = 12;
  for (int count = 0; count < 64 && pos + 8 <= size; count++) {
    if (rd(ctx, pos, h, 8) != 8) return false;
    uint32_t cs = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24), body = pos + 8;
    if (!memcmp(h, "fmt ", 4) && cs >= 16) {
      int n = cs >= 26 ? 26 : 16;
      if (rd(ctx, body, h, n) != n) return false;
      uint16_t fmt = h[0] | (h[1] << 8);
      if (fmt == 0xFFFE && n == 26) o->mask = h[20] | (h[21] << 8) | (h[22] << 16) | ((uint32_t)h[23] << 24);   // step164
      if (fmt == 0xFFFE && n == 26) fmt = h[24] | (h[25] << 8);   // WAVE_FORMAT_EXTENSIBLE: 中の GUID の頭 2バイト
      o->wavFormat = fmt;
      o->ch = h[2] | (h[3] << 8);
      o->rate = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
      o->bits = h[14] | (h[15] << 8);
      o->kind = fmt == 3 ? PK_FLOAT : o->bits == 8 ? PK_U8 : PK_INT;
      if (fmt != 1 && fmt != 3) memcpy(o->comp, "????", 4);   // pcmWhy で「圧縮」
      gotFmt = true;
    } else if (!memcmp(h, "data", 4)) {
      if (!gotFmt) return false;
      uint32_t maxSize = size - body;
      uint32_t ds = (cs == 0 || cs > maxSize) ? maxSize : cs;
      int fb = o->ch * ((o->bits + 7) / 8);
      if (fb <= 0) return false;
      o->start = body;
      o->bytes = ds - ds % fb;
      o->frames = o->bytes / fb;
      return true;
    }
    uint32_t next = body + cs + (cs & 1);
    if (next <= pos || next > size) break;
    pos = next;
  }
  return false;
}

// step111: 調べた形を今の曲に入れる(parseWav・parseAiff)
bool pcmSetCur(const AiffFmt& a, const char* kindName) {
  const char* why = pcmWhy(a);
  if (why || (a.rate == 48000 && !rsReady)) {
    Serial.printf("非対応の %s です(%s)。8〜32bit・浮動小数点 32bit / 8000〜48000Hz か 88200・96000・176400・192000Hz / WAV は 8ch まで、AIFF はモノラルかステレオに変換してください\n",
                  kindName, why ? why : "48kHz の用意ができていない");
    return false;
  }
  wavBits = a.bits;
  wavCh = a.ch;
  dm::init(curMix, a.ch, a.mask);      // step164
  if (a.ch > 2) Serial.printf("%dch を左右に混ぜます(並び %lX)\n", a.ch, (unsigned long)(a.mask ? a.mask : dm::defMask(a.ch)));
  wavKind = a.kind;
  wavBE = a.be;
  if (!setRate(a.rate)) return false;  // step115
  dataStart = a.start;
  dataSize = a.bytes;
  Serial.printf("data: start=%lu size=%lu (約%lu秒)\n", (unsigned long)dataStart, (unsigned long)dataSize,
                (unsigned long)(dataSize / (fileRate * wavFrameBytes())));
  return true;
}

// WAVヘッダを解析して dataStart / dataSize を求める
//   step111: チャンクをたどるのは wavParseInfo(まとめて測る・pcmtest と同じ)。モノラル・8/32bit・浮動小数点も
bool parseWav(File &f) {
  AiffFmt a;
  if (!wavParseInfo(aiffFileRead, &f, f.size(), &a)) {
    Serial.println("WAVファイルではありません(fmt・data が無い)");
    return false;
  }
  Serial.printf("WAV: format=%u ch=%d rate=%lu bits=%d\n", a.wavFormat, a.ch, (unsigned long)a.rate, a.bits);
  return pcmSetCur(a, "WAV");
}

// ---------------- step109: AIFF ----------------
// AIFF の COMM・SSND を読んだ結果は AiffFmt(aiff.h)

// 80bit の浮動小数点(COMM の周波数)を整数に
uint32_t aiffRate(const uint8_t* p) {
  int e = ((p[0] & 0x7F) << 8 | p[1]) - 16383;
  uint64_t m = 0;
  for (int i = 0; i < 8; i++) m = (m << 8) | p[2 + i];
  if (p[0] & 0x80 || e < 0 || e > 31) return 0;
  return (uint32_t)(m >> (63 - e));
}

// AIFF のチャンクをたどる。rd は「pos から n バイト読む」(tg::ReadAt と同じ形)
bool aiffParse(tg::ReadAt rd, void* ctx, uint32_t size, AiffFmt* o) {
  memset(o, 0, sizeof(*o));
  uint8_t h[26];
  if (size < 12 || rd(ctx, 0, h, 12) != 12 || memcmp(h, "FORM", 4)) return false;
  bool aifc = !memcmp(h + 8, "AIFC", 4);
  if (!aifc && memcmp(h + 8, "AIFF", 4)) return false;
  bool gotComm = false;
  uint32_t ssndPos = 0, ssndLen = 0;
  uint32_t pos = 12;
  for (int count = 0; count < 64 && pos + 8 <= size; count++) {
    if (rd(ctx, pos, h, 8) != 8) return false;
    uint32_t cs = readBE32(h + 4), body = pos + 8;
    if (cs > size - body) cs = size - body;
    if (!memcmp(h, "COMM", 4) && cs >= 18) {
      int n = cs >= 22 ? 22 : 18;
      if (rd(ctx, body, h, n) != n) return false;
      o->ch = h[0] << 8 | h[1];
      o->frames = readBE32(h + 2);
      o->bits = h[6] << 8 | h[7];
      o->rate = aiffRate(h + 8);
      memcpy(o->comp, aifc && n == 22 ? (const char*)h + 18 : "NONE", 4);
      gotComm = true;
    } else if (!memcmp(h, "SSND", 4) && cs >= 8) {
      if (rd(ctx, body, h, 8) != 8) return false;
      uint32_t off = readBE32(h);
      if (off > cs - 8) return false;
      ssndPos = body + 8 + off;
      ssndLen = cs - 8 - off;
    }
    uint32_t next = body + cs + (cs & 1);
    if (next <= pos) break;
    pos = next;
  }
  if (!gotComm || !ssndPos) return false;
  o->be = memcmp(o->comp, "sowt", 4) != 0;
  o->kind = !memcmp(o->comp, "fl32", 4) || !memcmp(o->comp, "FL32", 4) ? PK_FLOAT : PK_INT;   // step111
  int fb = o->ch * ((o->bits + 7) / 8);
  if (fb <= 0) return false;
  uint64_t want = (uint64_t)o->frames * fb;
  uint32_t bytes = want < ssndLen ? (uint32_t)want : ssndLen;
  o->start = ssndPos;
  o->bytes = bytes - bytes % fb;
  return true;
}

// step111: 鳴らせる形かは pcmWhy、16bit ステレオにするのは pcmTo16St(WAV と共通。aiffWhy・aiffTo16 はやめた)

// File から読む(parseAiff 用)
int aiffFileRead(void* ctx, uint32_t pos, uint8_t* buf, int n) {
  File* f = (File*)ctx;
  if (!f->seek(pos)) return 0;
  return f->read(buf, n);
}

// 開いた AIFF の頭を読んで、dataStart・dataSize・wavBits・curRate・wavBE を決める
bool parseAiff(File& f) {
  AiffFmt a;
  if (!aiffParse(aiffFileRead, &f, f.size(), &a)) { Serial.println("AIFF ファイルではありません(COMM・SSND が無い)"); return false; }
  Serial.printf("AIFF: %s ch=%d rate=%lu bits=%d 組 %lu\n", a.comp, a.ch, (unsigned long)a.rate, a.bits, (unsigned long)a.frames);
  return pcmSetCur(a, "AIFF");         // step111: WAV と共通
}

// ---------------- MP3 ----------------

// MPEG1 Layer III のビットレート表(kbps)
const uint16_t MP3_KBPS[16] = { 0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0 };

uint32_t readBE32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

// 4バイトがMPEG1 Layer III / 44.1kHz か 48kHz のフレームヘッダならビットレート(kbps)を返す。違えば0。
// rate が nullptr でなければ、サンプリング周波数を入れる(step16)
int mp3HeaderKbps(const uint8_t* h, uint32_t* rate) {
  if (h[0] != 0xFF || (h[1] & 0xE0) != 0xE0) return 0;
  int version = (h[1] >> 3) & 3;     // 3 = MPEG1
  int layer   = (h[1] >> 1) & 3;     // 1 = Layer III
  int brIdx   = h[2] >> 4;
  int srIdx   = (h[2] >> 2) & 3;     // 0 = 44.1kHz、1 = 48kHz(MPEG1のとき)
  if (version != 3 || layer != 1) return 0;
  if (srIdx != 0 && !(srIdx == 1 && rsReady)) return 0;
  if (rate) *rate = srIdx == 0 ? 44100 : 48000;
  return MP3_KBPS[brIdx];
}

// MP3を解析して dataStart / dataSize / totalPcm を求める
//   ・先頭のID3v2タグと末尾のID3v1タグを除く
//   ・最初のフレームを探し、MPEG1 Layer III / 44.1kHz か確かめる
//   ・XingまたはInfoヘッダがあれば総フレーム数から、無ければビットレートから曲の長さを求める
bool parseMp3(File &f) {
  uint32_t fileSize = f.size();
  uint32_t start = 0;
  uint8_t id3[10];
  if (f.read(id3, 10) == 10 && !memcmp(id3, "ID3", 3)) {
    uint32_t sz = ((uint32_t)(id3[6] & 0x7F) << 21) | ((uint32_t)(id3[7] & 0x7F) << 14) |
                  ((uint32_t)(id3[8] & 0x7F) << 7)  |  (uint32_t)(id3[9] & 0x7F);
    start = 10 + sz + ((id3[5] & 0x10) ? 10 : 0);   // フッター付きなら+10
    Serial.printf("ID3v2タグ %lu バイトを飛ばします\n", (unsigned long)start);
  }
  uint32_t end = fileSize;
  if (fileSize >= start + 128) {
    uint8_t tag[3];
    f.seek(fileSize - 128);
    if (f.read(tag, 3) == 3 && !memcmp(tag, "TAG", 3)) end -= 128;
  }

  // 最初のフレームを探す(タグの後ろに余計なデータがあっても64KBまでは探す)
  uint8_t* scan = ioBuf;
  const size_t scanSize = sizeof(ioBuf);
  uint32_t frameStart = 0;
  int kbps = 0;
  bool found = false;
  for (uint32_t base = start; !found && base < end && base < start + 65536; base += scanSize - 3) {
    f.seek(base);
    size_t n = f.read(scan, scanSize);
    if (n < 4) break;
    for (size_t i = 0; i + 4 <= n; i++) {
      uint32_t rate = 44100;
      int k = mp3HeaderKbps(scan + i, &rate);
      if (k == 0) continue;
      // 偶然 0xFF 0xFx が並んだだけかもしれないので、次のフレームの位置にもヘッダがあるか確かめる
      int pad = (scan[i + 2] >> 1) & 1;
      uint32_t frameLen = 144000UL * k / rate + pad;
      curRate = rate;
      uint8_t next[4];
      f.seek(base + i + frameLen);
      if (f.read(next, 4) == 4 && mp3HeaderKbps(next, nullptr) == 0) continue;
      frameStart = base + i;
      kbps = k;
      found = true;
      break;
    }
  }
  if (!found) {
    Serial.println("MP3のフレームが見つかりません(MPEG1 Layer III / 44.1kHz・48kHz のみ対応)");
    return false;
  }

  // Xing / Info ヘッダ(VBRの総フレーム数)を読む
  // step42: LAME タグ(頭と終わりの詰め物の長さ)も読むので、200 バイト読む(ioBuf を使う。フレームを探すのはもう終わっている)
  const uint8_t* fh = ioBuf;
  f.seek(frameStart);
  uint32_t frames = 0;
  mp3OpenSkip = MP3_SKIP_FRAMES * MP3_SAMPLES_PER_FRAME;   // タグが無ければ今まで通り: 頭の 2フレームを捨て、終わりは落とさない
  mp3Hold = 0;
  size_t fhLen = f.read(ioBuf, 200);
  if (fhLen >= 4 + 32 + 12) {
    int mono = (fh[3] >> 6) == 3;
    const uint8_t* x = fh + 4 + (mono ? 17 : 32);   // サイド情報の後ろ
    if ((!memcmp(x, "Xing", 4) || !memcmp(x, "Info", 4)) && (readBE32(x + 4) & 1)) {
      frames = readBE32(x + 8);
    }
    int gapDelay = 0, gapPad = 0;
    if (mt::lameGaps(fh, fhLen, &gapDelay, &gapPad)) {
      // 頭: Xing / Info のフレーム自身(1152)+ delay + デコーダの遅れ(529)。終わり: padding - 529
      mp3OpenSkip = mt::FRAME_SAMPLES + gapDelay + mt::DECODER_DELAY;
      mp3Hold = gapPad > mt::DECODER_DELAY ? gapPad - mt::DECODER_DELAY : 0;
      Serial.printf("MP3 の詰め物: 頭 %d 終わり %d サンプル(LAME タグ)→ 頭 %lu・終わり %lu サンプルを落とします\n",
                    gapDelay, gapPad, (unsigned long)mp3OpenSkip, (unsigned long)mp3Hold);
    }
  }

  dataStart = frameStart;
  dataSize  = end - frameStart;
  if (frames > 0) {
    uint64_t pcmFrames = (uint64_t)frames * MP3_SAMPLES_PER_FRAME;
    if (curRate == 48000) pcmFrames = rs48::outFrames(pcmFrames);   // step16: 44.1kHz にした後の長さ
    totalPcm = (uint32_t)(pcmFrames * 4);
  } else {
    // CBRとみなす: 秒数 = バイト数 * 8 / (kbps * 1000)
    totalPcm = (uint32_t)((uint64_t)dataSize * 8 * BYTES_PER_SEC / ((uint64_t)kbps * 1000));
  }
  Serial.printf("MP3: %luHz start=%lu size=%lu %dkbps %s 約%lu秒\n",
                (unsigned long)curRate, (unsigned long)dataStart, (unsigned long)dataSize, kbps,
                frames > 0 ? "(Xing)" : "(CBR)", (unsigned long)(totalPcm / BYTES_PER_SEC));
  return true;
}

// ---------------- 再生 ----------------

// step42: MP3 のデコーダに残っているデータを捨て、これから skip サンプル捨てるようにする(曲を開いた・飛んだとき。読み込みタスクから)
void mp3Restart(uint32_t skip) {
  mp3.resetInput();
  mt::start(skip, mp3Hold);
  mp3Drained = false;
}

// step42: mp3trim が出す音を積む
bool mp3Emit(const int16_t* lr, size_t frames) {
  return pushAudio((const uint8_t*)lr, frames * 4);
}

// ---------------- step95: タグが無い曲の大きさを本体で測って覚える ----------------
// 測るのは読み込みタスクだけ。ldLoad は読み込みタスクを始める前に setup から
// step96: 充電中にまとめて測るタスク(lsTask)も覚えた値の表と loudness.txt を使うので、ldLock の中で触る
const char* LD_DIR  = "/.player";
const char* LD_FILE = "/.player/loudness.txt";
const int   LD_MAX  = 4000;            // 覚えておく曲の数(1件 16 バイト、PSRAM)
LdEntry* ldTable = nullptr;
int      ldCount = 0;
void*    ldWork = nullptr;             // loudness.cpp の作業用
ld::Meter ldMeter;                     // step96: 再生しながら測るはかり
SemaphoreHandle_t ldLock = nullptr;    // step96: 表と loudness.txt(読み込みタスクと lsTask)
bool     ldOn = false;                // 今の曲を測っている(飛んだら false)
bool     ldKnown = false;              // step103: 今の曲はもう覚えている(測らない)
volatile bool ldFeedOn = true;         // step103: false なら測らない(シリアル ldfeed 0。重さを比べる用、覚えない)
volatile uint32_t ldSkipHeavy = 0;     // step104: 速さ・高さを変えていたので測らなかった曲の数(この起動で)
String   ldPath;                       // 今の曲
uint32_t ldSize = 0;                   // 今の曲のファイルの大きさ
uint32_t ldExpect = 0;                 // 今の曲の、元の周波数でのフレーム数の見込み
volatile uint32_t ldSaved = 0;         // この起動で覚えた曲の数

// パスの名前(大文字・小文字は区別しない。FAT と同じ)から 32bit の番号を作る(FNV-1a)
uint32_t ldHash(const char* s) {
  uint32_t h = 2166136261u;
  for (; *s; s++) { h ^= (uint8_t)tolower((unsigned char)*s); h *= 16777619u; }
  return h;
}

int ldFind(uint32_t hash, uint32_t size) {   // ldLock の中で呼ぶ(ldLoad は 1人だけなので要らない)
  if (!ldTable) return -1;
  for (int i = ldCount - 1; i >= 0; i--) if (ldTable[i].hash == hash && ldTable[i].size == size) return i;
  return -1;
}

// step96: 覚えた値を取り出す(どのタスクからでも)
bool ldGet(uint32_t hash, uint32_t size, LdEntry* out) {
  if (!ldTable || !ldLock) return false;
  xSemaphoreTake(ldLock, portMAX_DELAY);
  int i = ldFind(hash, size);
  if (i >= 0) *out = ldTable[i];
  xSemaphoreGive(ldLock);
  return i >= 0;
}

void ldPut(uint32_t hash, uint32_t size, float gain, float peak) {
  if (!ldTable) return;
  int i = ldFind(hash, size);
  if (i < 0) {
    if (ldCount >= LD_MAX) {           // いっぱい: 一番古いものを捨てる
      memmove(&ldTable[0], &ldTable[1], sizeof(LdEntry) * (ldCount - 1));
      ldCount--;
    }
    i = ldCount++;
  }
  ldTable[i] = { hash, size, gain, peak };
}

void ldLoad() {
  ldTable = (LdEntry*)heap_caps_malloc(sizeof(LdEntry) * LD_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  ldWork = heap_caps_malloc(ld::Meter::workBytes(), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  ldLock = xSemaphoreCreateMutex();
  if (!ldTable || !ldWork || !ldLock) { Serial.println("大きさを測る: メモリが足りないので使いません"); return; }
  File f = SD.open(LD_FILE);
  if (f) {
    char line[320];
    while (f.available()) {
      size_t n = f.readBytesUntil('\n', line, sizeof(line) - 1);
      line[n] = 0;
      if (n > 0 && line[n - 1] == '\r') line[n - 1] = 0;
      // ゲイン(dB)\tピーク\t大きさ\tパス
      char* t1 = strchr(line, '\t');
      char* t2 = t1 ? strchr(t1 + 1, '\t') : nullptr;
      char* t3 = t2 ? strchr(t2 + 1, '\t') : nullptr;
      if (!t3 || t3[1] != '/') continue;
      *t1 = *t2 = *t3 = 0;
      float g = strtof(line, nullptr), pk = strtof(t1 + 1, nullptr);
      uint32_t sz = strtoul(t2 + 1, nullptr, 10);
      if (!(g > -60 && g < 60) || !(pk >= 0 && pk < 10)) continue;
      ldPut(ldHash(t3 + 1), sz, g, pk);
    }
    f.close();
  }
  Serial.printf("大きさを測る: 覚えている曲 %d 件\n", ldCount);
}

// step96: 測った値を表に入れて、loudness.txt の終わりに足す(どのタスクからでも)。書けたら true
bool ldSave(const char* path, uint32_t size, float gain, float peak) {
  if (!ldTable || !ldLock) return false;
  xSemaphoreTake(ldLock, portMAX_DELAY);
  ldPut(ldHash(path), size, gain, peak);
  if (!SD.exists(LD_DIR)) SD.mkdir(LD_DIR);
  File f;
  for (int t = 0; t < 10 && !f; t++) { // 開けないとき(ほかのファイルを開いているとき)は少し待ってやり直す
    f = SD.open(LD_FILE, FILE_APPEND);
    if (!f) vTaskDelay(pdMS_TO_TICKS(20));
  }
  char num[48];
  int k = snprintf(num, sizeof(num), "%.2f\t%.5f\t%lu\t", gain, peak, (unsigned long)size);
  size_t len = strlen(path);
  bool ok = f && f.write((const uint8_t*)num, k) == (size_t)k && f.write((const uint8_t*)path, len) == len && f.write('\n') == 1;
  if (f) f.close();
  if (ok) ldSaved++;
  xSemaphoreGive(ldLock);
  return ok;
}

// 曲を開いたとき(頭から読む)
// step103: もう覚えている曲は測らない(ldKnown)。ldFeedOn = false(シリアル ldfeed 0)なら一切測らない(重さを比べる用)
void ldStart(const String& path) {
  ldOn = false;
  ldKnown = false;
  if (!ldWork || !ldTable) return;
  ldPath = path;
  ldSize = audioFile.size();
  LdEntry e;
  if (ldGet(ldHash(ldPath.c_str()), ldSize, &e)) { ldKnown = true; return; }   // 覚えている: 測らない(rgRead が値を使う)
  if (!ldFeedOn) return;
  ldExpect = (uint32_t)((uint64_t)(totalPcm / 4) * curRate / 44100);
  ldMeter.begin(ldWork, curRate);
  ldOn = true;
}

// 途中へ飛んだ: この曲は覚えない
void ldStop() {
  if (ldOn) Serial.println("大きさを測る: 途中へ飛んだので、この曲は測りません");
  ldOn = false;
}

// 曲の最後まで読んだ(読み込みタスクから。1曲に 1回)
void ldFinish() {
  if (!ldOn) return;
  ldOn = false;
  float lufs, peak;
  uint64_t got = ldMeter.frames();
  if (decodeError || ldExpect == 0 || got * 10 < (uint64_t)ldExpect * 9 || !ldMeter.result(&lufs, &peak)) {
    Serial.printf("大きさを測る: 覚えません(%llu / %lu フレーム%s)\n", (unsigned long long)got, (unsigned long)ldExpect,
                  decodeError ? "、壊れた所あり" : "");
    return;
  }
  float gain = ld::REF_LUFS - lufs;
  bool ok = ldSave(ldPath.c_str(), ldSize, gain, peak);
  Serial.printf("大きさを測る: %.2f LUFS ピーク %.3f → %+.2fdB %s\n", lufs, peak, gain, ok ? "(覚えた)" : "(SD に書けませんでした)");
}

// ---------------- step96: 充電中に、まだ測っていない曲をまとめて測る(lsTask) ----------------
// ・USB 給電で、一時停止(または曲が無い)で、ボタンを LS_IDLE_MS 押していないときだけ動く。どれかが崩れたらすぐやめる
//   (途中だった曲は、次にまた頭から測る)。目録を作っている間・出力先を切り替えている間も動かない
// ・どの曲を測るかは目録(/.catalog/catalog.bin)の順。目録が無ければ何もしない
// ・タグ(ReplayGain)がある曲・もう覚えた曲は飛ばす。MP3・WAV・FLAC。デコーダは再生とは別に持つ(PSRAM)
// ・ファイルは開いたままにしない(SD_MAX_FILES = 2 で、再生の曲と loop の分がある)。LS_CACHE ずつ「開く・読む・閉じる」
// ・測っている間は、自動で電源を切らない(updateAutoOff)
const uint32_t LS_IDLE_MS  = 30000;    // ボタンを押してからこれだけたったら始める
const uint32_t LS_CACHE    = 32768;    // 1回に読む量
const uint32_t LS_MP3_IN   = 8192;     // MP3 のデコーダに渡す所
const int      LS_PCM_FRAMES = 1152;   // 1回に測る組の数(MP3 の 1フレーム)
const int      LS_TRIES    = 3;        // 開けない・途中でやめた が続いたら、この起動ではその曲を飛ばす

volatile bool     lsActive = false;    // 今測っている(updateAutoOff・シリアル)
volatile uint32_t lsIdx = 0, lsTotal = 0;   // 目録の何曲目まで見たか / 全部の曲
volatile uint32_t lsDone = 0, lsTagged = 0, lsKnown = 0, lsBad = 0, lsStopped = 0, lsShort = 0;   // この起動で 測った / タグあり / 覚えていた / 測れない / 途中でやめた / 3秒より短い・無音
volatile uint32_t lsMs = 0, lsAudioMs = 0;  // 測るのにかかった時間 / 測った曲の長さの合計
String            lsNow;                // 今測っている曲(シリアル用。lsTask だけが書く)
TaskHandle_t      lsHandle = nullptr;

const char* lsWhy = "";                // 最後にやめた・失敗した理由(シリアル用)
volatile bool m4aTesting = false;      // 0163: m4atest の間は測らない(どちらも SD を開くので、再生の曲と合わせて 3つになる)

const uint32_t LS_BT_QUIET_MS = 10000;   // step121: BT がつながってから、まとめて測るを始めるまで
bool lsAllowed() {
  const char* w = nullptr;
  if (!usbPowered()) w = "USB でない";
  else if (!(paused || noPlayable)) w = "再生中";
  else if (millis() - lastInputAt < LS_IDLE_MS) w = "ボタン";
  else if (catState != 0) w = "目録を作っている";
  else if (m4aTesting) w = "M4A の試験";
  else if (jktJob.state != 0 || (screen == SCR_LIST && listKind == L_JACKET)) w = "ジャケット";   // step163
  else if (modeReq >= 0) w = "出力の切り替え";
  else if (casActive || casWind != 0) w = "巻き戻し・早送り";   // step166
  else if (readerStop || !ldTable || !ldLock) w = "止める";
  // step121: BT がつなぐ途中・つながって LS_BT_QUIET_MS の間は休む(その間は内蔵 RAM が一時的に 約20KB 減る。runner 0209 で
  //   まとめて測るの最中につながると最小 12676)。休むと lsTask は 0.2秒以内に後片付けをして消え、内蔵 RAM を返す
  else if (a2dp_source.connecting() || btLsConnecting) w = "BT をつないでいる";
  else if (btLsConnAt && millis() - btLsConnAt < LS_BT_QUIET_MS) w = "BT がつながった直後";
  if (w) lsWhy = w;
  return w == nullptr;
}

// step158: お気に入りのファイルを使う間、まとめて測るタスクを止める(開けるファイルは 2個までで、曲が 1つ開いている)
bool favSdBusy() { return lsHandle != nullptr; }
bool favSdLock() {
  m4aTesting = true;
  uint32_t t0 = millis();
  while (lsHandle && millis() - t0 < 2000) vTaskDelay(pdMS_TO_TICKS(10));
  if (!lsHandle) return true;
  m4aTesting = false;
  return false;
}
void favSdUnlock() { m4aTesting = false; }

int lsRead(void* ctx, uint32_t pos, uint8_t* buf, int n) {
  LsFile* f = (LsFile*)ctx;
  if (n <= 0 || pos >= f->size) return 0;
  if ((uint32_t)n > f->size - pos) n = (int)(f->size - pos);
  int got = 0;
  while (got < n) {
    uint32_t p = pos + got;
    if (p < f->cPos || p >= f->cPos + f->cLen) {   // cache に無い: 開いて、読んで、閉じる
      if (jktBusy && jktQuit()) return got;      // step163: ジャケットを作る間は、音のバッファとボタンを見てから(Ogg の長いタグ)
      File h;
      for (int t = 0; t < 25 && !h; t++) {
        h = SD.open(f->path);
        if (!h) vTaskDelay(pdMS_TO_TICKS(20));
      }
      if (!h) { f->fail = true; lsWhy = "開けない"; if (jktBusy) jktAbort = true; return got; }
      f->cPos = p;
      f->cLen = 0;
      if (h.seek(p)) {
        int k = h.read(f->cache, LS_CACHE);
        f->cLen = k > 0 ? (uint32_t)k : 0;
      }
      h.close();
      if (f->cLen == 0) { f->fail = true; lsWhy = "読めない"; return got; }
    }
    uint32_t k = f->cPos + f->cLen - p;
    if (k > (uint32_t)(n - got)) k = n - got;
    memcpy(buf + got, f->cache + (p - f->cPos), k);
    got += k;
  }
  return got;
}

// 結果: 1 = 測れた、0 = 測れない(形式・壊れている)、-1 = やめた(また今度)、-2 = 開けない
int lsMp3(LsTools& T, LsFile& F) {
  uint32_t pos = 0;
  uint8_t h[10];
  if (lsRead(&F, 0, h, 10) == 10 && h[0] == 'I' && h[1] == 'D' && h[2] == '3') {   // 頭の ID3v2 を飛ばす
    pos = 10 + (((uint32_t)(h[6] & 0x7F) << 21) | ((uint32_t)(h[7] & 0x7F) << 14) | ((uint32_t)(h[8] & 0x7F) << 7) | (h[9] & 0x7F));
    if (h[5] & 0x10) pos += 10;
  }
  if (F.fail) return -2;
  int len = 0, sr = -1, errors = 0;
  uint32_t junk = 0;
  bool eof = false, started = false;
  uint8_t* p = T.in;
  for (uint32_t frames = 0;; frames++) {
    if (!lsAllowed()) return -1;            // 1フレームごとに見る(再生を始めたらすぐ譲る)
    if (len < 2048 && !eof) {          // 足す
      memmove(T.in, p, len);
      p = T.in;
      int k = lsRead(&F, pos, T.in + len, LS_MP3_IN - len);
      if (F.fail) return -2;
      if (k <= 0) eof = true;
      pos += k > 0 ? k : 0;
      len += k > 0 ? k : 0;
    }
    if (len < 4) break;
    // 再生と同じく、MPEG1 Layer III で周波数が同じフレームの頭だけを渡す(偽の頭で mainBuf の外へ書かないように)
    int br = p[2] >> 4, s = (p[2] >> 2) & 3;
    bool ok = p[0] == 0xFF && (p[1] & 0xFE) == 0xFA && br >= 1 && br <= 14 && s <= 1 && (sr < 0 || s == sr);
    if (!ok) {
      p++;
      len--;
      if (++junk > 512 * 1024) break;  // 音声が見つからない
      continue;
    }
    junk = 0;
    uint8_t* before = p;
    int rc = MP3Decode(T.mp3, &p, &len, T.pcm, 0);
    if (rc == ERR_MP3_NONE) {
      MP3FrameInfo fi;
      MP3GetLastFrameInfo(T.mp3, &fi);
      if (fi.bitsPerSample != 16 || fi.nChans < 1 || fi.nChans > 2 || (fi.samprate != 44100 && fi.samprate != 48000)) return 0;
      if (!started) {
        sr = s;
        T.meter.begin(T.work, fi.samprate);
        started = true;
      }
      int n = fi.outputSamps / fi.nChans;
      if (n > LS_PCM_FRAMES) n = LS_PCM_FRAMES;
      if (fi.nChans == 1) for (int i = n; i-- > 0;) { T.pcm[i * 2] = T.pcm[i]; T.pcm[i * 2 + 1] = T.pcm[i]; }
      T.meter.feed(T.pcm, n);
    } else if (rc == ERR_MP3_INDATA_UNDERFLOW) {
      if (eof) break;                  // ファイルの終わり。そうでなければ 2048 バイトあってもフレームが入らない = 偽の頭
      if (p == before) { p++; len--; }
    } else if (rc != ERR_MP3_MAINDATA_UNDERFLOW) {
      if (++errors > 50) return 0;     // 壊れた所が多い
      if (p == before) { p++; len--; }
    }
  }
  return started ? 1 : 0;
}

// step164: FLAC のデコードした音 off〜off+k を 16bit ステレオにする。3ch 以上は、メモリ(PSRAM)を行ったり来たりしないように
//   64 サンプルずつ、チャンネルごとに足す
void flacTo16St(const fl::Decoder& d, int ch, int bits, const dm::Mix& mx, int off, int k, int16_t* o) {
  int sh = bits - 16;
  if (ch <= 2) {
    const int32_t* a = d.ch(0) + off;
    const int32_t* b = ch == 2 ? d.ch(1) + off : a;
    for (int i = 0; i < k; i++) { o[i * 2] = (int16_t)(a[i] >> sh); o[i * 2 + 1] = (int16_t)(b[i] >> sh); }
    return;
  }
  const int N = 64;
  int32_t l[N], r[N];
  for (int at = 0; at < k; at += N) {
    int m = k - at < N ? k - at : N;
    memset(l, 0, sizeof(l));
    memset(r, 0, sizeof(r));
    for (int c = 0; c < ch; c++) {
      const int32_t* x = d.ch(c) + off + at;
      int32_t gl = mx.l[c], gr = mx.r[c];
      if (gl) for (int i = 0; i < m; i++) l[i] += (x[i] >> sh) * gl;
      if (gr) for (int i = 0; i < m; i++) r[i] += (x[i] >> sh) * gr;
    }
    for (int i = 0; i < m; i++) { o[(at + i) * 2] = dm::out(l[i]); o[(at + i) * 2 + 1] = dm::out(r[i]); }
  }
}

int lsFlac(LsTools& T, LsFile& F) {
  fl::StreamInfo si;
  uint8_t w[64];
  if (!fl::parseInfo(lsRead, &F, F.size, &si, w)) return F.fail ? -2 : 0;
  if (si.channels < 1 || si.channels > fl::MAX_CH || (si.bits != 16 && si.bits != 24) || si.rate < 8000) return 0;
  if (!T.flac->open(lsRead, &F, F.size, si)) return F.fail ? -2 : 0;
  T.meter.begin(T.work, si.rate);
  dm::Mix mx;
  dm::init(mx, si.channels, 0);        // step164
  if (si.channels > 2) T.flac->skipCh = dm::unused(mx);
  for (uint32_t k = 0;; k++) {
    if (!lsAllowed()) return -1;
    int n = T.flac->next();
    if (F.fail) return -2;
    if (n == 0) break;
    if (n < 0) return 0;
    for (int off = 0; off < n;) {
      int m = n - off < LS_PCM_FRAMES ? n - off : LS_PCM_FRAMES;
      flacTo16St(*T.flac, si.channels, si.bits, mx, off, m, T.pcm);   // step164
      T.meter.feed(T.pcm, m);
      off += m;
    }
  }
  return T.flac->errors > 50 ? 0 : 1;
}

// step97: M4A(m4a::Decoder をもう 1つ)
int lsM4a(LsTools& T, LsFile& F) {
  if (!T.m4a) { lsWhy = "M4A のデコーダーが無い"; return 0; }   // 0161: 理由が前のまま出ていたので、どれも書く
  m4a::Info si;
  if (!m4a::parseInfo(lsRead, &F, F.size, &si)) {
    if (F.fail) return -2;
    lsWhy = "M4A の入れ物が読めない";
    return 0;
  }
  bool ok = T.m4a->open(lsRead, &F, F.size, si);
  if (F.fail) { T.m4a->close(); return -2; }
  if (!ok) { lsWhy = T.m4a->why; return 0; }
  int ch = T.m4a->channels();
  T.meter.begin(T.work, T.m4a->rate());
  int r = 1;
  for (;;) {
    if (!lsAllowed()) { r = -1; break; }
    int n = T.m4a->next();
    if (F.fail) { r = -2; break; }
    if (n == 0) break;
    if (n < 0) { r = 0; break; }
    const int16_t* p = T.m4a->pcm();
    for (int off = 0; off < n;) {
      int m = n - off < LS_PCM_FRAMES ? n - off : LS_PCM_FRAMES;
      if (ch == 2) memcpy(T.pcm, p + off * 2, m * 4);
      else for (int i = 0; i < m; i++) { T.pcm[i * 2] = p[off + i]; T.pcm[i * 2 + 1] = p[off + i]; }
      T.meter.feed(T.pcm, m);
      off += m;
    }
  }
  if (r == 1 && T.m4a->errors > 50) r = 0;
  T.m4a->close();
  return r;
}

// step106: Ogg Vorbis(ogv::Decoder をもう 1つ)。step107: Opus も同じ
int lsOgg(LsTools& T, LsFile& F) {
  if (!T.ogg) { lsWhy = "Ogg のデコーダーが無い"; return 0; }
  ogv::Info si;
  if (!ogv::parseInfo(lsRead, &F, F.size, &si)) {
    if (F.fail) return -2;
    lsWhy = "Ogg Vorbis・Opus として読めない";
    return 0;
  }
  bool ok = T.ogg->open(lsRead, &F, F.size);
  if (F.fail) { T.ogg->close(); return -2; }
  if (!ok) { lsWhy = T.ogg->why; return 0; }
  int ch = T.ogg->channels();
  T.meter.begin(T.work, T.ogg->rate());
  int r = 1;
  for (;;) {
    if (!lsAllowed()) { r = -1; break; }
    int n = T.ogg->next();
    if (F.fail) { r = -2; break; }
    if (n <= 0) break;
    const int16_t* p = T.ogg->pcm();
    for (int off = 0; off < n;) {
      int m = n - off < LS_PCM_FRAMES ? n - off : LS_PCM_FRAMES;
      if (ch == 2) memcpy(T.pcm, p + off * 2, m * 4);
      else for (int i = 0; i < m; i++) { T.pcm[i * 2] = p[off + i]; T.pcm[i * 2 + 1] = p[off + i]; }
      T.meter.feed(T.pcm, m);
      off += m;
    }
  }
  if (r == 1 && T.ogg->errors > 50) r = 0;
  T.ogg->close();
  return r;
}

int lsWav(LsTools& T, LsFile& F) {
  // step111: 形を調べるのは再生と同じ wavParseInfo・aiffParse・pcmWhy、16bit ステレオにするのも同じ pcmTo16St
  uint8_t h[12] = {};
  AiffFmt a;
  bool aiff = lsRead(&F, 0, h, 12) == 12 && !memcmp(h, "FORM", 4);   // step109: AIFF
  if (F.fail) return -2;
  if (!(aiff ? aiffParse(lsRead, &F, F.size, &a) : wavParseInfo(lsRead, &F, F.size, &a))) return F.fail ? -2 : 0;
  // step102: 形式を確かめる。step96〜101 は確かめておらず、32bit や 3ch 以上の WAV(osu の効果音など)で
  //   T.in(8192)より多く読み、後ろの PSRAM のブロックの頭を壊していた(runner 0168 で CORRUPT HEAP)
  static char why[48];
  const char* w = pcmWhy(a);
  if (w) {
    snprintf(why, sizeof(why), "%s(%dbit %dch %luHz)", w, a.bits, a.ch, (unsigned long)a.rate);
    lsWhy = why;
    return 0;
  }
  int fb = a.ch * ((a.bits + 7) / 8); // 1組のバイト数(step164: 1〜32)
  dm::Mix mx;
  dm::init(mx, a.ch, a.mask);          // step164
  // 1回に読む組の数: 読む大きさ(m × fb)も、直した後(m × 4)も T.in(8192)に入るように
  uint32_t per = (uint32_t)LS_MP3_IN / (fb > 4 ? fb : 4);
  if (per > (uint32_t)LS_PCM_FRAMES) per = LS_PCM_FRAMES;
  T.meter.begin(T.work, a.rate);
  uint8_t* raw = T.in;
  uint32_t start = a.start, bytes = a.bytes;
  while (bytes >= (uint32_t)fb) {
    if (!lsAllowed()) return -1;
    uint32_t m = bytes / fb;
    if (m > per) m = per;
    if (lsRead(&F, start, raw, m * fb) != (int)(m * fb)) return F.fail ? -2 : 0;
    pcmTo16St(raw, m * fb, a.ch, a.bits, a.kind, a.be, mx);
    memcpy(T.pcm, raw, m * 4);
    T.meter.feed(T.pcm, m);
    start += m * fb;
    bytes -= m * fb;
  }
  return 1;
}

// 1曲を測る。結果は lsMp3 と同じ
int lsMeasure(LsTools& T, const char* path, uint32_t size) {
  LsFile F = { path, size, T.cache, 0, 0, false };
  bool mp3 = endsWithNoCase(path, ".mp3"), flac = endsWithNoCase(path, ".flac"), wav = endsWithNoCase(path, ".wav") || isAiffName(path);   // step109
  bool m4 = endsWithNoCase(path, ".m4a");   // step97
  bool og = isOggName(path);   // step106
  if (!mp3 && !flac && !wav && !m4 && !og) return 0;
  tg::Gain g = {};
  if (flac)    fl::readGain(lsRead, &F, size, &g, T.tagWork);
  else if (m4) m4a::readGain(lsRead, &F, size, &g, T.tagWork);
  else if (og) ogv::readGain(lsRead, &F, size, &g, T.tagWork);
  else         tg::readGain(lsRead, &F, size, wav, &g, T.tagWork);
  if (F.fail) return -2;
  if (g.hasTrack || g.hasAlbum) return 2;   // タグがある: 測らない
  uint32_t t0 = millis();
  int r = mp3 ? lsMp3(T, F) : flac ? lsFlac(T, F) : m4 ? lsM4a(T, F) : og ? lsOgg(T, F) : lsWav(T, F);
  if (r != 1) return r;
  float lufs, peak;
  uint64_t n = T.meter.frames();
  uint32_t audioMs = (uint32_t)(n * 1000 / T.meter.rate());
  if (audioMs < 3000 || !T.meter.result(&lufs, &peak)) return 3;   // 短すぎる(効果音など)・無音
  float gain = ld::REF_LUFS - lufs;
  bool ok = ldSave(path, size, gain, peak);
  uint32_t ms = millis() - t0;
  lsMs = lsMs + ms;
  lsAudioMs = lsAudioMs + audioMs;
  Serial.printf("まとめて測る: %s %.2f LUFS ピーク %.3f → %+.2fdB(曲 %lu秒を %lu秒で。%.1f倍)%s\n", path, lufs, peak, gain,
                (unsigned long)(audioMs / 1000), (unsigned long)(ms / 1000), ms ? (float)audioMs / ms : 0.0f, ok ? "" : " SD に書けませんでした");
  if (!ok) lsWhy = "loudness.txt に書けない";
  return ok ? 1 : -2;
}

// step102: lsTask は測れる時だけ動く(使わない間はスタック 6KB を内蔵 RAM に持たない)。
//   loop の lsStartIfNeeded が作り、測れなくなったら(再生・ボタン・USB でない など)自分で後片付けをして消える。
//   続きの位置(lsIdx)と数はグローバルなので、次に作られたら続きから
volatile bool     lsAllSeen = false;   // 目録の曲を全部見た。目録を作り直す(catState != 0)まで作らない
volatile bool     lsNoMem   = false;   // メモリが足りなかった。この起動ではもう作らない
const uint32_t    LS_STACK  = 7168;    // step106: 6144 → 7168(stb_vorbis の分。runner 0183 で 6144 の残り 2980)
const uint32_t    LS_NEED_INTERNAL = 30000;   // step105: 内蔵 RAM がこれだけ空いているときだけ作る(使ったあと 約20KB 残る)。step106: スタックの分 +1000
uint32_t          lsLowMem  = 0;       // step105: 内蔵 RAM が足りず、作るのを見送った回数
volatile uint32_t lsRetryAt = 0;       // 目録が無かったとき、次に見に行く時刻(0 = いつでも)
uint32_t          lsStarts  = 0;       // この起動で作った回数(シリアル用)

void lsFreeTools(LsTools& T) {
  if (T.ogg)  { T.ogg->end(); delete T.ogg; T.ogg = nullptr; }   // step106
  if (T.m4a)  { T.m4a->end(); delete T.m4a; T.m4a = nullptr; }
  if (T.flac) { T.flac->end(); delete T.flac; T.flac = nullptr; }
  if (T.mp3)  { MP3FreeDecoder(T.mp3); T.mp3 = nullptr; }
  heap_caps_free(T.work);    T.work = nullptr;
  heap_caps_free(T.cache);   T.cache = nullptr;
  heap_caps_free(T.tagWork); T.tagWork = nullptr;
  heap_caps_free(T.in);      T.in = nullptr;
  heap_caps_free(T.pcm);     T.pcm = nullptr;
}

// loop から: 測れる時で、まだ動いていなければ作る
void lsStartIfNeeded() {
  if (lsHandle || lsNoMem || !ldTable || !ldLock) return;
  if (catState != 0) { lsAllSeen = false; lsIdx = 0; return; }   // 目録を作り直している: 終わったら頭から
  if (lsAllSeen) return;
  if (lsRetryAt && (int32_t)(millis() - lsRetryAt) < 0) return;
  if (!lsAllowed()) return;
  // step105: MP3 の作業用を内蔵 RAM に置いたので、BT がつながった一時停止で 約30KB しか空いていない。
  //   まとめて測るは内蔵 RAM を 約8.3KB 使う(runner 0179 で 25.9KB → 17.6KB)ので、使ったあとも 20KB 残るときだけ作る
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < LS_NEED_INTERNAL) { lsRetryAt = millis() + 30000; lsLowMem++; return; }
  lsRetryAt = 0;
  if (xTaskCreatePinnedToCore(lsTask, "loudScan", LS_STACK, NULL, 1, &lsHandle, 1) == pdPASS) lsStarts++;
  else { lsHandle = nullptr; lsRetryAt = millis() + 30000; }   // 内蔵 RAM が足りない: 30秒後にまた
}

void lsTask(void*) {
  LsTools T = {};
  T.work    = heap_caps_malloc(ld::Meter::workBytes(), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  T.cache   = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  T.tagWork = (uint8_t*)heap_caps_malloc(tg::WORK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  T.in      = (uint8_t*)heap_caps_malloc(LS_MP3_IN, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  T.pcm     = (int16_t*)heap_caps_malloc(LS_PCM_FRAMES * 2 * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  bool mem = T.work && T.cache && T.tagWork && T.in && T.pcm;
  if (mem && heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > 200000) {   // libhelix は取れないと止まるので、PSRAM の空きを先に見る
    T.mp3 = MP3InitDecoder();
    T.flac = new fl::Decoder();
    if (!T.flac->begin()) mem = false;
    if (mem && heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > 200000) {   // step97: M4A。取れなければ M4A だけ測らない
      T.m4a = new m4a::Decoder();
      if (!T.m4a->begin()) { T.m4a->end(); delete T.m4a; T.m4a = nullptr; }
    }
    if (mem && heap_caps_get_free_size(MALLOC_CAP_SPIRAM) > 200000 + ogv::WORK_BYTES) {   // step106: Ogg。取れなければ Ogg だけ測らない
      T.ogg = new ogv::Decoder();
      if (!T.ogg->begin()) { T.ogg->end(); delete T.ogg; T.ogg = nullptr; }
    }
  } else mem = false;
  Serial.printf("まとめて測る: M4A のデコーダー %s・Ogg のデコーダー %s(PSRAM 空き %u)\n", T.m4a ? "あり" : "なし(M4A は測らない)",
                T.ogg ? "あり" : "なし(Ogg は測らない)", (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));   // 0161: 確かめる
  if (!mem || !T.mp3) {
    Serial.println("まとめて測る: メモリが足りないので使いません");
    lsFreeTools(T);
    lsNoMem = true;
    lsHandle = nullptr;
    vTaskDelete(nullptr);
  }
  static bool noCatShown = false;      // step102: タスクを作り直しても 1回だけ出す
  uint8_t* catBuf = nullptr;
  cat::View v;
  uint8_t tries = 0;
  for (;;) {
    if (catState != 0) {               // 目録を作り直している: 終わったら頭から(step102: 終わって作り直されてから)
      lsIdx = 0;
      break;
    }
    if (!lsAllowed()) {
      if (lsActive) Serial.printf("まとめて測る: やめました(%s。%lu / %lu 曲まで見た)\n", lsWhy, (unsigned long)lsIdx, (unsigned long)lsTotal);
      break;                           // step102: 待たずに消える(また測れるようになったら loop が作る)
    }
    if (!catBuf) {
      uint32_t n = (uint32_t)catReadFileAll(CAT_FILE, &catBuf, CAT_OLD_MAX);
      if (!n || !cat::open(v, catBuf, n)) {
        if (catBuf) { heap_caps_free(catBuf); catBuf = nullptr; }
        if (!noCatShown) Serial.println("まとめて測る: 目録が無いか読めないので測れません(30秒ごとに見直す)");
        noCatShown = true;
        lsRetryAt = millis() + 30000;
        break;
      }
      noCatShown = false;
      lsTotal = v.nTracks;
      if (lsIdx > lsTotal) lsIdx = 0;
    }
    if (lsIdx >= lsTotal) {            // 全部見た
      Serial.printf("まとめて測る: 全部見ました(測った %lu・タグあり %lu・覚えていた %lu・短い %lu・測れない %lu)\n", (unsigned long)lsDone,
                    (unsigned long)lsTagged, (unsigned long)lsKnown, (unsigned long)lsShort, (unsigned long)lsBad);
      lsAllSeen = true;                // 目録を作り直したら、また頭から(lsStartIfNeeded が lsAllSeen を下ろす)
      lsIdx = 0;
      break;
    }
    cat::Track t;
    if (!cat::track(v, lsIdx, t)) { lsIdx = lsIdx + 1; continue; }
    String path = cat::dirPath(v, t.dir);
    if (!path.endsWith("/")) path += "/";
    path += t.name;
    LdEntry e;
    if (ldGet(ldHash(path.c_str()), t.size, &e)) { lsKnown = lsKnown + 1; lsIdx = lsIdx + 1; tries = 0; continue; }
    if (!lsActive) {
      lsActive = true;
      Serial.printf("まとめて測る: 始めます(%lu / %lu 曲目から)\n", (unsigned long)lsIdx + 1, (unsigned long)lsTotal);
    }
    lsNow = path;
    int r = lsMeasure(T, path.c_str(), t.size);
    lsNow = String();
    stkSize[STK_LS] = LS_STACK;          // step114
    { String lb = String(" ") + path.substring(path.lastIndexOf('.') + 1) + " を測った"; stkWatch(STK_LS, lb.c_str()); }
    if (r == 1) lsDone = lsDone + 1;
    else if (r == 2) lsTagged = lsTagged + 1;
    else if (r == 3) lsShort = lsShort + 1;   // 3秒より短い(効果音など)・無音: 覚えない
    else if (r == 0) { lsBad = lsBad + 1; Serial.printf("まとめて測る: 測れません(%s) %s\n", lsWhy, path.c_str()); }
    else {
      lsStopped = lsStopped + 1;
      if (++tries < LS_TRIES) {        // また今度、この曲から
        vTaskDelay(pdMS_TO_TICKS(r == -2 ? 2000 : 100));
        continue;
      }
      Serial.printf("まとめて測る: 何度もやめたので飛ばします(%d %s・%lu バイト) %s\n", r, lsWhy, (unsigned long)t.size, path.c_str());
    }
    tries = 0;
    lsIdx = lsIdx + 1;
  }
  // step102: 後片付けをして消える
  lsActive = false;
  if (catBuf) heap_caps_free(catBuf);
  lsFreeTools(T);
  lsHandle = nullptr;
  vTaskDelete(nullptr);
}

// ---------------- step57: 音量をそろえる(ReplayGain) ----------------
tg::Gain rgCur = {};                 // 今の曲の値(読み込みタスクが書く)
uint8_t* rgWork = nullptr;             // tags.cpp の作業用(loop の tagWork とは別)
volatile int32_t rgQ = 4096;           // かける倍率(4096 = 1倍)
float    rgDb = 0;                     // 今かけている dB

// 今の設定と曲の値から倍率を決める
void rgCompute() {
  float db = 0, peak = 0;
  if (setRg != 0) {
    bool album = setRg == 2;
    if (album && rgCur.hasAlbum) { db = rgCur.album; peak = rgCur.albumPeak; }
    else if (rgCur.hasTrack)     { db = rgCur.track; peak = rgCur.trackPeak; }
    else if (rgCur.hasAlbum)     { db = rgCur.album; peak = rgCur.albumPeak; }
  }
  if (db < -24) db = -24;
  if (db > 12) db = 12;
  if (db > 0) {                        // 上げるときは音が割れない所まで。ピークが分からなければ上げない
    if (peak <= 0) db = 0;
    else {
      float room = -20.0f * log10f(peak);
      if (db > room) db = room > 0 ? room : 0;
    }
  }
  rgDb = db;
  rgQ = (int32_t)lroundf(powf(10.0f, db / 20.0f) * 4096.0f);
}

// 開いた曲の値を読む(読み込みタスクから。このあと呼んだ側がファイルの位置を戻す)
void rgRead(File& f) {
  if (!rgWork) rgWork = (uint8_t*)heap_caps_malloc(tg::WORK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (rgWork && curIsFlac) fl::readGain(tagReadFile, &f, f.size(), &rgCur, rgWork);   // step63
  else if (rgWork && curIsM4a) m4a::readGain(tagReadFile, &f, f.size(), &rgCur, rgWork);   // step97
  else if (rgWork && curIsOgg) ogv::readGain(tagReadFile, &f, f.size(), &rgCur, rgWork);   // step106
  else if (rgWork) tg::readGain(tagReadFile, &f, f.size(), !curIsMp3, &rgCur, rgWork);
  else memset(&rgCur, 0, sizeof(rgCur));
  bool measured = false;
  if (!rgCur.hasTrack && !rgCur.hasAlbum) {   // step95: タグが無い: 本体で測って覚えた値を使う
    LdEntry e;
    if (ldKnown && ldGet(ldHash(ldPath.c_str()), ldSize, &e)) {   // ldStart は openTrack でこの前に呼んである(step103: 覚えている曲は ldKnown)
      rgCur.track = e.gain;
      rgCur.trackPeak = e.peak;
      rgCur.hasTrack = true;
      measured = true;
    }
  }
  rgCompute();
  if (measured)
    Serial.printf("音量をそろえる: 本体で測った値 %.2fdB ピーク %.3f → %.2fdB(%s)\n", rgCur.track, rgCur.trackPeak, rgDb, RG_NAMES[setRg]);
  else if (rgCur.hasTrack || rgCur.hasAlbum)
    Serial.printf("音量をそろえる: 曲 %s%.2fdB アルバム %s%.2fdB ピーク %.3f / %.3f → %.2fdB(%s)\n", rgCur.hasTrack ? "" : "なし ", rgCur.track,
                  rgCur.hasAlbum ? "" : "なし ", rgCur.album, rgCur.trackPeak, rgCur.albumPeak, rgDb, RG_NAMES[setRg]);
  else Serial.println("音量をそろえる: この曲に値はありません(そのまま)");
}

// バッファに積む直前の音にかける(count = int16 の個数)
void rgScale(int16_t* s, size_t count) {
  int32_t q = rgQ;
  if (q == 4096) return;
  for (size_t i = 0; i < count; i++) {
    int32_t v = ((int32_t)s[i] * q + 2048) >> 12;
    s[i] = v > 32767 ? 32767 : v < -32768 ? -32768 : (int16_t)v;
  }
}

// シリアル rgtest: 作ったタグを読ませて、答えと比べる
uint8_t* rgTB = nullptr;
uint32_t rgTN = 0;
int rgTestRead(void*, uint32_t pos, uint8_t* buf, int n) {
  if (pos >= rgTN) return 0;
  if ((uint32_t)n > rgTN - pos) n = (int)(rgTN - pos);
  memcpy(buf, rgTB + pos, n);
  return n;
}
void rgTPut(const char* s, bool wide) {        // 文字と終わりの \0
  for (; *s; s++) { rgTB[rgTN++] = *s; if (wide) rgTB[rgTN++] = 0; }
  rgTB[rgTN++] = 0;
  if (wide) rgTB[rgTN++] = 0;
}
void rgTFrame(const char* k, const char* v, int enc) {
  bool wide = enc == 1;
  uint32_t at = rgTN;
  memcpy(rgTB + rgTN, "TXXX", 4);
  rgTN += 10;
  rgTB[rgTN++] = enc;
  if (wide) { rgTB[rgTN++] = 0xFF; rgTB[rgTN++] = 0xFE; }
  rgTPut(k, wide);
  if (wide) { rgTB[rgTN++] = 0xFF; rgTB[rgTN++] = 0xFE; }
  rgTPut(v, wide);
  rgTB[at + 7] = (uint8_t)(rgTN - at - 10);    // 127 バイトまで(v2.3 も v2.4 も同じ形)
}
void rgTHead(int ver) {
  uint32_t n = rgTN - 10;
  memcpy(rgTB, "ID3", 3);
  rgTB[3] = ver; rgTB[4] = 0; rgTB[5] = 0;
  rgTB[6] = 0; rgTB[7] = 0; rgTB[8] = (n >> 7) & 0x7F; rgTB[9] = n & 0x7F;
}
void rgTApeItem(const char* k, const char* v) {
  uint32_t n = strlen(v);
  memcpy(rgTB + rgTN, &n, 4);
  memset(rgTB + rgTN + 4, 0, 4);
  rgTN += 8;
  strcpy((char*)rgTB + rgTN, k);
  rgTN += strlen(k) + 1;
  memcpy(rgTB + rgTN, v, n);
  rgTN += n;
}
bool rgTCheck(const char* name, bool t, float tv, bool a, float av, float tp) {
  tg::Gain g;
  tg::readGain(rgTestRead, nullptr, rgTN, false, &g, rgWork);
  bool ok = g.hasTrack == t && g.hasAlbum == a && (!t || fabsf(g.track - tv) < 0.01f) && (!a || fabsf(g.album - av) < 0.01f) && fabsf(g.trackPeak - tp) < 0.001f;
  Serial.printf("音量の試験 %s: %s(曲 %d %.2f アルバム %d %.2f ピーク %.3f)\n", name, ok ? "合格" : "ちがう", g.hasTrack, g.track, g.hasAlbum, g.album, g.trackPeak);
  return ok;
}
void rgSelfTest() {
  if (!rgWork) rgWork = (uint8_t*)heap_caps_malloc(tg::WORK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  rgTB = (uint8_t*)heap_caps_calloc(2048, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!rgWork || !rgTB) { Serial.println("音量の試験: メモリが足りません"); return; }
  int pass = 0;
  for (int c = 0; c < 2; c++) {                // v2.3 ISO-8859-1 / v2.4 UTF-8
    rgTN = 10;
    rgTFrame("replaygain_track_gain", "-6.50 dB", c ? 3 : 0);
    rgTFrame("REPLAYGAIN_ALBUM_GAIN", "+1.25 dB", c ? 3 : 0);
    rgTFrame("replaygain_track_peak", "0.980000", c ? 3 : 0);
    rgTHead(c ? 4 : 3);
    pass += rgTCheck(c ? "v2.4 UTF-8" : "v2.3 Latin", true, -6.5f, true, 1.25f, 0.98f);
  }
  rgTN = 10;                                   // UTF-16(BOM あり)
  rgTFrame("replaygain_track_gain", "-3.10 dB", 1);
  rgTHead(3);
  pass += rgTCheck("v2.3 UTF-16", true, -3.1f, false, 0, 0);
  rgTN = 0;                                    // APEv2
  memset(rgTB, 0xAA, 100);
  rgTN = 100;
  uint32_t st = rgTN;
  rgTApeItem("REPLAYGAIN_TRACK_GAIN", "-8.00 dB");
  rgTApeItem("Replaygain_Album_Gain", "-7.50 dB");
  rgTApeItem("REPLAYGAIN_TRACK_PEAK", "0.500000");
  uint32_t ver = 2000, sz = rgTN - st + 32, cnt = 3;
  memcpy(rgTB + rgTN, "APETAGEX", 8);
  memcpy(rgTB + rgTN + 8, &ver, 4); memcpy(rgTB + rgTN + 12, &sz, 4); memcpy(rgTB + rgTN + 16, &cnt, 4);
  memset(rgTB + rgTN + 20, 0, 12);
  rgTN += 32;
  pass += rgTCheck("APEv2", true, -8, true, -7.5f, 0.5f);
  rgTN = 200;                                  // タグなし
  memset(rgTB, 0x55, 200);
  pass += rgTCheck("タグなし", false, 0, false, 0, 0);
  rgTN = 10;                                   // 大きさが壊れたフレーム
  rgTFrame("replaygain_track_gain", "-1.00 dB", 0);
  rgTB[14] = 0x7F;
  rgTHead(3);
  pass += rgTCheck("壊れたフレーム", false, 0, false, 0, 0);
  heap_caps_free(rgTB);
  rgTB = nullptr;
  Serial.printf("音量の試験: %d/6 合格\n", pass);
}

// ---------------- step63: FLAC ----------------
int flacRead(void* c, uint32_t pos, uint8_t* b, int n) {
  uint32_t t0 = micros();
  File* f = (File*)c;
  if (f->position() != pos) f->seek(pos);
  int r = f->read(b, n);
  tmSd = tmSd + (micros() - t0);
  return r;
}

// 開いた FLAC の頭を読んで、鳴らせる形式か確かめる
bool parseFlac(File& f) {
  uint8_t w[64];
  uint32_t size = f.size();
  if (!fl::parseInfo(tagReadFile, &f, size, &flacInfo, w)) { Serial.println("FLAC の頭を読めません"); return false; }
  Serial.printf("FLAC: %luHz %dch %dbit ブロック %lu〜%lu 全 %llu サンプル 頭 %lu\n", (unsigned long)flacInfo.rate, flacInfo.channels, flacInfo.bits,
                (unsigned long)flacInfo.minBlock, (unsigned long)flacInfo.maxBlock, (unsigned long long)flacInfo.total, (unsigned long)flacInfo.audioStart);
  bool rateOk = rateSupported(flacInfo.rate) && (flacInfo.rate != 48000 || rsReady);   // step115
  if (!rateOk || flacInfo.channels > fl::MAX_CH || (flacInfo.bits != 16 && flacInfo.bits != 24) || flacInfo.maxBlock > fl::MAX_BLOCK || flacInfo.total == 0) {
    Serial.println("非対応の FLAC です(16bit か 24bit / 8000〜48000Hz か 88200・96000・176400・192000Hz / 8ch まで / 長さの情報あり)");
    return false;
  }
  if (!flacOut) flacOut = (int16_t*)heap_caps_malloc(FLAC_OUT_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!flacOut || !flacDec.begin()) { Serial.println("FLAC: メモリが足りません"); return false; }
  if (!flacDec.open(flacRead, &f, size, flacInfo)) { Serial.println("FLAC: メモリが足りません"); return false; }   // step164: 3ch 目からのメモリ
  dm::init(curMix, flacInfo.channels, 0);
  if (flacInfo.channels > 2) flacDec.skipCh = dm::unused(curMix);
  if (flacInfo.channels > 2) Serial.printf("%dch を左右に混ぜます\n", flacInfo.channels);
  flacSkip = 0;
  if (!setRate(flacInfo.rate)) return false;   // step115
  dataStart = flacInfo.audioStart;
  dataSize = size - flacInfo.audioStart;
  uint64_t frames = outFramesOf(flacInfo.total);
  totalPcm = (uint32_t)(frames * 4);
  return true;
}

// デコードした n サンプルを 16bit ステレオにして積む。曲の切り替えが来たら false
bool flacPush(int n) {
  int off = 0;
  if (flacSkip) {
    if (flacSkip >= (uint32_t)n) { flacSkip -= n; return true; }
    off = (int)flacSkip;
    flacSkip = 0;
  }
  while (off < n) {
    int k = n - off < FLAC_OUT_FRAMES ? n - off : FLAC_OUT_FRAMES;
    flacTo16St(flacDec, flacInfo.channels, flacInfo.bits, curMix, off, k, flacOut);   // step164
    if (!pushAudio((const uint8_t*)flacOut, k * 4)) return false;
    off += k;
  }
  return true;
}

// ---------------- step97: M4A(AAC) ----------------
int16_t* m4aOut = nullptr;             // モノラルを広げる所(PSRAM。m4a::MAX_FRAMES × 2ch)

// 開いた M4A の頭を読んで、鳴らせる形式か確かめる
bool parseM4a(File& f) {
  uint32_t size = f.size();
  if (!m4a::parseInfo(flacRead, &f, size, &m4aInfo)) { Serial.println("M4A: AAC・ALAC の音が見つかりません"); return false; }   // step108: ALAC も
  if (!m4aReady) {
    if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < 200000) { Serial.println("M4A: メモリが足りません"); return false; }   // libhelix は取れないと止まる
    uint32_t i0 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL), p0 = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    m4aReady = m4aDec.begin();
    if (!m4aReady) { Serial.println("M4A: メモリが足りません"); return false; }
    Serial.printf("M4A: デコーダーを用意しました(内蔵RAM %ld バイト・PSRAM %ld バイト使った)\n",
                  (long)i0 - (long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (long)p0 - (long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
  }
  if (!m4aOut) m4aOut = (int16_t*)heap_caps_malloc(m4a::MAX_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!m4aOut) { Serial.println("M4A: メモリが足りません"); return false; }
  uint32_t t0 = millis();
  if (!m4aDec.open(flacRead, &f, size, m4aInfo)) { Serial.printf("非対応の M4A です(%s)\n", m4aDec.why); return false; }
  const m4a::Info& i = m4aInfo;
  if (i.codec == m4a::ALAC)            // step108
    Serial.printf("M4A: ALAC %ubit %luHz %dch かたまり %lu(1つ %lu サンプル・最大 %lu バイト) 平均 %lukbps 長さ %llu moov が%s(%lums)\n",
                  i.alac.bitDepth, (unsigned long)m4aDec.rate(), m4aDec.channels(), (unsigned long)i.samples, (unsigned long)i.alac.frameLength,
                  (unsigned long)i.alac.maxFrameBytes, (unsigned long)(i.alac.avgBitRate / 1000), (unsigned long long)m4aDec.total(),
                  i.moovAfterMdat ? "後ろ" : "前", (unsigned long)(millis() - t0));
  else
  Serial.printf("M4A: 種類 %u(中身 %u) %luHz → %luHz %dch かたまり %lu 頭の詰め物 %s 長さ %llu moov が%s(%lums)\n", i.aot, i.coreAot,
                (unsigned long)i.coreRate, (unsigned long)m4aDec.rate(), m4aDec.channels(), (unsigned long)i.samples,
                i.hasSmpb ? "iTunSMPB" : i.hasElst ? "elst" : "なし", (unsigned long long)m4aDec.total(), i.moovAfterMdat ? "後ろ" : "前",
                (unsigned long)(millis() - t0));
  bool rateOk = rateSupported(m4aDec.rate()) && (m4aDec.rate() != 48000 || rsReady);   // step115
  if (!rateOk) {
    Serial.println("非対応の M4A です(出る音が 8000〜48000Hz か 88200・96000・176400・192000Hz のものだけ)");
    m4aDec.close();
    return false;
  }
  if (!setRate(m4aDec.rate())) { m4aDec.close(); return false; }   // step115
  dataStart = i.audioStart;
  dataSize = size > i.audioStart ? size - i.audioStart : 0;
  uint64_t frames = outFramesOf(m4aDec.total());
  totalPcm = (uint32_t)(frames * 4);
  return true;
}

// デコードした n サンプルを 16bit ステレオにして積む。曲の切り替えが来たら false
bool m4aPush(int n) {
  const int16_t* p = m4aDec.pcm();
  if (m4aDec.channels() == 2) return pushAudio((const uint8_t*)p, n * 4);
  for (int i = 0; i < n; i++) { m4aOut[i * 2] = p[i]; m4aOut[i * 2 + 1] = p[i]; }
  return pushAudio((const uint8_t*)m4aOut, n * 4);
}

// ---------------- step106: Ogg Vorbis(step107: Opus も) ----------------
// 開いた .ogg の頭を読んで、鳴らせる形式か確かめる
bool parseOgg(File& f) {
  uint32_t size = f.size();
  if (!ogv::parseInfo(flacRead, &f, size, &oggInfo)) { Serial.println("Ogg: Vorbis・Opus の音が見つかりません(3ch 以上の Opus・Ogg FLAC などは非対応)"); return false; }
  if (!oggReady) {
    if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < 200000 + ogv::WORK_BYTES) { Serial.println("Ogg: メモリが足りません"); return false; }
    uint32_t i0 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL), p0 = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    oggReady = oggDec.begin();
    if (!oggReady) { Serial.println("Ogg: メモリが足りません"); return false; }
    Serial.printf("Ogg: デコーダーを用意しました(内蔵RAM %ld バイト・PSRAM %ld バイト使った)\n",
                  (long)i0 - (long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (long)p0 - (long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
  }
  if (!oggOut) oggOut = (int16_t*)heap_caps_malloc(ogv::MAX_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!oggOut) { Serial.println("Ogg: メモリが足りません"); return false; }
  uint32_t t0 = millis();
  if (!oggDec.open(flacRead, &f, size)) { Serial.printf("非対応の Ogg です(%s)\n", oggDec.why); return false; }
  if (oggDec.codec() == ogv::OPUS)     // step107: Opus はいつも 48kHz で出る(元の周波数は表示だけ)。ビットレートは大きさと長さから
    Serial.printf("Ogg: Opus 48000Hz(元 %luHz)%dch 約%lukbps 長さ %llu pre-skip %u 音量 %.2fdB 作業用 %lu + 疑似スタック %lu バイト(%lums)\n",
                  (unsigned long)oggInfo.inputRate, oggDec.channels(),
                  (unsigned long)(oggDec.total() ? (uint64_t)(size - oggInfo.audioStart) * 8 * 48 / oggDec.total() : 0),
                  (unsigned long long)oggDec.total(), oggInfo.preSkip, oggInfo.outputGain / 256.0f, (unsigned long)oggDec.memUsed,
                  (unsigned long)oggDec.stackBytes, (unsigned long)(millis() - t0));
  else
  Serial.printf("Ogg: Vorbis %luHz %dch %lukbps 長さ %llu 作業用 %lu / %lu バイト(%lums)\n", (unsigned long)oggDec.rate(), oggDec.channels(),
                (unsigned long)(oggInfo.nominalBitrate / 1000), (unsigned long long)oggDec.total(), (unsigned long)oggDec.memUsed,
                (unsigned long)ogv::WORK_BYTES, (unsigned long)(millis() - t0));
  bool rateOk = rateSupported(oggDec.rate()) && (oggDec.rate() != 48000 || rsReady);   // step115
  if (!rateOk) {
    Serial.println(oggDec.rate() == 48000 ? "非対応の Ogg です(48kHz の変換が用意できていない)" : "非対応の Ogg です(8000〜48000Hz か 88200・96000・176400・192000Hz のものだけ)");
    oggDec.close();
    return false;
  }
  if (!setRate(oggDec.rate())) { oggDec.close(); return false; }   // step115
  dataStart = oggInfo.audioStart;
  dataSize = size > oggInfo.audioStart ? size - oggInfo.audioStart : 0;
  uint64_t frames = outFramesOf(oggDec.total());
  totalPcm = (uint32_t)(frames * 4);
  return true;
}

// デコードした n サンプルを 16bit ステレオにして積む。曲の切り替えが来たら false
bool oggPush(int n) {
  const int16_t* p = oggDec.pcm();
  if (oggDec.channels() == 2) return pushAudio((const uint8_t*)p, n * 4);
  for (int i = 0; i < n; i++) { oggOut[i * 2] = p[i]; oggOut[i * 2 + 1] = p[i]; }
  return pushAudio((const uint8_t*)oggOut, n * 4);
}

// シリアル m4atest: SD の /m4atest の M4A を全部デコードして、ffmpeg が作った答え(同じ名前の .wav)と比べる。
//   長さ・合っている度合い(SNR)・飛ぶ位置 3か所・重さ・タグを見る
// 0161 の実機: 答えの .wav を開いたままにすると、再生の曲と合わせて 2つで、M4A を開けなかった。
// そこで答えも lsRead で「開く・読む・閉じる」(LsFile をもう 1つ、キャッシュも別)
int m4aRefRead(LsFile& w, uint32_t dataPos, uint64_t frame, int ch, int16_t* buf, int n) {
  return lsRead(&w, (uint32_t)(dataPos + frame * ch * 2), (uint8_t*)buf, n * ch * 2) / (ch * 2);
}
void m4aTest() {
  // 名前を先に集める(SD_MAX_FILES = 2 で、再生の曲が 1つ開いている。M4A も答えの .wav も lsRead で「開く・読む・閉じる」)
  const int MAXN = 16;
  String names[MAXN];
  int nn = 0;
  File dir = SD.open("/m4atest");
  if (!dir) { Serial.println("[M4A試験] /m4atest がありません"); return; }
  for (File e = dir.openNextFile(); e && nn < MAXN; e = dir.openNextFile()) {
    String nm = e.name();
    e.close();
    if (endsWithNoCase(nm.c_str(), ".m4a")) names[nn++] = nm;
  }
  dir.close();
  m4aTesting = true;                   // 0163: まとめて測るを止める(lsRead はやり直すので、止まるまでの少しの間は待てる)
  vTaskDelay(pdMS_TO_TICKS(300));
  m4aTestRun(names, nn);
  m4aTesting = false;
}

void m4aTestRun(const String* names, int nn) {
  m4a::Decoder* d = new m4a::Decoder();
  int16_t* ref = (int16_t*)heap_caps_malloc(m4a::MAX_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint8_t* cache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint8_t* wcache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);   // 答えの .wav 用
  if (!tagAlloc() || !d || !ref || !cache || !wcache || heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < 300000 || !d->begin()) {
    Serial.println("[M4A試験] メモリが足りません");
    if (d) { d->end(); delete d; }
    heap_caps_free(ref);
    heap_caps_free(cache);
    heap_caps_free(wcache);
    return;
  }
  tg::Info* ti = (tg::Info*)heap_caps_malloc(sizeof(tg::Info), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  int pass = 0, tried = 0;
  for (int t = 0; t < nn; t++) {
    const String& name = names[t];
    String path = String("/m4atest/") + name;
    String wpath = path.substring(0, path.length() - 4) + ".wav";
    tried++;
    uint32_t size = 0, wsize = 0;
    { File f = SD.open(path); if (f) { size = f.size(); f.close(); } }
    { File f = SD.open(wpath); if (f) { wsize = f.size(); f.close(); } }
    if (!size || !wsize) { Serial.printf("[M4A試験] %s: %s がありません NG\n", name.c_str(), size ? "答えの .wav" : "ファイル"); continue; }
    LsFile F = { path.c_str(), size, cache, 0, 0, false };
    LsFile w = { wpath.c_str(), wsize, wcache, 0, 0, false };
    m4a::Info si;
    uint32_t t0 = millis();
    bool parsed = m4a::parseInfo(lsRead, &F, size, &si);
    bool ok = parsed && d->open(lsRead, &F, size, si);
    uint32_t openMs = millis() - t0;
    if (!ok) {                         // 0161: どこで失敗したか分かるように
      Serial.printf("[M4A試験] %s: 開けません(%s) NG\n", name.c_str(),
                    F.fail ? lsWhy : !parsed ? "入れ物(moov・trak・stsd など)が読めない" : d->why);
      d->close();
      continue;
    }
    // 答えの WAV: 44 バイトの頭(ffmpeg の pcm_s16le。LIST が入ることがあるので data を探す)
    uint8_t h[8];
    uint32_t pos = 12, wData = 0, wBytes = 0;
    while (pos + 8 <= wsize) {
      if (lsRead(&w, pos, h, 8) != 8) break;
      uint32_t sz = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
      if (!memcmp(h, "data", 4)) { wData = pos + 8; wBytes = sz; break; }
      pos += 8 + sz + (sz & 1);
    }
    int ch = d->channels();
    uint64_t refFrames = wBytes / (ch * 2);
    // 全部デコードして比べる
    uint64_t done = 0;
    double sig = 0, err = 0;
    int32_t maxDiff = 0;
    uint64_t maxAt = 0;                // 0163: 最大の差の位置(組)
    double bSig = 0, bErr = 0, worst = 999;   // 0163: 1秒ごとの SNR の一番悪い所
    uint64_t bEnd = d->rate(), worstAt = 0;
    uint32_t us = 0, usMax = 0;
    for (;;) {
      uint32_t t1 = micros();
      int n = d->next();
      uint32_t el = micros() - t1;
      if (n <= 0) break;
      us += el;
      if (el > usMax) usMax = el;
      const int16_t* p = d->pcm();
      int got = m4aRefRead(w, wData, done, ch, ref, n);
      for (int i = 0; i < got * ch; i++) {
        int32_t df = (int32_t)p[i] - ref[i];
        if (abs(df) > maxDiff) { maxDiff = abs(df); maxAt = done + i / ch; }
        sig += (double)ref[i] * ref[i];
        err += (double)df * df;
        bSig += (double)ref[i] * ref[i];
        bErr += (double)df * df;
      }
      done += n;
      if (done >= bEnd) {              // 1秒ぶん
        double s = bErr > 0 ? 10 * log10(bSig / bErr) : 99;
        if (s < worst) { worst = s; worstAt = bEnd / d->rate() - 1; }
        bSig = bErr = 0;
        bEnd += d->rate();
      }
      if ((done & 0x3FFF) < (uint64_t)n) vTaskDelay(1);
    }
    float snr = err > 0 ? 10 * log10(sig / err) : 99;
    // 飛ぶ: 3か所。そこから 1かたまり分を比べる
    uint64_t targets[3] = { d->total() / 7, d->total() / 2, d->total() * 7 / 8 };
    int seekOk = 0;
    for (int k = 0; k < 3; k++) {
      if (!d->seek(targets[k])) continue;
      int n = d->next();
      if (n <= 0) continue;
      int got = m4aRefRead(w, wData, targets[k], ch, ref, n);
      double s2 = 0, e2 = 0;
      for (int i = 0; i < got * ch; i++) { int32_t df = (int32_t)d->pcm()[i] - ref[i]; s2 += (double)ref[i] * ref[i]; e2 += (double)df * df; }
      float sn = e2 > 0 ? 10 * log10(s2 / e2) : 99;
      if (got == n && sn > 40) seekOk++;
      else Serial.printf("[M4A試験]   飛ぶ %llu: SNR %.1fdB(%d/%d)\n", (unsigned long long)targets[k], sn, got, n);
    }
    bool lenOk = done == refFrames;
    bool alac = si.codec == m4a::ALAC;   // step108: ALAC はロスレスなので、答えとぴったり同じでないといけない
    bool good = lenOk && (alac ? maxDiff == 0 : snr > 50) && seekOk == 3 && d->errors == 0;
    if (good) pass++;
    float audioSec = (float)done / d->rate();
    Serial.printf("[M4A試験] %s: %luHz %dch 長さ %llu(答え %llu)%s SNR %.1fdB 最大の差 %ld 飛ぶ %d/3 読めない %lu 開く %lums 重さ %.1f%%(1回最大 %lums)%s\n",
                  name.c_str(), (unsigned long)d->rate(), ch, (unsigned long long)done, (unsigned long long)refFrames, lenOk ? "" : " 長さちがう",
                  snr, (long)maxDiff, seekOk, (unsigned long)d->errors, (unsigned long)openMs, audioSec > 0 ? us / 10000.0f / audioSec : 0.0f,
                  (unsigned long)(usMax / 1000), good ? " 合格" : " NG");
    Serial.printf("[M4A試験]   一番悪い 1秒: %llu秒目 SNR %.1fdB、最大の差の位置 %.3f秒(組 %llu)\n", (unsigned long long)worstAt, worst,
                  (double)maxAt / d->rate(), (unsigned long long)maxAt);   // 0163
    // タグ・ReplayGain・絵
    if (alac)                          // step108
      Serial.printf("[M4A試験]   ALAC %ubit %luHz かたまり %lu(1つ %lu サンプル) 平均 %lukbps 最大の差 %ld(0 でぴったり) moov が%s\n",
                    si.alac.bitDepth, (unsigned long)si.alac.sampleRate, (unsigned long)si.samples, (unsigned long)si.alac.frameLength,
                    (unsigned long)(si.alac.avgBitRate / 1000), (long)maxDiff, si.moovAfterMdat ? "後ろ" : "前");
    else
    Serial.printf("[M4A試験]   種類 %u(中身 %u) %luHz かたまり %lu 頭の詰め物 %s moov が%s\n", si.aot, si.coreAot, (unsigned long)si.coreRate,
                  (unsigned long)si.samples, si.hasSmpb ? "iTunSMPB" : si.hasElst ? "elst" : "なし", si.moovAfterMdat ? "後ろ" : "前");
    if (ti && m4a::readTags(lsRead, &F, size, ti, tagWork))
      Serial.printf("[M4A試験]   タグ: %s / %s / %s / アルバムの人 %s / 曲順 %u ディスク %u\n", ti->title, ti->artist, ti->album, ti->albumArtist, ti->track, ti->disc);
    tg::Gain g;
    m4a::readGain(lsRead, &F, size, &g, tagWork);
    if (g.hasTrack || g.hasAlbum) Serial.printf("[M4A試験]   ReplayGain: 曲 %.2fdB アルバム %.2fdB ピーク %.3f\n", g.track, g.album, g.trackPeak);
    uint32_t ao, al;
    if (m4a::findArt(lsRead, &F, size, &ao, &al, tagWork)) Serial.printf("[M4A試験]   絵: JPEG %lu バイト\n", (unsigned long)al);
    d->close();
    vTaskDelay(1);
  }
  d->end();
  delete d;
  heap_caps_free(ref);
  heap_caps_free(cache);
  heap_caps_free(wcache);
  heap_caps_free(ti);
  Serial.printf("[M4A試験] %d / %d 合格\n", pass, tried);
}

// step109: シリアル aifftest: SD の /aifftest の AIFF を全部、再生と同じ直し方で読み、
//   答え(同じ名前の .wav。ffmpeg が 16bit にしたもの)とぴったり同じか比べる。タグ・ReplayGain・絵も出す
// step111: シリアル pcmtest: SD の /pcmtest の WAV・AIFF(モノラル・8/24/32bit・浮動小数点)を同じように比べる。
//   答えは「名前.ans.wav」(ffmpeg が 16bit にしたもの。チャンネルの数は元のまま)。aifftest も同じ関数で、答えは「名前.wav」
//   再生と同じ wavParseInfo・aiffParse・pcmWhy・pcmTo16St を通す。モノラルは左右が両方とも答えと同じか
void pcmTestRun(const char* dirPath, const char* tag, bool wavToo);
void aiffTest() { pcmTestRun("/aifftest", "AIFF試験", false); }   // /aifftest の .wav は答え
void pcmTest() { pcmTestRun("/pcmtest", "PCM試験", true); }

void pcmTestRun(const char* dirPath, const char* tag, bool wavToo) {
  const int MAXN = 20;
  String names[MAXN];
  int nn = 0;
  File dir = SD.open(dirPath);
  if (!dir) { Serial.printf("[%s] %s がありません\n", tag, dirPath); return; }
  for (File e = dir.openNextFile(); e && nn < MAXN; e = dir.openNextFile()) {
    String nm = e.name();
    e.close();
    bool wav = wavToo && endsWithNoCase(nm.c_str(), ".wav") && !endsWithNoCase(nm.c_str(), ".ans.wav");
    bool aif = isAiffName(nm.c_str());
    if ((aif || wav) && !nm.startsWith("_")) names[nn++] = nm;
  }
  dir.close();
  // 名前の順に並べる(結果を見やすく)
  for (int i = 1; i < nn; i++) for (int j = i; j > 0 && names[j] < names[j - 1]; j--) { String s = names[j]; names[j] = names[j - 1]; names[j - 1] = s; }
  m4aTesting = true;                   // まとめて測るを止める(m4atest と同じ)
  vTaskDelay(pdMS_TO_TICKS(300));
  const int CH = 4096 * 3;             // 1回に読むバイト数の上限(直した後の 16bit ステレオもこれに入る)
  uint8_t* buf = (uint8_t*)heap_caps_malloc(CH, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  int16_t* ref = (int16_t*)heap_caps_malloc(CH, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint8_t* cache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint8_t* wcache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  tg::Info* ti = (tg::Info*)heap_caps_malloc(sizeof(tg::Info), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!tagAlloc() || !buf || !ref || !cache || !wcache || !ti) {
    Serial.printf("[%s] メモリが足りません\n", tag);
    heap_caps_free(buf); heap_caps_free(ref); heap_caps_free(cache); heap_caps_free(wcache); heap_caps_free(ti);
    m4aTesting = false;
    return;
  }
  int pass = 0, tried = 0;
  for (int t = 0; t < nn; t++) {
    const String& name = names[t];
    String path = String(dirPath) + "/" + name;
    String base = path.substring(0, path.lastIndexOf('.'));
    String wpath = base + ".ans.wav";
    tried++;
    uint32_t size = 0, wsize = 0;
    { File f = SD.open(path); if (f) { size = f.size(); f.close(); } }
    { File f = SD.open(wpath); if (f) { wsize = f.size(); f.close(); } }
    if (!wsize && !endsWithNoCase(name.c_str(), ".wav")) {   // aifftest の答えは「名前.wav」
      wpath = base + ".wav";
      File f = SD.open(wpath); if (f) { wsize = f.size(); f.close(); }
    }
    if (!size || !wsize) { Serial.printf("[%s] %s: %s がありません NG\n", tag, name.c_str(), size ? "答えの .wav" : "ファイル"); continue; }
    LsFile F = { path.c_str(), size, cache, 0, 0, false };
    LsFile w = { wpath.c_str(), wsize, wcache, 0, 0, false };
    bool aif = isAiffName(name.c_str());
    AiffFmt a, r;
    bool ok = aif ? aiffParse(lsRead, &F, size, &a) : wavParseInfo(lsRead, &F, size, &a);
    if (!ok) { Serial.printf("[%s] %s: 読めません(%s) NG\n", tag, name.c_str(), F.fail ? lsWhy : "形式の所が無い"); continue; }
    if (!wavParseInfo(lsRead, &w, wsize, &r) || r.bits != 16 || r.ch != a.ch) {
      Serial.printf("[%s] %s: 答えの .wav が読めません(%dbit %dch) NG\n", tag, name.c_str(), r.bits, r.ch);
      continue;
    }
    const char* why = a.ch > 2 ? "3ch 以上は chtest で" : pcmWhy(a);   // step164
    dm::Mix mx;
    dm::init(mx, a.ch, a.mask);
    int fb = a.ch * ((a.bits + 7) / 8);
    uint32_t per = CH / (fb > 4 ? fb : 4);
    uint32_t frames = a.bytes / fb, done = 0, diffs = 0, firstDiff = 0;
    uint32_t t0 = millis();
    while (!why && done < frames) {
      uint32_t m = frames - done;
      if (m > per) m = per;
      if (lsRead(&F, a.start + done * fb, buf, m * fb) != (int)(m * fb)) break;
      pcmTo16St(buf, m * fb, a.ch, a.bits, a.kind, a.be, mx);
      int want = (int)(m * a.ch * 2);
      if (lsRead(&w, r.start + done * a.ch * 2, (uint8_t*)ref, want) != want) break;
      const int16_t* p = (const int16_t*)buf;
      for (uint32_t i = 0; i < m; i++) {
        int16_t rl = ref[i * a.ch], rr = a.ch == 2 ? ref[i * 2 + 1] : rl;
        if (p[i * 2] != rl || p[i * 2 + 1] != rr) { if (!diffs) firstDiff = done + i; diffs++; }
      }
      done += m;
      if ((done & 0xFFFF) < m) vTaskDelay(1);
    }
    uint32_t refFrames = r.bytes / (r.ch * 2);
    bool good = !why && done == frames && frames == refFrames && diffs == 0;
    if (good) pass++;
    const char* kindName = a.kind == PK_FLOAT ? "浮動小数点" : a.kind == PK_U8 ? "符号なし" : "整数";
    Serial.printf("[%s] %s: %s %s %s %dbit %dch %luHz 組 %lu(答え %lu) ちがう数 %lu%s 読む %lums%s%s\n", tag, name.c_str(),
                  aif ? (memcmp(a.comp, "NONE", 4) ? "AIFC" : "AIFF") : "WAV", a.comp, kindName, a.bits, a.ch, (unsigned long)a.rate,
                  (unsigned long)done, (unsigned long)refFrames, (unsigned long)diffs, diffs ? (String("(最初 組 ") + firstDiff + ")").c_str() : "",
                  (unsigned long)(millis() - t0), why ? (String(" 鳴らせない: ") + why).c_str() : "", good ? " 合格" : " NG");
    if (tg::readWav(lsRead, &F, size, ti, tagWork) &&(ti->title[0] || ti->artist[0]))
      Serial.printf("[%s]   タグ: %s / %s / %s / 曲順 %u\n", tag, ti->title, ti->artist, ti->album, ti->track);
    tg::Gain g;
    tg::readGain(lsRead, &F, size, true, &g, tagWork);
    if (g.hasTrack || g.hasAlbum) Serial.printf("[%s]   ReplayGain: 曲 %.2fdB ピーク %.3f\n", tag, g.track, g.trackPeak);
    uint32_t ao, al;
    if (tg::findArt(lsRead, &F, size, true, &ao, &al, tagWork)) Serial.printf("[%s]   絵: JPEG %lu バイト\n", tag, (unsigned long)al);
    vTaskDelay(1);
  }
  heap_caps_free(buf); heap_caps_free(ref); heap_caps_free(cache); heap_caps_free(wcache); heap_caps_free(ti);
  Serial.printf("[%s] %d / %d 合格\n", tag, pass, tried);
  m4aTesting = false;
}

// step164: シリアル chtest: /chtest の 3ch 以上の .wav・.flac を再生と同じ関数で左右に混ぜ、答え(名前.ans.wav、
//   tools/make_ch_tests.py が PC で同じ式を計算したもの)と 1つずつ比べる。FLAC は飛んだ所も
void chTest() {
  const int MAXN = 32, N = 512;
  String names[MAXN];
  int nn = 0, pass = 0;
  m4aTesting = true;                   // まとめて測るを止める
  vTaskDelay(pdMS_TO_TICKS(300));
  File dir = SD.open("/chtest");
  if (!dir) { Serial.println("[ch試験] /chtest がありません"); m4aTesting = false; return; }
  while (nn < MAXN) {
    String e = dir.getNextFileName();
    if (e.length() == 0) break;
    if (endsWithNoCase(e.c_str(), ".ans.wav") || (!endsWithNoCase(e.c_str(), ".wav") && !endsWithNoCase(e.c_str(), ".flac"))) continue;
    names[nn++] = e.substring(e.lastIndexOf('/') + 1);
  }
  dir.close();
  std::sort(names, names + nn);
  const uint32_t ps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  uint8_t* buf = (uint8_t*)heap_caps_malloc(N * 32, ps);
  int16_t* ref = (int16_t*)heap_caps_malloc(N * 4, ps);
  uint8_t* ca = (uint8_t*)heap_caps_malloc(LS_CACHE, ps);
  uint8_t* cw = (uint8_t*)heap_caps_malloc(LS_CACHE, ps);
  fl::Decoder* d = new fl::Decoder();
  bool mem = buf && ref && ca && cw && d->begin();
  if (!mem) Serial.println("[ch試験] メモリが足りません");
  for (int t = 0; mem && t < nn; t++) {
    String path = "/chtest/" + names[t], apath = path.substring(0, path.lastIndexOf('.')) + ".ans.wav";
    uint32_t size = 0, asize = 0;
    { File f = SD.open(path); if (f) { size = f.size(); f.close(); } }
    { File f = SD.open(apath); if (f) { asize = f.size(); f.close(); } }
    LsFile F = { path.c_str(), size, ca, 0, 0, false }, W = { apath.c_str(), asize, cw, 0, 0, false };
    AiffFmt a, r;
    if (!asize || !wavParseInfo(lsRead, &W, asize, &r) || r.ch != 2 || r.bits != 16) { Serial.printf("[ch試験] %s: 答えが読めません NG\n", names[t].c_str()); continue; }
    uint32_t done = 0, diffs = 0, maxD = 0;
    // 混ぜた m 組(o)を、答えの at 組目からと比べる
    auto cmp = [&](const int16_t* o, uint32_t at, uint32_t m) {
      if (at + m > r.frames) { diffs += m; return; }
      if (lsRead(&W, r.start + at * 4, (uint8_t*)ref, m * 4) != (int)(m * 4)) { diffs += m; return; }
      for (uint32_t i = 0; i < m * 2; i++) if (o[i] != ref[i]) { diffs++; maxD = max(maxD, (uint32_t)abs(o[i] - ref[i])); }
    };
    dm::Mix mx;
    const char* why = nullptr;
    int ch = 0, bits = 0, seekOk = 0;
    uint32_t rate = 1, us = 0;
    if (endsWithNoCase(names[t].c_str(), ".flac")) {
      fl::StreamInfo si;
      uint8_t w[64];
      if (!fl::parseInfo(lsRead, &F, size, &si, w) || !d->open(lsRead, &F, size, si)) why = "開けない";
      else {
        ch = si.channels; bits = si.bits; rate = si.rate;
        dm::init(mx, ch, 0);
        if (ch > 2) d->skipCh = dm::unused(mx);   // 再生と同じ
        for (int pos = 0; pos < 3; pos++) {   // 0 = 頭から全部、1・2 = 飛んだ所から 1フレーム
          uint32_t at = 0, skip = 0;
          if (pos) { at = (uint32_t)(si.total * pos / 3); if (!d->seek(at, &skip)) { why = "飛べない"; break; } }
          uint32_t before = diffs;
          for (;;) {
            uint32_t t0 = micros();
            int n = d->next();
            if (!pos) us += micros() - t0;
            if (n <= 0) break;
            if (skip >= (uint32_t)n) { skip -= n; continue; }
            for (int off = skip; off < n; off += N) {
              int m = min(N, n - off);
              t0 = micros();
              flacTo16St(*d, ch, bits, mx, off, m, (int16_t*)buf);
              if (!pos) us += micros() - t0;
              cmp((int16_t*)buf, at, m);
              at += m;
            }
            skip = 0;
            vTaskDelay(1);
            if (pos) break;
          }
          if (!pos) done = at; else if (diffs == before) seekOk++;
        }
        if (d->errors) why = "読めないフレーム";
      }
    } else {
      seekOk = 2;                      // WAV は飛ぶ所の計算が今までと同じ
      if (!wavParseInfo(lsRead, &F, size, &a)) why = "読めない";
      else {
        why = pcmWhy(a);
        ch = a.ch; bits = a.bits; rate = a.rate;
        dm::init(mx, ch, a.mask);
        uint32_t fb = ch * ((bits + 7) / 8);
        while (!why && done < a.frames) {
          uint32_t m = min((uint32_t)N, a.frames - done);
          if (lsRead(&F, a.start + done * fb, buf, m * fb) != (int)(m * fb)) break;
          uint32_t t0 = micros();
          pcmTo16St(buf, m * fb, ch, bits, a.kind, a.be, mx);
          us += micros() - t0;
          cmp((int16_t*)buf, done, m);
          done += m;
          if (done % 8192 < m) vTaskDelay(1);
        }
      }
    }
    bool ok = !why && done == r.frames && !diffs && seekOk == 2;
    if (ok) pass++;
    Serial.printf("[ch試験] %s: %dch %dbit %luHz 組 %lu/%lu ちがい %lu(最大 %lu) 飛ぶ %d/2 重さ %.1f%%%s%s %s\n", names[t].c_str(), ch, bits, (unsigned long)rate,
                  (unsigned long)done, (unsigned long)r.frames, (unsigned long)diffs, (unsigned long)maxD, seekOk, done ? us / 10000.0f / ((float)done / rate) : 0.0f,
                  why ? " " : "", why ? why : "", ok ? "合格" : "NG");
  }
  d->end();
  delete d;
  heap_caps_free(buf); heap_caps_free(ref); heap_caps_free(ca); heap_caps_free(cw);
  Serial.printf("[ch試験] %d / %d 合格\n", pass, nn);
  m4aTesting = false;
}

// step112: シリアル oggarttest: SD の /oggart の .ogg・.opus から再生と同じ readArt で絵を取り出し、答え(名前.art.jpg)と
//   ぴったり同じか。答えが無いファイルは「絵なし」が正しい。途中でやめる(keep が false)とメモリが戻るかも見る。タグも出す
int oatStopAfter = 0;                  // keep を何回目で false にするか(0 = やめない)
bool oatKeep(void*) { vTaskDelay(1); return oatStopAfter <= 0 || --oatStopAfter > 0; }

void oggArtTest() {
  const int MAXN = 16;
  String names[MAXN];
  int nn = 0;
  // runner 0191・0192: 一時停止中は まとめて測る が SD のファイルを開いていて、openNextFile がファイルを開けず 0 個になった
  //   → 先に まとめて測るを止め、名前は getNextFileName で読む(ファイルを開かない)
  m4aTesting = true;
  vTaskDelay(pdMS_TO_TICKS(300));
  File dir = SD.open("/oggart");
  if (!dir) { Serial.println("[Ogg絵試験] /oggart がありません"); m4aTesting = false; return; }
  for (int k = 0; k < 64 && nn < MAXN; k++) {
    bool isDir = false;
    String nm = dir.getNextFileName(&isDir);
    if (nm.length() == 0) break;
    nm = nm.substring(nm.lastIndexOf('/') + 1);
    if (!isDir && isOggName(nm.c_str())) names[nn++] = nm;
  }
  dir.close();
  Serial.printf("[Ogg絵試験] /oggart に %d ファイル\n", nn);
  for (int i = 1; i < nn; i++) for (int j = i; j > 0 && names[j] < names[j - 1]; j--) { String s = names[j]; names[j] = names[j - 1]; names[j - 1] = s; }
  uint8_t* cache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  tg::Info* ti = (tg::Info*)heap_caps_malloc(sizeof(tg::Info), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!cache || !ti || !tagAlloc()) { Serial.println("[Ogg絵試験] メモリが足りません"); heap_caps_free(cache); heap_caps_free(ti); m4aTesting = false; return; }
  m4aTesting = true;                   // まとめて測るを止める
  vTaskDelay(pdMS_TO_TICKS(300));
  int pass = 0, tried = 0;
  for (int t = 0; t < nn; t++) {
    String path = "/oggart/" + names[t];
    // step114: step113 から PNG も受けるので、答えは 名前.art.png を先に(無ければ 名前.art.jpg)
    String apath = path.substring(0, path.lastIndexOf('.')) + ".art.png";
    if (!SD.exists(apath)) apath = path.substring(0, path.lastIndexOf('.')) + ".art.jpg";
    uint32_t size = 0, asize = 0;
    { File f = SD.open(path); if (f) { size = f.size(); f.close(); } }
    uint8_t* ans = nullptr;
    { File f = SD.open(apath);
      if (f) { asize = f.size(); ans = (uint8_t*)heap_caps_malloc(asize ? asize : 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
               if (!ans || f.read(ans, asize) != (int)asize) asize = 0; f.close(); } }
    tried++;
    LsFile F = { path.c_str(), size, cache, 0, 0, false };
    ogv::Art a;
    oatStopAfter = 0;
    uint32_t t0 = millis();
    bool got = ogv::readArt(lsRead, &F, size, 1024 * 1024, &a, oatKeep, nullptr);
    uint32_t ms = millis() - t0;
    bool good;
    if (asize) good = got && a.len == asize && !memcmp(a.jpg, ans, asize);
    else good = !got;
    if (good) pass++;
    if (got) Serial.printf("[Ogg絵試験] %s: %s %lu バイト %s種類 %d %lux%lu(答え %lu) %lums%s\n", names[t].c_str(),
                           artIsPng(a.jpg, a.len) ? "PNG" : "JPEG", (unsigned long)a.len,
                           a.legacy ? "COVERART " : "", a.type, (unsigned long)a.w, (unsigned long)a.h, (unsigned long)asize, (unsigned long)ms, good ? " 合格" : " NG");
    else Serial.printf("[Ogg絵試験] %s: 絵なし(答え %s) %lums%s\n", names[t].c_str(), asize ? "あり" : "なし", (unsigned long)ms, good ? " 合格" : " NG");
    if (got) heap_caps_free(a.jpg);
    // 途中でやめる: 4KB を 1回戻したら false
    if (asize > 8192) {
      tried++;
      // step114: 曲が鳴っていると ほかのタスクの分で 4228 ずつずれる(runner 0193・0196 で ±8456)。
      //   8回やめて、戻っていなければ 8×絵 の分 減るので、差が 絵 2つ分 未満なら合格
      size_t before = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
      bool g2 = false;
      for (int k = 0; k < 8 && !g2; k++) {
        oatStopAfter = 1;
        F.cPos = F.cLen = 0;
        g2 = ogv::readArt(lsRead, &F, size, 1024 * 1024, &a, oatKeep, nullptr);
      }
      if (g2) heap_caps_free(a.jpg);
      size_t after = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
      long diff = (long)before - (long)after;
      bool ok2 = !g2 && diff < (long)asize * 2;
      if (ok2) pass++;
      Serial.printf("[Ogg絵試験] %s: 途中でやめる(8回) → %s、PSRAM の差 %d%s\n", names[t].c_str(), g2 ? "最後まで読んだ" : "やめた", (int)diff, ok2 ? " 合格" : " NG");
    }
    F.cPos = F.cLen = 0;
    if (ogv::readTags(lsRead, &F, size, ti, tagWork))
      Serial.printf("[Ogg絵試験]   タグ: %s / %s / %s\n", ti->title, ti->artist, ti->album);
    heap_caps_free(ans);
  }
  heap_caps_free(cache);
  heap_caps_free(ti);
  Serial.printf("[Ogg絵試験] %d / %d 合格\n", pass, tried);
  m4aTesting = false;
}

// step106: シリアル oggtest: SD の /oggtest の .ogg を全部デコードして、ffmpeg が作った答え(同じ名前の .wav)と比べる。
//   m4atest と同じ(長さ・SNR・飛ぶ位置 3か所・重さ・タグ)。.ogg も答えも lsRead で「開く・読む・閉じる」
void oggTestRun(const String* names, int nn);
void oggTest() {
  const int MAXN = 16;
  String names[MAXN];
  int nn = 0;
  File dir = SD.open("/oggtest");
  if (!dir) { Serial.println("[Ogg試験] /oggtest がありません"); return; }
  for (File e = dir.openNextFile(); e && nn < MAXN; e = dir.openNextFile()) {
    String nm = e.name();
    e.close();
    if (isOggName(nm.c_str())) names[nn++] = nm;   // step107: .opus も
  }
  dir.close();
  m4aTesting = true;                   // まとめて測るを止める(m4atest と同じ)
  vTaskDelay(pdMS_TO_TICKS(300));
  oggTestRun(names, nn);
  m4aTesting = false;
}

void oggTestRun(const String* names, int nn) {
  uint8_t* spMark = (uint8_t*)__builtin_frame_address(0);   // step109: ここから下でデコーダーが使ったスタックを測る
  ogv::Decoder* d = new ogv::Decoder();
  int16_t* ref = (int16_t*)heap_caps_malloc(ogv::MAX_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint8_t* cache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint8_t* wcache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);   // 答えの .wav 用
  if (!tagAlloc() || !d || !ref || !cache || !wcache || heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < 300000 + ogv::WORK_BYTES || !d->begin()) {
    Serial.println("[Ogg試験] メモリが足りません");
    if (d) { d->end(); delete d; }
    heap_caps_free(ref);
    heap_caps_free(cache);
    heap_caps_free(wcache);
    return;
  }
  tg::Info* ti = (tg::Info*)heap_caps_malloc(sizeof(tg::Info), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  int pass = 0, tried = 0;
  for (int t = 0; t < nn; t++) {
    const String& name = names[t];
    String path = String("/oggtest/") + name;
    String wpath = path.substring(0, path.lastIndexOf('.')) + ".wav";   // step107: .opus は 5文字
    tried++;
    uint32_t size = 0, wsize = 0;
    { File f = SD.open(path); if (f) { size = f.size(); f.close(); } }
    { File f = SD.open(wpath); if (f) { wsize = f.size(); f.close(); } }
    if (!size || !wsize) { Serial.printf("[Ogg試験] %s: %s がありません NG\n", name.c_str(), size ? "答えの .wav" : "ファイル"); continue; }
    LsFile F = { path.c_str(), size, cache, 0, 0, false };
    LsFile w = { wpath.c_str(), wsize, wcache, 0, 0, false };
    ogv::Info si;
    uint32_t t0 = millis();
    bool parsed = ogv::parseInfo(lsRead, &F, size, &si);
    bool ok = parsed && d->open(lsRead, &F, size);
    uint32_t openMs = millis() - t0;
    if (!ok) {
      Serial.printf("[Ogg試験] %s: 開けません(%s) NG\n", name.c_str(), F.fail ? lsWhy : !parsed ? "Vorbis・Opus の頭が読めない" : d->why);
      d->close();
      continue;
    }
    uint8_t h[8];
    uint32_t pos = 12, wData = 0, wBytes = 0;
    while (pos + 8 <= wsize) {
      if (lsRead(&w, pos, h, 8) != 8) break;
      uint32_t sz = h[4] | (h[5] << 8) | (h[6] << 16) | ((uint32_t)h[7] << 24);
      if (!memcmp(h, "data", 4)) { wData = pos + 8; wBytes = sz; break; }
      pos += 8 + sz + (sz & 1);
    }
    int ch = d->channels();
    bool isOpus = d->codec() == ogv::OPUS;   // step107
    uint64_t refFrames = wBytes / (ch * 2);
    uint64_t done = 0;
    double sig = 0, err = 0;
    int32_t maxDiff = 0;
    uint64_t maxAt = 0;
    double bSig = 0, bErr = 0, worst = 999;
    uint64_t bEnd = d->rate(), worstAt = 0;
    uint32_t us = 0, usMax = 0;
    // step109: Opus のヘッダーの音量が負のとき、固定小数点のデコーダーは音量を掛ける前に 16bit で割れる
    //   (答えの浮動小数点は割れない)。答えが「割れた値 × 音量」より大きい所は比べずに数だけ出す
    int32_t clipLim = 32767;
    uint32_t clipSkip = 0;
    if (isOpus && si.outputGain < 0) clipLim = (int32_t)(32767.0 * pow(10.0, si.outputGain / (20.0 * 256.0))) - 2;
    for (;;) {
      uint32_t t1 = micros();
      int n = d->next();
      uint32_t el = micros() - t1;
      if (n <= 0) break;
      us += el;
      if (el > usMax) usMax = el;
      const int16_t* p = d->pcm();
      int got = m4aRefRead(w, wData, done, ch, ref, n);
      for (int i = 0; i < got * ch; i++) {
        if (ref[i] > clipLim || ref[i] < -clipLim) { clipSkip++; continue; }
        int32_t df = (int32_t)p[i] - ref[i];
        if (abs(df) > maxDiff) { maxDiff = abs(df); maxAt = done + i / ch; }
        sig += (double)ref[i] * ref[i];
        err += (double)df * df;
        bSig += (double)ref[i] * ref[i];
        bErr += (double)df * df;
      }
      done += n;
      if (done >= bEnd) {
        double s = bErr > 0 ? 10 * log10(bSig / bErr) : 99;
        if (s < worst) { worst = s; worstAt = bEnd / d->rate() - 1; }
        bSig = bErr = 0;
        bEnd += d->rate();
      }
      if ((done & 0x3FFF) < (uint64_t)n) vTaskDelay(1);
    }
    float snr = err > 0 ? 10 * log10(sig / err) : 99;
    uint64_t targets[3] = { d->total() / 7, d->total() / 2, d->total() * 7 / 8 };
    int seekOk = 0;
    uint32_t seekMsMax = 0;
    for (int k = 0; k < 3; k++) {
      uint32_t t2 = millis();
      bool sk = d->seek(targets[k]);
      uint32_t sms = millis() - t2;
      if (sms > seekMsMax) seekMsMax = sms;
      if (!sk) { Serial.printf("[Ogg試験]   飛ぶ %llu: 飛べない\n", (unsigned long long)targets[k]); continue; }
      int n = d->next();
      if (n <= 0) continue;
      int got = m4aRefRead(w, wData, targets[k], ch, ref, n);
      double s2 = 0, e2 = 0;
      for (int i = 0; i < got * ch; i++) { int32_t df = (int32_t)d->pcm()[i] - ref[i]; s2 += (double)ref[i] * ref[i]; e2 += (double)df * df; }
      float sn = e2 > 0 ? 10 * log10(s2 / e2) : 99;
      if (got == n && sn > (isOpus ? 35 : 40)) seekOk++;   // step107: Opus は固定小数点なので答え(浮動小数点)と少しずれる
      else Serial.printf("[Ogg試験]   飛ぶ %llu: SNR %.1fdB(%d/%d)\n", (unsigned long long)targets[k], sn, got, n);
    }
    // 頭へ戻して、もう一度頭が合うか(rewind の確かめ)
    d->rewind();
    bool rwOk = false;
    {
      int n = d->next();
      int got = n > 0 ? m4aRefRead(w, wData, 0, ch, ref, n) : 0;
      double s2 = 0, e2 = 0;
      for (int i = 0; i < got * ch; i++) { int32_t df = (int32_t)d->pcm()[i] - ref[i]; s2 += (double)ref[i] * ref[i]; e2 += (double)df * df; }
      rwOk = n > 0 && got == n && (e2 == 0 || 10 * log10(s2 / e2) > (isOpus ? 35 : 40));
    }
    bool lenOk = done == refFrames;
    bool good = lenOk && snr > (isOpus ? 40 : 50) && seekOk == 3 && rwOk && d->errors == 0;
    if (good) pass++;
    float audioSec = (float)done / d->rate();
    Serial.printf("[Ogg試験] %s: %s %luHz %dch 長さ %llu(答え %llu)%s SNR %.1fdB 最大の差 %ld 飛ぶ %d/3(最大 %lums)頭へ %s 読めない %lu 開く %lums 作業用 %lu 重さ %.1f%%(1回最大 %lums)%s\n",
                  name.c_str(), ogv::codecName(d->codec()), (unsigned long)d->rate(), ch, (unsigned long long)done, (unsigned long long)refFrames, lenOk ? "" : " 長さちがう",
                  snr, (long)maxDiff, seekOk, (unsigned long)seekMsMax, rwOk ? "OK" : "NG", (unsigned long)d->errors, (unsigned long)openMs,
                  (unsigned long)d->memUsed, audioSec > 0 ? us / 10000.0f / audioSec : 0.0f, (unsigned long)(usMax / 1000), good ? " 合格" : " NG");
    Serial.printf("[Ogg試験]   一番悪い 1秒: %llu秒目 SNR %.1fdB、最大の差の位置 %.3f秒(組 %llu)、公称 %lukbps\n", (unsigned long long)worstAt, worst,
                  (double)maxAt / d->rate(), (unsigned long long)maxAt, (unsigned long)(si.nominalBitrate / 1000));
    if (isOpus)                        // step107: 疑似スタックをどこまで使ったか(足りていれば小さくできる)
      Serial.printf("[Ogg試験]   Opus: 元 %luHz pre-skip %u 音量 %.2fdB 疑似スタック 最大 %ld / %lu バイト(1パケット平均 %.2fms)\n", (unsigned long)si.inputRate,
                    si.preSkip, si.outputGain / 256.0f, d->stackPeak(), (unsigned long)d->stackBytes, audioSec > 0 ? us / 1000.0f / (audioSec * 50) : 0.0f);
    if (clipSkip)                      // step109
      Serial.printf("[Ogg試験]   音量を掛ける前に割れる所 %lu サンプルは比べていません(答えが %ld を超える所)\n", (unsigned long)clipSkip, (long)clipLim);
    if (ti && ogv::readTags(lsRead, &F, size, ti, tagWork))
      Serial.printf("[Ogg試験]   タグ: %s / %s / %s / アルバムの人 %s / 曲順 %u ディスク %u\n", ti->title, ti->artist, ti->album, ti->albumArtist, ti->track, ti->disc);
    tg::Gain g;
    ogv::readGain(lsRead, &F, size, &g, tagWork);
    if (g.hasTrack || g.hasAlbum) Serial.printf("[Ogg試験]   ReplayGain: 曲 %.2fdB アルバム %.2fdB ピーク %.3f\n", g.track, g.album, g.trackPeak);
    d->close();
    vTaskDelay(1);
  }
  d->end();
  delete d;
  heap_caps_free(ref);
  heap_caps_free(cache);
  heap_caps_free(wcache);
  heap_caps_free(ti);
  // step109: 試験の関数から下で一番深く使ったスタック(デコーダーの分。読み込みタスクでも同じくらい使う)
  unsigned hwm = (unsigned)uxTaskGetStackHighWaterMark(NULL);
  long deep = (long)(spMark - (pxTaskGetStackStart(NULL) + hwm));
  Serial.printf("[Ogg試験] %d / %d 合格(loop のスタック残り %u、試験の中で使った深さ %ld バイト)\n", pass, tried, hwm, deep);   // step107: Opus は loop で試す
}

// シリアル flactest: /flactest の試験ファイルを全部デコードして、ファイルの MD5・飛ぶ位置を確かめる
void flacTest() {
  static const char* const NAMES[] = { "s16_44.flac", "s16_48.flac", "s24_44.flac", "s24_48.flac", "m16_44.flac", "s16_l0.flac", "s16_l8.flac", "s16_var.flac" };
  const int FILES = sizeof(NAMES) / sizeof(NAMES[0]);
  fl::Decoder* d = new fl::Decoder();
  uint8_t* out = (uint8_t*)heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!d || !out || !d->begin()) { Serial.println("[FLAC試験] メモリが足りません"); delete d; heap_caps_free(out); return; }
  int pass = 0, tried = 0;
  for (int t = 0; t < FILES; t++) {
    String path = String("/flactest/") + NAMES[t];
    File f = SD.open(path);
    if (!f) { Serial.printf("[FLAC試験] %s: ありません\n", NAMES[t]); continue; }
    tried++;
    uint32_t size = f.size();
    fl::StreamInfo si;
    uint8_t w[64];
    if (!fl::parseInfo(tagReadFile, &f, size, &si, w) || !d->open(tagReadFile, &f, size, si)) {
      Serial.printf("[FLAC試験] %s: 頭を読めません NG\n", NAMES[t]);
      f.close();
      continue;
    }
    const int SEEKS = 3;
    uint64_t target[SEEKS] = { si.total / 7, si.total / 2, si.total * 7 / 8 };
    int32_t  want[SEEKS] = { 0, 0, 0 };
    MD5Builder md;
    md.begin();
    int bytes = si.bits / 8;
    uint64_t done = 0;
    uint32_t us = 0, usMax = 0;
    for (;;) {
      uint32_t t0 = micros();
      int n = d->next();
      uint32_t e = micros() - t0;
      if (n <= 0) break;
      us += e;
      if (e > usMax) usMax = e;
      uint64_t s = d->frameSample();
      for (int k = 0; k < SEEKS; k++) if (target[k] >= s && target[k] < s + n) want[k] = d->ch(0)[target[k] - s];
      int fill = 0;
      for (int i = 0; i < n; i++) {
        for (int c = 0; c < si.channels; c++) {
          int32_t v = d->ch(c)[i];
          for (int b = 0; b < bytes; b++) out[fill++] = (uint8_t)(v >> (8 * b));
        }
        if (fill > 4096 - 32) { md.add(out, fill); fill = 0; }
      }
      if (fill) md.add(out, fill);
      done += n;
      if ((done & 0xFFFF) < (uint64_t)n) vTaskDelay(1);
    }
    md.calculate();
    uint8_t got[16];
    md.getBytes(got);
    bool md5ok = done == si.total && memcmp(got, si.md5, 16) == 0;
    int seekOk = 0;
    for (int k = 0; k < SEEKS; k++) {
      uint32_t skip = 0;
      if (!d->seek(target[k], &skip)) continue;
      int n;
      bool hit = false;
      while ((n = d->next()) > 0) {
        if (skip < (uint32_t)n) { hit = d->frameSample() + skip == target[k] && d->ch(0)[skip] == want[k]; break; }
        skip -= n;
      }
      if (hit) seekOk++;
    }
    float audioSec = (float)si.total / si.rate;
    bool ok = md5ok && seekOk == SEEKS && d->errors == 0;
    if (ok) pass++;
    Serial.printf("[FLAC試験] %s: %luHz %dch %dbit %.1f秒 MD5 %s 飛ぶ %d/%d 読めないフレーム %lu 重さ %.1f%%(1フレーム最大 %lums)%s\n", NAMES[t],
                  (unsigned long)si.rate, si.channels, si.bits, audioSec, md5ok ? "一致" : "ちがう", seekOk, SEEKS, (unsigned long)d->errors,
                  us / 10000.0f / audioSec, (unsigned long)(usMax / 1000), ok ? " 合格" : " NG");
    f.close();
    vTaskDelay(1);
  }
  d->end();
  delete d;
  heap_caps_free(out);
  Serial.printf("[FLAC試験] %d / %d 合格(ファイル %d 個)\n", pass, FILES, tried);
}

bool openTrack(const String& path) {
  if (audioFile) audioFile.close();
  ldOn = false;                        // step95
  Serial.printf("開く: %s\n", path.c_str());
  audioFile = SD.open(path);
  if (!audioFile) return false;
  curIsMp3 = endsWithNoCase(path.c_str(), ".mp3");
  curIsFlac = endsWithNoCase(path.c_str(), ".flac");   // step63
  if (curIsM4a) m4aDec.close();        // step97: 前の M4A の表を返す
  curIsM4a = endsWithNoCase(path.c_str(), ".m4a");     // step97
  if (curIsOgg) oggDec.close();        // step106
  curIsOgg = isOggName(path.c_str());     // step106
  decodeError = false;
  wavBits = 16;
  wavBE = false;                       // step109
  wavCh = 2;                           // step111
  wavKind = PK_INT;
  curRate = 44100;
  fileRate = 44100;                    // step115
  decimK = 0;
  if (curIsMp3) {
    if (!parseMp3(audioFile)) return false;
    mp3Restart(mp3OpenSkip);           // 前の曲の残りデータを捨てる。step42: 頭の詰め物を落とす
  } else if (curIsFlac) {
    if (!parseFlac(audioFile)) return false;
  } else if (curIsM4a) {               // step97
    if (!parseM4a(audioFile)) return false;
  } else if (curIsOgg) {               // step106
    if (!parseOgg(audioFile)) return false;
  } else {
    if (isAiffName(path.c_str())) { if (!parseAiff(audioFile)) return false; }   // step109: AIFF も WAV の道を通る
    else if (!parseWav(audioFile)) return false;
    uint64_t frames = outFramesOf(dataSize / wavFrameBytes());   // step16: 44.1kHz にした後の長さ(step115: どの周波数も)
    totalPcm = (uint32_t)(frames * 4);   // 16bitにしたときの大きさ
  }
  ldStart(path);                       // step95: 頭から測り始める(rgRead で覚えた値を探す)
  rtTrackStart(path);                  // step115: ratetest の間だけ
  rgRead(audioFile);                   // step57: この下で audioFile.seek(dataStart) に戻す
  rateReset();                         // step115: 48kHz の変換と、半分にする所
  ts::reset();                         // step17: 前の曲の残りを捨てる
  vr::reset();                         // step19
  rateDirty = true;                    // step19: 曲の周波数で vr の割合が変わる
  audioFile.seek(dataStart);
  readPcm = 0;                         // step75
  abRingClear();                       // step171
  abHit = false;
  abSkipTo = 0;
  abFadeIn = AB_FADE;
  xfSkipTrack = false;
  return true;
}

// step171: 読む位置を変えた(seekKeep なら、画面の位置はバッファを出し終えるまで前のまま)
void seekSet(uint32_t v) {
  readPcm = v;
  if (!seekKeep) playedBytes = v;
}

// 開いた曲の途中(PCMにして pcm バイト目)から読むようにする。残りの音声データのバイト数を返す(読み込みタスクから呼ぶ)
//   WAV: PCMの位置からそのままファイルの位置が決まる
//   MP3: 曲全体の中の割合で、圧縮データの同じ割合の所へ飛ぶ(VBRだと少しずれる)。デコーダが次のフレームの頭を探す
uint32_t seekToPcm(uint32_t pcm) {
  if (pcm == 0 || totalPcm == 0 || pcm >= totalPcm) return dataSize;
  ldStop();                            // step95: 途中から: 測らない
  if (!seekKeep) abRingClear();        // step171: 割合で飛ぶと、曲の位置の数え方が少しずれる
  if (curIsFlac) {                     // step63: 目的のサンプルを含むフレームを探して、前の分は捨てる(ずれない)
    uint32_t frames = pcm / 4;
    uint64_t inF = inFramesOf(frames);   // step115
    uint32_t skip = 0;
    bool ok = flacDec.seek(inF, &skip);
    flacSkip = ok ? skip : 0;
    rateReset();                       // step115
    ts::reset();
    vr::reset();
    seekSet(ok ? frames * 4 : 0);      // step171
    if (!casActive && !seekKeep) Serial.printf("%lu秒から再生します(FLAC)\n", (unsigned long)(playedBytes / BYTES_PER_SEC));
    return dataSize;
  }
  if (curIsM4a) {                      // step97: 1つ前のかたまりからデコードして、目的のサンプルまで捨てる(ずれない)
    uint32_t frames = pcm / 4;
    uint64_t inF = inFramesOf(frames);   // step115
    bool ok = m4aDec.seek(inF);
    rateReset();                       // step115
    ts::reset();
    vr::reset();
    seekSet(ok ? frames * 4 : 0);      // step171
    if (!ok) m4aDec.rewind();
    if (!casActive && !seekKeep) Serial.printf("%lu秒から再生します(M4A)\n", (unsigned long)(playedBytes / BYTES_PER_SEC));
    return dataSize;
  }
  if (curIsOgg) {                      // step106: stb_vorbis がページを探して、目的のサンプルまで捨てる(ずれない)。step107: Opus は ogg.cpp が 80ms 前のページから
    uint32_t frames = pcm / 4;
    uint64_t inF = inFramesOf(frames);   // step115
    uint32_t t0 = millis();
    bool ok = oggDec.seek(inF);
    rateReset();                       // step115
    ts::reset();
    vr::reset();
    seekSet(ok ? frames * 4 : 0);      // step171
    if (!casActive && !seekKeep) Serial.printf("%lu秒から再生します(Ogg %s、%lums%s)\n", (unsigned long)(playedBytes / BYTES_PER_SEC), ogv::codecName(oggDec.codec()), (unsigned long)(millis() - t0),
                  ok ? "" : "。飛べなかったので頭から");
    return dataSize;
  }
  uint32_t off;
  if (curIsMp3) {
    off = (uint32_t)((uint64_t)dataSize * pcm / totalPcm);
    mp3Restart(MP3_SKIP_FRAMES * MP3_SAMPLES_PER_FRAME);   // 飛んだ直後のフレームは前のデータが無く、正しく鳴らないことがあるので捨てる
  } else {
    uint32_t frames = pcm / 4;         // 44.1kHz にした後のフレーム数
    uint64_t inF = inFramesOf(frames);   // step16: ファイルの中のフレーム数(step115: どの周波数も)
    off = (uint32_t)(inF * wavFrameBytes());
    pcm = frames * 4;
  }
  rateReset();                         // step115
  ts::reset();                         // step17
  vr::reset();                         // step19
  if (off >= dataSize) return dataSize;
  audioFile.seek(dataStart + off);
  seekSet(pcm);                        // step171
  if (!casActive && !seekKeep) Serial.printf("%lu秒から再生します\n", (unsigned long)(pcm / BYTES_PER_SEC));
  return dataSize - off;
}

// step171: 曲の頭から読むようにする(seekBy と区間リピートで使う)
uint32_t seekHead() {
  if (curIsMp3) mp3Restart(mp3OpenSkip);   // step42: 曲を開いたときと同じ(今までは何も捨てず、頭の詰め物の無音が鳴っていた)
  if (curIsFlac) { flacDec.rewind(); flacSkip = 0; }   // step63
  if (curIsM4a) m4aDec.rewind();       // step97
  if (curIsOgg) oggDec.rewind();       // step106
  rateReset();                         // step115
  ts::reset();
  vr::reset();
  audioFile.seek(dataStart);
  seekSet(0);
  xfSkipTrack = false;
  return dataSize;
}

// step171: 区間の A から読むようにする
uint32_t abSeekA() {
  const uint32_t a = abA;
  uint32_t r;
  ldStop();
  if (a == 0) {
    r = seekHead();
  } else if (curIsMp3 && abAOff != AB_NONE) {
    mp3Restart(MP3_SKIP_FRAMES * MP3_SAMPLES_PER_FRAME);
    rateReset();
    ts::reset();
    vr::reset();
    audioFile.seek(dataStart + abAOff);
    r = dataSize - abAOff;
    if (!seekKeep) playedBytes = a;
    readPcm = abALabel;
  } else {
    r = seekToPcm(a);
  }
  abSkipTo = a;
  abHit = false;
  abFadeIn = 0;
  return r;
}

// step24: 今の曲の中を sec 秒だけ飛ぶ(読み込みタスクから呼ぶ)。残りの音声データのバイト数を返す。
// 今の位置は「聞こえている所」(playedBytes)。バッファに積んであった分は捨てる
uint32_t seekBy(int sec, uint32_t remaining) {
  stopConsumer();
  xStreamBufferReset(audioBuf);
  xfReset();                           // step75: 取り込み・混ぜている途中ならやめる
  if (pendingSwitch) {                 // step39: 前の曲の残りを出している途中だった: 次の曲の頭からとして扱う
    applyPending();
    playedBytes = 0;
  }
  boundaryLeft = 0;
  ldStop();                            // step95: 飛んだ曲は測らない(頭へ戻ったときは下で測り直す)
  int64_t target = (int64_t)playedBytes + (int64_t)sec * BYTES_PER_SEC;
  // step171: 区間リピートの間は、区間の外へ飛んだら A へ
  const bool toA = (abToA && abSet) || (abOn && !sleepAtTrackEnd && (target < (int64_t)abA || target >= (int64_t)abB));
  abToA = false;
  abHit = false;
  abSkipTo = 0;
  abFadeIn = AB_FADE;
  if (toA) {
    remaining = abSeekA();
  } else if (target >= (int64_t)totalPcm) {
    remaining = 0;                     // 曲の終わりを越えた: 次の曲へ(リピートの設定に従う)
    Serial.println("飛ぶ: 曲の終わりへ");
  } else if (target < BYTES_PER_SEC / 2) {
    // 曲の頭へ(seekToPcm は 0 を「飛ばない」として扱うので、ここで戻す)
    abRingClear();                     // step171
    remaining = seekHead();
    if (ldPath.length()) { String p = ldPath; ldStart(p); }   // step95: 頭から測り直す
    Serial.println("飛ぶ: 曲の頭へ");
  } else {
    remaining = seekToPcm((uint32_t)target);
  }
  muting = false;
  return remaining;
}

// ---------------- step166: カセットモード(出力側) ----------------
bool casGlideOn() { return (setCas && setCasG) || (setRec && setRecG); }   // step172: レコードも
// 止めたあと、まだ止まりきっていない(音を出し続ける)。長く呼ばれていなければ、もう終わったことにする
bool casTail() { return paused && casGlideOn() && casG.rate > 0 && millis() - casFillAt <= 200; }

// step172: テープの「サー」か、レコードの「プチプチ」を足す(rate = 今の速さ)
void modeNoise(int16_t* out, int n) {
  if (setRec) rec::add(recZ, setRecP, casG.rate, out, n);
  else cas::addHiss(casZ, setCas ? setCasH : 0, casG.rate, out, n);
}

// audioBuf から取り出して out に入れる(BT のコールバック・i2sTask から)。返すのは音の入ったバイト数(残りは呼ぶ側で 0 に)
size_t casFill(int16_t* out, size_t frames) {
  static int16_t src[(cas::TAPS + cas::BLK + 4) * 2];   // step167: 頭の 8フレームは前の続き
  bool run = !paused, on = casGlideOn();
  uint32_t now = millis();
  if (!run && now - casFillAt > 200) casG.rate = 0;
  casFillAt = now;
  const bool isRec = setRec;           // step172
  casG.wow = setCas ? setCasF : isRec && setRecF ? setRecF + 2 : 0;     // step167
  casG.up = isRec ? rec::UP : cas::UP;
  casG.down = isRec ? rec::DOWN : cas::DOWN;
  if (!on) casG.rate = run ? cas::ONE : 0;
  if (casClear) {
    casClear = casVaried = false;
    casPrime = true;
    memset(casG.h, 0, sizeof(casG.h));
    casG.lp[0] = casG.lp[1] = 0;
    if (isRec && !casWound) rec::drop(recZ);   // step172: 曲を選んだ・飛んだ → 針を落とす
    casWound = false;
  }
  if (!run && casG.rate == 0) return 0;
  if (run && casG.rate == cas::ONE && !casG.wow) {  // ふつうの速さ: 今まで通り、そのまま流す
    size_t need = frames * 4, at = 0;
    if (casVaried && frames >= 8) {    // 受け取ってある 4フレームを先に(段差を作らない)
      casVaried = false;
      memcpy(out, casG.h + 8, 16);
      at = 16;
    }
    size_t got = xStreamBufferReceive(audioBuf, (uint8_t*)out + at, need - at, 0);
    if (got < need - at) underruns = underruns + 1;
    advancePlayed(got);
    int n = (int)((at + got) / 4);
    cas::remember(casG, out, n);
    casPrime = true;
    modeNoise(out, n);
    return at + got;
  }
  if (run && casG.rate == 0) {         // 動き出す前: 少したまるのを待つ(長くて 0.5秒)
    if (!casWaiting) { casWaiting = true; casWaitAt = now; }
    if (xStreamBufferBytesAvailable(audioBuf) < 8192 && now - casWaitAt < 500) return 0;
  }
  casWaiting = false;
  size_t used = 0;
  bool lack = false;
  if (casPrime) {
    casPrime = false;
    size_t got = xStreamBufferReceive(audioBuf, casG.h + 8, 16, 0);
    if (got < 16) { memset((uint8_t*)(casG.h + 8) + got, 0, 16 - got); lack = true; }
    used += got;
  }
  for (size_t done = 0; done < frames;) {
    int n = frames - done < (size_t)cas::BLK ? (int)(frames - done) : cas::BLK;
    size_t k = (size_t)cas::need(casG, run, n) * 4;
    int16_t* in = src + cas::TAPS * 2;
    size_t got = k ? xStreamBufferReceive(audioBuf, in, k, 0) : 0;
    if (got < k) { memset((uint8_t*)in + got, 0, k - got); lack = true; }
    used += got;
    cas::render(casG, run, src, out + done * 2, n);
    modeNoise(out + done * 2, n);
    done += n;
  }
  casVaried = true;
  if (lack) underruns = underruns + 1;
  advancePlayed(used);
  return frames * 4;
}

// 巻き戻し・早送りの切れ端を鳴らす。次が間に合わなければ、同じ切れ端をもう一度
void casWindFill(int16_t* out, size_t frames) {
  casFillAt = millis();
  casClear = true;                     // step167
  casWound = true;                     // step172
  for (size_t i = 0; i < frames; i++, out += 2) {
    if (casCur >= 0 && !casQuiet && cas::windFrame(casSnip[casCur], CAS_SNIP, casCurPos, casCurStep, casRev, out)) continue;
    int nx = casNext;
    if (nx >= 0) {
      casCur = nx;
      casCurStep = casNextStep;
      casNext = -1;
    } else if (casCur >= 0 && !casQuiet) {
      casRepeats = casRepeats + 1;
    }
    casCurPos = 0;
    out[0] = out[1] = 0;
  }
}

// 今の出力先が audioBuf から読み続けているか(BTは未接続ならコールバックが呼ばれない)
bool consumerActive() {
  // step92: 流れを止めている間も BT のコールバックは呼ばれない
  return outputMode == OUT_WIRED || (a2dp_source.is_connected() && !a2dp_source.streamHeld);
}

// step92: 一時停止・有線・曲が無いときが BT_HOLD_MS 続いたら BT の音の流れを止める。再生などですぐ戻す(loop から毎回)
//   止めている間、イヤホンはつながったまま。マルチポイントのイヤホンは、ほかの機器(スマホなど)の音を鳴らせる
const uint32_t BT_HOLD_MS = 2000;
// step146: 設定が「探さない」で出力が有線なら、BT の探すのを休ませる(loop から毎回)
void btRestUpdate() {
  bool want = setBtw == 1 && outputMode == OUT_WIRED;
  if (want == a2dp_source.restOn) return;
  a2dp_source.restOn = want;
  a2dp_source.command(BT_CMD_REST);
  Serial.printf("BT: %s\n", want ? "有線なので、イヤホンを探すのを休みます(つながっていれば切りません)" : "探すのを戻します");
}

void btStreamUpdate() {
  static uint32_t idleSince = 0;
  static bool wasIdle = false;           // (idleSince を 0 で「なし」にすると、millis() が偶数のとき now|1 が now より先になり、すぐ止めていた)
  bool idle = a2dp_source.is_connected() && (paused || noPlayable || outputMode != OUT_BT) && modeReq < 0 && !muting && !casActive   // step166: 巻き戻し・早送りの音
              && !(alTone && outputMode == OUT_BT);   // step142: アラーム音を出している間は止めない
  uint32_t now = millis();
  if (idle && !wasIdle) idleSince = now;
  wasIdle = idle;
  bool want = idle && now - idleSince >= BT_HOLD_MS;
  if (!want && a2dp_source.resumeWant) {   // step168: 戻している途中。断られていたら頼み直す
    static uint32_t kickAt = 0;
    if (now - kickAt >= 250) { kickAt = now; a2dp_source.command(BT_CMD_STREAM); }
  }
  if (want == a2dp_source.streamHold) return;
  a2dp_source.streamHold = want;
  a2dp_source.command(BT_CMD_STREAM);
  Serial.printf("BT: 音の流れを%s\n", want ? "止めます(つながったまま)" : "戻します");
}

// 今の出力先に muting を伝え、バッファに触らなくなるのを待つ。終わったら muting = false に戻すこと
void stopConsumer() {
  muteAck = false;
  muting = true;
  uint32_t t0 = millis();
  while (!muteAck && consumerActive() && millis() - t0 < 500) {
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// 出力した分だけ再生位置を進める(BTコールバック・I2Sタスクから呼ぶ)
// step17: 再生位置は曲の中の位置なので、出した量 × 速さ だけ進める(端数は次に回す)。
//   バッファに残っている分(約93ms)は前の速さのことがあるが、ずれはわずか
void addPlayed(size_t got) {
  uint32_t v = (uint32_t)got * (uint32_t)playSpeed + playedRem;
  playedBytes = playedBytes + v / 100;
  playedRem = v % 100;
}

// step39: 前の曲の残り(boundaryLeft)を出し終えたら、そこから先は次の曲として数える
void advancePlayed(size_t got) {
  uint32_t b = boundaryLeft;
  if (b > 0) {
    size_t old = got < b ? got : b;
    addPlayed(old);
    got -= old;
    if (old == b) {
      boundaryLeft = 0;
      playedBytes = boundaryStart;     // step79: 次の曲の頭を捨てたときは、その分 進めた所から(ふだん 0)
      boundaryStart = 0;
      playedRem = 0;
    } else {
      boundaryLeft = b - old;
    }
    if (got == 0) return;
  }
  addPlayed(got);
}

// step39: すき間なくつないだ次の曲を、画面の曲にする(読み込みタスクから呼ぶ)
// ---------------- step56: 長い音声のしおり ----------------
// 読み書きするのは読み込みタスクだけ(bmLoad は読み込みタスクを始める前に setup から)
const char*    BM_DIR      = "/.player";
const char*    BM_FILE     = "/.player/bookmarks.txt";
const char*    BM_TMP      = "/.player/bookmarks.txt.tmp";
const uint32_t BM_MIN_SEC  = 600;      // これより長いファイルだけ覚える
const uint32_t BM_START_SEC = 10;      // 頭からこれまでで離れたら、覚えない
const uint32_t BM_END_SEC  = 30;       // 終わりまでこれを切ったら、聞き終えたことにする
const uint32_t BM_BACK_SEC = 2;        // 少し前から鳴るように戻す
const int      BM_MAX      = 100;
const size_t   BM_PATH     = 244;
struct BmEntry { uint32_t sec; char path[BM_PATH]; };
BmEntry* bmTable = nullptr;            // PSRAM。新しいものが後ろ
int      bmCount = 0;
bool     bmDirty = false;
String   bmPath;                       // 今の曲(しおりの対象のときだけ)
uint32_t bmSeekBytes = 0;              // 開いた直後に飛ぶ位置(0 = 飛ばない)
volatile uint32_t bmNoticeSec = UINT32_MAX;   // 読み込みタスク → loop: 「しおりから」を出す

int bmFind(const char* path) {
  if (!bmTable) return -1;
  for (int i = bmCount - 1; i >= 0; i--) if (strcasecmp(bmTable[i].path, path) == 0) return i;   // FAT は大文字・小文字を区別しない
  return -1;
}

void bmRemove(const char* path) {
  int i = bmFind(path);
  if (i < 0) return;
  if (i < bmCount - 1) memmove(&bmTable[i], &bmTable[i + 1], sizeof(BmEntry) * (bmCount - 1 - i));
  bmCount--;
  bmDirty = true;
}

void bmPut(const char* path, uint32_t sec) {
  if (!bmTable || strlen(path) >= BM_PATH) return;
  int i = bmFind(path);
  if (i >= 0 && sec <= bmTable[i].sec && sec + BM_BACK_SEC >= bmTable[i].sec) return;   // 開いてすぐ離れた: 同じ位置のまま(戻し続けない)
  bmRemove(path);
  if (bmCount >= BM_MAX) {             // 一番古いものを捨てる
    memmove(&bmTable[0], &bmTable[1], sizeof(BmEntry) * (bmCount - 1));
    bmCount--;
  }
  bmTable[bmCount].sec = sec;
  strcpy(bmTable[bmCount].path, path);
  bmCount++;
  bmDirty = true;
}

void bmLoad() {
  bmTable = (BmEntry*)heap_caps_malloc(sizeof(BmEntry) * BM_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!bmTable) { Serial.println("しおり: メモリが足りないので使いません"); return; }
  if (!SD.exists(BM_FILE) && SD.exists(BM_TMP)) SD.rename(BM_TMP, BM_FILE);   // 書き直しの途中で止まっていた
  File f = SD.open(BM_FILE);
  if (f) {
    char line[BM_PATH + 16];
    while (bmCount < BM_MAX && f.available()) {
      size_t n = f.readBytesUntil('\n', line, sizeof(line) - 1);
      line[n] = 0;
      if (n > 0 && line[n - 1] == '\r') line[n - 1] = 0;
      char* tab = strchr(line, '\t');
      if (!tab || tab == line || tab[1] != '/' || strlen(tab + 1) >= BM_PATH) continue;
      *tab = 0;
      bool num = true;
      for (char* p = line; *p; p++) if (!isdigit((unsigned char)*p)) num = false;
      if (!num) continue;
      bmTable[bmCount].sec = strtoul(line, nullptr, 10);
      strcpy(bmTable[bmCount].path, tab + 1);
      bmCount++;
    }
    f.close();
  }
  Serial.printf("しおり: %d 件\n", bmCount);
}

// 変わっていれば SD に書く。開けないとき(ほかのファイルを開いているとき)は少し待ってやり直す。だめなら次の機会に
void bmFlush() {
  if (!bmDirty || !bmTable) return;
  if (!SD.exists(BM_DIR)) SD.mkdir(BM_DIR);
  SD.remove(BM_TMP);
  File f;
  for (int t = 0; t < 5 && !f; t++) {
    f = SD.open(BM_TMP, FILE_WRITE);
    if (!f) vTaskDelay(pdMS_TO_TICKS(20));
  }
  if (!f) { Serial.println("しおり: 書けませんでした"); return; }
  bool ok = true;
  for (int i = 0; i < bmCount && ok; i++) {
    char num[12];
    int k = snprintf(num, sizeof(num), "%lu\t", (unsigned long)bmTable[i].sec);
    size_t len = strlen(bmTable[i].path);
    ok = f.write((const uint8_t*)num, k) == (size_t)k && f.write((const uint8_t*)bmTable[i].path, len) == len && f.write('\n') == 1;
  }
  f.close();
  if (!ok) { SD.remove(BM_TMP); Serial.println("しおり: 書けませんでした"); return; }
  if (SD.exists(BM_FILE)) SD.remove(BM_FILE);
  if (!SD.rename(BM_TMP, BM_FILE)) { Serial.println("しおり: 名前を変えられません(次に起きたときに戻します)"); return; }
  bmDirty = false;
}

// 今の曲から離れる: 位置を覚える(書くのは bmFlush)
void bmLeave() {
  if (pendingSwitch || bmPath.length() == 0) return;   // 次の曲を積み始めていると、playedBytes は今の曲の位置とは限らない
  uint32_t sec = playedBytes / BYTES_PER_SEC, total = totalPcm / BYTES_PER_SEC;
  if (sec < BM_START_SEC || sec + BM_END_SEC >= total) bmRemove(bmPath.c_str());
  else bmPut(bmPath.c_str(), sec - BM_BACK_SEC);
}

// 曲を開いたあと(path が空なら開けなかった)。同じ曲を開き直したのは「頭から」なので、しおりを消す
void bmOpened(const String& path) {
  String prev = bmPath;
  bmPath = "";
  bmSeekBytes = 0;
  if (path.length() > 0 && totalPcm / BYTES_PER_SEC >= BM_MIN_SEC) {
    bmPath = path;
    if (prev.equalsIgnoreCase(path)) bmRemove(path.c_str());
    else {
      int i = bmFind(path.c_str());
      if (i >= 0) bmSeekBytes = bmTable[i].sec * BYTES_PER_SEC;
    }
  }
  bmFlush();
}

// 開いた曲のしおりの位置へ飛ぶ。残りの音声データのバイト数を返す
uint32_t bmApplySeek() {
  uint32_t b = bmSeekBytes;
  bmSeekBytes = 0;
  if (b == 0 || b >= totalPcm) return dataSize;
  Serial.printf("しおりから再生します: %lu秒\n", (unsigned long)(b / BYTES_PER_SEC));
  bmNoticeSec = b / BYTES_PER_SEC;
  return seekToPcm(b);
}

void bmDump() {
  Serial.printf("[シリアル] しおり %d 件(今の曲: %s)\n", bmCount, bmPath.length() ? bmPath.c_str() : "対象外");
  for (int i = 0; i < bmCount; i++) Serial.printf("  %lu秒 %s\n", (unsigned long)bmTable[i].sec, bmTable[i].path);
}

void applyPending() {
  if (!pendingSwitch) return;
  xSemaphoreTake(queueLock, portMAX_DELAY);
  nowIs(pendingIdx);                   // step170
  // 次の曲を開いている間に割り込みが入った(もう開いた曲の前にある): 今の曲の後へ移す
  int p = curPos, c = 0;
  while (nxAny && p - c > 0 && queue.kind(order[p - c - 1]) == K_NEXT) c++;
  if (c > 0) {
    std::rotate(order.begin() + p - c, order.begin() + p, order.begin() + p + 1);
    curPos = p - c;
  }
  xSemaphoreGive(queueLock);
  pendingSwitch = false;
}

// 再生順の pos 番目へ切り替える(読み込みタスクから呼ぶ)。開けない曲は飛ばして、dir の向き(1: 次、-1: 前)の曲を試す
void switchTo(int pos, int dir) {
  stopConsumer();
  xStreamBufferReset(audioBuf);
  xfReset();                           // step75
  bmLeave();                           // step56: 今の曲の位置を覚える(totalPcm が変わる前に)
  pendingSwitch = false;               // step39: 前の曲の残りは捨てたので、待っていた切り替えはやめる(下で決め直す)
  boundaryLeft = 0;
  noPlayable = false;

  uint32_t ver = queueVersion;
  int n = orderSize();
  int opened = -1, openedIdx = -1;
  String openedPath;                   // step56
  for (int i = 0; i < n; i++) {
    int k = ((pos + dir * i) % n + n) % n;
    String path;
    int idx;
    if (!queuePath(k, path, idx)) break;
    if (openTrack(path)) { opened = k; openedIdx = idx; openedPath = path; break; }
    Serial.printf("飛ばします: %s\n", path.c_str());
    nxFailed(idx);                     // step170
  }
  playedBytes = 0;

  // 開いている間に loop がキューを入れ替えたり混ぜ直したりしていることがあるので、ロックを取ってから決める
  xSemaphoreTake(queueLock, portMAX_DELAY);
  if (opened >= 0 && ver == queueVersion) {
    nowIs(openedIdx);                  // step170
  } else {
    curIdx = -1;
    curPos = -1;
    abClear();                         // step171
  }
  xSemaphoreGive(queueLock);
  if (opened < 0) {
    if (audioFile) audioFile.close();
    dataSize = 0;
    noPlayable = true;
  }
  bmOpened(openedPath);                // step56: 音を止めている間に書く
  muting = false;
}

// step39: 曲の最後まで積んだとき、次の曲(pos)をすき間なく開く(読み込みタスクから呼ぶ)。バッファは捨てない。
// 開けた曲までの間の曲は飛ばす。開けない・キューが入れ替わったときは false(呼んだ側が今まで通りに切り替える)
bool switchGapless(int pos) {
  uint32_t ver = queueVersion;
  int n = orderSize();
  for (int i = 0; i < n; i++) {
    int k = (pos + i) % n;
    String path;
    int idx;
    if (!queuePath(k, path, idx)) return false;
    if (bmFind(path.c_str()) >= 0) return false;   // step56: しおりのある曲は、普通に切り替えてそこへ飛ぶ
    if (openTrack(path)) {
      if (ver != queueVersion) return false;
      if (bmPath.length()) bmRemove(bmPath.c_str());   // step56: 前の曲は最後まで聞いた
      bmPath = totalPcm / BYTES_PER_SEC >= BM_MIN_SEC ? path : String();
      bmSeekBytes = 0;
      bmFlush();
      pendingIdx = idx;
      uint32_t b = xStreamBufferBytesAvailable(audioBuf);
      if (b == 0) {                    // もう出し終えていた: すぐ切り替える
        playedBytes = 0;
        pendingSwitch = true;
        applyPending();
      } else {
        boundaryLeft = b;              // 先に覚えてから、次の曲を積み始める
        pendingSwitch = true;
      }
      Serial.printf("すき間なく次の曲へ(前の曲の残り %lu バイト)\n", (unsigned long)b);
      return true;
    }
    Serial.printf("飛ばします: %s\n", path.c_str());
    nxFailed(idx);                     // step170
  }
  return false;
}

// 出力先の切り替え要求があれば処理する(読み込みタスクから呼ぶ)。
// バッファの中身はそのまま残すので、新しい出力先で続きから鳴る
void applyModeReq() {
  int m = modeReq;
  if (m < 0) return;
  modeReq = -1;
  if (m == outputMode) return;
  stopConsumer();
  outputMode = m;
  muting = false;
  Serial.printf("出力先: %s\n", m == OUT_BT ? "BT" : "有線");
}

// PCM(16bitステレオ、4の倍数バイト)をバッファに積む。空きができるまで待つ。
// 待っている間に曲の切り替えが来たら捨てて false を返す(読み込みタスクから呼ぶ)
// step22: イコライザーは出力側に移した(step21 はここで積む前にかけていた)
// step75: ためてよい量は fillLimit まで(ふだん 64KB、クロスフェードの準備の間だけ多く)
bool pushRaw(const uint8_t* p, size_t n) {
  if (casActive) {                     // step166: 巻き戻し・早送りの間は、積まずに切れ端へ
    if (!casCapOn) return false;
    uint32_t f = n / 4;
    if (f > CAS_SNIP - casCapN) f = CAS_SNIP - casCapN;
    memcpy(casSnip[casCapTo] + casCapN * 2, p, f * 4);
    casCapN += f;
    if (casCapN >= CAS_SNIP) casCapOn = false;
    return casCapOn;                   // いっぱいになったら、残りは捨ててもらう
  }
  if (xStreamBufferBytesAvailable(audioBuf) + n > fillLimit || xStreamBufferSpacesAvailable(audioBuf) < n) {
    uint32_t t0 = micros();            // step18: 待った時間を数える
    while (xStreamBufferBytesAvailable(audioBuf) + n > fillLimit || xStreamBufferSpacesAvailable(audioBuf) < n) {
      if (switchReq >= 0 || seekReq != 0 || readerStop || casWind != 0) { tmWait = tmWait + (micros() - t0); return false; }
      applyModeReq();            // 一時停止中でも出力先は切り替えられるように
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    tmWait = tmWait + (micros() - t0);
  }
  uint32_t t1 = micros();
  xStreamBufferSend(audioBuf, p, n, 0);
  tmPush = tmPush + (micros() - t1);   // step103
  return true;
}

// ---------------- step75: クロスフェード ----------------
// 曲の終わりの X 秒(設定)を、出さずに xfTail に取っておき、次の曲を開いて、頭の X 秒と混ぜて積む。
// デコーダもファイルも 1つずつで済む。取り込んでいる間は何も積まないので、その前にバッファを多めにためておく(準備)。
// 取り込みの途中でバッファが減りすぎたら(重い条件)、やめて取り込んだ分をそのまま積む(今までのすき間なくつなぐのと同じ音になる)
const uint32_t XF_LEAD_BYTES  = 4UL * 44100 * 4;   // 重ね始めの 4秒前から多めにためる
const size_t   XF_START_MIN   = 44100 * 4;         // 取り込みを始めるとき、バッファにこれだけ(1秒)なければ重ねない
const size_t   XF_LOW         = 44100 * 4 / 4;     // 取り込みの途中でこれ(0.25秒)を切ったらやめる
const int      XF_SILENCE     = 100;               // 曲の終わりの無音とみなす大きさ(約 -50dB)
static int16_t xfCurve[257];           // 0〜256 の位置の、入ってくる側の大きさ(sin。出ていく側は 256 - 位置)。Q15
static bool    xfCurveReady = false;

void xfReset() {                       // 曲を変えた・飛んだ: やめる(取り込んだ分は捨てる)
  if (xfState != XF_OFF) Serial.println("クロスフェード: やめました(曲を変えた・飛んだ)");
  xfState = XF_OFF;
  xfLen = xfPos = 0;
  fillLimit = audioBufBytes;
  xfSkip = 0;                          // step79
  boundaryStart = 0;
}

// 取り込んだ分を、混ぜずにそのまま積む(やめるとき)
void xfFlushTail(const char* why) {
  Serial.printf("クロスフェード: やめて、そのまま続けます(%s、取り込んだ %lu ms)\n", why, (unsigned long)(xfLen * 1000 / 44100));
  xfState = XF_OFF;
  xfSkipTrack = true;
  xfGiveUp++;
  size_t off = 0, total = xfLen * 4;
  while (off < total) {
    size_t k = total - off < 4096 ? total - off : 4096;
    if (!pushRaw((const uint8_t*)xfTail + off, k)) break;   // 曲の切り替えが来た: 捨てる
    off += k;
  }
  xfLen = 0;
  fillLimit = audioBufBytes;
}

// 「重ねない曲: 同じアルバム」のとき、今の曲と次の曲のタグを読む(読み込みタスクで。画面のタグとは別のメモリ)
tg::Info* xfInfo[2] = { nullptr, nullptr };
uint8_t*  xfTagWork = nullptr;
bool xfReadTags(const String& path, int which) {
  if (!xfInfo[which]) xfInfo[which] = (tg::Info*)heap_caps_malloc(sizeof(tg::Info), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!xfTagWork) xfTagWork = (uint8_t*)heap_caps_malloc(tg::WORK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!xfInfo[which] || !xfTagWork) return false;
  File f = SD.open(path);
  if (!f) return false;                // ほかでファイルを開いていて開けないこともある(そのときはフォルダで見分ける)
  bool ok;
  if (endsWithNoCase(path.c_str(), ".flac")) ok = fl::readTags(tagReadFile, &f, f.size(), xfInfo[which], xfTagWork);
  else if (endsWithNoCase(path.c_str(), ".mp3")) ok = tg::readMp3(tagReadFile, &f, f.size(), xfInfo[which], xfTagWork);
  else if (endsWithNoCase(path.c_str(), ".m4a")) ok = m4a::readTags(tagReadFile, &f, f.size(), xfInfo[which], xfTagWork);   // step97
  else if (isOggName(path.c_str())) ok = ogv::readTags(tagReadFile, &f, f.size(), xfInfo[which], xfTagWork);   // step106
  else ok = tg::readWav(tagReadFile, &f, f.size(), xfInfo[which], xfTagWork);
  f.close();
  return ok;
}

// 次の曲の条件: 次がある・同じフォルダでない(アルバムはすき間なくつなぐ)・次の曲にしおりが無い・短すぎない など。
// 重ねられないときは理由を返す(重ねられるなら nullptr)
// (runner 0114 で長い曲ばかり再生されて一度も重ならなかったが、ユーザーが触っていたためで、長い曲は重ねない仕様のままでよいと確認した)
const char* xfWhyNot(uint32_t xBytes) {
  if (sleepAtTrackEnd) return "スリープタイマー「この曲の終わりまで」";
  if (curPos < 0) return "曲がない";
  bool wrap;
  const int next = nextPos(wrap);      // step170
  if (repeatMode == REP_ONE && next == curPos) return "1曲リピート";
  if (bmPath.length()) return "長い曲(10分以上。しおりを覚える曲)";
  if (totalPcm < xBytes * 2 + 10UL * BYTES_PER_SEC) return "短い曲";
  if (wrap && (repeatMode == REP_OFF || orderSize() == 0)) return "最後の曲";
  String np, cp;
  int idx, ci;
  if (!queuePath(curPos, cp, ci) || !queuePath(next, np, idx)) return "次の曲が分からない";
  if (bmFind(np.c_str()) >= 0) return "次の曲にしおりがある(しおりの所から始める)";
  if (setXfA == XFA_NONE) return nullptr;   // step76: フォルダもアルバムも見ない
  int a = np.lastIndexOf('/'), b = cp.lastIndexOf('/');
  bool sameDir = a == b && a >= 0 && np.substring(0, a).equalsIgnoreCase(cp.substring(0, b));
  if (setXfA == XFA_ALBUM) {           // タグのアルバム名で見分ける(両方にアルバム名があるときだけ。無ければ下のフォルダで)
    if (xfReadTags(cp, 0) && xfReadTags(np, 1) && xfInfo[0]->album[0] && xfInfo[1]->album[0]) {
      const tg::Info* p = xfInfo[0];
      const tg::Info* q = xfInfo[1];
      bool same = strcasecmp(p->album, q->album) == 0 &&
                  (!p->albumArtist[0] || !q->albumArtist[0] || strcasecmp(p->albumArtist, q->albumArtist) == 0);
      Serial.printf("クロスフェード: アルバム [%s / %s] → [%s / %s] %s\n", p->album, p->albumArtist, q->album, q->albumArtist, same ? "同じ" : "ちがう");
      return same ? "同じアルバムの曲" : nullptr;
    }
    if (sameDir) return "同じフォルダの曲(アルバム名が無い・読めないので、フォルダで見分けた)";
    return nullptr;
  }
  if (sameDir) return "同じフォルダの曲";
  return nullptr;
}

// step79: 取り込みを始める所(xfStartAt)を決める。重ねる長さは 秒(設定)か 拍(.bpm があれば)。
//   「拍の頭から」なら、今の曲の小節の頭(最初の拍 + 4拍 × k)で、曲の終わりまで長さ以上あるうち一番遅い所から取り込む
//   (取り込む長さは 6秒まで。超えるときはそろえない)。重ねる長さは、取り込んだ長さ(終わりの無音を落とした後)になる
bool xfPlan() {
  float xsec = XF_SECS[setXf];
  bool wrap;
  xfPlanGen = nxGen;                   // step170
  const int next = nextPos(wrap);
  String cp, np;
  int i1, i2;
  xfBpmA = xfOffA = xfBpmB = xfOffB = 0;
  int meterA = 4;                      // step82: 今の曲の終わりの区間の拍子
  const float endSec = (float)totalPcm / BYTES_PER_SEC;
  if ((setXfB || setXfQ) && queuePath(curPos, cp, i1) && queuePath(next, np, i2)) {
    {
      BpmMap ma;                       // step82: 今の曲は、終わりの近く(終わりの 3秒前)の区間の BPM と始まり(小節の頭)
      if (bpmReadMap(cp, ma)) {
        int sg = bpmSegAt(ma, endSec - 3.0f);
        xfBpmA = ma.b[sg];
        xfOffA = ma.t[sg];
        meterA = ma.m[sg];
        if (ma.n > 1) Serial.printf("クロスフェード: 今の曲は途中で BPM が変わる(区間 %d / %d を使う)\n", sg + 1, ma.n);
      }
    }
    bpmRead(np, xfBpmB, xfOffB);
  }
  if (setXfB && xfBpmA > 0) {
    xsec = XFB_BEATS[setXfB] * 60.0f / xfBpmA;
    if (xsec < 1.0f) xsec = 1.0f;
    if (xsec > 6.0f) xsec = 6.0f;
  }
  float startSec = endSec - xsec;
  bool aligned = false;
  if (setXfQ && xfBpmA > 0) {
    const float bar = meterA * 60.0f / xfBpmA;    // step82: 拍子
    float b = xfOffA + floorf((startSec - xfOffA) / bar) * bar;
    if (b >= 0.0f && b >= xfOffA - 0.001f && endSec - b <= 6.0f) { startSec = b; aligned = true; }   // step82: 区間の中で
  }
  if (startSec < 0.0f) return false;
  xfStartAt = (uint32_t)(startSec * BYTES_PER_SEC) & ~3UL;
  Serial.printf("クロスフェード: 今の曲 BPM %.1f(最初の拍 %.2f秒)・次の曲 BPM %.1f(%.2f秒)、重ねる長さ %.2f秒%s、%.2f秒から取り込む\n",
                xfBpmA, xfOffA, xfBpmB, xfOffB, endSec - startSec, aligned ? "(小節の頭から)" : "", startSec);
  if (xfBpmA > 0 && xfBpmB > 0 && fabsf(xfBpmA - xfBpmB) > 3.0f) Serial.println("クロスフェード: 2曲の BPM が違うので、重なる所の拍はずれていきます");
  return readPcm <= xfStartAt + BYTES_PER_SEC / 2;   // もう過ぎていたら(終わり近くへ飛んだ など)重ねない
}

// step79: 準備の間に、取り込みを始める所まで来たら取り込みを始める
void xfMaybeCapture() {
  if (xfState != XF_ARMED || readPcm < xfStartAt) return;
  {
    size_t level = xStreamBufferBytesAvailable(audioBuf);
    if (level < XF_START_MIN) {
      Serial.printf("クロスフェード: バッファが %lu ms しかないので重ねません\n", (unsigned long)(level * 1000 / BYTES_PER_SEC));
      xfState = XF_OFF;
      xfSkipTrack = true;
      xfGiveUp++;
      fillLimit = audioBufBytes;
      return;
    }
    xfState = XF_CAPTURE;
    xfLen = 0;
    Serial.printf("クロスフェード: 曲の終わりを取り込みます(バッファ %lu ms)\n", (unsigned long)(level * 1000 / BYTES_PER_SEC));
  }
}

// 読み込むたびに: 曲の終わりが近づいたら準備(どこから取り込むかを決めて、バッファを多めにためる)、来たら取り込みを始める
// step79: 準備は「終わりの 6秒 + 4秒 前」から(重ねる長さが拍で決まるので、いちばん長いときに合わせる)
void xfUpdate() {
  if (setXf == 0 || xfSkipTrack || audioBufCap <= audioBufBytes || totalPcm == 0) return;
  if (xfState == XF_CAPTURE || xfState == XF_MIX) return;
  const uint32_t left = totalPcm > readPcm ? totalPcm - readPcm : 0;
  if (xfState == XF_OFF) {
    if (left > 6UL * BYTES_PER_SEC + XF_LEAD_BYTES) return;
    const char* why = xfWhyNot(XF_SECS[setXf] * BYTES_PER_SEC);
    if (why) { Serial.printf("クロスフェード: この曲の終わりは重ねません(%s)\n", why); xfSkipTrack = true; return; }
    if (!xfPlan()) { Serial.println("クロスフェード: 取り込む所を過ぎていたので重ねません"); xfSkipTrack = true; return; }
    if (!xfTail) xfTail = (int16_t*)heap_caps_malloc(XF_TAIL_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!xfTail) { Serial.println("クロスフェード: メモリが足りません"); xfSkipTrack = true; return; }
    xfState = XF_ARMED;
    fillLimit = audioBufCap - 8192;
    Serial.println("クロスフェード: 準備(バッファを多めにためます)");
  }
  xfMaybeCapture();
}

// 次の曲をすき間なく開けた: 取り込んだ終わりの無音を落として、混ぜ始める
void xfStartMix() {
  while (xfLen > 0 && abs(xfTail[xfLen * 2 - 2]) < XF_SILENCE && abs(xfTail[xfLen * 2 - 1]) < XF_SILENCE) xfLen--;
  fillLimit = audioBufBytes;
  if (xfLen < 44100 / 10) {            // ほとんど無音だった: 混ぜずにそのまま
    xfFlushTail("曲の終わりがほとんど無音");
    xfGiveUp--;                        // やめたのではない
    return;
  }
  if (!xfCurveReady) {
    for (int i = 0; i <= 256; i++) xfCurve[i] = (int16_t)lroundf(sinf(i / 256.0f * 1.5707963f) * 32767.0f);
    xfCurveReady = true;
  }
  xfPos = 0;
  xfState = XF_MIX;
  xfDone++;
  if (xfPlanGen != nxGen) xfBpmB = xfOffB = 0;   // step170: 準備の後に次の曲が変わった(前の次の曲の拍で頭を捨てない)
  // step79: 「拍の頭から」で次の曲に .bpm があれば、次の曲は最初の拍から入れる(頭の分を捨てる。表示の位置はその分 進める)
  if (setXfQ && xfBpmB > 0 && xfOffB > 0.0f) {
    const uint32_t song = (uint32_t)(xfOffB * BYTES_PER_SEC) & ~3UL;
    xfSkip = (uint32_t)((uint64_t)song * 100 / (playSpeed > 0 ? playSpeed : 100)) & ~3UL;   // 積む側は速さを変えた後
    if (boundaryLeft == 0) playedBytes = song;   // 前の曲はもう出し終えていた
    else boundaryStart = song;
  }
  Serial.printf("クロスフェード: 重ねます(%lu ms%s)\n", (unsigned long)(xfLen * 1000 / 44100), xfSkip ? "、次の曲は最初の拍から" : "");
}

// 次の曲の音 s(frames フレーム)に、前の曲の終わりを混ぜる(その場で変える)。
// 入ってくる側は sin、出ていく側は cos で、大きさの合計が下がらないようにする(足して大きすぎる所は止める)
void xfMix(int16_t* s, size_t frames) {
  for (size_t f = 0; f < frames; f++) {
    if (xfPos >= xfLen) { xfState = XF_OFF; xfLen = xfPos = 0; Serial.println("クロスフェード: 終わり"); return; }
    const int k = (int)((uint64_t)xfPos * 256 / xfLen);
    const int32_t gi = xfCurve[k], go = xfCurve[256 - k];
    for (int c = 0; c < 2; c++) {
      int32_t v = ((int32_t)s[f * 2 + c] * gi + (int32_t)xfTail[xfPos * 2 + c] * go) >> 15;
      s[f * 2 + c] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
    }
    xfPos++;
  }
}

// ---------------- step115: シリアル ratetest(いろいろな周波数の曲を本当に鳴らして、44.1kHz になった音を測る) ----------------
//   /ratetest の曲(tools/make_rate_tests.py。左 = 1kHz −6dB、右 = 1kHz −12dB と、高い周波数の曲は 12kHz に折り返す音)を
//   頭から順に鳴らし、pushPcm に来た音(44.1kHz、ReplayGain の前)を曲ごとに測る:
//   長さ(3秒 = 132300 フレームと比べる)、0.5〜1.5秒(44100 フレーム = 1kHz がちょうど 1000回)の 1kHz の大きさ・それ以外(雑音)、右の 12kHz。
//   1kHz・12kHz は 441 フレームで繰り返すので、表(Q28)と掛けて int64 で足す。
//   シャッフル・リピート・クロスフェードは試験の間だけ切る(覚えない)。速さ 1.0・高さ 0 で
const int RT_MAX = 24;
const uint32_t RT_W0 = 22050, RT_W1 = 66150;
struct RtRes { char name[32]; uint32_t rate; uint32_t frames; int64_t s2[2]; int64_t c1[2], s1[2], c12, s12; uint32_t und0, und1; };
bool rtLoad = false;                   // rateload(/rateload の長い曲で途切れないかだけ見る)
RtRes* rtRes = nullptr;                // PSRAM
int32_t* rtTab = nullptr;              // cos1k・sin1k・cos12k・sin12k の 441 ずつ(Q28、PSRAM。Q15 だと表の丸めで SN が 56dB くらいまでしか測れなかった)
const double RT_ONE = 268435456.0;     // 2^28(16bit × Q28 を 44100 回足しても int64 に入る)
volatile int rtCount = -1;             // 測っている曲の数(-1 = 試験していない)
int rtPlanned = 0;                     // 測る曲の数(リピートなしで最後まで行くと 1曲目を開いて止まるので、その分は数えない)
int rtPhase = 0;                       // 0〜440
uint32_t rtStartAt = 0;
int rtSaveXf = 0, rtSaveRep = 0;
bool rtSaveShuf = false;

// 読み込みタスク(openTrack): 次の曲を測り始める
void rtTrackStart(const String& path) {
  if (rtCount < 0 || !rtRes || rtCount >= rtPlanned) return;
  RtRes& r = rtRes[rtCount];
  memset(&r, 0, sizeof(r));
  String nm = path.substring(path.lastIndexOf('/') + 1);
  strncpy(r.name, nm.c_str(), sizeof(r.name) - 1);
  r.rate = fileRate;
  r.und0 = underruns;
  if (rtCount > 0) rtRes[rtCount - 1].und1 = underruns;
  rtPhase = 0;
  rtCount = rtCount + 1;
}

// 読み込みタスク(pushPcm の頭): 来た音を足す
void rtTap(const int16_t* s, size_t frames) {
  if (rtCount <= 0 || !rtRes) return;
  RtRes& r = rtRes[rtCount - 1];
  for (size_t i = 0; i < frames; i++) {
    uint32_t k = r.frames + i;
    if (k >= RT_W0 && k < RT_W1) {
      int32_t L = s[2 * i], R = s[2 * i + 1];
      int ph = rtPhase;
      r.s2[0] += L * L; r.s2[1] += R * R;
      r.c1[0] += (int64_t)L * rtTab[ph];       r.s1[0] += (int64_t)L * rtTab[441 + ph];
      r.c1[1] += (int64_t)R * rtTab[ph];       r.s1[1] += (int64_t)R * rtTab[441 + ph];
      r.c12   += (int64_t)R * rtTab[882 + ph]; r.s12   += (int64_t)R * rtTab[1323 + ph];
      rtPhase = ph == 440 ? 0 : ph + 1;
    }
  }
  r.frames += frames;
}

// loop: 結果を出して元に戻す
void rateTestEnd() {
  int n = rtCount;
  rtCount = -1;
  int pass = 0;
  if (n > 0) rtRes[n - 1].und1 = underruns;
  if (rtLoad) {
    for (int i = 0; i < n; i++) {
      RtRes& r = rtRes[i];
      uint32_t u = r.und1 - r.und0;
      if (u == 0) pass++;
      Serial.printf("[周波数試験] %s: %luHz 長さ %.1f秒 underrun +%lu%s\n", r.name, (unsigned long)r.rate, r.frames / 44100.0, (unsigned long)u, u ? " NG" : " 合格");
    }
    Serial.printf("[周波数試験] 途切れなし %d / %d(%lu秒)\n", pass, n, (unsigned long)((millis() - rtStartAt) / 1000));
    setXf = rtSaveXf; repeatMode = rtSaveRep; setShuffle(rtSaveShuf);
    return;
  }
  const double N = RT_W1 - RT_W0;
  for (int i = 0; i < n; i++) {
    RtRes& r = rtRes[i];
    double amp[2], snr[2];
    for (int c = 0; c < 2; c++) {
      double C = (double)r.c1[c] / RT_ONE, S = (double)r.s1[c] / RT_ONE;
      double a = 2.0 * sqrt(C * C + S * S) / N;            // 1kHz の振幅
      double pw = (double)r.s2[c] / N, sig = a * a / 2;
      amp[c] = 20 * log10(a / 32768.0 + 1e-12);
      snr[c] = 10 * log10(sig / (pw - sig > 1e-3 ? pw - sig : 1e-3));
    }
    double C12 = (double)r.c12 / RT_ONE, S12 = (double)r.s12 / RT_ONE;
    double a12 = 20 * log10(2.0 * sqrt(C12 * C12 + S12 * S12) / N / 32768.0 + 1e-12);
    bool hi = r.rate > 48000;
    bool lossy = strstr(r.name, ".ogg") || (strstr(r.name, ".m4a") && strstr(r.name, "aac"));
    double need = lossy ? 30 : (r.rate < 16000 ? 50 : 60);   // Vorbis 22kHz q6 は PC の ffmpeg で測っても 31〜34dB(圧縮の分)
    long dlen = (long)r.frames - 132300;
    bool ok = r.frames >= RT_W1 && labs(dlen) <= 300 && fabs(amp[0] + 6.02) < 0.2 && fabs(amp[1] + 12.04) < 0.2 &&
              snr[0] >= need && snr[1] >= need - 6 && (!hi || a12 < -70);
    if (ok) pass++;
    Serial.printf("[周波数試験] %s: %luHz 長さ %lu(%+ld) 1kHz 左 %.2fdB 右 %.2fdB SN 左 %.1fdB 右 %.1fdB 12kHz %.1fdB%s\n", r.name, (unsigned long)r.rate,
                  (unsigned long)r.frames, dlen, amp[0], amp[1], snr[0], snr[1], a12, ok ? " 合格" : " NG");
  }
  Serial.printf("[周波数試験] %d / %d 合格(%lu秒)\n", pass, n, (unsigned long)((millis() - rtStartAt) / 1000));
  setXf = rtSaveXf;
  repeatMode = rtSaveRep;
  setShuffle(rtSaveShuf);
}

void rateTestStart(int load) {          // step164: 2 = /chload
  if (rtCount >= 0) { Serial.println("[周波数試験] 試験中です"); return; }
  if (playSpeed != 100 || pitchSemi != 0) { Serial.println("[周波数試験] 速さ 1.0・高さ 0 にしてから(speed 100 / pitch 0)"); return; }
  if (!rtRes) rtRes = (RtRes*)heap_caps_calloc(RT_MAX, sizeof(RtRes), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!rtTab) {
    rtTab = (int32_t*)heap_caps_malloc(441 * 4 * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (rtTab) for (int i = 0; i < 441; i++) {
      double a1 = 2 * M_PI * 1000.0 * i / 44100.0, a12 = 2 * M_PI * 12000.0 * i / 44100.0;
      rtTab[i] = (int32_t)lround(cos(a1) * RT_ONE);  rtTab[441 + i] = (int32_t)lround(sin(a1) * RT_ONE);
      rtTab[882 + i] = (int32_t)lround(cos(a12) * RT_ONE); rtTab[1323 + i] = (int32_t)lround(sin(a12) * RT_ONE);
    }
  }
  if (!rtRes || !rtTab) { Serial.println("[周波数試験] メモリが足りません"); return; }
  NameList list;
  rtLoad = load != 0;
  const char* dir = load == 2 ? "/chload" : load ? "/rateload" : "/ratetest";
  const char* dirs[] = { dir };
  collectEntries(dirs, 1, 1 << K_AUDIO, false, list);
  int first = -1, cnt = 0;
  for (int i = 0; i < list.size(); i++) if (list.kind(i) == K_AUDIO) { if (first < 0) first = i; cnt++; }
  if (first < 0) { Serial.printf("[周波数試験] %s に曲がありません\n", dir); return; }
  rtPlanned = cnt < RT_MAX ? cnt : RT_MAX;
  if (cnt > RT_MAX) Serial.printf("[周波数試験] 曲が多いので最初の %d 曲だけ測ります\n", RT_MAX);
  rtSaveXf = setXf; rtSaveRep = repeatMode; rtSaveShuf = shuffleOn;
  setXf = 0;
  repeatMode = REP_OFF;
  setShuffle(false);
  rtPhase = 0;
  rtStartAt = millis();
  rtCount = 0;
  srcKind = SRC_FOLDER;
  String sp = String(dir) + "/";
  srcPath = sp;
  Serial.printf("[周波数試験] %s の %d 曲を頭から鳴らして%s\n", dir, cnt, load ? "、途切れないか見ます" : "測ります(1曲 3秒)");
  setQueue(list, sp.c_str(), first);
}

// loop から: 最後の曲が終わって止まったら結果を出す(4分で打ち切り)
void rateTestPoll() {
  if (rtCount < 0) return;
  if (millis() - rtStartAt > 400000UL) { Serial.println("[周波数試験] 400秒たったのでやめます"); rateTestEnd(); return; }
  if (millis() - rtStartAt > 3000 && rtCount > 0 && (paused || noPlayable) && boundaryLeft == 0) rateTestEnd();
}

// step115: SD の速さ。sdhz N で NVS に覚え、次に起きたときから(SD を始め直すのは起動のときだけ)
void sdHzCmd(int m) {
  if (m < 0) {
    Serial.printf("[SD] 今の速さ %uMHz(選べる: 4 10 16 20 27 40。sdhz N のあと再起動で効きます)\n", sdHzMhz);
    return;
  }
  bool ok = false;
  for (uint8_t c : SD_HZ_CHOICES) if (c == m) ok = true;
  if (!ok) { Serial.println("[SD] 4 10 16 20 27 40 のどれかにしてください"); return; }
  Preferences p;
  p.begin("fw", false);
  p.putUChar("sdmhz2", (uint8_t)m);
  p.end();
  Serial.printf("[SD] 次に起きたときから %dMHz にします(今は %uMHz)\n", m, sdHzMhz);
}

// step115: SD を読む速さと、同じ所を 2回読んで同じか(線の具合)。名前が無ければ /rateload の一番大きな曲。一時停止して使う
void sdBench(const char* path) {
  String best = path ? String(path) : String();
  if (!path) {
    File d = SD.open("/rateload");
    size_t big = 0;
    if (d) {
      bool isDir = false;
      for (String nm = d.getNextFileName(&isDir); nm.length(); nm = d.getNextFileName(&isDir)) {
        if (isDir) continue;
        File f = SD.open(nm);
        if (f && f.size() > big) { big = f.size(); best = nm; }
        if (f) f.close();
      }
      d.close();
    }
    if (!best.length()) { Serial.println("[SD] /rateload に読むファイルがありません(sdbench /パス も使えます)"); return; }
  }
  const size_t CH = 6144, TOTAL = 4u << 20;
  uint8_t* buf = (uint8_t*)heap_caps_malloc(CH, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!buf) { Serial.println("[SD] メモリが足りません"); return; }
  uint32_t sum[2] = { 0, 0 }, us[2] = { 0, 0 };
  size_t got[2] = { 0, 0 };
  for (int pass = 0; pass < 2; pass++) {
    File f = SD.open(best);
    if (!f) { Serial.printf("[SD] %s を開けません\n", best.c_str()); heap_caps_free(buf); return; }
    uint32_t t0 = micros(), h = 2166136261u;
    while (got[pass] < TOTAL) {
      int r = f.read(buf, CH);
      if (r <= 0) break;
      for (int i = 0; i < r; i++) h = (h ^ buf[i]) * 16777619u;
      got[pass] += r;
    }
    us[pass] = micros() - t0;
    sum[pass] = h;
    f.close();
  }
  heap_caps_free(buf);
  for (int pass = 0; pass < 2; pass++)
    Serial.printf("[SD] %uMHz %s: %u バイトを %.2f秒(%.0f KB/秒)\n", sdHzMhz, best.c_str(), (unsigned)got[pass], us[pass] / 1e6,
                  got[pass] / 1024.0 / (us[pass] / 1e6 + 1e-9));
  Serial.printf("[SD] 2回読んだ中身は%s\n", (sum[0] == sum[1] && got[0] == got[1]) ? "同じ(合格)" : "違う(NG。線か速さが合っていない)");
}

bool pushPcm(const uint8_t* p, size_t n) {
  if (xfSkip > 0) {                    // step79: 次の曲の最初の拍より前を捨てる
    size_t d = n < xfSkip ? n : xfSkip;
    xfSkip -= d;
    p += d;
    n -= d;
    if (n == 0) return true;
  }
  if (rtCount > 0) rtTap((const int16_t*)p, n / 4);   // step115
  rgScale((int16_t*)p, n / 2);         // step57: 渡された音はこのあと使われないので、その場で変える
  if (xfState == XF_CAPTURE) {         // step75: 曲の終わりを取り込む(積まない)
    size_t level = xStreamBufferBytesAvailable(audioBuf);
    if (level < XF_LOW) xfFlushTail("バッファが減りすぎた");
    else if (xfLen * 4 + n > XF_TAIL_BYTES) xfFlushTail("取り込む所がいっぱい");
    else {
      memcpy(xfTail + xfLen * 2, p, n);
      xfLen += n / 4;
      return true;
    }
  }
  if (xfState == XF_MIX) xfMix((int16_t*)p, n / 4);   // step75: 次の曲の頭に、前の曲の終わりを混ぜる
  return pushRaw(p, n);
}

// step18: 今の曲の周波数の PCM を積む。48kHz なら 44.1kHz にしてから積む(読み込みタスクから呼ぶ)
//   step17 は「44.1kHz にする → 速さを変える」の順だったが、step18 は「速さを変える → 44.1kHz にする」の順にした。
//   1.5倍のとき、変換する量が 1.0倍のときと同じになる(step17 は 1.5倍分を変換していた)
// step19: 高さを変えているとき(vrOn)は vr で読み出す(48kHz → 44.1kHz もこれでする)
bool pushRate(const int16_t* in, size_t frames) {
  if (vrOn) {
    while (frames > 0) {
      size_t lim = vr::maxIn();        // step115: 8k〜32kHz は出力が多いので少しずつ
      size_t f = frames < lim ? frames : lim;
      uint32_t t0 = micros();
      size_t o = vr::process(in, f, vrOut);
      tmRs = tmRs + (micros() - t0);
      if (o > 0 && !pushPcm((const uint8_t*)vrOut, o * 4)) return false;
      in += f * 2;
      frames -= f;
    }
    return true;
  }
  if (curRate != 48000) return pushPcm((const uint8_t*)in, frames * 4);
  while (frames > 0) {
    size_t f = frames < rs48::MAX_IN ? frames : rs48::MAX_IN;
    uint32_t t0 = micros();
    size_t o = rs48::process(in, f, rsOut);
    tmRs = tmRs + (micros() - t0);
    if (o > 0 && !pushPcm((const uint8_t*)rsOut, o * 4)) return false;
    in += f * 2;
    frames -= f;
  }
  return true;
}

// step17: 速さを変える所に残っている音を、そのまま積んで空にする(速さを変えたとき・曲の終わり)
bool flushStretch() {
  ts::finish();
  size_t o;
  while ((o = ts::take(tsOut, ts::OUT_FRAMES)) > 0) {
    if (!pushRate(tsOut, o)) { ts::reset(); return false; }
  }
  ts::reset();
  return true;
}

// step17: PCM(16bitステレオ、今の曲の周波数)を、今の速さにしてから積む(読み込みタスクから呼ぶ)
// step18: 速さを変えるのは曲の周波数のまま(48kHz なら 48kHz で。切れ端は 36.75ms になるが問題ない)
// step19: 速さ sp(×100)・高さ pt(半音)にする。
//   高さ p 倍 = 速さの計算で sp/p 倍にしてから、vr で 曲の周波数×p/44100 の割合で読み出す
// step102: 48kHz の変換・速さ・高さの作業用(内蔵 RAM に 約36KB)は、使う間だけ持つ。
//   読み込みタスクの configAudio(曲を開いたとき・速さ/高さを変えたとき)で決める。取るときは内蔵 RAM を先に、無ければ PSRAM。
//   dspForcePsram(シリアル dspps 1)なら PSRAM に置く(内蔵 RAM との速さの違いを測るため)
bool dspForcePsram = false;            // .cpp からも見る(extern)
volatile bool dspReinit = false;       // シリアル dspps: 次の configAudio で全部返して取り直す
uint32_t dspAllocs = 0, dspFrees = 0;  // この起動で取った・返した回数(シリアル用)

void dspPrint() {
  Serial.printf("[シリアル] 作業用: 48kHz変換=%s 速さ=%s 高さ=%s  PSRAM に置く=%d  取った %lu回・返した %lu回  内蔵RAM 空き=%u\n",
                rs48::ready() ? (rs48::internalNow() ? "内蔵RAM" : "PSRAM") : "なし",
                ts::ready() ? (ts::internalNow() ? "内蔵RAM" : "PSRAM") : "なし",
                vr::ready() ? (vr::internalNow() ? "内蔵RAM" : "PSRAM") : "なし",
                dspForcePsram, (unsigned long)dspAllocs, (unsigned long)dspFrees, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  Serial.printf("[シリアル] MP3デコーダの作業用: 内蔵RAM %lu / %lu バイト  dspkeep %lu\n",   // step105(だいたいの値: 読み込みタスクと同時に読む)
                (unsigned long)mp3.memInternal(), (unsigned long)mm::totalBytes(), (unsigned long)dspKeepInternal);
}

// 要るものを取り、要らないものを返す。取れなかったら false(その機能は今回は使わない)
bool dspNeed(bool need, bool isReady, bool (*initFn)(), void (*releaseFn)(), const char* name) {
  if (need && !isReady) {
    uint32_t before = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (!initFn()) { releaseFn(); Serial.printf("%s: メモリが足りず、今回は使いません\n", name); return false; }
    dspAllocs++;
    Serial.printf("%s の作業用を用意しました(内蔵RAM %u → %u)\n", name, (unsigned)before, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  } else if (!need && isReady) {
    releaseFn();
    dspFrees++;
    Serial.printf("%s の作業用を返しました(内蔵RAM の空き %u)\n", name, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  }
  return true;
}

void configAudio(int sp, int pt) {
  appliedSpeed = sp;                   // 頼まれた値を覚える(下で使えずに 1.0倍・0 にしても、毎回やり直さないように)
  appliedPitch = pt;
  if (dspReinit) {
    dspReinit = false;
    if (rs48::ready()) { rs48::release(); dspFrees++; }
    if (ts::ready())   { ts::release();   dspFrees++; }
    if (vr::ready())   { vr::release();   dspFrees++; }
  }
  bool other = rateOther();            // step115: 8k〜47.9kHz の曲は高さ 0 でも vr を使う
  if (!dspNeed(pt != 0 || other, vr::ready(), vr::init, vr::release, "高さ")) pt = 0;
  if (!dspNeed(sp != 100 || pt != 0, ts::ready(), ts::init, ts::release, "速さ")) { sp = 100; pt = 0; dspNeed(other, vr::ready(), vr::init, vr::release, "高さ"); }
  dspNeed(curRate == 48000 && pt == 0, rs48::ready(), rs48::init, rs48::release, "48kHz の変換");
  double p = pow(2.0, pt / 12.0);
  uint32_t q = (pt == 0) ? (uint32_t)sp * ts::TEMPO_ONE / 100
                         : (uint32_t)lround(sp / 100.0 / p * ts::TEMPO_ONE);
  ts::setTempoQ16(q);
  bool on = vr::ready() && (pt != 0 || other);   // step115: vr が取れなければ、8k〜47.9kHz の曲はそのまま(速く・高く鳴る)
  if (on) {
    if (!vrOn) vr::reset();            // 使い始め(前の残りは関係ない音)
    vr::setStep((double)curRate * p / 44100.0);
  } else if (vrOn && curRate == 48000) {
    rs48::reset();                     // rs48 に残っているのは前に使ったときの音なので消す
  }
  vrOn = on;
  rateDirty = false;
}

bool pushStretch(const int16_t* in, size_t frames) {
  int sp = tsReady ? playSpeed : 100;
  int pt = pitchReady ? pitchSemi : 0;
  if (sp != appliedSpeed || pt != appliedPitch) {   // 変わった: 前の残りを出してから切り替える
    if (!flushStretch()) return false;
    uint32_t t0 = millis();
    configAudio(sp, pt);
    Serial.printf("速さ・高さを変えました: %s倍 %s(%lums)\n", speedText(sp).c_str(), pitchText(pt).c_str(),
                  (unsigned long)(millis() - t0));
  } else if (rateDirty) {
    configAudio(sp, pt);
  }
  if (ts::tempoQ16() == ts::TEMPO_ONE) return pushRate(in, frames);
  while (frames > 0) {
    size_t k = ts::feed(in, frames);
    in += k * 2;
    frames -= k;
    for (;;) {
      uint32_t t0 = micros();
      size_t o = ts::produce(tsOut);
      tmTs = tmTs + (micros() - t0);
      if (o == 0) break;
      if (!pushRate(tsOut, o)) return false;
    }
  }
  return true;
}

// step16: 曲の PCM(16bitステレオ、今の曲の周波数)を積む
// step18: 速さを変えて(pushStretch)、48kHz なら 44.1kHz にして(pushRate)積む
// step115: 88.2k〜192k は半分にしてから(pushAudioRate は 44.1k・48k・8k〜47.9k の音)
bool pushAudioRate(const uint8_t* p, size_t n);
bool pushAudio(const uint8_t* p, size_t n) {
  if (!decimK) return pushAudioRate(p, n);
  const int16_t* in = (const int16_t*)p;
  size_t frames = n / 4;
  while (frames > 0) {
    size_t f = frames < DEC_IN ? frames : DEC_IN;
    uint32_t t0 = micros();
    size_t o = dc::process(decMain, in, f, decOut);
    tmRs = tmRs + (micros() - t0);     // 「48k変換」に数える
    if (o > 0 && !pushAudioRate((const uint8_t*)decOut, o * 4)) return false;
    in += f * 2;
    frames -= f;
  }
  return true;
}

// step171: 区間リピートの B でぴったり切る・A の前を捨てる・つなぎ目をなめらかに
bool pushAudioSong(const uint8_t* p, size_t n);
bool pushAudioRate(const uint8_t* p, size_t n) {
  if (casActive || (!abOn && !abHit && abSkipTo == 0 && abFadeIn >= AB_FADE)) return pushAudioSong(p, n);
  while (n >= 4) {
    if (abHit) return true;            // B まで積んだ: 残りは捨てる(readerTask が A へ戻す)
    uint32_t f = n / 4;
    if (abSkipTo > readPcm) {
      uint32_t k = (uint32_t)((uint64_t)(abSkipTo - readPcm) * curRate / 44100) / 4;
      if (k > 0) {
        if (k > f) k = f;
        readPcm += (uint32_t)((uint64_t)k * 4 * 44100 / curRate);
        p += k * 4;
        n -= k * 4;
        continue;
      }
    }
    abSkipTo = 0;
    uint32_t left = UINT32_MAX;
    if (abOn && !sleepAtTrackEnd) {
      left = abB > readPcm ? (uint32_t)((uint64_t)(abB - readPcm) * curRate / 44100) / 4 : 0;
      if (left == 0) { abHit = true; return true; }
    }
    if (f > left) f = left;
    if (abFadeIn < AB_FADE || left <= AB_FADE) {
      static int16_t tmp[AB_FADE * 2];
      if (f > AB_FADE) f = AB_FADE;
      const int16_t* in = (const int16_t*)p;
      for (uint32_t i = 0; i < f; i++) {
        uint32_t g = AB_FADE, o = left - i;
        if (abFadeIn < AB_FADE) g = abFadeIn++;
        if (o < g) g = o;
        tmp[i * 2]     = (int16_t)((int32_t)in[i * 2] * (int32_t)g / (int32_t)AB_FADE);
        tmp[i * 2 + 1] = (int16_t)((int32_t)in[i * 2 + 1] * (int32_t)g / (int32_t)AB_FADE);
      }
      if (!pushAudioSong((const uint8_t*)tmp, f * 4)) return false;
    } else {
      if (left != UINT32_MAX && f > left - AB_FADE) f = left - AB_FADE;
      if (!pushAudioSong(p, f * 4)) return false;
    }
    p += f * 4;
    n -= f * 4;
  }
  return true;
}

bool pushAudioSong(const uint8_t* p, size_t n) {
  // step104: 速さか高さを変えている間は測らない(読み込みタスクが手いっぱいで途切れるため)。
  //   この曲は覚えず、充電中のまとめて測る(lsTask)に任せる。1.0倍・0 に戻しても、この曲は頭から測っていないので測らない
  if (ldOn && (playSpeed != 100 || pitchSemi != 0)) {
    ldOn = false;
    ldSkipHeavy++;
    Serial.println("大きさを測る: 速さ・高さを変えているので、この曲は測りません(充電中にまとめて測ります)");
  }
  if (ldOn) {                          // step95: 曲そのものの音で大きさを測る
    uint32_t t0 = micros();
    ldMeter.feed((const int16_t*)p, n / 4);
    tmLd = tmLd + (micros() - t0);     // step103: 測る時間も数える
  }
  // step79: 取り込みを始める所(xfStartAt)がこの中にあれば、そこで分けて、前の分を積んでから取り込みを始める(拍の頭にそろえるため)
  if (xfState == XF_ARMED && readPcm < xfStartAt) {
    uint32_t n44 = (uint32_t)((uint64_t)n * 44100 / curRate);
    if (readPcm + n44 > xfStartAt) {
      size_t k = (size_t)((uint64_t)(xfStartAt - readPcm) * curRate / 44100) & ~(size_t)3;
      if (k > n) k = n;
      if (k > 0) {
        readPcm += (uint32_t)((uint64_t)k * 44100 / curRate);
        if (!pushStretch((const int16_t*)p, k / 4)) return false;
        p += k;
        n -= k;
      }
      readPcm = xfStartAt > readPcm ? xfStartAt : readPcm;
      xfMaybeCapture();
      if (n == 0) return true;
    }
  }
  readPcm += (uint32_t)((uint64_t)n * 44100 / curRate);   // step75: 曲の中のどこまで積んだか(44.1kHz にしたバイト数)
  return pushStretch((const int16_t*)p, n / 4);
}

// MP3デコーダから1フレーム分のPCMが来る(mp3.write() の中から呼ばれる = 読み込みタスク)
// step18: 時間を数えるため、中身は mp3DataBody に移した
uint32_t mp3CbUs = 0;                  // mp3DataCallback にかかった時間の合計(µs、読み込みタスク専用)
void mp3DataBody(MP3FrameInfo &info, short *pcm, size_t len);
void mp3DataCallback(MP3FrameInfo &info, short *pcm, size_t len, void *ref) {
  uint32_t t0 = micros();
  mp3DataBody(info, pcm, len);
  mp3CbUs += micros() - t0;
}

void mp3DataBody(MP3FrameInfo &info, short *pcm, size_t len) {
  if (muting) return;                  // 曲の切り替え中(前の曲の残り)は捨てる
  if ((uint32_t)info.samprate != curRate || info.bitsPerSample != 16 || info.nChans < 1 || info.nChans > 2) {
    if (!decodeError) Serial.printf("非対応のMP3です: %dHz %dch\n", info.samprate, info.nChans);
    decodeError = true;
    return;
  }
  // step42: 曲の頭の詰め物を捨て、終わりの詰め物の分は出さずに取っておく(mp3trim)。今までは頭の 2フレームを捨てるだけだった
  if (info.nChans == 2) {
    mt::feed(pcm, len / 2, mp3Emit);
    return;
  }
  // モノラルは左右に同じ音を入れてステレオにする。メモリ節約のため、デコーダのPCMバッファの中で
  // 後ろから広げる(PCMバッファは setMaxPCMSize でステレオ1フレーム分以上にしてある)
  size_t n = len > MP3_SAMPLES_PER_FRAME ? MP3_SAMPLES_PER_FRAME : len;
  for (size_t i = n; i-- > 0;) {
    short v = pcm[i];
    pcm[i * 2] = v;
    pcm[i * 2 + 1] = v;
  }
  mt::feed(pcm, n, mp3Emit);
}

// ---------------- step166: 巻き戻し・早送り(読み込みタスクだけが使う) ----------------
// やめる(曲を変えたとき。位置は合わせない)
void casWindAbort() {
  if (!casActive) return;
  casWind = 0;
  casCapOn = false;
  stopConsumer();
  casOutOn = false;
  casNext = casCur = -1;
  casG.rate = 0;
  casActive = false;
  muting = false;
}

bool casWindBegin(int dir) {
  if (totalPcm == 0 || curPos < 0) return false;
  for (int k = 0; k < 2; k++) {
    if (!casSnip[k]) casSnip[k] = (int16_t*)heap_caps_malloc(CAS_SNIP * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!casSnip[k]) { Serial.println("カセット: メモリが足りません"); return false; }
  }
  stopConsumer();
  xStreamBufferReset(audioBuf);
  xfReset();
  if (pendingSwitch) { applyPending(); playedBytes = 0; }   // seekBy と同じ: 次の曲の頭から
  boundaryLeft = 0;
  ldStop();
  casDir = dir;
  casTarget = playedBytes;
  casBeginAt = casMoveAt = millis();
  casState = 0;
  casCostMs = 0;
  casPieces = casCostSum = casCostMax = 0;
  casRepeats = 0;
  casNext = casCur = -1;
  casQuiet = false;
  casRev = dir < 0;
  casCapOn = false;
  casActive = true;
  casOutOn = true;
  muting = false;
  Serial.printf("カセット: %s(%lu秒から)\n", dir < 0 ? "巻き戻し" : "早送り", (unsigned long)(playedBytes / BYTES_PER_SEC));
  return true;
}

// 離した・終わりまで来た: 今の位置から普通の再生に戻す
uint32_t casWindEnd(uint32_t remaining) {
  casWind = 0;
  casCapOn = false;
  stopConsumer();
  casOutOn = false;
  casNext = casCur = -1;
  casG.rate = 0;                       // 鳴らしていたなら、そこから動き出す(始め・止めの音がオフなら すぐ)
  casActive = false;
  playedBytes = (uint32_t)casTarget;
  Serial.printf("カセット: おわり(%.1f秒、切れ端 %lu、用意 平均 %lums 最大 %lums、くり返し %lu)\n", (millis() - casBeginAt) / 1000.0f,
                (unsigned long)casPieces, (unsigned long)(casPieces ? casCostSum / casPieces : 0), (unsigned long)casCostMax, (unsigned long)casRepeats);
  return seekBy(0, remaining);         // muting を戻すのも seekBy
}

// readerTask の 1回ごと。true なら、この回はデコードしない(次の回へ)
bool casWindRun(uint32_t& remaining) {
  int w = casWind;
  if (!casActive) {
    if (w == 0) return false;
    if (!casWindBegin(w)) { casWind = 0; return false; }
  }
  if (w != casDir) { remaining = casWindEnd(remaining); return true; }
  uint32_t now = millis();
  if (casState == 1) {                 // 取り込み中
    if (casCapOn && remaining > 0) return false;   // まだ: デコードを続ける
    casCapOn = false;
    if (casCapN < CAS_SNIP) memset(casSnip[casCapTo] + casCapN * 2, 0, (CAS_SNIP - casCapN) * 4);   // 曲の終わり
    uint32_t cost = now - casPieceAt;
    casCostMs = casCostMs ? (casCostMs * 3 + cost + 2) / 4 : cost;
    casPieces++;
    casCostSum += cost;
    if (cost > casCostMax) casCostMax = cost;
    // 鳴らす速さ: 用意にかかる時間(+ 余裕 15ms)より少し長く鳴るように。1.5〜3倍
    uint32_t ms = casCostMs + 15, len = CAS_SNIP * 1000 / 44100;
    uint32_t step = (uint32_t)(((uint64_t)len << 16) / ms);
    casNextStep = step < 98304 ? 98304 : step > 196608 ? 196608 : step;
    casQuiet = false;
    casNext = casCapTo;
    casPubAt = now;
    casState = 2;
    return true;
  }
  if (casState == 2) {                 // 出力側が取るのを待つ(つながっていないときは時間で進める)
    if (casNext >= 0 && now - casPubAt < (consumerActive() ? 400u : 120u)) { vTaskDelay(pdMS_TO_TICKS(2)); return true; }
    casNext = -1;
    casState = 0;
  }
  // 次の所へ。動いた時間 × 8(2秒から 16、5秒から 32)
  uint32_t held = now - casBeginAt;
  int x = held < 2000 ? 8 : held < 5000 ? 16 : 32;
  casTarget += (int64_t)casDir * (now - casMoveAt) * x * BYTES_PER_SEC / 1000;
  casTarget &= ~(int64_t)3;
  casMoveAt = now;
  if (casTarget >= (int64_t)totalPcm) {   // 終わりまで来た: 次の曲へ
    casTarget = totalPcm;
    remaining = casWindEnd(remaining);
    return true;
  }
  if (casTarget <= 0) {                // 頭まで戻った: 離すまで無音で待つ
    casTarget = 0;
    playedBytes = 0;
    casQuiet = true;
    vTaskDelay(pdMS_TO_TICKS(20));
    return true;
  }
  const int64_t len = (int64_t)CAS_SNIP * 4;
  int64_t from = casDir < 0 ? casTarget - len : casTarget;
  if (from < 4096) from = 4096;        // seekToPcm は 0 を「飛ばない」として扱う
  if (from >= (int64_t)totalPcm) from = (totalPcm - 4) & ~3u;
  casCapTo = casCur == 0 ? 1 : 0;      // 鳴らしていない方へ
  casCapN = 0;
  casPieceAt = now;
  remaining = seekToPcm((uint32_t)from);
  playedBytes = (uint32_t)casTarget;   // 画面の時間とバー
  casCapOn = true;
  casState = 1;
  return false;
}

// SDカードから読み込んで(MP3ならデコードして)リングバッファに積み続けるタスク
// step114: 読み込みタスクの今の曲の形(スタックの記録の名前)
const char* readerDoing() {
  static char b[48];
  const char* c = noPlayable ? "曲なし" : curIsMp3 ? "MP3" : curIsFlac ? "FLAC" : curIsM4a ? (m4aDec.alac() ? "ALAC" : "AAC") :
                  curIsOgg ? (oggDec.codec() == ogv::OPUS ? "Opus" : "Vorbis") : "WAV・AIFF";
  snprintf(b, sizeof(b), " %s%s%s", c, paused ? " 一時停止" : "", (playSpeed != 100 || pitchSemi != 0) ? " 速さ・高さ" : "");
  return b;
}

// step114: シリアル stack: タスクごとのスタックの残り(今までで一番減った所)
void stackReport() {
  UBaseType_t n = uxTaskGetNumberOfTasks();
  TaskStatus_t* st = (TaskStatus_t*)heap_caps_malloc(sizeof(TaskStatus_t) * (n + 4), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!st) { Serial.println("[スタック] メモリが足りません"); return; }
  n = uxTaskGetSystemState(st, n + 4, nullptr);
  for (UBaseType_t i = 1; i < n; i++) for (UBaseType_t j = i; j > 0 && st[j].usStackHighWaterMark < st[j - 1].usStackHighWaterMark; j--) {
    TaskStatus_t x = st[j]; st[j] = st[j - 1]; st[j - 1] = x;
  }
  Serial.printf("[スタック] 残り(今までで一番減った所)の少ない順。loop は %lu、読込は %lu、まとめて測るは %lu バイトで作った。減った回数 %lu\n",
                (unsigned long)LOOP_STACK, (unsigned long)READER_STACK, (unsigned long)stkSize[STK_LS], (unsigned long)stkDrops);
  for (UBaseType_t i = 0; i < n; i++) Serial.printf("[スタック]   %-16s %5u\n", st[i].pcTaskName, (unsigned)st[i].usStackHighWaterMark);
  heap_caps_free(st);
}

void readerTask(void*) {
  uint8_t* buf = ioBuf;
  switchTo(resumeStartPos, 1);
  uint32_t remaining = dataSize;
  bool gaplessTried = false;           // step39: この曲の終わりで、すき間なくつなぐのを試した(だめなら今まで通り待つ)
  if (resumeIdx >= 0 && curIdx == resumeIdx) {
    bmSeekBytes = 0;                   // step56: 電源を入れたときの続きは NVS の位置を使う
    remaining = seekToPcm(resumeBytes);   // 前に聞いていた位置へ
  } else {
    remaining = bmApplySeek();
  }
  resumeIdx = -1;
  uint32_t stkAt = 0;                  // step114
  for (;;) {
    if (millis() - stkAt >= 200) { stkAt = millis(); stkWatch(STK_READER, readerDoing()); }
    if (readerStop) {                  // 電源を切る前: ファイルを閉じて、あとは何もしない
      if (audioFile) audioFile.close();
      bmLeave();                       // step56: 曲を閉じてから書く(SD_MAX_FILES = 2。更新のときは .bin も開いている)
      bmFlush();
      readerStopped = true;
      for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    applyModeReq();
    if (mp3MemReq >= 0) {              // step105: MP3 デコーダの作業用を動かす(ここは mp3.write の外)
      bool in = mp3MemReq == 1;
      mp3MemReq = -1;
      uint32_t before = mp3.memInternal();
      mp3.moveMem(in, MP3_INT_KEEP_RUN);
      Serial.printf("MP3デコーダの作業用: 内蔵RAM %lu → %lu / %lu バイト(内蔵RAM の空き %lu)\n", (unsigned long)before,
                    (unsigned long)mp3.memInternal(), (unsigned long)mm::totalBytes(),
                    (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
    if (pendingSwitch && boundaryLeft == 0) applyPending();   // step39: 前の曲を出し終えた
    int req = switchReq;
    if (req >= 0) {
      int dir = switchDir;
      switchReq = -1;
      switchDir = 1;
      casWindAbort();                  // step166
      switchTo(req, dir);
      remaining = bmApplySeek();       // step56
      continue;
    }
    int sk = seekReq;                  // step24: 10秒戻る/進む
    if (sk != 0) {
      seekReq = 0;
      if (abToA && abSet && pendingSwitch && !noPlayable && !casActive) {   // step171: もう次の曲を開いていた: 今の曲を開き直す
        abKeep = true;
        switchTo(curPos, 1);
        bmApplySeek();
        abKeep = false;
      }
      if (!noPlayable && !casActive) remaining = seekBy(sk, remaining);   // step166: 巻き戻し・早送りの間は飛ばない
      continue;
    }
    if (noPlayable) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (casWindRun(remaining)) continue;   // step166
    // step171: 区間の終わりまで積んだ(か、B の前に曲が終わった): バッファは捨てずに、A から続けて積む
    if (!casActive && !pendingSwitch && (abHit || (remaining == 0 && abOn && !sleepAtTrackEnd))) {
      if (!abHit && (decodeError || readPcm < abA + AB_MIN / 2)) {   // 進めない: くり返しをやめる
        Serial.println("区間リピート: 読めないのでやめます");
        abClear();
        continue;
      }
      if (!flushStretch()) continue;
      if (boundaryLeft > 0) {          // 1つ前に戻った所をまだ出していない(短い区間): 済むまで待つ
        vTaskDelay(pdMS_TO_TICKS(5));
        continue;
      }
      seekKeep = true;
      remaining = abSeekA();
      seekKeep = false;
      uint32_t b = xStreamBufferBytesAvailable(audioBuf);
      if (b == 0) {
        playedBytes = abA;
      } else {
        boundaryStart = abA;
        boundaryLeft = b;
      }
      abLaps = abLaps + 1;
      continue;
    }
    if (remaining == 0 && !casActive) {
      // step42: MP3 は、デコーダにたまっている最後の 1024 バイト未満もデコードしてから(今までは鳴らずに捨てていた)、
      //   終わりの詰め物(mp3trim が取っておいた分)を捨てる。1回だけ
      if (curIsMp3 && !mp3Drained) {
        mp3Drained = true;
        if (!decodeError) mp3.drain();
        mt::drop();
      }
      ldFinish();                      // step95: 最後まで読んだ: 測った大きさを覚える(2回目からは何もしない)
      // step17: 速さを変える所に残った曲の最後(約50ms)も出す(2回目からは空なので何もしない)
      if (!flushStretch()) continue;   // 曲の切り替えが来た
      // step39: 次の曲をすき間なく開く(スリープタイマーで止めるとき・リピートなしで最後の曲のときは、今まで通り待つ)
      if (pendingSwitch) {             // とても短い曲で、前の切り替えがまだ: 済むまで待つ
        vTaskDelay(pdMS_TO_TICKS(10));
        continue;
      }
      if (!gaplessTried && !sleepAtTrackEnd && curPos >= 0) {
        gaplessTried = true;
        bool gwrap;
        int gnext = nextPos(gwrap);    // step170
        bool lastStop = gwrap && repeatMode == REP_OFF;
        bool captured = xfState == XF_CAPTURE;   // step75: 曲の終わりを取り込んである
        if (!lastStop && orderSize() > 0 && switchGapless(gnext)) {
          if (captured) xfStartMix();  // 次の曲の頭と混ぜ始める
          else if (xfState != XF_OFF) { xfState = XF_OFF; xfLen = xfPos = 0; fillLimit = audioBufBytes; }   // 準備のまま終わった・重ねている途中で次の曲も終わった(とても短い曲)
          remaining = dataSize;
          continue;
        }
      }
      if (xfState == XF_CAPTURE) xfFlushTail("次の曲へすき間なく移れない");   // step75: 取り込んだ分はそのまま鳴らす
      if (xfState != XF_OFF) xfReset();
      // 曲の最後まで積んだ。バッファが空になる(=最後まで再生した)のを待って次の曲へ
      if (xStreamBufferBytesAvailable(audioBuf) > 0) {
        vTaskDelay(pdMS_TO_TICKS(10));
        continue;
      }
      if (sleepAtTrackEnd) {           // step26: スリープタイマー「この曲の終わりまで」。次へ進まず、loop に電源を切ってもらう
        sleepTrackDone = true;
        vTaskDelay(pdMS_TO_TICKS(50));
        continue;
      }
      bool wrap;
      int next = nextPos(wrap);        // step170(1曲リピートなら同じ曲)
      if (wrap && repeatMode == REP_OFF && !alRing) paused = true;   // step141: アラームは最後の曲の次も鳴らす
      switchTo(next, 1);
      remaining = bmApplySeek();       // step56
      continue;
    }

    gaplessTried = false;              // step39: 曲の途中を読んでいる
    if (!casActive && !abOn) xfUpdate();   // step171: 区間リピートの間はしない。step75: 曲の終わりが近ければ、クロスフェードの準備・取り込み
    if (curIsFlac) {                   // step63: 1フレームずつデコードして積む
      uint32_t sd0 = tmSd, t0 = micros();
      int n = flacDec.next();
      tmMp3 = tmMp3 + ((micros() - t0) - (tmSd - sd0));   // 読み込みの時間は SD の方に数えてある
      if (n <= 0) {
        if (n < 0) Serial.println("FLAC: 読めないフレームが続いたので、この曲を終わります");
        remaining = 0;
        continue;
      }
      flacPush(n);                     // false は曲の切り替えが来たとき(この上の処理に任せる)
      continue;
    }
    if (curIsM4a) {                    // step97: 1かたまりずつデコードして積む
      uint32_t sd0 = tmSd, t0 = micros();
      int n = m4aDec.next();
      tmMp3 = tmMp3 + ((micros() - t0) - (tmSd - sd0));
      if (n <= 0) {
        if (n < 0) Serial.println("M4A: 読めない所が続いたので、この曲を終わります");
        remaining = 0;
        continue;
      }
      m4aPush(n);
      continue;
    }
    if (curIsOgg) {                    // step106: stb_vorbis から最大 2048 サンプルずつ
      uint32_t sd0 = tmSd, t0 = micros();
      int n = oggDec.next();
      tmMp3 = tmMp3 + ((micros() - t0) - (tmSd - sd0));
      if (n <= 0) {
        if (oggDec.errors) Serial.printf("Ogg: 曲の終わり(読めなかった所 %lu)\n", (unsigned long)oggDec.errors);
        remaining = 0;
        continue;
      }
      oggPush(n);
      continue;
    }
    size_t frameBytes = curIsMp3 ? 4 : wavFrameBytes();
    // step111: 16bit ステレオにすると 1組 4 バイト。モノラルなどで大きくなる分も buf に入るように、組の数を決める
    size_t chunk = curIsMp3 ? READ_CHUNK : READ_CHUNK / (frameBytes > 4 ? frameBytes : 4) * frameBytes;
    size_t want = remaining < chunk ? remaining : chunk;
    if (curIsMp3 && !casActive) {      // step171: 読み始める所と、そこから出る音の曲の位置(飛んだ後に捨てる 2フレームの後)
      uint32_t at = audioFile.position() - dataStart;
      uint32_t lab = readPcm + (uint32_t)((uint64_t)(mp3Hold + MP3_SKIP_FRAMES * MP3_SAMPLES_PER_FRAME) * 4 * 44100 / curRate);
      portENTER_CRITICAL(&abMux);
      abRing[abRingAt][0] = at;
      abRing[abRingAt][1] = lab;
      abRingAt = (abRingAt + 1) % AB_RING;
      if (abRingN < AB_RING) abRingN++;
      portEXIT_CRITICAL(&abMux);
    }
    uint32_t tRead = micros();
    size_t got = audioFile.read(buf, want);
    tmSd = tmSd + (micros() - tRead);  // step18
    if (got == 0) {            // 読み込みエラー。曲の終わりとして扱う
      remaining = 0;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    if (curIsMp3) {
      // デコーダに渡す。デコードできたPCMは mp3DataCallback でバッファに積まれる
      size_t off = 0;
      while (off < got && !abHit && switchReq < 0 && seekReq == 0 && !decodeError && !readerStop && (casActive ? casCapOn : casWind == 0)) {   // step166: 切れ端がたまったらやめる
        // step18: デコードの時間 = write の時間 - その中で呼ばれた mp3DataCallback の時間
        uint32_t cb0 = mp3CbUs, t0 = micros();
        size_t n = mp3.write(buf + off, got - off);
        tmMp3 = tmMp3 + ((micros() - t0) - (mp3CbUs - cb0));
        if (n == 0) break;
        off += n;
      }
      remaining -= got;
      if (decodeError) remaining = 0;  // 非対応の形式が出てきたら、その曲は終わりにする
      continue;
    }

    size_t part = got % frameBytes;
    if (part) {                // 万一フレームの途中で切れたら巻き戻して揃える
      audioFile.seek(audioFile.position() - part);
      got -= part;
      if (got == 0) continue;
    }
    size_t pcmBytes = pcmTo16St(buf, got, wavCh, wavBits, wavKind, wavBE, curMix);   // step111: モノラル・8/24/32bit・浮動小数点・AIFF
    if (!pushAudio(buf, pcmBytes)) continue;   // 曲の切り替えが来たので捨てる
    remaining -= got;
  }
}

volatile uint32_t btReadFrames = 0;     // step14: BT が読んでいったフレーム数(1秒ごとの表示で差を出す)

// Bluetooth側から呼ばれる。出力先がBTでないとき・一時停止・切り替え中・曲が無いとき・データ不足のときは無音
int32_t get_data_frames(Frame *frame, int32_t frame_count) {
  // step14: 音を止めるとき(切断など)、BT は frame=NULL・長さ -1 で呼んでくる(中に残った分を捨てる合図)。
  // そのまま xStreamBufferReceive に NULL を渡すと assert で止まって再起動していた
  if (frame == nullptr || frame_count <= 0) return 0;
  btReadFrames = btReadFrames + frame_count;
  size_t need = (size_t)frame_count * sizeof(Frame);
  bool mine = outputMode == OUT_BT;
  if (mine && muting) { muteAck = true; casClear = true; }   // step167
  if (mine && alTone && !muting) {     // step142: アラーム音(曲のバッファは使わない)
    alToneFill((int16_t*)frame, frame_count);
    return frame_count;
  }
  if (mine && casOutOn && !muting) {   // step166: 巻き戻し・早送り
    casWindFill((int16_t*)frame, frame_count);
    eqOutput((int16_t*)frame, frame_count);
    return frame_count;
  }
  if (!mine || muting || noPlayable || (paused && !casTail())) {   // step166: 止まりきるまでは出す
    if (mine && muting && paused) casG.rate = 0;
    memset(frame, 0, need);
    return frame_count;
  }
  size_t got = casFill((int16_t*)frame, frame_count);   // step166(前は xStreamBufferReceive と advancePlayed)
  if (got < need) memset((uint8_t*)frame + got, 0, need - got);
  eqOutput((int16_t*)frame, got / 4);  // step22: イコライザー(BT のタスク = コア0)
  clickMix((int16_t*)frame, got / 4);  // step80: BPM の画面のクリック音
  return frame_count;
}

// I2S を開く(step41: setup と i2sTask から)
bool i2sOpen() {
  i2s.setPins(I2S_BCK, I2S_LCK, I2S_DIN);
  return i2s.begin(I2S_MODE_STD, 44100, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
}

// 無音を1回分出す(DMA に空きができるまで待つ)
static void i2sSilence() {
  static int16_t zero[I2S_CHUNK / 2];
  i2s.write((const uint8_t*)zero, I2S_CHUNK);
}

// I2S(GY-PCM5102)へ出すタスク。
// step41: 有線で鳴らしている間(と一時停止から DAC_IDLE_MS の間)だけ I2S を動かし、それ以外は止めて DAC とアンプを休ませる
void i2sTask(void*) {
  static int16_t buf[I2S_CHUNK / 2];
  uint32_t lastPlay = millis();          // 最後に有線で鳴らしていた時刻
  uint32_t openedAt = millis();
  for (;;) {
    bool mine = outputMode == OUT_WIRED;
    bool playing = mine && ((!paused && !noPlayable) || alTone || casOutOn || (casTail() && !noPlayable));   // step142: アラーム音も。step166: 巻き戻し・早送り、止まる途中
    if (playing) lastPlay = millis();
    bool keep = mine && (playing || millis() - lastPlay < DAC_IDLE_MS);

    if (!dacOn) {                        // 止まっている
      if (mine && muting) muteAck = true;
      if (!playing || muting) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
      if (!i2sOpen()) {
        Serial.println("I2S を開けません(内蔵RAM 不足?)。0.5秒後にもう一度");
        vTaskDelay(pdMS_TO_TICKS(500));
        continue;
      }
      dacOn = true;
      dacStarts = dacStarts + 1;
      openedAt = millis();
      Serial.printf("DAC(I2S)を動かします  空きメモリ(内蔵)=%lu\n", (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
      continue;
    }

    if (!keep) {                         // 止める: アンプを切ってから I2S を止める
      ampWant = false;
      uint32_t t0 = millis();
      while (ampIs && millis() - t0 < AMP_WAIT_MS) {
        if (outputMode == OUT_WIRED && muting) muteAck = true;
        i2sSilence();
      }
      for (int k = 0; k < 4; k++) i2sSilence();   // DMA の中を無音にしてから
      i2s.end();
      dacOn = false;
      dacStops = dacStops + 1;
      Serial.printf("DAC(I2S)とアンプを止めました(%s)  空きメモリ(内蔵)=%lu\n", mine ? "一時停止が続いた" : "出力が BT",
                    (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
      continue;
    }

    // 鳴らす前に: DAC が落ち着くまで無音 → アンプを入れる(loop が書くまで無音で待つ)
    if (playing && !ampIs) {
      if (mine && muting) muteAck = true;
      if (millis() - openedAt >= DAC_SETTLE_MS) {
        ampWant = true;
        if (millis() - openedAt > DAC_SETTLE_MS + AMP_WAIT_MS) ampIs = true;   // 書けなくても先へ(音は出す)
      }
      i2sSilence();
      continue;
    }

    size_t got = 0;
    bool tone = false;
    if (mine && muting) {
      if (paused) casG.rate = 0;         // step166
      casClear = true;                   // step167
      muteAck = true;
    } else if (playing && alTone) {      // step142: アラーム音
      alToneFill(buf, I2S_CHUNK / 4);
      got = I2S_CHUNK;
      tone = true;
    } else if (playing && casOutOn) {    // step166: 巻き戻し・早送り
      casWindFill(buf, I2S_CHUNK / 4);
      got = I2S_CHUNK;
    } else if (playing) {
      got = casFill(buf, I2S_CHUNK / 4);   // step166(前は xStreamBufferReceive と advancePlayed)
    }
    memset((uint8_t*)buf + got, 0, I2S_CHUNK - got);
    if (mine && got > 0 && !tone) eqOutput(buf, got / 4);   // step22: イコライザー(音量を掛ける前に)
    if (mine && got > 0 && !tone && !casOutOn) clickMix(buf, got / 4);   // step80: BPM の画面のクリック音

    // 音量: (音量/127)^2 倍。127で元の大きさ
    // step134: さらに有線の上限(wiredCapQ15、−10dBFS = 10362)を掛ける。EQ・クリック音の後、DAC の直前
    int v = volume;
    int32_t gain = (int32_t)((int64_t)v * v * wiredCapQ15 / (VOL_MAX * VOL_MAX));
    size_t samples = got / 2;
    for (size_t i = 0; i < samples; i++) {
      buf[i] = (int16_t)((buf[i] * gain) >> 15);
    }
    if (SWAP_LR) {
      for (size_t i = 0; i + 1 < samples; i += 2) {
        int16_t t = buf[i]; buf[i] = buf[i + 1]; buf[i + 1] = t;
      }
    }
    i2s.write((const uint8_t*)buf, I2S_CHUNK);   // DMAに空きができるまで待つので、これで速さが決まる
  }
}

// 再生画面の更新(変わったところだけ描き直す)
// ---------------- 画面いっぱいの音の絵(step34) ----------------

// 下にお知らせ(空なら曲名と時間)を少しの間出す
void goomOverlay(const String& msg) {
  goomMsg = msg;
  goomOverlayUntil = millis() + (msg.length() ? 1500 : 3000);
  goomOverlayDrawn = false;
}

// 開く。メモリが取れなければ false
bool goomOpen() {
  if (!goomA)   goomA   = (uint8_t*)heap_caps_malloc(gm::W * gm::H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!goomB)   goomB   = (uint8_t*)heap_caps_malloc(gm::W * gm::H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  // step35: ゆがめ方の表を 5つ分(約141KB)。一度作ったら持っておく
  if (!goomMap) goomMap = (uint16_t*)heap_caps_malloc(sizeof(uint16_t) * gm::MAP_PATTERNS * gm::W * gm::H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  // step44: 小数部の表を 5つ分(72KB)。step71: 表を使うのは MAP_PATTERNS(光の玉は使わない)
  if (!goomFrac) goomFrac = (uint8_t*)heap_caps_malloc(gm::MAP_PATTERNS * gm::W * gm::H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  for (int k = 0; k < 2; k++)
    if (!goomLine[k]) goomLine[k] = (uint16_t*)heap_caps_malloc(240 * 4 * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!vizIn)   vizIn   = (int16_t*)heap_caps_malloc(sizeof(int16_t) * viz::N, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  // step120: 残像(取れなくても開く。残像なしで今まで通り)
  if (!goomG1)   goomG1   = (uint8_t*)heap_caps_malloc(gm::W * gm::H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!goomG2)   goomG2   = (uint8_t*)heap_caps_malloc(gm::W * gm::H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!goomGPal) goomGPal = (uint16_t*)heap_caps_malloc(sizeof(uint16_t) * 256, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!goomGPx)  goomGPx  = (uint32_t*)heap_caps_malloc(sizeof(uint32_t) * 256, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!goomA || !goomB || !goomMap || !goomFrac || !goomLine[0] || !goomLine[1] || !vizIn || !vizRing || !vizWorkGet()) {
    Serial.println("視覚化: メモリが足りません");
    if (!rxMode) fkNotice("メモリが足りません");
    return false;
  }
  uint32_t t0 = millis();
  gm::init(goomA, goomB, goomMap, goomFrac);
  gm::ghostEnd();                      // step120: 開き直したら残像なし
  goomGhostW = 0;
  Serial.printf("視覚化を開きました(表を作るのに %lums、内蔵RAM の空き %luKB)\n", (unsigned long)(millis() - t0),
                (unsigned long)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
  goomOn = true;
  goomPalHue = -1.0f;                  // step35: 開いたら色の表を作り直す
  goomPatAt = millis();
  goomFixed = false;                   // step118: 開くたびに ズーム(0)から、自動で替える
  goomBagN = goomBagI = 0;
  goomBassAvg = 0;
  if (!rxMode) drawStaticParts();      // step154: 受信機は黒く塗ってから開く
  goomOverlay("");
  return true;
}

// 閉じる。redraw なら再生画面を描き直す(一覧を開くときは描かない)
void goomClose(bool redraw) {
  goomOn = false;
  chartOn = false;                     // step60: 次に開くときは、ゆがめ方から
  vizTap = false;
  for (int k = 0; k < 2; k++) {        // 内蔵RAM は返す(PSRAM の分は次に開くときのために持っておく)
    if (goomLine[k]) { heap_caps_free(goomLine[k]); goomLine[k] = nullptr; }
  }
  vizWorkFree();                       // step40: スペクトラムを出すなら updateViz がまた取る
  if (redraw && screen == SCR_PLAYER) {
    drawStaticParts();
    playerDirty = true;
  }
}

// ---------------- step60: 譜面の表示 ----------------
const uint32_t CHART_MAX_BYTES = 2UL * 1024 * 1024;
const int      CHART_MAX_FILES = 24;

bool chartAlloc() {
  if (!chartImg) chartImg = (uint8_t*)heap_caps_calloc(ch::W * ch::H, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!chartData.objs) chartData.objs = (ch::Obj*)heap_caps_malloc(sizeof(ch::Obj) * ch::MAX_OBJS, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!chartData.pts) chartData.pts = (int16_t*)heap_caps_malloc(sizeof(int16_t) * 2 * ch::MAX_POINTS, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!chartData.tp) chartData.tp = (ch::Timing*)heap_caps_malloc(sizeof(ch::Timing) * ch::MAX_TIMING, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return chartImg && chartData.objs && chartData.pts && chartData.tp;
}

// ファイルの頭から limit バイトまでを PSRAM に読む(終わりに \0)。少しずつ開いて閉じる。曲が変わったらやめる
char* chartReadFile(const String& path, uint32_t limit, uint32_t* outN, int idx) {
  File f = SD.open(path);
  if (!f) return nullptr;
  uint32_t size = f.size();
  f.close();
  if (size == 0 || (limit == CHART_MAX_BYTES && size > limit)) return nullptr;
  uint32_t n = size < limit ? size : limit;
  char* m = (char*)heap_caps_malloc(n + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!m) return nullptr;
  uint32_t got = 0;
  while (got < n) {
    if (curIdx != idx || switchReq >= 0) { heap_caps_free(m); return nullptr; }
    File r = SD.open(path);
    if (!r) { heap_caps_free(m); return nullptr; }
    uint32_t c = n - got < 8192 ? n - got : 8192;
    int k = r.seek(got) ? r.read((uint8_t*)m + got, c) : 0;
    r.close();
    if (k != (int)c) { heap_caps_free(m); return nullptr; }
    got += c;
    vTaskDelay(1);                     // 読み込みタスクに回す
  }
  m[n] = 0;
  *outN = n;
  return m;
}

// 曲に合う譜面を探して読む
void chartLoad(const String& song, int idx) {
  uint32_t t0 = millis();
  chartReady = false;
  chartData.count = 0;                 // step61: 見つからなければ何も描かない
  if (!chartAlloc()) { Serial.println("譜面: メモリが足りません"); return; }
  int slash = song.lastIndexOf('/'), dot = song.lastIndexOf('.');
  String dir = song.substring(0, slash + 1), base = song.substring(slash + 1);
  String stem = dot > slash ? song.substring(0, dot) : song;
  String best = stem + ".osu";
  int bestN = -1;
  char audio[120];
  int mode, objs;
  uint32_t n;
  if (SD.exists(best)) {
    char* t = chartReadFile(best, CHART_MAX_BYTES, &n, idx);
    if (t) {
      ch::inspect(t, n, audio, sizeof(audio), &mode, &objs);
      if (ch::modeOk(mode) && objs > 0) bestN = objs;
      heap_caps_free(t);
    }
  }
  if (bestN < 0) {                     // 同じフォルダの .osu のうち、この曲を指しているもの
    const size_t NAME_LEN = 256;
    char* names = (char*)heap_caps_malloc(NAME_LEN * CHART_MAX_FILES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!names) return;
    int cnt = 0;
    String dp = dir.length() > 1 ? dir.substring(0, dir.length() - 1) : dir;
    File d = SD.open(dp);
    if (d && d.isDirectory()) {
      for (int scanned = 0; scanned < 3000 && cnt < CHART_MAX_FILES; scanned++) {
        bool isDir = false;
        String p = d.getNextFileName(&isDir);
        if (p.length() == 0) break;
        if (!isDir && endsWithNoCase(p.c_str(), ".osu") && p.length() < NAME_LEN) strcpy(names + NAME_LEN * cnt++, p.c_str());
        if (scanned % 32 == 31) vTaskDelay(1);
      }
    }
    if (d) d.close();
    for (int i = 0; i < cnt; i++) {
      String p = names + NAME_LEN * i;
      char* head = chartReadFile(p, 2048, &n, idx);
      if (!head) continue;
      ch::inspect(head, n, audio, sizeof(audio), &mode, &objs);
      heap_caps_free(head);
      if (!ch::modeOk(mode) || !base.equalsIgnoreCase(audio)) continue;
      char* t = chartReadFile(p, CHART_MAX_BYTES, &n, idx);
      if (!t) continue;
      ch::inspect(t, n, audio, sizeof(audio), &mode, &objs);
      heap_caps_free(t);
      if (objs > bestN) { bestN = objs; best = p; }
    }
    heap_caps_free(names);
  }
  if (bestN <= 0) {
    Serial.printf("譜面: なし(%lums)\n", (unsigned long)(millis() - t0));
    return;
  }
  char* t = chartReadFile(best, CHART_MAX_BYTES, &n, idx);
  if (!t) return;
  chartReady = ch::parse(t, n, &chartData);
  heap_caps_free(t);
  if (!chartReady) chartData.count = 0;
  Serial.printf("譜面: %s ノーツ %d 折れ点 %d %s %s(%lums)\n", best.c_str(), chartData.count, chartData.nPts, chartData.falling ? "CtB" : "ふつう",
                chartReady ? "OK" : "読めません", (unsigned long)(millis() - t0));
}

// 全画面の視覚化の間: 曲が変わったら譜面を探す。音を優先して、バッファが半分たまってから
void updateChart(bool isPaused) {
  if (!chartOfsLoaded) {
    chartOfsLoaded = true;
    Preferences p;
    if (p.begin("settings", true)) { chartOfsMs = constrain((int)p.getShort("chofs", 0), -1000, 1000); p.end(); }
  }
  if (!chartOn) return;                // step61: 譜面を出しているときだけ
  int idx = curIdx;
  uint32_t qv = queueVersion;
  if (idx < 0 || songCounting || (idx == chartIdx && qv == chartQVer)) return;
  static int waitIdx = -2;
  static uint32_t waitAt = 0;
  if (waitIdx != idx) { waitIdx = idx; waitAt = millis(); }
  if (!isPaused && xStreamBufferBytesAvailable(audioBuf) < audioBufBytes / 2 && millis() - waitAt < 3000) return;
  chartIdx = idx;
  chartQVer = qv;
  chartLoad(nowPlayingPath(), idx);
  if (!chartReady) goomOverlay("この曲の譜面はありません");   // step61: 譜面の画面のまま
}

// step61: 「譜面」を開く。この曲の譜面が無ければ開かない
void chartOpen() {
  if (screen != SCR_PLAYER) enterPlayer();
  int idx = curIdx;
  if (idx >= 0 && (idx != chartIdx || queueVersion != chartQVer)) {
    chartIdx = idx;
    chartQVer = queueVersion;
    chartLoad(nowPlayingPath(), idx);
  }
  if (!chartReady) {
    if (goomOn) goomOverlay("この曲の譜面はありません");
    else {
      drawStaticParts();               // 開いていたプルダウンを消す
      playerDirty = true;
      fkNotice("この曲の譜面はありません");
    }
    return;
  }
  if (!goomOn && !goomOpen()) {
    drawStaticParts();
    playerDirty = true;
    return;
  }
  memset(chartImg, 0, ch::W * ch::H);
  chartOn = true;
  goomOverlay("");
}

// step118: 自動で替えるときの次の模様。まぜた袋から順に出し、全部出たらまぜ直す(今の模様は続けて出さない)
int goomShuffleNext() {
  const int cur = gm::pattern();
  if (goomBagI >= goomBagN) {
    goomBagN = 0;
    for (int p = 0; p < gm::PATTERNS; p++) if (p != cur) goomBag[goomBagN++] = (uint8_t)p;
    for (int i = goomBagN - 1; i > 0; i--) {   // まぜる
      const int j = (int)(esp_random() % (uint32_t)(i + 1));
      const uint8_t s = goomBag[i]; goomBag[i] = goomBag[j]; goomBag[j] = s;
    }
    goomBagI = 0;
  }
  int p = goomBag[goomBagI++];
  if (p == cur && goomBagI < goomBagN) p = goomBag[goomBagI++];   // 手で替えて同じになったとき
  return p;
}

// step120: ゆがめ方を p にする。今の絵と色の表を残像として写してから替える(残像が使えなければ今まで通り替えるだけ)
void goomSwitchTo(int p) {
  const int np = ((p % gm::PATTERNS) + gm::PATTERNS) % gm::PATTERNS;
  if (np == gm::pattern()) return;
  if (gm::cyclic(np) || gm::cyclic(gm::pattern())) {   // step123: プラズマ・干渉じまの値はくり返しなので、残像を重ねない
    gm::ghostEnd();
    goomGhostW = 0;
  } else if (goomGhostOn && !chartOn && goomG1 && goomG2 && goomGPal && goomGPx && goomPalHue >= 0) {
    gm::ghostBegin(goomG1, goomG2);
    memcpy(goomGPal, goomPal, sizeof(goomPal));
    memcpy(goomGPx, goomPx, sizeof(goomPx));
    goomGhostAt = millis();
    goomGhostW = 256;
  }
  gm::setPattern(np);
}

// step118: 戻るの長押し: 模様を止める / また動かす
void goomToggleFix() {
  if (chartOn) return;
  goomFixed = !goomFixed;
  goomPatAt = millis();
  Serial.printf("視覚化: ゆがめ方を%s(%s)\n", goomFixed ? "固定しました" : "また替えます", gm::PATTERN_NAMES[gm::pattern()]);
  goomOverlay(String(goomFixed ? "ゆがめ方を固定: " : "固定をやめました: ") + gm::PATTERN_NAMES[gm::pattern()]);
}

// 決定: Goom はゆがめ方を順に。step61: 譜面は曲名と時間を出す。step118: 止めている間は、替えた模様で止まる
void goomNextView() {
  if (chartOn) { goomOverlay(""); return; }
  goomPatAt = millis();
  goomSwitchTo(gm::pattern() + 1);    // step120: 残像を重ねて替える
  goomOverlay(String(goomFixed ? "ゆがめ方を固定: " : "ゆがめ方: ") + gm::PATTERN_NAMES[gm::pattern()]);
}

// シリアル charttest: 作った譜面を読ませて、答えと比べる
void chartSelfTest() {
  if (!chartAlloc()) { Serial.println("譜面の試験: メモリが足りません"); return; }
  bool keep = chartReady;
  chartReady = false;                  // 今の譜面を上書きするので、あとで読み直す
  chartOn = false;
  static const char T[] =
    "osu file format v14\r\n\r\n[General]\r\nAudioFilename: audio.mp3\r\nMode: 0\r\n\r\n[Difficulty]\r\nSliderMultiplier:1.4\r\n\r\n"
    "[TimingPoints]\r\n1000,500,4,2,1,60,1,0\r\n3000,-50,4,2,1,60,0,0\r\n\r\n[HitObjects]\r\n"
    "100,100,1000,1,0,0:0:0:0:\r\n200,200,2000,2,0,L|300:200,1,140\r\n300,100,3000,2,0,B|400:100|400:200,2,280\r\n256,192,5000,12,0,7000,0:0:0:0:\r\n";
  char audio[32];
  int mode, objs, pass = 0;
  ch::inspect(T, sizeof(T) - 1, audio, sizeof(audio), &mode, &objs);
  bool a = !strcmp(audio, "audio.mp3") && mode == 0 && objs == 4;
  Serial.printf("譜面の試験 見出し: %s(%s モード %d ノーツ %d)\n", a ? "合格" : "ちがう", audio, mode, objs);
  pass += a;
  bool ok = ch::parse(T, sizeof(T) - 1, &chartData);
  const ch::Obj* o = chartData.objs;
  a = ok && chartData.count == 4 && o[0].kind == ch::K_CIRCLE && o[0].end == 1000;
  Serial.printf("譜面の試験 丸: %s\n", a ? "合格" : "ちがう");
  pass += a;
  a = ok && o[1].kind == ch::K_SLIDER && o[1].end == 2500 && o[1].nPts == 2;
  Serial.printf("譜面の試験 スライダー: %s(終わり %ld)\n", a ? "合格" : "ちがう", (long)o[1].end);
  pass += a;
  a = ok && o[2].end == 4000 && o[2].slides == 2 && o[2].nPts == 3;
  Serial.printf("譜面の試験 速さが変わるスライダー: %s(終わり %ld)\n", a ? "合格" : "ちがう", (long)o[2].end);
  pass += a;
  a = ok && o[3].kind == ch::K_SPINNER && o[3].end == 7000;
  Serial.printf("譜面の試験 スピナー: %s(終わり %ld)\n", a ? "合格" : "ちがう", (long)o[3].end);
  pass += a;
  uint32_t t0 = micros();
  for (int32_t ms = 0; ms < 8000; ms += 50) ch::render(&chartData, ms, chartImg);
  Serial.printf("譜面の試験 描く: 合格(1枚 %luus)\n", (unsigned long)((micros() - t0) / 160));
  pass++;
  static const char M[] = "[General]\nMode: 3\n[HitObjects]\n1,1,1,1,0\n";
  bool rej = !ch::parse(M, sizeof(M) - 1, &chartData);
  Serial.printf("譜面の試験 ほかのモード: %s\n", rej ? "合格" : "ちがう");
  pass += rej;
  static const char C2[] = "[General]\nMode: 2\n[HitObjects]\n100,192,1000,1,0\n200,192,1500,2,0,L|300:192,1,70\n256,192,2000,12,0,3000\n";
  a = ch::parse(C2, sizeof(C2) - 1, &chartData) && chartData.falling && chartData.count == 3;
  for (int32_t ms = 0; ms < 3500; ms += 50) ch::render(&chartData, ms, chartImg);
  Serial.printf("譜面の試験 CtB(Mode 2)と描く: %s\n", a ? "合格" : "ちがう");
  pass += a;
  static const char C1[] = "[General]\nMode: 1\n[Metadata]\nVersion:Tenyo's CTB Terror\n[HitObjects]\n100,192,1000,1,0\n";
  static const char N1[] = "[General]\nMode: 1\n[Metadata]\nVersion:Oni\n[HitObjects]\n100,192,1000,1,0\n";
  a = ch::parse(C1, sizeof(C1) - 1, &chartData) && chartData.falling;
  a = ch::parse(N1, sizeof(N1) - 1, &chartData) && !chartData.falling && a;
  Serial.printf("譜面の試験 難易度名で CtB: %s\n", a ? "合格" : "ちがう");
  pass += a;
  chartData.count = 0;                 // 試験の譜面を残さない
  Serial.printf("譜面の試験: %d/9 合格\n", pass);
  if (keep) chartIdx = -2;             // 次の updateChart で、今の曲の譜面を読み直す
}

// step99: 4倍の色(各 0〜1020、ディザの分も足したもの)→ RGB565(液晶へ送る順に上下のバイトを入れ替える)
static inline uint16_t goomTo565(uint32_t s) {
  uint32_t c = ((s >> 25) << 11) | (((s >> 14) & 63) << 5) | ((s >> 5) & 31);
  return (uint16_t)((c >> 8) | (c << 8));
}

// step99: 絵の 1行(a)と下の行(e)から、液晶の 2行(d0 = 偶数行、d1 = 奇数行)を作る。
//   (2x, 2y) は その点、(2x+1, 2y) は 左右の平均、(2x, 2y+1) は 上下の平均、(2x+1, 2y+1) は 4点の平均(どれも 4倍の値で計算)
void goomSmoothRows(const uint8_t* a, const uint8_t* e, uint16_t* d0, uint16_t* d1) {
  const uint32_t b00 = GOOM_DITH[0][0], b01 = GOOM_DITH[0][1], b10 = GOOM_DITH[1][0], b11 = GOOM_DITH[1][1];
  uint32_t pa = goomPx[a[0]], pe = goomPx[e[0]];
  for (int x = 0; x < gm::W; x++) {
    int x1 = x + 1 < gm::W ? x + 1 : x;               // いちばん右は同じ点
    uint32_t pb = goomPx[a[x1]], pf = goomPx[e[x1]];
    d0[2 * x]     = goomTo565((pa << 2) + b00);
    d0[2 * x + 1] = goomTo565(((pa + pb) << 1) + b01);
    d1[2 * x]     = goomTo565(((pa + pe) << 1) + b10);
    d1[2 * x + 1] = goomTo565(pa + pb + pe + pf + b11);
    pa = pb; pe = pf;
  }
}
// step120: 絵の 1行(a)と残像の 1行(g)から、点ごとの 8ビットの色(goomPx の形)を作る。残像 × 重み の方が明るければ残像の色
static void goomGhostPx(const uint8_t* a, const uint8_t* g, uint32_t w, uint32_t* out) {
  for (int x = 0; x < gm::W; x++) {
    const uint32_t v = a[x], vo = (g[x] * w) >> 8;
    out[x] = vo > v ? goomGPx[vo] : goomPx[v];
  }
}
// step120: goomSmoothRows と同じ広げ方を、点ごとの色(pa = その行、pe = 下の行)から
void goomSmoothPx(const uint32_t* ra, const uint32_t* re, uint16_t* d0, uint16_t* d1) {
  const uint32_t b00 = GOOM_DITH[0][0], b01 = GOOM_DITH[0][1], b10 = GOOM_DITH[1][0], b11 = GOOM_DITH[1][1];
  uint32_t pa = ra[0], pe = re[0];
  for (int x = 0; x < gm::W; x++) {
    int x1 = x + 1 < gm::W ? x + 1 : x;
    uint32_t pb = ra[x1], pf = re[x1];
    d0[2 * x]     = goomTo565((pa << 2) + b00);
    d0[2 * x + 1] = goomTo565(((pa + pb) << 1) + b01);
    d1[2 * x]     = goomTo565(((pa + pe) << 1) + b10);
    d1[2 * x + 1] = goomTo565(pa + pb + pe + pf + b11);
    pa = pb; pe = pf;
  }
}
// 絵を液晶へ送る(2倍に広げる)。overlay なら下のお知らせの所は送らない
// step43: DMA が送っている間に、次の絵のゆがめを少しずつ進める(gm::warp。今の絵は読むだけなので、送る絵は変わらない)
void goomPush(bool overlay) {
  const uint8_t* img = chartOn ? chartImg : gm::image();   // step60
  int rows = overlay ? GOOM_STRIP_Y / 2 : gm::H;   // 絵の何行目まで送るか
  const int warpRows = overlay ? 3 : 2;            // step43: 1回に進める行(送るのが 102行だけのときも 120行を終えられるように)
  const uint8_t* ghost = (!chartOn && goomGhostW) ? gm::ghostImage() : nullptr;   // step120: 残像(重ねる)
  const uint32_t gw = goomGhostW;
  lcd.setWriteHz(GMF_HZ[setGmF]);                  // step98: 絵を送る間だけ(速いなら 80MHz)
  lcd.startWrite();
  int k = 0;
  for (int gy = 0; gy < rows; gy += 2, k++) {       // 絵の 2行 = 液晶の 4行ずつ、2つのバッファを交互に
    uint16_t* buf = goomLine[k & 1];
    for (int r = 0; r < 2; r++) {
      const uint8_t* src = img + (gy + r) * gm::W;
      uint16_t* d = buf + r * 2 * 240;
      if (ghost) {                                    // step120: 残像を重ねる(明るい方)
        const uint8_t* gsrc = ghost + (gy + r) * gm::W;
        if (setGmS) {
          uint32_t pxa[gm::W], pxe[gm::W];
          const bool last = gy + r + 1 >= gm::H;
          goomGhostPx(src, gsrc, gw, pxa);
          if (last) memcpy(pxe, pxa, sizeof(pxa));
          else goomGhostPx(src + gm::W, gsrc + gm::W, gw, pxe);
          goomSmoothPx(pxa, pxe, d, d + 240);
          continue;
        }
        for (int x = 0; x < gm::W; x++) {
          const uint32_t v = src[x], vo = (gsrc[x] * gw) >> 8;
          const uint16_t c = vo > v ? goomGPal[vo] : goomPal[v];
          d[2 * x] = c; d[2 * x + 1] = c;
        }
        memcpy(d + 240, d, 240 * sizeof(uint16_t));
        continue;
      }
      if (setGmS) {                                   // step99: なめらかに広げる(間の点は となりの平均)+ 色の段差ならし
        const uint8_t* nxt = gy + r + 1 < gm::H ? src + gm::W : src;   // 下の行(いちばん下は同じ行)
        goomSmoothRows(src, nxt, d, d + 240);
        continue;
      }
      for (int x = 0; x < gm::W; x++) { uint16_t c = goomPal[src[x]]; d[2 * x] = c; d[2 * x + 1] = c; }
      memcpy(d + 240, d, 240 * sizeof(uint16_t));   // 同じ行をもう一度(縦も 2倍)
    }
    uint32_t tY = micros();                           // step98: 送り終えるのを待つ間は、同じコアの読み込みタスクに譲る(空回りしない)
    while (lcd.dmaBusy()) taskYIELD();
    goomYieldUs += micros() - tY;
    lcd.waitDMA();                                    // 前のバッファを送り終えてから
    lcd.pushImageDMA(0, gy * 2, 240, 4, (const lgfx::swap565_t*)buf);
    uint32_t tW = micros();                           // step43: 送っている間に、次の絵のゆがめを進める
    if (!chartOn) gm::warp(warpRows);                 // step60: 譜面の間は要らない
    if (ghost) gm::ghostWarp(warpRows);               // step120: 残像のゆがめも進める
    goomWarpUs += micros() - tW;
  }
  lcd.waitDMA();
  lcd.endWrite();
  lcd.setWriteHz(LCD_SPI_HZ);                      // step98: 文字やメニューはいつもの速さで
}

// step136: 液晶が 240 より高ければ、絵(240×240)の下に曲名・時間・バーをいつも出す
bool goomLowOn() { return LCD_DY >= 60; }
void goomLowPanel(bool msgOn) {
  static int tIdx = -2;
  static uint32_t tTag = UINT32_MAX;
  static String title, shownT;
  static uint32_t shownSec = UINT32_MAX;
  static int shownBar = -1;
  bool force = !goomOverlayDrawn;
  if (force) {
    goomOverlayDrawn = true;
    lcd.fillRect(0, 240, 240, LCD_H - 240, TFT_BLACK);
    shownT = "";
    shownSec = UINT32_MAX;
    shownBar = -1;
  }
  if (rxMode) title = rxTitleLine();   // step154
  else if (curIdx != tIdx || tagVer != tTag) {
    tIdx = curIdx;
    tTag = tagVer;
    int pos = curPos;
    title = titleText(pos);
  }
  const String& t = (msgOn && goomMsg.length()) ? goomMsg : title;
  const int y0 = 240 + (LCD_DY - 60) / 2;   // 320 なら 250
  if (force || t != shownT) {
    shownT = t;
    lcd.fillRect(0, y0, 240, 18, TFT_BLACK);
    lcd.setTextDatum(top_center);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextColor(TFT_WHITE, TFT_BLACK);
    lcd.drawString(fitEllipsis(t, 232), 120, y0);
  }
  uint32_t sec = rxMode ? rxPosSec() : playedBytes / BYTES_PER_SEC, total = rxMode ? rxDurSec() : totalPcm / BYTES_PER_SEC;
  if (force || sec != shownSec) {
    shownSec = sec;
    char a[12], b[12], buf[28];
    formatTime(a, sizeof(a), sec);
    formatTime(b, sizeof(b), total);
    snprintf(buf, sizeof(buf), "%s / %s", a, b);
    lcd.setTextDatum(top_center);
    lcd.setFont(&fonts::Font2);
    lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    lcd.setTextPadding(150);
    lcd.drawString(buf, 120, y0 + 22);
    lcd.setTextPadding(0);
    int w = total ? (int)((uint64_t)sec * 224 / total) : 0;
    if (w > 224) w = 224;
    if (force || w != shownBar) {
      shownBar = w;
      lcd.fillRect(8, y0 + 46, w, 4, COL_ACC);
      lcd.fillRect(8 + w, y0 + 46, 224 - w, 4, TFT_DARKGREY);
    }
  }
}

// loop から(再生画面で goomOn のとき)。描く時が来ていなければ何もしない
void updateGoom(bool isPaused) {
  loopDid |= LD_GOOM;                  // step114
  static int lastIdx = -2;
  uint32_t now = millis();
  if (playerDirty) { playerDirty = false; goomOverlayDrawn = false; }
  if (curIdx >= 0 && curIdx != lastIdx) {   // 曲が変わったら、曲名を少し出す
    if (lastIdx != -2) goomOverlay("");
    lastIdx = curIdx;
  }
  if (rxMode) {                        // step154: 受信機: 曲が変わったら曲名を出す
    static uint32_t lastTrk = 0;
    if (rxTrackVer != lastTrk) { lastTrk = rxTrackVer; goomOverlay(""); }
  }
  vizTap = true;
  if (!rxMode) updateChart(isPaused);  // step60
  // 音を優先(step38: vizEvery。3/4 未満で 8枚/秒、1/2 未満で 4枚/秒、1/4 未満と曲の終わり 4秒は描かない)
  uint32_t every = rxMode ? GMF_MS[setGmF] : vizEvery(GMF_MS[setGmF], isPaused);   // step98: 速いなら 30枚/秒。step154: 受信機は曲のバッファを見ない
  if (now - vizLastAt < every) {
    if (every == UINT32_MAX && now - vizLastAt >= 50) { vizSkipped++; vizLastAt = now; }
    return;
  }
  vizLastAt = now;
  vizFrames++;
  uint32_t t0 = micros();
  // 音の特徴: 16本の強さ(0〜1)から、低い・中くらい・高い音と拍
  uint32_t w = vizW;
  for (int i = 0; i < viz::N; i++) vizIn[i] = isPaused ? 0 : vizRing[(w - viz::N + i) & (VIZ_RING - 1)];
  float db[16], v[16];
  uint32_t tA = micros();
  viz::spectrum(vizIn, 16, db, rxMode ? (float)rxRate : 44100.0f);
  goomSpecUs += micros() - tA;
  for (int b = 0; b < 16; b++) v[b] = constrain((db[b] + 50.0f) / 50.0f, 0.0f, 1.0f);
  gm::Audio au;
  au.wave = vizIn;
  au.waveN = viz::N;
  au.bass = (v[0] + v[1] + v[2] + v[3]) / 4;
  au.mid = (v[4] + v[5] + v[6] + v[7] + v[8] + v[9] + v[10]) / 7;
  au.treble = (v[11] + v[12] + v[13] + v[14] + v[15]) / 5;
  au.beat = au.bass > goomBassAvg + 0.15f && now - goomLastBeat > 250;
  au.ms = now;                         // step74: 森の歩く速さは時間で決める
  au.bands = v;                        // step86: 入れ子の円が 16本の強さを使う
  goomBassAvg = goomBassAvg * 0.95f + au.bass * 0.05f;
  // step79: 「視覚化の拍: BPM」で、この曲に .bpm があれば、拍は BPM で決める(聞こえている所 playedBytes から何拍目か)。
  //   拍が変わった枚で beat。8小節(32拍)ごとにゆがめ方を替える(10秒ごと・ときどきの入れ替えはしない)
  static int32_t lastBeatIdx = -1;
  bool bpmMode = setVzB == 1 && bpmMapNow.n > 0 && !isPaused;   // step82: 区間ごとの BPM
  bool barSwitch = false;
  if (bpmMode) {
    float t = (float)playedBytes / BYTES_PER_SEC;
    int32_t bi = -1, bar = 0;
    int inBar = 0;
    if (t >= bpmMapNow.t[0]) bpmBeatInfo(bpmMapNow, t, bi, bar, inBar);   // step82: 拍子と区間
    au.beat = bi >= 0 && bi != lastBeatIdx;
    if (au.beat && lastBeatIdx >= 0 && inBar == 0 && bar % 8 == 0) barSwitch = true;   // 8小節ごと
    if (au.beat && inBar == 0) goomHue += 0.04f;   // 小節の頭で、色も少し大きく動かす
    lastBeatIdx = bi;
  } else {
    lastBeatIdx = -1;
  }
  if (au.beat) { goomLastBeat = now; goomHue += gm::pattern() == gm::P_MOIRE ? 0.03f : 0.08f; }   // step123: 干渉じまは色をゆっくり
  // ゆがめ方: 10秒ごと、または強い拍で(4秒より後、ときどき)入れ替える。step79: BPM のときは 8小節ごと
  uint32_t rnd = esp_random();
  bool sw = bpmMode ? barSwitch : (now - goomPatAt > 10000 || (au.beat && now - goomPatAt > 4000 && rnd % 100 < 15));
  if (!chartOn && sw && !goomFixed) {  // step60: 譜面の間は変えない。step118: 止めている間も変えない
    goomSwitchTo(goomShuffleNext());   // step120: 残像を重ねて。step118: まぜた順に(step117 までは 1つずつ順に)
    goomPatAt = now;
  }
  goomHue += 0.002f;
  if (goomHue > 1.0f) goomHue -= 1.0f;
  // step35: 色の表は、色合いが GOOM_PAL_STEP 以上動いたときだけ作り直す(ふだんは 5枚に1回。拍で飛んだときはすぐ)
  float dh = fabsf(goomHue - goomPalHue);
  if (dh > 0.5f) dh = 1.0f - dh;                 // 1 を回ったとき
  static int palPattern = -1;          // step71: 色の表はゆがめ方でも変わる(光の玉)ので、入れ替えたら作り直す
  if (goomPalHue < 0 || dh >= GOOM_PAL_STEP || palPattern != gm::pattern()) {
    palPattern = gm::pattern();
    tA = micros();
    uint16_t pal[256];
    uint32_t rgb[256];
    gm::paletteRgb(goomHue, pal, rgb);   // step99: 8ビットの色も
    for (int i = 0; i < 256; i++) {
      goomPal[i] = (uint16_t)((pal[i] >> 8) | (pal[i] << 8));   // 液晶へ送る順に
      uint32_t R = (rgb[i] >> 16) & 255, G = (rgb[i] >> 8) & 255, B = rgb[i] & 255;   // step99: 248 で止める(4倍 + ディザでも 1023 を超えない)
      if (R > 248) R = 248;
      if (G > 248) G = 248;
      if (B > 248) B = 248;
      goomPx[i] = (R << 20) | (G << 10) | B;
    }
    goomPalHue = goomHue;
    goomPalUs += micros() - tA;
  }
  tA = micros();
  if (chartOn) ch::render(&chartData, (int32_t)((uint64_t)playedBytes * 1000 / BYTES_PER_SEC) + chartOfsMs, chartImg);   // step60
  else gm::frame(au, rnd);
  goomFrameUs += micros() - tA;
  if (gm::ghostImage()) {              // step120: 残像の重み 1 → 0(2秒、なめらかに)。譜面の間はやめる
    const uint32_t el = now - goomGhostAt;
    if (el >= GOOM_GHOST_MS || chartOn || !goomGhostOn) { gm::ghostEnd(); goomGhostW = 0; }
    else {
      const float x = (float)el / GOOM_GHOST_MS;
      goomGhostW = (uint16_t)((1.0f - x * x * (3.0f - 2.0f * x)) * 256.0f);
    }
  } else goomGhostW = 0;
  bool overlay = now < goomOverlayUntil;
  tA = micros();
  goomPush(overlay && !goomLowOn());   // step136: 320 なら絵は全部送り、下の 80px に出す
  goomPushUs += micros() - tA;
  if (goomLowOn()) {
    goomLowPanel(overlay);
    goomBusyUs += micros() - t0;
    return;
  }
  // 下のお知らせ(曲名と時間、または操作の結果)
  if (overlay) {
    uint32_t sec = rxMode ? rxPosSec() : playedBytes / BYTES_PER_SEC;   // step154: 受信機はスマホの曲
    if (!goomOverlayDrawn || (goomMsg.length() == 0 && sec != goomOverlaySec)) {
      goomOverlayDrawn = true;
      goomOverlaySec = sec;
      lcd.fillRect(0, GOOM_STRIP_Y, 240, 240 - GOOM_STRIP_Y, TFT_BLACK);
      lcd.setTextDatum(top_center);
      lcd.setFont(&fonts::lgfxJapanGothic_16);
      lcd.setTextColor(TFT_WHITE, TFT_BLACK);
      String t = goomMsg;
      if (t.length() == 0) {
        int pos = curPos;
        t = rxMode ? rxTitleLine() : titleText(pos);   // step45: タグの曲名があればそれを
      }
      lcd.drawString(t.substring(0, fitBytes(t, 232)), 120, GOOM_STRIP_Y + 2);
      if (goomMsg.length() == 0) {
        char a[12], b[12], buf[28];
        formatTime(a, sizeof(a), sec);
        formatTime(b, sizeof(b), rxMode ? rxDurSec() : totalPcm / BYTES_PER_SEC);
        snprintf(buf, sizeof(buf), "%s / %s", a, b);
        lcd.setFont(&fonts::Font2);
        lcd.setTextColor(TFT_DARKGREY, TFT_BLACK);
        lcd.drawString(buf, 120, GOOM_STRIP_Y + 20);
      }
    }
  }
  goomBusyUs += micros() - t0;
}

// ---------------- step58: アルバムアート ----------------
const uint32_t ART_MAX_BYTES = 1024 * 1024;

int artWantSize() {
  if (recViewOn()) return recLabD();           // step172: レコードのラベル
  if (setArtV == ART_V_FULL) return 240;       // step59
  if (setArtV == ART_V_TITLE) return min(240, 176 + LCD_DY);   // step136: 320 なら 240
  return (curStyle == STY_BIG ? 50 : 66) + LCD_DY;   // step136: 歌詞の所が伸びたので絵も大きく(320 なら 146 / 130)
}

// step113: PNG か(頭の 4バイト)
bool artIsPng(const uint8_t* d, uint32_t n) { return n >= 8 && d[0] == 0x89 && d[1] == 'P' && d[2] == 'N' && d[3] == 'G'; }

// step163: 絵を読むのを途中でやめるか。再生画面の絵は曲が変わったら、ジャケットはボタンが押されたら
bool artQuit(int idx) {
  if (jktBusy) return jktQuit();
  return curIdx != idx || switchReq >= 0;
}

// path の off から n バイトを PSRAM に読む。少しずつ開いて閉じる(読み込みタスクと SD のファイルの枠を取り合わない)。
// 曲が変わったらやめる。読めたら *out(使ったら heap_caps_free)
bool artRead(const String& path, uint32_t off, uint32_t n, uint8_t** out, int idx) {
  *out = nullptr;
  if (n < 4 || n > ART_MAX_BYTES) return false;
  uint8_t* m = (uint8_t*)heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!m) return false;
  uint32_t got = 0;
  while (got < n) {
    if (artQuit(idx)) { heap_caps_free(m); return false; }   // step163
    File f = SD.open(path);
    if (!f) { vTaskDelay(pdMS_TO_TICKS(10)); heap_caps_free(m); if (jktBusy) jktAbort = true; return false; }
    uint32_t c = n - got < artChunk ? n - got : artChunk;
    int r = f.seek(off + got) ? f.read(m + got, c) : 0;
    f.close();
    if (r != (int)c) { heap_caps_free(m); return false; }
    got += c;
    vTaskDelay(1);                     // 読み込みタスクに回す
  }
  if (!(m[0] == 0xFF && m[1] == 0xD8) && !artIsPng(m, n)) { heap_caps_free(m); return false; }   // step113: PNG も
  *out = m;
  return true;
}

// step113: JPEG か PNG を size×size の所に縮めて描く(真ん中に合わせる)。PNG のデコーダーのメモリ(約43KB、PSRAM)は描いたら返す
bool artDrawTo(LGFX_Sprite* s, const uint8_t* d, uint32_t n, int size) {
  if (artIsPng(d, n)) {
    bool ok = s->drawPng(d, n, 0, 0, size, size, 0, 0, 0.0f, 0.0f, middle_center);
    s->releasePngMemory();
    return ok;
  }
  return s->drawJpg(d, n, 0, 0, size, size, 0, 0, 0.0f, 0.0f, middle_center);
}

// JPEG を縮めてスプライトに描く(step113: PNG も)
bool artDecode(const uint8_t* jpg, uint32_t n, int size) {
  if (!artSpr) {
    artSpr = new LGFX_Sprite(&lcd);
    artSpr->setPsram(true);
    artSpr->setColorDepth(16);
  }
  if (artSprSize != size) {
    artSpr->deleteSprite();
    artSprSize = 0;
    if (!artSpr->createSprite(size, size)) return false;
    artSprSize = size;
  }
  artSpr->fillSprite(setArtV == ART_V_SMALL ? COL_BG : TFT_BLACK);   // step59: 絵の画面の余白は黒
  return artDrawTo(artSpr, jpg, n, size);
}

// step112: Ogg の絵は base64 なので、ファイルの中の位置ではなく戻したものを受け取る。
//   読むのは lsRead(32KB ずつ開いて閉じる。読み込みタスクと SD のファイルの枠を取り合わない)。曲が変わったらやめる
int artKeepIdx = -1;
bool artKeepGoing(void*) {
  vTaskDelay(1);                       // 読み込みタスクに回す
  return !artQuit(artKeepIdx);         // step163
}

uint8_t* oggArtRead(const String& song, int idx, uint32_t* n) {
  *n = 0;
  uint32_t size = 0;
  { File f = SD.open(song); if (f) { size = f.size(); f.close(); } }
  if (!size) { if (jktBusy && SD.exists(song)) jktAbort = true; return nullptr; }   // step163
  uint8_t* cache = (uint8_t*)heap_caps_malloc(LS_CACHE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!cache) return nullptr;
  LsFile F = { song.c_str(), size, cache, 0, 0, false };
  ogv::Art a;
  artKeepIdx = idx;
  bool ok = ogv::readArt(lsRead, &F, size, ART_MAX_BYTES, &a, artKeepGoing, nullptr);
  heap_caps_free(cache);
  if (!ok) return nullptr;
  *n = a.len;
  return a.jpg;
}

// step163: ジャケットを作るときのタグの読み方。1回読むたびに、音のバッファとボタンを見る(長いタグで音が途切れたため)
int jktReadFile(void* ctx, uint32_t pos, uint8_t* buf, int n) {
  if (jktQuit()) return 0;
  uint32_t t0 = millis();
  int r = tagReadFile(ctx, pos, buf, n);
  jktRdN++;
  jktRdMax = max(jktRdMax, (uint32_t)(millis() - t0));
  return r;
}

// step113: 曲の中の絵(タグ)を PSRAM に読む。JPEG か PNG。無ければ nullptr(使ったら heap_caps_free)
uint8_t* artFromSong(const String& song, int idx, uint32_t* n) {
  *n = 0;
  if (!tagAlloc()) return nullptr;
  if (isOggName(song.c_str())) return oggArtRead(song, idx, n);   // step112
  uint32_t off = 0, len = 0;
  bool has = false;
  tg::ReadAt rd = jktBusy ? jktReadFile : tagReadFile;   // step163
  File f = SD.open(song);
  if (f) {
    if (endsWithNoCase(song.c_str(), ".flac")) has = fl::findArt(rd, &f, f.size(), &off, &len, tagWork);   // step63
    else if (endsWithNoCase(song.c_str(), ".m4a")) has = m4a::findArt(rd, &f, f.size(), &off, &len, tagWork);   // step97
    else has = tg::findArt(rd, &f, f.size(), !endsWithNoCase(song.c_str(), ".mp3"), &off, &len, tagWork);
    f.close();
  } else if (jktBusy && SD.exists(song)) jktAbort = true;   // step163: 今は開けないだけなので、後でやり直す
  uint8_t* d = nullptr;
  if (has && artRead(song, off, len, &d, idx)) *n = len;
  return d;
}

void artLoad(const String& song, int size, int idx) {
  loopDid |= LD_ART;                   // step114
  if (!tagAlloc()) return;
  uint32_t t0 = millis(), n = 0;
  String cover;
  uint8_t* jpg = artFromSong(song, idx, &n);
  if (!jpg) {
    // step59: 曲と同じ名前の画像を先に探す(曲A.mp3 → 曲A.jpg・曲A.jpeg)。step113: それぞれ .png も
    String dir = song.substring(0, song.lastIndexOf('/') + 1);
    int dot = song.lastIndexOf('.');
    String stem = dot > song.lastIndexOf('/') ? song.substring(0, dot) : song;
    const String names[] = { stem + ".jpg", stem + ".jpeg", stem + ".png", dir + "cover.jpg", dir + "cover.png", dir + "folder.jpg", dir + "folder.png",
                             dir + "front.jpg", dir + "front.png", dir + "albumart.jpg", dir + "albumart.png" };
    for (const String& p : names) {
      if (!SD.exists(p)) continue;
      if (artHave && artCover.equalsIgnoreCase(p) && artSprSize == size) {   // 同じアルバムの絵がもうある
        artReady = true;
        artVer++;
        return;
      }
      File c = SD.open(p);
      uint32_t sz = c ? c.size() : 0;
      if (c) c.close();
      if (artRead(p, 0, sz, &jpg, idx)) { n = sz; cover = p; break; }
    }
  }
  if (!jpg) {
    Serial.printf("アルバムアート: なし(%lums)\n", (unsigned long)(millis() - t0));
    return;
  }
  uint32_t t1 = millis();
  artHave = false;                     // 描いている間は前の絵ではなくなる
  bool png = artIsPng(jpg, n);
  bool ok = artDecode(jpg, n, size);
  heap_caps_free(jpg);
  Serial.printf("アルバムアート: %s %lu バイト %s 読む %lums 縮める %lums\n", cover.length() ? cover.c_str() : "タグ", (unsigned long)n,
                ok ? (png ? "PNG OK" : "OK") : (png ? "出せません(PNG)" : "出せません(プログレッシブかも)"), (unsigned long)(t1 - t0), (unsigned long)(millis() - t1));
  if (!ok) return;
  artCover = cover;
  artHave = true;
  artReady = true;
  artVer++;
}

// step113: シリアル pngtest: SD の /pngtest で
//   p_*.png: 再生と同じ artDrawTo で 240×240 のスプライトに描き、答え(名前.rgba = ffmpeg が戻した 240×240 の RGBA)と比べる。
//            不透明な点は RGB565 にした色(下を切り捨て)とぴったり、透明な点は地の黒。半分だけ透ける点は比べない。答えが無い絵は描けたら合格(時間を出す)
//   t_*   : 曲の中の絵を artFromSong で取り出し、答え(名前.art.png か 名前.art.jpg)とぴったり同じか
void pngTest() {
  const int MAXN = 24;
  String names[MAXN];
  int nn = 0;
  m4aTesting = true;                   // まとめて測るを止める(ファイルを開く数)
  vTaskDelay(pdMS_TO_TICKS(300));
  File dir = SD.open("/pngtest");
  if (!dir) { Serial.println("[PNG試験] /pngtest がありません"); m4aTesting = false; return; }
  for (int k = 0; k < 96 && nn < MAXN; k++) {
    bool isDir = false;
    String nm = dir.getNextFileName(&isDir);
    if (nm.length() == 0) break;
    nm = nm.substring(nm.lastIndexOf('/') + 1);
    if (isDir || nm.indexOf(".art.") >= 0 || endsWithNoCase(nm.c_str(), ".rgba")) continue;
    if ((nm.startsWith("p_") && endsWithNoCase(nm.c_str(), ".png")) || (nm.startsWith("t_") && isAudioFile(nm.c_str()))) names[nn++] = nm;
  }
  dir.close();
  for (int i = 1; i < nn; i++) for (int j = i; j > 0 && names[j] < names[j - 1]; j--) { String s = names[j]; names[j] = names[j - 1]; names[j - 1] = s; }
  Serial.printf("[PNG試験] /pngtest に %d ファイル\n", nn);
  LGFX_Sprite* spr = new LGFX_Sprite(&lcd);
  spr->setPsram(true);
  spr->setColorDepth(16);
  if (!spr->createSprite(240, 240)) { Serial.println("[PNG試験] スプライトが作れません"); delete spr; m4aTesting = false; return; }
  auto readAll = [](const String& p, uint32_t* n) -> uint8_t* {
    *n = 0;
    File f = SD.open(p);
    if (!f) return nullptr;
    uint32_t sz = f.size();
    uint8_t* m = (uint8_t*)heap_caps_malloc(sz ? sz : 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (m && f.read(m, sz) == (int)sz) *n = sz;
    else { heap_caps_free(m); m = nullptr; }
    f.close();
    return m;
  };
  int pass = 0, tried = 0;
  for (int t = 0; t < nn; t++) {
    const String& name = names[t];
    String path = "/pngtest/" + name;
    String base = path.substring(0, path.lastIndexOf('.'));
    tried++;
    if (name.startsWith("p_")) {
      uint32_t n = 0, an = 0;
      uint8_t* d = readAll(path, &n);
      uint8_t* ans = readAll(base + ".rgba", &an);
      if (!d) { Serial.printf("[PNG試験] %s: 読めません NG\n", name.c_str()); heap_caps_free(ans); continue; }
      spr->fillSprite(TFT_BLACK);
      size_t ps0 = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
      uint32_t t0 = millis();
      bool ok = artDrawTo(spr, d, n, 240);
      uint32_t ms = millis() - t0;
      long leak = (long)ps0 - (long)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
      uint32_t w = (d[16] << 24) | (d[17] << 16) | (d[18] << 8) | d[19], h = (d[20] << 24) | (d[21] << 16) | (d[22] << 8) | d[23];
      uint32_t opaque = 0, clear = 0, bad = 0, firstBad = 0;
      if (ok && ans && an == 240 * 240 * 4) {
        for (int y = 0; y < 240; y++) for (int x = 0; x < 240; x++) {
          const uint8_t* a = ans + (y * 240 + x) * 4;
          uint16_t got = spr->readPixel(x, y), want;
          if (a[3] == 255) { want = ((a[0] & 0xF8) << 8) | ((a[1] & 0xFC) << 3) | (a[2] >> 3); opaque++; }
          else if (a[3] == 0) { want = 0; clear++; }
          else continue;
          if (got != want) { if (!bad) firstBad = y * 240 + x; bad++; }
        }
      }
      bool good = ok && (ans ? (an == 240 * 240 * 4 && opaque + clear > 0 && bad == 0) : true);
      if (good) pass++;
      Serial.printf("[PNG試験] %s: %lux%lu 色の形 %u 深さ %u%s %lu バイト 描く %lums %s", name.c_str(), (unsigned long)w, (unsigned long)h, d[25], d[24],
                    d[28] ? " インターレース" : "", (unsigned long)n, (unsigned long)ms, ok ? "描けた" : "描けない");
      if (ans) Serial.printf(" 比べた点 %lu(透明 %lu) ちがう %lu", (unsigned long)(opaque + clear), (unsigned long)clear, (unsigned long)bad);
      if (bad) Serial.printf("(最初 x=%lu y=%lu)", (unsigned long)(firstBad % 240), (unsigned long)(firstBad / 240));
      Serial.printf(" PSRAM の差 %ld%s\n", leak, good ? " 合格" : " NG");
      heap_caps_free(d);
      heap_caps_free(ans);
    } else {
      uint32_t an = 0, n = 0;
      uint8_t* ans = readAll(base + ".art.png", &an);
      if (!ans) ans = readAll(base + ".art.jpg", &an);
      uint32_t t0 = millis();
      uint8_t* d = artFromSong(path, curIdx, &n);
      uint32_t ms = millis() - t0;
      bool good = ans ? (d && n == an && !memcmp(d, ans, an)) : !d;
      bool drew = false;
      if (d) { spr->fillSprite(TFT_BLACK); drew = artDrawTo(spr, d, n, 176); }
      if (good && d) good = drew;
      if (good) pass++;
      Serial.printf("[PNG試験] %s: %s %lu バイト(答え %lu) 取り出す %lums %s%s\n", name.c_str(), d ? (artIsPng(d, n) ? "PNG" : "JPEG") : "絵なし",
                    (unsigned long)n, (unsigned long)an, (unsigned long)ms, d ? (drew ? "描けた" : "描けない") : "", good ? " 合格" : " NG");
      heap_caps_free(d);
      heap_caps_free(ans);
    }
    vTaskDelay(1);
  }
  spr->deleteSprite();
  delete spr;
  Serial.printf("[PNG試験] %d / %d 合格\n", pass, tried);
  m4aTesting = false;
}

// loop から毎回: アルバムアートを出しているときだけ、曲が変わったら読む
void updateArt() {
  if ((dispMode != DM_ART && !recViewOn()) || screen != SCR_PLAYER || goomOn || pdKey >= 0 || casViewOn()) return;   // step167。step172: レコードのラベルにも
  int idx = curIdx, size = artWantSize();
  uint32_t qv = queueVersion;
  if (idx < 0 || songCounting) return;
  if (idx == artIdx && qv == artQVer && size == artForSize) return;
  static int waitIdx = -2;             // 音を優先: バッファが半分たまってから(3秒待ってもたまらなければ読む)
  static uint32_t waitAt = 0;
  if (waitIdx != idx) { waitIdx = idx; waitAt = millis(); }
  if (!paused && xStreamBufferBytesAvailable(audioBuf) < audioBufBytes / 2 && millis() - waitAt < 3000) return;
  artIdx = idx;
  artQVer = qv;
  artForSize = size;
  artReady = false;
  artLoad(nowPlayingPath(), size, idx);
}

// ---- step59: 全画面・曲名と時間のみ ----
// 絵の画面を出すか。次の曲の絵を探している間は、前の絵を残す
bool artViewWanted() {
  if (casViewOn() || recViewOn()) return false;       // step167、step172
  if (screen != SCR_PLAYER || goomOn || dispMode != DM_ART || setArtV == ART_V_SMALL) return false;
  int want = artWantSize();
  if (artReady && artSprSize == want) return true;
  if (!artViewOn || noPlayable) return false;
  return curIdx < 0 || curIdx != artIdx || queueVersion != artQVer || artForSize != want;
}

void artPushAll() {
  int s = artSprSize;
  artSpr->pushSprite(&lcd, (240 - s) / 2, setArtV == ART_V_FULL ? (LCD_H - s) / 2 : 0);   // step136: 全画面は縦の真ん中
}

void updateArtView() {
  static uint32_t shownVer = UINT32_MAX, shownSec = UINT32_MAX, shownTag = UINT32_MAX;
  static String shownText, titleCache;
  static int shownBar = -1, lastIdx = -2, titleIdx = -2;
  static bool strip = false;
  const int STRIP_Y = 196 + LCD_DY / 2, IMG_END = 240 + LCD_DY / 2;   // step136: 全画面の絵は縦の真ん中(320 なら y 40〜280)
  if (!artSpr || !artReady || artSprSize != artWantSize()) return;   // 読んでいる間は、今の絵のまま
  uint32_t now = millis();
  bool force = false;
  if (artViewDirty || artVer != shownVer) {
    artPushAll();
    shownVer = artVer;
    artViewDirty = false;
    strip = false;
    force = true;
  }
  int idx = curIdx;
  if (idx != lastIdx) { lastIdx = idx; artOverlayUntil = now + 3000; }
  if (idx != titleIdx || tagVer != shownTag || force) {
    titleIdx = idx;
    shownTag = tagVer;
    titleCache = titleText(curPos);
  }
  uint32_t sec = playedBytes / BYTES_PER_SEC, total = totalPcm / BYTES_PER_SEC;
  const String& t = fkMsgShown ? fkMsg : titleCache;
  char a[12], b[12], buf[28];
  formatTime(a, sizeof(a), sec);
  formatTime(b, sizeof(b), total);
  snprintf(buf, sizeof(buf), "%s / %s", a, b);
  if (setArtV == ART_V_FULL) {
    bool on = fkMsgShown || (int32_t)(artOverlayUntil - now) > 0;
    if (on) {
      if (!strip || force || t != shownText || (!fkMsgShown && sec != shownSec)) {
        strip = true;
        shownText = t;
        shownSec = sec;
        lcd.fillRect(0, STRIP_Y, 240, IMG_END - STRIP_Y, TFT_BLACK);
        lcd.setTextDatum(top_center);
        lcd.setFont(&fonts::lgfxJapanGothic_16);
        lcd.setTextColor(TFT_WHITE, TFT_BLACK);
        lcd.drawString(fitEllipsis(t, 232), 120, STRIP_Y + 3);
        if (!fkMsgShown) {
          lcd.setFont(&fonts::Font2);
          lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
          lcd.drawString(buf, 120, STRIP_Y + 23);
        }
      }
    } else if (strip) {                // 下の帯を消して、絵に戻す
      strip = false;
      shownText = "";
      lcd.setClipRect(0, STRIP_Y, 240, IMG_END - STRIP_Y);
      artPushAll();
      lcd.clearClipRect();
    }
    return;
  }
  // 曲名・時間のみ: 絵の下に 曲名・時間・進行バー。step136: 絵の大きさ(176 / 240)の下から
  const int TY = artSprSize + 3;
  if (force || t != shownText) {
    shownText = t;
    lcd.fillRect(0, TY - 1, 240, 19, TFT_BLACK);
    lcd.setTextDatum(top_center);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextColor(TFT_WHITE, TFT_BLACK);
    lcd.drawString(fitEllipsis(t, 232), 120, TY);
  }
  if (force || sec != shownSec) {
    shownSec = sec;
    lcd.setTextDatum(top_center);
    lcd.setFont(&fonts::Font2);
    lcd.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    lcd.setTextPadding(150);
    lcd.drawString(buf, 120, TY + 20);
    lcd.setTextPadding(0);
    int w = total ? (int)((uint64_t)sec * 224 / total) : 0;
    if (w > 224) w = 224;
    if (force || w != shownBar) {
      shownBar = w;
      lcd.fillRect(8, TY + 45, w, 4, COL_ACC);
      lcd.fillRect(8 + w, TY + 45, 224 - w, 4, TFT_DARKGREY);
    }
  }
}

// シリアル arttest: 作ったタグから画像を探す試験(rgTB など step57 の試験の道具を使う)
uint32_t artTPut(int ver, int type, int enc, bool jpg) {
  uint32_t at = rgTN, hdr = ver == 2 ? 6 : 10;
  memset(rgTB + at, 0, hdr);           // 前の試験の残りを大きさとして読まないように
  memcpy(rgTB + at, ver == 2 ? "PIC" : "APIC", ver == 2 ? 3 : 4);
  rgTN += hdr;
  rgTB[rgTN++] = enc;
  if (ver == 2) { memcpy(rgTB + rgTN, "JPG", 3); rgTN += 3; }
  else rgTPut("image/jpeg", false);
  rgTB[rgTN++] = type;
  if (enc == 1) { rgTB[rgTN++] = 0xFF; rgTB[rgTN++] = 0xFE; }
  rgTPut("a", enc == 1);
  uint32_t d = rgTN;
  static const uint8_t J[4] = { 0xFF, 0xD8, 0xFF, 0xE0 }, P[4] = { 0x89, 0x50, 0x4E, 0x47 };
  memcpy(rgTB + rgTN, jpg ? J : P, 4);
  memset(rgTB + rgTN + 4, 0x11, 16);
  rgTN += 20;
  rgTB[at + (ver == 2 ? 5 : 7)] = (uint8_t)(rgTN - at - hdr);
  return d;
}
bool artTCheck(const char* name, bool want, uint32_t wantOff) {
  uint32_t o, l;
  bool got = tg::findArt(rgTestRead, nullptr, rgTN, false, &o, &l, rgWork);
  bool ok = got == want && (!want || (o == wantOff && l == 20));
  Serial.printf("アートの試験 %s: %s(見つけた %d 位置 %lu 大きさ %lu)\n", name, ok ? "合格" : "ちがう", got, (unsigned long)o, (unsigned long)l);
  return ok;
}
void artSelfTest() {
  if (!rgWork) rgWork = (uint8_t*)heap_caps_malloc(tg::WORK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  rgTB = (uint8_t*)heap_caps_calloc(2048, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!rgWork || !rgTB) { Serial.println("アートの試験: メモリが足りません"); return; }
  int pass = 0;
  rgTN = 10; artTPut(3, 4, 0, true); uint32_t d = artTPut(3, 3, 0, true); rgTHead(3);
  pass += artTCheck("v2.3 表紙を優先", true, d);
  rgTN = 10; d = artTPut(4, 0, 3, true); rgTHead(4);
  pass += artTCheck("v2.4 表紙でない", true, d);
  rgTN = 10; d = artTPut(3, 3, 1, true); rgTHead(3);
  pass += artTCheck("v2.3 UTF-16 の説明", true, d);
  rgTN = 10; d = artTPut(2, 3, 0, true); rgTHead(2);
  pass += artTCheck("v2.2 PIC", true, d);
  rgTN = 10; artTPut(3, 3, 0, false); rgTHead(3);
  pass += artTCheck("PNG は読まない", false, 0);
  rgTN = 200; memset(rgTB, 0x55, 200);
  pass += artTCheck("タグなし", false, 0);
  heap_caps_free(rgTB);
  rgTB = nullptr;
  Serial.printf("アートの試験: %d/6 合格\n", pass);
}

// step167: 窓の中(リール)を 1枚描く。回っていなければ、テープの太さが変わったときだけ
void casReels(bool isPaused) {
  const int R0 = 16, R1 = 50, LX = 28, RX = CAS_WW - 28, CY = CAS_WH / 2;
  if (!casShell || (blLevel == 0 && casShownR[0] >= 0)) return;
  uint32_t now = millis(), every = casActive ? 80 : 50;
  if (!isPaused && !casActive && audioBuf) {               // 音を優先: バッファが減ったら枚数を減らす
    size_t fill = xStreamBufferBytesAvailable(audioBuf);
    if (fill * 8 < audioBufBytes) every = 1000;
    else if (fill * 4 < audioBufBytes) every = 250;
    else if (fill * 2 < audioBufBytes) every = 125;
  }
  if (casShownR[0] >= 0 && now - casReelAt < every) return;
  float dt = min(now - casReelAt, (uint32_t)250) / 1000.0f;
  casReelAt = now;
  // テープの速さ(1.0 = ふつうの再生、マイナスは巻き戻し)。音を出していないとき(BT 待ちなど)は回らない
  float v = 0;
  if (casActive) v = casQuiet ? 0 : casDir * 8.0f;
  else if (now - casFillAt <= 200 && !noPlayable) v = casG.rate / (float)cas::ONE * playSpeed / 100.0f;
  if (isPaused && !casActive && !casTail()) v = 0;
  float p = totalPcm ? min(1.0f, playedBytes / (float)totalPcm) : 0;
  int r[2];
  float span = R1 * R1 - R0 * R0;
  float rl = sqrtf(R0 * R0 + span * (1 - p)), rr = sqrtf(R0 * R0 + span * p);
  r[0] = (int)(rl + 0.5f);
  r[1] = (int)(rr + 0.5f);
  if (v == 0 && r[0] == casShownR[0] && r[1] == casShownR[1]) return;
  uint32_t t0 = micros();
  if (!casSpr) {
    casSpr = new LGFX_Sprite(&lcd);
    casSpr->setPsram(true);
    casSpr->setColorDepth(16);
    if (!casSpr->createSprite(CAS_WW, CAS_WH)) { delete casSpr; casSpr = nullptr; casShell = false; return; }
  }
  casSpr->fillSprite(CAS_WIN);
  for (int k = 0; k < 2; k++) {
    const int cx = k ? RX : LX;
    // 再生では左へ回る(左のリールから右へ巻き取る)。1枚で歯 1つの半分より多くは回さない(逆に見えるため)
    casAng[k] -= constrain(v * 70.0f / (k ? rr : rl) * dt, -0.45f, 0.45f);
    if (casAng[k] < 0) casAng[k] += 2 * PI;
    if (casAng[k] >= 2 * PI) casAng[k] -= 2 * PI;
    casSpr->fillCircle(cx, CY, r[k], CAS_TAPE2);
    casSpr->fillCircle(cx, CY, r[k] - 1, CAS_TAPE);
    for (int q = R0 + 7; q < r[k] - 2; q += 9) casSpr->drawCircle(cx, CY, q, mix565(CAS_TAPE, CAS_TAPE2, 70));
  }
  for (int k = 0; k < 2; k++) {        // リールの真ん中は、どちらのテープよりも上
    const int cx = k ? RX : LX;
    casSpr->fillSmoothCircle(cx, CY, 14, CAS_HUB);
    casSpr->fillSmoothCircle(cx, CY, 10, CAS_WIN);
    for (int j = 0; j < 6; j++) {
      float a = casAng[k] + j * (float)PI / 3, c = cosf(a), s = sinf(a);
      casSpr->drawWideLine(cx + c * 11, CY + s * 11, cx + c * 6, CY + s * 6, 1.5f, CAS_HUB);
    }
    casShownR[k] = r[k];
  }
  casSpr->pushSprite(gx, CAS_WX, casY() + 57);
  casReelUs += micros() - t0;
  casReelN++;
}

// step172: レコードを 1枚進める。回っていなければ、針が動いたとき・ラベルの絵が変わったときだけ
void recSpin(bool isPaused) {
  if (!casShell || !recBg || !recOut || !recLab || blLevel == 0) return;
  uint32_t now = millis(), every = casActive ? 80 : 50, armEvery = 100;   // 針のコマは重い(約40〜60ms)ので、別に間をあける
  if (!isPaused && !casActive && audioBuf) {               // 音を優先: バッファが減ったら枚数を減らす(カセットと同じ)
    size_t fill = xStreamBufferBytesAvailable(audioBuf);
    if (fill * 8 < audioBufBytes) every = 1000;
    else if (fill * 4 < audioBufBytes) every = 250;
    else if (fill * 2 < audioBufBytes) every = 125;
    if (fill * 4 < audioBufBytes * 3) armEvery = 1000;
  }
  if (now - recAt < every) return;
  float dt = min(now - recAt, (uint32_t)250) / 1000.0f;
  recAt = now;
  float v = 0;                         // 盤の速さ(1.0 = ふつうの再生)
  if (casActive) v = casQuiet ? 0 : casDir * 2.5f;
  else if (now - casFillAt <= 200 && !noPlayable) v = casG.rate / (float)cas::ONE * playSpeed / 100.0f;
  if (isPaused && !casActive && !casTail()) v = 0;
  // ラベルの絵: 新しい曲の絵が読めたら替える。探している間は前のまま、無ければ紙
  bool lab = false;
  if (artReady ? artVer != recLabVer || !recLabArt : curIdx != recLabIdx && artIdx == curIdx && artQVer == queueVersion) {
    recMakeLab();
    recLabVer = artVer;
    recLabIdx = curIdx;
    lab = true;
  }
  // 針: あるべき所へ、1秒に盤の半径くらいの速さで
  const float to = recArmTo(), lim = recR() * min(now - recArmAt, (uint32_t)250) / 1000.0f;
  float ar = recArmR + constrain(to - recArmR, -lim, lim);
  bool lamp = v != 0, arm = now - recArmAt >= armEvery && (fabsf(to - recArmR) >= 0.7f || lamp != recLamp);
  if (v == 0 && !lab && !arm) return;
  uint32_t t0 = micros();
  recAng += constrain(v * 3.4907f * dt, -0.9f, 0.9f);      // 33 1/3 回転 = 1秒に 200度
  if (recAng > 2 * PI) recAng -= 2 * PI;
  if (recAng < 0) recAng += 2 * PI;
  const int cx = recCx(), lr = recLabD() / 2;
  if (arm) {
    recArmR = ar;
    recArmAt = now;
    recLamp = lamp;
    float was = recArmNx;
    recCompose();
    int x0 = max(0, min(cx - lr, (int)min(was, recArmNx) - 8));
    recPush(x0, 0, REC_W - x0, recH());
    recArmN++;
  } else {
    recTurn();
    recPush(cx - lr, recH() / 2 - lr, lr * 2, lr * 2);
  }
  uint32_t us = micros() - t0;
  recUs += us;
  if (us > recMaxUs) recMaxUs = us;
  recN++;
}

// step167: ラベルの長い字を流す(端で止まって、頭に戻る)
void casScroll(bool isPaused) {
  if (!casShell || !(recViewOn() ? recTxt : casLbl) || blLevel == 0) return;   // step172
  uint32_t now = millis();
  if (now - casScAt < vizEvery(100, isPaused)) return;
  casScAt = now;
  for (int k = 0; k < 2; k++) {
    if (casMax[k] == 0 || (int32_t)(now - casHold[k]) < 0) continue;
    if (casEnd[k]) { casOff[k] = 0; casEnd[k] = false; casHold[k] = now + 1500; }
    else {
      casOff[k] += 3;
      if (casOff[k] >= casMax[k]) { casOff[k] = casMax[k]; casEnd[k] = true; casHold[k] = now + 1200; }
    }
    casDrawText(k);
  }
}

void updatePlayerScreen() {
  loopDid |= LD_PLAYER;                  // step114
  if (goomOn) { updateGoom(paused); return; }   // step34: 画面いっぱいの絵
  {                                             // step59: 全画面・曲名と時間のみ
    bool av = artViewWanted();
    if (av != artViewOn) {
      artViewOn = av;
      if (av) { vizTap = false; vizWorkFree(); }
      drawStaticParts();
      playerDirty = true;
    }
    if (artViewOn) { updateArtView(); return; }
  }
  static int      lastPos    = -2;
  static int      lastIdx    = -2;
  static uint32_t lastVer    = UINT32_MAX;
  static bool     lastNoPlay = false;
  static int      lastModes  = -1;
  static int8_t   lastConn   = -1;
  static int8_t   lastPaused = -1;
  static int8_t   lastMode   = -1;
  static int8_t   lastHold   = -1;             // step48
  static int      lastVol    = -1;
  static uint32_t lastSec    = UINT32_MAX;
  static uint32_t lastInfo   = 0;
  static int      lastBat    = -2;
  static int8_t   lastArea   = -1;             // step32・33: 時間の所に出していたもの(DM_xxx)
  static int      lastLyKey  = INT_MIN;
  static uint32_t lastLyVer  = UINT32_MAX;
  static uint32_t lastTagVer = UINT32_MAX;     // step45
  static uint32_t lastArtVer = UINT32_MAX;     // step58
  static int      lastClock  = INT_MIN;        // step135: 時計を描いた分(-1 = 曲番号、-2 = 合っていない)
  // step32・33: 時間の所に出すもの(時間・歌詞・スペクトラム・波形)が変わったら、その場所を消して描き直す
  int am = areaMode();
  bool lyNow = am == DM_LYRICS;
  bool small = am != DM_TIME;                  // 時間を小さく出す
  if (!playerDirty && lastArea >= 0 && am != lastArea) {
    clearLyricsArea();
    lastSec = UINT32_MAX;
    lastLyKey = INT_MIN;
    lastArtVer = UINT32_MAX;                   // step58
    if (clLook()) lastPos = -2;                // step65: 曲名も今の形で描き直す
    vizReset();
  }
  lastArea = am;
  if (playerDirty) {
    lastArtVer = UINT32_MAX;                   // step58
    casShell = false;                          // step167
    lastLyKey = INT_MIN;                       // step32
    vizReset();                                // step33
    playerDirty = false;
    lastBat = -2;
    lastClock = INT_MIN;                       // step135
    lastPos = -2;
    lastModes = -1;
    lastConn = -1;
    lastVol = -1;
    lastSec = UINT32_MAX;
    lastInfo = 0;
  }

  int pos = curPos;
  int idx = curIdx;
  uint32_t ver = queueVersion;
  bool np = noPlayable;
  // 切り替え中(pos が -1)は前の曲名を残しておく
  // step45: タグを読み直したときも描き直す
  if ((pos != lastPos || idx != lastIdx || ver != lastVer || np != lastNoPlay || tagVer != lastTagVer) && (pos >= 0 || np)) {
    lastTagVer = tagVer;
    lastPos = pos;
    lastIdx = idx;
    lastVer = ver;
    lastNoPlay = np;
    drawTitle(pos);
    lastSec = UINT32_MAX;              // 時間と進行バーも描き直す
  }

  // step135: 上の真ん中の時計。分が変わったとき・時計を合わせたとき・設定を変えたとき
  {
    int ck = setTopC != TOPC_CLOCK ? -1 : !rtcValid ? -2 : (int)(time(nullptr) / 60);
    if (ck != lastClock) {
      if (ck == -1) lastPos = -2;      // 曲番号に戻した: 次の回に drawTitle が描く
      else drawTopClock();
      lastClock = ck;
    }
  }

  // step17・19: 速さ・高さが変わっても描き直す
  int modes = (shuffleOn ? 4 : 0) | repeatMode | (playSpeed << 3) | ((pitchSemi + 8) << 12) | (eqIsFlat() ? 0 : 1 << 17) | (favNow == 1 ? 1 << 18 : 0) | (abSet ? 1 << 19 : 0) | (abOn ? 1 << 20 : 0);   // step158、step171
  if (modes != lastModes) {
    lastModes = modes;
    drawModes();
  }

  bool conn = a2dp_source.is_connected();
  bool isPaused = paused;
  int mode = outputMode;
  if (conn != lastConn || isPaused != lastPaused || mode != lastMode || holdOn != lastHold) {
    lastConn = conn;
    lastPaused = isPaused;
    lastMode = mode;
    lastHold = holdOn;
    drawState(mode, conn, isPaused);
  }

  if (volume != lastVol) {
    lastVol = volume;
    drawVolume(volume);
  }

  // 電池: 残量の%(と色の段階)が変わったときだけ
  int bat = !batteryPresent() ? -1 : batPct * 4 + (batMv < BAT_WARN_MV ? 1 : 0);
  if (bat >= 0 && clLook() && setBatV == BV_MV) bat += (int)(batMv / 10) * 1024;   // step65: 電圧は 10mV 変わったら描き直す
  if (chgTest >= 0) bat = chgTestPct * 4 + 2;
  if (bat >= 0) bat += chgState() << 28;   // step139: 充電の様子が変わったら描き直す(step134: USB の抜き差し)
  if (bat != lastBat) {
    lastBat = bat;
    drawBattery();
  }

  // 経過時間と進行バーは秒が変わったときだけ描き直す
  uint32_t sec = playedBytes / BYTES_PER_SEC;
  static uint32_t lastAb = 0;          // step171
  if (abVer != lastAb) { lastAb = abVer; lastSec = UINT32_MAX; }
  if (sec != lastSec && pos >= 0) {
    lastSec = sec;
    if (small) drawTimeSmall(sec, totalPcm / BYTES_PER_SEC);   // step32・33: 歌詞・スペクトラム・波形の間は小さく
    else drawTime(sec, totalPcm / BYTES_PER_SEC);
    drawBar(playedBytes, totalPcm);
  }
  // step32: 歌詞は、出す行が変わったときだけ描き直す(SRT は消す時間を過ぎたときも)
  if (lyNow && pos >= 0) {
    bool blank;
    uint32_t ms = (uint32_t)((uint64_t)playedBytes * 1000 / BYTES_PER_SEC);
    int i = ly::find(lyLines, lyCount, lyText, ms, blank);
    int key = i * 2 + (blank ? 1 : 0);
    if (key != lastLyKey || lyVer != lastLyVer) {
      lastLyKey = key;
      lastLyVer = lyVer;
      drawLyrics(i, blank);
    }
  }
  // step58: アルバムアート(絵が変わったときだけ描く)
  if (am == DM_ART && pos >= 0 && artSpr && artVer != lastArtVer) {   // step59: am == DM_ART なら小さい絵ができている
    lastArtVer = artVer;
    artSpr->pushSprite(&lcd, (240 - artSprSize) / 2, 116 + (lyAreaH() - artSprSize) / 2);
  }
  updateClScroll(isPaused);            // step65: 長い曲名・アーティストを流す
  if (am == DM_CASS) { casReels(isPaused); casScroll(isPaused); }   // step167
  if (am == DM_REC) { recSpin(isPaused); casScroll(isPaused); }     // step172
  else if (recBg) recFree();
  // step33: スペクトラム・波形(描く時が来たら)
  updateViz(am, isPaused);
  // step24: 一番下の段はファンクションキーにしたので、buf・underrun は 2秒ごとのシリアルだけで見る(drawInfo は呼ばない)
  (void)lastInfo;
}

// 一覧画面の更新: 曲が変わったら、再生中の印を付け直す
void updateListScreen() {
  loopDid |= LD_LIST;                  // step114
  // BT機器: 見つかった機器・つながり方が変わったら描き直す(見つからなくなった機器を外すため、5秒ごとにも)
  static uint32_t lastBtVer = 0, lastBtAt = 0;
  static int lastBtSt = -1, lastBtKind = -1;
  int st = btState();
  if (listKind == L_BTDEV) {
    uint32_t ver = btVersion;
    if (lastBtKind != L_BTDEV || ver != lastBtVer || st != lastBtSt || millis() - lastBtAt > 5000) {
      lastBtVer = ver;
      lastBtSt = st;
      lastBtAt = millis();
      refreshBtRows();
      int n = listCount();
      listCursor = constrain(listCursor, 0, max(n - 1, 0));
      listTop = constrain(listTop, 0, max(n - ROWS, 0));
      if (listCursor < listTop) listTop = listCursor;
      if (listCursor >= listTop + ROWS) listTop = listCursor - ROWS + 1;
      drawListRows();
    }
  } else if (listKind == L_MENU && st != lastBtSt) {
    lastBtSt = st;
    drawListRow(MENU_BT);
  }
  lastBtKind = listKind;

  // step23: 情報の画面。曲を少しずつ数え(1回 15ms まで)、変わる行を描き直す
  if (listKind == L_INFO) {
    static uint32_t lastInfoAt = 0, lastSongAt = 0;
    bool done = stepSongCount(15);
    uint32_t now = millis();
    if (done || (songCounting && now - lastSongAt > 300)) {
      lastSongAt = now;
      drawInfoIfShown(INFO_SONGS);     // step89: 行の番号ではなく INFO_xxx で(ページに無ければ描かない)
    }
    if (now - lastInfoAt > 1000) {
      lastInfoAt = now;
      drawInfoIfShown(INFO_CLOCK);     // step135
      drawInfoIfShown(INFO_BAT);
      drawInfoIfShown(INFO_RAM);
      drawInfoIfShown(INFO_PSRAM);
      drawInfoIfShown(INFO_BTCONN);
    }
    if (fwArmedAt && !fwArmed()) {     // step50: 5秒たったら「もう一度 決定」を戻す
      fwArmedAt = 0;
      drawInfoIfShown(INFO_FWUP);
    }
    if (sdfArmedAt && !sdfArmed()) {   // step62: 5秒たつか、カーソルを動かしたら戻す
      sdfArmedAt = 0;
      drawInfoIfShown(INFO_SDFMT);
    }
    if (rstArmedAt && !rstArmed()) {   // step144: 同じく
      rstArmedAt = 0;
      drawInfoIfShown(INFO_RESET);
    }
  } else {
    fwArmedAt = 0;
    sdfArmedAt = 0;
    rstArmedAt = 0;
  }

  static int lastIdx = -2;
  int idx = curIdx;
  if (idx == lastIdx) return;
  lastIdx = idx;
  if (listKind == L_QUEUE || listKind == L_BROWSE || listKind == L_PLVIEW) drawListRows();
}

// ---------------- step49: 大きな一覧の試験(シリアル) ----------------
// SD の BIG_DIR に、0.1秒の無音の WAV を n 個作る(名前は「曲 0001 試験.wav」。日本語を混ぜて名前を長めに)。
// すでにある番号は作らない。BIG_DIR の外には何も書かない
const char* BIG_DIR = "/BigTest";
void bigMake(int n) {
  if (n < 1 || n > MAX_ENTRIES + 100) { Serial.printf("[シリアル] bigmake は 1〜%d\n", MAX_ENTRIES + 100); return; }
  if (!SD.exists(BIG_DIR) && !SD.mkdir(BIG_DIR)) { Serial.println("[シリアル] bigmake: フォルダを作れません"); return; }
  const uint32_t frames = 4410, data = frames * 4;
  uint8_t h[44];
  auto le32 = [&](int o, uint32_t v) { h[o] = v; h[o + 1] = v >> 8; h[o + 2] = v >> 16; h[o + 3] = v >> 24; };
  memcpy(h, "RIFF", 4); le32(4, 36 + data); memcpy(h + 8, "WAVEfmt ", 8); le32(16, 16);
  h[20] = 1; h[21] = 0; h[22] = 2; h[23] = 0; le32(24, 44100); le32(28, 44100 * 4); h[32] = 4; h[33] = 0; h[34] = 16; h[35] = 0;
  memcpy(h + 36, "data", 4); le32(40, data);
  const uint32_t ZB = 1024;
  uint8_t* zero = (uint8_t*)heap_caps_calloc(ZB, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);   // 内蔵 RAM を使わないよう PSRAM に
  if (!zero) { Serial.println("[シリアル] bigmake: メモリが取れません"); return; }
  uint32_t t0 = millis();
  int made = 0;
  char path[64];
  for (int i = 1; i <= n; i++) {
    snprintf(path, sizeof(path), "%s/曲 %04d 試験.wav", BIG_DIR, i);
    if (SD.exists(path)) continue;
    File f = SD.open(path, FILE_WRITE);
    if (!f) { Serial.printf("[シリアル] bigmake: %s を作れません\n", path); break; }
    f.write(h, 44);
    for (uint32_t k = 0; k < data; k += ZB) f.write(zero, min(ZB, data - k));
    f.close();
    made++;
    if (made % 100 == 0) Serial.printf("[シリアル] bigmake: %d 個 (%lu秒)\n", made, (unsigned long)((millis() - t0) / 1000));
  }
  heap_caps_free(zero);
  Serial.printf("[シリアル] bigmake: %d 個作りました(%lu ms)\n", made, (unsigned long)(millis() - t0));
}

// BIG_DIR の中で bigmake が作った名前のファイルだけを消し、空になったらフォルダも消す
void bigDel() {
  File dir = SD.open(BIG_DIR);
  if (!dir || !dir.isDirectory()) { Serial.println("[シリアル] bigdel: フォルダがありません"); return; }
  int del = 0;
  uint32_t t0 = millis();
  // フォルダを開いたまま消すと次の名前が飛ぶことがあるので、先に名前を全部集めて(PSRAM)、閉じてから消す
  NameList names;
  while (true) {
    bool isDir = false;
    String p = dir.getNextFileName(&isDir);
    if (p.length() == 0) break;
    const char* base = p.c_str() + p.lastIndexOf('/') + 1;
    if (isDir || strncmp(base, "曲 ", strlen("曲 ")) != 0 || !strstr(base, " 試験.wav")) continue;
    names.add(K_AUDIO, p.c_str());
  }
  dir.close();
  for (int i = 0; i < names.size(); i++) {
    if (SD.remove(names.name(i))) del++;
  }
  names.release();
  bool rm = SD.rmdir(BIG_DIR);
  Serial.printf("[シリアル] bigdel: %d 個消しました%s(%lu ms)\n", del, rm ? "、フォルダも消しました" : "", (unsigned long)(millis() - t0));
}

// フォルダの一覧を読んで、数・時間・メモリ・並び順を出す。play なら再生キューにして最後の曲から鳴らす
void bigTest(const char* path, bool play) {
  size_t ps0 = heap_caps_get_free_size(MALLOC_CAP_SPIRAM), in0 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  size_t lim = listByteLimit();
  uint32_t t0 = millis();
  NameList list;
  const char* dirs[] = { path };
  bool cut = collectEntries(dirs, 1, (1 << K_DIR) | (1 << K_LIST) | (1 << K_AUDIO), false, list);
  uint32_t ms = millis() - t0;
  size_t ps1 = heap_caps_get_free_size(MALLOC_CAP_SPIRAM), in1 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  bool sorted = true;
  for (int i = 1; i < list.size(); i++) {
    if (list.kind(i - 1) > list.kind(i) || (list.kind(i - 1) == list.kind(i) && strcasecmp(list.name(i - 1), list.name(i)) > 0)) { sorted = false; break; }
  }
  Serial.printf("[シリアル] bigtest %s: %d 項目%s %lu ms 名前 %u バイト(上限 %u) 並び %s\n", path, list.size(), cut ? "(一部)" : "",
                (unsigned long)ms, (unsigned)list.pool.size(), (unsigned)lim, sorted ? "合っている" : "違う");
  Serial.printf("[シリアル] bigtest: PSRAM の空き %u → %uKB(%d KB 使った)、内蔵RAM の空き %u → %u(%d 使った)\n",
                (unsigned)(ps0 / 1024), (unsigned)(ps1 / 1024), (int)((int)ps0 - (int)ps1) / 1024, (unsigned)in0, (unsigned)in1, (int)in0 - (int)in1);
  if (list.size() > 0) Serial.printf("[シリアル] bigtest: 最初 [%s] 最後 [%s]\n", list.name(0), list.name(list.size() - 1));
  if (!play) return;
  int last = -1;
  for (int i = list.size() - 1; i >= 0; i--) if (list.kind(i) == K_AUDIO) { last = i; break; }
  if (last < 0) { Serial.println("[シリアル] bigtest: 曲がありません"); return; }
  String base = String(path);
  if (!base.endsWith("/")) base += "/";
  srcKind = SRC_FOLDER;
  srcPath = base;
  setQueue(list, base, last);
  Serial.printf("[シリアル] bigtest: 最後の曲(%d 番目)から鳴らします  内蔵RAM の空き %u\n", last + 1, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

// ---------------- step50: SD からの更新 ----------------

// SD の update.bin の大きさ(無ければ -1)
int32_t fwFileSize() {
  File f = SD.open(FW_FILE);
  if (!f) return -1;
  int32_t sz = f.isDirectory() ? -1 : (int32_t)f.size();
  f.close();
  return sz;
}

// 情報の「SD から更新」で 1回目の決定を押して、まだ 5秒たっていないか(カーソルを動かしたら取り消し)
bool fwArmed() {
  return fwArmedAt && millis() - fwArmedAt < FW_ARM_MS && screen == SCR_LIST && listKind == L_INFO && infoRowId(listCursor) == INFO_FWUP;   // step89: 行 → INFO_xxx
}

// 今のプログラムの場所・次に書く場所・フラッシュの実物の大きさをシリアルに出す
void fwPrintInfo() {
  const esp_partition_t* run  = esp_ota_get_running_partition();
  const esp_partition_t* next = esp_ota_get_next_update_partition(NULL);
  uint32_t phys = 0;
  esp_flash_get_physical_size(NULL, &phys);
  Serial.printf("[更新] 今のプログラム: %s(0x%06lx、%luKB)  次に書く場所: %s  フラッシュ: 実物 %luKB / 設定 %luKB\n",
                run ? run->label : "?", run ? (unsigned long)run->address : 0UL, run ? (unsigned long)(run->size / 1024) : 0UL,
                next ? next->label : "なし(区切り方が古い)", (unsigned long)(phys / 1024), (unsigned long)(ESP.getFlashChipSize() / 1024));
  int32_t sz = fwFileSize();
  if (sz < 0) Serial.printf("[更新] SD に %s はありません\n", FW_FILE);
  else Serial.printf("[更新] SD に %s があります(%ld バイト)\n", FW_FILE, (long)sz);
}

// 更新の画面(2行と、bar なら進み具合の枠)
void fwScreen(const char* l1, const char* l2, bool bar) {
  lcd.setBrightness(blNormal());
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(l1, 120, 86);
  lcd.drawString(l2, 120, 112);
  if (bar) lcd.drawRect(20, 136, 200, 14, COL_TEXT);
}

void fwBar(int pct) {
  lcd.fillRect(22, 138, 196 * pct / 100, 10, COL_ACC);
  char b[8];
  snprintf(b, sizeof(b), "%d%%", pct);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.fillRect(90, 156, 60, 20, COL_BG);
  lcd.drawString(b, 120, 166);
}

// SD のプログラムのファイル(path)を、今使っていない方のプログラムの場所に書き、次からそちらで起きるようにして再起動する。
// 書いている途中で止まっても、今のプログラムは消えていないので、前のまま起きる。
// step52: tool なら Wi-Fi ツール(wifitool.bin)。その場所にもう同じものが入っていれば書かずに切り替える。書いた後も名前は変えない
void fwWrite(const char* path, const char* from, bool tool) {
  fwArmedAt = 0;
  const char* name = path[0] == '/' ? path + 1 : path;
  String why;
  const esp_partition_t* part = esp_ota_get_next_update_partition(NULL);
  if (!part) why = "区切り方が古いので更新できません";
  else if (batteryPresent() && !usbPowered() && batPct < FW_MIN_BAT) why = tool ? "電池が少ないので入りません" : "電池が少ないので更新しません";   // step134: USB なら気にしない
  if (tool && !SD.exists(path) && SD.exists(WIFI_TOOL_OLD)) SD.rename(WIFI_TOOL_OLD, path);   // step159: 入れ替えの途中で切れていたら戻す
  File f;
  size_t size = 0;
  esp_app_desc_t desc;
  memset(&desc, 0, sizeof(desc));
  if (!why.length()) {
    f = SD.open(path);
    if (!f || f.isDirectory()) why = String("SD に ") + name + " がありません";
    else size = f.size();
  }
  if (!why.length() && (size < 1024 || size > part->size)) why = String(name) + " の大きさが合いません";
  if (!why.length()) {
    // 頭を見る: 0xE9(プログラムの印)と、32バイト目のプログラムの説明(esp_app_desc_t)の印。
    // ブートローダー・merged.bin・ほかのファイルを弾く
    uint8_t head[32 + sizeof(esp_app_desc_t)];
    if (f.read(head, sizeof(head)) != (int)sizeof(head) || head[0] != 0xE9) why = String(name) + " がプログラムではありません";
    else {
      memcpy(&desc, head + 32, sizeof(desc));
      if (desc.magic_word != ESP_APP_DESC_MAGIC_WORD) why = String(name) + " がプログラムではありません";
    }
    f.seek(0);
  }
  if (why.length()) {
    if (f) f.close();
    Serial.printf("[更新] やめました: %s\n", why.c_str());
    showToast(why.c_str());
    if (screen == SCR_LIST) drawListAll();
    else { drawStaticParts(); playerDirty = true; }
    return;
  }
  Serial.printf("[更新] %s から: %s %u バイト → %s(0x%06lx)。今は %s\n", from, path, (unsigned)size,
                part->label, (unsigned long)part->address, esp_ota_get_running_partition()->label);
  Serial.printf("[更新] %s の中: %s / %s %s / IDF %s\n", name, desc.project_name, desc.date, desc.time, desc.idf_ver);

  // 止めてから書く(続きの場所と設定を先に保存しておく)
  paused = true;
  saveResume();
  saveSettings();
  blogNote(tool ? "Wi-Fi モードへ" : "ソフトの更新");   // step85
  btLogTick(true);                     // step168
  setLeds(0);
  readerStop = true;
  uint32_t t0 = millis();
  while (readerHandle && !readerStopped && millis() - t0 < 2000) delay(10);

  // step52: Wi-Fi ツールがもうその場所に入っている(中身の印 app_elf_sha256 が同じ)なら、書かずに切り替える
  if (tool) {
    esp_app_desc_t cur;
    if (esp_ota_get_partition_description(part, &cur) == ESP_OK && memcmp(cur.app_elf_sha256, desc.app_elf_sha256, sizeof(cur.app_elf_sha256)) == 0) {
      esp_err_t e = esp_ota_set_boot_partition(part);   // 中身が壊れていれば断られる(そのときは書き直す)
      if (e == ESP_OK) {
        f.close();
        Serial.printf("[Wi-Fi] %s にもう同じ Wi-Fi ツールがあるので、書かずに切り替えます。再起動します\n", part->label);
        fwScreen("Wi-Fi モードに入ります", "再起動します", false);
        SD.end();
        delay(800);
        ESP.restart();
      }
      Serial.printf("[Wi-Fi] 切り替えられません(%s)。書き直します\n", esp_err_to_name(e));
    }
  }

  if (tool) fwScreen("Wi-Fi モードに入ります", "電源を切らないで", true);
  else fwScreen("更新しています", "電源を切らないで", true);
  t0 = millis();
  bool ok = Update.begin(size, U_FLASH);
  uint8_t* buf = (uint8_t*)malloc(4096);
  if (!buf) ok = false;
  size_t done = 0;
  int lastPct = -1;
  while (ok && done < size) {
    size_t want = size - done < 4096 ? size - done : 4096;
    int n = f.read(buf, want);
    if (n <= 0) { ok = false; break; }
    if (Update.write(buf, n) != (size_t)n) { ok = false; break; }
    done += n;
    int pct = (int)((uint64_t)done * 100 / size);
    if (pct != lastPct) {
      lastPct = pct;
      fwBar(pct);
      if (pct % 10 == 0) Serial.printf("[更新] %d%%(%lu ms)\n", pct, (unsigned long)(millis() - t0));
    }
    delay(1);                          // ほかのタスク(BT など)にも回す
  }
  if (buf) free(buf);
  f.close();
  if (ok) ok = Update.end();           // 中身を確かめ、次からこちらで起きるようにする
  else Update.abort();

  if (ok && tool) {
    Serial.printf("[Wi-Fi] Wi-Fi ツールを書きました(%u バイト、%lu ms)。再起動します\n", (unsigned)size, (unsigned long)(millis() - t0));
    fwScreen("Wi-Fi モードに入ります", "再起動します", false);
  } else if (ok) {
    SD.remove(FW_DONE);
    bool rn = SD.rename(FW_FILE, FW_DONE);
    Serial.printf("[更新] 書き終わりました(%u バイト、%lu ms)。%s → %s。再起動します\n", (unsigned)size,
                  (unsigned long)(millis() - t0), FW_FILE, rn ? FW_DONE : "(名前を変えられませんでした)");
    fwScreen("更新しました", "再起動します", false);
  } else {
    Serial.printf("[更新] 失敗しました: %s(%u / %u バイト)。前のプログラムのまま再起動します\n",
                  Update.errorString(), (unsigned)done, (unsigned)size);
    fwScreen(tool ? "Wi-Fi ツールを書けませんでした" : "更新できませんでした", Update.errorString(), false);
  }
  SD.end();
  delay(ok ? 1500 : 4000);
  ESP.restart();
}

// SD の update.bin で更新する(step50)
void fwUpdate(const char* from) { fwWrite(FW_FILE, from, false); }

// ---------------- step52: Wi-Fi モード(別のプログラム) ----------------
// 設定の「Wi-Fi モード」・シリアルの wifi から。SD の wifitool.bin を使っていない方の場所に入れて、そちらで起きる。
// Wi-Fi ツールは終わるときに、起きる場所をこちらに戻して再起動する。できなければ知らせて戻る
void wifiEnter(const char* from) {
  Serial.printf("[Wi-Fi] Wi-Fi モードに入ります(%s から)\n", from);
  fwWrite(WIFI_TOOL_FILE, from, true);
}

// ---------------- step62: SD カードの初期化 ----------------
// 消す処理は setup の中(再生・BT・読み込みタスクを始める前)でだけ動く。ボタンの操作が無いと消さない
bool sdfArmed() {
  return sdfArmedAt && millis() - sdfArmedAt < FW_ARM_MS && screen == SCR_LIST && listKind == L_INFO && infoRowId(listCursor) == INFO_SDFMT;   // step89
}

// 再生を止めて保存し、次の起動で確認の画面を出す
void sdfRequest(const char* from) {
  Serial.printf("[SD初期化] 確認の画面へ(%s から)。まだ消していません\n", from);
  sdfArmedAt = 0;
  paused = true;
  saveResume();
  saveSettings();
  setLeds(0);
  readerStop = true;
  uint32_t t0 = millis();
  while (readerHandle && !readerStopped && millis() - t0 < 2000) delay(10);
  Preferences p;
  if (!p.begin("fw", false)) { showToast("設定を保存できません"); drawListAll(); return; }
  p.putUChar("sdfmt", 1);
  p.end();
  fwScreen("SD カードの初期化", "再起動します", false);
  SD.end();
  delay(800);
  ESP.restart();
}

// 頼まれていれば true。何があっても繰り返さないよう、読んだらすぐ消す
bool sdfTakeRequest() {
  Preferences p;
  if (!p.begin("fw", false)) return false;
  bool on = p.getUChar("sdfmt", 0) != 0;
  if (on) p.remove("sdfmt");
  p.end();
  return on;
}

const char* sdfKindName(int k) {
  switch (k) {
    case sdf::K_FAT:   return "FAT";
    case sdf::K_EXFAT: return "exFAT";
    case sdf::K_NTFS:  return "NTFS";
    default:           return "不明な形式";
  }
}

void sdfDraw(const char* title, const char* l1, const char* l2, const char* l3, const char* l4) {
  lcd.setBrightness(blNormal());
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_ACC, COL_BG);
  lcd.drawString(title, 120, 36);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(l1, 120, 76);
  lcd.setTextColor(COL_ERR, COL_BG);
  lcd.drawString(l2, 120, 104);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(l3, 120, 172);
  lcd.drawString(l4, 120, 198);
}

// 1 = 決定、0 = やめる(戻る・放置)。holdMs > 0 なら決定を押し続ける。電源の長押しはそのまま切る
int sdfWait(uint32_t holdMs) {
  uint32_t t0 = millis(), okAt = 0, pwAt = 0;
  bool okFree = false, pwFree = false, backFree = false;
  // step138: 戻る・メニューの入れ替え。起動の途中(設定を読む前)にも来るので NVS から読む
  bool swapMB = setBswp != 0;
  {
    Preferences p;
    if (p.begin("settings", true)) { swapMB = p.getUChar("bswp", 0) == 1; p.end(); }
  }
  for (;;) {
    uint32_t now = millis();
    expanderRead();
    bool ok   = digitalRead(BTN_MENU) == LOW;
    bool back = (expIn & (1u << EXP_BACK)) == 0;
    if (swapMB) { bool t = ok; ok = back; back = t; }    // step138: 戻る・メニューの入れ替え
    bool pw   = digitalRead(POWER_BTN) == HIGH;
    if (!ok) okFree = true;            // 前の画面から押したままの決定は数えない
    if (!back) backFree = true;
    if (!pw) { pwFree = true; pwAt = 0; }
    if (back && backFree) return 0;
    if (now - t0 >= SDF_WAIT_MS) return 0;
    while (Serial.available()) {       // シリアルからはやめることだけできる
      static char b[8];
      static uint8_t n = 0;
      char c = Serial.read();
      if (c == '\n' || c == '\r') {
        b[n] = 0;
        bool stop = strcmp(b, "back") == 0;
        n = 0;
        if (stop) return 0;
      } else if (n < sizeof(b) - 1) b[n++] = c;
    }
    if (pw && pwFree) {
      if (!pwAt) pwAt = now;
      else if (now - pwAt >= POWER_OFF_MS) {
        lcd.setBrightness(0);
        digitalWrite(POWER_HOLD, LOW);
        delay(5000);
        goDeepSleep();
      }
    }
    if (ok && okFree) {
      if (!okAt) okAt = now;
      uint32_t held = now - okAt;
      if (holdMs == 0 && held >= DEBOUNCE_MS) return 1;
      if (holdMs > 0) {
        lcd.fillRect(22, 138, 196 * min(held, holdMs) / holdMs, 10, COL_ERR);
        if (held >= holdMs) return 1;
      }
    } else if (okAt) {
      okAt = 0;
      if (holdMs > 0) lcd.fillRect(22, 138, 196, 10, COL_BG);
    }
    delay(15);
  }
}

// 初期化の間、経過の秒数を出す(進み具合は FatFs から分からない)
void sdfTick(void*) {
  uint32_t t0 = millis();
  int last = -1;
  while (sdfBusy) {
    int sec = (millis() - t0) / 1000;
    if (sec != last) {
      last = sec;
      char b[24];
      snprintf(b, sizeof(b), "%d 秒", sec);
      lcd.setFont(&fonts::lgfxJapanGothic_16);
      lcd.setTextDatum(middle_center);
      lcd.setTextColor(COL_TEXT, COL_BG);
      lcd.fillRect(60, 130, 120, 24, COL_BG);
      lcd.drawString(b, 120, 142);
    }
    delay(100);
  }
  sdfTickEnd = true;
  vTaskDelete(NULL);
}

// 確認して初期化する。やめたときは戻る。終わったら再起動する
void sdfRun(bool asked) {
  sdf::Info info;
  sdf::probe(SD_CS, SPI, SD_SPI_HZ, info);
  Serial.printf("[SD初期化] 形式 %s、%lu セクタ\n", sdfKindName(info.kind), (unsigned long)info.sectors);
  if (info.kind == sdf::K_NONE || info.kind == sdf::K_READERR) {
    if (asked) {
      sdfDraw("SD カードの初期化", info.kind == sdf::K_NONE ? "カードが見つかりません" : "カードを読めません", "何も消していません", "", "");
      delay(3000);
    }
    return;
  }
  if (!asked && info.kind == sdf::K_FAT) return;   // FAT が一時的に読めないだけなら、消す案内はしない
  String size = bytesText((uint64_t)info.sectors * 512);
  String l1 = String(sdfKindName(info.kind)) + "  " + size;
  if (batMv >= BAT_NONE_MV && batMv < SDF_MIN_MV && !usbPowered()) {   // step134: USB なら気にしない
    sdfDraw("SD カードの初期化", l1.c_str(), "電池が少ないので始めません", "充電してから", "やり直してください");
    delay(4000);
    return;
  }
  sdfDraw(asked ? "SD カードの初期化" : "このカードは読めません", l1.c_str(), "FAT32 にすると全部消えます", "決定: 次へ", "戻る: やめる");
  if (sdfWait(0) != 1) { Serial.println("[SD初期化] やめました(1回目)"); return; }
  sdfDraw("本当に消しますか?", l1.c_str(), "元に戻せません", "決定を 3秒 長押しで初期化", "戻る: やめる");
  lcd.drawRect(20, 136, 200, 14, COL_ERR);
  if (sdfWait(SDF_HOLD_MS) != 1) { Serial.println("[SD初期化] やめました(2回目)"); return; }

  sdfDraw("初期化しています", "電源を切らないで", "", "大きいカードは", "1分ほどかかります");
  Serial.println("[SD初期化] 始めます");
  sdfBusy = true;
  sdfTickEnd = false;
  if (xTaskCreatePinnedToCore(sdfTick, "sdfTick", 4096, NULL, 1, NULL, 0) != pdPASS) sdfTickEnd = true;
  uint32_t t0 = millis();
  int r = sdf::format(SD_CS, SPI, SD_SPI_HZ, info.sectors);
  sdfBusy = false;
  while (!sdfTickEnd) delay(10);
  Serial.printf("[SD初期化] 結果 %d(%lu ms)\n", r, (unsigned long)(millis() - t0));
  bool ok = r == 0 && SD.begin(SD_CS, SPI, SD_SPI_HZ, "/sd", SD_MAX_FILES);
  if (ok) ok = SD.mkdir("/.player");
  SD.end();
  if (!ok) {
    char b[32];
    snprintf(b, sizeof(b), "エラー %d", r);
    sdfDraw("初期化できませんでした", b, "カードを確かめてください", "", "");
    delay(6000);
    ESP.restart();
  }
  // 前の曲はもう無いので、続きの場所だけ消す(音量などの設定は残す)
  {
    Preferences p;
    if (p.begin("resume", false)) {
      p.remove("src");
      p.remove("track");
      p.remove("pos");
      p.end();
    }
  }
  sdfDraw("初期化しました", "FAT32", "", "パソコンで曲を入れてください", "Wi-Fi 用に wifitool.bin も");
  sdfWait(0);
  ESP.restart();
}

// 起動で SD が読めなかったとき、理由を分けて出す
void sdfBootFail() {
  sdf::Info info;
  sdf::probe(SD_CS, SPI, SD_SPI_HZ, info);
  if (info.kind == sdf::K_NONE) fatal("SDカードが見つかりません(入れ直してください)");
  if (info.kind == sdf::K_EXFAT || info.kind == sdf::K_NTFS || info.kind == sdf::K_OTHER) {
    sdfRun(false);
    lcd.fillScreen(COL_BG);
    fatal("このカードの形式は読めません(FAT32 にしてください)");
  }
  fatal("SDカードの初期化に失敗(配線・5V給電・FAT32を確認)");
}

// ---------------- step144: 最初の状態に戻す ----------------
// 消す処理は setup の中(BT・読み込みタスクを始める前)でだけ動く。ボタンの操作が無いと消さない
const char* const RST_SPACES[] = { "settings", "resume", "btdev", "wifi", "bt_config.conf", "connected_bda", "rx" };   // step154: "rx"

bool rstArmed() {
  return rstArmedAt && millis() - rstArmedAt < FW_ARM_MS && screen == SCR_LIST && listKind == L_INFO && infoRowId(listCursor) == INFO_RESET;
}

// 再生を止めて、次の起動で確認の画面を出す(続きからなどは消すので保存しない)
void rstRequest(const char* from) {
  Serial.printf("[戻す] 確認の画面へ(%s から)。まだ消していません\n", from);
  rstArmedAt = 0;
  paused = true;
  setLeds(0);
  readerStop = true;
  uint32_t t0 = millis();
  while (readerHandle && !readerStopped && millis() - t0 < 2000) delay(10);
  Preferences p;
  if (!p.begin("fw", false)) { showToast("設定を保存できません"); drawListAll(); return; }
  p.putUChar("reset", 1);
  p.end();
  fwScreen("最初の状態に戻す", "再起動します", false);
  SD.end();
  delay(800);
  ESP.restart();
}

// 頼まれていれば true。何があっても繰り返さないよう、読んだらすぐ消す
bool rstTakeRequest() {
  Preferences p;
  if (!p.begin("fw", false)) return false;
  bool on = p.getUChar("reset", 0) != 0;
  if (on) p.remove("reset");
  p.end();
  return on;
}

// 確認して消す。やめたときは戻る(普段どおり起動する)。消したら再起動する
void rstRun() {
  sdfDraw("最初の状態に戻す", "設定・イヤホン・Wi-Fi・", "アラームを消します", "決定: 次へ", "戻る: やめる");
  if (sdfWait(0) != 1) { Serial.println("[戻す] やめました(1回目)"); return; }
  sdfDraw("本当に消しますか?", "曲(SD カード)は消えません", "元に戻せません", "決定を 3秒 長押しで消す", "戻る: やめる");
  lcd.drawRect(20, 136, 200, 14, COL_ERR);
  if (sdfWait(SDF_HOLD_MS) != 1) { Serial.println("[戻す] やめました(2回目)"); return; }
  int bad = 0;
  for (const char* ns : RST_SPACES) {
    nvs_handle_t h;
    esp_err_t e = nvs_open(ns, NVS_READWRITE, &h);
    if (e == ESP_ERR_NVS_NOT_FOUND) { Serial.printf("[戻す] %s: もともと無い\n", ns); continue; }
    if (e != ESP_OK) { Serial.printf("[戻す] %s: 開けない(%s)\n", ns, esp_err_to_name(e)); bad++; continue; }
    e = nvs_erase_all(h);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    Serial.printf("[戻す] %s: %s\n", ns, e == ESP_OK ? "消した" : esp_err_to_name(e));
    if (e != ESP_OK) bad++;
  }
  if (bad) sdfDraw("消せない所がありました", "もう一度ためしてください", "", "", "決定で再起動");
  else sdfDraw("最初の状態に戻しました", "液晶の大きさと時計は", "そのままです", "イヤホンは", "つなぎ直してください");
  sdfWait(0);
  SD.end();
  ESP.restart();
}

// ---------------- step166: カセットモード(loop) ----------------
int8_t   casHeld = 0;                  // 押し続けている向き(離すまで。曲の終わりまで行っても、離すまで次は始めない)
const Button* casBtn = nullptr;
uint32_t casCmdUntil = 0;              // シリアルの cas rew / ff の終わる時刻(0 = なし)

void casStart(int dir) {
  casWind = dir;
  fkNotice(dir < 0 ? "巻き戻し" : "早送り");
}
// loop から毎回。l・r = 左・右の長押しが来た(再生画面・画面いっぱいの絵のときだけ)
void casTick(bool l, bool r) {
  if (casHeld != 0) {
    bool keep = casBtn && casBtn->pressed && screen == SCR_PLAYER && !holdOn && windOn();
    if (!keep) { casHeld = 0; casBtn = nullptr; casWind = 0; }
  } else if (casCmdUntil) {
    if ((int32_t)(millis() - casCmdUntil) >= 0) { casCmdUntil = 0; casWind = 0; }
  } else if ((l || r) && l != r && windOn() && !noPlayable) {
    // 十字キー「今まで通り」では上 = 前、下 = 次
    casBtn = l ? (btnPrev.pressed ? &btnPrev : btnUp.pressed ? &btnUp : nullptr) : (btnNext.pressed ? &btnNext : btnDown.pressed ? &btnDown : nullptr);
    if (!casBtn) { Serial.println("[シリアル] 長押しは離すのが分からないので、cas rew 秒 / cas ff 秒 を使ってください"); return; }
    casHeld = l ? -1 : 1;
    casStart(casHeld);
  }
}
void casCmd(const char* a, const char* b) {
  if (a && (strcmp(a, "on") == 0 || strcmp(a, "off") == 0)) {
    setCas = a[1] == 'n';
    modeExcl(false);                   // step172
    setDirty = true;
    saveSettings();
  } else if (a && b && (strcmp(a, "view") == 0 || strcmp(a, "wow") == 0 || strcmp(a, "hiss") == 0)) {   // step167
    if (a[0] == 'v') setCasV = b[1] == 'n';
    else (a[0] == 'w' ? setCasF : setCasH) = constrain(atoi(b), 0, 2);
    setDirty = true;
    saveSettings();
  } else if (a && (strcmp(a, "rew") == 0 || strcmp(a, "ff") == 0)) {
    int s = constrain(b ? atoi(b) : 3, 1, 60);
    casCmdUntil = (millis() + s * 1000) | 1;
    casStart(a[0] == 'r' ? -1 : 1);
    return;
  }
  Serial.printf("[シリアル] カセット=%s 始め・止め=%s 巻き戻し・早送り=%s  今の速さ %.2f 最中=%d 位置 %.1f秒  切れ端 %lu(用意 平均 %lums 最大 %lums、くり返し %lu、鳴らす速さ %.2f倍)\n",
                CAS_NAMES[setCas], CAS_NAMES[setCasG], CAS_NAMES[setCasW], casG.rate / (float)cas::ONE, (int)casActive, playedBytes / (float)BYTES_PER_SEC,
                (unsigned long)casPieces, (unsigned long)(casPieces ? casCostSum / casPieces : 0), (unsigned long)casCostMax, (unsigned long)casRepeats, casNextStep / 65536.0f);
  Serial.printf("[シリアル] カセットの画面=%s ゆれ=%s サー音=%s  リール %lu枚 平均 %.1fms 太さ %d/%d\n", CAS_NAMES[setCasV], CASF_NAMES[setCasF], CASH_NAMES[setCasH],
                (unsigned long)casReelN, casReelN ? casReelUs / 1000.0f / casReelN : 0.0f, casShownR[0], casShownR[1]);
  casReelUs = casReelN = 0;
}

// step172: rec [on|off] / rec view|glide|wind on|off / rec wow|pop 0|1|2
void recCmd(const char* a, const char* b) {
  bool set = true;
  if (a && !b && (strcmp(a, "on") == 0 || strcmp(a, "off") == 0)) { setRec = a[1] == 'n'; modeExcl(true); }
  else if (a && b && strcmp(a, "view") == 0) setRecV = b[1] == 'n';
  else if (a && b && strcmp(a, "glide") == 0) setRecG = b[1] == 'n';
  else if (a && b && strcmp(a, "wind") == 0) setRecW = b[1] == 'n';
  else if (a && b && strcmp(a, "wow") == 0) setRecF = constrain(atoi(b), 0, 2);
  else if (a && b && strcmp(a, "pop") == 0) setRecP = constrain(atoi(b), 0, 2);
  else set = false;
  if (set) { setDirty = true; saveSettings(); }
  Serial.printf("[シリアル] レコード=%s 画面=%s 回り始め・止まる=%s 手で回す=%s ゆれ=%s プチプチ=%s  今の速さ %.2f 位置 %.1f秒\n", CAS_NAMES[setRec], CAS_NAMES[setRecV],
                CAS_NAMES[setRecG], CAS_NAMES[setRecW], CASF_NAMES[setRecF], CASH_NAMES[setRecP], casG.rate / (float)cas::ONE, playedBytes / (float)BYTES_PER_SEC);
  Serial.printf("[シリアル] レコードの画面: %lu枚 平均 %.1fms(うち 針が動いた %lu枚)最大 %.1fms 台を描く %.1fms 絵=%s 針 %.0f\n", (unsigned long)recN, recN ? recUs / 1000.0f / recN : 0.0f,
                (unsigned long)recArmN, recMaxUs / 1000.0f, recBgUs / 1000.0f, recLabArt ? "ジャケット" : "なし", recArmR);
  recUs = recN = recArmN = recMaxUs = 0;
}

// ---------------- step168: BT の記録 ----------------
// どのタスクからも btLogf で 1行足す(PSRAM の列にためる)。loop の btLogTick がシリアルに出し、設定「BT の記録」がオンなら SD に書く
const char* const BTLOG_DIR = "/.btlog";
QueueHandle_t btLogQ = nullptr;
String   btLogPath;                    // 今のファイル。空 = まだ作っていない
bool     btLogFail = false;            // ファイルを作れなかった
uint32_t btLogLines = 0;
volatile uint32_t btLogLost = 0;       // あふれて捨てた行

void btLogBegin() {
  static StaticQueue_t qs;
  const int N = 64;
  uint8_t* mem = (uint8_t*)heap_caps_malloc(N * sizeof(BtLine), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (mem) btLogQ = xQueueCreateStatic(N, sizeof(BtLine), mem, &qs);
}

void btLogf(const char* fmt, ...) {
  if (!btLogQ) return;
  BtLine l;
  l.ms = millis();
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(l.s, sizeof(l.s), fmt, ap);
  va_end(ap);
  int n = strlen(l.s);                 // 長すぎて切れたとき、字の途中なら頭まで戻す
  if (n == (int)sizeof(l.s) - 1) {
    while (n > 0 && ((uint8_t)l.s[n - 1] & 0xC0) == 0x80) n--;
    if (n > 0 && ((uint8_t)l.s[n - 1] & 0x80)) n--;
    l.s[n] = 0;
  }
  if (xQueueSend(btLogQ, &l, 0) != pdTRUE) btLogLost = btLogLost + 1;
}

bool btLogOpenNew() {
  if (btLogFail) return false;
  if (!SD.exists(BTLOG_DIR) && !SD.mkdir(BTLOG_DIR)) {
    btLogFail = true;
    Serial.println("BT の記録: フォルダ /.btlog を作れません");
    return false;
  }
  int maxN = 0;
  File d = SD.open(BTLOG_DIR);
  if (d) {
    for (String nm = d.getNextFileName(); nm.length(); nm = d.getNextFileName()) {
      int n = 0;
      if (sscanf(nm.c_str() + nm.lastIndexOf('/') + 1, "bt_%d.txt", &n) == 1 && n > maxN) maxN = n;
    }
    d.close();
  }
  char p[40];
  snprintf(p, sizeof(p), "%s/bt_%04d.txt", BTLOG_DIR, maxN + 1);
  File f = SD.open(p, FILE_WRITE);
  if (!f) {
    btLogFail = true;
    Serial.printf("BT の記録: %s を作れません\n", p);
    return false;
  }
  f.printf("\xEF\xBB\xBF" "BT の記録 %s 番号の決め方=%s\n", SW_VERSION, BTIO_NAMES[setBtIo]);
  f.close();
  btLogPath = p;
  btLogLines = 0;
  Serial.printf("BT の記録: %s に書きます\n", p);
  return true;
}

// loop から毎回。たまっていれば 1秒ごとにまとめて書く。force は電源を切る前など
void btLogTick(bool force) {
  static uint32_t last = 0;
  if (!btLogQ || uxQueueMessagesWaiting(btLogQ) == 0) return;
  if (!force && millis() - last < 1000) return;
  last = millis();
  File f;
  if (setBtL && (btLogPath.length() || btLogOpenNew())) {
    f = SD.open(btLogPath, FILE_APPEND);
    if (!f && !force) return;          // 開けるファイルの数が足りないなど: 次に書く
  }
  BtLine l;
  time_t t0 = time(nullptr);
  uint32_t m0 = millis();
  for (int i = 0; i < 64 && xQueueReceive(btLogQ, &l, 0) == pdTRUE; i++) {
    Serial.printf("[BT] +%lu.%03lus %s\n", (unsigned long)(l.ms / 1000), (unsigned long)(l.ms % 1000), l.s);
    if (!f) continue;
    if (rtcValid) {
      time_t t = t0 - (m0 - l.ms) / 1000;
      struct tm tm;
      gmtime_r(&t, &tm);
      f.printf("%04d/%02d/%02d %02d:%02d:%02d ", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    }
    f.printf("+%lu.%03lu %s\n", (unsigned long)(l.ms / 1000), (unsigned long)(l.ms % 1000), l.s);
    btLogLines++;
  }
  if (f) f.close();
}

// ---------------- step168: 番号の入力・確認(ペアリング) ----------------
// BT のタスク(btPairGap)が prAsk で頼み、loop(prTick・prDraw・prKey)が画面を出して答える
const uint32_t PR_LIMIT_MS = 30000;    // 相手が待つのは 約30秒
const uint32_t PR_CONN_MS  = 15000;    // 番号が合ってから、音の接続を待つ時間
uint8_t           prAddr[ESP_BD_ADDR_LEN];   // prAddr〜prSeq は btMux を取ってからさわる
int               prWant = PR_NONE;
uint32_t          prNum  = 0;          // 相手の番号。PR_PIN では 1 = 16けたが要る
volatile uint32_t prSeq  = 0;          // 頼むたびに増える
volatile int      prRes  = -1;         // 番号の結果(esp_bt_status_t)。-1 = まだ
volatile int      btAuthBad = -1;      // 番号の画面を出さずに失敗したとき
// 以下は loop だけが使う
bool     prOpen = false, prSim = false;
int      prView = PR_NONE;
uint8_t  prTo[ESP_BD_ADDR_LEN];
uint32_t prShown = 0, prAt = 0;
char     prIn[17];                     // 入れている番号
int      prLen = 6, prCur = 0, prPick = 0;
bool     prTyping = false;             // 暗証番号を自分で入れている
String   prName, prWhy;

const char* btStatText(int s) {
  switch (s) {
    case 0:     return "できた";
    case 9: case 0x105: return "番号がちがいます";
    case 11: case 0x10D: case 0x10E: case 0x10F: return "相手に断られました";
    case 0x106: return "相手が忘れています";
    case 0x104: case 0x108: case 0x110: case 0x122: return "返事がありません";
    case 0x113: case 0x114: case 0x115: return "相手が切りました";
    case 0x116: return "本体が切りました";
    case 0x118: return "相手が登録待ちでない";
    default:    return "つながりません";
  }
}

// 分類(Class of Device)。見つけていない機器は 0
uint32_t btCodOf(const uint8_t* addr) {
  uint32_t c = 0;
  portENTER_CRITICAL(&btMux);
  for (int i = 0; i < btScanCount; i++) if (sameAddr(btScan[i].addr, addr)) c = btScanCod[i];
  if (c == 0 && sameAddr(btDiscAddr, addr)) c = btDiscCod;
  portEXIT_CRITICAL(&btMux);
  return c;
}

// オーディオの小さな分類(1 ヘッドセット、2 ハンズフリー、5 スピーカー、6 ヘッドホン、8 カーオーディオ …)。ほかは 0
int btAvMinor(uint32_t cod) {
  if (cod == 0 || esp_bt_gap_get_cod_major_dev(cod) != ESP_BT_COD_MAJOR_DEV_AV) return 0;
  return (cod >> 2) & 0x3F;
}

void prAsk(int kind, const uint8_t* addr, uint32_t num) {
  portENTER_CRITICAL(&btMux);
  memcpy(prAddr, addr, ESP_BD_ADDR_LEN);
  prWant = kind;
  prNum = num;
  prRes = -1;
  prBusy = true;
  prSeq = prSeq + 1;
  portEXIT_CRITICAL(&btMux);
}

// GAP の知らせ(BT のタスク)。ここで答えた・答えるものは true(ライブラリに渡さない)
bool btPairGap(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
  switch (event) {
    case ESP_BT_GAP_KEY_NOTIF_EVT:
      btLogf("番号: 相手に入れてもらう %06lu " BTA_F, (unsigned long)param->key_notif.passkey, BTA(param->key_notif.bda));
      prAsk(PR_SHOW, param->key_notif.bda, param->key_notif.passkey);
      return true;
    case ESP_BT_GAP_KEY_REQ_EVT:
      btLogf("番号: 本体に入れる " BTA_F, BTA(param->key_req.bda));
      prAsk(PR_TYPE, param->key_req.bda, 0);
      return true;
    case ESP_BT_GAP_CFM_REQ_EVT: {
      uint32_t cod = btCodOf(param->cfm_req.bda);
      bool ask = btAvMinor(cod) == 8 && setBtIo != 2;       // カーオーディオだけ聞く。ほかは今まで通り自動
      btLogf("番号: 同じか確かめる %06lu %s 分類=0x%06lX " BTA_F, (unsigned long)param->cfm_req.num_val, ask ? "聞く" : "自動で はい",
             (unsigned long)cod, BTA(param->cfm_req.bda));
      if (ask) prAsk(PR_CFM, param->cfm_req.bda, param->cfm_req.num_val);
      return ask;
    }
    case ESP_BT_GAP_PIN_REQ_EVT: {
      uint32_t cod = btCodOf(param->pin_req.bda);
      int m = btAvMinor(cod);
      bool ask = param->pin_req.min_16_digit || m == 0 || m == 2 || m == 8;   // イヤホン・スピーカーと分かれば今まで通り 1234
      btLogf("番号: 暗証番号%s %s 分類=0x%06lX " BTA_F, param->pin_req.min_16_digit ? "(16けた)" : "", ask ? "聞く" : "自動で 1234",
             (unsigned long)cod, BTA(param->pin_req.bda));
      if (ask) prAsk(PR_PIN, param->pin_req.bda, param->pin_req.min_16_digit ? 1 : 0);
      return ask;
    }
    case ESP_BT_GAP_AUTH_CMPL_EVT: {
      int st = param->auth_cmpl.stat;
      char nm[48];
      strlcpy(nm, (const char*)param->auth_cmpl.device_name, sizeof(nm));
      btLogf("ペアリングの結果 0x%X %s " BTA_F "「%s」", st, btStatText(st), BTA(param->auth_cmpl.bda), nm);
      portENTER_CRITICAL(&btMux);
      if (st == 0 && nm[0] && sameAddr(btPeer.addr, param->auth_cmpl.bda) && !btPeer.name[0]) copyBtName(btPeer.name, nm);
      if (prBusy && sameAddr(prAddr, param->auth_cmpl.bda)) prRes = st;
      else if (st != 0) btAuthBad = st;
      portEXIT_CRITICAL(&btMux);
      return false;
    }
    case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:
      btLogf("電波でつながった 0x%X " BTA_F, (int)param->acl_conn_cmpl_stat.stat, BTA(param->acl_conn_cmpl_stat.bda));
      return false;
    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT: {
      int st = param->acl_disconn_cmpl_stat.reason;
      btLogf("電波が切れた 0x%X %s " BTA_F, st, btStatText(st), BTA(param->acl_disconn_cmpl_stat.bda));
      portENTER_CRITICAL(&btMux);
      if (prBusy && prRes < 0 && sameAddr(prAddr, param->acl_disconn_cmpl_stat.bda)) prRes = st ? st : 0x113;
      portEXIT_CRITICAL(&btMux);
      return false;
    }
    default:
      return false;
  }
}

// 番号の画面を描く(gx へ)。all でなければ、変わる所(残りの秒・入れている番号)だけ
void prDraw(bool all) {
  static uint32_t lastS = 0;
  uint32_t lim = prView == PR_WAIT ? PR_CONN_MS : PR_LIMIT_MS, past = millis() - prAt;
  uint32_t left = past >= lim ? 0 : (lim - past + 999) / 1000;
  if (!all && left == lastS) return;
  lastS = left;
  gx->setTextDatum(middle_center);
  if (all) {
    gx->fillScreen(COL_BG);
    gx->setFont(&fonts::lgfxJapanGothic_16);
    gx->setTextColor(COL_LINK, COL_BG);
    gx->drawString(prSim ? "BT のペアリング(試し)" : "BT のペアリング", 120, 16);
    gx->setTextColor(COL_TEXT, COL_BG);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    gx->drawString(fitEllipsis(prName, 228), 120, 40);
    const char *a = "", *b = "", *c = "", *d = "";
    switch (prView) {
      case PR_SHOW: a = "この番号を、車(相手)に"; b = "入れてください"; c = "入れ終わるまで待ちます"; d = "戻る: やめる"; break;
      case PR_CFM:  a = "車(相手)の番号と"; b = "同じですか？"; c = "決定: 同じ"; d = "戻る: ちがう"; break;
      case PR_TYPE: a = "車(相手)に出た番号を"; b = "入れてください"; c = "左右: けた  上下: 数字"; d = "決定: 送る  戻る: やめる"; break;
      case PR_PIN:
        a = "車(相手)の暗証番号は？";
        if (prTyping) { c = "F1: けたを減らす F3: 増やす"; d = "決定: 送る  戻る: もどる"; }
        else { c = "上下で選ぶ"; d = "決定: 送る  戻る: やめる"; }
        break;
      case PR_WAIT: a = "番号を送りました"; b = "つないでいます…"; break;
      case PR_FAIL: a = "つながりませんでした"; c = "もう一度: BT機器 で選び直す"; d = "ボタンを押すと閉じます"; break;
    }
    gx->drawString(a, 120, 66);
    gx->drawString(b, 120, 86);
    gx->setTextColor(COL_LABEL, COL_BG);
    gx->drawString(c, 120, 176);
    gx->drawString(d, 120, 196);
    if (prView == PR_FAIL) {
      gx->setTextColor(COL_ERR, COL_BG);
      gx->drawString(prWhy, 120, 126);
    } else if (prView == PR_PIN && !prTyping) {
      const char* const P[3] = { "0000", "1234", "自分で入れる" };
      for (int i = 0; i < 3; i++) {
        uint16_t bg = i == prPick ? COL_SEL : COL_BG;
        gx->fillRect(40, 92 + i * 24, 160, 22, bg);
        gx->setTextColor(onBg(COL_TEXT, bg));
        gx->drawString(P[i], 120, 103 + i * 24);
      }
    } else if (prView != PR_WAIT) {
      bool big = prLen <= 6, edit = prView == PR_TYPE || prView == PR_PIN;
      int w = big ? 36 : 14, x0 = 120 - prLen * w / 2;
      for (int i = 0; i < prLen; i++) {
        uint16_t bg = edit && i == prCur ? COL_SEL : COL_BG;
        gx->fillRect(x0 + i * w, 102, w, 60, bg);
        if (big) gx->setFont(&fonts::Font7); else gx->setFont(&fonts::Font4);
        gx->setTextColor(onBg(COL_TEXT, bg));
        char s[2] = { prIn[i], 0 };
        gx->drawString(s, x0 + i * w + w / 2, 132);
      }
    }
  }
  gx->setFont(&fonts::lgfxJapanGothic_16);
  gx->fillRect(0, 214, 240, 20, COL_BG);
  if (prView != PR_FAIL) {
    gx->setTextColor(left <= 10 ? COL_WARN : COL_LABEL, COL_BG);
    gx->drawString("あと " + String(left) + " 秒", 120, 224);
  }
}

void prClose(const char* msg) {
  if (!prOpen) return;
  prOpen = prSim = false;
  prBusy = false;
  prView = PR_NONE;
  lastInputAt = millis();
  lcd.fillScreen(COL_BG);
  if (screen == SCR_PLAYER) { drawStaticParts(); playerDirty = true; }
  else drawListAll();
  if (msg) fkNotice(msg);
}

void prFail(const char* why) {
  prView = PR_FAIL;
  prWhy = why;
  prAt = millis();
  prBusy = false;                      // ほかの機器を探すのを戻す
  Serial.printf("BT: つながりませんでした(%s)\n", why);
  prDraw(true);
}

// 番号を答える。ok = false は断る
void prReply(bool ok) {
  uint8_t a[ESP_BD_ADDR_LEN];
  memcpy(a, prTo, ESP_BD_ADDR_LEN);
  const char* pin = prView == PR_PIN && !prTyping ? (prPick == 0 ? "0000" : "1234") : prIn;
  btLogf("番号: 答えた 種類=%d %s", prView, ok ? (prView == PR_CFM ? "同じ" : pin) : "やめる");
  esp_err_t e = ESP_OK;
  if (!prSim) {
    if (prView == PR_TYPE) e = esp_bt_gap_ssp_passkey_reply(a, ok, ok ? (uint32_t)atol(prIn) : 0);
    else if (prView == PR_CFM) e = esp_bt_gap_ssp_confirm_reply(a, ok);
    else if (prView == PR_PIN) {
      esp_bt_pin_code_t code = { 0 };
      int n = ok ? min((int)strlen(pin), 16) : 0;
      memcpy(code, pin, n);
      e = esp_bt_gap_pin_reply(a, ok, n, code);
    } else a2dp_source.command(BT_CMD_DISCONNECT);   // 番号を見せているだけのとき、やめる
  }
  if (e != ESP_OK) btLogf("番号: 答えられない 0x%X", (int)e);
  if (!ok) { prClose("ペアリングをやめました"); return; }
  prView = PR_WAIT;
  prAt = millis();
  prDraw(true);
}

// k: 1 上、2 下、3 左、4 右、5 決定、6 戻る、7 F1、8 F3
void prKey(int k) {
  if (prView == PR_FAIL) { prClose(nullptr); return; }
  if (prView == PR_WAIT || millis() - prAt < 400) return;   // 出た瞬間の押しまちがいは捨てる
  if (prView == PR_PIN && !prTyping) {
    if (k == 1 || k == 2) { prPick = (prPick + (k == 1 ? 2 : 1)) % 3; prDraw(true); }
    else if (k == 5 && prPick == 2) { prTyping = true; prCur = 0; prDraw(true); }
    else if (k == 5) prReply(true);
    else if (k == 6) prReply(false);
    return;
  }
  bool edit = prView == PR_TYPE || prView == PR_PIN;
  if (k == 5) { if (prView != PR_SHOW) prReply(true); return; }
  if (k == 6) {
    if (prView == PR_PIN) { prTyping = false; prDraw(true); }
    else prReply(false);
    return;
  }
  if (!edit) return;
  if (k == 1) prIn[prCur] = prIn[prCur] == '9' ? '0' : prIn[prCur] + 1;
  else if (k == 2) prIn[prCur] = prIn[prCur] == '0' ? '9' : prIn[prCur] - 1;
  else if (k == 3) prCur = (prCur + prLen - 1) % prLen;
  else if (k == 4) prCur = (prCur + 1) % prLen;
  else if (prView == PR_PIN && k == 7 && prLen > 1) { prIn[--prLen] = 0; prCur = min(prCur, prLen - 1); }
  else if (prView == PR_PIN && k == 8 && prLen < 16) { prIn[prLen++] = '0'; prIn[prLen] = 0; }
  else return;
  prDraw(true);
}

// loop から毎回(アラームが鳴っている間は待つ)
void prTick() {
  static int ioNow = -1;
  if (ioNow != setBtIo) {              // 番号の決め方を BT に伝える
    ioNow = setBtIo;
    esp_bt_io_cap_t io = setBtIo == 1 ? ESP_BT_IO_CAP_IN : setBtIo == 2 ? ESP_BT_IO_CAP_NONE : ESP_BT_IO_CAP_IO;
    esp_err_t e = esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io, sizeof(uint8_t));
    btLogf("番号の決め方 %s(%d)", BTIO_NAMES[setBtIo], (int)e);
  }
  if (alRing) return;
  if (prSeq != prShown) {
    portENTER_CRITICAL(&btMux);
    prShown = prSeq;
    prView = prWant;
    uint32_t num = prNum;
    memcpy(prTo, prAddr, ESP_BD_ADDR_LEN);
    BtDev d;
    memset(&d, 0, sizeof(d));
    memcpy(d.addr, prTo, ESP_BD_ADDR_LEN);
    int s = btSavedIndex(prTo);
    if (sameAddr(btPeer.addr, prTo)) d = btPeer;
    else if (s >= 0) d = btSaved[s];
    else for (int i = 0; i < btScanCount; i++) if (sameAddr(btScan[i].addr, prTo)) d = btScan[i];
    portEXIT_CRITICAL(&btMux);
    prName = btLabel(d);
    prAt = millis();
    prCur = prPick = 0;
    prTyping = prView == PR_PIN && num == 1;
    prLen = prView == PR_PIN ? (num == 1 ? 16 : 4) : 6;
    if (prView == PR_SHOW || prView == PR_CFM) snprintf(prIn, sizeof(prIn), "%06lu", (unsigned long)(num % 1000000));
    else { memset(prIn, '0', prLen); prIn[prLen] = 0; }
    if (goomOn) goomClose(false);
    fkMsgShown = false;
    pdKey = -1;
    prOpen = true;
    blForceOff = false;
    lastInputAt = millis();
    updateBacklight();
    prDraw(true);
  }
  int bad = btAuthBad;
  if (bad >= 0) {                      // 番号の画面なしで失敗(続けて出さない)
    static uint32_t saidAt = 0;
    btAuthBad = -1;
    if (!prOpen && (saidAt == 0 || millis() - saidAt > 30000)) { saidAt = millis(); fkNotice(btStatText(bad)); }
  }
  if (!prOpen) return;
  if (prView != PR_FAIL) lastInputAt = millis();   // 出ている間は画面を消さない
  int res = prRes;
  if (res >= 0) {
    prRes = -1;
    if (prView == PR_FAIL) {}
    else if (res != 0) { prFail(btStatText(res)); return; }
    else { prView = PR_WAIT; prAt = millis(); prDraw(true); }
  }
  uint32_t past = millis() - prAt;
  if (prView == PR_WAIT && !prSim && a2dp_source.is_connected()) prClose("つながりました");
  else if (prView == PR_WAIT && past >= PR_CONN_MS) prFail("音の接続ができません");
  else if (prView == PR_FAIL && past >= 10000) prClose(nullptr);
  else if (prView != PR_WAIT && prView != PR_FAIL && past >= PR_LIMIT_MS) prFail("時間切れです");
}

// シリアル btpair: 相手なしで番号の画面を試す(答えは BT に送らない)
void prCmd(const char* a) {
  const uint8_t z[ESP_BD_ADDR_LEN] = { 0 };
  int k = !a ? 0 : strcmp(a, "show") == 0 ? PR_SHOW : strcmp(a, "type") == 0 ? PR_TYPE : strcmp(a, "cfm") == 0 ? PR_CFM
          : strcmp(a, "pin") == 0 || strcmp(a, "pin16") == 0 ? PR_PIN : 0;
  if (k && !prOpen) { prSim = true; prAsk(k, z, k == PR_PIN ? (a[3] ? 1 : 0) : 42195); Serial.printf("[シリアル] 番号の画面を出します(%s)\n", a); return; }
  if (a && prOpen && prSim) {
    if (strcmp(a, "ok") == 0) { prRes = 0; return; }
    if (strcmp(a, "ng") == 0) { prRes = 0x105; return; }
    if (strcmp(a, "close") == 0) { prClose("つながりました"); return; }
  }
  if (a && prOpen && strcmp(a, "shot") == 0) {
    LGFX_Sprite s(&lcd);
    s.setPsram(true);
    s.setColorDepth(16);
    if (!s.createSprite(240, LCD_H)) { Serial.println("[写し] メモリが足りません"); return; }
    gx = &s;
    prDraw(true);
    gx = &lcd;
    shotDump(&s);
    s.deleteSprite();
    return;
  }
  Serial.printf("[シリアル] btpair show|type|cfm|pin|pin16、出ている間は ok|ng|shot|close(今 種類=%d 入れた番号=%s%s)\n", prView, prOpen ? prIn : "-", prSim ? " 試し" : "");
}

// step168: スプライトの中身をシリアルへ(casShot・btpair shot)
void shotDump(LGFX_Sprite* s) {
  Serial.printf("[写し] %d %d\n", 240, LCD_H);
  for (int y = 0; y < LCD_H; y++) {
    String o;
    for (int x = 0; x < 240;) {
      int n = 1;
      uint16_t c = s->readPixel(x, y);
      while (x + n < 240 && s->readPixel(x + n, y) == c) n++;
      char b[16];
      snprintf(b, sizeof(b), "%x:%x ", n, c);
      o += b;
      x += n;
    }
    Serial.println(o);
  }
  Serial.println("[写し] 終わり");
}

// step167: カセットの画面の写しをシリアルへ(試験用。形は rxShot と同じ「個数:色」)
void casShot() {
  if ((!casViewOn() && !recViewOn()) || screen != SCR_PLAYER || goomOn || pdKey >= 0) { Serial.println("[写し] カセット・レコードの画面を出してから"); return; }
  LGFX_Sprite s(&lcd);
  s.setPsram(true);
  s.setColorDepth(16);
  if (!s.createSprite(240, LCD_H)) { Serial.println("[写し] メモリが足りません"); return; }
  s.fillSprite(COL_BG);
  gx = &s;
  casShell = false;
  if (recViewOn()) recDrawLabel(String(casText[0]), String(casText[1]), true);   // step172
  else {
    casDrawLabel(String(casText[0]), String(casText[1]), true);
    casReelAt = millis() - 50;
    casReels(paused);
  }
  drawTimeSmall(playedBytes / BYTES_PER_SEC, totalPcm / BYTES_PER_SEC);
  drawFkBar();
  gx = &lcd;
  shotDump(&s);
  s.deleteSprite();
  drawStaticParts();
  playerDirty = true;
}

// ---------------- step36: シリアルからの操作 ----------------
void serialHelp() {
  Serial.println("[シリアル] コマンド: prev / next / up / down / menu / back / play / vol+ / vol- / f1 / f2 / f3(後ろに long で長押し)、"
                 "action 番号(F キーの操作。22 = 視覚化、25 = お気に入り、26 = カセット、28 = レコード)、cas [on|off] / cas rew|ff 秒 / cas view on|off / cas wow|hiss 0|1|2 / casshot(カセット)、rec [on|off] / rec view|glide|wind on|off / rec wow|pop 0|1|2(レコード)、btpair(番号の画面の試し)/ btlog(BT の記録)、nx [N|cat N|dir|del N](次に再生)、ab [A秒 B秒|press|off](区間リピート)、fav [list]、hist [recent|most](聞いた曲)/ histtest、listen [open|demo|shot|test|flush](聴いた時間)、speed 150 / pitch 6 / eq 1 / out wired|bt / seekend 秒、tags(今の曲のタグ)/ tagtest(タグ読みの試験)、catbuild [all|stop](目録を作る)/ cat [番号](目録を見る)/ cattest(目録の試験)/ lib(アーティストの一覧)/ libplay album|artist|track 番号、hold(ロック)/ vol(音量と上限)/ vlim wired|bt 番号(音量の上限)、bigmake 個数(/BigTest に試験の WAV を作る)/ bigtest [/フォルダ] [play](一覧を読む試験)/ bigdel(試験の WAV を消す)、fw(プログラムの場所と update.bin)/ fw update(SD の update.bin で更新して再起動)、wifi(Wi-Fi モードに入る。SD の wifitool.bin を使う)、tabcheck(係数の表の確かめ)、amp(アンプの様子)/ ampvol N(アンプの音量 0〜63)/ wcap N(有線の上限 dBFS)/ usb(USB・電池・充電中)、rtc(時計)/ rtc set 2026-12-18t21:30:05 / rtc pmu、help");
}

// 1行のコマンドを実行する
void serialCommand(char* line) {
  char* w[3] = { nullptr, nullptr, nullptr };          // 空白で区切った言葉(3つまで)
  int n = 0;
  for (char* p = line; *p && n < 3;) {
    while (*p == ' ' || *p == '\t') p++;
    if (!*p) break;
    w[n++] = p;
    while (*p && *p != ' ' && *p != '\t') { *p = (char)tolower((unsigned char)*p); p++; }
    if (*p) *p++ = 0;
  }
  if (n == 0) return;
  strncpy(loopCmd, w[0], sizeof(loopCmd) - 1);   // step114: スタックの記録に
  loopCmd[sizeof(loopCmd) - 1] = 0;
  loopDid |= LD_CMD;
  if (strcmp(w[0], "help") == 0) { serialHelp(); return; }
  if (strcmp(w[0], "stack") == 0) { stackReport(); return; }   // step114
  if (strcmp(w[0], "casshot") == 0) { casShot(); return; }   // step167
  if (strcmp(w[0], "btpair") == 0) { prCmd(n > 1 ? w[1] : nullptr); return; }   // step168
  if (strcmp(w[0], "btlog") == 0) {                              // step168: btlog [0|1|show](オフ・オン(保存もする)・終わりの 2KB を出す)
    if (n >= 2 && (w[1][0] == '0' || w[1][0] == '1') && !w[1][1]) { setBtL = w[1][0] - '0'; setDirty = true; saveSettings(); }
    else if (n >= 2 && strcmp(w[1], "show") == 0) {
      btLogTick(true);
      File f = btLogPath.length() ? SD.open(btLogPath) : File();
      if (!f) { Serial.println("[シリアル] BT の記録のファイルは まだありません"); return; }
      size_t sz = f.size();
      Serial.printf("[シリアル] %s %u バイト\n", btLogPath.c_str(), (unsigned)sz);
      if (sz > 2048) { f.seek(sz - 2048); f.readStringUntil('\n'); }
      while (f.available()) { Serial.print("  | "); Serial.println(f.readStringUntil('\n')); }
      f.close();
      return;
    }
    Serial.printf("[シリアル] BT の記録: %s %s %lu行 たまっている %d 捨てた %lu 流れを戻すのにかかった %lums\n", CAS_NAMES[setBtL], btLogPath.length() ? btLogPath.c_str() : "(まだ無い)",
                  (unsigned long)btLogLines, btLogQ ? (int)uxQueueMessagesWaiting(btLogQ) : -1, (unsigned long)btLogLost, (unsigned long)a2dp_source.resumeMs);
    return;
  }
  if (strcmp(w[0], "cas") == 0) { casCmd(n > 1 ? w[1] : nullptr, n > 2 ? w[2] : nullptr); return; }   // step166
  if (strcmp(w[0], "rec") == 0) { recCmd(n > 1 ? w[1] : nullptr, n > 2 ? w[2] : nullptr); return; }   // step172
  if (strcmp(w[0], "ratetest") == 0) { rateTestStart(false); return; }   // step115
  if (strcmp(w[0], "rateload") == 0) { rateTestStart(true); return; }   // step115
  if (strcmp(w[0], "lcdh") == 0) {                               // step136: lcdh 240|320(液晶の高さを覚えて再起動)
    int k = n >= 2 ? atoi(w[1]) : 0;
    if (k != 240 && k != 320) { Serial.printf("[シリアル] lcdh 240|320(今は 240x%d。1.54インチ = 240、2.0インチ = 320)\n", LCD_H); return; }
    if (k == LCD_H) { Serial.printf("[シリアル] もう 240x%d です\n", k); return; }
    Preferences p;
    if (!p.begin("fw", false)) { Serial.println("[シリアル] 覚えられません(NVS)"); return; }
    p.putUShort("lcdh", (uint16_t)k);
    p.end();
    Serial.printf("[シリアル] 液晶を 240x%d にして再起動します\n", k);
    paused = true;                       // sdfRequest と同じく、止めて保存してから
    saveResume();
    saveSettings();
    setLeds(0);
    readerStop = true;
    uint32_t t0 = millis();
    while (readerHandle && !readerStopped && millis() - t0 < 2000) delay(10);
    SD.end();
    delay(300);
    ESP.restart();
  }
  if (strcmp(w[0], "sdhz") == 0) { sdHzCmd(n > 1 ? atoi(w[1]) : -1); return; }   // step115
  if (strcmp(w[0], "sdbench") == 0) { sdBench(n > 1 ? w[1] : nullptr); return; }   // step115
  if (strcmp(w[0], "hold") == 0) { holdToggle(); return; }       // step48: 電源ボタンの短押しと同じ
  if (strcmp(w[0], "vol") == 0) {                                // step48: 今の音量と上限
    Serial.printf("[シリアル] 音量 %d / 上限 %d(%s)\n", (int)volume, volLimit(), outputMode == OUT_WIRED ? "有線" : "BT");
    return;
  }
  if (strcmp(w[0], "ampvol") == 0) {                             // step134: ampvol N(アンプの音量 0〜63。覚えない)
    int k = n >= 2 ? atoi(w[1]) : -1;
    if (k < 0 || k > 63) { Serial.printf("[シリアル] ampvol 0〜63(今は %u。最初は %u)\n", ampVol, AMP_VOL_DEF); return; }
    ampVol = (uint8_t)k;
    bool wrote = ampRegsOk && tpaWrite(TPA_REG_VOL, ampVol & 0x3F);
    Serial.printf("[シリアル] アンプの音量 %u%s\n", ampVol, wrote ? "(書きました)" : "(次にアンプを入れたときに書きます)");
    return;
  }
  if (strcmp(w[0], "wcap") == 0) {                               // step134: wcap N(有線の上限 dBFS 0〜−30。覚えない)
    int k = n >= 2 ? atoi(w[1]) : 1;
    if (k > 0 || k < -30) { Serial.printf("[シリアル] wcap 0〜-30(今は %ddBFS。最初は %d)\n", wiredCapDb, WIRED_CAP_DB); return; }
    wiredCapDb = k;
    wiredCapQ15 = wcapQ15(k);
    Serial.printf("[シリアル] 有線の上限 %ddBFS(%ld / 32768)\n", wiredCapDb, (long)wiredCapQ15);
    return;
  }
  if (strcmp(w[0], "amp") == 0) {                                // step134: アンプの様子とレジスター
    Serial.printf("[シリアル] アンプ: 出力=%s DAC=%s 入れたい=%d 入った=%d GPA6=%d レジスター=%s(書けた回数 %lu、失敗 %u) 音量 %u 有線の上限 %ddBFS\n",
                  outputMode == OUT_WIRED ? "有線" : "BT", dacOn ? "動作" : "停止", (int)ampWant, (int)ampIs,
                  (int)((expOut >> EXP_AMP_EN) & 1), ampRegsOk ? "書いた" : "まだ", (unsigned long)ampRegWrites, ampRegFails, ampVol, wiredCapDb);
    if (expOut & (1u << EXP_AMP_EN)) {
      for (uint8_t r = 1; r <= 4; r++) {
        uint8_t v = 0;
        if (tpaRead(r, v)) Serial.printf("  レジスター%u = 0x%02X\n", r, v);
        else Serial.printf("  レジスター%u: 読めません\n", r);
      }
    } else {
      Serial.println("  (アンプは止まっています。有線で鳴らすと入ります)");
    }
    return;
  }
  if (strcmp(w[0], "clk") == 0) { clkCmd(); return; }   // step150
  if (strcmp(w[0], "rx") == 0) { rxRequest("シリアル"); return; }   // step151
  if (strcmp(w[0], "rtc") == 0) { rtcCmd(n > 1 ? w[1] : nullptr, n > 2 ? w[2] : nullptr); return; }   // step135
  if (strcmp(w[0], "usb") == 0) {                                // step134: USB・電池・充電中
    readUsb();
    Serial.printf("[シリアル] USB=%s(VBUS %lumV、GPIO39 で見る=%d) 電池 %lumV %d%% 充電中(GPB3)=%s 様子=%d(0 電池 1 USB すぐ 2 充電中 3 満充電 4 USB だけ)\n", usbPowered() ? "あり" : "なし",
                  (unsigned long)usbMv, (int)USB_SENSE, (unsigned long)batMv, batPct,
                  !expOk ? "?" : ((expIn >> EXP_CHG) & 1) ? "いいえ" : "はい", chgState());
    return;
  }
  if (strcmp(w[0], "alarm") == 0) { alCmd(n >= 2 ? w[1] : nullptr, n >= 3 ? w[2] : nullptr); return; }   // step141
  if (strcmp(w[0], "almtest") == 0) { alTest(); return; }
  if (strcmp(w[0], "led") == 0) {                                // step140: led / led m|b|g|r 番号
    if (n >= 3) {
      int id = w[1][0] == 'm' ? SET_LEDM : w[1][0] == 'b' ? SET_LEDB : w[1][0] == 'g' ? SET_LEDG : w[1][0] == 'r' ? SET_LEDR : -1;
      int k = atoi(w[2]);
      if (id < 0 || k < 0 || k >= setCount(id)) { Serial.println("[シリアル] led m 0〜2 / led b|g|r 0〜12"); return; }
      *setVar(id) = k;
      saveSettings();
    }
    Serial.printf("[シリアル] LED=%s 青=%s(%d) 緑=%s(%d) 赤=%s(%d)\n", LM_NAMES[setLedM], LR_NAMES[setLed[0]], (int)((expOut >> EXP_LED_BT) & 1),
                  LR_NAMES[setLed[1]], (int)((expOut >> EXP_LED_PLAY) & 1), LR_NAMES[setLed[2]], (int)((expOut >> EXP_LED_RED) & 1));
    return;
  }
  if (strcmp(w[0], "chgtest") == 0) {                            // step139: chgtest 0〜4 [%](30秒だけ見た目を変える。-1 でやめる)
    int k = n >= 2 ? atoi(w[1]) : -1;
    chgTest = k >= CHG_BAT && k <= CHG_USB ? k : -1;
    chgTestPct = n >= 3 ? constrain(atoi(w[2]), 0, 100) : batPct;
    chgTestAt = millis();
    if (k == CHG_ON || k == CHG_USB) chgMsg = 1;
    else if (k == CHG_FULL) chgMsg = 2;
    Serial.printf("[シリアル] chgtest %d %d%%(30秒)\n", chgTest, chgTestPct);
    return;
  }
  if (strcmp(w[0], "anim") == 0) {                               // step128: anim [0|1](一覧の動き なし / なめらか と、これまでの時間)
    if (n >= 2) {
      int k = atoi(w[1]);
      if (k >= 0 && k < ANIM_COUNT) { setAnim = k; setDirty = true; saveSettings(); }
    }
    Serial.printf("[シリアル] 動き: %s  動いた回数=%lu 送った枚数=%lu", ANIM_NAMES[setAnim], (unsigned long)animCount, (unsigned long)animFrames);
    if (animCount) Serial.printf(" 描く 平均%.1fms 最大%.1fms 1枚を送る 平均%.1fms", animRenderUs / 1000.0f / animCount,
                                 animRenderMax / 1000.0f, animFrames ? animPushUs / 1000.0f / animFrames : 0.0f);
    Serial.printf(" スプライト=%s(高さ %d)  PSRAM空き %luKB\n", anA ? "あり" : "なし", anH, (unsigned long)(ESP.getFreePsram() / 1024));
    return;
  }
  if (strcmp(w[0], "col") == 0) {                                // step128: col N(色 0 = スタイルに合わせる、1〜THEME_COUNT)
    int k = n >= 2 ? atoi(w[1]) : -1;
    if (k < 0 || k > THEME_COUNT) {
      Serial.printf("[シリアル] col 0〜%d(今は %d: %s)\n", THEME_COUNT, setTheme, setTheme ? THEMES[setTheme - 1].name : "スタイルに合わせる");
      return;
    }
    setTheme = k;
    setDirty = true;
    applyLook();
    if (screen == SCR_PLAYER) { drawStaticParts(); playerDirty = true; }
    saveSettings();
    Serial.printf("[シリアル] 色: %s\n", TH->name);
    return;
  }
  if (strcmp(w[0], "gms") == 0) {                                // step99: gms 0|1(画面いっぱいの絵の広げ方 点のまま / なめらか)
    int k = n >= 2 ? atoi(w[1]) : -1;
    if (k < 0 || k >= GMS_COUNT) { Serial.printf("[シリアル] gms 0|1(今は %s)\n", GMS_NAMES[setGmS]); return; }
    setGmS = k;
    setDirty = true;
    saveSettings();
    Serial.printf("[シリアル] 絵の広げ方: %s\n", GMS_NAMES[setGmS]);
    return;
  }
  if (strcmp(w[0], "gmf") == 0) {                                // step98: gmf 0|1(画面いっぱいの絵 普通 / 速い)
    int k = n >= 2 ? atoi(w[1]) : -1;
    if (k < 0 || k >= GMF_COUNT) { Serial.printf("[シリアル] gmf 0|1(今は %s)\n", GMF_NAMES[setGmF]); return; }
    setGmF = k;
    setDirty = true;
    saveSettings();
    Serial.printf("[シリアル] 画面いっぱいの絵: %s(%lu枚/秒まで、送るのは %luMHz)\n", GMF_NAMES[setGmF], (unsigned long)(1000 / GMF_MS[setGmF]),
                  (unsigned long)(GMF_HZ[setGmF] / 1000000));
    return;
  }
  if (strcmp(w[0], "vlim") == 0 && n >= 3) {                     // step48: vlim wired|bt 番号(VOL_LIM_PCT の何番目)
    int k = atoi(w[2]);
    int* v = strcmp(w[1], "wired") == 0 ? &setVlW : strcmp(w[1], "bt") == 0 ? &setVlB : nullptr;
    if (!v || k < 0 || k >= VOL_LIM_COUNT) { Serial.printf("[シリアル] vlim wired|bt 0〜%d(0 = なし、1 = 90%% … %d = %d%%)\n", VOL_LIM_COUNT - 1, VOL_LIM_COUNT - 1, VOL_LIM_PCT[VOL_LIM_COUNT - 1]); return; }
    *v = k;
    setDirty = true;
    saveSettings();
    printSettings();
    return;
  }
  if (strcmp(w[0], "wifi") == 0) { wifiEnter("シリアル"); return; }   // step52: 設定の「Wi-Fi モード」と同じ
  if (strcmp(w[0], "flactest") == 0) { flacTest(); return; }     // step63
  if (strcmp(w[0], "m4atest") == 0) { m4aTest(); return; }       // step97
  if (strcmp(w[0], "oggtest") == 0) { oggTest(); return; }       // step106
  if (strcmp(w[0], "oggarttest") == 0) { oggArtTest(); return; } // step112
  if (strcmp(w[0], "pngtest") == 0) { pngTest(); return; }       // step113
  if (strcmp(w[0], "aifftest") == 0) { aiffTest(); return; }     // step109
  if (strcmp(w[0], "chtest") == 0) { chTest(); return; }         // step164
  if (strcmp(w[0], "chload") == 0) { rateTestStart(2); return; }
  if (strcmp(w[0], "pcmtest") == 0) { pcmTest(); return; }       // step111
  if (strcmp(w[0], "uitest") == 0) {                             // step65
    uiSelfTest();
    if (screen == SCR_PLAYER) { drawStaticParts(); playerDirty = true; } else drawListAll();
    return;
  }
  // step62: 判定の試験(SD に触らない)と、確認の画面を出すだけの操作(シリアルからは消せない)
  if (strcmp(w[0], "sdftest") == 0) {
    int total = 0, ok = sdf::selfTest(total);
    Serial.printf("[SD初期化試験] %d / %d\n", ok, total);
    return;
  }
  if (strcmp(w[0], "sdfmt") == 0 && n >= 2 && strcmp(w[1], "arm") == 0) { sdfRequest("シリアル"); return; }
  if (strcmp(w[0], "reset") == 0 && n >= 2 && strcmp(w[1], "arm") == 0) { rstRequest("シリアル"); return; }   // step144: 確認の画面まで
  if (strcmp(w[0], "license") == 0) {  // step145: 本体の「ライセンス」と同じ文
    for (int k = 0; k < LIC_N; k++) Serial.printf("[ライセンス] %s\n", k == 2 ? LIC_URL_A : k == 3 ? LIC_URL_B : k == 4 ? LIC_URL_C : LIC_LINES[k]);
    Serial.printf("[ライセンス] https://%s%s%s\n", LIC_URL_A, LIC_URL_B, LIC_URL_C);
    return;
  }
  // step50: SD からの更新
  if (strcmp(w[0], "fw") == 0) {
    if (n >= 2 && strcmp(w[1], "update") == 0) fwUpdate("シリアル");
    else fwPrintInfo();
    return;
  }
  // step49: 大きな一覧の試験
  if (strcmp(w[0], "bigmake") == 0) { bigMake(n >= 2 ? atoi(w[1]) : 300); return; }
  if (strcmp(w[0], "bigdel") == 0) { bigDel(); return; }
  if (strcmp(w[0], "bigtest") == 0) {
    bool play = n >= 2 && strcmp(w[n - 1], "play") == 0;
    const char* path = (n >= 2 && w[1][0] == '/') ? w[1] : BIG_DIR;
    bigTest(path, play);
    return;
  }
  if (strcmp(w[0], "bm") == 0) { bmDump(); return; }             // step56: しおりの一覧
  if (strcmp(w[0], "charttest") == 0) { chartSelfTest(); return; }   // step60
  if (strcmp(w[0], "chart") == 0) {
    Serial.printf("[シリアル] 譜面: 出している=%d 読めた=%d ノーツ=%d 曲=%d/%d ずれ=%dms\n", chartOn, chartReady, chartReady ? chartData.count : 0, chartIdx, (int)curIdx, chartOfsMs);
    return;
  }
  if (strcmp(w[0], "chartofs") == 0) {
    if (n >= 2) {
      chartOfsMs = constrain(atoi(w[1]), -1000, 1000);
      chartOfsLoaded = true;
      Preferences p;
      if (p.begin("settings", false)) { p.putShort("chofs", (int16_t)chartOfsMs); p.end(); }
    }
    Serial.printf("[シリアル] 譜面のずれ: %dms(プラスで絵が先に進む)\n", chartOfsMs);
    return;
  }
  if (strcmp(w[0], "arttest") == 0) { artSelfTest(); return; }   // step58
  if (strcmp(w[0], "art") == 0) {
    Serial.printf("[シリアル] アルバムアート: 表示=%s 出せる=%d 曲=%d/%d 大きさ=%d %s\n", DM_NAMES[dispMode], artReady, artIdx, (int)curIdx, artSprSize,
                  artCover.length() ? artCover.c_str() : "(タグか なし)");
    return;
  }
  if (strcmp(w[0], "rgtest") == 0) { rgSelfTest(); return; }     // step57
  if (strcmp(w[0], "loud") == 0) {     // step95
    float l = 0, pk = 0;
    bool r = ldOn && ldWork && ldMeter.result(&l, &pk);   // 読み込みタスクと同時に読むので、だいたいの値
    Serial.printf("[シリアル] 大きさを測る: 覚えている %d 件(この起動で %lu 件、速さ・高さで測らなかった %lu 曲) 今の曲 %s %llu / %lu フレーム",
                  ldCount, (unsigned long)ldSaved, (unsigned long)ldSkipHeavy,
                  ldOn ? "測っている" : ldKnown ? "覚えている" : "測っていない", (unsigned long long)(ldOn ? ldMeter.frames() : 0), (unsigned long)ldExpect);
    if (r) Serial.printf(" ここまで %.2f LUFS ピーク %.3f", l, pk);
    Serial.println();
    return;
  }
  if (strcmp(w[0], "lscan") == 0) {    // step96
    Serial.printf("[シリアル] まとめて測る: %s(USB=%d 止めている=%d ボタンから %lu秒) %lu / %lu 曲まで見た。この起動で 測った %lu・タグあり %lu・"
                  "覚えていた %lu・短い %lu・測れない %lu・途中でやめた %lu。曲 %lu秒を %lu秒で測った。スタック残り %lu\n",
                  lsActive ? "測っている" : "待っている", usbPowered(), paused || noPlayable, (unsigned long)((millis() - lastInputAt) / 1000),
                  (unsigned long)lsIdx, (unsigned long)lsTotal, (unsigned long)lsDone, (unsigned long)lsTagged, (unsigned long)lsKnown,
                  (unsigned long)lsShort, (unsigned long)lsBad, (unsigned long)lsStopped, (unsigned long)(lsAudioMs / 1000), (unsigned long)(lsMs / 1000),
                  lsHandle ? (unsigned long)uxTaskGetStackHighWaterMark(lsHandle) : 0UL);
    Serial.printf("[シリアル] まとめて測る: 内蔵 RAM が足りず見送った %lu 回(空き %u、要る %lu)\n", (unsigned long)lsLowMem,   // step105
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned long)LS_NEED_INTERNAL);
    return;
  }
  if (strcmp(w[0], "rg") == 0) {
    Serial.printf("[シリアル] 音量をそろえる: %s 曲 %d %.2fdB アルバム %d %.2fdB ピーク %.3f / %.3f → %.2fdB(倍率 %ld/4096)\n", RG_NAMES[setRg], rgCur.hasTrack, rgCur.track,
                  rgCur.hasAlbum, rgCur.album, rgCur.trackPeak, rgCur.albumPeak, rgDb, (long)rgQ);
    return;
  }
  if (strcmp(w[0], "tagtest") == 0) { tagSelfTest(); return; }   // step45
  if (strcmp(w[0], "cattest") == 0) { catSelfTest(); return; }   // step46
  if (strcmp(w[0], "lib") == 0 || strcmp(w[0], "libplay") == 0) { libSerial(w, n); return; }   // step47
  if (strcmp(w[0], "nx") == 0) { nxSerial(w, n); return; }       // step170
  if (strcmp(w[0], "ab") == 0) { abSerial(w, n); return; }       // step171
  if (strcmp(w[0], "cat") == 0) { catDump(n >= 2 ? (uint32_t)atoi(w[1]) : 0); return; }
  if (strcmp(w[0], "catmark") == 0) { if (n >= 2) catMark((uint32_t)atoi(w[1])); else Serial.println("[シリアル] catmark 番号"); return; }   // step130
  if (strcmp(w[0], "catauto") == 0) { catAutoCheck(true); return; }
  if (strcmp(w[0], "catdirty") == 0) { catDirtyPrint(); return; }
  if (strcmp(w[0], "catbuild") == 0) {
    if (n >= 2 && strcmp(w[1], "stop") == 0) catBuildCancel("シリアル");
    else if (catState) Serial.println("[シリアル] 目録: もう作っています");
    else catBuildStart(n >= 2 && strcmp(w[1], "all") == 0);
    return;
  }
  if (strcmp(w[0], "tags") == 0) {                               // step45: 今の曲のタグを出す
    if (tagOk && tagInfo) Serial.printf("[シリアル] タグ: 曲名 [%s] アーティスト [%s] アルバム [%s] アルバムの人 [%s] 曲順 %u ディスク %u 画面 [%s]\n",
                                        tagInfo->title, tagInfo->artist, tagInfo->album, tagInfo->albumArtist, tagInfo->track, tagInfo->disc, titleText(curPos).c_str());
    else Serial.printf("[シリアル] タグ: なし 画面 [%s]\n", titleText(curPos).c_str());
    return;
  }
  if (strcmp(w[0], "histtest") == 0) { histTest(); return; }     // step160
  if (strcmp(w[0], "jacket") == 0) { jktSerial(n >= 2 ? w[1] : ""); return; }   // step163
  if (strcmp(w[0], "findtest") == 0) { findTest(); return; }     // step161
  if (strcmp(w[0], "find") == 0) { findSerial(n >= 2 ? w[1] : ""); return; }
  if (strcmp(w[0], "listen") == 0) { stSerial(n >= 2 ? w[1] : ""); return; }   // step173
  if (strcmp(w[0], "hist") == 0) {                               // step160: 聞いた曲の記録
    bool most = n >= 2 && strcmp(w[1], "most") == 0;
    if (screen == SCR_LIST && (listKind == L_PLVIEW || listKind == L_CONFIRM) && histIs(plPath)) { Serial.println("[シリアル] 一覧を開いている間は使えません"); return; }
    int k = histMake(most);
    if (n < 2 || k <= 0 || songCounting || !favSdLock()) return;
    NameList list;
    bool cut;
    loadM3u(most ? HIST_MOST : HIST_RECENT, list, cut);
    favSdUnlock();
    for (int i = 0; i < list.size() && i < 20; i++) Serial.printf("  %d: %u回 %s\n", i + 1, histCnt[i], list.name(i));
    return;
  }
  if (strcmp(w[0], "fav") == 0) {                                // step158: 今の曲・お気に入りの中身
    Serial.printf("[シリアル] お気に入り: 今の曲 = %s、%d 曲\n", favNow == 1 ? "入" : favNow == 0 ? "なし" : "まだ", favCount());
    if (n >= 2 && strcmp(w[1], "list") == 0 && !songCounting && favSdLock()) {
      NameList list;
      bool cut;
      loadM3u(FAV_LIST, list, cut);
      favSdUnlock();
      for (int i = 0; i < list.size(); i++) Serial.printf("  %d: %s\n", i + 1, list.name(i));
    }
    return;
  }
  if (strcmp(w[0], "action") == 0) {
    int a = n >= 2 ? atoi(w[1]) : -1;
    if (a <= FA_NONE || a >= FA_COUNT) { Serial.printf("[シリアル] action の番号は 1〜%d\n", FA_COUNT - 1); return; }
    Serial.printf("[シリアル] action %d(%s)\n", a, faName(a).c_str());
    lastInputAt = millis();
    blForceOff = false;
    updateBacklight();
    runAction(a);
    return;
  }
  // step39: 値を直接決めるコマンド
  if (strcmp(w[0], "speed") == 0 && n >= 2) {
    int v = atoi(w[1]);
    bool ok = false;
    for (int j = 0; j < SPEED_COUNT; j++) if (SPEEDS[j] == v) ok = true;
    if (!ok || !tsReady) { Serial.println("[シリアル] speed は 75 / 90 / 100 / 110 / 125 / 150"); return; }
    playSpeed = v;
    Serial.printf("[シリアル] 速さ %s倍\n", speedText(v).c_str());
    return;
  }
  if (strcmp(w[0], "pitch") == 0 && n >= 2) {
    int v = atoi(w[1]);
    if (v < PITCH_MIN || v > PITCH_MAX || !pitchReady) { Serial.println("[シリアル] pitch は -6〜6"); return; }
    pitchSemi = v;
    Serial.printf("[シリアル] 高さ %s\n", pitchText(v).c_str());
    return;
  }
  if (strcmp(w[0], "eq") == 0 && n >= 2) {
    int v = atoi(w[1]);
    if (v < 0 || v >= EQ_PRESET_COUNT) { Serial.printf("[シリアル] eq は 0〜%d\n", EQ_PRESET_COUNT - 1); return; }
    eqSetPreset(v);
    return;
  }
  if (strcmp(w[0], "out") == 0 && n >= 2) {
    int m = strcmp(w[1], "bt") == 0 ? OUT_BT : strcmp(w[1], "wired") == 0 ? OUT_WIRED : -1;
    if (m < 0) { Serial.println("[シリアル] out は bt / wired"); return; }
    outWant = m;
    modeReq = m;
    Serial.printf("[シリアル] 出力先を %s に\n", m == OUT_BT ? "BT" : "有線");
    return;
  }
  if (strcmp(w[0], "seekend") == 0 && n >= 2) {
    int v = atoi(w[1]);
    uint32_t tp = totalPcm, pb = playedBytes;
    if (v < 1 || tp == 0) { Serial.println("[シリアル] seekend は 1 以上の秒数"); return; }
    int rest = (int)((tp > pb ? tp - pb : 0) / BYTES_PER_SEC);
    int d = rest - v;
    if (d != 0) seekReq = seekReq + d;
    Serial.printf("[シリアル] 終わりの %d秒前へ(%+d秒)\n", v, d);
    return;
  }
  if (strcmp(w[0], "xf") == 0 && n >= 2) {   // step75: クロスフェードの秒数(0・2・4・6)。設定と同じで、保存もする
    int v = atoi(w[1]);
    for (int k = 0; k < XF_COUNT; k++) {
      if (XF_SECS[k] == v) {
        setXf = k;
        setDirty = true;
        saveSettings();
        Serial.printf("[シリアル] クロスフェード %s\n", XF_NAMES[k]);
        return;
      }
    }
    Serial.println("[シリアル] xf は 0・2・4・6");
    return;
  }
  if (strcmp(w[0], "tap") == 0) {      // step80: BPM の画面の叩く行で決定を押したのと同じ(今の位置)
    if (!tapArmed) { Serial.println("[シリアル] tap は BPM の画面の「叩く」の行で使います"); return; }
    lastInputAt = millis();
    bpmTap(playedBytes);
    return;
  }
  if (strcmp(w[0], "bpm") == 0 && n >= 2 && strcmp(w[1], "lat") == 0) {   // step80: 叩いた位置から引く遅れ
    Serial.printf("[シリアル] 叩いた位置から引く遅れ: 有線 %.3f秒 BT %.3f秒(今は %s)\n", BPM_LAT_WIRED, BPM_LAT_BT,
                  outputMode == OUT_BT ? "BT" : "有線");
    return;
  }
  if (strcmp(w[0], "gmpat") == 0) {    // step86: 視覚化のゆがめ方を番号(0〜)で選ぶ(視覚化を開いているとき。action 22 で開く)
    if (n >= 2 && goomOn && !chartOn) {
      goomSwitchTo(atoi(w[1]));        // step120: 残像を重ねて
      goomPatAt = millis();
      goomOverlay(String("ゆがめ方: ") + gm::PATTERN_NAMES[gm::pattern()]);
    }
    Serial.printf("[シリアル] 視覚化 %s: ゆがめ方 %d = %s(全部で %d)\n", goomOn ? "開いている" : "閉じている", gm::pattern(),
                  gm::PATTERN_NAMES[gm::pattern()], gm::PATTERNS);
    return;
  }
  if (strcmp(w[0], "gmghost") == 0) {  // step120: ゆがめ方を替えるときの残像を使うか(試験用、覚えない)。gmghost 0 / 1
    if (n >= 2) goomGhostOn = atoi(w[1]) != 0;
    Serial.printf("[シリアル] ゆがめ方を替えるときの残像: %s(今 %s、重み %u/256)\n", goomGhostOn ? "使う" : "使わない",
                  gm::ghostImage() ? "残っている" : "なし", (unsigned)goomGhostW);
    return;
  }
  if (strcmp(w[0], "gmcross") == 0) {  // step132: 回る十字を今すぐ出す(視覚化を開いているとき。森・プラズマ・干渉じまでは出ない)
    if (goomOn && !chartOn) gm::crossForce();
    Serial.printf("[シリアル] 回る十字: %s(出た回数 %lu)\n", !(goomOn && !chartOn) ? "視覚化を開いていません" :
                  gm::crossAllowed(gm::pattern()) ? "次の絵から出します" : "この形には出しません", (unsigned long)gm::crossCount());
    return;
  }
  if (strcmp(w[0], "gmfire") == 0) {   // step133: 花火を今すぐ打ち上げる(視覚化を開いているとき。プラズマ・干渉じまでは出ない)
    if (goomOn && !chartOn) gm::fireForce();
    Serial.printf("[シリアル] 花火: %s(開いた数 %lu)\n", !(goomOn && !chartOn) ? "視覚化を開いていません" :
                  gm::fireAllowed(gm::pattern()) ? "次の絵から打ち上げます" : "この形には出しません", (unsigned long)gm::fireCount());
    return;
  }
  if (strcmp(w[0], "gmfix") == 0) {    // step118: 模様を止める(戻るの長押しと同じ)。gmfix 0 / 1
    if (goomOn && !chartOn && (n < 2 || (atoi(w[1]) != 0) != goomFixed)) goomToggleFix();
    Serial.printf("[シリアル] 視覚化のゆがめ方: %s\n", goomFixed ? "固定" : "自動で替える");
    return;
  }
  if (strcmp(w[0], "gmshuf") == 0) {   // step118: 自動で替えるときの次を N 回出す(試験用。模様は替えない)。gmshuf 40
    if (!goomOn || chartOn) { Serial.println("[シリアル] gmshuf は視覚化を開いているときだけ(action 22)"); return; }
    int k = n >= 2 ? atoi(w[1]) : 20;
    if (k < 1) k = 1;
    if (k > 200) k = 200;
    const int save = gm::pattern();
    int cnt[gm::PATTERNS] = { 0 };
    int same = 0, prev = save;
    Serial.print("[シリアル] 次のゆがめ方:");
    for (int i = 0; i < k; i++) {
      const int q = goomShuffleNext();
      Serial.printf(" %d", q);
      if (q == prev) same++;
      cnt[q]++;
      prev = q;
      gm::setPattern(q);                 // 袋は「今の模様」を見るので、順に替えたことにする
    }
    gm::setPattern(save);
    goomBagN = goomBagI = 0;
    int mn = 999, mx = 0;
    for (int q = 0; q < gm::PATTERNS; q++) { if (cnt[q] < mn) mn = cnt[q]; if (cnt[q] > mx) mx = cnt[q]; }
    Serial.printf("\n[シリアル] 続けて同じ %d 回、1つのゆがめ方が出た回数 最少 %d・最多 %d\n", same, mn, mx);
    return;
  }
  if (strcmp(w[0], "ramwatch") == 0) { // step121: BT がつながるときに減る分
    if (n >= 2 && strcmp(w[1], "arm") == 0) rwArm();
    else rwReport();
    return;
  }
  if (strcmp(w[0], "btrest") == 0) {   // step146
    Serial.printf("[シリアル] 有線のとき BT=%s  休み=%d 出力=%s 状態=%d(0 探す 1 手動で切断 2 接続 3 休み) 検索=%d つないでいる=%d 検索回数=%lu つなぎに行った回数=%lu\n",
                  BTW_NAMES[setBtw], (int)a2dp_source.restOn, outputMode == OUT_WIRED ? "有線" : "BT", btState(),
                  (int)a2dp_source.searching(), (int)a2dp_source.connecting(),
                  (unsigned long)a2dp_source.searchCount, (unsigned long)a2dp_source.pageCount);
    return;
  }
  if (strcmp(w[0], "jack") == 0) {     // step149: 有線イヤホンのジャック
    if (n >= 2 && strcmp(w[1], "log") == 0) {
      jackLogUntil = millis() + 10000;
      Serial.println("[シリアル] 10秒、0.1秒ごとに IO35 の mV を出します(挿す・抜く・ボタンを押して値を見る)");
    }
    jackReport();
    return;
  }
  if (strcmp(w[0], "btscan") == 0) {   // step148: 見つかった機器と Class of Device
    BtDev list[BT_SCAN_MAX];
    uint32_t cods[BT_SCAN_MAX];
    portENTER_CRITICAL(&btMux);
    int n = btScanCount;
    memcpy(list, btScan, sizeof(BtDev) * n);
    memcpy(cods, btScanCod, sizeof(uint32_t) * n);
    portEXIT_CRITICAL(&btMux);
    uint32_t now = millis();
    Serial.printf("[シリアル] 見つかった機器 %d 台(メニューの BT機器 で「探す」と増える)\n", n);
    for (int i = 0; i < n; i++) {
      Serial.printf("  %s  %02X:%02X:%02X:%02X:%02X:%02X  分類=0x%06lX(%s%s) 電波=%d %lu秒前%s\n",
                    btLabel(list[i]).c_str(), list[i].addr[0], list[i].addr[1], list[i].addr[2], list[i].addr[3], list[i].addr[4], list[i].addr[5],
                    (unsigned long)cods[i], btCodText(cods[i]), btSenderKind(cods[i]) ? "・送る側" : "",
                    (int)list[i].rssi, (unsigned long)((now - list[i].seenAt) / 1000),
                    btSavedIndex(list[i].addr) >= 0 ? "  覚えている" : "");
    }
    return;
  }
  if (strcmp(w[0], "btoff") == 0) {    // step121: 試験用。BT を手動で切る(メニューの「切断」と同じ)
    a2dp_source.command(BT_CMD_DISCONNECT);
    Serial.println("[シリアル] BT を切ります");
    return;
  }
  if (strcmp(w[0], "bton") == 0) {     // step121: 試験用。覚えている 1台目へつなぐ
    uint8_t a[ESP_BD_ADDR_LEN];
    if (btSavedAddr(0, a) > 0) { a2dp_source.command(BT_CMD_CONNECT, a); Serial.println("[シリアル] 覚えている 1台目へつなぎます"); }
    else Serial.println("[シリアル] 覚えている機器がありません");
    return;
  }
  if (strcmp(w[0], "ram") == 0) {      // step101: 内蔵 RAM を何に使っているか
    ramReport(n >= 2 && strcmp(w[1], "all") == 0);
    return;
  }
  if (strcmp(w[0], "cpu") == 0) {      // step103: cpu = 1回だけ(2回目から差)、cpu 1 / cpu 0 = 2秒ごとに出す・やめる
    if (n >= 2) { cpuLog = w[1][0] == '1'; Serial.printf("[シリアル] CPU の使い方を 2秒ごとに %s\n", cpuLog ? "出します" : "出しません"); }
    else cpuReport();
    return;
  }
  if (strcmp(w[0], "mp3int") == 0) {   // step105: 1 = MP3 デコーダの作業用を内蔵 RAM へ、0 = PSRAM へ(速さを比べる用)
    if (n < 2 || (strcmp(w[1], "0") != 0 && strcmp(w[1], "1") != 0)) {
      Serial.printf("[シリアル] mp3int 0 または 1(今 内蔵RAM に %lu / %lu バイト)\n", (unsigned long)mp3.memInternal(), (unsigned long)mm::totalBytes());
      return;
    }
    mp3MemReq = w[1][0] == '1' ? 1 : 0;
    Serial.println("[シリアル] MP3 デコーダの作業用を動かします(読み込みタスクが次に回ったとき)");
    return;
  }
  if (strcmp(w[0], "dspkeep") == 0) {  // step105: 48kHz の変換・速さ・高さを内蔵 RAM に置くとき、残す内蔵 RAM(次に取り直すときから)
    if (n >= 2) dspKeepInternal = strtoul(w[1], nullptr, 10);
    Serial.printf("[シリアル] dspkeep %lu(dspps 0 で取り直す)\n", (unsigned long)dspKeepInternal);
    return;
  }
  if (strcmp(w[0], "ldforget") == 0) { // step104(試験用): 今の曲を覚えた表から外す(loudness.txt は変えない。再起動で戻る)
    bool gone = false;
    if (ldTable && ldLock && ldPath.length()) {
      xSemaphoreTake(ldLock, portMAX_DELAY);
      int i = ldFind(ldHash(ldPath.c_str()), ldSize);
      if (i >= 0) { memmove(&ldTable[i], &ldTable[i + 1], sizeof(LdEntry) * (ldCount - 1 - i)); ldCount--; gone = true; }
      xSemaphoreGive(ldLock);
    }
    Serial.printf("[シリアル] ldforget: %s %s(次に開いたときから測る)\n", ldPath.c_str(), gone ? "を表から外しました" : "は表にありません");
    return;
  }
  if (strcmp(w[0], "ldfeed") == 0) {   // step103: 0 = 再生しながら大きさを測らない(次に開いた曲から)、1 = 測る
    if (n < 2 || (strcmp(w[1], "0") != 0 && strcmp(w[1], "1") != 0)) { Serial.println("[シリアル] ldfeed 0 または 1"); return; }
    ldFeedOn = w[1][0] == '1';
    if (!ldFeedOn) ldOn = false;       // 今の曲もすぐやめる(この曲は覚えない)
    Serial.printf("[シリアル] 再生しながら大きさを%s\n", ldFeedOn ? "測ります(次に開いた曲から)" : "測りません");
    return;
  }
  if (strcmp(w[0], "dsp") == 0) { dspPrint(); return; }   // step102: 48kHz の変換・速さ・高さの作業用がどこにあるか
  if (strcmp(w[0], "dspps") == 0) {    // step102: 1 = 作業用を PSRAM に置く(速さの違いを測る)、0 = 内蔵 RAM を先に
    if (n < 2 || (strcmp(w[1], "0") != 0 && strcmp(w[1], "1") != 0)) { Serial.println("[シリアル] dspps 0 または 1"); return; }
    dspForcePsram = w[1][0] == '1';
    dspReinit = true;
    rateDirty = true;                  // 読み込みタスクの次の configAudio で取り直す
    Serial.printf("[シリアル] 作業用を %s に置きます(次に音を積むときに取り直す)\n", dspForcePsram ? "PSRAM" : "内蔵RAM(無ければ PSRAM)");
    return;
  }
  if (strcmp(w[0], "tabcheck") == 0) { // step87: 前もって作った係数の表が、ESP32 で計算したものと同じか
    uint32_t t0 = millis();
    int a = rs48::check();
    uint32_t t1 = millis();
    int b = vr::check();
    uint32_t t2 = millis();
    Serial.printf("[シリアル] 表の確かめ: 48kHz の変換 違い %d 個(%lums)、高さ 違い %d 個(%lums)%s\n", a, (unsigned long)(t1 - t0),
                  b, (unsigned long)(t2 - t1), (a == 0 && b == 0) ? "  → 同じ" : "  → 違う(-1 はメモリ不足)");
    return;
  }
  if (strcmp(w[0], "batlog") == 0) {   // step85: 電池の記録の様子。batlog 0|1 でオフ・オン(保存もする)
    if (n >= 2 && (w[1][0] == '0' || w[1][0] == '1') && !w[1][1]) {
      setBLog = w[1][0] - '0';
      setDirty = true;
      saveSettings();
    }
    Serial.printf("[シリアル] 電池の記録: 設定=%s 記録中=%d ファイル=%s 行=%lu 電池=%lumV(今 %lumV, %d%%)%s\n", BLOG_NAMES[setBLog], (int)blogOn,
                  blogPath.length() ? blogPath.c_str() : "(まだ無し)", (unsigned long)blogLines, (unsigned long)batMv, (unsigned long)batRawMv, batPct,
                  blogFail ? " 作れなかった" : "");
    return;
  }
  if (strcmp(w[0], "bpm") == 0) {      // step79: 今の曲の BPM と設定を出す。bpm vzb 1 / bpm xfb 2 / bpm xfq 1 で設定も変える(保存する)
    if (n >= 3) {
      int v = atoi(w[2]);
      int* t = !strcmp(w[1], "vzb") ? &setVzB : !strcmp(w[1], "xfb") ? &setXfB : !strcmp(w[1], "xfq") ? &setXfQ : nullptr;
      int lim = !strcmp(w[1], "vzb") ? VZB_COUNT : !strcmp(w[1], "xfb") ? XFB_COUNT : XFQ_COUNT;
      if (t && v >= 0 && v < lim) { *t = v; setDirty = true; saveSettings(); }
      else { Serial.println("[シリアル] bpm vzb 0/1、bpm xfb 0/1/2、bpm xfq 0/1"); return; }
    }
    Serial.printf("[シリアル] BPM %.2f 最初の拍 %.3f秒  視覚化の拍=%s 重ねる長さ=%s 拍の頭から=%s\n", bpmNow, bpmOffNow,
                  VZB_NAMES[setVzB], XFB_NAMES[setXfB], XFQ_NAMES[setXfQ]);
    bpmPrintMap("[シリアル] 区間", bpmMapNow);   // step82
    if (bpmMapNow.n > 0) {
      float t = (float)playedBytes / BYTES_PER_SEC;
      Serial.printf("[シリアル] 今 %.2f秒 = 区間 %d、%.2f拍目\n", t, bpmSegAt(bpmMapNow, t) + 1, bpmBeatAt(bpmMapNow, t));
    }
    return;
  }
  if (strcmp(w[0], "xfa") == 0 && n >= 2) {  // step75: 重ねない曲(0 = 同じフォルダ、1 = 同じアルバム)。保存もする
    int v = atoi(w[1]);
    if (v < 0 || v >= XFA_COUNT) { Serial.println("[シリアル] xfa は 0(同じフォルダ)・1(同じアルバム)・2(なし)"); return; }
    setXfA = v;
    setDirty = true;
    saveSettings();
    Serial.printf("[シリアル] 重ねない曲: %s\n", XFA_NAMES[v]);
    return;
  }
  bool isLong = n >= 2 && (strcmp(w[1], "long") == 0 || strcmp(w[1], "l") == 0);
  for (int i = 0; i < SB_COUNT; i++) {
    if (strcmp(w[0], SB_NAMES[i]) == 0) {
      serialBtn[i] = isLong ? 2 : 1;
      Serial.printf("[シリアル] %s(%s)\n", SB_NAMES[i], isLong ? "長押し" : "短押し");
      return;
    }
  }
  Serial.printf("[シリアル] 分からないコマンドです: %s(help で一覧)\n", w[0]);
}

// 届いた文字を読んで、1行そろったら実行する(loop から呼ぶ。待たない)
void serialPoll() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialLine[serialLen] = 0;
      if (serialLen > 0) serialCommand(serialLine);
      serialLen = 0;
    } else if (serialLen < (int)sizeof(serialLine) - 1) {
      serialLine[serialLen++] = (char)c;
    }
  }
}

// step87: 起動のどこで時間がかかっているか。millis()(プログラムが動き始めてからの ms)と、前の区切りからの差を出す。
//   loop の最初の 1回が終わったら出さない
static uint32_t bootPrevMs = 0;
static bool     bootMarking = true;
void bootMark(const char* what) {
  if (!bootMarking) return;
  uint32_t t = millis();
  Serial.printf("[起動] %5lums(+%4lums) %s  内蔵RAM 空き=%u 最大ブロック=%u\n", (unsigned long)t, (unsigned long)(t - bootPrevMs), what,
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));   // step101
  bootPrevMs = t;
}

// ---------------- step101: 内蔵 RAM を何に使っているか ----------------
static const int RAM_BIG_MAX = 200;
static uint32_t* ramBigAddr = nullptr;      // 調べる道具そのものが内蔵 RAM を使わないよう、PSRAM に置く
static uint32_t* ramBigSize = nullptr;
static const char** stackOf = nullptr;
static const char** tcbOf = nullptr;
static int      ramBigN, ramBigDrop;
static uint32_t ramBigMin;
static uint32_t ramBktN[5], ramBktSum[5];   // 〜63 / 〜127 / 〜255 / 〜511 / それ以上で一覧に入らなかった
static uint32_t ramUsedAll, ramFreeAll, ramFreeBlocks;

bool ramInBlock(uint32_t p, int i) { return p >= ramBigAddr[i] && p < ramBigAddr[i] + ramBigSize[i]; }

// ---------------- step121: 内蔵 RAM の見張り(BT がつながるときに一時的に減る分を調べる) ----------------
// esp_timer で 2ms ごとに内蔵 RAM の空きを見る(新しいタスクを作らないので、見張りのためのスタックは要らない)。
//   ・BT がつながっていない間は 1秒ごとに「もと」の一覧(使用中のブロック)を取り直す
//   ・空きが前の記録より 256 バイト以上減ったら、その瞬間の一覧を取る(一番減った所が残る)
//   ・BT のイベントごとに、ライブラリが処理する前・後の空きを輪に残す(rwBtEvent)
// シリアル ramwatch で「もと」と「一番減った所」を比べ、増えたブロックを出す。ramwatch arm で今から測り直す。
// 一覧と輪は PSRAM(見張りが内蔵 RAM を使わないように)
const int RW_MAX = 1500, RW_EV_MAX = 64;           // runner 0209 で 400 はあふれた
static uint32_t *rwBaseA = nullptr, *rwBaseS, *rwLowA, *rwLowS;   // もと / 一番減った所 のアドレスと大きさ
static volatile int rwBaseN = 0, rwLowN = 0;
static volatile uint32_t rwBaseFree = 0, rwBaseAt = 0, rwLowFree = 0, rwLowAt = 0, rwLowWalkFree = 0;
static volatile bool rwBusy = false;               // シリアルに出している間は一覧を書きかえない
static volatile bool rwHaveBase = false;
static uint32_t *rwEvMs = nullptr, *rwEvFb, *rwEvFa;
static uint16_t *rwEvId;
static uint8_t  *rwEvMedia, *rwEvA2d;
static volatile uint32_t rwEvN = 0;                // 今までの数(輪の位置 = rwEvN % RW_EV_MAX)
static esp_timer_handle_t rwTimer = nullptr;
static uint32_t* rwWalkA;  static uint32_t* rwWalkS;  static int rwWalkN;   // 一覧を取るときの行き先

int rwWalk(uint32_t* a, uint32_t* s) {
  rwWalkA = a; rwWalkS = s; rwWalkN = 0;
  heap_caps_walk(MALLOC_CAP_INTERNAL, [](walker_heap_into_t, walker_block_info_t b, void*) -> bool {
    if (b.used && rwWalkN < RW_MAX) { rwWalkA[rwWalkN] = (uint32_t)b.ptr; rwWalkS[rwWalkN] = (uint32_t)b.size; rwWalkN++; }
    return true;
  }, nullptr);
  return rwWalkN;
}

void rwBtEvent(uint16_t ev, int media, int a2d, uint32_t freeBefore) {
  if (!rwEvMs) return;
  uint32_t i = rwEvN % RW_EV_MAX;
  rwEvMs[i] = millis(); rwEvId[i] = ev; rwEvMedia[i] = (uint8_t)media; rwEvA2d[i] = (uint8_t)a2d;
  rwEvFb[i] = freeBefore; rwEvFa[i] = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  rwEvN = rwEvN + 1;
}

void rwTick(void*) {
  if (rwBusy) return;
  uint32_t f = heap_caps_get_free_size(MALLOC_CAP_INTERNAL), now = millis();
  if (!a2dp_source.is_connected()) {
    if (!rwHaveBase || now - rwBaseAt >= 1000) {
      rwBaseN = rwWalk(rwBaseA, rwBaseS);
      rwBaseFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
      rwBaseAt = now; rwHaveBase = true;
      rwLowFree = rwLowWalkFree = rwBaseFree; rwLowAt = now; rwLowN = 0;
    }
    return;
  }
  if (!rwHaveBase) return;
  if (f < rwLowFree) { rwLowFree = f; rwLowAt = now; }
  if (f + 256 <= rwLowWalkFree) {
    rwLowN = rwWalk(rwLowA, rwLowS);
    rwLowWalkFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    if (rwLowWalkFree < rwLowFree) { rwLowFree = rwLowWalkFree; rwLowAt = now; }
  }
}

void rwBegin() {
  uint8_t* m = (uint8_t*)heap_caps_calloc(1, RW_MAX * 16 + RW_EV_MAX * 16, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!m) { Serial.println("[RAM見張り] PSRAM が取れないので見張りません"); return; }
  rwBaseA = (uint32_t*)m; rwBaseS = rwBaseA + RW_MAX; rwLowA = rwBaseS + RW_MAX; rwLowS = rwLowA + RW_MAX;
  uint8_t* e = m + RW_MAX * 16;
  rwEvMs = (uint32_t*)e; rwEvFb = rwEvMs + RW_EV_MAX; rwEvFa = rwEvFb + RW_EV_MAX;
  rwEvId = (uint16_t*)(rwEvFa + RW_EV_MAX); rwEvMedia = (uint8_t*)(rwEvId + RW_EV_MAX); rwEvA2d = rwEvMedia + RW_EV_MAX;
  esp_timer_create_args_t a = {};
  a.callback = rwTick;
  a.name = "ramwatch";
  if (esp_timer_create(&a, &rwTimer) == ESP_OK) esp_timer_start_periodic(rwTimer, 2000);
  else Serial.println("[RAM見張り] タイマーを作れません");
}

// シリアル ramwatch arm: 今を「もと」にして、一番減った所を測り直す(つながったままでも)
void rwArm() {
  if (!rwBaseA) { Serial.println("[RAM見張り] 見張っていません"); return; }
  rwBusy = true; delay(5);
  rwBaseN = rwWalk(rwBaseA, rwBaseS);
  rwBaseFree = rwLowFree = rwLowWalkFree = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  rwBaseAt = rwLowAt = millis(); rwLowN = 0; rwHaveBase = true;
  rwBusy = false;
  Serial.printf("[シリアル] 今を「もと」にしました(空き %u、使用中 %d 個)\n", (unsigned)rwBaseFree, rwBaseN);
}

const char* rwEvName(uint16_t ev) {
  switch (ev) {
    case 0: return "接続の状態";      case 1: return "音の状態";     case 2: return "音の形式";
    case 3: return "流れの返事";      case 4: return "A2DP の準備";  case 8: return "遅れの知らせ";
    case 0xff00: return "10秒の合図";
    default: return ev < 16 ? "ほか" : "頼み";
  }
}

void rwReport() {
  if (!rwBaseA) { Serial.println("[RAM見張り] 見張っていません"); return; }
  rwBusy = true;
  delay(5);                                         // 取っている途中の一覧が終わるのを待つ
  uint32_t now = millis();
  Serial.printf("[RAM見張り] 今の空き=%u  起動からの最小=%u  BT=%s  まとめて測る=%s(%s)\n",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                a2dp_source.is_connected() ? "接続" : "未接続", lsHandle ? "動いている" : "止まっている", lsWhy);
  if (!rwHaveBase) { Serial.println("[RAM見張り] まだ「もと」がありません(BT がつながる前に起動して 1秒たつと取ります)"); rwBusy = false; return; }
  Serial.printf("[RAM見張り] もと: %lu ms 前、空き %u、使用中 %d 個\n", (unsigned long)(now - rwBaseAt), (unsigned)rwBaseFree, rwBaseN);
  Serial.printf("[RAM見張り] 一番減った所: %lu ms 前、空き %u(もとから -%d)。一覧は空き %u の時のもの、使用中 %d 個\n",
                (unsigned long)(now - rwLowAt), (unsigned)rwLowFree, (int)rwBaseFree - (int)rwLowFree, (unsigned)rwLowWalkFree, rwLowN);
  // BT のイベント(古い順)
  uint32_t n = rwEvN, from = n > RW_EV_MAX ? n - RW_EV_MAX : 0;
  Serial.printf("[RAM見張り] BT のイベント %lu 個(最後の %lu 個):\n", (unsigned long)n, (unsigned long)(n - from));
  for (uint32_t k = from; k < n; k++) {
    uint32_t i = k % RW_EV_MAX;
    Serial.printf("[RAM見張り]   %8lu ms  %-12s(%5u) 流れ=%2u 接続=%u  空き %6u → %6u(%+d)\n", (unsigned long)rwEvMs[i], rwEvName(rwEvId[i]),
                  (unsigned)rwEvId[i], (unsigned)rwEvMedia[i], (unsigned)rwEvA2d[i], (unsigned)rwEvFb[i], (unsigned)rwEvFa[i],
                  (int)rwEvFa[i] - (int)rwEvFb[i]);
  }
  if (rwLowN == 0) { Serial.println("[RAM見張り] 減った所の一覧はまだありません"); rwBusy = false; return; }
  // タスクのスタック・TCB の名前(今あるタスクだけ。その後に消えたタスクは名前が出ない)
  UBaseType_t nt = uxTaskGetNumberOfTasks();
  TaskStatus_t* ts = (TaskStatus_t*)heap_caps_malloc(sizeof(TaskStatus_t) * (nt + 4), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  UBaseType_t got = ts ? uxTaskGetSystemState(ts, nt + 4, nullptr) : 0;
  // 増えたブロック(一番減った所にあって、もとに無い。アドレスと大きさで比べる)
  uint32_t addSum = 0, delSum = 0; int addN = 0, delN = 0;
  Serial.println("[RAM見張り] 増えたブロック(一番減った所にあって、もとに無い):");
  for (int i = 0; i < rwLowN; i++) {
    bool found = false;
    for (int j = 0; j < rwBaseN; j++) if (rwBaseA[j] == rwLowA[i] && rwBaseS[j] == rwLowS[i]) { found = true; break; }
    if (found) continue;
    addSum += rwLowS[i]; addN++;
    const char* who = "";
    for (UBaseType_t j = 0; j < got; j++) {
      uint32_t sb = (uint32_t)ts[j].pxStackBase, tc = (uint32_t)ts[j].xHandle;
      if (sb >= rwLowA[i] && sb < rwLowA[i] + rwLowS[i]) { who = ts[j].pcTaskName; break; }
      if (tc >= rwLowA[i] && tc < rwLowA[i] + rwLowS[i]) { who = ts[j].pcTaskName; break; }
    }
    if (rwLowS[i] >= 128 || *who) Serial.printf("[RAM見張り]   + %08lx %6u %s\n", (unsigned long)rwLowA[i], (unsigned)rwLowS[i], who);
  }
  for (int j = 0; j < rwBaseN; j++) {
    bool found = false;
    for (int i = 0; i < rwLowN; i++) if (rwBaseA[j] == rwLowA[i] && rwBaseS[j] == rwLowS[i]) { found = true; break; }
    if (!found) { delSum += rwBaseS[j]; delN++; }
  }
  Serial.printf("[RAM見張り] 増えた %d 個 %u バイト(128 バイト未満は数だけ)、消えた %d 個 %u バイト、差 %d\n",
                addN, (unsigned)addSum, delN, (unsigned)delSum, (int)addSum - (int)delSum);
  if (ts) free(ts);
  if (rwBaseN >= RW_MAX || rwLowN >= RW_MAX) Serial.println("[RAM見張り] 一覧があふれました(RW_MAX)");
  rwBusy = false;
}

// ---------------- step103: タスクごとの CPU の使い方(前に呼んだときからの差) ----------------
// FreeRTOS の実行時間(esp_timer の µs)。「1つのコアの何 %」で出す(コア 0・1 で別々に 100%)。1% 未満は出さない。
// IDLE1 が 0% に近ければコア 1 は手いっぱい。読み込みタスクの「そのほか」が、ほかのどのタスクに取られたかを見る
const int CPU_MAX_TASKS = 40;
static TaskHandle_t cpuPrevH[CPU_MAX_TASKS];
static uint32_t     cpuPrevT[CPU_MAX_TASKS];
static int          cpuPrevN = 0;
static uint32_t     cpuPrevAt = 0;

void cpuReport() {
  TaskStatus_t* ts = (TaskStatus_t*)heap_caps_malloc(sizeof(TaskStatus_t) * CPU_MAX_TASKS, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!ts) return;
  uint32_t total = 0;
  UBaseType_t got = uxTaskGetSystemState(ts, CPU_MAX_TASKS, &total);
  uint32_t now = (uint32_t)esp_timer_get_time();
  uint32_t span = now - cpuPrevAt;
  if (cpuPrevAt && span) {
    Serial.print("[CPU] ");
    // コア 1 → コア 0 → どちらでも の順に、大きい順
    for (int pass = 0; pass < 3; pass++) {
      int want = pass == 0 ? 1 : pass == 1 ? 0 : 2;
      bool used[CPU_MAX_TASKS] = {};
      for (;;) {
        int best = -1; uint32_t bestD = 0;
        for (UBaseType_t j = 0; j < got; j++) {
          int core = (int)ts[j].xCoreID; if (core > 1) core = 2;
          if (core != want || used[j]) continue;
          uint32_t prev = 0;
          for (int i = 0; i < cpuPrevN; i++) if (cpuPrevH[i] == ts[j].xHandle) { prev = cpuPrevT[i]; break; }
          uint32_t d = ts[j].ulRunTimeCounter - prev;
          if (best < 0 || d > bestD) { best = j; bestD = d; }
        }
        if (best < 0) break;
        used[best] = true;
        uint32_t pct = (uint32_t)((uint64_t)bestD * 100 / span);
        if (pct >= 1) Serial.printf("%s%s=%lu%% ", want == 2 ? "*" : (want == 0 ? "0:" : "1:"), ts[best].pcTaskName, (unsigned long)pct);
      }
    }
    Serial.println();
  }
  cpuPrevN = 0;
  for (UBaseType_t j = 0; j < got && cpuPrevN < CPU_MAX_TASKS; j++) {
    cpuPrevH[cpuPrevN] = ts[j].xHandle;
    cpuPrevT[cpuPrevN] = ts[j].ulRunTimeCounter;
    cpuPrevN++;
  }
  cpuPrevAt = now;
  free(ts);
}

void ramReport(bool all) {
  if (!ramBigAddr) {
    uint8_t* m = (uint8_t*)heap_caps_malloc(RAM_BIG_MAX * 16, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!m) { Serial.println("[RAM] PSRAM が取れません"); return; }
    ramBigAddr = (uint32_t*)m;
    ramBigSize = (uint32_t*)(m + RAM_BIG_MAX * 4);
    stackOf = (const char**)(m + RAM_BIG_MAX * 8);
    tcbOf = (const char**)(m + RAM_BIG_MAX * 12);
  }
  ramBigMin = all ? 64 : 512;
  ramBigN = ramBigDrop = 0;
  ramUsedAll = ramFreeAll = ramFreeBlocks = 0;
  for (int k = 0; k < 5; k++) ramBktN[k] = ramBktSum[k] = 0;
  // 一覧を取る間は何も出さない(ヒープの鍵を持っている)
  heap_caps_walk(MALLOC_CAP_INTERNAL, [](walker_heap_into_t, walker_block_info_t b, void*) -> bool {
    uint32_t sz = (uint32_t)b.size;
    if (!b.used) { ramFreeAll += sz; ramFreeBlocks++; return true; }
    ramUsedAll += sz;
    if (sz >= ramBigMin && ramBigN < RAM_BIG_MAX) { ramBigAddr[ramBigN] = (uint32_t)b.ptr; ramBigSize[ramBigN] = sz; ramBigN++; return true; }
    int k = sz < 64 ? 0 : sz < 128 ? 1 : sz < 256 ? 2 : sz < 512 ? 3 : 4;
    ramBktN[k]++; ramBktSum[k] += sz;
    return true;
  }, nullptr);

  Serial.printf("[RAM] 内蔵RAM 空き=%u 最小=%u 最大ブロック=%u  (一覧: 使用中 %u / 空き %u バイト・%u かたまり)\n",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL), (unsigned)ramUsedAll, (unsigned)ramFreeAll, (unsigned)ramFreeBlocks);
  Serial.printf("[RAM] DMA が使える所の空き=%u  PSRAM 空き=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

  // タスク: 名前・コア・スタック(ヒープの中なら、そのブロックの大きさ = スタックの大きさ)・残りの最小
  //   (step103 の cpuReport も同じ uxTaskGetSystemState を使う)
  for (int i = 0; i < ramBigN; i++) stackOf[i] = tcbOf[i] = nullptr;
  UBaseType_t nt = uxTaskGetNumberOfTasks();
  TaskStatus_t* ts = (TaskStatus_t*)heap_caps_malloc(sizeof(TaskStatus_t) * (nt + 4), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint32_t stackSum = 0;
  if (ts) {
    UBaseType_t got = uxTaskGetSystemState(ts, nt + 4, nullptr);
    Serial.printf("[RAM] タスク %u 個\n", (unsigned)got);
    for (UBaseType_t j = 0; j < got; j++) {
      uint32_t base = (uint32_t)ts[j].pxStackBase, sz = 0;
      for (int i = 0; i < ramBigN; i++) {
        if (ramInBlock(base, i)) { sz = ramBigSize[i]; stackOf[i] = ts[j].pcTaskName; }
        if (ramInBlock((uint32_t)ts[j].xHandle, i)) tcbOf[i] = ts[j].pcTaskName;
      }
      stackSum += sz;
      int core = (int)ts[j].xCoreID;
      Serial.printf("[RAM]   %-16s コア%s 優先度%2u スタック %5u(%s %08lx) 残り最小 %5u\n", ts[j].pcTaskName,
                    core > 1 ? "-" : (core == 0 ? "0" : "1"), (unsigned)ts[j].uxCurrentPriority, (unsigned)sz,
                    sz ? "ヒープ" : "静的など", (unsigned long)base, (unsigned)(ts[j].usStackHighWaterMark * sizeof(StackType_t)));
    }
    free(ts);
  }
  Serial.printf("[RAM] ヒープのタスクのスタック 合計 %u\n", (unsigned)stackSum);

  // 使用中ブロック(大きい順ではなくアドレス順)
  Serial.printf("[RAM] 使用中ブロック %u バイト以上: %d 個%s\n", (unsigned)ramBigMin, ramBigN, ramBigN >= RAM_BIG_MAX ? "(一覧があふれた)" : "");
  uint32_t bigSum = 0;
  for (int i = 0; i < ramBigN; i++) {
    uint32_t a = ramBigAddr[i];
    const char* name = stackOf[i] ? "スタック" : tcbOf[i] ? "TCB" : "";
    const char* who  = stackOf[i] ? stackOf[i] : tcbOf[i] ? tcbOf[i] : "";
    if (!*name) {
      if (a == (uint32_t)goomLine[0] || a == (uint32_t)goomLine[1]) { name = "全画面の絵の DMA 行"; }
      else if (a == (uint32_t)vizWork) { name = "視覚化の作業用(FFT)"; }
    }
    bigSum += ramBigSize[i];
    Serial.printf("[RAM]   %08lx %6u %s %s\n", (unsigned long)a, (unsigned)ramBigSize[i], name, who);
  }
  Serial.printf("[RAM] 一覧の合計 %u\n", (unsigned)bigSum);
  static const char* BK[5] = { "〜63", "64〜127", "128〜255", "256〜511", "512〜(一覧外)" };
  for (int k = 0; k < 5; k++) if (ramBktN[k]) Serial.printf("[RAM]   小さいブロック %-14s %4u 個 合計 %6u\n", BK[k], (unsigned)ramBktN[k], (unsigned)ramBktSum[k]);
}

// ---------------- step141: アラーム ----------------

int64_t alNow() { return (int64_t)time(nullptr); }

// 次に鳴らす時刻(「もう一度」も。0 = なし、または時計が合っていない)
int64_t alNext() {
  if (!rtcValid) return 0;
  int64_t now = alNow();
  int64_t n = al::next(max(now, alFired), setAlm, setAlH, setAlT * AL_STEP_MIN);
  if (alSnoozeAt > now && (n == 0 || alSnoozeAt < n)) n = alSnoozeAt;
  return n;
}

// 自動で電源を切ってはいけない間(鳴っている・もう一度を待っている・もうすぐ鳴る)
bool alBusy() {
  if (alRing) return true;
  int64_t n = alNext();
  return n > 0 && n - alNow() <= AL_SNOOZE_SEC + 60;
}

String alClock(int64_t t) {
  char b[12];
  snprintf(b, sizeof(b), "%d:%02d", (int)(t / 3600 % 24), (int)(t / 60 % 60));
  return b;
}
String alLeft(int64_t sec) {           // 「8時間20分」「3日と2時間」
  int m = (int)((sec + 59) / 60);
  if (m >= 1440) return String(m / 1440) + "日と" + String(m / 60 % 24) + "時間";
  if (m >= 60) return String(m / 60) + "時間" + String(m % 60) + "分";
  return String(m) + "分";
}

// 鳴らし始める。t は決めてあった時刻
void alStart(int64_t t) {
  bool once = setAlm == al::M_ONCE && al::next(t - 1, setAlm, setAlH, setAlT * AL_STEP_MIN) == t;
  alFired = t;
  alSnoozeAt = 0;
  if (goomOn) goomClose(false);
  fkMsgShown = false;
  enterPlayer();                       // 一覧・プルダウンを閉じる
  if (once) { setAlm = al::M_OFF; setDirty = true; saveSettings(); }
  sleepSet(0);
  sleepGain = 0;                       // だんだん大きくする(alTick)
  alVolWas = volume;
  alFadeAt = 0;
  alRingAt = millis();
  alRing = true;
  alWoke = false;
  setVolume((ALV_PCT[setAlV] * 127 + 99) / 100);
  enforceVolLimit();
  // step142: 鳴らすもの
  alPrevUntil = 0;
  alTone = false;
  alRepWas = -1;
  const char* how = ALS_NAMES[ALS_RESUME];
  if (setAls == ALS_TONE) {
    alUseTone(nullptr);
    how = ALS_NAMES[ALS_TONE];
  } else if (setAls == ALS_PICK && alPlayPick()) {
    how = ALS_NAMES[ALS_PICK];
  } else if (setAls == ALS_PICK) {
    alUseTone("選んだ曲・フォルダが見つかりません");
    how = "アラーム音(選んだ曲が無い)";
  } else {
    paused = false;
  }
  blForceOff = false;
  lastInputAt = millis();
  updateBacklight();
  alDraw(true);
  Serial.printf("アラーム: 鳴らします(%s、%s、音量 %d、出力 %s、BT %s)\n", alClock(t).c_str(), how, (int)volume, outputMode == OUT_BT ? "BT" : "有線",
                a2dp_source.is_connected() ? "つながっている" : "つながっていない");
}

// 止める。snooze なら 5分後にもう一度
void alStop(bool snooze) {
  if (!alRing) return;
  paused = true;
  alTone = false;                      // step142
  delay(60);                           // 止まってから音量を戻す
  alRing = false;
  if (alRepWas >= 0) { repeatMode = alRepWas; alRepWas = -1; }   // step142: 選んだ曲の 1曲リピートを戻す
  sleepGain = 32768;
  setVolume(alVolWas);
  if (snooze) alSnoozeAt = alNow() + AL_SNOOZE_SEC;
  lastInputAt = millis();
  lcd.fillScreen(COL_BG);
  drawStaticParts();
  playerDirty = true;
  fkNotice(snooze ? "5分後にもう一度鳴らします" : "アラームを止めました");
  Serial.printf("アラーム: 止めました%s\n", snooze ? "(5分後にもう一度)" : "");
}

// 鳴っている間の画面。時刻は 1秒ごとに色を入れ替える
void alDraw(bool all) {
  static uint32_t last = 0;
  static int lastSt = -1;
  uint32_t s = millis() / 1000;
  int st = alTone ? (outputMode == OUT_WIRED || a2dp_source.is_connected() ? 4 : 0)   // step142: アラーム音
         : noPlayable ? 3 : outputMode == OUT_WIRED ? 2 : a2dp_source.is_connected() ? 1 : 0;
  if (!all && s == last && st == lastSt) return;
  if (all) {
    lcd.fillScreen(COL_BG);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextDatum(middle_center);
    lcd.setTextColor(COL_TEXT, COL_BG);
    lcd.drawString("アラーム", 120, 24);
    lcd.drawString("戻る: 5分後にもう一度", 120, 190);
    lcd.drawString("ほかのボタン: 止める", 120, 216);
  }
  if (all || s != last) {
    bool inv = s % 2;
    uint16_t bg = inv ? COL_TEXT : COL_BG;
    lcd.fillRect(20, 50, 200, 76, bg);
    lcd.setFont(&fonts::Font7);
    lcd.setTextDatum(middle_center);
    lcd.setTextColor(inv ? COL_BG : COL_TEXT);
    lcd.drawString(alClock(alNow()).c_str(), 120, 88);
  }
  if (all || st != lastSt) {
    lcd.fillRect(0, 142, 240, 24, COL_BG);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextDatum(middle_center);
    lcd.setTextColor(st == 1 || st == 2 || st == 4 ? COL_OK : COL_WARN, COL_BG);
    lcd.drawString(st == 0 ? "イヤホンを探しています" : st == 3 ? "鳴らせる曲がありません" : st == 4 ? "アラーム音を鳴らしています" : "鳴らしています", 120, 154);
  }
  last = s;
  lastSt = st;
}

// loop から毎回
void alTick() {
  static int64_t prev = 0;             // 前に見た時刻
  static int  lastKey = -1;
  static bool prepDone = false;
  if (alPrevUntil && (int32_t)(millis() - alPrevUntil) >= 0) {   // step142: 試しに鳴らすのをやめる
    alPrevUntil = 0;
    if (!alRing) alTone = false;
    Serial.println("アラーム音: 試しをやめました");
  }
  if (alRing) {
    lastInputAt = millis();            // 画面を消さない
    if (!alTone && noPlayable && millis() - alRingAt >= AL_TONE_FALLBACK_MS) {   // step142: 曲を鳴らせない
      alUseTone("曲を鳴らせません");
      alDraw(true);
    }
    if (alFadeAt == 0) { if (consumerActive() && (alTone || !noPlayable)) alFadeAt = millis(); }
    else {
      uint32_t e = millis() - alFadeAt;
      uint32_t q = e >= AL_FADE_MS ? 32768 : 4096 + (uint32_t)((uint64_t)e * (32768 - 4096) / AL_FADE_MS);
      sleepGain = (int32_t)((q * q) >> 15);
    }
    if (millis() - alRingAt >= AL_RING_MS) alStop(false);
    prev = alNow();
    return;
  }
  // 値を変え終わったら「あと 8時間20分」
  int key = setAlm * 10000 + setAlH * 100 + setAlT;
  if (lastKey < 0) lastKey = key;
  else if (key != lastKey && !setEditing) {
    alSnoozeAt = 0;                    // 変えたら「もう一度」はやめる
    lastKey = key;
    int64_t n = alNext();
    if (setAlm != al::M_OFF) fkNotice(n ? ("アラーム あと" + alLeft(n - alNow())).c_str() : "時計が合っていません");
  }
  if (!rtcValid) return;
  int64_t now = alNow();
  if (now == prev) return;
  if (prev == 0 || now < prev || now - prev > AL_LATE_SEC) prev = now - 1;   // 起きた直後・時計を合わせた
  int64_t hit = 0;
  if (alSnoozeAt && now >= alSnoozeAt) {
    if (now - alSnoozeAt < AL_LATE_SEC) hit = alSnoozeAt;
    alSnoozeAt = 0;
  }
  if (!hit) {
    int64_t n = al::next(prev, setAlm, setAlH, setAlT * AL_STEP_MIN);
    if (n && n <= now && n != alFired) hit = n;
  }
  prev = now;
  if (hit) { prepDone = false; alStart(hit); lastKey = -1; return; }   // 「1回だけ」がオフになるので、値を変えたと思わないように
  // もうすぐ鳴る: BT を手で切ってあれば、つなぎに行く
  int64_t n = alNext();
  bool prep = n > 0 && n - now <= AL_PREP_SEC;
  if (prep && !prepDone && outputMode == OUT_BT && !a2dp_source.is_connected() && a2dp_source.manualOff) {
    uint8_t a[ESP_BD_ADDR_LEN];
    if (btSavedAddr(0, a) > 0) { a2dp_source.command(BT_CMD_CONNECT, a); Serial.println("アラーム: もうすぐ鳴るので BT をつなぎます"); }
  }
  prepDone = prep;
}

// ---------------- step142: 鳴らすもの・アラーム音 ----------------
int16_t alSin[257];                    // 1周を 256(Q15)
int16_t alExp[258];                    // e^(-i/64)(Q15)
volatile bool alTabReady = false;
struct AlNote { uint32_t at; uint16_t hz; };
const AlNote AL_CHIME[2] = { { 0, 659 }, { 26460, 523 } };                              // ミ・ド(0.6秒あけて)、2秒でくり返す
const AlNote AL_SOFT[4]  = { { 0, 523 }, { 9702, 659 }, { 19404, 784 }, { 29106, 1047 } };   // ド・ミ・ソ・ド(0.22秒ずつ)、2.4秒でくり返す

void alToneInit() {
  if (alTabReady) return;
  for (int i = 0; i <= 256; i++) alSin[i] = (int16_t)lrintf(32767.0f * sinf(2.0f * (float)M_PI * i / 256.0f));
  for (int i = 0; i < 258; i++) alExp[i] = (int16_t)lrintf(32767.0f * expf(-i / 64.0f));
  alTabReady = true;
}

// 鳴り始めから t フレームの減り方(Q15)。k = 64×65536 ÷ (1/e になるフレーム数)
static inline int32_t alDecay(uint32_t t, uint32_t k) {
  uint32_t p = t * k;
  uint32_t i = p >> 16;
  if (i >= 256) return 0;
  int32_t a = alExp[i], b = alExp[i + 1];
  return a + (((b - a) * (int32_t)(p & 0xFFFF)) >> 16);
}

// アラーム音を frames フレーム作る(出力側: BT のコールバック・i2sTask)。だんだん大きくするのは sleepGain
void alToneFill(int16_t* lr, size_t frames) {
  if (!alTabReady) { memset(lr, 0, frames * 4); return; }
  uint32_t n = alToneN;
  const int kind = setAlK;
  const int32_t g = sleepGain;
  for (size_t i = 0; i < frames; i++, n++) {
    int32_t env = 0, h2 = 0, h3 = 0;   // 大きさ・2倍と 3倍の音の割合(Q15)
    uint32_t ph = 0;
    if (kind == 0) {                   // 電子音: ピッ(0.08秒鳴らして 0.07秒休む)を 4回と 0.5秒休み = 1.1秒
      uint32_t c = n % 48510;
      if (c < 26460) {
        uint32_t k = c % 6615;
        if (k < 3528) {
          uint32_t r = k < 3528 - k ? k : 3528 - k;   // 3ms で上げ下げ(プツッとしないように)
          env = r >= 132 ? 32767 : (int32_t)(r * 32767 / 132);
          ph = k * (2048u * 97392u);   // 2048Hz(2^32 ÷ 44100 = 97391.5)
          h3 = 6000;
        }
      }
    } else {                           // チャイム・やさしい: 音を順に鳴らし、だんだん消える
      const AlNote* nt = kind == 1 ? AL_CHIME : AL_SOFT;
      int j = kind == 1 ? 1 : 3;
      uint32_t c = n % (kind == 1 ? 88200u : 105840u);
      while (j > 0 && nt[j].at > c) j--;
      uint32_t t = c - nt[j].at;
      env = alDecay(t, kind == 1 ? 190 : 272);   // 0.5秒・0.35秒で 1/e
      if (t < 220) env = env * (int32_t)t / 220; // 5ms で立ち上げる
      ph = t * ((uint32_t)nt[j].hz * 97392u);
      h2 = kind == 1 ? 9000 : 4000;
      h3 = kind == 1 ? 3000 : 0;
    }
    int32_t s = 0;
    if (env > 0) {
      int32_t w = alSin[ph >> 24] + ((alSin[(ph * 2) >> 24] * h2) >> 15) + ((alSin[(ph * 3) >> 24] * h3) >> 15);
      s = (int32_t)(((int64_t)w * env * AL_TONE_AMP) >> 30);
      s = (s * g) >> 15;
      if (s > 32767) s = 32767; else if (s < -32768) s = -32768;
    }
    lr[2 * i] = lr[2 * i + 1] = (int16_t)s;
  }
  alToneN = n;
}

// アラーム音にする(曲は一時停止のまま)。画面は呼んだ所が描く
void alUseTone(const char* why) {
  alToneInit();
  alToneN = 0;
  paused = true;
  alTone = true;
  Serial.printf("アラーム: アラーム音(%s)を鳴らします%s%s\n", ALK_NAMES[setAlK], why ? "。" : "", why ? why : "");
}

// 試しに ms だけ鳴らす(鳴っている間は何もしない)
void alPreview(uint32_t ms) {
  if (alRing) return;
  alToneInit();
  alToneN = 0;
  alTone = true;
  alPrevUntil = millis() + ms;
  if (alPrevUntil == 0) alPrevUntil = 1;
  Serial.printf("アラーム音: %s を試しに鳴らします(音量 %d)\n", ALK_NAMES[setAlK], (int)volume);
}

// 選んだ曲・フォルダを再生リストにして鳴らす。見つからなければ false
bool alPlayPick() {
  if (alPath.length() == 0 || alPath[0] != '/') return false;
  bool folder = alPath.endsWith("/");
  int sl = alPath.lastIndexOf('/');
  String dir = folder ? alPath : alPath.substring(0, sl + 1);
  String name = folder ? String() : alPath.substring(sl + 1);
  NameList list;
  const char* dirs[] = { dir.c_str() };
  collectEntries(dirs, 1, 1 << K_AUDIO, false, list);
  int idx = -1;
  if (!folder) {
    for (int i = 0; i < list.size() && idx < 0; i++) if (strcmp(list.name(i), name.c_str()) == 0) idx = i;
    for (int i = 0; i < list.size() && idx < 0; i++) if (strcasecmp(list.name(i), name.c_str()) == 0) idx = i;
  }
  if (list.size() == 0 || (!folder && idx < 0)) {
    Serial.printf("アラーム: %s が見つかりません(フォルダの曲 %d)\n", alPath.c_str(), list.size());
    return false;
  }
  if (!folder) { alRepWas = repeatMode; repeatMode = REP_ONE; }   // 選んだ曲をくり返す(止めたら戻す)
  srcKind = SRC_FOLDER;
  srcPath = dir;
  setQueue(list, dir, idx);            // paused = false にする
  Serial.printf("アラーム: %s を鳴らします%s\n", alPath.c_str(), folder ? "(フォルダの頭から)" : "(1曲リピート)");
  return true;
}

// 追加先の画面の「アラームで鳴らす」
void alSetPick() {
  browse.release();
  alPath = addPath;
  setAls = ALS_PICK;
  setDirty = true;
  saveSettings();
  Serial.printf("アラームで鳴らす: %s\n", alPath.c_str());
  showToast("アラームに使います");
  returnFromAdd();
}

// 設定の行に出す名前(曲は拡張子なし、フォルダは最後に "/"。長ければ 6字 +「…」)
String alPickLabel() {
  if (alPath.length() == 0) return "未選択";
  String s;
  if (alPath == "/") return "一番上/";
  if (alPath.endsWith("/")) {
    String d = alPath.substring(0, alPath.length() - 1);
    s = d.substring(d.lastIndexOf('/') + 1) + "/";
  } else {
    s = displayName(alPath.c_str());
  }
  int chars = 0;
  for (unsigned i = 0; i < s.length(); chars++) {
    if (chars == 6) return s.substring(0, i) + "…";
    uint8_t c = (uint8_t)s[i];
    i += c < 0x80 ? 1 : (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : 4;
  }
  return s;
}

// step143: 電池の電圧を 1つ覚える
void alBatAdd(uint8_t k, uint32_t mv) {
  if (usbPowered()) k |= AB_USB;
  int i = alBatN < AL_BAT_MAX ? alBatN++ : AL_BAT_MAX - 1;
  alBatT[i] = alNow();
  alBatMv[i] = (uint16_t)min<uint32_t>(mv, 65535);
  alBatK[i] = k;
}

const char* alBatKind(uint8_t k) {
  k &= 0x7F;
  return k == AB_SLEEP ? "眠る前" : k == AB_TIMER ? "起きた" : "ボタンで起きた";
}

// step143: 覚えている記録をシリアルへ
void alBatReport() {
  Serial.printf("アラーム待ちの電池: %d 個%s\n", (int)alBatN, alBatSaved ? "(SD に書いた)" : "");
  for (int i = 0; i < alBatN; i++)
    Serial.printf("  %2d %s %s %umV%s\n", i, alClock(alBatT[i]).c_str(), alBatKind(alBatK[i]), (unsigned)alBatMv[i], (alBatK[i] & AB_USB) ? " USB" : "");
  if (alBatN >= 2) {
    float h = (float)(alBatT[alBatN - 1] - alBatT[0]) / 3600.0f;
    int d = (int)alBatMv[0] - (int)alBatMv[alBatN - 1];
    Serial.printf("  %.2f 時間で %dmV 下がった(1時間に %.1fmV)。残量の目安 %d%% → %d%%\n", h, d, h > 0.01f ? d / h : 0.0f,
                  batteryPercent(alBatMv[0]), batteryPercent(alBatMv[alBatN - 1]));
  }
}

// step143: 起きて 3秒後に 1回、まだ書いていない記録を /.batlog に書く(loop から)
void alBatFlushCheck() {
  if (alBatFlushDone || millis() < 3000) return;
  alBatFlushDone = true;
  if (alBatSaved || alBatN < 2) return;
  alBatReport();
  String keep = blogPath;              // 普段の記録のファイルとは分ける
  uint32_t keepLines = blogLines;
  blogPath = "";
  if (!blogOpenNew()) { blogPath = keep; return; }
  File f = SD.open(blogPath, FILE_APPEND);
  if (f) {
    for (int i = 0; i < alBatN; i++) {
      uint32_t s = (uint32_t)max<int64_t>(0, alBatT[i] - alBatT[0]);
      f.printf("%lu,%lu:%02lu,%u,%u,%d,0,-,0,0,0,\"アラーム待ち %s %s%s\"\n", (unsigned long)s, (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60),
               (unsigned)alBatMv[i], (unsigned)alBatMv[i], batteryPercent(alBatMv[i]), alBatKind(alBatK[i]), alClock(alBatT[i]).c_str(),
               (alBatK[i] & AB_USB) ? " USB" : "");
    }
    f.close();
    alBatSaved = true;
    Serial.printf("アラーム待ちの電池: %s に %d 行書きました\n", blogPath.c_str(), (int)alBatN);
  } else {
    Serial.printf("アラーム待ちの電池: %s に書けません\n", blogPath.c_str());
  }
  blogPath = keep;
  blogLines = keepLines;
}

// 電源を保持したまま、タイマーとボタンで起きるように眠る(戻らない)。液晶には触らない
void alSleepNow() {
  uint32_t s = al::nap(alWake - AL_PREP_SEC - alNow());
  Serial.printf("アラーム待ち: %s に鳴らします。%lu秒 眠ります\n", alClock(alWake).c_str(), (unsigned long)s);
  Serial.flush();
  gpio_config_t io = {};
  io.pin_bit_mask = 1ULL << LCD_BL;
  io.mode = GPIO_MODE_OUTPUT;
  gpio_config(&io);
  gpio_set_level((gpio_num_t)LCD_BL, 0);
  gpio_hold_en((gpio_num_t)LCD_BL);
  gpio_set_level((gpio_num_t)POWER_HOLD, 1);
  gpio_hold_en((gpio_num_t)POWER_HOLD);      // 眠っている間も 3.3V を止めない
  gpio_deep_sleep_hold_en();
  rtc_gpio_pullup_en((gpio_num_t)BTN_MENU);
  rtc_gpio_pulldown_dis((gpio_num_t)BTN_MENU);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BTN_MENU, 0);
  esp_sleep_enable_ext1_wakeup(1ULL << POWER_BTN, ESP_EXT1_WAKEUP_ANY_HIGH);
  esp_sleep_enable_timer_wakeup((uint64_t)s * 1000000ULL);
  esp_deep_sleep_start();
}

// setup の初めに(タイマーで起きたとき)。まだ早ければまた眠る
void alWakeCheck() {
  bool byUser = digitalRead(BTN_MENU) == LOW || digitalRead(POWER_BTN) == HIGH;
  if (USB_SENSE) { analogSetPinAttenuation(USB_ADC, ADC_11db); readUsb(); }
  batMv = readBatteryMv();
  alBatAdd(byUser ? AB_BUTTON : AB_TIMER, batMv);   // step143
  if (byUser) return;                  // 使う人が起こした
  Serial.printf("アラーム待ち: 起きました(電池 %lumV)\n", (unsigned long)batMv);
  if (batMv >= BAT_NONE_MV && batMv < BAT_OFF_MV && !usbPowered()) {
    Serial.println("アラーム待ち: 電池がなくなったので、電源を切ります");
    alWake = 0;
    Serial.flush();
    digitalWrite(POWER_HOLD, LOW);
    delay(5000);
    digitalWrite(POWER_HOLD, HIGH);          // まだ動いている = USB がつながった。普通に起動する
    return;
  }
  if (alWake - AL_PREP_SEC - alNow() > 1) alSleepNow();   // 戻らない
  alWoke = true;
  Serial.println("アラーム待ち: もうすぐ鳴るので起動します");
}

// アラーム待ちで眠る(powerOff と同じく保存して止めてから)
void alSleep(const char* why) {
  int64_t n = alNext();
  if (n == 0) { powerOff(why); return; }
  Serial.printf("アラーム待ちで眠ります: %s\n", why);
  paused = true;
  saveResume();
  saveSettings();
  blogNote(why);
  setLeds(0);
  lcd.setBrightness(blNormal());
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString("アラーム待ちで眠ります", 120, 90);
  lcd.drawString((alClock(n) + " に鳴らします").c_str(), 120, 120);
  lcd.drawString(("あと" + alLeft(n - alNow())).c_str(), 120, 150);
  readerStop = true;
  uint32_t t0 = millis();
  while (readerHandle && !readerStopped && millis() - t0 < 2000) delay(10);
  SD.end();
  delay(1500);
  lcd.setBrightness(0);
  lcd.sleep();
  while (digitalRead(BTN_MENU) == LOW || digitalRead(POWER_BTN) == HIGH) delay(10);   // 押したままだとすぐ起きる
  delay(50);
  alWake = n;
  alBatN = 0;                          // step143: 新しく記録を始める
  alBatSaved = false;
  batMv = readBatteryMv();
  alBatAdd(AB_SLEEP, batMv);
  alSleepNow();
}

// スリープタイマー・自動で電源を切る: アラームがオンなら、アラーム待ちで眠る
void alOffOrWait(const char* why) {
  if (alNext()) alSleep(why);
  else powerOff(why);
}

// 電源の長押し・メニューの「電源を切る」: アラームがオンなら聞く(8秒 何もしなければアラーム待ち)
void alAskOff(const char* why) {
  int64_t n = alNext();
  if (n == 0) { powerOff(why); return; }
  if (goomOn) goomClose(false);
  enterPlayer();
  blForceOff = false;
  lastInputAt = millis();
  updateBacklight();
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_WARN, COL_BG);
  lcd.drawString(("アラーム " + alClock(n)).c_str(), 120, 40);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString("決定: アラーム待ちで眠る", 120, 86);
  lcd.drawString("電源: 本当に切る", 120, 116);
  lcd.drawString("(切ると鳴りません)", 120, 138);
  lcd.drawString("戻る: やめる", 120, 168);
  uint32_t t0 = millis();
  int shown = -1;
  for (;;) {
    int left = 8 - (int)((millis() - t0) / 1000);
    if (left <= 0) { alSleep(why); return; }
    if (left != shown) {
      shown = left;
      lcd.fillRect(0, 200, 240, 24, COL_BG);
      lcd.setTextColor(COL_LABEL, COL_BG);
      lcd.drawString((String(left) + "秒で眠ります").c_str(), 120, 212);
    }
    expanderRead();
    bool m = btnMenu.poll() == EV_SHORT, b = btnBack.poll() == EV_SHORT;
    bool pw = btnPower.poll() == EV_SHORT;   // 長押しで来たときは、離して押し直すまで来ない
    if (setBswp) { bool x = m; m = b; b = x; }
    if (m) { alSleep(why); return; }
    if (pw) { powerOff(why); return; }
    if (b) break;
    updateLeds();
    delay(10);
  }
  lastInputAt = millis();
  lcd.fillScreen(COL_BG);
  drawStaticParts();
  playerDirty = true;
}

// シリアル alarm / alarm in 秒 / alarm sleep / alarm stop
void alCmd(const char* a, const char* b) {
  if (a && strcmp(a, "in") == 0 && b && atoi(b) > 0) {
    if (!rtcValid) { Serial.println("[シリアル] 時計が合っていません"); return; }
    alSnoozeAt = alNow() + atoi(b);
  } else if (a && strcmp(a, "sleep") == 0) { alOffOrWait("シリアル"); return; }
  else if (a && strcmp(a, "bat") == 0) { alBatReport(); return; }   // step143
  else if (a && strcmp(a, "stop") == 0) { if (alRing) alStop(false); alSnoozeAt = 0; }
  else if (a && strcmp(a, "tone") == 0) {   // step142: 試しに鳴らす
    if (b && atoi(b) >= 0 && atoi(b) < ALK_COUNT && setAlK != atoi(b)) { setAlK = atoi(b); setDirty = true; saveSettings(); }
    alPreview(AL_PREVIEW_MS);
  } else if (a && strcmp(a, "src") == 0) {
    if (b && atoi(b) >= 0 && atoi(b) < ALS_COUNT) { setAls = atoi(b); setDirty = true; saveSettings(); }
  } else if (a && strcmp(a, "path") == 0 && b && b[0] == '/') {
    alPath = b;
    setAls = ALS_PICK;
    setDirty = true;
    saveSettings();
  }
  Serial.printf("[シリアル] 鳴らすもの=%s(%s)アラーム音=%s 出している=%d\n", ALS_NAMES[setAls], alPath.length() ? alPath.c_str() : "選んでいない",
                ALK_NAMES[setAlK], (int)alTone);
  int64_t n = alNext();
  char t[24];
  rtcText(t, sizeof(t), true);
  Serial.printf("[シリアル] アラーム=%s %d:%02d 音量 %d%% 今 %s%s 鳴っている=%d 大きさ=%ld 次=%s(あと %ld秒)\n", ALM_NAMES[setAlm], setAlH, setAlT * AL_STEP_MIN,
                ALV_PCT[setAlV], t, rtcValid ? "" : "(合っていない)", (int)alRing, (long)sleepGain, n ? alClock(n).c_str() : "なし", n ? (long)(n - alNow()) : 0L);
}

// シリアル almtest: 時刻の計算の答え合わせ
void alTest() {
  struct C { int64_t after; int mode, h, m; int64_t want; };
  const int64_t D = 1798070400LL;      // 2026-12-24(木)0:00
  const C cs[] = {
    { D, al::M_OFF, 7, 0, 0 },
    { D, al::M_DAILY, 7, 0, D + 25200 },
    { D + 25200, al::M_DAILY, 7, 0, D + 86400 + 25200 },          // ちょうどは次の日
    { D + 25199, al::M_ONCE, 7, 0, D + 25200 },
    { D + 86400 + 30000, al::M_WEEKDAY, 7, 0, D + 4 * 86400 + 25200 },   // 金の朝より後 → 月
    { D + 30000, al::M_WEEKEND, 0, 0, D + 2 * 86400 },            // 木 → 土 0:00
    { D + 3 * 86400 + 1, al::M_WEEKEND, 0, 0, D + 9 * 86400 },    // 日の後 → 土
    { D + 8 * 86400 - 1, al::M_DAILY, 0, 0, D + 8 * 86400 },      // 年をまたぐ
  };
  int ok = 0, n = sizeof(cs) / sizeof(cs[0]);
  for (int i = 0; i < n; i++) {
    int64_t g = al::next(cs[i].after, cs[i].mode, cs[i].h, cs[i].m);
    if (g == cs[i].want) ok++;
    else Serial.printf("  %d: 答え %lld、出た %lld\n", i, (long long)cs[i].want, (long long)g);
  }
  // 眠る長さ: 時計が ±5% ずれても、起きるのは 3秒より遅れない
  bool nap = true;
  for (int e = -5; e <= 5; e += 5) {
    int64_t left = 8 * 3600;
    int cnt = 0;
    while (left > 1 && cnt < 100) { left -= (int64_t)al::nap(left) * (100 + e) / 100; cnt++; }
    if (left < -3 || cnt >= 100) nap = false;
    Serial.printf("  8時間 眠る(ずれ %d%%): %d回 起きる、最後の差 %ld秒\n", e, cnt, (long)left);
  }
  Serial.printf("[シリアル] almtest: %d/%d、眠る長さ %s\n", ok, n, nap ? "OK" : "NG");
}
// ---------------- step151: BT 受信機モード(スマホの音を受けて有線で聞く) ----------------
// step154: 曲の情報(アルバム・曲番号・時間とバー)・早送りと巻き戻し・有線イヤホンのボタン・ロック・スリープタイマー・音量の上限・
//   LED の役目・電池と充電の知らせ・時計とアラーム・波形・画面いっぱいの絵・ジャケット・音の高さ・モノラル・メニューを足した
const char*    RX_NAME         = "ESP32 Player";   // スマホの BT の一覧に出る名前
const size_t   RX_BUF_BYTES    = 64 * 1024;        // 受けた音をためる所(PSRAM)。44.1kHz で 約371ms(ふだんは RX_PREFILL のあたり)
const size_t   RX_PREFILL      = 16 * 1024;        // これだけたまってから I2S へ出し始める
const size_t   RX_LV_HI        = 21 * 1024;        // step154: たまり具合の平均がこれより多ければ少し詰め、
const size_t   RX_LV_LO        = 10 * 1024;        //   これより少なければ少し延ばす(スマホと本体の時計の差。何分も聞くとあふれる・足りなくなるので)
const uint32_t RX_AMP_HOLD_MS  = 3000;             // 音が来なくなってからアンプを切るまで
const uint8_t  RX_VOL_START    = 64;               // 最初の音量はここまで(スマホがつながると、スマホの音量に変わる)
const uint8_t  RX_VOL_STEP     = 8;
const uint32_t RX_MSG_MS       = 1500;             // 知らせを出しておく時間
const size_t   RX_ART_MAX      = 160 * 1024;       // 受けるジャケット(JPEG)の一番大きい大きさ(PSRAM)
// 表示(NVS "rx" の "view")
const int RV_TEXT = 0, RV_SPEC = 1, RV_WAVE = 2, RV_GOOM = 3, RV_ART = 4, RV_COUNT = 5;
const char* const RV_NAMES[RV_COUNT] = { "文字", "スペクトラム", "波形", "画面いっぱいの絵", "ジャケット" };
// メニューの行
const int RM_VIEW = 0, RM_EQ = 1, RM_PITCH = 2, RM_MONO = 3, RM_VLIM = 4, RM_SLEEP = 5, RM_SHUF = 6, RM_REP = 7, RM_RECON = 8,
          RM_PEER = 9, RM_BACK = 10, RM_OFF = 11, RM_COUNT = 12;
const uint8_t RM_ICONS[RM_COUNT] = { IC_SCREEN, IC_SLIDERS, IC_PITCH, IC_WIRED, IC_SPEAKER, IC_MOON, IC_SHUFFLE, IC_REPEAT, IC_BT,
                                     IC_WAIT, IC_NOTE, IC_POWER };

StreamBufferHandle_t rxBuf = nullptr;
TaskHandle_t rxOutHandle = nullptr;
volatile uint32_t rxLastData  = 0;     // 最後に音が来た millis
volatile uint32_t rxBytes     = 0;
volatile uint32_t rxDrops     = 0;     // あふれて捨てたバイト
volatile uint32_t rxUnderruns = 0;     // I2S へ出すときに足りなかった回数
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
// 曲の情報(BT のタスクが書く。rxMux を取って読み書きする)
char     rxTitle[128] = "", rxArtist[128] = "", rxAlbum[128] = "";
int      rxTrackN = 0, rxTrackAll = 0;
uint32_t rxDurMs = 0;                  // 曲の長さ(0 = 分からない)
uint32_t rxPosMs = 0, rxPosAt = 0;     // rxPosAt のときの位置
bool     rxPosOk = false;
volatile int      rxStat     = -1;     // スマホが知らせた様子(0 停止・1 再生・2 一時停止・3/4 早送り/巻き戻し、-1 = 分からない)
volatile uint32_t rxSongEnds = 0;      // 曲が次に変わった回数(スリープの「曲の終わり」)
volatile uint32_t rxAskAt    = 0;      // 次に位置を聞く millis(0 = 聞かない)
volatile uint32_t rxSkipAt   = 0;      // 最後に本体から前/次を送った millis
bool     rxFake = false;               // シリアル tone 1 をスマホなしで使っている(つながっているつもりで画面を出す)
// ジャケット(AVRCP 1.6 の Cover Art)
volatile bool rxCaFeat = false;        // スマホが送れると言っている
volatile bool rxCaConn = false;        // 絵の線がつながった
volatile bool rxCaAsk  = false;        // つながったので、曲の情報(絵の番号)をもらい直す
volatile bool rxCaBusy = false;        // 受けている途中
volatile bool rxCaDone = false;        // 全部届いた(loop がほどく)
volatile bool rxCaBad  = false;
char      rxCaHandle[8] = "";          // 今の曲の絵の番号(7文字)
char      rxCaGot[8]    = "";          // 最後にもらった(もらおうとした)絵の番号
uint8_t*  rxArtBuf = nullptr;
volatile size_t rxArtLen = 0;
uint32_t  rxCaAt = 0;
LGFX_Sprite* rxArtSpr = nullptr;
int       rxArtSize = 0;
bool      rxArtOk = false;             // rxArtSpr に rxCaGot の絵がある
uint32_t  rxArtVer = 0;
// 画面・操作(loop だけ)
int      rxView   = RV_TEXT;
int      rxViewBack = RV_TEXT;         // step156: 画面いっぱいの絵を閉じたら戻る表示
uint32_t rxSpecAt = 0;                 // 最後に棒・波形を描いた millis
bool     rxMenuOn = false;
int      rxMenuCur = 0, rxMenuTop = 0;
bool     rxMenuEdit = false;           // step156: 値を変えている途中(音楽の設定の setEditing と同じ)
String   rxMsg;
uint32_t rxMsgAt = 0;
bool     rxMsgOn = false;
int      rxShufSent = 0, rxRepSent = 0;   // スマホに送った値(0 = まだ送っていない)
int      rxSeekCmd = 0;                // 押し続けている早送り・巻き戻し(AVRCP の番号、0 = なし)
uint32_t rxSeekAt = 0, rxSeekSim = 0;  // 最後に「押した」を送った millis / シリアル・F キーから押したときの終わり(0 = ボタンを離すまで)
bool     rxSeekBlock = false;          // step156: だめだったので、ボタンを離すまで始めない(長押しは何度も来る)
// step155: 早送り・巻き戻しが効いたかを見る
int      rxSkCmd = 0;                  // 見ている操作(0 = 見ていない)
bool     rxSkAsked = false;            // 2秒後の位置を聞いた
uint32_t rxSkAt = 0, rxSkPos = 0, rxSkTrk = 0;   // 始めた millis・そのときの位置(ms)・曲
volatile uint32_t rxPosAns = 0;        // 最後に位置が届いた millis
volatile int32_t  rxPosAdd = 0;        // シリアル posadd(試験用)
bool     rxRecon = true;               // 自動でつなぎ直す(NVS "rx" の "ar")
// 音(rxOutTask が使う)
volatile bool rxMono  = false;         // NVS "rx" の "mono"
volatile int  rxPitch = 0;             // 音の高さ(半音)。覚えない
int       rxPitchNow = 0;
int16_t  *rxPin = nullptr, *rxPts = nullptr, *rxPout = nullptr;   // PSRAM
size_t    rxPoutN = 0, rxPoutAt = 0;   // rxPout のフレーム数・読んだ所
const size_t RX_PIN = 512;
volatile bool rxTone = false;          // シリアル tone 1: 試験の音を自分で作る(イヤホンには出さない)
volatile bool rxMute = false;          // シリアル mute 1: イヤホンに出さない(試験用)
volatile int32_t rxGain = 0;           // step156: 今の音量と有線の上限を掛けた大きさ(Q27)
volatile int     rxOutPk = 0;          // step156: 出した音の一番大きい値(rx の様子で出す。出したら 0 に)

volatile int rxSeekRsp = 0;            // 早送り・巻き戻しの返事(esp_avrc_rsp_t。0 = まだ)

// step154: 位置・様子の返事とジャケットは、ライブラリが使わないので自分で受ける(BT のタスクから)
class RxSink : public BluetoothA2DPSink {
 public:
  bool pass(int cmd, bool down) {
    return avrc_connection_state && esp_avrc_ct_send_passthrough_cmd(down ? 6 : 7, cmd, down ? ESP_AVRC_PT_CMD_STATE_PRESSED : ESP_AVRC_PT_CMD_STATE_RELEASED) == ESP_OK;
  }
  void askMeta() { if (avrc_connection_state) esp_avrc_ct_send_metadata_cmd(APP_RC_CT_TL_GET_META_DATA, avrc_metadata_flags); }
 protected:
  void app_rc_ct_callback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) override {
    switch (event) {
      case ESP_AVRC_CT_PLAY_STATUS_RSP_EVT:
        rxOnStatus(param->play_status_rsp.song_length, param->play_status_rsp.song_position, (int)param->play_status_rsp.play_status);
        return;
      case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT: {   // 早送り・巻き戻しの返事
        int k = param->psth_rsp.key_code;
        if (param->psth_rsp.key_state == ESP_AVRC_PT_CMD_STATE_PRESSED && (k == ESP_AVRC_PT_CMD_FAST_FORWARD || k == ESP_AVRC_PT_CMD_REWIND)) {
          rxSeekRsp = param->psth_rsp.rsp_code;
          Serial.printf("[受信機] 早送り/巻き戻しの返事 %d(9 = 受けた)\n", (int)param->psth_rsp.rsp_code);
        }
        break;
      }
      case ESP_AVRC_CT_COVER_ART_STATE_EVT:
        rxCaConn = param->cover_art_state.state == ESP_AVRC_COVER_ART_CONNECTED;
        rxCaBusy = false;
        if (rxCaConn) rxCaAsk = true;
        Serial.printf("[受信機] ジャケットの線: %s\n", rxCaConn ? "つながりました" : "切れました");
        return;
      case ESP_AVRC_CT_COVER_ART_DATA_EVT:
        rxOnArt(param->cover_art_data.status == ESP_BT_STATUS_SUCCESS, param->cover_art_data.final, param->cover_art_data.p_data, param->cover_art_data.data_len);
        return;
      case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
        rxCaFeat = (param->rmt_feats.tg_feat_flag & ESP_AVRC_FEAT_FLAG_TG_COVER_ART) != 0;
        Serial.printf("[受信機] スマホの機能 0x%04X(ジャケット %s)\n", (unsigned)param->rmt_feats.tg_feat_flag, rxCaFeat ? "あり" : "なし");
        break;
      case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        if (!param->conn_stat.connected) { rxCaFeat = rxCaConn = rxCaBusy = false; rxStat = -1; }
        else rxAskAt = (millis() + 1500) | 1;
        break;
      default:
        break;
    }
    BluetoothA2DPSink::app_rc_ct_callback(event, param);
  }
};
RxSink* rxSink = nullptr;
// step156: スマホの音量は、ここでは大きさを決めるだけで音には掛けない(rxOutTask が、表示用に写した後で掛ける)
class RxVolCtl : public A2DPDefaultVolumeControl {
 public:
  void update_audio_data(Frame*, uint16_t) override {}
} rxVolCtl;

// 頼まれていれば true。何があっても繰り返さないよう、読んだらすぐ消す
bool rxTakeRequest() {
  Preferences p;
  if (!p.begin("fw", false)) return false;
  bool on = p.getUChar("rx", 0) != 0;
  if (on) p.remove("rx");
  p.end();
  return on;
}

// step154: アラームの「もう一度」を待っている間に起き直すと忘れるので、NVS "fw" の "alsn" に書いておく(setup が読んで消す)
void rxKeepSnooze() {
  if (!rtcValid || alSnoozeAt <= alNow()) return;
  Preferences p;
  if (p.begin("fw", false)) { p.putLong64("alsn", alSnoozeAt); p.end(); }
}

// 音楽のプログラムから: 保存して、受信機モードで起き直す
void rxRequest(const char* from) {
  Serial.printf("[受信機] BT 受信機モードに入ります(%s から)\n", from);
  paused = true;
  saveResume();
  saveSettings();
  setLeds(0);
  readerStop = true;
  uint32_t t0 = millis();
  while (readerHandle && !readerStopped && millis() - t0 < 2000) delay(10);
  Preferences p;
  if (!p.begin("fw", false)) { showToast("設定を保存できません"); drawListAll(); return; }
  p.putUChar("rx", 1);
  p.end();
  rxKeepSnooze();
  fwScreen("BT 受信機モード", "再起動します", false);
  SD.end();
  delay(800);
  ESP.restart();
}

// now から t までの時間(ms)。12-28 実機で「しばらく使わなかった」で数十秒で切れた:
// rxLastData は BT のタスクが書くので、loop が now を読んだ後に新しくなることがあり、now - t が負 = 約49日 になっていた。負なら 0
uint32_t rxAgo(uint32_t now, uint32_t t) { return (int32_t)(now - t) < 0 ? 0 : now - t; }

volatile uint32_t rxSqueeze = 0, rxStretch = 0, rxTrim = 0;   // 詰めた・延ばした回数(1回 1フレーム)、まとめて捨てたバイト

// ためる所へ入れる。入るだけ、必ず左右の組(4バイト)ごとに。step151〜153 は半端に入ることがあり、そのあと左右がずれるおそれがあった
size_t rxPut(const uint8_t* d, size_t len) {
  size_t n = min(len, xStreamBufferSpacesAvailable(rxBuf)) & ~(size_t)3;
  return n ? xStreamBufferSend(rxBuf, d, n, 0) : 0;
}

// ---- BT のタスクから呼ばれる ----
// 受けた音(スマホの音量を掛けた後、16bit ステレオ)
void rxData(const uint8_t* d, uint32_t len) {
  if (!rxBuf || len == 0) return;
  size_t s = rxPut(d, len);
  if (s < len) rxDrops = rxDrops + (len - s);
  rxBytes = rxBytes + len;
  rxLastData = millis();
}
void rxRateCb(uint16_t r) {
  rxRate = r;
  Serial.printf("[受信機] 周波数 %uHz\n", (unsigned)r);
}
// 曲が変わった(rxMux を取って呼ぶ)。知らせと曲名のどちらか早い方で 1回だけ数える。
// スリープの「曲の終わり」のため、終わりまで聞いたときだけ rxSongEnds を進める(前/次で変えたときは数えない)
uint32_t rxPlayAt = 0;                 // 再生が始まった millis
void rxMarkEnd() {
  static uint32_t at = 0;
  uint32_t now = millis();
  if (at && rxAgo(now, at) < 3000) return;
  at = now | 1;
  uint32_t p = rxPosMs + (rxStat == 1 ? rxAgo(now, rxPosAt) : 0);
  bool natural = rxPosOk && rxDurMs ? p + 4000 >= rxDurMs : rxAgo(now, rxSkipAt) > 3000;
  if (natural && rxStat == 1 && rxAgo(now, rxPlayAt) > 3000) rxSongEnds = rxSongEnds + 1;   // つないだ・再生した直後の曲名の入れ替わりは数えない
  rxPosMs = 0;
  rxPosAt = now;
}
void rxMetaCb(uint8_t id, const uint8_t* text) {
  const char* s = (const char*)text;
  uint32_t num = strtoul(s, nullptr, 10);
  portENTER_CRITICAL(&rxMux);
  switch (id) {
    case ESP_AVRC_MD_ATTR_TITLE:
      if (strncmp(rxTitle, s, sizeof(rxTitle) - 1) != 0) {   // 曲が変わった: 送ってこない項目に前の曲のものを残さない(曲名が一番先に届く)
        if (rxTitle[0]) rxMarkEnd();
        if (s[0]) rxTrackVer = rxTrackVer + 1;
        strlcpy(rxTitle, s, sizeof(rxTitle));
        rxArtist[0] = rxAlbum[0] = rxCaHandle[0] = 0;
        rxTrackN = rxTrackAll = 0;
        rxDurMs = 0;
      }
      break;
    case ESP_AVRC_MD_ATTR_ARTIST: strlcpy(rxArtist, s, sizeof(rxArtist)); break;
    case ESP_AVRC_MD_ATTR_ALBUM:  strlcpy(rxAlbum, s, sizeof(rxAlbum)); break;
    case ESP_AVRC_MD_ATTR_TRACK_NUM:  rxTrackN = (int)num; break;
    case ESP_AVRC_MD_ATTR_NUM_TRACKS: rxTrackAll = (int)num; break;
    case ESP_AVRC_MD_ATTR_PLAYING_TIME: if (num) rxDurMs = num; break;
    case ESP_AVRC_MD_ATTR_COVER_ART: strlcpy(rxCaHandle, strlen(s) == 7 ? s : "", sizeof(rxCaHandle)); break;
    default: break;
  }
  rxMetaVer = rxMetaVer + 1;
  portEXIT_CRITICAL(&rxMux);
}
// 様子が変わった(rxMux を取って呼ぶ)。止まったら、位置もそこで止める
void rxSetStat(int st) {
  if (st == rxStat) return;
  uint32_t now = millis();
  if (rxPosOk && rxStat == 1) rxPosMs += now - rxPosAt;
  rxPosAt = now;
  if (st == 1) rxPlayAt = now;
  rxStat = st;
}
// 位置が届いた(rxMux を取って呼ぶ)。止めている間も位置を進めて返すスマホがある(12-28 実機。25秒で止めた曲が 116秒になった)ので、
// 止めている間は「止めた所 + それからの時間」とほぼ同じ位置は使わない。違う所なら、スマホで動かしたので使う
void rxTakePos(uint32_t ms) {
  uint32_t now = millis();
  ms += rxPosAdd;                      // step155: 試験用(ふだんは 0)
  if (rxStat == 0 || rxStat == 2) {
    if (rxPosOk) {
      uint32_t g = rxPosMs + rxAgo(now, rxPosAt);
      if (rxDurMs && g > rxDurMs) g = rxDurMs;
      if ((ms > g ? ms - g : g - ms) < 3000) return;
    } else if (rxDurMs && ms + 500 >= rxDurMs) return;   // つないだとき止まっていて、位置が曲の終わり = 進みすぎた値
  }
  rxPosMs = ms;
  rxPosAt = now;
  rxPosAns = now;                      // step155
  rxPosOk = true;
}
void rxStatCb(esp_avrc_playback_stat_t st) {
  portENTER_CRITICAL(&rxMux);
  rxSetStat(st == ESP_AVRC_PLAYBACK_ERROR ? -1 : (int)st);
  portEXIT_CRITICAL(&rxMux);
  rxAskAt = (millis() + 300) | 1;
}
void rxPosCb(uint32_t ms) {
  if (ms == UINT32_MAX) return;
  portENTER_CRITICAL(&rxMux);
  rxTakePos(ms);
  portEXIT_CRITICAL(&rxMux);
}
void rxTrackCb(uint8_t*) {
  portENTER_CRITICAL(&rxMux);
  rxMarkEnd();
  portEXIT_CRITICAL(&rxMux);
  rxAskAt = (millis() + 500) | 1;
}
// 「今の位置は?」の返事
void rxOnStatus(uint32_t len, uint32_t pos, int st) {
  portENTER_CRITICAL(&rxMux);
  rxSetStat(st == 0xFF ? -1 : st);
  if (len != 0 && len != UINT32_MAX) rxDurMs = len;
  if (pos != UINT32_MAX) rxTakePos(pos);
  portEXIT_CRITICAL(&rxMux);
}
// ジャケットのかけら
void rxOnArt(bool ok, bool last, const uint8_t* d, size_t n) {
  if (!rxCaBusy) return;
  if (!ok || !rxArtBuf || rxArtLen + n > RX_ART_MAX) rxCaBad = true;
  else if (d && n && !rxCaBad) { memcpy(rxArtBuf + rxArtLen, d, n); rxArtLen = rxArtLen + n; }
  if (last || !ok) { rxCaDone = true; rxCaBusy = false; }
}

// ---- 曲の情報を読む(loop) ----
bool rxPlaying() {
  if (!rxConn || !rxSink) return false;
  int s = rxStat;
  return s >= 0 ? (s == 1 || s == 3 || s == 4) : rxSink->get_audio_state() == ESP_A2D_AUDIO_STATE_STARTED;
}
uint32_t rxPosNow() {                  // ms
  portENTER_CRITICAL(&rxMux);
  uint32_t p = rxPosMs, d = rxDurMs;
  if (rxPosOk && rxStat == 1) p += millis() - rxPosAt;
  portEXIT_CRITICAL(&rxMux);
  return d && p > d ? d : p;
}
uint32_t rxPosSec() { return rxPosOk ? rxPosNow() / 1000 : 0; }
uint32_t rxDurSec() { return rxDurMs / 1000; }
// what: 0 = 曲名、1 = アーティスト、2 = アルバム
String rxText(int what) {
  static String s[3];
  static uint32_t ver = UINT32_MAX;
  if (ver != rxMetaVer) {              // 曲の情報が変わったときだけ作り直す
    for (int k = 0; k < 3; k++) {
      char b[128];
      portENTER_CRITICAL(&rxMux);
      if (k == 0) ver = rxMetaVer;
      strlcpy(b, k == 0 ? rxTitle : k == 1 ? rxArtist : rxAlbum, sizeof(b));
      portEXIT_CRITICAL(&rxMux);
      s[k] = glyphFix(b);
    }
  }
  return s[what];
}
String rxTitleLine() {                 // 画面いっぱいの絵の下に出す「曲名 / アーティスト」
  if (!rxConn) return "スマホからつないでください";
  String t = rxText(0), a = rxText(1);
  if (!t.length()) return "(曲名なし)";
  return a.length() ? t + " / " + a : t;
}
String rxTimeText() {                  // 「1:23 / 4:56」
  if (!rxConn) return "";
  char a[12], b[12];
  formatTime(a, sizeof(a), rxPosSec());
  formatTime(b, sizeof(b), rxDurSec());
  if (rxPosOk && rxDurMs) return String(a) + " / " + b;
  if (rxPosOk) return a;
  return rxDurMs ? String("長さ ") + b : String("");
}
// 一時停止を送っても止まらないことが 12-28 の実機で 1回あった。0.5秒後に様子を聞き直すので、1.5秒後もまだ再生中なら 1回だけ送り直す
// (一時停止は、止まっているスマホにもう一度送っても何も起きない)
uint32_t rxPauseAt = 0;
void rxPauseTick(uint32_t now) {
  if (!rxPauseAt || rxAgo(now, rxPauseAt) < 1500) return;
  rxPauseAt = 0;
  if (!rxConn || rxStat != 1) return;
  Serial.println("[受信機] まだ再生中なので、一時停止を送り直します");
  rxSink->pause();
}
void rxInfoTick(uint32_t now) {        // 位置を聞く(鳴っている間は 5秒ごと。間は millis で進める)
  rxPauseTick(now);
  uint32_t at = rxAskAt;
  if (!at || (int32_t)(now - at) < 0) return;
  if (!rxSink->is_avrc_connected()) { rxAskAt = 0; return; }
  rxAskAt = (now + (rxPlaying() ? 5000 : 15000)) | 1;
  esp_avrc_ct_send_get_play_status_cmd(5);
}

// ---- 音を出すタスク ----
// 音の高さを rxPitch にする(速さはそのまま: 時間を伸び縮みさせてから、読み出す速さを変える。音楽のプログラムと同じ計算)
void rxPitchApply() {
  int p = rxPitch;
  rxPoutN = rxPoutAt = 0;
  if (p != 0) {
    if (!rxPin)  rxPin  = (int16_t*)heap_caps_malloc(RX_PIN * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rxPts)  rxPts  = (int16_t*)heap_caps_malloc(ts::OUT_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rxPout) rxPout = (int16_t*)heap_caps_malloc((I2S_CHUNK / 4 + 2 * vr::MAX_OUT) * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (rxPin && rxPts && rxPout && (ts::ready() || ts::init()) && (vr::ready() || vr::init())) {
      double r = pow(2.0, p / 12.0);
      ts::setTempoQ16((uint32_t)(ts::TEMPO_ONE / r + 0.5));
      ts::reset();
      vr::setStep(r);
      vr::reset();
    } else {
      Serial.println("[受信機] 高さ: メモリが足りません");
      p = 0;
      rxPitch = 0;
    }
  }
  if (p == 0) { ts::release(); vr::release(); }
  rxPitchNow = p;
}
// 高さを変えた音を frames フレーム。まだ足りなければ false(作りかけは次に使う)
bool rxPitchRead(int16_t* out, size_t frames) {
  while (rxPoutN - rxPoutAt < frames) {
    if (rxPoutAt) {
      memmove(rxPout, rxPout + rxPoutAt * 2, (rxPoutN - rxPoutAt) * 4);
      rxPoutN -= rxPoutAt;
      rxPoutAt = 0;
    }
    size_t k = ts::produce(rxPts);
    if (k == 0) {
      if (xStreamBufferBytesAvailable(rxBuf) < RX_PIN * 4) return false;
      xStreamBufferReceive(rxBuf, rxPin, RX_PIN * 4, 0);
      ts::feed(rxPin, RX_PIN);
      continue;
    }
    const int16_t* s = rxPts;
    while (k) {
      size_t n = min(k, vr::maxIn());
      rxPoutN += vr::process(s, n, rxPout + rxPoutN * 2);
      s += n * 2;
      k -= n;
    }
  }
  memcpy(out, rxPout + rxPoutAt * 2, frames * 4);
  rxPoutAt += frames;
  return true;
}

// ためすぎた分を捨てて、RX_PREFILL くらいに戻す(高さの表を作る間にたまった分。遅れが残らないように。高さを変えるときは、計算に先に要る分を多めに残す)
void rxTrimBuf(int16_t* tmp) {
  while (xStreamBufferBytesAvailable(rxBuf) > RX_PREFILL + (rxPitchNow ? 12 : 1) * I2S_CHUNK) rxTrim = rxTrim + xStreamBufferReceive(rxBuf, tmp, I2S_CHUNK, 0);
}
// N+1 フレーム → N フレーム(d > 0)、N-1 フレーム → N フレーム(d < 0)。1区切りの全体に直線で散らすので、つなぎ目の音は出ない
void rxStep(int16_t* b, int N, int d) {
  if (d > 0) {
    for (int i = 0; i < N; i++) for (int c = 0; c < 2; c++) {
      int32_t x = b[2 * i + c], y = b[2 * i + 2 + c];
      b[2 * i + c] = (int16_t)(x + (y - x) * i / N);
    }
  } else {
    b[2 * N - 2] = b[2 * N - 4];
    b[2 * N - 1] = b[2 * N - 3];
    for (int i = N - 1; i > 0; i--) for (int c = 0; c < 2; c++) {
      int32_t x = b[2 * i - 2 + c], y = b[2 * i + c];
      b[2 * i + c] = (int16_t)(y + (x - y) * i / N);
    }
  }
}

// I2S へ出すタスク。たまってから出し、足りなければ無音。周波数が変わったら開き直す
void rxOutTask(void*) {
  static int16_t buf[I2S_CHUNK / 2 + 2];   // +2 = 詰めるときの 1フレーム
  int32_t lv = RX_PREFILL;             // たまり具合の平均
  uint32_t cnt = 0;
  uint32_t rate = 0, openedAt = 0;
  int32_t gNow = 0;                    // step156: 今の大きさ(Q27)
  bool open = false, flowing = false;
  for (;;) {
    uint32_t want = rxRate;
    if (!open || want != rate) {
      if (open) i2s.end();
      rate = want;
      i2s.setPins(I2S_BCK, I2S_LCK, I2S_DIN);
      if (!i2s.begin(I2S_MODE_STD, rate, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
        open = false;
        Serial.println("[受信機] I2S を開けません。0.5秒後にもう一度");
        vTaskDelay(pdMS_TO_TICKS(500));
        continue;
      }
      open = true;
      openedAt = millis();
      flowing = false;
    }
    if (rxPitch != rxPitchNow) {       // step154
      uint32_t t0 = millis();
      rxPitchApply();
      Serial.printf("[受信機] 高さ %d の用意 %lums\n", rxPitchNow, (unsigned long)(millis() - t0));
      if (flowing) rxTrimBuf(buf);
    }
    bool active = rxAgo(millis(), rxLastData) < RX_AMP_HOLD_MS;
    if (active && millis() - openedAt >= DAC_SETTLE_MS) ampWant = true;
    if (!active) ampWant = false;
    size_t have = xStreamBufferBytesAvailable(rxBuf);
    if (!flowing && have >= RX_PREFILL) { flowing = true; lv = have; cnt = 0; }
    size_t got = 0;
    if (flowing) {
      if (have > RX_BUF_BYTES * 3 / 4) { rxTrimBuf(buf); have = xStreamBufferBytesAvailable(rxBuf); lv = have; }
      lv += ((int32_t)have - lv) / 64;
      int d = 0;                       // step154: 16区切り(約93ms)に 1フレームだけ
      if (++cnt >= 16) { cnt = 0; d = lv > (int32_t)RX_LV_HI ? 1 : lv < (int32_t)RX_LV_LO ? -1 : 0; }
      size_t need = I2S_CHUNK + d * 4;
      if (rxPitchNow != 0) { if (rxPitchRead(buf, need / 4)) got = I2S_CHUNK; }
      else if (have >= need && xStreamBufferReceive(rxBuf, buf, need, 0) == need) got = I2S_CHUNK;
      if (got && d) {
        rxStep(buf, I2S_CHUNK / 4, d);
        if (d > 0) rxSqueeze = rxSqueeze + 1; else rxStretch = rxStretch + 1;
      }
      if (got == 0) {
        rxUnderruns = rxUnderruns + 1;
        flowing = false;               // またためてから
      }
    }
    if (!ampIs) got = 0;               // アンプが入るまでは無音(ポップ音を防ぐ)
    memset((uint8_t*)buf + got, 0, I2S_CHUNK - got);
    if (rxMono) {                      // step154: 左右を足して半分ずつ
      for (size_t i = 0; i + 1 < got / 2; i += 2) buf[i] = buf[i + 1] = (int16_t)(((int32_t)buf[i] + buf[i + 1]) >> 1);
    }
    eqOutput(buf, I2S_CHUNK / 4);      // step152: ふだんのイコライザー(無音も通して、フィルターの続きを切らない)。step154: 係数は rxRate に合わせる
    // step156: スマホの音量(0〜4095 / 4096)と有線の上限を、EQ と表示用に写した後で掛ける。変わったら 1区切り(約6ms)で直線に動かす
    rxGain = (int32_t)wiredCapQ15 * rxVolCtl.get_volume_factor();
    int32_t gWant = rxTone || rxMute ? 0 : rxGain;
    size_t samples = got / 2;
    if (samples) {
      int32_t dg = (gWant - gNow) / (int32_t)(samples / 2);
      int pk = 0;
      for (size_t i = 0; i < samples; i += 2) {
        gNow += dg;
        buf[i]     = (int16_t)(((int64_t)buf[i] * gNow + (1 << 26)) >> 27);
        buf[i + 1] = (int16_t)(((int64_t)buf[i + 1] * gNow + (1 << 26)) >> 27);
        int p = abs(buf[i]);
        if (p > pk) pk = p;
      }
      if (pk > rxOutPk) rxOutPk = pk;
    }
    gNow = gWant;
    if (SWAP_LR) {
      for (size_t i = 0; i + 1 < samples; i += 2) { int16_t t2 = buf[i]; buf[i] = buf[i + 1]; buf[i + 1] = t2; }
    }
    i2s.write((const uint8_t*)buf, I2S_CHUNK);   // DMA に空きができるまで待つ
  }
}

// シリアル tone 1: 試験の音(低い音の拍 + 動く高さの音)を、受けた音の代わりに入れる。イヤホンには出さない
void rxToneTick(uint32_t now) {
  static uint32_t at = 0, n = 0;
  static float ph = 0;
  static int16_t* b = nullptr;
  if (!rxTone) { at = 0; return; }
  if (!b) b = (int16_t*)heap_caps_malloc(256 * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!b) return;
  if (!at) { at = now; return; }
  uint32_t fr = min((now - at) * (rxRate / 100) / 10, (uint32_t)8000);
  at = now;
  while (fr) {
    uint32_t k = min(fr, (uint32_t)256);
    for (uint32_t i = 0; i < k; i++, n++) {
      uint32_t beat = n % (rxRate / 2);
      float t = (float)beat / rxRate, e = beat < rxRate / 5 ? 1.0f - t * 5.0f : 0.0f;
      ph += 6.2831853f * (300.0f + 250.0f * (float)((n / 2048) % 16)) / rxRate;
      if (ph > 6.2831853f) ph -= 6.2831853f;
      int32_t v = (int32_t)(16000.0f * e * sinf(6.2831853f * 60.0f * t) + 6000.0f * sinf(ph));
      b[2 * i] = b[2 * i + 1] = (int16_t)v;
    }
    rxPut((const uint8_t*)b, k * 4);
    fr -= k;
  }
  rxLastData = millis();
}

// ---- 画面 ----
LovyanGFX* rxG = &lcd;                 // 描く先(ふだんは液晶。シリアル shot の間だけスプライト)
void rxFont(const lgfx::IFont* f) {    // 字の幅は lcd で測るので、どちらにも同じフォントを
  lcd.setFont(f);
  if (rxG != &lcd) rxG->setFont(f);
}
// 1行を描く(前の字を消してから)
void rxLine(int y, const String& s, uint16_t col) {
  rxG->fillRect(0, y - 10, 240, 21, COL_BG);
  rxG->setTextColor(col, COL_BG);
  rxG->drawString(fitEllipsis(s, 228), 8, y);
}

// 見出し: 名前・ロック・スリープ・時計・電池(変わったときだけ)
void rxHead(bool full) {
  static String shown;
  if (pdKey >= 0) return;              // step156: プルダウンを閉じたら全部描き直す
  char clk[12] = "", bat[16] = "";
  if (rtcValid) rtcText(clk, sizeof(clk), false);
  int st = chgState();
  bool has = batteryPresent();
  if (has) batPctText(bat, sizeof(bat));
  bool low = has && batMv < BAT_WARN_MV && st == CHG_BAT;
  String key = String(clk) + "|" + bat + "|" + st + (holdOn ? "L" : "") + (sleepSel > 0 ? "S" : "") + (low ? "!" : "");
  if (!full && key == shown) return;
  shown = key;
  rxG->fillRect(0, 0, 240, 28, COL_HEADER);
  rxFont(&fonts::lgfxJapanGothic_16);
  rxG->setTextColor(COL_HTEXT, COL_HEADER);
  rxG->setTextDatum(middle_left);
  rxG->drawString("BT 受信機", 8, 14);
  if (holdOn) drawIconT(IC_LOCK, 84, 6, COL_HTEXT);
  if (sleepSel > 0) drawIconT(IC_MOON, 102, 6, COL_HTEXT);
  rxG->setTextDatum(middle_center);
  rxG->drawString(clk, 146, 14);
  if (!has) { drawIconT(IC_USB, 216, 6, COL_HTEXT); return; }
  rxG->setTextDatum(middle_right);
  rxG->setTextColor(low ? COL_ERR : st == CHG_BAT && batShown() <= 20 ? COL_HWARN : COL_HTEXT, COL_HEADER);
  rxG->drawString(bat, 234, 14);
  int x = 234 - rxG->textWidth(bat);
  if (st == CHG_ON) drawBolt(x - 12, 9, COL_HWARN, COL_HEADER);
  else if (st != CHG_BAT) drawIconT(IC_USB, x - 18, 6, COL_HTEXT);
}

// 曲のバー(長さか位置が分からなければ出さない)
void rxBar(int y, int h, bool full) {
  static int shown = -2;
  uint32_t d = rxDurMs;
  int w = rxConn && rxPosOk && d ? (int)((uint64_t)rxPosNow() * 224 / d) : -1;
  if (w > 224) w = 224;
  if (!full && w == shown) return;
  shown = w;
  if (w < 0) { rxG->fillRect(8, y, 224, h, COL_BG); return; }
  if (w > 0) rxG->fillRect(8, y, w, h, COL_BAR);
  if (w < 224) rxG->fillRect(8 + w, y, 224 - w, h, COL_BARBG);
}

// 一番下の 34 点: 知らせか、F キーの段(step156: 音楽の再生画面と同じ。その上に小さい案内)
bool rxBarOff() { return rxMenuOn || (rxView == RV_ART && pdKey < 0); }   // F キーの段を出さない画面
void rxHint() {
  const int y = LCD_H - 34;
  if (rxMsgOn) {
    int by = pdKey >= 0 ? fkBarY() : y, bh = LCD_H - by;   // プルダウンの間は、F キーの段の所だけ
    if (rxView == RV_ART && !rxMenuOn && pdKey < 0) rxG->fillRect(0, LCD_H - 46, 240, 12, COL_BG);   // ジャケットの下の曲名は 2行分なので
    paintBox(0, by, 240, bh, false);
    rxFont(&fonts::lgfxJapanGothic_16);
    rxG->setTextDatum(middle_center);
    rxG->setTextColor(COL_HTEXT);
    rxG->drawString(fitEllipsis(rxMsg, 228), 120, by + bh / 2);
    return;
  }
  if (pdKey >= 0) {                    // 知らせが消えた: F キーの段に戻す
    if (rxMenuOn || goomOn) rxG->fillRect(0, fkBarY(), 240, fkBarH(), COL_BG);
    else drawFkBar();
    return;
  }
  rxG->fillRect(0, y, 240, 34, COL_BG);
  if (fkBarY() - y >= 12) {            // 大きい字のスタイルは段が高いので、案内は出さない
    rxFont(&fonts::lgfxJapanGothic_12);
    rxG->setTextDatum(middle_left);
    rxG->setTextColor(COL_LABEL, COL_BG);
    rxG->drawString("メニュー: 設定  戻る: 音楽に戻る", 8, y + 5);
  }
  drawFkBar();
}

// 操作の結果などを 1.5秒出す
void rxNotice(const String& m) {
  if (rxView == RV_GOOM && goomOn && !rxMenuOn) { goomOverlay(m); return; }
  rxMsg = m;
  rxMsgAt = millis();
  rxMsgOn = true;
  rxHint();
}
void rxNoticeEnd() { rxMsgAt = millis() - RX_MSG_MS; rxNoticeTick(); }   // step156: すぐ消す
void rxNoticeTick() {
  if (!rxMsgOn || millis() - rxMsgAt < RX_MSG_MS) return;
  rxMsgOn = false;
  if (pdKey >= 0) rxHint();            // step156
  else if (rxMenuOn) rxMenuDraw(false, true);
  else if (rxView == RV_ART) rxArtText(true);
  else if (rxView != RV_GOOM) rxHint();
}

// ジャケットの画面の字(曲名・アーティスト)
void rxArtText(bool full) {
  static String last[2];
  if (rxMsgOn) return;                 // 知らせが消えたら描き直す
  if (full) rxG->fillRect(0, LCD_H - 46, 240, 46, COL_BG);
  rxFont(&fonts::lgfxJapanGothic_16);
  rxG->setTextDatum(middle_left);
  String l[2] = { rxConn ? rxText(0) : String("スマホからつないでください"), rxConn ? rxText(1) : String("") };
  for (int k = 0; k < 2; k++) {
    if (!full && l[k] == last[k]) continue;
    last[k] = l[k];
    rxLine(k == 0 ? LCD_H - 35 : LCD_H - 13, l[k], k == 0 ? COL_TEXT : COL_LABEL);
  }
}

// 0 = つながっていない、1 = 送れないスマホ、2 = 待っている、3 = この曲には無い、4 = 絵がある
int rxArtState() {
  if (!rxConn) return 0;
  if (!rxCaFeat) return 1;
  char h[8];
  portENTER_CRITICAL(&rxMux);
  strlcpy(h, rxCaHandle, sizeof(h));
  portEXIT_CRITICAL(&rxMux);
  if (!rxCaConn || rxCaAsk) return 2;
  if (!h[0]) return 3;
  if (strcmp(h, rxCaGot) != 0 || rxCaBusy || rxCaDone) return 2;
  return rxArtOk ? 4 : 3;
}
int rxArtBox() { return min(LCD_H - 28 - 52, 232); }   // 絵の一辺
void rxArtDraw(bool full) {
  static int shownSt = -1;
  static uint32_t shownVer = 0;
  int st = rxArtState(), S = rxArtBox(), x = (240 - S) / 2, y = 30;
  if (full) shownSt = -1;
  if (st == 2 && shownSt == 4) st = 4;                  // 次の曲の絵を待つ間は、前の絵を残す
  if (st != shownSt || (st == 4 && shownVer != rxArtVer)) {
    shownSt = st;
    shownVer = rxArtVer;
    if (st == 4 && rxArtSpr) rxArtSpr->pushSprite(rxG, x, y);
    else {
      static const char* const L1[4] = { "", "このスマホは", "ジャケットを", "この曲の" };
      static const char* const L2[4] = { "", "ジャケットを送ってきません", "待っています", "ジャケットはありません" };
      rxG->fillRect(0, 28, 240, S + 4, COL_BG);
      drawIconT(IC_NOTE, 112, y + S / 2 - 36, COL_LABEL);
      rxFont(&fonts::lgfxJapanGothic_16);
      rxG->setTextDatum(middle_center);
      rxG->setTextColor(COL_LABEL, COL_BG);
      rxG->drawString(L1[st & 3], 120, y + S / 2);
      rxG->drawString(L2[st & 3], 120, y + S / 2 + 22);
    }
  }
  rxBar(LCD_H - 49, 2, full);
  rxArtText(full);
}

// 画面。full なら全部、そうでなければ変わった行だけ
void rxDraw(bool full) {
  static String last[8];
  if (pdKey >= 0) return;              // step156: プルダウンが開いている間は下を描かない(閉じたら全部描き直す)
  if (rxMenuOn) { rxMenuDraw(full, false); return; }
  if (rxView == RV_GOOM) return;       // updateGoom が描く
  if (full) {
    rxG->fillScreen(COL_BG);
    for (auto& s : last) s = "\x01";
    vizReset();                        // step153: 棒・波形は次に全部描き直す
  }
  rxHead(full);
  if (rxView == RV_ART) { rxArtDraw(full); if (full && rxMsgOn) rxHint(); return; }
  if (full) rxHint();
  int vp = rxSink ? (rxSink->get_volume() * 100 + 63) / 127 : 0;
  String l[8];
  uint16_t c[8];
  int n;
  char b[64];
  String snd = String("音量 ") + vp + "%  " + EQ_NAMES[eqPreset];   // 音量・EQ・高さ
  if (rxPitch != 0) snd += "  高さ" + pitchText(rxPitch);
  else if (rxMono) snd += "  モノラル";
  if (rxView == RV_TEXT) {
    bool play = rxPlaying();
    l[0] = rxConn ? "つながっています" : "スマホからつないでください"; c[0] = rxConn ? COL_OK : COL_WARN;
    // 12-28 実機: 相手の名前が「つながっています: 」の後ろで数文字しか入らなかった → 名前は次の行に 1行まるごと
    const char* pn = rxFake ? "試験のスマートフォンの名前" : rxConn ? rxSink->get_peer_name() : nullptr;
    l[1] = rxConn ? (pn ? glyphFix(pn) : String("")) : String("名前: ") + RX_NAME; c[1] = rxConn ? COL_OK : COL_LABEL;
    l[2] = rxConn ? rxText(0) : String(""); c[2] = COL_TEXT;
    l[3] = rxConn ? rxText(1) : String(""); c[3] = COL_LABEL;
    l[4] = rxConn ? rxText(2) : String(""); c[4] = COL_LABEL;
    if (rxConn) {
      l[5] = play ? "再生中" : "停止中";
      if (rxTrackN > 0) { if (rxTrackAll > 0) snprintf(b, sizeof(b), "  %d/%d曲目", rxTrackN, rxTrackAll); else snprintf(b, sizeof(b), "  %d曲目", rxTrackN); l[5] += b; }
      snprintf(b, sizeof(b), "  %.1fkHz", rxRate / 1000.0f);
      l[5] += b;
    }
    c[5] = play ? COL_OK : COL_LABEL;
    l[6] = rxTimeText(); c[6] = COL_TEXT;
    l[7] = snd; c[7] = COL_TEXT;
    n = 8;
  } else {                             // スペクトラム・波形
    l[0] = rxConn ? (rxTitle[0] ? rxText(0) : String("(曲名なし)")) : String("スマホからつないでください"); c[0] = rxConn ? COL_TEXT : COL_WARN;
    l[1] = rxConn ? rxText(1) : String(""); c[1] = COL_LABEL;
    String t = rxTimeText();
    l[2] = t.length() ? t + "  " + vp + "%  " + EQ_NAMES[eqPreset] : snd; c[2] = COL_TEXT;
    n = 3;
  }
  static const int YT[8] = { 40, 60, 82, 102, 122, 144, 164, 193 };   // 1.54インチ(高さ 240)でも下の 34 点(206〜)と重ならない
  rxFont(&fonts::lgfxJapanGothic_16);
  rxG->setTextDatum(middle_left);
  for (int k = 0; k < n; k++) {
    if (l[k] == last[k]) continue;
    last[k] = l[k];
    rxLine(rxView == RV_TEXT ? YT[k] : k == 0 ? 40 : k == 1 ? 60 : LCD_H - 45, l[k], c[k]);
  }
  if (rxView == RV_TEXT) rxBar(177, 4, full);
  else rxBar(LCD_H - 60, 3, full);
}

// 棒・波形・画面いっぱいの絵(loop から毎回)
void rxVizTick(uint32_t now) {
  bool lit = lcd.getBrightness() > 0 && !rxMenuOn && pdKey < 0;   // step156: プルダウンの間は止めておく
  if (goomOn && (rxMenuOn || rxView != RV_GOOM)) goomClose(false);
  if (rxView == RV_GOOM) {
    if (!lit) { vizTap = false; return; }
    if (!goomOn) {
      lcd.fillScreen(TFT_BLACK);
      if (!goomOpen()) { rxView = RV_SPEC; rxDraw(true); rxNotice("メモリが足りません"); return; }
    }
    updateGoom(!rxFlow);
    return;
  }
  bool on = lit && (rxView == RV_SPEC || rxView == RV_WAVE);
  vizTap = on;
  if (!on) { vizWorkFree(); return; }
  if (!vizIn) vizIn = (int16_t*)heap_caps_malloc(sizeof(int16_t) * viz::N, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!vizIn || !vizRing || !vizWorkGet()) return;
  if (now - rxSpecAt < 40) return;
  uint32_t dt = min(now - rxSpecAt, (uint32_t)250);
  rxSpecAt = now;
  vizFrames++;
  uint32_t w = vizW;
  for (int i = 0; i < viz::N; i++) vizIn[i] = rxFlow ? vizRing[(w - viz::N + i) & (VIZ_RING - 1)] : 0;
  const int top = 74, base = LCD_H - 64, h = base - top;
  lcd.startWrite();
  if (rxView == RV_SPEC) {
    float db[VIZ_BARS];
    viz::spectrum(vizIn, VIZ_BARS, db, (float)rxRate);
    const float barFall  = h * dt / (VZF_BAR_SEC[setVzF] * 1000.0f);
    const float peakFall = h * dt / (VZF_PEAK_SEC[setVzF] * 1000.0f);
    const uint32_t hold  = VZF_HOLD_MS[setVzF];
    for (int k = 0; k < VIZ_BARS; k++) {
      float v = (db[k] + 60.0f) / 60.0f * h;   // -60dB〜0dB を 0〜h に(再生画面と同じ)
      if (v < 0) v = 0;
      if (v > h) v = h;
      if (v >= vizLevel[k]) vizLevel[k] = v;
      else vizLevel[k] = max(v, vizLevel[k] - barFall);
      if (vizLevel[k] >= vizPeak[k]) { vizPeak[k] = vizLevel[k]; vizPeakAt[k] = now; }
      else if (now - vizPeakAt[k] > hold) vizPeak[k] = max(vizLevel[k], vizPeak[k] - peakFall);
      vizDrawBar(k, (int)vizLevel[k], (int)vizPeak[k], base, h);
    }
  } else {                             // step154: 波形(再生画面と同じ描き方)
    int start = 0;
    for (int i = 1; i < viz::N - 2 * VIZ_WAVE_W; i++) {
      if (vizIn[i - 1] < 0 && vizIn[i] >= 0) { start = i; break; }
    }
    const int mid = top + h / 2;
    uint16_t c = curStyle == STY_CYBER ? COL_ACC : COL_BAR;
    int16_t ny[VIZ_WAVE_W];
    for (int x = 0; x < VIZ_WAVE_W; x++) ny[x] = (int16_t)constrain(mid - vizIn[start + 2 * x] * (h / 2) / 16384, top, base - 1);
    if (vizWaveY[0] < 0) lcd.fillRect(0, top, 240, h, COL_BG);
    else {
      for (int x = 0; x < VIZ_WAVE_W; x++) {
        int oy = vizWaveY[x], py = x > 0 ? vizWaveY[x - 1] : oy;
        lcd.drawFastVLine(8 + x, min(oy, py), abs(oy - py) + 1, COL_BG);
      }
    }
    lcd.drawFastHLine(8, mid, VIZ_WAVE_W, mix565(COL_BG, COL_LABEL, 110));
    for (int x = 0; x < VIZ_WAVE_W; x++) {
      int y = ny[x], py = x > 0 ? ny[x - 1] : y;
      lcd.drawFastVLine(8 + x, min(y, py), abs(y - py) + 1, c);
    }
    for (int x = 0; x < VIZ_WAVE_W; x++) vizWaveY[x] = ny[x];
  }
  lcd.endWrite();
}

// ジャケットを受ける(ジャケットの画面のときだけ)
void rxArtTick(uint32_t now) {
  static uint32_t tryAt = 0;
  static int tries = 0;
  if (!rxSink->is_avrc_connected()) { tries = 0; return; }
  if (rxCaDone) {                      // 届いた: ほどいて絵にする
    rxCaDone = false;
    int S = rxArtBox();
    if (!rxArtSpr) { rxArtSpr = new LGFX_Sprite(&lcd); rxArtSpr->setPsram(true); rxArtSpr->setColorDepth(16); }
    if (rxArtSize != S) { rxArtSpr->deleteSprite(); rxArtSize = rxArtSpr->createSprite(S, S) ? S : 0; }
    uint32_t t0 = millis();
    rxArtOk = false;
    if (rxArtSize && !rxCaBad && rxArtLen > 4) {
      rxArtSpr->fillSprite(COL_BG);
      rxArtOk = artDrawTo(rxArtSpr, rxArtBuf, rxArtLen, S);
    }
    rxArtVer++;
    Serial.printf("[受信機] ジャケット: %lu バイト、受けるのに %lums、描くのに %lums %s\n", (unsigned long)rxArtLen, (unsigned long)(t0 - rxCaAt),
                  (unsigned long)(millis() - t0), rxArtOk ? "OK" : "読めません");
    if (rxView == RV_ART && !rxMenuOn && pdKey < 0) rxArtDraw(false);
  }
  if (rxCaBusy && now - rxCaAt > 10000) { rxCaBad = true; rxCaBusy = false; rxCaDone = true; Serial.println("[受信機] ジャケット: 届きません"); return; }
  if (rxView != RV_ART || rxMenuOn || !rxCaFeat) return;
  if (!rxCaConn) {
    if (tries >= 3 || (tries > 0 && now - tryAt < 5000)) return;
    tries++;
    tryAt = now;
    esp_err_t e = esp_avrc_ct_cover_art_connect(0);
    Serial.printf("[受信機] ジャケットの線をつなぎに行きます(%d回目、%d)\n", tries, (int)e);
    return;
  }
  if (rxCaAsk) { rxCaAsk = false; rxSink->askMeta(); return; }   // 絵の番号は、線がつながった後にもらえる
  if (rxCaBusy) return;
  char h[8];
  portENTER_CRITICAL(&rxMux);
  strlcpy(h, rxCaHandle, sizeof(h));
  portEXIT_CRITICAL(&rxMux);
  if (!h[0] || strcmp(h, rxCaGot) == 0) return;
  if (!rxArtBuf) rxArtBuf = (uint8_t*)heap_caps_malloc(RX_ART_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!rxArtBuf) return;
  strlcpy(rxCaGot, h, sizeof(rxCaGot));
  rxArtLen = 0;
  rxCaBad = false;
  rxCaAt = now;
  rxCaBusy = true;
  if (esp_avrc_ct_cover_art_get_linked_thumbnail((uint8_t*)rxCaGot) != ESP_OK) { rxCaBad = true; rxCaBusy = false; rxCaDone = true; }
}

// 表示を替える(覚えておく)
void rxSetView(int v) {
  v = constrain(v, 0, RV_COUNT - 1);
  if (v == RV_GOOM && rxView != RV_GOOM) rxViewBack = rxView;   // step156
  rxView = v;
  Preferences p;
  if (p.begin("rx", false)) { p.putUChar("view", (uint8_t)rxView); p.end(); }
  Serial.printf("[受信機] 表示: %s\n", RV_NAMES[rxView]);
  rxSpecAt = 0;
  if (goomOn && rxView != RV_GOOM) goomClose(false);
  if (rxMenuOn) rxMenuDraw(false, false);   // メニューの中では値の行だけ
  else rxDraw(true);
}

// ---- 切る・戻る ----
int rxVolLim() {                       // 有線の音量の上限(設定の「音量の上限(有線)」)
  int p = VOL_LIM_PCT[setVlW];
  return p >= 100 ? 127 : (p * 127 + 99) / 100;
}
void rxSaveAll() {                     // 音量と、変えた設定
  Preferences p;
  if (rxSink && p.begin("rx", false)) {
    uint8_t v = (uint8_t)rxSink->get_volume();
    if (p.getUChar("vol", RX_VOL_START) != v) p.putUChar("vol", v);
    p.end();
  }
  saveSettings();
}
void rxQuiet() {                       // スマホの再生を止めて、アンプを切るのを待つ
  rxStopPhone();
  ampWant = false;
  rxLastData = millis() - RX_AMP_HOLD_MS;
  uint32_t t0 = millis();
  while (ampIs && millis() - t0 < 500) { updateLeds(); delay(10); }
  setLeds(0);
}
// 切る(次に入れると音楽のプログラム)
void rxPowerOff(const char* why) {
  Serial.printf("[受信機] 電源を切ります: %s\n", why);
  rxSaveAll();
  rxQuiet();
  lcd.setBrightness(blNormal());
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(why, 120, 100);
  lcd.drawString("電源を切ります", 120, 130);
  delay(1500);
  lcd.setBrightness(0);
  digitalWrite(POWER_HOLD, LOW);
  delay(5000);
  goDeepSleep();
}

// step154: アラーム待ちで眠る(alSleep の受信機用。鳴らすのは起きた後の音楽のプログラム)
void rxAlSleep(const char* why) {
  int64_t n = alNext();
  if (n == 0) { rxPowerOff(why); return; }
  Serial.printf("[受信機] アラーム待ちで眠ります: %s\n", why);
  rxSaveAll();
  rxQuiet();
  lcd.setBrightness(blNormal());
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString("アラーム待ちで眠ります", 120, 90);
  lcd.drawString((alClock(n) + " に鳴らします").c_str(), 120, 120);
  lcd.drawString(("あと" + alLeft(n - alNow())).c_str(), 120, 150);
  delay(1500);
  lcd.setBrightness(0);
  lcd.sleep();
  while (digitalRead(BTN_MENU) == LOW || digitalRead(POWER_BTN) == HIGH) delay(10);   // 押したままだとすぐ起きる
  delay(50);
  alWake = n;
  alBatN = 0;
  alBatSaved = false;
  batMv = readBatteryMv();
  alBatAdd(AB_SLEEP, batMv);
  alSleepNow();
}
void rxOffOrWait(const char* why) {
  if (alNext()) rxAlSleep(why);
  else rxPowerOff(why);
}
// 電源の長押し・メニューの「電源を切る」: アラームがオンなら聞く(alAskOff と同じ。8秒 何もしなければアラーム待ち)
void rxAskOff(const char* why) {
  int64_t n = alNext();
  if (n == 0) { rxPowerOff(why); return; }
  if (goomOn) goomClose(false);
  pdKey = -1;                          // step156
  lastInputAt = millis();
  blForceOff = false;
  lcd.setBrightness(blNormal());
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_WARN, COL_BG);
  lcd.drawString(("アラーム " + alClock(n)).c_str(), 120, 40);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString("決定: アラーム待ちで眠る", 120, 86);
  lcd.drawString("電源: 本当に切る", 120, 116);
  lcd.drawString("(切ると鳴りません)", 120, 138);
  lcd.drawString("戻る: やめる", 120, 168);
  uint32_t t0 = millis();
  int shown = -1;
  for (;;) {
    int left = 8 - (int)((millis() - t0) / 1000);
    if (left <= 0) { rxAlSleep(why); return; }
    if (left != shown) {
      shown = left;
      lcd.fillRect(0, 200, 240, 24, COL_BG);
      lcd.setTextColor(COL_LABEL, COL_BG);
      lcd.drawString((String(left) + "秒で眠ります").c_str(), 120, 212);
    }
    expanderRead();
    bool m = btnMenu.poll() == EV_SHORT, b = btnBack.poll() == EV_SHORT;
    bool pw = btnPower.poll() == EV_SHORT;   // 長押しで来たときは、離して押し直すまで来ない
    if (setBswp) { bool x = m; m = b; b = x; }
    if (m) { rxAlSleep(why); return; }
    if (pw) { rxPowerOff(why); return; }
    if (b) break;
    updateLeds();
    delay(10);
  }
  lastInputAt = millis();
  rxDraw(true);
}

// 音楽に戻る(再起動。"rx" はもう消してある)
void rxExit(const char* from) {
  Serial.printf("[受信機] 音楽に戻ります(%s)\n", from);
  rxSaveAll();
  rxKeepSnooze();
  rxQuiet();
  fwScreen(strcmp(from, "アラーム") == 0 ? "もうすぐアラームです" : "音楽に戻ります", "再起動します", false);
  delay(500);
  ESP.restart();
}

// ---- 操作 ----
// step152: イコライザーの値を音楽のプログラムと同じ所(NVS "resume")から読む・書く
void rxEqLoad() {
  Preferences pref;
  int eqp = 0;
  int8_t eqc[eq::BANDS] = { 0, 0, 0, 0, 0 };
  if (pref.begin("resume", true)) {
    eqp = pref.getUChar("eqp", 0);
    if (pref.getBytesLength("eqc") == sizeof(eqc)) pref.getBytes("eqc", eqc, sizeof(eqc));
    pref.end();
  }
  for (int k = 0; k < eq::BANDS; k++) eqCustom[k] = constrain(eqc[k], -eq::GAIN_MAX, eq::GAIN_MAX);
  eqSetPreset(eqp < EQ_PRESET_COUNT ? eqp : 0);
}
void rxEqPut(int p) {                  // step156: 知らせなし(F キー・メニュー)
  eqSetPreset((p + EQ_PRESET_COUNT) % EQ_PRESET_COUNT);
  Preferences pref;
  if (pref.begin("resume", false)) { pref.putUChar("eqp", (uint8_t)eqPreset); pref.end(); }
}
void rxEqSet(int p) {
  rxEqPut(p);
  if (!rxMenuOn) rxNotice(String("EQ: ") + EQ_NAMES[eqPreset]);
}
void rxVol(int d) {
  int lim = rxVolLim(), now = rxSink->get_volume(), v = constrain(now + d * RX_VOL_STEP, 0, lim);
  if (v != now) rxSink->set_volume((uint8_t)v);
  if (rxMenuOn || pdKey >= 0 || rxView == RV_GOOM || rxView == RV_ART || (d > 0 && v == lim && lim < 127))
    rxNotice(String("音量 ") + (v * 100 + 63) / 127 + "%" + (v == lim && lim < 127 ? "(上限)" : ""));
  else rxDraw(false);
}
// スマホへの操作(a は有線イヤホンのリモコンと同じ JA_xxx。本体のボタンも、有線イヤホンのボタンもここ)
void rxRemote(int a) {
  if (a == JA_VUP || a == JA_VDN) { rxVol(a == JA_VUP ? 1 : -1); return; }
  if (!rxConn) { rxNotice("スマホがつながっていません"); return; }
  if (a == JA_PLAY) {
    bool p = rxPlaying();
    if (p) rxSink->pause(); else rxSink->play();
    rxPauseAt = p ? millis() | 1 : 0;
    if (rxMenuOn || rxView != RV_TEXT) rxNotice(p ? "一時停止" : "再生");
  } else if (a == JA_NEXT) { rxSkipAt = millis(); rxSink->next(); if (rxView == RV_GOOM) rxNotice("次の曲"); }
  else if (a == JA_PREV) { rxSkipAt = millis(); rxSink->previous(); if (rxView == RV_GOOM) rxNotice("前の曲"); }
  rxAskAt = (millis() + 500) | 1;
}
void rxStopPhone() { if (rxPlaying()) { rxSink->pause(); delay(300); } }   // 切る前に、スマホの再生を止める

// step155: 早送り・巻き戻しが効いたか。スマホは「受けた」と返すだけで、アプリが動かしたかは分からないので、位置で見る
const uint32_t RX_SK_WAIT = 2000;      // 始めてから、位置を見るまで
const uint32_t RX_SK_HOLD = 700;       // これより短い長押しは見ない(少しずつ動かすアプリでは、動いた分が小さい)
const int32_t  RX_SK_MOVE = 1000;      // 時間がたった分とこれだけ違えば、効いた
void rxSeekJudge(uint32_t now) {
  if (!rxSkCmd) return;
  uint32_t t = rxAgo(now, rxSkAt);
  if (!rxConn || rxStat != 1 || rxTrackVer != rxSkTrk || (!rxSeekCmd && t < RX_SK_HOLD) || t > RX_SK_WAIT + 4000) { rxSkCmd = 0; return; }
  if (t < RX_SK_WAIT) return;
  if (!rxSkAsked) { rxSkAsked = true; rxAskAt = now | 1; return; }
  portENTER_CRITICAL(&rxMux);
  uint32_t pos = rxPosMs, at = rxPosAns, dur = rxDurMs;
  portEXIT_CRITICAL(&rxMux);
  if ((int32_t)(at - (rxSkAt + RX_SK_WAIT)) < 0) return;   // まだ届いていない
  int32_t mv = (int32_t)(pos - (rxSkPos + (at - rxSkAt)));
  bool end = dur && pos + 1500 >= dur;                     // 曲の終わりに着いた
  Serial.printf("[受信機] 早送り/巻き戻しで動いた分 %ldms(%s)\n", (long)mv, abs(mv) >= RX_SK_MOVE || end ? "効いた" : "効いていない");
  if (abs(mv) < RX_SK_MOVE && !end) rxNotice("このアプリでは効きません");
  rxSkCmd = 0;
}

// step154: 前/次を押し続けている間、早送り・巻き戻し(AVRCP は 2秒で「離した」とみなすので、1秒ごとに押し直す)
uint32_t rxSeekSimMs = 0;              // シリアル key next long で押し続ける時間(0 = 3秒)
void rxSeekStart(int cmd, uint32_t ms) {   // step156: ms = 0 ならボタンを離すまで、それ以外は ms の間だけ押す
  if (ms && rxSeekCmd == cmd && rxSeekSim) { rxSeekSim = (rxSeekSim + ms) | 1; return; }   // 続けて押したら足していく(音楽の飛ぶ操作と同じ)
  if (rxSeekCmd || rxSeekBlock) return;
  rxSeekRsp = 0;
  if (!rxSink->pass(cmd, true)) { rxSeekBlock = true; rxNotice("スマホがつながっていません"); return; }
  rxSeekCmd = cmd;
  rxSeekAt = millis();
  rxSeekSim = ms ? (rxSeekAt + ms) | 1 : 0;
  rxSkCmd = 0;                         // step155
  if (rxPosOk && rxStat == 1) {
    rxSkPos = rxPosNow();
    rxSkAt = rxSeekAt;
    rxSkTrk = rxTrackVer;
    rxSkAsked = false;
    if (cmd == ESP_AVRC_PT_CMD_FAST_FORWARD || rxSkPos >= 3000) rxSkCmd = cmd;   // 曲の頭での巻き戻しは、動く分が小さい
  }
  Serial.printf("[受信機] %s\n", cmd == ESP_AVRC_PT_CMD_FAST_FORWARD ? "早送り" : "巻き戻し");
  rxNotice(cmd == ESP_AVRC_PT_CMD_FAST_FORWARD ? "早送り" : "巻き戻し");
}
void rxSeekTick(uint32_t now) {
  rxSeekJudge(now);                    // step155
  bool old = setKeyM == KEYM_OLD;      // step156: 今まで通りなら、十字の上下も前/次
  bool heldN = btnNext.pressed || (old && btnDown.pressed), heldP = btnPrev.pressed || (old && btnUp.pressed);
  if (rxSeekBlock && !heldN && !heldP) rxSeekBlock = false;
  if (!rxSeekCmd) return;
  if (rxSeekRsp == ESP_AVRC_RSP_NOT_IMPL || rxSeekRsp == ESP_AVRC_RSP_REJECT) {
    rxSeekRsp = 0;
    rxSeekCmd = 0;
    rxSkCmd = 0;
    rxSeekBlock = true;
    rxNotice("スマホが対応していません");
    return;
  }
  bool held = rxSeekSim ? (int32_t)(rxSeekSim - now) > 0 : (rxSeekCmd == ESP_AVRC_PT_CMD_FAST_FORWARD ? heldN : heldP);
  if (held && rxConn) {
    if (now - rxSeekAt >= 1000) { rxSeekAt = now; rxSink->pass(rxSeekCmd, true); rxAskAt = (now + 300) | 1; }   // step155: 押している間も位置を聞く
    if (rxMsgOn) rxMsgAt = now;
    lastInputAt = now;
    return;
  }
  rxSink->pass(rxSeekCmd, false);
  rxSeekCmd = 0;
  rxAskAt = (now + 300) | 1;
}

// 電源ボタンの短押し: ロックをかける・外す
void rxHold() {
  holdOn = !holdOn;
  closePulldown();                     // step156: 開いたままロックしない(音楽と同じ)
  Serial.printf("[受信機] ボタンのロック: %s\n", holdOn ? "かけました" : "外しました");
  rxNotice(holdOn ? "ロックしました" : "ロックを外しました");
  if (!rxMenuOn && rxView != RV_GOOM) rxHead(false);
}

// ---- F キー(step156)。割り当てとプルダウンは音楽のときと同じもの(fkPress・pdSelect から呼ばれる) ----
const char* const RX_REP[4]  = { "―", "しない", "1曲", "全曲" };   // スマホに送った値(0 = まだ)。言葉は音楽のときと同じ
const char* const RX_SHUF[3] = { "―", "オフ", "オン" };
bool rxRepeatOne() { return rxRepSent == 2; }
bool rxCant(int a) {                   // 受信機ではできない操作(曲はスマホにあり、音は有線だけなので)
  return a == FA_OUTPUT || a == FA_ADDPL || a == FA_SPEED || a == FA_OPEN_FOLDER || a == FA_OPEN_M3U || a == FA_OPEN_QUEUE ||
         a == FA_CHART || a == FA_BPM || a == FA_FAV || a == FA_CASS || a == FA_AB || a == FA_REC;   // step158、step166、step171
}
int rxViewShown() { return rxView == RV_GOOM ? rxViewBack : rxView; }   // 「表示」の値。絵の間は、閉じたら出るもの(音楽と同じ)
uint32_t rxPdSig() {
  return (uint32_t)rxShufSent | ((uint32_t)rxRepSent << 2) | ((uint32_t)(rxPitch + 8) << 4) | ((uint32_t)eqPreset << 9) |
         ((uint32_t)rxViewShown() << 13) | (((uint32_t)sleepSel << 28) ^ ((uint32_t)sleepShownNum() << 16));
}
String rxActionText(int a) {
  switch (a) {
    case FA_SHUFFLE: return String("シャッフル: ") + RX_SHUF[rxShufSent];
    case FA_REPEAT:  return String("リピート: ") + RX_REP[rxRepSent];
    case FA_OUTPUT:  return "出力: 有線";
    case FA_PITCH:   return "高さ: " + pitchText(rxPitch);
    case FA_EQNEXT:  return String("EQ: ") + EQ_NAMES[eqPreset];
    case FA_SLEEP:   return "タイマー: " + sleepText();
    case FA_DISPLAY: return String("表示: ") + RV_NAMES[rxViewShown()];
    default:         return faName(a);
  }
}
void rxPdClosed() {                    // プルダウンを閉じた: 下の画面を描き直す
  rxSpecAt = 0;
  if (rxView == RV_GOOM && goomOn && !rxMenuOn) { lcd.fillScreen(TFT_BLACK); goomOverlayDrawn = false; }
  else rxDraw(true);
}
void rxPdTick() {                      // 開いている間に値が変わったら(タイマーの残りなど)、行を描き直す
  static uint32_t lastSig = 0;
  static int lastKey = -1;
  if (pdKey >= 0) {
    uint32_t sig = pdSignature();
    if (pdKey != lastKey) lastSig = sig;
    else if (sig != lastSig) { lastSig = sig; pdRedrawRows(); }
  }
  lastKey = pdKey;
}
// スマホのシャッフル・リピートを値 v にするよう送る
bool rxSendTo(bool rep, int v) {
  if (!rxConn) { closePulldown(); rxNotice("スマホがつながっていません"); return false; }
  (rep ? rxRepSent : rxShufSent) = v;
  esp_err_t e = esp_avrc_ct_send_set_player_value_cmd(8, rep ? ESP_AVRC_PS_REPEAT_MODE : ESP_AVRC_PS_SHUFFLE_MODE, v);
  Serial.printf("[受信機] %s = %d(%s)を送りました(%d)\n", rep ? "リピート" : "シャッフル", v, rep ? RX_REP[v] : RX_SHUF[v], (int)e);
  return true;
}
// 次の値へ。順は音楽と同じ(全曲 → 1曲 → しない、オン ⇔ オフ)。まだ送っていなければ 全曲・オン から
bool rxSendNext(bool rep) {
  int v = rep ? rxRepSent : rxShufSent;
  return rxSendTo(rep, rep ? (v <= 1 ? 3 : v - 1) : (v == 2 ? 1 : 2));
}
// 1つの操作をする。知らせも画面も済んでいれば true(runAction と同じ)
bool rxRunAction(int a) {
  if (rxCant(a)) {
    Serial.printf("[受信機] F キー: %s は使えません\n", faName(a).c_str());
    closePulldown();
    rxNotice(a == FA_OUTPUT ? "受信機は有線だけです" : "受信機では使えません");
    return true;
  }
  switch (a) {
    case FA_SHUFFLE: if (!rxSendNext(false)) return true; break;
    case FA_REPEAT:  if (!rxSendNext(true)) return true; break;
    case FA_BACK_S: case FA_FWD_S: case FA_BACK_L: case FA_FWD_L:   // 何秒動くかはスマホのアプリしだい。効かなければ rxSeekJudge が知らせる
      if (!rxConn) { closePulldown(); rxNotice("スマホがつながっていません"); return true; }
      rxSeekStart(seekSecOf(a) > 0 ? ESP_AVRC_PT_CMD_FAST_FORWARD : ESP_AVRC_PT_CMD_REWIND, a == FA_BACK_L || a == FA_FWD_L ? 3000 : 1000);
      return true;                     // 知らせは rxSeekStart が出す
    case FA_PITCH:   rxPitch = rxPitch >= PITCH_MAX ? PITCH_MIN : rxPitch + 1; break;
    case FA_EQNEXT:  rxEqPut(eqPreset + 1); break;
    case FA_SOUNDRESET: rxPitch = 0; rxEqPut(0); break;
    case FA_SCREENOFF:  blForceOff = true; break;
    case FA_SLEEP:   sleepSet(sleepSel + 1); break;
    case FA_DISPLAY: {                 // 文字 → スペクトラム → 波形 → ジャケット。絵の間は、閉じたら出るものを替える(音楽と同じ)
      int v = (rxViewShown() + 1) % RV_COUNT;
      if (v == RV_GOOM) v = (v + 1) % RV_COUNT;
      if (rxView == RV_GOOM) rxViewBack = v; else rxSetView(v);
      break;
    }
    case FA_NONE: break;
    case FA_VIZ:                       // 画面いっぱいの絵(開いていれば閉じる)
      pdKey = -1;
      rxMenuOn = rxMenuEdit = false;
      rxSetView(rxView == RV_GOOM ? rxViewBack : RV_GOOM);
      return true;
    case FA_OPEN_EQ: case FA_OPEN_BT: case FA_OPEN_SET:   // メニューのその行へ
      pdKey = -1;
      rxMenuOpenAt(a == FA_OPEN_EQ ? RM_EQ : a == FA_OPEN_BT ? RM_PEER : 0);
      return true;
  }
  Serial.printf("[受信機] F キー: %s\n", actionText(a).c_str());
  return false;
}

// ---- メニュー(決定で開く) ----
String rxMenuName(int i) {
  static const char* const N[RM_COUNT] = { "表示", "イコライザー", "音の高さ", "モノラル", "音量の上限", "スリープ", "スマホのシャッフル",
                                           "スマホのリピート", "自動でつなぎ直す", "", "音楽に戻る", "電源を切る" };
  if (i == RM_PEER) return rxConn ? "このスマホを切る" : "前のスマホにつなぐ";
  return N[i];
}
String rxMenuVal(int i) {
  switch (i) {
    case RM_VIEW:  return RV_NAMES[rxView];
    case RM_EQ:    return EQ_NAMES[eqPreset];
    case RM_PITCH: return rxPitch == 0 ? String("そのまま") : pitchText(rxPitch);
    case RM_MONO:  return rxMono ? "オン" : "オフ";
    case RM_VLIM:  return VOL_LIM_PCT[setVlW] >= 100 ? String("なし") : String(VOL_LIM_PCT[setVlW]) + "%";
    case RM_SLEEP: return sleepText();
    case RM_SHUF:  return RX_SHUF[rxShufSent];
    case RM_REP:   return RX_REP[rxRepSent];
    case RM_RECON: return rxRecon ? "オン" : "オフ";
    default:       return "";
  }
}
int rxRows() { return (LCD_H - 28 - 2) / 26; }   // 240 なら 8行
void rxMenuRow(int i) {
  if (i < rxMenuTop || i >= rxMenuTop + rxRows()) return;
  int y = 29 + (i - rxMenuTop) * 26;
  bool sel = i == rxMenuCur, ed = sel && rxMenuEdit;   // step156: 値を変えている行は音楽の設定と同じ色と「< 値 >」
  paintRowBg(0, y, 240, 26, ed ? 2 : sel ? 1 : 0);
  uint16_t bg = ed ? COL_EDIT : sel ? COL_SEL : COL_BG;
  drawIconT(RM_ICONS[i], 6, y + 5, onBg(COL_LABEL, bg));
  rxFont(&fonts::lgfxJapanGothic_16);
  rxG->setTextDatum(middle_left);
  rxG->setTextColor(onBg(COL_TEXT, bg));
  rxG->drawString(rxMenuName(i), 28, y + 13);
  rxG->setTextDatum(middle_right);
  rxG->setTextColor(onBg(sel ? COL_WARN : COL_LINK, bg));
  rxG->drawString(ed ? "< " + rxMenuVal(i) + " >" : rxMenuVal(i), 232, y + 13);
}
// full = 全部、rows = 行だけ全部。どちらでもなければ、変わった値の行だけ
void rxMenuDraw(bool full, bool rows) {
  static String last[RM_COUNT];
  if (pdKey >= 0) return;              // step156
  if (full) {
    rxG->fillScreen(COL_BG);
    rows = true;
  }
  rxHead(full);
  if (rows) rxG->fillRect(0, 29 + rxRows() * 26, 240, LCD_H - 29 - rxRows() * 26, COL_BG);
  if (rxMsgOn && !full) { if (rows) rxHint(); return; }   // 知らせの間は、消えてからまとめて描く
  for (int i = 0; i < RM_COUNT; i++) {
    String v = rxMenuName(i) + rxMenuVal(i);
    if (!rows && v == last[i]) continue;
    last[i] = v;
    rxMenuRow(i);
  }
  if (rxMsgOn) rxHint();
}
void rxMenuOpenAt(int row) {            // step156: いつも決まった行から(音楽の一覧と同じ)
  rxMenuOn = true;
  rxMenuEdit = false;
  rxMenuCur = row;
  rxMenuTop = max(0, row - rxRows() + 1);
  rxMsgOn = false;
  if (goomOn) goomClose(false);
  rxDraw(true);
}
void rxMenuClose() {
  rxMenuOn = rxMenuEdit = false;
  rxMsgOn = false;
  saveSettings();                      // 音量の上限
  rxSpecAt = 0;
  rxDraw(true);
}
void rxMenuGo(int c) {
  int was = rxMenuCur, topWas = rxMenuTop, n = rxRows();
  if (c == was) return;
  bool msg = rxMsgOn;                  // 知らせが下の行に重なっていれば、消して描き直す
  rxMsgOn = false;
  rxMenuCur = c;
  if (rxMenuCur < rxMenuTop) rxMenuTop = rxMenuCur;
  if (rxMenuCur >= rxMenuTop + n) rxMenuTop = rxMenuCur - n + 1;
  if (rxMenuTop != topWas || msg) { rxMenuDraw(false, true); return; }
  rxMenuRow(was);
  rxMenuRow(rxMenuCur);
}
void rxPutFlag(const char* key, bool on) {
  Preferences p;
  if (p.begin("rx", false)) { p.putUChar(key, on ? 1 : 0); p.end(); }
}
// step156: 値を変えている間の前/次(端で止まる。音楽の setStep と同じ)
void rxMenuStep(int i, int d) {
  switch (i) {
    case RM_VIEW: { int v = constrain(rxView + d, 0, RV_COUNT - 1); if (v != rxView) rxSetView(v); return; }   // メニューのまま。閉じるとその表示
    case RM_MONO:  if (rxMono != (d > 0)) { rxMono = d > 0; rxPutFlag("mono", rxMono); } break;
    case RM_VLIM: {
      int v = constrain(setVlW + d, 0, VOL_LIM_COUNT - 1);
      if (v != setVlW) { setVlW = v; setDirty = true; }
      break;
    }
    case RM_RECON:
      if (rxRecon != (d > 0)) { rxRecon = d > 0; rxPutFlag("ar", rxRecon); rxSink->set_auto_reconnect(rxRecon, 3); }
      break;
  }
  rxMenuDraw(false, false);
}
void rxMenuEditSet(bool on) {
  rxMenuEdit = on;
  if (!on) saveSettings();
  rxMenuRow(rxMenuCur);
}
// 決定: 音楽のときの同じ行と同じ(EQ・高さ・タイマー・シャッフル・リピートは次の値、ほかの値は変え始める/終わる)
void rxMenuSelect(int i) {
  switch (i) {
    case RM_VIEW: case RM_MONO: case RM_VLIM: case RM_RECON: rxMenuEditSet(!rxMenuEdit); return;
    case RM_EQ:    rxEqPut(eqPreset + 1); break;
    case RM_PITCH: rxPitch = rxPitch >= PITCH_MAX ? PITCH_MIN : rxPitch + 1; Serial.printf("[受信機] 高さ %d\n", (int)rxPitch); break;
    case RM_SLEEP: sleepSet(sleepSel + 1); rxHead(false); break;
    case RM_SHUF: case RM_REP:
      if (rxSendNext(i == RM_REP)) { rxMenuRow(i); rxNotice("スマホへ送りました"); }
      return;
    case RM_PEER:
      if (rxConn) { rxStopPhone(); rxSink->disconnect(); rxNotice("ほかのスマホからつなげます"); }
      else rxNotice(rxSink->reconnect() ? "前のスマホにつなぎます" : "前のスマホがありません");
      return;
    case RM_BACK:  rxExit("メニュー"); return;
    case RM_OFF:   rxStopPhone(); rxAskOff("メニューから"); return;
  }
  rxMenuDraw(false, false);
}
void rxMenuReset(int i) {              // 決定の長押し: 最初の値へ
  switch (i) {
    case RM_VIEW:  if (rxView != RV_TEXT) rxSetView(RV_TEXT); return;
    case RM_EQ:    rxEqPut(0); break;
    case RM_PITCH: rxPitch = 0; break;
    case RM_MONO: case RM_RECON: rxMenuStep(i, i == RM_RECON ? 1 : -1); return;
    case RM_VLIM:  if (setVlW != 0) { setVlW = 0; setDirty = true; saveSettings(); } break;
    case RM_SLEEP: sleepSet(0); rxHead(false); break;
    case RM_SHUF: case RM_REP:         // シャッフル: オフ、リピート: 全曲
      if ((i == RM_REP ? rxRepSent != 3 : rxShufSent == 2) && rxSendTo(i == RM_REP, i == RM_REP ? 3 : 1)) { rxMenuRow(i); rxNotice("スマホへ送りました"); }
      return;
    default: return;
  }
  rxMenuDraw(false, false);
}

// ---- 1秒ごと ----
// 電池: updateBattery の受信機用(ならし方・知らせる電圧・切る電圧は同じ。SD への記録は無し)
void rxBattery(uint32_t now) {
  static uint32_t acc = 0, lowSince = 0;
  static bool low = false, warned = false;
  readUsb();
  uint32_t mv = readBatteryMv();
  batRawMv = mv;
  if (acc == 0 || mv < BAT_NONE_MV || batMv < BAT_NONE_MV) acc = mv * 16;
  else acc = acc - acc / 16 + mv;
  batMv = (acc + 8) / 16;
  if (batteryPresent()) {
    int p = batteryPercent(batMv);
    if (batPct == 0 || p <= batPct - 2 || p >= batPct + (chgReal == CHG_ON ? 2 : 5) || p == 0) batPct = p;
  }
  updateCharge();
  if (chgMsg) {                        // USB をつないだ・満充電
    int m = chgMsg;
    chgMsg = 0;
    char p[12], b[48];
    batPctText(p, sizeof(p));
    if (m == 2 || chgState() == CHG_FULL) snprintf(b, sizeof(b), "充電が終わりました");
    else if (chgState() == CHG_ON) snprintf(b, sizeof(b), "充電しています %s", p);
    else snprintf(b, sizeof(b), "USB につながりました %s", p);
    if (lcd.getBrightness() > 0) rxNotice(b);
  }
  if (!batteryPresent() || usbPowered()) { low = false; return; }
  if (batMv < BAT_OFF_MV) {
    if (!low) { low = true; lowSince = now; }
    if (now - lowSince >= BAT_OFF_SEC * 1000) { rxStopPhone(); rxPowerOff("電池がなくなりました"); }
  } else low = false;
  if (batMv < BAT_WARN_MV && !warned) {
    warned = true;
    Serial.printf("[受信機] 電池が少なくなりました: %lumV\n", (unsigned long)batMv);
    lastInputAt = now;
    blForceOff = false;
    lcd.setBrightness(blNormal());
    rxNotice("電池が少なくなりました");
  } else if (batMv > BAT_WARN_MV + 100) warned = false;
}
// スリープタイマー(最後の 30秒はだんだん小さく。「曲の終わり」は、終わる直前か次の曲に変わったとき)
void rxSleepTick() {
  static uint32_t ends = 0;
  if (sleepSel != SLEEP_TRACK) ends = rxSongEnds;
  if (sleepSel == 0) return;
  bool off = false;
  if (sleepSel == SLEEP_TRACK) {
    uint32_t d = rxDurMs;
    off = rxSongEnds != ends || (rxPosOk && d > 3000 && rxStat == 1 && rxPosNow() + 600 >= d);
  } else {
    uint32_t left = sleepLeftMs();
    off = left == 0;
    if (left < SLEEP_FADE_MS) {
      uint32_t q = (uint32_t)((uint64_t)left * 32768 / SLEEP_FADE_MS);
      sleepGain = (int32_t)((q * q) >> 15);
    } else sleepGain = 32768;
  }
  if (!off) return;
  sleepGain = 0;
  delay(50);
  rxStopPhone();
  rxOffOrWait("スリープタイマー");
}

void rxStatus() {
  Serial.printf("[受信機] %s 相手=%s 音=%s %luHz 音量=%d/%d 受けた=%lu バイト 捨てた=%lu 足りない=%lu 詰めた=%lu 延ばした=%lu 遅れを戻した=%lu ためた=%u アンプ=%s 内蔵RAM 空き=%lu 最小=%lu\n",
                rxConn ? "接続" : "待ち", rxConn && rxSink->get_peer_name() ? rxSink->get_peer_name() : "-", rxFlow ? "来ている" : "止まっている",
                (unsigned long)rxRate, rxSink ? rxSink->get_volume() : -1, rxVolLim(), (unsigned long)rxBytes, (unsigned long)rxDrops,
                (unsigned long)rxUnderruns, (unsigned long)rxSqueeze, (unsigned long)rxStretch, (unsigned long)rxTrim,
                rxBuf ? (unsigned)xStreamBufferBytesAvailable(rxBuf) : 0, ampIs ? "入" : "切",
                (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
}
void rxStatusMore() {
  Serial.printf("[受信機] 様子=%d 位置=%lu/%lu秒(%s) 曲番号=%d/%d 曲=%lu 終わりまで=%lu EQ=%s 高さ=%d モノラル=%d スリープ=%s ロック=%d\n", (int)rxStat,
                (unsigned long)rxPosSec(), (unsigned long)rxDurSec(), rxPosOk ? "分かる" : "分からない", rxTrackN, rxTrackAll, (unsigned long)rxTrackVer, (unsigned long)rxSongEnds,
                EQ_NAMES[eqPreset], rxPitchNow, (int)rxMono, sleepText().c_str(), (int)holdOn);
  Serial.printf("[受信機] 字の数 曲名=%u アーティスト=%u アルバム=%u  ジャケット: 機能=%d 線=%d 番号=%s 状態=%d %luバイト\n", (unsigned)strlen(rxTitle),
                (unsigned)strlen(rxArtist), (unsigned)strlen(rxAlbum), (int)rxCaFeat, (int)rxCaConn, rxCaHandle[0] ? rxCaHandle : "-", rxArtState(), (unsigned long)rxArtLen);
  char clk[12] = "--:--";
  if (rtcValid) rtcText(clk, sizeof(clk), false);
  int64_t n = alNext();
  Serial.printf("[受信機] 表示=%s メニュー=%d 絵=%lu枚 時計=%s アラーム=%s 電池=%lumV %d%% 有線イヤホン=%s スタック残り 音=%lu loop=%lu\n", RV_NAMES[rxView], (int)rxMenuOn,
                (unsigned long)vizFrames, clk, n ? alClock(n).c_str() : "なし", (unsigned long)batMv, batPct, JK_NAMES[jackKind],
                (unsigned long)uxTaskGetStackHighWaterMark(rxOutHandle), (unsigned long)uxTaskGetStackHighWaterMark(nullptr));
  {                                    // step156: 音量を変えても「表示に渡る音」は変わらず、「出した音」だけ変わる
    int pk = 0;
    if (vizRing) for (int k = 0; k < VIZ_RING; k++) pk = max(pk, abs((int)vizRing[k]));
    Serial.printf("[受信機] 十字キー=%s 値を変えている=%d プルダウン=%d-%d 表示に渡る音=%d 掛ける大きさ=%ld(音量 %d) 出した音=%d\n", KEYM_NAMES[setKeyM], (int)rxMenuEdit,
                  pdKey, pdCursor, pk, (long)rxGain, rxSink->get_volume(), rxOutPk);
    rxOutPk = 0;
  }
  Serial.println("[受信機] コマンド: rx / key 名前 [long] / view 0〜4 / vol 0〜127 / keym 0|1 / eq 0〜6 / pitch -6〜6 / sleep 0〜7 / vlim 0〜8 / mono 0|1 / remote 0〜4 / hold / tone 0|1 / mute 0|1 / shot / posadd ms / holdms ms / back");
}

// 画面の写しをシリアルへ(試験用。スプライトに描いて、同じ色の続きを「個数:色」で)。棒・波形・画面いっぱいの絵は写らない
void rxDrawAll() {                     // step156: 全部描く(プルダウンが開いていれば、その上に)
  int k = pdKey;
  pdKey = -1;
  rxDraw(true);
  pdKey = k;
  if (k >= 0) { drawPulldown(); if (rxMsgOn) rxHint(); }
}
void rxShot() {
  if (rxView == RV_GOOM && !rxMenuOn) { Serial.println("[写し] 画面いっぱいの絵は写せません"); return; }
  LGFX_Sprite s(&lcd);
  s.setPsram(true);
  s.setColorDepth(16);
  if (!s.createSprite(240, LCD_H)) { Serial.println("[写し] メモリが足りません"); return; }
  gx = &s;
  rxG = &s;
  rxDrawAll();
  gx = &lcd;
  rxG = &lcd;
  Serial.printf("[写し] %d %d\n", 240, LCD_H);
  uint16_t row[240], before[240];
  for (int y = 0; y < LCD_H; y++) {
    for (int x = 0; x < 240; x++) row[x] = s.readPixel(x, y);
    if (y > 0 && memcmp(row, before, sizeof(row)) == 0) { Serial.println("="); continue; }
    memcpy(before, row, sizeof(row));
    String o;
    for (int x = 0; x < 240;) {
      int n = 1;
      while (x + n < 240 && row[x + n] == row[x]) n++;
      char b[16];
      snprintf(b, sizeof(b), "%x:%x ", n, row[x]);
      o += b;
      x += n;
    }
    Serial.println(o);
  }
  Serial.println("[写し] 終わり");
  s.deleteSprite();
  rxDrawAll();
}

// シリアルの 1行
void rxSerial(String s) {
  s.trim();
  s.toLowerCase();
  if (!s.length()) return;
  int sp = s.indexOf(' ');
  String w = sp > 0 ? s.substring(0, sp) : s, a = sp > 0 ? s.substring(sp + 1) : String("");
  int v = a.toInt();
  if (w == "back" || s == "rx off") rxExit("シリアル");
  else if (w == "key") {               // ボタンの代わり(key next / key menu long)
    bool lg = a.endsWith(" long");
    if (lg) a = a.substring(0, a.length() - 5);
    if (a == "power") { if (lg) rxAskOff("電源ボタン"); else rxHold(); return; }
    for (int i = 0; i < SB_COUNT; i++) if (a == SB_NAMES[i]) { serialBtn[i] = lg ? 2 : 1; Serial.printf("[受信機] ボタン %s%s\n", SB_NAMES[i], lg ? "(長押し)" : ""); return; }
    Serial.println("[受信機] key prev|next|menu|back|play|vol+|vol-|f1|f2|f3|up|down|power [long]");
  }
  else if (w == "eq" && a.length()) rxEqSet(constrain(v, 0, EQ_PRESET_COUNT - 1));
  else if (w == "view" && a.length()) rxSetView(v);
  else if (w == "pitch" && a.length()) rxPitch = constrain(v, PITCH_MIN, PITCH_MAX);
  else if (w == "sleep" && a.length()) { if (v >= 1000) { sleepSet(1); sleepEndAt = millis() + v; } else sleepSet(v); }   // 1000 以上は ミリ秒(試験用)
  else if (w == "vlim" && a.length()) { setVlW = constrain(v, 0, VOL_LIM_COUNT - 1); setDirty = true; saveSettings(); }
  else if (w == "vol" && a.length()) rxSink->set_volume((uint8_t)constrain(v, 0, rxVolLim()));   // step156
  else if (w == "keym" && a.length()) { setKeyM = constrain(v, 0, KEYM_COUNT - 1); Serial.printf("[受信機] 十字キー: %s(試験用。覚えません)\n", KEYM_NAMES[setKeyM]); }
  else if (w == "mono" && a.length()) { rxMono = v != 0; rxPutFlag("mono", rxMono); }
  else if (w == "remote" && a.length()) jackKey(constrain(v, 0, 4));
  else if (w == "hold") rxHold();
  else if (w == "shot") rxShot();
  else if (w == "posadd") { rxPosAdd = v; Serial.printf("[受信機] 位置に足す: %dms(試験用)\n", v); }   // step155
  else if (w == "holdms") { rxSeekSimMs = max(v, 0); Serial.printf("[受信機] key … long で押す時間: %lums\n", (unsigned long)(rxSeekSimMs ? rxSeekSimMs : 3000)); }
  else if (w == "mute") { rxMute = v != 0; Serial.printf("[受信機] イヤホンの音: %s\n", rxMute ? "出さない" : "出す"); }
  else if (w == "tone") {
    rxTone = v != 0;
    rxFake = rxTone && !rxSink->is_connected();
    if (rxFake) {                      // 画面の試験用に、にせの曲の情報(長い名前)
      rxMetaCb(ESP_AVRC_MD_ATTR_TITLE, (const uint8_t*)"とても長い名前の試験の曲 - Long Test Title (Remix)");
      rxMetaCb(ESP_AVRC_MD_ATTR_ARTIST, (const uint8_t*)"試験のアーティスト feat. だれか");
      rxMetaCb(ESP_AVRC_MD_ATTR_ALBUM, (const uint8_t*)"試験のアルバム");
      rxMetaCb(ESP_AVRC_MD_ATTR_TRACK_NUM, (const uint8_t*)"12");
      rxMetaCb(ESP_AVRC_MD_ATTR_NUM_TRACKS, (const uint8_t*)"345");
      rxOnStatus(754000, 83000, 1);
    }
    Serial.printf("[受信機] 試験の音: %s\n", rxTone ? "入(イヤホンには出しません)" : "切");
  }
  else { rxStatus(); rxStatusMore(); }
}

// 受信機モード(戻らない)
void rxRun() {
  rxMode = true;
  Serial.println("[受信機] BT 受信機モードで起きました");
  int vol = RX_VOL_START;
  {                                    // step153: 表示。step154: 音量・モノラル・自動でつなぎ直す
    Preferences p;
    if (p.begin("rx", true)) {
      rxView = p.getUChar("view", 0);
      if (rxView >= RV_COUNT) rxView = RV_TEXT;
      vol = min((int)p.getUChar("vol", RX_VOL_START), (int)RX_VOL_START);
      rxMono = p.getUChar("mono", 0) != 0;
      rxRecon = p.getUChar("ar", 1) != 0;
      p.end();
    }
    if (!vizRing) vizRing = (int16_t*)heap_caps_calloc(VIZ_RING, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  rxEqLoad();                          // step152
  uint8_t* mem = (uint8_t*)heap_caps_malloc(RX_BUF_BYTES + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  static StaticStreamBuffer_t sb;
  if (mem) rxBuf = xStreamBufferCreateStatic(RX_BUF_BYTES, 1, mem, &sb);
  else rxBuf = xStreamBufferCreate(8 * 1024, 1);
  xTaskCreatePinnedToCore(rxOutTask, "rxOut", 4096, NULL, 2, &rxOutHandle, 1);
  rxSink = new RxSink();
  rxSink->set_volume_control(&rxVolCtl);   // step156
  rxSink->set_stream_reader(rxData, false);
  rxSink->set_sample_rate_callback(rxRateCb);
  rxSink->set_avrc_metadata_attribute_mask(ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST | ESP_AVRC_MD_ATTR_ALBUM | ESP_AVRC_MD_ATTR_TRACK_NUM |
                                           ESP_AVRC_MD_ATTR_NUM_TRACKS | ESP_AVRC_MD_ATTR_PLAYING_TIME | ESP_AVRC_MD_ATTR_COVER_ART);
  rxSink->set_avrc_metadata_callback(rxMetaCb);
  rxSink->set_avrc_rn_playstatus_callback(rxStatCb);
  rxSink->set_avrc_rn_play_pos_callback(rxPosCb, 10);
  rxSink->set_avrc_rn_track_change_callback(rxTrackCb);
  rxSink->start(RX_NAME, rxRecon);     // 前につないだスマホへ自動でつなぎ直す
  rxSink->set_volume((uint8_t)min(vol, rxVolLim()));
  Serial.printf("[受信機] 「%s」で待っています。内蔵RAM の空き %lu\n", RX_NAME, (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  lastInputAt = millis();
  batPct = batteryPercent(batMv);
  lcd.setBrightness(blNormal());
  rxDraw(true);
  uint32_t lastSec = 0, lastLog = 0, lastDraw = 0, metaShown = 0, eqRate = 44100;
  bool wasConn = false, wasPlay = false;
  String line;
  for (;;) {
    uint32_t now = millis();
    expanderRead();
    BtnEvent evPrev = btnPrev.poll(), evNext = btnNext.poll(), evMenu = btnMenu.poll(), evBack = btnBack.poll();
    BtnEvent evPlay = btnPlay.poll(), evUpV = btnVolUp.poll(), evDnV = btnVolDown.poll(), evPower = btnPower.poll();
    btnUp.repeatMs = btnDown.repeatMs = (setKeyM == KEYM_STD && !rxMenuOn && pdKey < 0) ? REPEAT_MS : LIST_REPEAT_MS;   // step156: 音楽と同じ速さ
    BtnEvent evUp = btnUp.poll(), evDown = btnDown.poll();
    BtnEvent evF[3];
    for (int k = 0; k < 3; k++) evF[k] = btnF[k].poll();
    if (setBswp) { BtnEvent t2 = evMenu; evMenu = evBack; evBack = t2; }
    BtnEvent* evs[SB_COUNT] = { &evPrev, &evNext, &evMenu, &evBack, &evPlay, &evUpV, &evDnV, &evF[0], &evF[1], &evF[2], &evUp, &evDown };
    bool sim = false;
    for (int i = 0; i < SB_COUNT; i++) {   // step154: シリアルの key
      if (!serialBtn[i]) continue;
      *evs[i] = serialBtn[i] == 2 ? EV_LONG : EV_SHORT;
      serialBtn[i] = 0;
      sim = true;
    }
    bool any = false;
    for (int i = 0; i < SB_COUNT; i++) if (*evs[i] != EV_NONE) any = true;
    if (holdOn && any) {               // step154: ロック中は電源ボタンだけ
      if (lcd.getBrightness() > 0 && !(rxMsgOn && millis() - rxMsgAt < 500)) rxNotice("ロック中(電源ボタンで外す)");
      ledHoldFlash();
      for (int i = 0; i < SB_COUNT; i++) *evs[i] = EV_NONE;
      any = false;
    }
    if (any || evPower != EV_NONE) {
      bool wasOff = lcd.getBrightness() == 0;
      lastInputAt = now;
      blForceOff = false;
      if (wasOff && !sim) for (int i = 0; i < SB_COUNT; i++) *evs[i] = EV_NONE;   // つけるだけ
    }
    if (evPower == EV_LONG) rxAskOff("電源ボタン");
    if (evPower == EV_SHORT) rxHold();
    rxConn = rxSink->is_connected() || rxFake;
    rxFlow = rxAgo(millis(), rxLastData) < 500;

    // step156: ここから下は音楽の loop と同じ順・同じ役目
    for (int k = 0; k < 3; k++) if (evF[k] != EV_NONE) fkPress(k, evF[k] == EV_LONG);
    // 十字の上下を、設定の「十字キー」と今の画面で 前/次・音量・ページ送り に置きかえる
    int pageDir = 0;
    if (setKeyM == KEYM_OLD || pdKey >= 0) {   // 今まで通り・プルダウン: 上 = 前、下 = 次
      if (evUp != EV_NONE) evPrev = evUp;
      if (evDown != EV_NONE) evNext = evDown;
    } else if (!rxMenuOn) {                    // 標準のふだんの画面(絵も): 上下 = 音量
      if (evUp != EV_NONE) evUpV = evUp;
      if (evDown != EV_NONE) evDnV = evDown;
    } else if (rxMenuEdit) {                   // 値を変えている間: 上 = +1、下 = −1
      if (evUp != EV_NONE) evNext = evUp;
      if (evDown != EV_NONE) evPrev = evDown;
    } else {                                   // 標準の一覧: 上下 = 1行、左右 = 1画面
      pageDir = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
      evPrev = evUp;
      evNext = evDown;
    }
    if (pdKey >= 0) {                  // プルダウンが開いている間は、前/次/決定/戻るはプルダウンが使う
      if (evPrev != EV_NONE) pdMove(-1);
      if (evNext != EV_NONE) pdMove(1);
      if (evMenu == EV_SHORT) pdSelect();
      else if (evBack != EV_NONE) closePulldown();
      evPrev = evNext = evMenu = evBack = EV_NONE;
    }
    // 再生・音量はどの画面でも同じ
    if (evPlay == EV_SHORT) rxRemote(JA_PLAY);
    if (evPlay == EV_LONG) rxNotice("受信機は有線だけです");   // 音楽では BT ⇔ 有線
    if (evUpV != EV_NONE) rxVol(1);
    if (evDnV != EV_NONE) rxVol(-1);
    if (rxMenuOn) {
      if (rxMenuEdit) {
        int d = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
        if (d) rxMenuStep(rxMenuCur, d);
      } else {
        if (evPrev != EV_NONE) rxMenuGo((rxMenuCur + RM_COUNT - 1) % RM_COUNT);
        if (evNext != EV_NONE) rxMenuGo((rxMenuCur + 1) % RM_COUNT);
        if (pageDir != 0) rxMenuGo(constrain(rxMenuCur + pageDir * rxRows(), 0, RM_COUNT - 1));   // 端で止まる
      }
      if (evMenu == EV_SHORT) rxMenuSelect(rxMenuCur);
      else if (evMenu == EV_LONG) rxMenuReset(rxMenuCur);
      else if (evBack == EV_SHORT && rxMenuEdit) rxMenuEditSet(false);
      else if (evBack != EV_NONE) rxMenuClose();
    } else {
      if (evNext == EV_SHORT) rxRemote(JA_NEXT);
      if (evPrev == EV_SHORT) rxRemote(JA_PREV);
      uint32_t ms = sim ? (rxSeekSimMs ? rxSeekSimMs : 3000) : 0;   // 前/次の長押しは受信機だけ(音楽では何もしない)
      if (evNext == EV_LONG) rxSeekStart(ESP_AVRC_PT_CMD_FAST_FORWARD, ms);
      if (evPrev == EV_LONG) rxSeekStart(ESP_AVRC_PT_CMD_REWIND, ms);
      if (evMenu == EV_LONG) rxNotice("受信機では使えません");   // 音楽では「プレイリストに追加」
      if (rxView == RV_GOOM) {         // 画面いっぱいの絵: 決定 = 次の模様、戻る = 閉じる、戻るの長押し = 模様を止める
        if (evMenu == EV_SHORT && goomOn) goomNextView();
        if (evBack == EV_SHORT) rxSetView(rxViewBack);
        if (evBack == EV_LONG && goomOn) goomToggleFix();
      } else {
        if (evMenu == EV_SHORT) rxMenuOpenAt(0);
        if (evBack == EV_SHORT) rxExit("戻るボタン");
      }
    }
    rxPdTick();
    rxSeekTick(millis());
    if ((int)rxSink->get_volume() > rxVolLim()) {   // スマホで上げても上限まで
      Serial.printf("[受信機] 音量 %d を上限 %d まで下げます\n", rxSink->get_volume(), rxVolLim());
      rxSink->set_volume((uint8_t)rxVolLim());
    }
    if (rxRate != eqRate) {            // step154: イコライザーの係数を、受けている周波数に合わせる
      eqRate = rxRate;
      int8_t g[eq::BANDS];
      for (int k = 0; k < eq::BANDS; k++) g[k] = eqGain[k];
      eqApply(g);
    }

    while (Serial.available()) {       // シリアル
      char ch = (char)Serial.read();
      if (ch == 13) continue;
      if (ch != 10) { if (line.length() < 40) line += ch; continue; }
      rxSerial(line);
      line = "";
    }

    jackTick();                        // step154: 有線イヤホンのボタン・抜いたら止める
    rxToneTick(millis());
    rxInfoTick(millis());
    rxArtTick(millis());
    rxSleepTick();
    updateLeds();                      // step154: 音楽のときと同じ LED の役目
    rtcTick();

    // 画面の明るさ(設定の時間)
    now = millis();
    uint32_t idle = rxAgo(now, lastInputAt) / 1000;
    uint32_t ds = dimSecNow(), os = offSecNow();
    uint8_t bl = blForceOff || (os > 0 && idle >= os) ? 0 : (ds > 0 && idle >= ds) ? blDim() : blNormal();
    if (lcd.getBrightness() != bl) {
      bool was = lcd.getBrightness() > 0;
      blLevel = bl;
      lcd.setBrightness(bl);
      if (!was && bl > 0) { rxDraw(false); goomOverlayDrawn = false; }
    }
    rxNoticeTick();
    rxVizTick(now);

    if (rxConn != wasConn) {
      wasConn = rxConn;
      Serial.printf("[受信機] %s\n", rxConn ? "スマホがつながりました" : "スマホが切れました");
      rxShufSent = rxRepSent = 0;
      if (!rxConn) {
        portENTER_CRITICAL(&rxMux);
        rxTitle[0] = rxArtist[0] = rxAlbum[0] = rxCaHandle[0] = 0;
        rxTrackN = rxTrackAll = 0;
        rxDurMs = rxPosMs = 0;
        rxPosOk = false;
        rxStat = -1;
        rxMetaVer = rxMetaVer + 1;
        portEXIT_CRITICAL(&rxMux);
        rxCaGot[0] = 0;
        rxArtOk = false;
        rxSeekCmd = 0;
      }
      if (lcd.getBrightness() > 0) rxDraw(false);
    }
    bool play = rxPlaying();
    if (play != wasPlay) { wasPlay = play; metaShown = rxMetaVer - 1; }
    if (now - lastSec >= 1000) {
      lastSec = now;
      rxBattery(now);
      int64_t an = alNext();           // step154: もうすぐアラームなら、音楽に戻って鳴らしてもらう
      if (an > 0 && an - alNow() <= AL_PREP_SEC) { rxStopPhone(); rxExit("アラーム"); }
      uint32_t am = autoOffMin();      // 音が来ないまま(ボタンも押さない)この時間で切る
      uint32_t quiet = min(rxAgo(now, rxLastData), rxAgo(now, lastInputAt));
      if (am > 0 && !alBusy() && quiet >= am * 60000UL) rxOffOrWait("しばらく使わなかった");
    }
    if (lcd.getBrightness() > 0 && (rxMetaVer != metaShown || now - lastDraw >= 250)) {
      metaShown = rxMetaVer;
      lastDraw = now;
      rxDraw(false);
    }
    if (now - lastLog >= 10000) { lastLog = now; rxStatus(); }
    delay(goomOn ? 2 : 10);
  }
}

void setup() {
  // 何より先に電源を入れたままにする(電源ボタンを離しても切れないように)
  pinMode(POWER_HOLD, OUTPUT);
  digitalWrite(POWER_HOLD, HIGH);
  // 眠りから起きたときは、眠る前に固定したバックライトのピンを放す
  // step141: アラーム待ちで自分から起きたときは、また眠るかもしれないので、バックライトはまだ放さない(alWakeCheck の後)
  bool alTimer = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER && alWake > 0;
  gpio_hold_dis((gpio_num_t)POWER_HOLD);     // 上で HIGH にしてから放す
  if (!alTimer) gpio_hold_dis((gpio_num_t)LCD_BL);
  gpio_deep_sleep_hold_dis();
  Serial.begin(115200);
  // step87: delay(500) をやめた(シリアルの準備を待たなくても、USB シリアルの変換チップがあるので落ちない)
  bootMark("setup の始まり(ここまでの時間 = プログラムが動き始めてから setup まで)");
  rwBegin();                                 // step121: 内蔵 RAM の見張り(PSRAM と esp_timer だけ使う)
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0) Serial.println("メニューボタンで起きました");
  // step14: 前回なぜ止まったか(勝手に再起動したときの手がかり)
  {
    esp_reset_reason_t r = esp_reset_reason();
    const char* why = r == ESP_RST_POWERON ? "電源が入った" : r == ESP_RST_SW ? "プログラムが再起動した" :
                      r == ESP_RST_PANIC ? "エラーで止まった(パニック)" : r == ESP_RST_INT_WDT ? "割り込みのウォッチドッグ" :
                      r == ESP_RST_TASK_WDT ? "タスクのウォッチドッグ" : r == ESP_RST_WDT ? "その他のウォッチドッグ" :
                      r == ESP_RST_DEEPSLEEP ? "眠りから起きた" : r == ESP_RST_BROWNOUT ? "電圧が下がった(ブラウンアウト)" :
                      r == ESP_RST_EXT ? "リセットピン" : "その他";
    Serial.printf("リセットの理由: %d(%s)\n", (int)r, why);
  }
  // step15: WROVER-E の PSRAM が使えているか(0 なら、ボードの設定で PSRAM が Disabled になっている)
  Serial.printf("フラッシュ: %luKB  PSRAM: %luKB(空き %luKB)  内蔵RAMの空き: %lu\n",
                (unsigned long)(ESP.getFlashChipSize() / 1024), (unsigned long)(ESP.getPsramSize() / 1024),
                (unsigned long)(ESP.getFreePsram() / 1024), (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  analogSetPinAttenuation(BAT_ADC, ADC_11db);   // 0〜約3.1Vを読む
  analogSetPinAttenuation(JACK_ADC, ADC_11db);  // step149: 有線イヤホンのマイクの線

  pinMode(BTN_MENU, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BTN_MENU), tapIsr, CHANGE);   // step80: BPM の画面で叩いた瞬間を取る(tapArmed のときだけ)
  btnPrev.onExp = btnPlay.onExp = btnNext.onExp = true;
  btnVolUp.onExp = btnVolDown.onExp = btnBack.onExp = true;
  btnUp.onExp = btnDown.onExp = true;  // step138
  for (int k = 0; k < 3; k++) btnF[k].onExp = true;   // step24
  if (!expanderBegin()) Serial.println("MCP23017 が見つかりません(配線・アドレス・RESET を確認)");
  bootMark("ボタン基板(MCP23017)");
  rtcBegin();                          // step135: 時計を読んで ESP32 の時計に入れる(同じ I2C)
  bootMark("時計(RTC)");
  pinMode(POWER_BTN, INPUT);           // 外付けの分圧抵抗(220kΩ)でGNDへ
  if (alTimer) {                       // step141: まだ早ければ、ここでまた眠る(戻らない)
    alWakeCheck();
    gpio_hold_dis((gpio_num_t)LCD_BL);
  }
  alSnoozeAt = alWake;                 // step141: アラーム待ちだった(ボタンで起きたときも、その時刻に鳴らす)
  alWake = 0;
  {                                    // step154: 「もう一度」を待っている間に受信機モードと行き来した
    Preferences p;
    if (p.begin("fw", false)) {
      if (p.isKey("alsn")) {
        int64_t at = p.getLong64("alsn", 0);
        p.remove("alsn");
        if (alSnoozeAt == 0) alSnoozeAt = at;   // 過ぎていれば alNext が使わない
      }
      p.end();
    }
  }
  btnPower.activeHigh = true;
  btnPower.longMs = POWER_OFF_MS;
  if (digitalRead(POWER_BTN) == HIGH) {
    // 電源を入れたときのボタンをまだ押している。離すまでは押したことにしない(長押しで切れないように)
    btnPower.pressed = btnPower.lastRaw = btnPower.longFired = true;
  }

  // 液晶を先に起動して、以降のエラーも画面に出せるようにする
  // RES を 3.3V に直結しているので、ソフトでリセットしてから設定し直す
  // (電源を入れたときは液晶も一緒にリセットされるが、ESP32だけ再起動したときのため)
  lcdApplyH();                         // step136: 240x320 か 240x240 か(init の前に)
  if (!lcd.init()) Serial.println("液晶の初期化に失敗");
  if (esp_reset_reason() != ESP_RST_POWERON) {   // step87: 電源を入れたときは液晶もリセットされているので、やり直さない
    lcd.startWrite();
    lcd.writeCommand(0x01);            // SWRESET
    lcd.endWrite();
    delay(150);
    // バックライトのPWMは1回目の init でピンについている。つけたまま init し直すと
    // 「もうついている」と失敗してバックライトが消えたままになるので、一度外す
    ledcDetach(LCD_BL);
    lcd.init();
  }
  lcd.setBrightness(0);                // 最初の画面を描くまで消しておく
  bootMark(esp_reset_reason() == ESP_RST_POWERON ? "液晶(1回)" : "液晶(リセットして 2回)");
  // step52: Wi-Fi ツールが USB 給電中に電源の長押しで切られたとき、ここで眠る(NVS "fw" の "sleep" = 1)。
  // Wi-Fi ツールで眠ると、起きたときにまた Wi-Fi ツールで起きてしまうため
  {
    Preferences p;
    p.begin("fw", false);
    bool sleepNow = p.getUChar("sleep", 0) != 0;
    if (sleepNow) p.remove("sleep");
    p.end();
    if (sleepNow) {
      Serial.println("Wi-Fi ツールで電源が切られたので、眠ります");
      digitalWrite(POWER_HOLD, LOW);
      goDeepSleep();
    }
  }
  lcd.setRotation(LCD_ROTATION);
  loadSettings();                     // step23: 明るさ・時間。step29: テーマを読んでから描く(前は描いた後に読んでいた)
  drawStaticParts();                   // 下の段(F キーの割り当て)もここで描く
  if (alWoke) blForceOff = true;       // step141: 鳴るまで画面は暗いまま
  blLevel = alWoke ? 0 : blNormal();
  lcd.setBrightness(blLevel);
  bootMark("設定を読み、最初の画面を描いて明るくした");
  batMv = readBatteryMv();
  Serial.printf("電池: %lumV\n", (unsigned long)batMv);
  if (USB_SENSE) {                     // step134: 先に USB を見ておく(SD の初期化・画面の時間が使う)
    analogSetPinAttenuation(USB_ADC, ADC_11db);
    readUsb();                         // あれば「USB: つながった」と出る
    if (!usbOn) Serial.printf("USB: なし(VBUS %lumV)\n", (unsigned long)usbMv);
  }
  if (rxTakeRequest()) rxRun();        // step151: BT 受信機モード(戻らない。SD・BT・読み込みタスクより前)

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (sdfTakeRequest()) {              // step62: 設定から頼まれた。やめたら普段どおり起動する
    sdfRun(true);
    drawStaticParts();
  }
  if (rstTakeRequest()) {              // step144: 最初の状態に戻す。やめたら普段どおり起動する
    rstRun();
    drawStaticParts();
  }
  {
    Preferences p;                     // step115: SD の速さ(シリアル sdhz で変える)
    p.begin("fw", true);
    uint8_t m = p.getUChar("sdmhz2", 20);  // step164: 勝手に覚えた 10 を見ないよう、キーを変えた。12-12 ユーザー「20MHz で確定」(試験で使った "sdhz" は見ない)
    p.end();
    bool ok = false;
    for (uint8_t c : SD_HZ_CHOICES) if (c == m) ok = true;
    sdHzMhz = ok ? m : 10;
  }
  bool sdOk = SD.begin(SD_CS, SPI, (uint32_t)sdHzMhz * 1000000UL, "/sd", SD_MAX_FILES);
  if (!sdOk && sdHzMhz != 10) {        // 速くして読めなければ、今回だけ 10MHz。step164: 覚えない(カードを抜いて起動しただけで、ずっと 10MHz になっていた)
    Serial.printf("SD: %uMHz で始められないので、今回は 10MHz で試します\n", sdHzMhz);
    SD.end();
    sdHzMhz = 10;
    sdOk = SD.begin(SD_CS, SPI, SD_SPI_HZ, "/sd", SD_MAX_FILES);
  }
  if (sdOk) Serial.printf("SD の速さ: %uMHz\n", sdHzMhz);
  if (!sdOk) {
    sdfBootFail();                     // step62: カードが無い / 読めない形式 / 読み取りの失敗を分ける
  }
  Serial.println("SD OK");
  bootMark("電池・SD");

  // step50: プログラムの場所と、前に起きたときとソフトが変わったか(NVS "fw" の "swv")
  fwPrintInfo();
  {
    Preferences p;
    if (p.begin("fw", false)) {
      String old = p.getString("swv", "");
      if (old != SW_VERSION) {
        p.putString("swv", SW_VERSION);
        fwChanged = true;
        Serial.printf("[更新] ソフトが変わりました: %s → %s\n", old.length() ? old.c_str() : "(記録なし)", SW_VERSION);
      }
      p.end();
    }
  }

  // 前に電源を切ったときの続きから。保存が無ければルートの曲を再生する
  queueLock = xSemaphoreCreateMutex();
  if (!loadResume()) {
    const char* rootDirs[] = { "/" };
    if (collectEntries(rootDirs, 1, 1 << K_AUDIO, false, queue)) {
      Serial.println("ルートの曲が多すぎるので、一部だけ読みました");
    }
    queueBase = "/";
    srcKind = SRC_FOLDER;
    srcPath = "/";
    buildOrder(-1);
  }
  // step88: 曲の名前は最初の 5曲だけ出す(115200bps のシリアルは 1文字 約0.09ms。67曲で 約0.5秒止まっていた)
  const size_t LIST_PRINT = 5;
  for (size_t i = 0; i < order.size() && i < LIST_PRINT; i++) {
    Serial.printf("  %u: %s\n", (unsigned)(i + 1), queue.name(order[i]));
  }
  if (order.size() > LIST_PRINT) Serial.printf("  …ほか %u 曲\n", (unsigned)(order.size() - LIST_PRINT));
  Serial.printf("曲数: %u(ルート)\n", (unsigned)order.size());
  bootMark("プログラムの場所・続きから(曲の一覧)");

  if (!i2sOpen()) {
    fatal("I2S(PCM5102)の初期化に失敗");
  }
  dacOn = true;                        // step41: 有線で鳴らさなければ i2sTask がすぐ止める
  Serial.println("I2S OK");

  mp3.setDataCallback(mp3DataCallback);
  mp3.setMaxPCMSize(MP3_SAMPLES_PER_FRAME * 2 * sizeof(short) + 16);   // ステレオ1フレーム分(+余裕)

  // step18: バッファの中身は PSRAM に置く(xStreamBufferCreate だと内蔵 RAM になる)。無ければ内蔵 RAM に 16KB
  {
    static StaticStreamBuffer_t sbStruct;
    uint8_t* sbMem = (uint8_t*)heap_caps_malloc(XF_BUF_BYTES + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);   // step75: 大きく取る
    if (sbMem) {
      audioBuf = xStreamBufferCreateStatic(XF_BUF_BYTES, 1, sbMem, &sbStruct);
      audioBufBytes = STREAM_BUF_BYTES;  // ふだんためる量(画面などの「半分」「1/4」はこれを基準にする)
      audioBufCap = XF_BUF_BYTES;
    } else {
      audioBufBytes = 16 * 1024;
      audioBuf = xStreamBufferCreate(audioBufBytes, 1);
      audioBufCap = audioBufBytes;       // クロスフェードはしない
    }
    fillLimit = audioBufBytes;
    Serial.printf("音のバッファ: %uKB(%s、クロスフェードの前だけ %uKB まで)\n", (unsigned)(audioBufBytes / 1024), sbMem ? "PSRAM" : "内蔵RAM",
                  (unsigned)(audioBufCap / 1024));
  }
  // step22: コア1(読み込みタスク・loop)を空けるため、コア0 に移した(イコライザーもここでかける)
  xTaskCreatePinnedToCore(i2sTask, "i2sOut", 3072, NULL, 2, &i2sHandle, 0);  // 途切れないよう優先度を上げる
  bootMark("I2S・音のバッファ");

  // BTは読み込みタスク(MP3デコーダのメモリ確保)より先に起動する。
  // 後にするとBTの初期化でメモリが足りず、bta_sys_init の中で落ちて再起動を繰り返す
  a2dp_source.set_data_callback_in_frames(get_data_frames);
  // イヤホンのボタンを受け取る準備。start() より前に登録しないと受け取れない
  avrcQueue = xQueueCreate(8, sizeof(uint8_t));
  a2dp_source.set_avrc_passthru_command_callback(avrcCallback);
  a2dp_source.set_volume_control(&btVolume);
  a2dp_source.setLocalVolume(volume);  // set_volume() はライブラリ用に無効にしてあるので、こちらを使う
  // step13: どの機器につなぐかは btFoundCallback で決める(覚えている機器、まだ無ければ BT_DEVICE_NAME)
  btLogBegin();                        // step168
  btLogf("起動 %s", SW_VERSION);
  loadBtDevices();
  a2dp_source.set_ssid_callback(btFoundCallback);
  a2dp_source.set_local_name(BT_LOCAL_NAME);   // step23: 情報の画面に出す名前と同じにしておく(今までと同じ名前)
  a2dp_source.start();                // 有線のときもBTは接続したままにして、すぐ戻れるようにする
  Serial.printf("BT起動後の空きメモリ: %lu (最大ブロック %lu)\n",
                (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  bootMark("BT");

  // MP3デコーダはここで1回だけ用意する。libhelixはメモリ確保に失敗すると止まってしまうので、先に空きを確かめる
  if (ESP.getFreeHeap() < MP3_HEAP_NEEDED) {
    fatal("メモリ不足でMP3デコーダを用意できません");
  }
  if (!mp3.begin()) {
    fatal("MP3デコーダの準備に失敗");
  }
  mp3.moveMem(true, MP3_INT_KEEP_BOOT);   // step105
  Serial.printf("MP3デコーダの作業用: 内蔵RAM に %lu / %lu バイト\n", (unsigned long)mp3.memInternal(), (unsigned long)mm::totalBytes());
  Serial.printf("MP3デコーダ準備後の空きメモリ: %lu (最大ブロック %lu)\n",
                (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
  bootMark("MP3 デコーダ");

  // step16: 48kHz → 44.1kHz の変換を用意する(メモリは PSRAM に約19KB。係数の計算にかかった時間もシリアルに出す)
  {
    uint32_t t0 = millis();
    rsOut = (int16_t*)heap_caps_malloc(rs48::MAX_IN * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!rsOut) rsOut = (int16_t*)malloc(rs48::MAX_IN * 4);
    rsReady = rsOut != nullptr;          // step102: 表と作業用は 48kHz の曲のときだけ取る(dspMemUpdate)
    Serial.printf("48kHz の変換: %s(%lums)\n", rsReady ? "使うときに用意します" : "メモリが足りず使えません",
                  (unsigned long)(millis() - t0));
  }

  // step42: MP3 の終わりの詰め物を取っておく所(PSRAM に 16KB)。取れなければ、終わりは落とさない(頭は落とす)
  {
    int16_t* m = (int16_t*)heap_caps_malloc(mt::workBytes(), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    mt::attach(m);
    if (!m) Serial.println("MP3 の終わりを取っておくメモリが取れません(終わりの詰め物は落としません)");
  }

  // step17: 速さを変える所を用意する(メモリは PSRAM に約37KB)。用意できなければ 1.0倍のまま
  {
    tsOut = (int16_t*)heap_caps_malloc(ts::OUT_FRAMES * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!tsOut) tsOut = (int16_t*)malloc(ts::OUT_FRAMES * 4);
    tsReady = tsOut != nullptr;          // step102: 作業用は速さ・高さを変えるときだけ取る
    if (!tsReady) playSpeed = 100;
    Serial.printf("速さの変更: %s(今は %s倍)\n", tsReady ? "使うときに用意します" : "メモリが足りず使えません",
                  speedText(playSpeed).c_str());
  }

  // step19: 高さを変える所を用意する(表は内蔵 RAM に約13KB、出力は PSRAM に約7KB)。用意できなければ 0 のまま
  {
    uint32_t t0 = millis();
    vrOut = (int16_t*)heap_caps_malloc(vr::MAX_OUT * 4, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!vrOut) vrOut = (int16_t*)malloc(vr::MAX_OUT * 4);
    pitchReady = tsReady && vrOut != nullptr;   // step102: 表は高さを変えるときだけ取る
    if (!pitchReady) pitchSemi = 0;
    Serial.printf("高さの変更: %s(今は %s、%lums)\n", pitchReady ? "使うときに用意します" : "メモリが足りず使えません",
                  pitchText(pitchSemi).c_str(), (unsigned long)(millis() - t0));
  }
  bootMark("48kHz の変換・速さ・高さ");

  // 読み込みタスク(MP3のデコードもここ)。実測の使用量は約2.2KBなので5KBにしている
  bmLoad();                            // step56: 読み込みタスクより先に
  ldLoad();                            // step95
  xTaskCreatePinnedToCore(readerTask, "audioReader", READER_STACK, NULL, 1, &readerHandle, 1);   // step56: SD に書くので 5120 → 6144。step95: 測った値を書くので 7168
  // step96: 充電中にまとめて測る。loop と同じ優先度(0 だと idle タスクと半分ずつになり 1.3倍の速さしか出なかった。runner 0153)
  // step102: lsTask はここでは作らない(loop の lsStartIfNeeded が、測れる時だけ作る)
  lastInputAt = millis();
  // step40: 出す音の記録(スペクトラム・波形・画面いっぱいの絵)は PSRAM に
  vizRing = (int16_t*)heap_caps_calloc(VIZ_RING, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!vizRing) Serial.println("視覚化の記録用のメモリが取れません(視覚化は出ません)");
  serialHelp();                        // step36: シリアルから使えるコマンドを出しておく
  if (fwChanged) {                     // step50: 更新した後(USB で書き込んだときも)
    showToast("ソフトが変わりました");
    drawStaticParts();
    playerDirty = true;
  }
  bootMark("setup の終わり(しおり・読み込みタスク)");
}

void loop() {
  static uint32_t lastLog = 0;
  bootMark("loop の始まり");           // step87: 最初の 1回だけ出る
  stkWatchLoop();                      // step114: 前の回で loop のスタックが減っていたら、何をしていたかを出す
  rateTestPoll();                      // step115

  // ---- ボタン ----
  expanderRead();                      // MCP23017 のボタンをまとめて読む
  BtnEvent evPrev = btnPrev.poll();
  BtnEvent evNext = btnNext.poll();
  BtnEvent evMenu = btnMenu.poll();
  BtnEvent evBack = btnBack.poll();
  BtnEvent evPlay = btnPlay.poll();
  BtnEvent evVolUp   = btnVolUp.poll();
  BtnEvent evVolDown = btnVolDown.poll();
  BtnEvent evPower = btnPower.poll();
  // step138: 十字の上下。標準の再生画面では音量なので、押し続けたときは音量ボタンと同じ速さにする
  btnUp.repeatMs = btnDown.repeatMs = (setKeyM == KEYM_STD && screen == SCR_PLAYER && pdKey < 0) ? REPEAT_MS : LIST_REPEAT_MS;
  BtnEvent evUp   = btnUp.poll();
  BtnEvent evDown = btnDown.poll();
  // step138: 戻る・メニューの入れ替え。ここから下の evMenu・evBack は役目(決定・戻る)
  if (setBswp) { BtnEvent t = evMenu; evMenu = evBack; evBack = t; }
  BtnEvent evF[3];                     // step24: ファンクションキー
  bool anyF = false;
  for (int k = 0; k < 3; k++) { evF[k] = btnF[k].poll(); if (evF[k]) anyF = true; }
  // step141: 鳴っている間は、戻る = もう一度、ほかのボタン = 止める(ロック中・画面が消えていても)
  if (alRing && (evPrev || evNext || evMenu || evBack || evPlay || evVolUp || evVolDown || evUp || evDown || evPower || anyF)) {
    alStop(evBack != EV_NONE);
    evPrev = evNext = evMenu = evBack = evPlay = evVolUp = evVolDown = evUp = evDown = evPower = EV_NONE;
    for (int k = 0; k < 3; k++) evF[k] = EV_NONE;
    anyF = false;
  }
  if (evPower == EV_LONG) alAskOff("電源ボタン");   // step141: アラームがオンなら聞く
  // step48: ロック中は電源ボタン以外を捨てる。画面がついていれば「ロック中」と出す(消えていれば、つけもしない)
  if (holdOn && !prOpen && (evPrev || evNext || evMenu || evBack || evPlay || evVolUp || evVolDown || evUp || evDown || anyF)) {
    if (blLevel != 0) holdNotice();
    ledHoldFlash();                    // step140
    evPrev = evNext = evMenu = evBack = evPlay = evVolUp = evVolDown = evUp = evDown = EV_NONE;
    for (int k = 0; k < 3; k++) evF[k] = EV_NONE;
    anyF = false;
  }
  if (evPrev || evNext || evMenu || evBack || evPlay || evVolUp || evVolDown || evUp || evDown || evPower || anyF) {
    bool wasOff = blLevel == 0;
    lastInputAt = millis();
    blForceOff = false;                // step24: 「画面を消す」で消していても、押したらつける
    updateBacklight();
    if (wasOff) {
      // 画面が消えていたときは、画面をつけるだけにする(見えないまま操作しないように)
      evPrev = evNext = evMenu = evBack = evPlay = evVolUp = evVolDown = evUp = evDown = EV_NONE;
      for (int k = 0; k < 3; k++) evF[k] = EV_NONE;
    }
  }
  if (evPower == EV_SHORT && !prOpen) holdToggle();   // step48: 電源ボタンの短押しでロックをかける・外す(画面が消えていても)
  // step37: 覚えている機器へつなぎに行ったら、シリアルに出す
  {
    static uint32_t shownPage = 0;
    uint32_t pc = a2dp_source.pageCount;
    if (pc != shownPage) {
      shownPage = pc;
      int i = a2dp_source.pageIdx;
      String name;
      portENTER_CRITICAL(&btMux);
      bool ok = i >= 0 && i < btSavedCount;
      BtDev d;
      if (ok) d = btSaved[i];
      portEXIT_CRITICAL(&btMux);
      Serial.printf("BT: 覚えている機器へつなぎに行きます: %s(%lu回目)\n", ok ? btLabel(d).c_str() : "?", (unsigned long)pc);
    }
  }
  prTick();                            // step168: BT の番号の画面
  // step36: シリアルから押したボタン。画面が消えていても、そのまま操作にする(画面もつける)
  serialPoll();
  {
    BtnEvent* evs[SB_COUNT] = { &evPrev, &evNext, &evMenu, &evBack, &evPlay, &evVolUp, &evVolDown, &evF[0], &evF[1], &evF[2], &evUp, &evDown };
    bool any = false;
    for (int i = 0; i < SB_COUNT; i++) {
      if (serialBtn[i] == 0) continue;
      if (alRing) { serialBtn[i] = 0; alStop(i == 3); continue; }   // step141(3 = back)
      if (!holdOn || prOpen) *evs[i] = serialBtn[i] == 2 ? EV_LONG : EV_SHORT;   // step48: ロック中は本体のボタンと同じく効かない
      serialBtn[i] = 0;
      any = true;
    }
    if (any && holdOn && !prOpen) {
      Serial.println("[シリアル] ロック中なので効きません(hold で外す)");
      if (blLevel != 0) holdNotice();
      ledHoldFlash();                  // step140
    } else if (any) {
      lastInputAt = millis();
      blForceOff = false;
      updateBacklight();
    }
  }
  if (prOpen) {                        // step168: 番号の画面が出ている間は、全部そちらで使う
    int k = evUp ? 1 : evDown ? 2 : evPrev ? 3 : evNext ? 4 : evMenu == EV_SHORT ? 5 : evBack == EV_SHORT ? 6 : evF[0] ? 7 : evF[2] ? 8 : 0;
    evPrev = evNext = evMenu = evBack = evPlay = evVolUp = evVolDown = evUp = evDown = EV_NONE;
    for (int j = 0; j < 3; j++) evF[j] = EV_NONE;
    if (k) prKey(k);
  }
  // step24: ファンクションキー。プルダウンが開いている間は、前/次/決定/戻るはプルダウンが使う
  for (int k = 0; k < 3; k++) {
    if (evF[k] == EV_NONE) continue;
    if (bpmToolOn && screen == SCR_LIST && listKind == L_BPM) bpmFkey(k, evF[k] == EV_LONG);   // step81: BPM の画面では BPM 専用
    else if (screen == SCR_LIST && listKind == L_FIND) { if (evF[k] == EV_SHORT) findJump(k); }   // step161: 探す画面では、字の種類へ飛ぶ
    else fkPress(k, evF[k] == EV_LONG);
  }
  // step138: 十字の上下を、プリセットと今の画面で 前/次・音量・ページ送り に置きかえる
  int pageDir = 0;                     // 標準の一覧: 左右 = 1画面
  {
    bool valueEdit = (listKind == L_BPM && bpmEditing) || (listKind == L_EQ && eqEditing) || (listKind == L_FKEYS && fkEditing) ||
                     (listKind == L_PDITEMS && pdItemEditing) || (listKind == L_SETTINGS && setEditing);
    if (screen == SCR_LIST && listKind == L_FIND && pdKey < 0) {   // step161: 字のマスは、操作の設定によらず 4方向
      int dx = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0), dy = (evDown != EV_NONE ? 1 : 0) - (evUp != EV_NONE ? 1 : 0);
      const Button* hb = btnDown.pressed ? &btnDown : btnUp.pressed ? &btnUp : nullptr;
      bool fast = hb && (evUp == EV_LONG || evDown == EV_LONG) && millis() - hb->changedAt >= LIST_FAST_MS;
      if (dx || dy) findMove(dx, fast ? dy * 4 : dy);
      evPrev = evNext = evUp = evDown = EV_NONE;
    } else if (screen == SCR_LIST && listKind == L_LISTEN && pdKey < 0) {   // step173: 左右 = 画面、上下 = 前・次の週や月
      stKeys((evNext == EV_SHORT ? 1 : 0) - (evPrev == EV_SHORT ? 1 : 0), (evUp != EV_NONE ? 1 : 0) - (evDown != EV_NONE ? 1 : 0),
             evMenu == EV_SHORT, evMenu == EV_LONG, evBack == EV_SHORT);
      evPrev = evNext = evUp = evDown = evMenu = EV_NONE;
      if (stEatBack) evBack = EV_NONE;
    } else if (screen == SCR_LIST && listKind == L_JACKET && pdKey < 0) {   // step163: 絵のマスも 4方向
      int dx = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0), dy = (evDown != EV_NONE ? 1 : 0) - (evUp != EV_NONE ? 1 : 0);
      const Button* hb = btnDown.pressed ? &btnDown : btnUp.pressed ? &btnUp : nullptr;
      bool fast = hb && (evUp == EV_LONG || evDown == EV_LONG) && millis() - hb->changedAt >= LIST_FAST_MS;
      if (dx || dy) jktMove(dx, fast ? dy * jktRows() : dy);
      evPrev = evNext = evUp = evDown = EV_NONE;
    } else if (setKeyM == KEYM_OLD || pdKey >= 0) {   // 今まで通り・プルダウン: 上 = 前、下 = 次
      if (evUp != EV_NONE) evPrev = evUp;
      if (evDown != EV_NONE) evNext = evDown;
    } else if (screen == SCR_PLAYER) {         // 標準の再生画面(絵も): 上下 = 音量
      if (evUp != EV_NONE) evVolUp = evUp;
      if (evDown != EV_NONE) evVolDown = evDown;
    } else if (valueEdit) {                    // 値を変えている間: 上 = +1、下 = −1(左右は今まで通り)
      if (evUp != EV_NONE) evNext = evUp;
      if (evDown != EV_NONE) evPrev = evDown;
    } else {                                   // 標準の一覧: 上下 = 1行、左右 = 1画面
      pageDir = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
      evPrev = evUp;
      evNext = evDown;
    }
  }
  // 押し続けている矢印(一覧の速さ・BPM の値の大きな動きに使う)
  auto heldArrow = []() -> const Button* {
    return btnDown.pressed ? &btnDown : btnUp.pressed ? &btnUp : btnNext.pressed ? &btnNext : btnPrev.pressed ? &btnPrev : nullptr;
  };
  if (pdKey >= 0) {
    if (evPrev != EV_NONE) pdMove(-1);
    if (evNext != EV_NONE) pdMove(1);
    if (evMenu == EV_SHORT) pdSelect();
    else if (evBack != EV_NONE) closePulldown();
    evPrev = evNext = evMenu = evBack = EV_NONE;
  }
  // 再生・音量はどの画面でも同じ。音量は押し続けると続けて変わる
  if (evPlay == EV_SHORT) paused = !paused;
  if (evPlay == EV_LONG) {
    outWant = -1;                      // step25: 再生ボタンで頼んだときは、ファンクションキーの頼みを忘れる
    modeReq = (outputMode == OUT_BT) ? OUT_WIRED : OUT_BT;
  }
  if (evVolUp != EV_NONE)   setVolume(volume + VOL_STEP);
  if (evVolDown != EV_NONE) setVolume(volume - VOL_STEP);
  enforceVolLimit();                   // step48: 出力先を変えた・上限を下げた・続きから始めた、で上限を超えていたら下げる
  bpmToolLoop();                       // step80: BPM の画面(出た・曲が変わった・叩いた)
  // step80: 叩く行の決定は割り込みが取ったので、ここでは使わない。step138: 入れ替えなら GPIO32 は「戻る」の役目
  if (tapArmed) { if (setBswp) evBack = EV_NONE; else evMenu = EV_NONE; }
  casTick(screen == SCR_PLAYER && evPrev == EV_LONG, screen == SCR_PLAYER && evNext == EV_LONG);   // step166
  if (screen == SCR_PLAYER && goomOn) {  // step34: 画面いっぱいの絵。前/次は曲、決定はゆがめ方、戻るで閉じる
    if (evPrev == EV_SHORT) goPrev();
    if (evNext == EV_SHORT) goNext();
    if (evMenu == EV_SHORT) {
      goomNextView();                  // step60: ゆがめ方 → 譜面
    } else if (evMenu == EV_LONG) {
      addNowPlaying();
    } else if (evBack == EV_SHORT) {
      goomClose(true);
    } else if (evBack == EV_LONG) {
      goomToggleFix();                 // step118: 模様を止める / また動かす
    }
  } else if (screen == SCR_PLAYER) {
    if (evPrev == EV_SHORT) goPrev();
    if (evNext == EV_SHORT) goNext();
    if (evMenu == EV_SHORT) {
      openList(L_MENU, 0, nullptr);
    } else if (evMenu == EV_LONG) {
      addNowPlaying();
    } else if (evBack == EV_SHORT) {
      listFromPlayer = true;
      openList(L_QUEUE, curPos, nullptr);
    }
  } else {
    if (listKind == L_BPM && bpmEditing) {
      // step80: 値を変える(押し続けると 1.5秒・3秒で大きく)
      int d = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
      if (listCursor == BR_HALF && (evPrev == EV_LONG || evNext == EV_LONG)) d = 0;   // 半分・倍は 1回ずつ
      if (d != 0) {
        int lv = 0;
        const Button* hb = heldArrow();   // step138: 上下も
        if (hb && (evPrev == EV_LONG || evNext == EV_LONG)) {
          uint32_t held = millis() - hb->changedAt;
          lv = held >= 3000 ? 2 : held >= 1500 ? 1 : 0;
        }
        bpmStep(listCursor, d, lv);
      }
    } else if (listKind == L_EQ && eqEditing) {
      // step21: バンドの値を変える(前 = -1dB、次 = +1dB。押し続けると続けて変わる)
      int d = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
      if (d != 0) {
        eqStep(listCursor - 1, d);
        drawListRow(listCursor);
        drawListRow(EQ_ROW_PRESET);
      }
    } else if (listKind == L_FKEYS && fkEditing) {
      // step24: 割り当てを変える(端まで行ったら反対側へ)
      int d = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
      if (d != 0) {
        fkAssign[listCursor] = (fkAssign[listCursor] + d + FK_CHOICES) % FK_CHOICES;
        setDirty = true;
        drawListRow(listCursor);
      }
    } else if (listKind == L_PDITEMS && pdItemEditing) {
      // step27: 枠の操作を変える(なし → シャッフル → … → 最後の次はなし)
      int d = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
      if (d != 0) {
        uint8_t& v = pdItems[pdEditGroup][listCursor];
        v = (v + d + FA_COUNT) % FA_COUNT;
        setDirty = true;
        drawListRow(listCursor);
      }
    } else if (listKind == L_SETTINGS && setEditing) {
      // step23: 設定の値を変える(前 = 1つ前、次 = 1つ後。押し続けると続けて変わる)
      int d = (evNext != EV_NONE ? 1 : 0) - (evPrev != EV_NONE ? 1 : 0);
      if (d != 0) {
        int id = setRowId(listCursor);   // step89: 行 → SET_xxx
        if (id >= SE_CLK) clkStep(id - SE_CLK, d);   // step150: 時計の値
        else setStep(id, d);
        drawListRow(listCursor);
      }
    } else {
      // step49: 押し続けた時間で、1回に動く行を増やす(数千行の一覧でも端まで行けるように)。
      //   1画面を描き直すのに 約0.3秒かかり、1秒に 3回くらいしか動けないので、回数ではなく時間で決める
      //   〜LIST_FAST_MS: 1行 / 〜LIST_FASTER_MS: LIST_FAST_STEP 行 / それより後: LIST_FASTER_STEP 行
      //   (11-18 ユーザーが決めた: 3秒までは 1行、3秒から 4行、6秒から 9行。1.5秒から速くなるのは普段使いで不便)
      int step = 1;
      const Button* hb = heldArrow();     // step138: 上下も
      if (hb && (evPrev == EV_LONG || evNext == EV_LONG)) {
        uint32_t held = millis() - hb->changedAt;
        if (held >= LIST_FASTER_MS) step = LIST_FASTER_STEP;
        else if (held >= LIST_FAST_MS) step = LIST_FAST_STEP;
      }
      if (evPrev != EV_NONE) { if (step > 1) listPage(-1, step); else listMove(-1); }
      if (evNext != EV_NONE) { if (step > 1) listPage(1, step); else listMove(1); }
      if (pageDir != 0) listPage(pageDir, ROWS);   // step138: 標準の左右 = 1画面(端で止まる)
    }
    if (evMenu == EV_SHORT) { animCapture(1); listSelect(); }        // step129: 入る一覧は右から
    else if (evMenu == EV_LONG) listLongSelect();
    else if (evBack == EV_SHORT) { animCapture(-1); listBack(); }    // step129: 戻る一覧は左から
    else if (evBack == EV_LONG) enterPlayer();
    animOldOk = false;                 // step129: 一覧を開かなかったら、描いておいた前の行は使わない
  }

  // ---- イヤホンのボタン ----
  uint8_t key;
  while (xQueueReceive(avrcQueue, &key, 0) == pdTRUE) {
    lastInputAt = millis();            // イヤホンで操作したときも、画面をつけて自動で切るまでの時間を数え直す
    handleAvrc(key);
  }
  jackTick();                          // step149: 有線イヤホンのボタン・抜き差し
  updateBtDevices();                   // つながった機器を覚える(updateBtVolume より前に)
  updateBtVolume();
  bootMark("ボタン・BT の機器と音量");

  // ---- 電池・電源 ----
  updateBattery();
  bootMark("電池(電池の記録のファイルを作る)");
  updateBacklight();
  if (!prOpen) chgNotice();            // step139。step168: 番号の画面の間は後で
  updateAutoOff();
  lsStartIfNeeded();                   // step102: まとめて測るタスクは、測れる時だけ作る
  updateSleep();                       // step26
  updateTags();                        // step45: 曲が変わったらタグを読み直す
  favUpdate();                         // step158: 今の曲がお気に入りか
  nxTick();                            // step170: 鳴らし終えた割り込みを外す
  histTick();                          // step160: 聞いた曲を数える
  stTick();                            // step173: 聴いた時間を数える
  bootMark("タグ");
  alBatFlushCheck();                   // step143: アラーム待ちの間の電池の記録を SD へ
  catAutoCheck(false);                 // step130: Wi-Fi ツールでタグを変えた曲があれば、目録を直し始める
  catBuildStep();                      // step46: 目録を作っている途中なら、少し進める
  updateLyrics();                      // step32: 曲が変わったら歌詞を読み直す
  jktTick();                           // step163: ジャケットの絵を 1枚ずつ作る
  updateArt();                         // step58: アルバムアートを出しているとき、曲が変わったら読む
  updateLeds();
  rtcTick();                           // step135: 10分ごとに RTC から時計を合わせ直す
  alTick();                            // step141
  bootMark("目録・歌詞・アート・LED");

  // ---- 表示 ----
  // step24: プルダウンが開いている間は、下の画面を描かない(閉じたときに全部描き直す)
  if (alRing) alDraw(false);           // step141
  else if (prOpen) prDraw(false);      // step168
  else if (pdKey < 0) {
    if (screen == SCR_PLAYER) updatePlayerScreen();
    else { animTick(); updateListScreen(); }   // step128: 一覧の動きを 1枚進める
  } else animActive = false;           // step128: プルダウンの下では動かさない(閉じたら一覧を全部描き直す)
  if (bootMarking) {                   // step87: 最初の 1回の終わり。ここからは出さない
    bootMark("再生の画面を描いた(loop の最初の 1回が終わり)");
    bootMarking = false;
  }
  if (screen != SCR_PLAYER || pdKey >= 0) vizTap = false;   // step33: 出していない間は音を写さない
  {                                    // step56: 「しおりから 12:34」
    uint32_t bs = bmNoticeSec;
    if (bs != UINT32_MAX) {
      bmNoticeSec = UINT32_MAX;
      char t[32];
      if (bs >= 3600) snprintf(t, sizeof(t), "しおりから %lu:%02lu:%02lu", (unsigned long)(bs / 3600), (unsigned long)(bs / 60 % 60), (unsigned long)(bs % 60));
      else snprintf(t, sizeof(t), "しおりから %lu:%02lu", (unsigned long)(bs / 60), (unsigned long)(bs % 60));
      if (pdKey < 0) fkNotice(t);
    }
  }
  updateFkNotice();
  btStreamUpdate();                    // step92: 一時停止中などは BT の音の流れを止める
  btRestUpdate();                      // step146: 有線のときは探すのを休む
  btLogTick(false);                    // step168
  // step25: プルダウンが開いている間、出ている値が変わったら描き直す(出力の切り替えが終わったときなど)
  {
    static uint32_t lastSig = 0;
    static int lastPdKey = -1;
    if (pdKey >= 0) {
      uint32_t sig = pdSignature();
      if (pdKey != lastPdKey) lastSig = sig;   // 開いたときに描いてある
      else if (sig != lastSig) {
        lastSig = sig;
        pdRedrawRows();                // step91: 入らなければ広げる
      }
    }
    lastPdKey = pdKey;
  }

  if (millis() - lastLog > 2000) {
    lastLog = millis();
    size_t filled = xStreamBufferBytesAvailable(audioBuf);   // step75: バッファの本当の大きさは audioBufBytes より大きい
    // step18: 読み込みタスクが2秒の間に何に時間を使ったか(%)。待ち = バッファがいっぱいで待っていた時間
    //   待ちが 0% 近くでバッファが減るなら、計算か SD が追いついていない。どれが大きいかで原因が分かる
    {
      static uint32_t pSd = 0, pMp3 = 0, pRs = 0, pTs = 0, pEq = 0, pWait = 0, pLd = 0, pPush = 0, pAt = 0;
      uint32_t now = millis();
      uint32_t span = now - pAt;
      uint32_t sd = tmSd, m3 = tmMp3, rs = tmRs, tsu = tmTs, eqt = tmEq, w = tmWait, ldu = tmLd, pu = tmPush;
      if (pAt && span) {
        float k = 0.1f / span;           // µs → %
        float rest = 100.0f - ((sd - pSd) + (m3 - pMp3) + (rs - pRs) + (tsu - pTs) + (w - pWait) + (ldu - pLd) + (pu - pPush)) * k;
        // step103: 大きさ(測る)・積む・そのほか(どれにも入らない時間。ほかのタスクに取られた分も入る)
        Serial.printf("読込タスク: SD=%.0f%% MP3=%.0f%% 48k変換=%.0f%% 速さ=%.0f%% 大きさ=%.0f%% 積む=%.0f%% 待ち=%.0f%% そのほか=%.0f%%  出力側EQ=%.0f%%  ",
                      (sd - pSd) * k, (m3 - pMp3) * k, (rs - pRs) * k, (tsu - pTs) * k, (ldu - pLd) * k, (pu - pPush) * k,
                      (w - pWait) * k, rest, (eqt - pEq) * k);
      }
      pSd = sd; pMp3 = m3; pRs = rs; pTs = tsu; pEq = eqt; pWait = w; pLd = ldu; pPush = pu; pAt = now;
    }
    if (cpuLog) cpuReport();             // step103
    // 空きメモリと読み込みタスクのスタック残り(小さくなりすぎたらスタックを増やす)も出す
    Serial.printf("電池=%lumV(%d%%)  ", (unsigned long)batMv, batPct);
    // step14: 検索しているか・BT が1秒間に読んだフレーム数(44100 前後なら、こちらは足りている)
    static uint32_t lastReadFrames = 0;
    static uint32_t lastReadAt = 0;
    uint32_t rf = btReadFrames;
    uint32_t dt = lastLog - lastReadAt;
    uint32_t perSec = (lastReadAt && dt) ? (uint32_t)((uint64_t)(rf - lastReadFrames) * 1000 / dt) : 0;
    Serial.printf("検索=%d 検索回数=%lu つなぎに行った回数=%lu BT読出=%lu/秒  内蔵RAM最小=%lu PSRAM空き=%luKB  ", (int)a2dp_source.searching(),
                  (unsigned long)a2dp_source.searchCount, (unsigned long)a2dp_source.pageCount, (unsigned long)perSec,
                  (unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                  (unsigned long)(ESP.getFreePsram() / 1024));   // step15
    lastReadFrames = rf;
    lastReadAt = lastLog;
    Serial.printf("速さ=%s 高さ=%s EQ=%s  ", speedText(playSpeed).c_str(), pitchText(pitchSemi).c_str(),
                  eqIsFlat() ? "オフ" : EQ_NAMES[eqPreset]);   // step17・19・21
    Serial.printf("XF=%s 状態=%d 重ねた=%lu やめた=%lu  ", XF_NAMES[setXf], xfState, (unsigned long)xfDone, (unsigned long)xfGiveUp);   // step75
    Serial.printf("出力=%s  BT接続=%d  曲=%d/%u  一時停止=%d  音量=%d  バッファ=%u/%u  underrun=%lu  位置=%lu秒  空きメモリ=%lu  スタック残り 読込=%u loop=%u\n",
                  outputMode == OUT_BT ? "BT" : "有線", a2dp_source.is_connected(), curPos + 1, (unsigned)order.size(),
                  (int)paused, (int)volume, (unsigned)filled, (unsigned)audioBufBytes,
                  (unsigned long)underruns, (unsigned long)(playedBytes / BYTES_PER_SEC), (unsigned long)ESP.getFreeHeap(),
                  (unsigned)uxTaskGetStackHighWaterMark(readerHandle),
                  (unsigned)uxTaskGetStackHighWaterMark(NULL));
    Serial.printf("DAC=%s アンプ=%s(レジスター%s 音量 %u 上限 %ddBFS) USB=%s(%lumV) DAC停止=%lu 再開=%lu 空きメモリ(内蔵)=%lu  スタック残り i2s=%u\n",
                  dacOn ? "動作" : "停止", ampIs ? "入" : "切",
                  ampRegsOk ? "OK" : ampRegFails >= AMP_REG_TRIES ? "書けない" : "-", ampVol, wiredCapDb,   // step134
                  usbPowered() ? "あり" : "なし", (unsigned long)usbMv,
                  (unsigned long)dacStops, (unsigned long)dacStarts,
                  (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),   // step41
                  i2sHandle ? (unsigned)uxTaskGetStackHighWaterMark(i2sHandle) : 0u);   // step42
    if (a2dp_source.is_connected()) {  // step92: 音の流れと電波の休み(sniff = 休んでいる)
      int lm = a2dp_source.linkMode;
      Serial.printf("BT流れ=%s 止めた=%lu 戻した=%lu 電波=%s\n", a2dp_source.streamHeld ? "止め" : "流し",
                    (unsigned long)a2dp_source.holdCount, (unsigned long)a2dp_source.resumeCount,
                    lm == 2 ? "sniff" : lm == 0 ? "普通" : lm < 0 ? "不明" : "その他");
    }
    if (vizFrames || vizSkipped) {     // step33: 2秒の間に描いた枚数と、バッファが減って描かなかった回数
      Serial.printf("視覚化: %s %lu枚/2秒 描かなかった=%lu", goomOn ? "画面いっぱい" : DM_NAMES[dispMode],
                    (unsigned long)vizFrames, (unsigned long)vizSkipped);
      if (goomOn && vizFrames)          // step34: 1枚を作って送るのにかかった時間(ゆがめ方)
        Serial.printf(" 1枚=%.1fms(%s) 内訳 FFT=%.1f 絵=%.1f 色=%.1f 送る=%.1f(送る間のゆがめ=%.1f)", goomBusyUs / 1000.0f / vizFrames,
                      gm::PATTERN_NAMES[gm::pattern()], goomSpecUs / 1000.0f / vizFrames, goomFrameUs / 1000.0f / vizFrames,
                      goomPalUs / 1000.0f / vizFrames, goomPushUs / 1000.0f / vizFrames,    // step35
                      goomWarpUs / 1000.0f / vizFrames);                                    // step43
      if (goomOn && vizFrames)          // step98: 送り終えるのを待った時間(読み込みタスクに譲った)・速さの設定
        Serial.printf(" 待つ=%.1f 設定=%s(%luMHz)・%s", goomYieldUs / 1000.0f / vizFrames, GMF_NAMES[setGmF], (unsigned long)(GMF_HZ[setGmF] / 1000000), GMS_NAMES[setGmS]);   // step99: 広げ方
      if (goomOn && vizFrames)          // step132: 回る十字
        Serial.printf(" 十字=%s・%lu回 花火=%s・%lu個(火の粉 %d)", gm::crossActive() ? "出ている" : "なし", (unsigned long)gm::crossCount(),
                      gm::fireActive() ? "出ている" : "なし", (unsigned long)gm::fireCount(), gm::fireSparks());
      Serial.println();
      vizFrames = vizSkipped = 0;
      goomBusyUs = 0;
      goomSpecUs = goomFrameUs = goomPalUs = goomPushUs = 0;   // step35
      goomWarpUs = 0;                                          // step43
      goomYieldUs = 0;                                         // step98
    }
  }
  delay(10);                           // ボタンを取りこぼさないよう短めに回す
}
