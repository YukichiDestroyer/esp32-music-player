// ESP32 携帯音楽プレーヤー(Wi-Fi ツール)
// https://github.com/YukichiDestroyer/esp32-music-player
// Copyright (C) 2026 YukichiDestroyer
// GNU General Public License v3 で公開しています(LICENSE)。AI の Claude(Anthropic)を使って作りました。
//
// 音楽のプログラムとは別のスケッチ。作った .bin を SD に /wifitool.bin で置くと、
// 本体の 設定 から入れる(本体が使っていない方の場所に書いて起動する)。
// スマホ・PC のブラウザから: 曲を送る・消す・動かす、プレイリストの編集、タグ・歌詞、設定、電池の記録、本体の更新。
// ページは wifi_page.h。終わると音楽のプログラムに戻る。
// 中のコメントの「stepNN」は、作っていったときの番号です。

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Preferences.h>
#include <Update.h>
#include <HTTPClient.h>                  // step159
#include <NetworkClientSecure.h>
#include "mbedtls/sha256.h"
#include <vector>
#include "esp_ota_ops.h"
#include "esp_mac.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "wifi_page.h"
#include "rv3032.h"                     // step135: 時計(RTC)。音楽のプログラムと同じ写し
#include <sys/time.h>

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

const char* TOOL_VERSION = "wifi_tool_v1.5";
bool swapMB = false;                             // step138: 戻る・メニューの入れ替え(NVS "settings" "bswp")
const char* HOME_NAME    = "esp32-player";      // 家の Wi-Fi では http://esp32-player.local
const char* WEB_USER     = "player";            // 家の Wi-Fi でページを開くときの名前(パスワードは本体の Wi-Fi と同じ)
const uint32_t HOME_WAIT_MS = 15000;            // 家の Wi-Fi につながるのを待つ

// ---- 配線(音楽のプログラムと同じ) ----
#define SD_SCK   18
#define SD_MISO  19
#define SD_MOSI  23
#define SD_CS     5
const uint32_t SD_SPI_HZ = 10000000;
#define LCD_SCLK  14
#define LCD_MOSI  13
#define LCD_CS    15
#define LCD_DC    27
#define LCD_RST   -1
#define LCD_BL    33
#define POWER_HOLD 12       // HIGH の間、5V 出力をオンにしておく
#define POWER_BTN  2        // 押すと HIGH
#define BAT_ADC   36
#define BTN_MENU  32
#define I2C_SDA   21
#define I2C_SCL    4
const uint8_t MCP_ADDR = 0x20;
const uint8_t EXP_PREV = 0, EXP_PLAY = 1, EXP_NEXT = 2, EXP_VOL_UP = 3, EXP_VOL_DOWN = 4, EXP_BACK = 5;
const uint8_t EXP_F1 = 8, EXP_F2 = 9, EXP_F3 = 10;

const uint32_t POWER_OFF_MS = 2000;
const float    BAT_DIVIDER  = 2.0;
const float    BAT_CAL      = 1.0;
const uint32_t BAT_NONE_MV  = 2500;
const uint32_t BAT_WARN_MV  = 3450;
const uint32_t BAT_OFF_MV   = 3300;
const uint32_t BAT_OFF_SEC  = 10;
const int      FW_MIN_BAT   = 30;
// step134: USB の 5V を GPIO39 で見る(100k + 150k の分圧。音楽のプログラムと同じ)
#define USB_ADC   39
const bool     USB_SENSE    = true;
const float    USB_DIVIDER  = 250.0f / 150.0f;
const uint32_t USB_ON_MV    = 4000, USB_OFF_MV = 3000;
const int      LCD_OFFSET_ROT = 2;      // step134: 液晶が上下逆さま(ブレッドボードは 0)
const uint16_t MCP_DIR      = 0x6F3F;   // step134: GPA6・GPA7・GPB4・GPB7 が出力
const uint8_t  BL_LEVELS[]  = { 40, 80, 130, 200, 255 };
const int      BL_LEVEL_DEF = 3;
const uint32_t DEBOUNCE_MS  = 30;
const uint32_t LONG_MS      = 600;

const uint32_t WIFI_IDLE_MS = 10UL * 60 * 1000;     // 何もしないと終わる
const size_t   WIFI_UPBUF   = 32 * 1024;            // 受け取ったファイルをためてから SD に書く大きさ(PSRAM)

// 色(音楽のプログラムのテーマは使わない)
const uint16_t COL_BG    = 0x0000;
const uint16_t COL_TEXT  = 0xFFFF;
const uint16_t COL_LABEL = 0x9CF3;
const uint16_t COL_ACC   = 0x07FF;
const uint16_t COL_ERR   = 0xF800;

int lcdH = 320;                        // step137: 液晶の高さ(setup で NVS から)

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI      _bus;
  lgfx::Light_PWM    _light;
public:
  // step136: 液晶の高さ(240 / 320)。init の前に。絵の配置は 240×240 のまま、下は fillScreen で消えるだけ
  void setPanelH(int h) {
    auto cfg = _panel.config();
    cfg.panel_height = h;
    _panel.config(cfg);
  }
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host    = SPI2_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = 40000000;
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
      cfg.panel_height    = 240;
      cfg.memory_width    = 240;
      cfg.memory_height   = 320;
      cfg.offset_x        = 0;
      cfg.offset_y        = 0;
      cfg.offset_rotation = LCD_OFFSET_ROT;   // step134
      cfg.readable        = false;
      cfg.invert          = true;
      cfg.rgb_order       = false;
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
LGFX lcd;

// ---------------- ボタン ----------------
enum BtnEvent { EV_NONE, EV_SHORT, EV_LONG };
uint16_t expIn = 0xFFFF;
bool     expOk = false;

struct Button {
  uint8_t  pin;
  bool     activeHigh = false;
  bool     onExp      = false;
  uint32_t longMs     = LONG_MS;
  bool     pressed    = false;
  bool     lastRaw    = false;
  bool     longFired  = false;
  uint32_t changedAt  = 0;

  BtnEvent poll() {
    uint32_t now = millis();
    bool raw = onExp ? (expIn & (1u << pin)) == 0 : digitalRead(pin) == (activeHigh ? HIGH : LOW);
    if (raw != lastRaw) { lastRaw = raw; changedAt = now; }
    if (raw != pressed && now - changedAt >= DEBOUNCE_MS) {
      pressed = raw;
      if (raw) { longFired = false; return EV_NONE; }
      return longFired ? EV_NONE : EV_SHORT;
    }
    if (pressed && !longFired && now - changedAt >= longMs) { longFired = true; return EV_LONG; }
    return EV_NONE;
  }
};

Button btnBack{EXP_BACK, false, true}, btnPower{POWER_BTN, true, false, POWER_OFF_MS}, btnMenu{BTN_MENU};
Button btnOther[8] = { {EXP_PREV, false, true}, {EXP_PLAY, false, true}, {EXP_NEXT, false, true}, {EXP_VOL_UP, false, true},
                       {EXP_VOL_DOWN, false, true}, {EXP_F1, false, true}, {EXP_F2, false, true}, {EXP_F3, false, true} };

bool mcpWrite16(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(v & 0xFF));
  Wire.write((uint8_t)(v >> 8));
  return Wire.endTransmission() == 0;
}

// LED・アンプは 0(消す)にして、ほかは入力・プルアップ(音楽のプログラムと同じ)
bool expanderConfig() {
  expOk = mcpWrite16(0x14, 0) && mcpWrite16(0x00, MCP_DIR) && mcpWrite16(0x0C, MCP_DIR);
  return expOk;
}

void expanderRead() {
  static uint32_t retryAt = 0;
  if (!expOk) {
    expIn = 0xFFFF;
    if ((int32_t)(millis() - retryAt) < 0) return;
    retryAt = millis() + 2000;
    expanderConfig();
    return;
  }
  Wire.beginTransmission(MCP_ADDR);
  Wire.write(0x12);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MCP_ADDR, (uint8_t)2) != 2) { expIn = 0xFFFF; expOk = false; return; }
  uint8_t a = Wire.read(), b = Wire.read();
  expIn = a | ((uint16_t)b << 8);
}

// ---------------- 電池 ----------------
uint32_t batMv  = 0;
int      batPct = 0;

uint32_t readBatteryMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 64; i++) sum += analogReadMilliVolts(BAT_ADC);
  return (uint32_t)(sum / 64.0f * BAT_DIVIDER * BAT_CAL);
}

bool batteryPresent() { return batMv >= BAT_NONE_MV; }

// step134: USB の 5V(1秒ごと)
uint32_t usbMv = 0;
bool     usbOn = false;
void readUsb() {
  if (!USB_SENSE) return;
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(USB_ADC);
  usbMv = (uint32_t)(sum / 16.0f * USB_DIVIDER);
  if (usbOn ? usbMv < USB_OFF_MV : usbMv >= USB_ON_MV) usbOn = !usbOn;
}
bool usbPowered() { return USB_SENSE ? usbOn : !batteryPresent(); }

int batteryPercent(uint32_t mv) {
  static const uint16_t MV[]  = { 3300, 3450, 3550, 3650, 3730, 3800, 3900, 4000, 4150 };
  static const uint8_t  PCT[] = {    0,    5,   12,   25,   40,   55,   70,   85,  100 };
  const int n = sizeof(MV) / sizeof(MV[0]);
  if (mv <= MV[0]) return 0;
  if (mv >= MV[n - 1]) return 100;
  int i = 1;
  while (mv > MV[i]) i++;
  return PCT[i - 1] + (int)(mv - MV[i - 1]) * (PCT[i] - PCT[i - 1]) / (MV[i] - MV[i - 1]);
}

// ---------------- 画面 ----------------
uint8_t blLevel = BL_LEVELS[BL_LEVEL_DEF];

void screenMsg(const char* l1, const char* l2) {
  lcd.setBrightness(blLevel);
  lcd.fillScreen(COL_BG);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextDatum(middle_center);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(l1, 120, 100);
  lcd.drawString(l2, 120, 130);
}

String bytesText(uint64_t b) {
  char s[24];
  if (b < 1024) snprintf(s, sizeof(s), "%u B", (unsigned)b);
  else if (b < 1048576) snprintf(s, sizeof(s), "%.1f KB", b / 1024.0);
  else if (b < 1073741824ULL) snprintf(s, sizeof(s), "%.1f MB", b / 1048576.0);
  else snprintf(s, sizeof(s), "%.2f GB", b / 1073741824.0);
  return s;
}

// ---------------- 音楽のプログラムへ戻る・電源を切る ----------------
bool sdOk = false;

// 起きる場所を音楽のプログラム(使っていない方 = Wi-Fi ツールでない方)にする。中身が壊れていれば断られる
esp_err_t bootMusic() {
  const esp_partition_t* m = esp_ota_get_next_update_partition(NULL);
  if (!m) return ESP_ERR_NOT_FOUND;
  esp_err_t e = esp_ota_set_boot_partition(m);
  Serial.printf("[Wi-Fi] 起きる場所を %s(音楽のプログラム)に: %s\n", m->label, esp_err_to_name(e));
  return e;
}

void goDeepSleep() {
  Serial.println("眠ります。電源ボタンかメニューボタンで起きます");
  lcd.setBrightness(0);
  lcd.sleep();
  gpio_config_t io = {};
  io.pin_bit_mask = 1ULL << LCD_BL;
  io.mode = GPIO_MODE_OUTPUT;
  gpio_config(&io);
  gpio_set_level((gpio_num_t)LCD_BL, 0);
  gpio_hold_en((gpio_num_t)LCD_BL);
  gpio_deep_sleep_hold_en();
  while (digitalRead(BTN_MENU) == LOW || digitalRead(POWER_BTN) == HIGH) delay(10);
  delay(50);
  rtc_gpio_pullup_en((gpio_num_t)BTN_MENU);
  rtc_gpio_pulldown_dis((gpio_num_t)BTN_MENU);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BTN_MENU, 0);
  esp_sleep_enable_ext1_wakeup(1ULL << POWER_BTN, ESP_EXT1_WAKEUP_ANY_HIGH);
  esp_deep_sleep_start();
}

void powerOff(const char* why) {
  Serial.printf("電源を切ります: %s\n", why);
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  esp_err_t e = bootMusic();           // 次に電源を入れたら音楽のプログラムで起きる(だめでもこのまま切る)
  screenMsg(why, "電源を切ります");
  if (sdOk) SD.end();
  delay(1500);
  lcd.setBrightness(0);
  digitalWrite(POWER_HOLD, LOW);
  delay(5000);
  // まだ動いている = USB から給電されている。
  // ここで眠ると、起きたときブートローダーが「前に起きた場所」(この Wi-Fi ツール)で起こしてしまう
  // (CONFIG_BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP。runner 0067・0068)。
  // なので音楽のプログラムで起き直して、そちらで眠ってもらう(NVS "fw" の "sleep" = 1 が合図)
  if (e == ESP_OK) {
    Preferences p;
    p.begin("fw", false);
    p.putUChar("sleep", 1);
    p.end();
    Serial.println("[Wi-Fi] 音楽のプログラムで起き直して眠ります");
    ESP.restart();
  }
  goDeepSleep();                       // 音楽のプログラムに戻せないときは、このまま眠る
}

// ---------------- Wi-Fi ----------------
WebServer* web       = nullptr;
String   wifiSsid, wifiPw;
uint32_t wifiLastAct = 0;
uint32_t wifiQuitAt  = 0;
String   wifiQuitWhy;
String   wifiMsg     = "待っています";
bool     wifiMsgDirty = true;
bool     musicBroken = false;          // 音楽のプログラムへ戻せなかった(ブラウザから更新するまでこのまま)
File     upFile;
String   upPath, upErr;
uint8_t* upBuf       = nullptr;
size_t   upFill      = 0, upBytes = 0;
uint32_t upShownAt   = 0;
bool     upBusy      = false;
String   fwErr;
bool     fwBusy      = false;
size_t   fwBytes     = 0;
bool     netBusy     = false;          // step159: インターネットから更新している途中
bool     netFlash    = false;          // step159: 音楽のプログラムの場所に書いている途中(電源を切らせない)
// step53: 家の Wi-Fi
bool     homeMode    = false;          // 家の Wi-Fi につないでいる(本体の Wi-Fi は出していない)
String   homeSsid, homePw;             // 覚えている家の Wi-Fi
String   homeNote;                     // ページに出す知らせ(つながらなかった・覚えた など)
int      homeTest    = 0;              // 確かめ: 0 = していない、1 = 始める、2 = つないでいる
String   homeTestSsid, homeTestPw;
uint32_t homeTestAt  = 0;

void wifiDrawAll();

// step53: 家の Wi-Fi のときは、ページを開くのに名前とパスワードを聞く(本体の Wi-Fi のときは Wi-Fi のパスワードで守られている)
bool auth() {
  if (!homeMode) return true;
  if (web->authenticate(WEB_USER, wifiPw.c_str())) return true;
  web->requestAuthentication(BASIC_AUTH, "ESP32 Player", "名前とパスワードが違います");
  return false;
}
bool authUpload() { return !homeMode || web->authenticate(WEB_USER, wifiPw.c_str()); }

String wifiIpText() { return homeMode ? WiFi.localIP().toString() : WiFi.softAPIP().toString(); }

void wifiSetMsg(const String& m) {
  if (m == wifiMsg) return;
  wifiMsg = m;
  wifiMsgDirty = true;
  Serial.printf("[Wi-Fi] %s\n", m.c_str());
}

void wifiTouch() { wifiLastAct = millis(); }

// 終わる: 音楽のプログラムで起きるようにして再起動する。戻せなければ知らせて続ける
void wifiQuit(const char* why) {
  Serial.printf("[Wi-Fi] 終わります: %s\n", why);
  if (upBusy || fwBusy || netBusy) { Serial.println("[Wi-Fi] 受け取っている途中なので、終わりません"); return; }
  esp_err_t e = bootMusic();
  if (e != ESP_OK) {
    musicBroken = true;
    wifiTouch();
    screenMsg("音楽のプログラムに戻れません", "ブラウザから更新してください");
    delay(3000);
    wifiDrawAll();
    wifiSetMsg("音楽のプログラムが壊れています");
    return;
  }
  if (upFile) upFile.close();
  if (web) web->stop();
  if (homeMode) MDNS.end();
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  screenMsg("Wi-Fi モードを終わります", why);
  if (sdOk) SD.end();
  delay(1200);
  ESP.restart();
}

bool wifiSafePath(const String& p) {
  if (p.length() == 0 || p[0] != '/' || p.length() > 240) return false;
  if (p.indexOf("..") >= 0 || p.indexOf('\\') >= 0) return false;
  return true;
}

String jsonEsc(const char* s) {
  String o;
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", c); o += b; }
    else o += c;
  }
  return o;
}

// ---- step124: 曲のタグを入れ替える(step125: MP3 だけでなく、ファイルのどこか 1か所を入れ替える形にした) ----
const size_t   TAG_MAX  = 3 * 1024 * 1024;   // 受け取る新しい部分の上限(絵を含む)
const uint32_t PART_MAX = 4 * 1024 * 1024;   // /api/part で 1回に渡す上限
const uint32_t TAG_OLD_MAX = 16 * 1024 * 1024;   // 入れ替える元の部分の上限
uint8_t* tagBuf = nullptr;             // 受け取っている新しい部分(PSRAM。終わったら返す)
size_t   tagLen = 0;
uint32_t tagOff = 0, tagOld = 0, tagCrc = 0, tagSize = 0;
String   tagPath, tagErr;
bool     tagMine = false;               // upBusy を立てたのが /api/tag

// タグを直せる曲(ページと同じ)
bool tagIsSong(const String& p) {
  String l = p; l.toLowerCase();
  return l.endsWith(".mp3") || l.endsWith(".flac") || l.endsWith(".m4a") || l.endsWith(".ogg") || l.endsWith(".opus") ||
         l.endsWith(".wav") || l.endsWith(".aif") || l.endsWith(".aiff") || l.endsWith(".aifc");   // step126
}

// ふつうの CRC-32(zip と同じ)。ページの crc32 と同じ
uint32_t crc32Add(uint32_t c, const uint8_t* p, size_t n) {
  c = ~c;
  while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1))); }
  return ~c;
}

// step126: 入れ替える所はいくつあってもよい(8つまで)。ページが前から順に、重ならないように並べる。
// 受け取ったものは 新しい部分を前から順につないだもの(tagRLen の合計 = tagLen)
const int TAG_REG_MAX = 8;
int      tagN = 0;
uint32_t tagROff[TAG_REG_MAX], tagROld[TAG_REG_MAX], tagRCrc[TAG_REG_MAX], tagRLen[TAG_REG_MAX];

// 頼みの引数を読む。n があれば off0・old0・crc0・len0 …、無ければ step125 の off・old・crc(新しい部分は全部)
bool tagReadRegions(String& err) {
  tagN = 0;
  if (!web->hasArg("n")) {
    tagN = 1;
    tagROff[0] = tagOff; tagROld[0] = tagOld; tagRCrc[0] = tagCrc; tagRLen[0] = 0xFFFFFFFF;   // 長さは受け取ってから
    return web->hasArg("crc");
  }
  int n = web->arg("n").toInt();
  if (n < 1 || n > TAG_REG_MAX) return false;
  uint64_t prevEnd = 0;
  for (int i = 0; i < n; i++) {
    String k = String(i);
    if (!web->hasArg("off" + k) || !web->hasArg("old" + k) || !web->hasArg("crc" + k) || !web->hasArg("len" + k)) return false;
    tagROff[i] = strtoul(web->arg("off" + k).c_str(), nullptr, 10);
    tagROld[i] = strtoul(web->arg("old" + k).c_str(), nullptr, 10);
    tagRCrc[i] = strtoul(web->arg("crc" + k).c_str(), nullptr, 10);
    tagRLen[i] = strtoul(web->arg("len" + k).c_str(), nullptr, 10);
    if (tagROld[i] > TAG_OLD_MAX || tagROff[i] < prevEnd) return false;   // 前から順・重ならない
    prevEnd = (uint64_t)tagROff[i] + tagROld[i];
  }
  tagN = n;
  return true;
}

// ---- step127: Ogg の頭のページの数が変わったとき、後ろのページの番号(seq)を tagOgD ずらし、CRC を付け直して写す ----
// 流れの番号が tagOgS のページだけ直す。1ページは 27 + 255 + 255×255 = 65307 バイトまで
int32_t  tagOgD = 0;
uint32_t tagOgS = 0;
uint32_t oggCrcTab[256];
bool     oggCrcReady = false;
uint32_t oggCrcCalc(const uint8_t* p, size_t n) {
  if (!oggCrcReady) {
    for (uint32_t i = 0; i < 256; i++) { uint32_t r = i << 24; for (int k = 0; k < 8; k++) r = (r & 0x80000000u) ? (r << 1) ^ 0x04C11DB7u : (r << 1); oggCrcTab[i] = r; }
    oggCrcReady = true;
  }
  uint32_t c = 0;
  while (n--) c = (c << 8) ^ oggCrcTab[((c >> 24) ^ *p++) & 255];
  return c;
}
static uint32_t rdLe32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static void wrLe32(uint8_t* p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
// src の今の所から n バイト(ページの切れ目で終わること)を dst へ
bool tagOggCopy(File& src, File& dst, uint32_t n, uint32_t& done, uint32_t total, uint32_t& shown) {
  const size_t PG = 27 + 255 + 255 * 255;
  uint8_t* pg = (uint8_t*)heap_caps_malloc(PG, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!pg) return false;
  bool ok = true;
  uint32_t pages = 0, fixed = 0;
  while (ok && n > 0) {
    if (n < 27 || src.read(pg, 27) != 27 || memcmp(pg, "OggS", 4) != 0) { ok = false; break; }
    uint32_t ns = pg[26];
    if (27 + ns > n || src.read(pg + 27, ns) != ns) { ok = false; break; }
    uint32_t dl = 0;
    for (uint32_t k = 0; k < ns; k++) dl += pg[27 + k];
    uint32_t len = 27 + ns + dl;
    if (len > n || src.read(pg + 27 + ns, dl) != dl) { ok = false; break; }
    if (rdLe32(pg + 14) == tagOgS) {
      wrLe32(pg + 18, rdLe32(pg + 18) + (uint32_t)tagOgD);
      wrLe32(pg + 22, 0);
      wrLe32(pg + 22, oggCrcCalc(pg, len));
      fixed++;
    }
    if (dst.write(pg, len) != len) { ok = false; break; }
    n -= len;
    done += len;
    pages++;
    wifiTouch();
    if (millis() - shown > 500) { shown = millis(); wifiSetMsg("タグを書いています " + String((unsigned)((uint64_t)done * 100 / (total ? total : 1))) + "%"); }
    if ((pages & 15) == 0) yield();
  }
  free(pg);
  Serial.printf("[Wi-Fi] Ogg のページ %u 個を写し、%u 個の番号を %d ずらした%s\n", (unsigned)pages, (unsigned)fixed, (int)tagOgD, ok ? "" : "(途中で形が違った)");
  return ok;
}

// tagPath の入れ替える所(tagN 個)を tagBuf の中身に入れ替える。
// ページが読んだときと同じか(ファイルの大きさと、それぞれの所の CRC)を先に確かめる
// step130: 目録を直してほしい曲を /.catalog/dirty.txt に足す(音楽のプログラムが次に起きたときに読む)。"*" は曲の名前を読み直さずに作り直すだけ
const char* const CAT_DIRTY = "/.catalog/dirty.txt";
void catDirty(const String& p) {
  if (!sdOk) return;
  if (!SD.exists("/.catalog")) SD.mkdir("/.catalog");
  File f = SD.open(CAT_DIRTY, FILE_APPEND);
  if (!f) { Serial.println("[Wi-Fi] 目録の印を書けません"); return; }
  f.print(p);
  f.print("\n");
  f.close();
  Serial.printf("[Wi-Fi] 目録の印: %s\n", p.c_str());
}

bool tagApply(String& err) {
  String tmp = tagPath + ".tagtmp";
  if (!SD.exists(tagPath) && SD.exists(tmp)) SD.rename(tmp, tagPath);   // 前の書き換えが入れ替えの途中で止まっていた
  if (tagN == 1 && tagRLen[0] == 0xFFFFFFFF) tagRLen[0] = tagLen;
  uint64_t sum = 0;
  for (int i = 0; i < tagN; i++) sum += tagRLen[i];
  if (sum != tagLen) { err = "受け取った大きさが合いません"; return false; }
  File f = SD.open(tagPath, FILE_READ);
  if (!f || f.isDirectory()) { if (f) f.close(); err = "曲がありません"; return false; }
  const uint32_t size = f.size();
  bool ok = size == tagSize;
  for (int i = 0; ok && i < tagN; i++) ok = tagROld[i] <= size && tagROff[i] <= size - tagROld[i];
  if (!ok) { f.close(); err = "SD の曲が、ページで読んだときと違います。読み直してください"; return false; }
  const size_t CH = 32768;
  uint8_t* b = (uint8_t*)heap_caps_malloc(CH, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!b) { f.close(); err = "メモリが足りません"; return false; }
  for (int i = 0; ok && i < tagN; i++) {
    uint32_t crc = 0, left = tagROld[i];
    ok = f.seek(tagROff[i]);
    while (ok && left) { size_t n = left < CH ? left : CH; if (f.read(b, n) != n) { ok = false; break; } crc = crc32Add(crc, b, n); left -= n; wifiTouch(); yield(); }
    if (ok && crc != tagRCrc[i]) ok = false;
  }
  f.close();
  if (!ok) { free(b); err = "SD の曲が、ページで読んだときと違います。読み直してください"; return false; }
  // その場で書けるか: どの所も同じ大きさか、最後の所がファイルの終わりまでで大きくなるだけ(後ろへ伸ばす)
  // step127: Ogg のページの番号を付け直すときは、いつも写して書く
  bool inPlace = tagOgD == 0;
  for (int i = 0; i < tagN; i++) {
    if (tagRLen[i] == tagROld[i]) continue;
    if (i == tagN - 1 && tagRLen[i] > tagROld[i] && tagROff[i] + tagROld[i] == size) continue;
    inPlace = false;
  }
  if (inPlace) {
    free(b);
    File w = SD.open(tagPath, "r+");
    if (!w) { err = "曲を書き換えられません"; return false; }
    size_t at = 0;
    for (int i = 0; ok && i < tagN; i++) {
      ok = w.seek(tagROff[i]) && w.write(tagBuf + at, tagRLen[i]) == tagRLen[i];
      at += tagRLen[i];
    }
    w.close();
    if (!ok) err = "書き込めませんでした(曲が壊れたかもしれません)";
    return ok;
  }
  // 大きさが変わる: 前 + 新しい部分 + 間 + … + 後ろ を .tagtmp に書いてから入れ替える
  SD.remove(tmp);
  File src = SD.open(tagPath, FILE_READ);
  File dst = SD.open(tmp, FILE_WRITE);
  ok = src && dst;
  uint32_t oldSum = 0;
  for (int i = 0; i < tagN; i++) oldSum += tagROld[i];
  const uint32_t total = size - oldSum;          // 写す量(入れ替えない所)
  uint32_t done = 0, shown = 0, from = 0;
  size_t at = 0;
  for (int part = 0; ok && part <= tagN; part++) {
    uint32_t to = part < tagN ? tagROff[part] : size, n0 = to - from;
    if (ok) ok = src.seek(from);
    if (ok && tagOgD != 0 && part == tagN) {   // step127: 後ろは Ogg のページを 1つずつ、番号を付け直して写す
      ok = tagOggCopy(src, dst, n0, done, total, shown);
      if (!ok && !err.length()) err = "Ogg のページの形が違います";
      n0 = 0;
    }
    while (ok && n0 > 0) {
      size_t n = n0 < CH ? n0 : CH;
      if (src.read(b, n) != n || dst.write(b, n) != n) { ok = false; break; }
      n0 -= n;
      done += n;
      wifiTouch();
      if (millis() - shown > 500) { shown = millis(); wifiSetMsg("タグを書いています " + String((unsigned)((uint64_t)done * 100 / (total ? total : 1))) + "%"); }
      yield();
    }
    if (ok && part < tagN) {
      ok = dst.write(tagBuf + at, tagRLen[part]) == tagRLen[part];
      at += tagRLen[part];
      from = tagROff[part] + tagROld[part];
    }
  }
  if (src) src.close();
  if (dst) dst.close();
  free(b);
  if (ok) {
    File c = SD.open(tmp, FILE_READ);
    ok = c && c.size() == total + tagLen;
    if (c) c.close();
  }
  if (!ok) { SD.remove(tmp); err = (err.length() ? err + "。" : String("書き込めませんでした(SD がいっぱい?)。")) + "元の曲はそのままです"; return false; }
  if (!SD.remove(tagPath)) { SD.remove(tmp); err = "元の曲を置き換えられません"; return false; }
  if (!SD.rename(tmp, tagPath)) { err = "名前を戻せません(" + tmp + " に残っています。次にタグを保存するときに戻します)"; return false; }
  return true;
}
bool upFlush() {
  if (upFill == 0) return true;
  bool ok = upFile && upFile.write(upBuf, upFill) == upFill;
  upFill = 0;
  return ok;
}

// 音楽のプログラムの名前(音楽のプログラムが NVS "fw" の "swv" に書いている)
String musicVersion() {
  Preferences p;
  String v = "?";
  if (p.begin("fw", true)) { v = p.getString("swv", "?"); p.end(); }
  return v;
}

bool needSd() {
  if (sdOk) return true;
  web->send(503, "text/plain", "SD カードが読めません");
  return false;
}

// ---------------- step135: 時計(RTC RV-3032-C7、I2C 0x51) ----------------
// ESP32 の時計は日本の時刻を 1970 からの秒にしたもの(音楽のプログラムと同じ。localtime は時差なし = UTC)
bool rtcFound = false, rtcValid = false;

void rtcToolLoad() {
  rv::use(Wire);
  rtcFound = rv::present();
  rtcValid = false;
  if (!rtcFound) { Serial.println("[Wi-Fi] 時計(0x51)が見つかりません"); return; }
  rv::Time t;
  uint8_t st = 0;
  if (!rv::readTime(t, &st)) { Serial.println("[Wi-Fi] 時計を読めません"); return; }
  rtcValid = !rv::lost(st) && rv::timeOk(t);
  char b[24];
  rv::format(t, b, sizeof(b));
  if (rtcValid) {
    struct timeval tv = { (time_t)rv::toEpoch(t), (suseconds_t)t.cs * 10000 };
    settimeofday(&tv, nullptr);
  }
  Serial.printf("[Wi-Fi] 時計: %s%s(状態 0x%02X)\n", b, rtcValid ? "" : " は合っていません", st);
}

void rtcToolText(char* out, size_t n) {
  time_t now = time(nullptr);
  struct tm tm;
  gmtime_r(&now, &tm);
  snprintf(out, n, "%04d-%02d-%02d %02d:%02d:%02d", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
}

// ページから: t = "YYYYMMDDhhmmss"(ブラウザの時刻。ページが秒の頭まで待ってから送る)
String rtcFromPage(const String& ts) {
  if (!rtcFound) rtcFound = rv::present();
  if (!rtcFound) return "{\"ok\":0,\"msg\":\"時計が見つかりません\"}";
  rv::Time t;
  if (!rv::parse(ts.c_str(), t)) return "{\"ok\":0,\"msg\":\"日時が違います\"}";
  rv::Time now;
  uint8_t st = 0;
  bool was = rv::readTime(now, &st) && !rv::lost(st) && rv::timeOk(now);
  long long diff = was ? (long long)(rv::toEpoch(t) - rv::toEpoch(now)) : 0;
  bool wrote = false;
  if (!was || diff != 0) {
    if (!rv::writeTime(t)) return "{\"ok\":0,\"msg\":\"時計に書けません\"}";
    wrote = true;
  }
  rtcToolLoad();
  char tb[24], b[160];
  rv::format(t, tb, sizeof(tb));
  Serial.printf("[Wi-Fi] ページの時刻 %s: %s(ずれ %lld 秒)\n", tb, wrote ? (was ? "合わせました" : "合っていなかったので合わせました") : "合っています", diff);
  snprintf(b, sizeof(b), "{\"ok\":%d,\"set\":%d,\"was\":%d,\"diff\":%lld,\"now\":\"%s\"}", rtcValid ? 1 : 0, wrote ? 1 : 0, was ? 1 : 0, diff, tb);
  return b;
}

// ---------------- step54: 設定(音楽のプログラムの NVS をそのまま読み書きする) ----------------
// 名前・最初の値・数は音楽のプログラム(step54_web_settings.ino)の loadSettings と同じ。値は表の何番目か
struct SetKey { const char* key; uint8_t def; uint8_t count; };
const SetKey SET_KEYS[] = {
  { "bl",  3, 5 },   // 明るさ(BL_LEVELS)
  { "sty", 0, 4 },   // スタイル
  { "col", 0, 12 },  // 色(0 = スタイルに合わせる、1〜11 = THEMES。step128 で 4つ足した)
  { "dim", 2, 5 },   // 暗くなるまで(DIM_SECS)
  { "off", 2, 5 },   // 消えるまで(OFF_SECS)
  { "auto", 2, 6 },  // 自動で切る(AUTO_MINS)
  { "sks", 1, 4 },   // 短く飛ぶ(SEEK_S_SECS)
  { "skl", 1, 6 },   // 長く飛ぶ(SEEK_L_SECS)
  { "vlw", 0, 9 },   // 音量の上限 有線(VOL_LIM_PCT)
  { "vlb", 0, 9 },   // 音量の上限 BT
  { "dsp", 1, 5 },   // 時間の所に出すもの(DM_NAMES。step58: アルバムアート)
  { "rg",  1, 3 },   // step57: 音量をそろえる(RG_NAMES)
  { "artv", 0, 3 },  // step59: アート表示(ART_V_NAMES)
  { "batv", 0, 4 },  // step65: 電池の表示(BV_NAMES)
  { "xf",  0, 4 },   // step77: クロスフェード(音楽のプログラム step75 の XF_SECS: オフ・2・4・6秒)
  { "xfa", 0, 3 },   // step77: 重ねない曲(step76 の XFA_NAMES: 同じフォルダ・同じアルバム・なし)
  { "vzb", 0, 2 },   // step83: 視覚化の拍(音楽のプログラム step79 の VZB_NAMES: 音で見る・BPM)
  { "xfb", 0, 3 },   // step83: 重ねる長さ(XFB_NAMES: 秒で・4拍・8拍)
  { "xfq", 0, 2 },   // step83: 拍の頭から(XFQ_NAMES: オフ・オン)
  { "dimu", 0, 6 },  // step84: USB のとき 暗くなるまで(音楽のプログラム step78。0 = 電池と同じ、k = DIM_SECS[k-1])
  { "offu", 0, 6 },  // step84: USB のとき 消えるまで(0 = 電池と同じ、k = OFF_SECS[k-1])
  { "blog", 0, 2 },  // step85: 電池の記録(オフ・オン)
  { "vzf", 1, 3 },   // step119: 棒の下がる速さ(音楽のプログラム step94 の VZF_NAMES: ゆっくり・普通・速い)
  { "gmf", 0, 2 },   // step119: 画面いっぱいの絵(step98 の GMF_NAMES: 普通・速い)
  { "gms", 1, 2 },   // step119: 絵の広げ方(step99 の GMS_NAMES: 点のまま・なめらか)
  { "anim", 1, 2 },  // step128: 一覧の動き(ANIM_NAMES: なし・なめらか)
  { "topc", 0, 2 },  // step135: 上に出すもの(TOPC_NAMES: 時計・曲番号)
  { "keym", 0, 2 },  // step138: 十字キー(KEYM_NAMES: 標準・今まで通り)
  { "bswp", 0, 2 },  // step138: 戻る・メニュー(BSWP_NAMES: ふつう・入れ替え)
  { "ledm", 0, 3 },  // step140: LED(LM_NAMES: 全部・注意だけ・消す)
  { "ledb", 1, 13 }, // step140: 青の役目(LR_NAMES)
  { "ledg", 2, 13 }, // step140: 緑
  { "ledr", 3, 13 }, // step140: 赤
  { "alm", 0, 5 },   // step141: アラーム(ALM_NAMES)
  { "alh", 7, 24 },  // step141: 時
  { "alt", 0, 12 },  // step141: 分(5分ごと)
  { "alv", 3, 8 },   // step141: 鳴らす音量(ALV_PCT)
  { "als", 0, 3 },   // step142: 鳴らすもの(ALS_NAMES)
  { "alk", 0, 3 },   // step142: アラーム音(ALK_NAMES)
  { "btw", 1, 2 },   // step146: 有線のとき BT(BTW_NAMES: 今まで通り・探さない)
  { "jack", 2, 3 },  // step166 で直した: step149 の有線イヤホン(JACK_NAMES)がこの表に無く、ページから読み書きできなかった
  { "cas", 0, 2 },   // step166: カセットモード(オフ・オン)
  { "casg", 1, 2 },  // step166: 始め・止めの音
  { "casw", 1, 2 },  // step166: 巻き戻し・早送り
  { "casv", 1, 2 },  // step167: カセットの画面
  { "casf", 1, 3 },  // step167: ゆれ
  { "cash", 1, 3 },  // step167: サー音
  { "rec", 0, 2 },   // step172: レコードモード(カセットモードとどちらか。両方オンなら本体がカセットにする)
  { "recv", 1, 2 },  // step172: レコードの画面
  { "recg", 1, 2 },  // step172: 回り始め・止まる音
  { "recw", 1, 2 },  // step172: 手で回す
  { "recf", 1, 3 },  // step172: ゆれ
  { "recp", 1, 3 },  // step172: プチプチ音
  { "sur", 0, 3 },   // step177: サラウンド(オフ・弱い・強い)
  { "btio", 0, 3 },  // step168: BT の番号の決め方(自動・入力する・聞かない)
  { "btlg", 0, 2 },  // step168: BT の記録
};
const int SET_KEY_COUNT = sizeof(SET_KEYS) / sizeof(SET_KEYS[0]);
const int FK_SLOTS = 6, FG_COUNT = 3, PD_SLOTS = 8, FA_COUNT = 29;   // step80: 「BPM を決める」(24)、step158: 「お気に入り」(25)
const int FK_CHOICES = FG_COUNT + FA_COUNT;         // 0 = なし、1〜3 = プルダウン、4〜31 = 1つの操作
const uint8_t FK_DEF[FK_SLOTS] = { 1, 4, 2, 13, 3, 20 };
const uint8_t PD_DEF[FG_COUNT][PD_SLOTS] = {
  { 1, 2, 3, 4, 5, 6, 18, 21 },
  { 7, 8, 9, 10, 15, 24, 25, 27 },   // step80: BPM を決める、step158: お気に入り
  { 11, 12, 13, 14, 16, 17, 22, 23 },
};
// "resume" の中の音の設定(loadResume と同じ)
const uint8_t SPEEDS[] = { 75, 90, 100, 110, 125, 150 };
const int PITCH_MIN = -6, PITCH_MAX = 6, EQ_PRESET_COUNT = 7, EQ_BANDS = 5, EQ_GAIN_MAX = 12, REP_COUNT = 3;

struct Settings {
  uint8_t v[SET_KEY_COUNT];
  uint8_t fk[FK_SLOTS];
  uint8_t pd[FG_COUNT][PD_SLOTS];
  bool    shuf;
  uint8_t rep, spd, eqp;
  int8_t  pit;
  int8_t  eqc[EQ_BANDS];
  bool    hasResume;                   // "resume" に続きの記録がある(無いと、音楽のプログラムは音の設定を読まない)
};
Settings setNow;                       // 読んだ値・書く値(関数の引数にすると Arduino の自動の宣言が型より前に入るので、グローバルにする)

bool speedOk(int s) {
  for (uint8_t k : SPEEDS) if (k == s) return true;
  return false;
}

void settingsRead() {
  Settings& s = setNow;
  Preferences p;
  bool have = p.begin("settings", true);
  for (int i = 0; i < SET_KEY_COUNT; i++) {
    const SetKey& k = SET_KEYS[i];
    int v = k.def;
    if (have) {
      if (!strcmp(k.key, "col") && !p.isKey("col")) { int t = p.getUChar("thm", 0); v = t ? t + 1 : 0; }   // step28〜30 の形
      else if (!strcmp(k.key, "dsp") && !p.isKey("dsp")) v = p.getUChar("lyr", 1) ? 1 : 0;                // step32 の形
      else v = p.getUChar(k.key, k.def);
    }
    s.v[i] = v < k.count ? v : k.def;
  }
  memcpy(s.fk, FK_DEF, sizeof(s.fk));
  memcpy(s.pd, PD_DEF, sizeof(s.pd));
  if (have) {
    uint8_t t[FG_COUNT * PD_SLOTS];
    if (p.getBytesLength("fk") == FK_SLOTS && p.getBytes("fk", t, FK_SLOTS) == FK_SLOTS)
      for (int i = 0; i < FK_SLOTS; i++) s.fk[i] = t[i] < FK_CHOICES ? t[i] : FK_DEF[i];
    if (p.getBytesLength("pd") == sizeof(t) && p.getBytes("pd", t, sizeof(t)) == sizeof(t))
      for (int i = 0; i < (int)sizeof(t); i++) s.pd[i / PD_SLOTS][i % PD_SLOTS] = t[i] < FA_COUNT ? t[i] : 0;
    p.end();
  }
  Preferences r;
  bool hr = r.begin("resume", true);
  s.hasResume = hr && r.isKey("src");
  s.shuf = hr ? r.getBool("shuf", false) : false;
  int rep = hr ? r.getUChar("rep", 0) : 0;
  s.rep = rep < REP_COUNT ? rep : 0;
  int spd = hr ? r.getUChar("spd", 100) : 100;
  s.spd = speedOk(spd) ? spd : 100;
  s.pit = constrain(hr ? (int)r.getChar("pit", 0) : 0, PITCH_MIN, PITCH_MAX);
  int eqp = hr ? r.getUChar("eqp", 0) : 0;
  s.eqp = eqp < EQ_PRESET_COUNT ? eqp : 0;
  memset(s.eqc, 0, sizeof(s.eqc));
  if (hr && r.getBytesLength("eqc") == EQ_BANDS) r.getBytes("eqc", s.eqc, EQ_BANDS);
  for (int i = 0; i < EQ_BANDS; i++) s.eqc[i] = constrain(s.eqc[i], -EQ_GAIN_MAX, EQ_GAIN_MAX);
  if (hr) r.end();
}

String settingsJson() {
  settingsRead();
  Settings& s = setNow;
  String j = "{";
  for (int i = 0; i < SET_KEY_COUNT; i++) j += "\"" + String(SET_KEYS[i].key) + "\":" + String(s.v[i]) + ",";
  j += "\"fk\":[";
  for (int i = 0; i < FK_SLOTS; i++) j += (i ? "," : "") + String(s.fk[i]);
  j += "],\"pd\":[";
  for (int i = 0; i < FG_COUNT * PD_SLOTS; i++) j += (i ? "," : "") + String(s.pd[i / PD_SLOTS][i % PD_SLOTS]);
  j += "],\"shuf\":" + String(s.shuf ? 1 : 0) + ",\"rep\":" + String(s.rep) + ",\"spd\":" + String(s.spd) +
       ",\"pit\":" + String(s.pit) + ",\"eqp\":" + String(s.eqp) + ",\"eqc\":[";
  for (int i = 0; i < EQ_BANDS; i++) j += (i ? "," : "") + String(s.eqc[i]);
  j += "],\"rs\":" + String(s.hasResume ? 1 : 0) + "}";
  return j;
}

// 受け取った値を 1つ読む。無い・数でない・範囲の外なら false
bool argNum(const char* name, int lo, int hi, int& out) {
  if (!web->hasArg(name)) return false;
  String a = web->arg(name);
  a.trim();
  if (a.length() == 0 || a.length() > 4) return false;
  for (unsigned i = 0; i < a.length(); i++) if (!isdigit((unsigned char)a[i]) && !(i == 0 && a[i] == '-')) return false;
  out = a.toInt();
  return out >= lo && out <= hi;
}
// 「1,2,3」のように n 個
bool argList(const char* name, int n, int lo, int hi, int* out) {
  if (!web->hasArg(name)) return false;
  String a = web->arg(name);
  int pos = 0;
  for (int i = 0; i < n; i++) {
    int c = a.indexOf(',', pos);
    if ((c < 0) != (i == n - 1)) return false;    // 数が違う
    String t = a.substring(pos, c < 0 ? a.length() : c);
    t.trim();
    if (t.length() == 0 || t.length() > 4) return false;
    for (unsigned k = 0; k < t.length(); k++) if (!isdigit((unsigned char)t[k]) && !(k == 0 && t[k] == '-')) return false;
    out[i] = t.toInt();
    if (out[i] < lo || out[i] > hi) return false;
    pos = c + 1;
  }
  return true;
}

// 全部を確かめてから書く。だめなら理由を返す(何も書かない)
String settingsWrite() {
  Settings& s = setNow;
  int v;
  for (int i = 0; i < SET_KEY_COUNT; i++) {
    if (!argNum(SET_KEYS[i].key, 0, SET_KEYS[i].count - 1, v)) return String("値が違います: ") + SET_KEYS[i].key;
    s.v[i] = v;
  }
  int fk[FK_SLOTS], pd[FG_COUNT * PD_SLOTS], eqc[EQ_BANDS];
  if (!argList("fk", FK_SLOTS, 0, FK_CHOICES - 1, fk)) return "値が違います: fk";
  if (!argList("pd", FG_COUNT * PD_SLOTS, 0, FA_COUNT - 1, pd)) return "値が違います: pd";
  if (!argList("eqc", EQ_BANDS, -EQ_GAIN_MAX, EQ_GAIN_MAX, eqc)) return "値が違います: eqc";
  if (!argNum("shuf", 0, 1, v)) return "値が違います: shuf";
  s.shuf = v;
  if (!argNum("rep", 0, REP_COUNT - 1, v)) return "値が違います: rep";
  s.rep = v;
  if (!argNum("spd", 0, 255, v) || !speedOk(v)) return "値が違います: spd";
  s.spd = v;
  if (!argNum("pit", PITCH_MIN, PITCH_MAX, v)) return "値が違います: pit";
  s.pit = v;
  if (!argNum("eqp", 0, EQ_PRESET_COUNT - 1, v)) return "値が違います: eqp";
  s.eqp = v;
  for (int i = 0; i < FK_SLOTS; i++) s.fk[i] = fk[i];
  for (int i = 0; i < FG_COUNT * PD_SLOTS; i++) s.pd[i / PD_SLOTS][i % PD_SLOTS] = pd[i];
  for (int i = 0; i < EQ_BANDS; i++) s.eqc[i] = eqc[i];

  Preferences p;
  if (!p.begin("settings", false)) return "設定を書けません(NVS)";
  for (int i = 0; i < SET_KEY_COUNT; i++) p.putUChar(SET_KEYS[i].key, s.v[i]);
  p.putBytes("fk", s.fk, sizeof(s.fk));
  p.putBytes("pd", s.pd, sizeof(s.pd));
  p.end();
  Preferences r;
  if (!r.begin("resume", false)) return "音の設定を書けません(NVS)";
  r.putBool("shuf", s.shuf);
  r.putUChar("rep", s.rep);
  r.putUChar("spd", s.spd);
  r.putChar("pit", s.pit);
  r.putUChar("eqp", s.eqp);
  r.putBytes("eqc", s.eqc, sizeof(s.eqc));
  r.end();
  blLevel = BL_LEVELS[s.v[0]];         // 明るさはこの画面にもすぐ
  lcd.setBrightness(blLevel);
  return "";
}

// ---------------- step55: プレイリスト ----------------
const char*  PL_DIR = "/Playlists";    // 音楽のプログラムの PLAYLIST_DIR と同じ
const size_t PL_MAX_BYTES = 1024 * 1024;   // 受け取る大きさの上限(5000 曲 × 200 バイトくらい)
String plPath;                         // 保存している途中のプレイリスト

// 音楽のプログラムが一覧に出す場所(SD の一番上か /Playlists)の .m3u / .m3u8 か
bool plPathOk(const String& p) {
  if (!wifiSafePath(p)) return false;
  String low = p;
  low.toLowerCase();
  if (!low.endsWith(".m3u") && !low.endsWith(".m3u8")) return false;
  int k = p.lastIndexOf('/');
  if (k != 0 && !(k == (int)strlen(PL_DIR) && p.startsWith(String(PL_DIR) + "/"))) return false;
  String base = p.substring(k + 1);
  if (base.length() < 5 || base[0] == '.') return false;
  for (unsigned i = 0; i < base.length(); i++) if (strchr(":*?\"<>|", base[i])) return false;
  return true;
}

// ---------------- step67: ファイル・フォルダの名前を変える・動かす ----------------
const char* const MV_LOCKED[] = { "/wifitool.bin", "/wifitool.old", "/update.bin", "/.catalog", "/.player", "/System Volume Information" };
const char* const MV_SIDE[]   = { ".lrc", ".srt", ".jpg", ".jpeg", ".osu" };   // 曲と同じ名前なら一緒に動かす
const char* const BM_FILE_W   = "/.player/bookmarks.txt";                      // 音楽のプログラムの BM_FILE と同じ
const char* const BM_TMP_W    = "/.player/bookmarks.txt.tmp";

// p が top そのものか、その中か(FAT なので大文字・小文字は区別しない)
bool mvUnder(const String& p, const String& top) {
  if (p.length() < top.length() || !p.substring(0, top.length()).equalsIgnoreCase(top)) return false;
  return p.length() == top.length() || p[top.length()] == '/';
}

bool mvLocked(const String& p) {
  for (const char* t : MV_LOCKED) if (mvUnder(p, t)) return true;
  return false;
}

// ---------------- step69: フォルダを中身ごと消す ----------------
// 中のファイル・フォルダの数と大きさ。開くフォルダは 1 つずつ(まだ見ていないフォルダは名前だけ覚える)
bool rmCount(const String& root, uint32_t& nf, uint32_t& nd, uint64_t& nb) {
  std::vector<String> st;
  st.push_back(root);
  while (!st.empty()) {
    String cur = st.back();
    st.pop_back();
    File d = SD.open(cur);
    if (!d || !d.isDirectory()) { if (d) d.close(); return false; }
    while (true) {
      File e = d.openNextFile();
      if (!e) break;
      if (e.isDirectory()) { nd++; st.push_back(String(e.path())); }
      else { nf++; nb += e.size(); }
      e.close();
      if (((nf + nd) & 63) == 0) delay(1);
    }
    d.close();
  }
  return true;
}

// 中身ごと消す。名前を 32 個ずつ読んでフォルダを閉じてから消す(開いたままのフォルダを増やさない)。
// 中にフォルダがあれば先にそこへ入り、空になったら消して 1 つ上へ戻る。消せない物があれば err に書いて止まる
const int RM_BATCH = 32;
bool rmTree(const String& root, uint32_t& nf, uint32_t& nd, String& err) {
  String cur = root;
  String names[RM_BATCH];
  bool isDir[RM_BATCH];
  uint32_t shown = 0;
  while (true) {
    File d = SD.open(cur);
    if (!d || !d.isDirectory()) { if (d) d.close(); err = "開けません: " + cur; return false; }
    int n = 0;
    while (n < RM_BATCH) {
      File e = d.openNextFile();
      if (!e) break;
      names[n] = e.path();
      isDir[n] = e.isDirectory();
      e.close();
      n++;
    }
    d.close();
    if (n == 0) {                       // 空になった
      if (!SD.rmdir(cur)) { err = "フォルダを消せません: " + cur; return false; }
      nd++;
      if (cur.equalsIgnoreCase(root)) return true;
      cur = mvDirOf(cur);
      continue;
    }
    String sub;
    for (int i = 0; i < n; i++) {
      if (isDir[i]) { if (!sub.length()) sub = names[i]; continue; }
      if (!SD.remove(names[i])) { err = "消せません: " + names[i]; return false; }
      nf++;
      if ((nf & 31) == 0) delay(1);
      if (millis() - shown > 500) { shown = millis(); wifiSetMsg("消しています " + String(nf) + " 個"); }
    }
    if (sub.length()) cur = sub;        // 中のフォルダへ入る
  }
}

// 拡張子(点から。小文字)。無ければ空
String mvExt(const String& p) {
  int d = p.lastIndexOf('.'), s = p.lastIndexOf('/');
  String e = d > s ? p.substring(d) : "";
  e.toLowerCase();
  return e;
}
bool mvIsAudio(const String& p) {      // step97: .m4a、step110: .ogg・.opus・.aif・.aiff・.aifc
  String e = mvExt(p);
  return e == ".mp3" || e == ".wav" || e == ".flac" || e == ".m4a" || e == ".ogg" || e == ".opus" || e == ".aif" || e == ".aiff" || e == ".aifc";
}
bool mvIsList(const String& p)  { String e = mvExt(p); return e == ".m3u" || e == ".m3u8"; }
String mvDirOf(const String& p) { int k = p.lastIndexOf('/'); return k <= 0 ? "/" : p.substring(0, k); }

// from を to に動かしたあとの p。当たらなければ空
String mvRemap(const String& p, const String& from, const String& to) {
  if (!mvUnder(p, from)) return "";
  return to + p.substring(from.length());
}

bool mvRename(const String& from, const String& to) {
  if (from.equalsIgnoreCase(to)) {     // 大文字・小文字だけ変える: FAT では同じ名前なので、別の名前を通す
    String t = to + ".mvtmp";
    if (SD.exists(t) || !SD.rename(from, t)) return false;
    if (SD.rename(t, to)) return true;
    SD.rename(t, from);
    return false;
  }
  return SD.rename(from, to);
}

// 続きの再生の場所を直す。直したら true
bool mvFixResume(const String& from, const String& to) {
  Preferences r;
  if (!r.begin("resume", false)) return false;
  bool hit = false;
  const char* keys[] = { "src", "track", "nxa" };   // step170: nxa
  for (const char* k : keys) {
    if (!r.isKey(k)) continue;
    String np = mvRemap(r.getString(k, ""), from, to);
    if (np.length()) { r.putString(k, np); hit = true; }
  }
  r.end();
  return hit;
}

// しおりの場所を直す(音楽のプログラムと同じく .tmp に書いてから入れ替える)。直した数、書けなければ -1
int mvFixBookmarks(const String& from, const String& to) {
  if (!SD.exists(BM_FILE_W) && SD.exists(BM_TMP_W)) SD.rename(BM_TMP_W, BM_FILE_W);
  File in = SD.open(BM_FILE_W);
  if (!in) return 0;
  String out;
  int n = 0;
  while (in.available()) {
    String line = in.readStringUntil('\n');
    if (line.endsWith("\r")) line.remove(line.length() - 1);
    if (!line.length()) continue;
    int tab = line.indexOf('\t');
    if (tab > 0) {
      String np = mvRemap(line.substring(tab + 1), from, to);
      if (np.length()) { line = line.substring(0, tab + 1) + np; n++; }
    }
    out += line;
    out += '\n';
  }
  in.close();
  if (!n) return 0;
  SD.remove(BM_TMP_W);
  File o = SD.open(BM_TMP_W, FILE_WRITE);
  if (!o) return -1;
  bool ok = o.write((const uint8_t*)out.c_str(), out.length()) == out.length();
  o.close();
  if (!ok) { SD.remove(BM_TMP_W); return -1; }
  SD.remove(BM_FILE_W);
  if (!SD.rename(BM_TMP_W, BM_FILE_W)) return -1;   // 音楽のプログラムが次に起きたときに .tmp から戻す
  return n;
}

// step160: 聞いた曲の記録と、その一覧の場所を直す。行は「回数 タブ 場所」か、場所だけ(m3u8)。大きいことがあるのでまとめて読み書きする(PSRAM)
const char* const PLAYED_W[] = { "/.player/played.txt", "/.player/最近聞いた曲.m3u8", "/.player/よく聞く曲.m3u8" };   // 音楽のプログラムの HIST_xxx と同じ
int mvFixPlayed(const String& from, const String& to) {
  int total = 0;
  for (const char* file : PLAYED_W) {
    String tmp = String(file) + ".tmp";
    if (!SD.exists(file)) {
      if (!SD.exists(tmp)) continue;
      SD.rename(tmp, file);
    }
    File in = SD.open(file);
    if (!in) { total = -1; continue; }
    size_t size = in.size();
    char* buf = size <= 2 * 1024 * 1024 ? (char*)heap_caps_malloc(size + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : nullptr;
    size_t got = 0;
    while (buf && got < size) { int n = in.read((uint8_t*)buf + got, size - got); if (n <= 0) break; got += n; }
    in.close();
    if (!buf || got != size) { free(buf); total = -1; continue; }
    buf[size] = 0;
    // 当たる行の数を先に数える(ふつうは 0 なので、書かずに終わる)
    auto pathOf = [&](char* p) { char* t = strchr(p, '\t'); return t ? t + 1 : p; };
    auto hit = [&](const char* p) { return strncasecmp(p, from.c_str(), from.length()) == 0 && (p[from.length()] == 0 || p[from.length()] == '/'); };
    int n = 0;
    File o;
    bool ok = true;
    for (int pass = 0; pass < 2 && ok; pass++) {
      if (pass == 1) {
        if (!n) break;
        SD.remove(tmp);
        o = SD.open(tmp, FILE_WRITE);
        if (!o) { ok = false; break; }
      }
      String out;
      out.reserve(9000);
      for (char* p = buf; p < buf + size && ok;) {
        char* e = (char*)memchr(p, pass ? 0 : '\n', buf + size - p);   // 1回目に改行を 0 に変えてある
        if (e) *e = 0; else e = buf + size;
        char* q = pathOf(p);
        bool h = hit(q);
        if (pass == 0) n += h;
        else {
          if (h) { char c = *q; *q = 0; out += p; *q = c; out += to; out += q + from.length(); }
          else out += p;
          out += '\n';
          if (out.length() > 8000) { ok = o.write((const uint8_t*)out.c_str(), out.length()) == out.length(); out = ""; }
        }
        p = e + 1;
      }
      if (pass == 1 && ok && out.length()) ok = o.write((const uint8_t*)out.c_str(), out.length()) == out.length();
    }
    if (o) o.close();
    free(buf);
    if (!n) continue;
    if (ok) { SD.remove(file); ok = SD.rename(tmp, file); }
    else SD.remove(tmp);
    if (!ok) total = -1;
    else if (total >= 0 && file == PLAYED_W[0]) total += n;
  }
  return total;
}

// ---------------- step159: インターネットから更新 ----------------
extern const uint8_t netCrtStart[] asm("_binary_x509_crt_bundle_start");   // IDF に入っている証明書の一覧
extern const uint8_t netCrtEnd[]   asm("_binary_x509_crt_bundle_end");
const char* const NET_API      = "https://api.github.com/repos/YukichiDestroyer/esp32-music-player/releases/latest";
const char* const NET_DL       = "https://github.com/YukichiDestroyer/esp32-music-player/releases/download/";   // ここから始まる場所だけ取りに行く
const char* const NET_TOOL     = "/wifitool.bin";
const char* const NET_TOOL_OLD = "/wifitool.old";       // 音楽のプログラムの WIFI_TOOL_OLD と同じ
const char* const NET_FILE[2]  = { "/.player/net_music.bin", "/.player/net_tool.bin" };
const char* const NET_WHAT[2]  = { "音楽のプログラム", "Wi-Fi ツール" };
const size_t   NET_JSON_MAX = 256 * 1024;       // Releases の返事(説明の文も入っている)
const size_t   NET_BUF      = 32 * 1024;
const uint32_t NET_STALL_MS = 20000;            // 何も届かなければやめる
enum { NET_IDLE = 0, NET_CHECK, NET_READY, NET_GET, NET_VERIFY, NET_WRITE, NET_DONE, NET_FAIL };   // ページの表と同じ番号

int      netSt = NET_IDLE;
String   netErr, netNote, netTag;
String   netUrl[2], netSha[2];
uint32_t netSize[2] = { 0, 0 };
int      netIdx = 0;                    // 0 = 音楽、1 = Wi-Fi ツール
bool     netOld = false;                // 前に保存したファイルを確かめている(違えば取り直す)
uint32_t netPos = 0, netDataAt = 0, netT0 = 0, netShownAt = 0;
size_t   netFill = 0;
uint8_t* netBuf = nullptr;
File     netF;
NetworkClientSecure* netTls = nullptr;
HTTPClient* netHttp = nullptr;
mbedtls_sha256_context netShaCtx;
bool     netShaOn = false;

// JSON を読むための小さな道具(文字列の中の " は必ず \" なので、ここで見分ける)
const char* jsWs(const char* p) { while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') p++; return p; }
const char* jsStrEnd(const char* p) {    // p は始まりの "。終わりの " の次を返す
  for (p++; *p; p++) {
    if (*p == '\\') { if (!p[1]) return nullptr; p++; }
    else if (*p == '"') return p + 1;
  }
  return nullptr;
}
const char* jsSkip(const char* p) {      // 値を 1つ飛ばす
  p = jsWs(p);
  if (*p == '"') return jsStrEnd(p);
  if (*p == '{' || *p == '[') {
    int depth = 0;
    while (*p) {
      if (*p == '"') { p = jsStrEnd(p); if (!p) return nullptr; continue; }
      if (*p == '{' || *p == '[') depth++;
      else if (*p == '}' || *p == ']') { if (--depth == 0) return p + 1; }
      p++;
    }
    return nullptr;
  }
  const char* s = p;
  while (*p && !strchr(",]} \r\n\t", *p)) p++;
  return p > s ? p : nullptr;
}
const char* jsGet(const char* obj, const char* key) {   // { } の中の key の値の始まり
  if (!obj) return nullptr;
  const char* p = jsWs(obj);
  if (*p != '{') return nullptr;
  p = jsWs(p + 1);
  size_t kl = strlen(key);
  while (*p == '"') {
    const char* ks = p + 1;
    const char* ke = jsStrEnd(p);
    if (!ke) return nullptr;
    p = jsWs(ke);
    if (*p != ':') return nullptr;
    p = jsWs(p + 1);
    if ((size_t)(ke - 1 - ks) == kl && memcmp(ks, key, kl) == 0) return p;
    p = jsSkip(p);
    if (!p) return nullptr;
    p = jsWs(p);
    if (*p != ',') return nullptr;
    p = jsWs(p + 1);
  }
  return nullptr;
}
String jsText(const char* v) {           // 文字列の中身。\/ のほかの \ があれば空(名前・場所には無いはず)
  String o;
  if (!v || *v != '"') return o;
  for (const char* p = v + 1; *p && *p != '"'; p++) {
    if (*p == '\\') { if (p[1] != '/') return String(); p++; }
    o += *p;
    if (o.length() > 400) return String();
  }
  return o;
}

void netClose() {
  if (netHttp) { netHttp->end(); delete netHttp; netHttp = nullptr; }
  if (netTls) { netTls->stop(); delete netTls; netTls = nullptr; }
}

void netFail(const String& why) {
  netClose();
  if (netF) netF.close();
  if (netShaOn) { mbedtls_sha256_free(&netShaCtx); netShaOn = false; }
  if (netFlash) { Update.abort(); netFlash = false; musicBroken = true; }   // 書いている途中: 保存したファイルは残っているので、もう一度「更新する」で直せる
  netBusy = false;
  netErr = why;
  netSt = NET_FAIL;
  Serial.printf("[更新] 失敗: %s\n", why.c_str());
  wifiSetMsg("更新の失敗: " + why);
}

// 1か所につないで返事の番号をもらう。別の場所へ回されたら(30x)、その場所を next に入れる。だめなら netErr
int netOpenOne(const String& url, bool api, String& next) {
  netClose();
  netTls = new NetworkClientSecure();
  netHttp = new HTTPClient();
  netTls->setCACertBundle(netCrtStart, netCrtEnd - netCrtStart);
  netTls->setHandshakeTimeout(20);
  netHttp->setReuse(false);
  netHttp->setConnectTimeout(10000);
  netHttp->setTimeout(15000);
  netHttp->setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);   // 任せると、つなぎ直すときに証明書の一覧が消える(ssl_client.cpp の stop_ssl_socket)
  netHttp->useHTTP10(api);               // 返事を細切れ(chunked)にさせない
  if (!netHttp->begin(*netTls, url)) { netErr = "場所が読めません"; return 0; }
  if (api) netHttp->addHeader("Accept", "application/vnd.github+json");
  uint32_t t0 = millis();
  int code = netHttp->GET();
  Serial.printf("[更新] 返事 %d(%lu ms) 大きさ %d  内蔵RAMの空き %u 最小 %u\n", code, (unsigned long)(millis() - t0), netHttp->getSize(),
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
  if (code == 200) return code;
  if (code == 301 || code == 302 || code == 303 || code == 307 || code == 308) {
    next = netHttp->getLocation();
    if (next.startsWith("https://")) return code;
    netErr = "GitHub の返事が違います(回された先が https ではない)";
    return 0;
  }
  if (code < 0) {
    char b[100] = "";
    int e = netTls->lastError(b, sizeof(b));
    Serial.printf("[更新] つながらない: %s / TLS %d %s\n", HTTPClient::errorToString(code).c_str(), e, b);
    netErr = "GitHub につながりません(インターネットにつながっているか確かめてください)";
  } else if (code == 403 || code == 429) netErr = "GitHub に続けて聞きすぎました。1時間ほど待ってください";
  else if (code == 404) netErr = "公開版が見つかりません";
  else netErr = "GitHub の返事が違います(" + String(code) + ")";
  return 0;
}

// つないで 200 をもらうまで。GitHub のファイルは別の場所へ回されるので、1回ごとに新しくつないで、証明書も毎回確かめる
bool netOpen(const char* url, bool api) {
  String at = url;
  for (int i = 0; i < 5; i++) {
    String next;
    int code = netOpenOne(at, api, next);
    if (code == 200) return true;
    if (!code) return false;
    int e = next.indexOf('/', 8);
    Serial.printf("[更新] 回された先: %s\n", (e > 0 ? next.substring(0, e) : next).c_str());
    at = next;
  }
  netErr = "GitHub の返事が違います(何度も回される)";
  return false;
}

// Releases の返事から、版と 2つのファイルの場所・大きさ・SHA-256 を取り出す
bool netParse(const char* js) {
  String tag = jsText(jsGet(js, "tag_name"));
  if (!tag.length() || tag.length() > 24) { netErr = "公開版の名前が読めません"; return false; }
  for (char c : tag) if (!isalnum((unsigned char)c) && c != '.' && c != '-' && c != '_') { netErr = "公開版の名前が読めません"; return false; }
  const char* p = jsGet(js, "assets");
  if (!p || *p != '[') { netErr = "公開版のファイルの一覧が読めません"; return false; }
  const esp_partition_t* part = esp_ota_get_next_update_partition(NULL);
  p = jsWs(p + 1);
  while (*p == '{') {
    String name = jsText(jsGet(p, "name"));
    int i = name == "wifitool.bin" ? 1 : name.startsWith("esp32-music-player") && name.endsWith(".bin") ? 0 : -1;
    if (i >= 0) {
      String url = jsText(jsGet(p, "browser_download_url")), dg = jsText(jsGet(p, "digest"));
      const char* sz = jsGet(p, "size");
      uint32_t size = sz ? strtoul(sz, nullptr, 10) : 0;
      dg.toLowerCase();
      bool ok = url.startsWith(NET_DL) && dg.startsWith("sha256:") && dg.length() == 7 + 64 && size > 100000 && part && size <= part->size;
      if (!ok || netUrl[i].length()) { netErr = "公開版の「" + name + "」の情報が合いません"; return false; }
      netUrl[i] = url;
      netSha[i] = dg.substring(7);
      netSize[i] = size;
    }
    p = jsSkip(p);
    if (!p) { netErr = "公開版の一覧が途中で切れています"; return false; }
    p = jsWs(p);
    if (*p != ',') break;
    p = jsWs(p + 1);
  }
  for (int i = 0; i < 2; i++) if (!netUrl[i].length()) { netErr = String("公開版に ") + NET_WHAT[i] + " がありません"; return false; }
  netTag = tag;
  return true;
}

// 最新版を確認(つないで読み終わるまで数秒 loop を止める)
void netCheck() {
  netTag = netErr = netNote = "";
  for (int i = 0; i < 2; i++) { netUrl[i] = netSha[i] = ""; netSize[i] = 0; }
  bool ok = netOpen(NET_API, true);
  if (ok) {
    char* js = (char*)heap_caps_malloc(NET_JSON_MAX + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!js) { netErr = "メモリが足りません"; ok = false; }
    size_t n = 0;
    int want = netHttp->getSize();
    uint32_t last = millis();
    while (ok) {
      if (want >= 0 && n >= (size_t)want) break;
      int av = netTls->available();
      if (av > 0) {
        if (n >= NET_JSON_MAX) { netErr = "GitHub の返事が大きすぎます"; ok = false; break; }
        size_t c = (size_t)av < NET_JSON_MAX - n ? (size_t)av : NET_JSON_MAX - n;
        int r = netTls->read((uint8_t*)js + n, c);
        if (r > 0) { n += r; last = millis(); }
      } else if (!netTls->connected()) {
        if (want >= 0) { netErr = "途中で切れました"; ok = false; }
        break;
      } else delay(5);
      if (millis() - last > NET_STALL_MS) { netErr = "返事が途中で止まりました"; ok = false; }
    }
    if (ok) { js[n] = 0; ok = netParse(js); }
    if (js) free(js);
  }
  netClose();
  wifiTouch();
  netSt = ok ? NET_READY : NET_FAIL;
  if (ok) {
    Serial.printf("[更新] 公開版 %s: 音楽 %u バイト・Wi-Fi ツール %u バイト。今は %s・%s\n", netTag.c_str(), (unsigned)netSize[0], (unsigned)netSize[1],
                  musicVersion().c_str(), TOOL_VERSION);
    wifiSetMsg("公開されている版: " + netTag);
  } else {
    Serial.printf("[更新] 確認できません: %s\n", netErr.c_str());
    wifiSetMsg("最新版を確認できませんでした");
  }
}

String netNoHome() {
  if (!homeMode) return "家の Wi-Fi につないだときだけ使えます";
  if (WiFi.status() != WL_CONNECTED) return "家の Wi-Fi が切れています";
  return "";
}

String netAskCheck() {
  String e = netNoHome();
  if (e.length()) return e;
  if (netBusy || netSt == NET_CHECK || netSt == NET_DONE) return "更新の途中です";
  netSt = NET_CHECK;                     // つなぐのは loop の netStep(先にページへ返事をする)
  wifiSetMsg("最新版を確認しています");
  return "";
}

void netVerifyBegin();

// 更新を始める。断るときは理由を返す
String netStart(const String& tag) {
  String e = netNoHome();
  if (e.length()) return e;
  if (!sdOk) return "SD カードが読めません";
  if (upBusy || fwBusy || netBusy || netSt == NET_CHECK || netSt == NET_DONE) return "ほかの作業の途中です";
  if (!netTag.length() || tag != netTag) return "先に「最新版を確認」を押してください";
  if (batteryPresent() && !usbPowered() && batPct < FW_MIN_BAT) return "電池が少ないので更新しません(30% から)";
  if (!netBuf) netBuf = (uint8_t*)heap_caps_malloc(NET_BUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!netBuf) return "メモリが足りません";
  if (!SD.exists("/.player") && !SD.mkdir("/.player")) return "SD に書けません";
  netErr = netNote = "";
  netBusy = true;
  netIdx = 0;
  netT0 = millis();
  Serial.printf("[更新] %s への更新を始めます(今は %s)\n", netTag.c_str(), musicVersion().c_str());
  netVerifyBegin();
  return "";
}

void netGetBegin() {
  netSt = NET_GET;
  netPos = 0;
  netFill = 0;
  wifiSetMsg(String(NET_WHAT[netIdx]) + "を取りに行っています");
  wifiDrawStatus();
  if (!netOpen(netUrl[netIdx].c_str(), false)) { netFail(netErr); return; }
  if (netHttp->getSize() >= 0 && (uint32_t)netHttp->getSize() != netSize[netIdx]) { netFail("ファイルの大きさが違います"); return; }
  SD.remove(NET_FILE[netIdx]);
  netF = SD.open(NET_FILE[netIdx], FILE_WRITE);
  if (!netF) { netFail("SD に書けません"); return; }
  netDataAt = millis();
}

// 保存したファイルを確かめ始める。無い・大きさが違うなら取りに行く
void netVerifyBegin() {
  netOld = netSt != NET_GET;             // 今取ったものではない(前の残り)
  uint32_t size = 0;
  if (SD.exists(NET_FILE[netIdx])) {
    netF = SD.open(NET_FILE[netIdx]);
    if (netF) size = netF.size();
  }
  if (size != netSize[netIdx]) {
    if (netF) netF.close();
    if (netOld) netGetBegin();
    else netFail("SD に正しく書けませんでした(空きを確かめてください)");
    return;
  }
  netSt = NET_VERIFY;
  netPos = 0;
  mbedtls_sha256_init(&netShaCtx);
  mbedtls_sha256_starts(&netShaCtx, 0);
  netShaOn = true;
  wifiSetMsg(String(NET_WHAT[netIdx]) + "を確かめています");
}

void netWriteBegin() {
  netF = SD.open(NET_FILE[0]);
  if (!netF || netF.size() != netSize[0]) { netFail("保存したファイルが読めません"); return; }
  if (!Update.begin(netSize[0], U_FLASH)) { netFail(String("始められません: ") + Update.errorString()); return; }
  netFlash = true;                       // ここから先で止まると、音楽のプログラムは書き直しが要る
  netSt = NET_WRITE;
  netPos = 0;
  wifiSetMsg("書いています。電源を切らないで");
}

// wifitool.bin を入れ替える。だめでも音楽のプログラムは新しくなっているので、知らせて終わる
void netSwapTool() {
  bool had = SD.exists(NET_TOOL);
  SD.remove(NET_TOOL_OLD);
  bool ok = !had || SD.rename(NET_TOOL, NET_TOOL_OLD);
  if (ok && !SD.rename(NET_FILE[1], NET_TOOL)) {
    ok = false;
    if (had) SD.rename(NET_TOOL_OLD, NET_TOOL);
  }
  if (ok) { SD.remove(NET_TOOL_OLD); SD.remove(NET_FILE[0]); }
  else netNote = "音楽のプログラムは更新しましたが、SD の wifitool.bin を入れ替えられませんでした。PC で入れ替えてください";
  Serial.printf("[更新] wifitool.bin の入れ替え: %s\n", ok ? "OK" : "できません");
}

void netShow(const char* what) {
  if (millis() - netShownAt < 1000) return;
  netShownAt = millis();
  wifiSetMsg(String(what) + " " + String((unsigned)((uint64_t)netPos * 100 / netSize[netSt == NET_WRITE ? 0 : netIdx])) + "%");
}

// loop から毎回。1回は短く(ページの返事・ボタンを待たせない)
void netStep() {
  if (netSt == NET_CHECK) { wifiDrawStatus(); netCheck(); return; }
  if (!netBusy) return;
  wifiTouch();
  if (netSt == NET_GET) {
    uint32_t t0 = millis(), size = netSize[netIdx];
    while (netPos < size && millis() - t0 < 40) {
      int av = netTls->available();
      if (av <= 0) {
        if (!netTls->connected()) { netFail("途中で切れました。もう一度「更新する」を押してください"); return; }
        if (millis() - netDataAt > NET_STALL_MS) { netFail("通信が止まりました。もう一度「更新する」を押してください"); return; }
        break;
      }
      size_t c = NET_BUF - netFill;
      if (c > (size_t)av) c = av;
      if (c > size - netPos) c = size - netPos;
      int r = netTls->read(netBuf + netFill, c);
      if (r <= 0) break;
      netFill += r;
      netPos += r;
      netDataAt = millis();
      if (netFill == NET_BUF || netPos == size) {
        if (netF.write(netBuf, netFill) != netFill) { netFail("SD に書けません(いっぱい?)"); return; }
        netFill = 0;
      }
    }
    netShow(netIdx ? "Wi-Fi ツールを受け取り中" : "音楽のプログラムを受け取り中");
    if (netPos < size) return;
    netF.close();
    netClose();
    Serial.printf("[更新] %s: %u バイトを SD に保存しました(始めてから %lu ms)\n", NET_WHAT[netIdx], (unsigned)size, (unsigned long)(millis() - netT0));
    netVerifyBegin();
    return;
  }
  if (netSt == NET_VERIFY || netSt == NET_WRITE) {
    uint32_t size = netSize[netSt == NET_WRITE ? 0 : netIdx];
    size_t want = size - netPos < NET_BUF ? size - netPos : NET_BUF;
    int n = netF.read(netBuf, want);
    if (n != (int)want) { netFail("SD が読めません"); return; }
    if (netSt == NET_WRITE) {
      if (Update.write(netBuf, n) != (size_t)n) { netFail(String("書けません: ") + Update.errorString()); return; }
      netPos += n;
      netShow("書いています");
      if (netPos < size) return;
      netF.close();
      if (!Update.end()) { netFail(String("確かめられません: ") + Update.errorString()); return; }
      netFlash = false;
      musicBroken = false;
      netSwapTool();
      netBusy = false;
      netSt = NET_DONE;
      Serial.printf("[更新] 終わりました(全部で %lu ms)。再起動します\n", (unsigned long)(millis() - netT0));
      wifiSetMsg("更新しました。再起動します");
      wifiQuitAt = millis() + (netNote.length() ? 10000 : 4000);   // ページが結果を聞きに来るのを待つ
      wifiQuitWhy = "ソフトを更新しました";
      return;
    }
    if (netPos == 0) {                   // 頭の印(0xE9 と、32バイト目のプログラムの説明)
      esp_app_desc_t d;
      memcpy(&d, netBuf + 32, sizeof(d));
      if (netBuf[0] != 0xE9 || d.magic_word != ESP_APP_DESC_MAGIC_WORD) { netF.close(); SD.remove(NET_FILE[netIdx]); netFail("プログラムではありません"); return; }
    }
    mbedtls_sha256_update(&netShaCtx, netBuf, n);
    netPos += n;
    netShow("確かめています");
    if (netPos < size) return;
    uint8_t h[32];
    char hex[65];
    mbedtls_sha256_finish(&netShaCtx, h);
    mbedtls_sha256_free(&netShaCtx);
    netShaOn = false;
    netF.close();
    for (int i = 0; i < 32; i++) snprintf(hex + i * 2, 3, "%02x", h[i]);
    bool ok = netSha[netIdx] == hex;
    Serial.printf("[更新] %s の SHA-256: %s%s\n", NET_WHAT[netIdx], ok ? "合っている" : "違う", netOld ? "(前に保存したもの)" : "");
    if (!ok) {
      SD.remove(NET_FILE[netIdx]);
      if (netOld) netGetBegin();         // 前の版の残りなど
      else netFail("受け取ったファイルが壊れています。もう一度「更新する」を押してください");
      return;
    }
    if (netIdx == 0) { netIdx = 1; netVerifyBegin(); }
    else netWriteBegin();
  }
}

String netJson() {
  char b[200];
  uint32_t size = netSize[netSt == NET_WRITE ? 0 : netIdx];
  int pct = netBusy && size ? (int)((uint64_t)netPos * 100 / size) : 0;
  snprintf(b, sizeof(b), "{\"st\":%d,\"home\":%d,\"broken\":%d,\"i\":%d,\"pct\":%d,\"size\":%lu,", netSt, netNoHome().length() ? 0 : 1, musicBroken ? 1 : 0,
           netIdx, pct, (unsigned long)(netSize[0] + netSize[1]));
  return String(b) + "\"tag\":\"" + netTag + "\",\"cur\":\"" + jsonEsc(musicVersion().c_str()) + "\",\"err\":\"" + jsonEsc(netErr.c_str()) +
         "\",\"note\":\"" + jsonEsc(netNote.c_str()) + "\"}";
}

void wifiRoutes() {
  web->on("/", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    web->send_P(200, "text/html; charset=utf-8", WIFI_HTML);
  });
  web->on("/api/info", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    char b[260], rt[24] = "";
    if (rtcValid) rtcToolText(rt, sizeof(rt));   // step135
    snprintf(b, sizeof(b), "{\"ver\":\"%s\",\"music\":\"%s\",\"broken\":%d,\"total\":%llu,\"bat\":%d,\"rtc\":\"%s\"}", TOOL_VERSION,
             jsonEsc(musicVersion().c_str()).c_str(), musicBroken ? 1 : 0,
             (unsigned long long)(sdOk ? SD.totalBytes() : 0), batteryPresent() ? batPct : -1, rt);
    web->send(200, "application/json", b);
  });
  web->on("/api/time", HTTP_POST, []() {   // step135: ブラウザの時刻で時計を合わせる
    if (!auth()) return;
    wifiTouch();
    String r = rtcFromPage(web->arg("t"));
    web->send(r.startsWith("{\"ok\":1") ? 200 : 400, "application/json", r);
  });
  web->on("/api/space", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    wifiSetMsg("SD の空きを調べています");
    char b[96];
    snprintf(b, sizeof(b), "{\"total\":%llu,\"used\":%llu}", (unsigned long long)SD.totalBytes(), (unsigned long long)SD.usedBytes());
    wifiSetMsg("待っています");
    web->send(200, "application/json", b);
  });
  web->on("/api/list", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    String p = web->arg("path");
    if (!wifiSafePath(p)) { web->send(400, "text/plain", "パスが違います"); return; }
    File d = SD.open(p);
    if (!d || !d.isDirectory()) { web->send(404, "text/plain", "フォルダがありません"); return; }
    web->setContentLength(CONTENT_LENGTH_UNKNOWN);
    web->send(200, "application/json", "");
    String chunk = "[";
    bool first = true;
    while (true) {
      File f = d.openNextFile();
      if (!f) break;
      const char* n = f.name();
      const char* base = strrchr(n, '/');
      base = base ? base + 1 : n;
      chunk += first ? "" : ",";
      first = false;
      chunk += "{\"n\":\"" + jsonEsc(base) + "\",\"d\":" + (f.isDirectory() ? "1" : "0") + ",\"s\":" + String((unsigned long)f.size()) + "}";
      f.close();
      if (chunk.length() > 1200) { web->sendContent(chunk); chunk = ""; }
    }
    d.close();
    chunk += "]";
    web->sendContent(chunk);
    web->sendContent("");
  });
  web->on("/api/dl", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    String p = web->arg("path");
    if (!wifiSafePath(p)) { web->send(400, "text/plain", "パスが違います"); return; }
    File f = SD.open(p);
    if (!f || f.isDirectory()) { web->send(404, "text/plain", "ファイルがありません"); return; }
    wifiSetMsg("渡しています " + String(strrchr(p.c_str(), '/') + 1));
    web->streamFile(f, "application/octet-stream");
    f.close();
    wifiSetMsg("待っています");
  });
  // step124: ファイルの一部(タグを読む)。X-Size にファイルの大きさ
  web->on("/api/part", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    String p = web->arg("path");
    if (!wifiSafePath(p)) { web->send(400, "text/plain", "パスが違います"); return; }
    uint32_t off = strtoul(web->arg("off").c_str(), nullptr, 10), len = strtoul(web->arg("len").c_str(), nullptr, 10);
    if (len == 0 || len > PART_MAX) { web->send(400, "text/plain", "長さが違います"); return; }
    File f = SD.open(p);
    if (!f || f.isDirectory()) { if (f) f.close(); web->send(404, "text/plain", "ファイルがありません"); return; }
    const uint32_t size = f.size();
    if (off > size) off = size;
    if (len > size - off) len = size - off;
    uint8_t* b = (uint8_t*)malloc(4096);
    if (!b || !f.seek(off)) { if (b) free(b); f.close(); web->send(500, "text/plain", "読めません"); return; }
    web->sendHeader("X-Size", String((unsigned long)size));
    web->sendHeader("Cache-Control", "no-store");
    web->setContentLength(len);
    web->send(200, "application/octet-stream", "");
    while (len > 0) {
      size_t n = len < 4096 ? len : 4096;
      size_t r = f.read(b, n);
      if (r == 0) break;
      web->sendContent((const char*)b, r);
      len -= r;
    }
    free(b);
    f.close();
  });
  // step124: 曲のタグを入れ替える(ページの「タグ」)。step125: path = 曲、off・old = 入れ替える所、crc = その所の CRC-32、size = ファイルの大きさ(ページが読んだとき)
  web->on("/api/tag", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (tagErr.length()) web->send(tagErr.startsWith("SD の曲が") ? 409 : 500, "text/plain", tagErr);
    else web->send(200, "text/plain", "ok");
  }, []() {
    HTTPUpload& u = web->upload();
    wifiTouch();
    if (u.status == UPLOAD_FILE_START) {
      tagErr = "";
      tagLen = 0;
      if (!authUpload()) { tagErr = "名前とパスワードが違います"; return; }
      if (!sdOk) { tagErr = "SD カードが読めません"; return; }
      if (upBusy || fwBusy || netBusy) { tagErr = "ほかの作業の途中です"; return; }
      tagPath = web->arg("path");
      tagOff  = strtoul(web->arg("off").c_str(), nullptr, 10);
      tagOld  = strtoul(web->arg("old").c_str(), nullptr, 10);
      tagCrc  = strtoul(web->arg("crc").c_str(), nullptr, 10);
      tagSize = strtoul(web->arg("size").c_str(), nullptr, 10);
      tagOgD  = web->hasArg("ogd") ? web->arg("ogd").toInt() : 0;   // step127
      tagOgS  = strtoul(web->arg("ogs").c_str(), nullptr, 10);
      if (!wifiSafePath(tagPath) || !tagIsSong(tagPath) || mvLocked(tagPath)) { tagErr = "タグを直せる曲ではありません"; return; }
      if (tagOld > TAG_OLD_MAX || !web->hasArg("size") || !tagReadRegions(tagErr)) { tagErr = "頼み方が違います"; return; }
      if (!tagBuf) tagBuf = (uint8_t*)heap_caps_malloc(TAG_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      if (!tagBuf) { tagErr = "メモリが足りません"; return; }
      upBusy = true;                   // 受け取っている間は終わらない
      tagMine = true;
      wifiSetMsg("タグを受け取っています");
    } else if (u.status == UPLOAD_FILE_WRITE) {
      if (tagErr.length() || !tagBuf) return;
      if (tagLen + u.currentSize > TAG_MAX) { tagErr = "タグが大きすぎます(3MB まで)"; return; }
      memcpy(tagBuf + tagLen, u.buf, u.currentSize);
      tagLen += u.currentSize;
    } else if (u.status == UPLOAD_FILE_END) {
      if (tagBuf && !tagErr.length()) {
        uint32_t t0 = millis();
        bool ok = tagApply(tagErr);
        if (ok) catDirty(tagPath);     // step130
        Serial.printf("[Wi-Fi] タグ %s: %d か所 %u から 元 %u → 新 %u バイト、%lu ms %s\n", tagPath.c_str(), tagN, (unsigned)tagROff[0], (unsigned)tagROld[0], (unsigned)tagLen,
                      (unsigned long)(millis() - t0), ok ? "OK" : tagErr.c_str());
        wifiSetMsg(ok ? "タグを書きました " + String(strrchr(tagPath.c_str(), '/') + 1) : "失敗: " + tagErr);
      }
      if (tagBuf) { free(tagBuf); tagBuf = nullptr; }
      if (tagMine) { upBusy = false; tagMine = false; }
    } else if (u.status == UPLOAD_FILE_ABORTED) {
      if (tagBuf) { free(tagBuf); tagBuf = nullptr; }
      if (tagMine) { upBusy = false; tagMine = false; }
      tagErr = "途中で切れました";
      wifiSetMsg("途中で切れました");
    }
  });
  web->on("/api/rm", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    String p = web->arg("path");
    while (p.length() > 1 && p.endsWith("/")) p.remove(p.length() - 1);
    if (!wifiSafePath(p) || p == "/") { web->send(400, "text/plain", "パスが違います"); return; }
    File f = SD.open(p);
    if (!f) { web->send(404, "text/plain", "ありません"); return; }
    bool dir = f.isDirectory();
    f.close();
    if (dir && web->arg("all") == "1") {   // step69: 中身ごと
      if (mvLocked(p)) { web->send(403, "text/plain", "本体が使うフォルダなので消せません"); return; }
      if (upBusy || fwBusy || netBusy) { web->send(409, "text/plain", "ほかの作業の途中です"); return; }
      uint32_t nf = 0, nd = 0;
      String err;
      bool ok = rmTree(p, nf, nd, err);
      wifiTouch();
      Serial.printf("[Wi-Fi] 中身ごと消す %s: ファイル %u 個・フォルダ %u 個 %s\n", p.c_str(), (unsigned)nf, (unsigned)nd, ok ? "消しました" : err.c_str());
      if (nf || nd) catDirty("*");     // step130
      wifiSetMsg(ok ? "消しました " + String(strrchr(p.c_str(), '/') + 1) : "途中で止まりました");
      char b[64];
      snprintf(b, sizeof(b), "{\"f\":%u,\"d\":%u}", (unsigned)nf, (unsigned)nd);
      if (ok) web->send(200, "application/json", b);
      else web->send(500, "text/plain", err + "(ここまでに ファイル " + String(nf) + " 個・フォルダ " + String(nd) + " 個を消しました)");
      return;
    }
    bool ok = dir ? SD.rmdir(p) : SD.remove(p);
    Serial.printf("[Wi-Fi] 消す %s: %s\n", p.c_str(), ok ? "消しました" : "消せません");
    if (ok && (dir || mvIsAudio(p))) catDirty("*");   // step130
    if (ok) { wifiSetMsg("消しました " + String(strrchr(p.c_str(), '/') + 1)); web->send(200, "text/plain", "ok"); }
    else web->send(500, "text/plain", dir ? "中にファイルがあります" : "消せません");
  });
  web->on("/api/count", HTTP_GET, []() {   // step69: 消す前に中の数を聞く
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    String p = web->arg("path");
    while (p.length() > 1 && p.endsWith("/")) p.remove(p.length() - 1);
    if (!wifiSafePath(p)) { web->send(400, "text/plain", "パスが違います"); return; }
    uint32_t nf = 0, nd = 0;
    uint64_t nb = 0;
    if (!rmCount(p, nf, nd, nb)) { web->send(404, "text/plain", "フォルダがありません"); return; }
    char b[96];
    snprintf(b, sizeof(b), "{\"f\":%u,\"d\":%u,\"b\":%llu}", (unsigned)nf, (unsigned)nd, (unsigned long long)nb);
    web->send(200, "application/json", b);
  });
  web->on("/api/mkdir", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    String p = web->arg("path");
    if (!wifiSafePath(p) || p == "/") { web->send(400, "text/plain", "パスが違います"); return; }
    if (SD.exists(p)) { web->send(409, "text/plain", "同じ名前があります"); return; }
    bool ok = SD.mkdir(p);
    Serial.printf("[Wi-Fi] フォルダを作る %s: %s\n", p.c_str(), ok ? "作りました" : "作れません");
    if (ok) web->send(200, "text/plain", "ok"); else web->send(500, "text/plain", "作れません");
  });
  // step67: ファイル・フォルダの名前を変える・動かす。from・to は SD の一番上からのパス
  web->on("/api/mv", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    if (upBusy || fwBusy || netBusy) { web->send(409, "text/plain", "ほかの作業の途中です"); return; }
    String from = web->arg("from"), to = web->arg("to");
    while (from.length() > 1 && from.endsWith("/")) from.remove(from.length() - 1);
    while (to.length() > 1 && to.endsWith("/")) to.remove(to.length() - 1);
    if (!wifiSafePath(from) || !wifiSafePath(to) || from == "/" || to == "/") { web->send(400, "text/plain", "パスが違います"); return; }
    String base = to.substring(to.lastIndexOf('/') + 1), parent = mvDirOf(to);
    if (base.length() == 0 || base[0] == '.' || base.length() > 200) { web->send(400, "text/plain", "名前が違います(空・頭の点・長すぎ)"); return; }
    for (unsigned i = 0; i < base.length(); i++)
      if (strchr(":*?\"<>|", base[i])) { web->send(400, "text/plain", "使えない字があります"); return; }
    if (mvLocked(from) || mvLocked(to)) { web->send(403, "text/plain", "本体が使うファイル・フォルダなので動かせません"); return; }
    if (from == to) { web->send(400, "text/plain", "同じ名前です"); return; }
    File f = SD.open(from);
    if (!f) { web->send(404, "text/plain", "ありません"); return; }
    bool dir = f.isDirectory();
    f.close();
    if (dir && mvUnder(to, from) && !from.equalsIgnoreCase(to)) { web->send(400, "text/plain", "フォルダを自分の中へは動かせません"); return; }
    if (!from.equalsIgnoreCase(to) && SD.exists(to)) { web->send(409, "text/plain", "行き先に同じ名前があります"); return; }
    File pd = SD.open(parent);
    bool pok = pd && pd.isDirectory();
    if (pd) pd.close();
    if (!pok) { web->send(404, "text/plain", "行き先のフォルダがありません"); return; }
    bool sameDir = mvDirOf(from).equalsIgnoreCase(parent);
    if (!dir && mvIsList(from) && !sameDir) {
      web->send(400, "text/plain", "プレイリストは同じフォルダの中で名前を変えるだけです(中の曲の場所がずれるため)");
      return;
    }
    if (!mvRename(from, to)) { web->send(500, "text/plain", "名前を変えられません"); return; }
    int side = 0;
    if (!dir && mvIsAudio(from)) {     // 同じ名前の歌詞・画像・譜面も一緒に
      String ef = mvExt(from), et = mvExt(to);
      String sf = from.substring(0, from.length() - ef.length()), st = to.substring(0, to.length() - et.length());
      for (const char* x : MV_SIDE) {
        String a = sf + x, b = st + x;
        if (!SD.exists(a)) continue;
        bool free = a.equalsIgnoreCase(b) ? a != b : !SD.exists(b);
        if (free && mvRename(a, b)) side++;
      }
    }
    if (dir || mvIsAudio(from)) catDirty("*");   // step130
    bool res = mvFixResume(from, to);
    int bm = mvFixBookmarks(from, to);
    int pl = mvFixPlayed(from, to);    // step160
    if (pl) Serial.printf("[Wi-Fi] 聞いた曲の記録: %d 行直しました\n", pl);
    Serial.printf("[Wi-Fi] %s: %s → %s(一緒に %d 個、続きの再生 %s、しおり %d)\n", sameDir ? "名前を変える" : "動かす",
                  from.c_str(), to.c_str(), side, res ? "直した" : "そのまま", bm);
    wifiSetMsg((sameDir ? "名前を変えました " : "動かしました ") + base);
    char b[80];
    snprintf(b, sizeof(b), "{\"side\":%d,\"res\":%d,\"bm\":%d}", side, res ? 1 : 0, bm);
    web->send(200, "application/json", b);
  });
  web->on("/api/exit", HTTP_POST, []() {
    if (!auth()) return;
    if (musicBroken) { web->send(500, "text/plain", "音楽のプログラムが壊れているので戻れません。先に更新してください"); return; }
    if (netBusy) { web->send(409, "text/plain", "更新の途中です"); return; }   // step159
    web->send(200, "text/plain", "ok");
    wifiQuitAt = millis() + 500;
    wifiQuitWhy = "スマホから終わった";
  });

  // step53: 家の Wi-Fi
  web->on("/api/home", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    String j = "{\"mode\":\"";
    j += homeMode ? "home" : "ap";
    j += "\",\"saved\":\"" + jsonEsc(homeSsid.c_str()) + "\",\"ip\":\"" + wifiIpText() + "\",\"name\":\"" + HOME_NAME +
         ".local\",\"testing\":" + (homeTest ? "1" : "0") + ",\"note\":\"" + jsonEsc(homeNote.c_str()) + "\"}";
    web->send(200, "application/json", j);
  });
  web->on("/api/scan", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    if (homeTest) { web->send(409, "text/plain", "確かめている途中です"); return; }
    wifiSetMsg("まわりの Wi-Fi を探しています");
    int n = WiFi.scanNetworks();       // 3秒くらい
    String j = "[";
    int cnt = 0;
    for (int i = 0; i < n && cnt < 30; i++) {
      String s = WiFi.SSID(i);
      if (s.length() == 0) continue;
      bool dup = false;                // 同じ名前(中継器など)は強い方だけ
      for (int k = 0; k < i; k++) if (WiFi.SSID(k) == s) { dup = true; break; }
      if (dup) continue;
      j += cnt++ ? "," : "";
      j += "{\"s\":\"" + jsonEsc(s.c_str()) + "\",\"r\":" + String(WiFi.RSSI(i)) + ",\"o\":" +
           (WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "1" : "0") + "}";
    }
    j += "]";
    WiFi.scanDelete();
    Serial.printf("[Wi-Fi] まわりの Wi-Fi: %d\n", n);
    wifiSetMsg("待っています");
    web->send(200, "application/json", j);
  });
  // 名前とパスワードを受け取り、loop の中で実際につないで確かめる(つながったら覚える)。すぐに返事をする
  web->on("/api/home/set", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (homeMode) { web->send(409, "text/plain", "家の Wi-Fi につないでいる間は変えられません。先に「忘れる」"); return; }
    if (homeTest) { web->send(409, "text/plain", "確かめている途中です"); return; }
    String s = web->arg("ssid"), p = web->arg("pw");
    if (s.length() == 0 || s.length() > 32 || p.length() > 63 || (p.length() > 0 && p.length() < 8)) {
      web->send(400, "text/plain", "名前かパスワードの長さが違います(パスワードは 8〜63 文字)");
      return;
    }
    homeTestSsid = s;
    homeTestPw = p;
    homeTest = 1;
    homeNote = "「" + s + "」につないで確かめています…";
    web->send(200, "text/plain", "ok");
  });
  web->on("/api/home/forget", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    Preferences pr;
    if (pr.begin("wifi", false)) { pr.remove("hs"); pr.remove("hp"); pr.end(); }
    Serial.printf("[Wi-Fi] 家の Wi-Fi「%s」を忘れました\n", homeSsid.c_str());
    homeSsid = homePw = "";
    homeNote = homeMode ? "忘れました。次に Wi-Fi モードに入ると、本体が Wi-Fi を出します" : "忘れました";
    web->send(200, "text/plain", "ok");
  });
  // 覚えたあと、Wi-Fi ツールのまま起き直す(家の Wi-Fi で入り直す)
  web->on("/api/restart", HTTP_POST, []() {
    if (!auth()) return;
    if (upBusy || fwBusy || netBusy || homeTest) { web->send(409, "text/plain", "途中です"); return; }
    web->send(200, "text/plain", "ok");
    Serial.println("[Wi-Fi] Wi-Fi ツールのまま起き直します");
    delay(300);
    if (sdOk) SD.end();
    WiFi.disconnect(true);
    ESP.restart();                     // 起きる場所はまだ Wi-Fi ツール
  });

  // step54: 設定
  web->on("/api/settings", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    web->send(200, "application/json", settingsJson());
  });
  web->on("/api/settings", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    String e = settingsWrite();
    if (e.length()) {
      Serial.printf("[Wi-Fi] 設定を書きませんでした: %s\n", e.c_str());
      web->send(400, "text/plain", e);
      return;
    }
    Serial.printf("[Wi-Fi] 設定を書きました: %s\n", settingsJson().c_str());
    wifiSetMsg("設定を変えました(終わると効きます)");
    web->send(200, "text/plain", "ok");
  });

  // 曲などを受け取る: dir のフォルダに、名前.part で書いてから名前を変える(途中で切れても半分のファイルを残さない)
  web->on("/api/up", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (upErr.length()) web->send(500, "text/plain", upErr);
    else web->send(200, "text/plain", "ok");
  }, []() {
    HTTPUpload& u = web->upload();
    wifiTouch();
    if (u.status == UPLOAD_FILE_START) {
      upErr = "";
      upBytes = upFill = 0;
      if (!authUpload()) { upErr = "名前とパスワードが違います"; return; }
      if (!sdOk) { upErr = "SD カードが読めません"; return; }
      if (netBusy) { upErr = "更新の途中です"; return; }   // step159
      String dir = web->arg("dir");
      String name = u.filename;
      int k = name.lastIndexOf('/');
      if (k < 0) k = name.lastIndexOf('\\');
      if (k >= 0) name = name.substring(k + 1);
      if (!dir.endsWith("/")) dir += "/";
      upPath = dir + name;
      if (name.length() == 0 || !wifiSafePath(upPath)) { upErr = "名前が違います"; return; }
      if (!upBuf) upBuf = (uint8_t*)heap_caps_malloc(WIFI_UPBUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      if (!upBuf) { upErr = "メモリが足りません"; return; }
      String part = upPath + ".part";
      SD.remove(part);
      upFile = SD.open(part, FILE_WRITE);
      if (!upFile) { upErr = "SD に書けません(フォルダが無い?)"; return; }
      upBusy = true;
      upShownAt = 0;
      Serial.printf("[Wi-Fi] 受け取り始め: %s\n", upPath.c_str());
    } else if (u.status == UPLOAD_FILE_WRITE) {
      if (upErr.length() || !upFile) return;
      size_t n = u.currentSize, off = 0;
      while (n > 0) {
        size_t c = WIFI_UPBUF - upFill < n ? WIFI_UPBUF - upFill : n;
        memcpy(upBuf + upFill, u.buf + off, c);
        upFill += c; off += c; n -= c;
        if (upFill == WIFI_UPBUF && !upFlush()) { upErr = "SD に書けません(いっぱい?)"; break; }
      }
      upBytes += u.currentSize;
      if (millis() - upShownAt > 500) {
        upShownAt = millis();
        wifiSetMsg("受け取り中 " + bytesText(upBytes));
      }
    } else if (u.status == UPLOAD_FILE_END) {
      if (!upErr.length() && !upFlush()) upErr = "SD に書けません(いっぱい?)";
      if (upFile) upFile.close();
      String part = upPath + ".part";
      if (upErr.length()) { if (sdOk) SD.remove(part); }
      else {
        bool over = SD.exists(upPath);
        if (over) SD.remove(upPath);
        if (!SD.rename(part, upPath)) { upErr = "名前を変えられません"; SD.remove(part); }
        else if (mvIsAudio(upPath)) catDirty(over ? upPath : String("*"));   // step130: 上書きした曲は読み直す、新しい曲は作り直すだけ
      }
      upBusy = false;
      Serial.printf("[Wi-Fi] 受け取り終わり: %s %u バイト %s\n", upPath.c_str(), (unsigned)upBytes, upErr.length() ? upErr.c_str() : "OK");
      wifiSetMsg(upErr.length() ? "失敗: " + upErr : "受け取りました " + bytesText(upBytes));
    } else if (u.status == UPLOAD_FILE_ABORTED) {
      if (upFile) upFile.close();
      if (sdOk) SD.remove(upPath + ".part");
      upBusy = false;
      upErr = "途中で切れました";
      wifiSetMsg("途中で切れました");
    }
  });

  // step55: プレイリストを保存する。名前.tmp に全部書けてから、元と入れ替える
  web->on("/api/pl/save", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (upErr.length()) web->send(upErr.startsWith("同じ名前") ? 409 : 500, "text/plain", upErr);
    else web->send(200, "text/plain", "ok");
  }, []() {
    HTTPUpload& u = web->upload();
    wifiTouch();
    if (u.status == UPLOAD_FILE_START) {
      upErr = "";
      upBytes = upFill = 0;
      if (!authUpload()) { upErr = "名前とパスワードが違います"; return; }
      if (!sdOk) { upErr = "SD カードが読めません"; return; }
      if (upBusy || netBusy) { upErr = "ほかのファイルを受け取っている途中です"; return; }
      plPath = web->arg("path");
      if (!plPathOk(plPath)) { upErr = "プレイリストの名前か場所が違います"; return; }
      String tmp = plPath + ".tmp";
      if (!SD.exists(plPath) && SD.exists(tmp)) SD.rename(tmp, plPath);   // 前の保存が途中で止まっていたら、先に元へ戻す
      if (web->arg("new") == "1" && SD.exists(plPath)) { upErr = "同じ名前のプレイリストがあります"; return; }
      if (plPath.startsWith(String(PL_DIR) + "/") && !SD.exists(PL_DIR) && !SD.mkdir(PL_DIR)) { upErr = "フォルダを作れません"; return; }
      if (!upBuf) upBuf = (uint8_t*)heap_caps_malloc(WIFI_UPBUF, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      if (!upBuf) { upErr = "メモリが足りません"; return; }
      SD.remove(tmp);
      upFile = SD.open(tmp, FILE_WRITE);
      if (!upFile) { upErr = "SD に書けません"; return; }
      upBusy = true;
    } else if (u.status == UPLOAD_FILE_WRITE) {
      if (upErr.length() || !upFile) return;
      if (upBytes + u.currentSize > PL_MAX_BYTES) { upErr = "プレイリストが大きすぎます"; return; }
      size_t n = u.currentSize, off = 0;
      while (n > 0) {
        size_t c = WIFI_UPBUF - upFill < n ? WIFI_UPBUF - upFill : n;
        memcpy(upBuf + upFill, u.buf + off, c);
        upFill += c; off += c; n -= c;
        if (upFill == WIFI_UPBUF && !upFlush()) { upErr = "SD に書けません(いっぱい?)"; break; }
      }
      upBytes += u.currentSize;
    } else if (u.status == UPLOAD_FILE_END) {
      if (!upFile) return;             // 始めるときに断った(upErr に理由がある)
      if (!upErr.length() && !upFlush()) upErr = "SD に書けません(いっぱい?)";
      upFile.close();
      upBusy = false;
      String tmp = plPath + ".tmp";
      if (upErr.length()) SD.remove(tmp);   // 元のファイルはそのまま
      else if (SD.exists(plPath) && !SD.remove(plPath)) { SD.remove(tmp); upErr = "元のファイルを置き換えられません"; }
      else if (!SD.rename(tmp, plPath)) upErr = "名前を変えられません(次に読むときに元に戻します)";
      Serial.printf("[Wi-Fi] プレイリストを保存: %s %u バイト %s\n", plPath.c_str(), (unsigned)upBytes, upErr.length() ? upErr.c_str() : "OK");
      wifiSetMsg(upErr.length() ? "失敗: " + upErr : "プレイリストを保存しました");
    } else if (u.status == UPLOAD_FILE_ABORTED) {
      if (upFile) upFile.close();
      if (sdOk && upBusy) SD.remove(plPath + ".tmp");   // 元のファイルはそのまま
      upBusy = false;
      upErr = "途中で切れました";
      wifiSetMsg("途中で切れました");
    }
  });
  // step55: プレイリストの名前を変える(同じフォルダの中だけ)
  web->on("/api/pl/mv", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (!needSd()) return;
    String from = web->arg("from"), to = web->arg("to");
    if (!plPathOk(from) || !plPathOk(to) || from.lastIndexOf('/') != to.lastIndexOf('/') ||
        !from.startsWith(to.substring(0, to.lastIndexOf('/') + 1))) {
      web->send(400, "text/plain", "名前か場所が違います");
      return;
    }
    if (!SD.exists(from)) { web->send(404, "text/plain", "ありません"); return; }
    if (SD.exists(to)) { web->send(409, "text/plain", "同じ名前のプレイリストがあります"); return; }
    if (!SD.rename(from, to)) { web->send(500, "text/plain", "名前を変えられません"); return; }
    Preferences r;
    if (r.begin("resume", false)) {    // 続きの再生がこのプレイリストなら、新しい名前にする
      if (r.getString("src", "") == from) r.putString("src", to);
      r.end();
    }
    Serial.printf("[Wi-Fi] プレイリストの名前を変えました: %s → %s\n", from.c_str(), to.c_str());
    wifiSetMsg("プレイリストの名前を変えました");
    web->send(200, "text/plain", "ok");
  });

  // 音楽のプログラムを受け取って、音楽のプログラムの場所(使っていない方)にそのまま書く。終わるとそちらで起きる
  web->on("/api/fw", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    if (fwErr.length()) { web->send(500, "text/plain", fwErr); return; }
    web->send(200, "text/plain", "ok");
    musicBroken = false;
    wifiQuitAt = millis() + 1000;
    wifiQuitWhy = "ソフトを更新しました";
  }, []() {
    HTTPUpload& u = web->upload();
    wifiTouch();
    if (u.status == UPLOAD_FILE_START) {
      fwErr = "";
      fwBytes = 0;
      fwBusy = true;
      if (!authUpload()) fwErr = "名前とパスワードが違います";
      else if (netBusy) fwErr = "インターネットから更新している途中です";   // step159
      else if (!esp_ota_get_next_update_partition(NULL)) fwErr = "区切り方が古いので更新できません";
      else if (batteryPresent() && !usbPowered() && batPct < FW_MIN_BAT) fwErr = "電池が少ないので更新しません";   // step134: USB なら気にしない
      else if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) fwErr = String("始められません: ") + Update.errorString();
      Serial.printf("[Wi-Fi] ソフトを受け取り始め: %s %s\n", u.filename.c_str(), fwErr.c_str());
    } else if (u.status == UPLOAD_FILE_WRITE) {
      if (fwErr.length()) return;
      if (fwBytes == 0) {              // 頭を見る: 0xE9 と、32バイト目のプログラムの説明の印
        bool ok = u.currentSize >= 1 && u.buf[0] == 0xE9;
        if (ok && u.currentSize >= 32 + sizeof(esp_app_desc_t)) {
          esp_app_desc_t d;
          memcpy(&d, u.buf + 32, sizeof(d));
          ok = d.magic_word == ESP_APP_DESC_MAGIC_WORD;
        }
        if (!ok) { fwErr = "プログラムではありません"; Update.abort(); return; }
      }
      if (Update.write(u.buf, u.currentSize) != u.currentSize) { fwErr = String("書けません: ") + Update.errorString(); Update.abort(); return; }
      fwBytes += u.currentSize;
      if (millis() - upShownAt > 500) {
        upShownAt = millis();
        wifiSetMsg("ソフトを受け取り中 " + bytesText(fwBytes));
      }
    } else if (u.status == UPLOAD_FILE_END) {
      // 書いている途中で止まると音楽のプログラムが壊れる(このときも Wi-Fi ツールで起きるので、もう一度送れる)
      if (!fwErr.length() && !Update.end(true)) fwErr = String("確かめられません: ") + Update.errorString();
      fwBusy = false;
      if (fwErr.length() && fwBytes > 0) musicBroken = true;
      Serial.printf("[Wi-Fi] ソフトを受け取り終わり: %u バイト %s\n", (unsigned)fwBytes, fwErr.length() ? fwErr.c_str() : "OK");
      wifiSetMsg(fwErr.length() ? "更新の失敗: " + fwErr : "更新しました。再起動します");
    } else if (u.status == UPLOAD_FILE_ABORTED) {
      if (!netBusy) Update.abort();   // step159: インターネットからの更新が使っていれば触らない
      fwBusy = false;
      if (fwBytes > 0) musicBroken = true;
      fwErr = "途中で切れました";
      wifiSetMsg("ソフトが途中で切れました");
    }
  });
  // step159: インターネットから更新
  web->on("/api/net", HTTP_GET, []() {
    if (!auth()) return;
    wifiTouch();
    web->send(200, "application/json", netJson());
  });
  web->on("/api/net/check", HTTP_POST, []() {
    if (!auth()) return;
    wifiTouch();
    String e = netAskCheck();
    web->send(e.length() ? 409 : 200, "text/plain", e.length() ? e : String("ok"));
  });
  web->on("/api/net/update", HTTP_POST, []() {   // tag は、ページで見て決めた版(その間に別の版を確かめていたら断る)
    if (!auth()) return;
    wifiTouch();
    String e = netStart(web->arg("tag"));
    web->send(e.length() ? 409 : 200, "text/plain", e.length() ? e : String("ok"));
  });
  web->onNotFound([]() { web->send(404, "text/plain", "ありません"); });
}

void wifiDrawAll() {
  lcd.setBrightness(blLevel);
  lcd.fillScreen(COL_BG);
  lcd.setTextDatum(top_center);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextColor(COL_TEXT, COL_BG);
  if (homeMode) {                      // step53: 家の Wi-Fi。QR は http://IP/(スマホのカメラで読むと開く)
    lcd.drawString("Wi-Fi モード(家の Wi-Fi)", 120, 2);
    String url = "http://" + WiFi.localIP().toString() + "/";
    int qs = lcdH >= 320 ? 184 : 104;   // step137: 320 なら大きく
    lcd.qrcode(url.c_str(), (240 - qs) / 2, 22, qs);
    int ty = 22 + qs + (lcdH >= 320 ? 4 : 2);   // 字の 1行目(240 なら 128 = 今まで通り)
    lcd.setTextDatum(top_left);
    lcd.setFont(&fonts::lgfxJapanGothic_12);
    lcd.setTextColor(COL_LABEL, COL_BG);
    lcd.drawString("Wi-Fi", 6, ty + 4);
    lcd.drawString("開く", 6, ty + 20);
    lcd.drawString("IP", 6, ty + 36);
    lcd.drawString("名前/パス", 6, ty + 52);
    lcd.setFont(&fonts::lgfxJapanGothic_16);
    lcd.setTextColor(COL_TEXT, COL_BG);
    lcd.drawString(homeSsid, 64, ty + 2);
    lcd.drawString(String(HOME_NAME) + ".local", 64, ty + 18);
    lcd.drawString(WiFi.localIP().toString(), 64, ty + 34);
    lcd.drawString(String(WEB_USER) + " / " + wifiPw, 64, ty + 50);
    wifiMsgDirty = true;
    return;
  }
  lcd.drawString("Wi-Fi モード", 120, 2);
  String qr = "WIFI:T:WPA;S:" + wifiSsid + ";P:" + wifiPw + ";;";
  int qs = lcdH >= 320 ? 192 : 112;     // step137: 320 なら大きく
  lcd.qrcode(qr.c_str(), (240 - qs) / 2, 22, qs);   // スマホのカメラで読むとつながる
  int ty = 22 + qs + 4;                 // 字の 1行目(240 なら 138 = 今まで通り)
  lcd.setTextDatum(top_left);
  lcd.setFont(&fonts::lgfxJapanGothic_12);
  lcd.setTextColor(COL_LABEL, COL_BG);
  lcd.drawString("名前", 6, ty + 2);
  lcd.drawString("パスワード", 6, ty + 20);
  lcd.drawString("開く", 6, ty + 38);
  lcd.setFont(&fonts::lgfxJapanGothic_16);
  lcd.setTextColor(COL_TEXT, COL_BG);
  lcd.drawString(wifiSsid, 70, ty);
  lcd.drawString(wifiPw, 70, ty + 18);
  lcd.drawString("http://" + WiFi.softAPIP().toString(), 70, ty + 36);
  wifiMsgDirty = true;
}

void wifiDrawStatus() {
  static int lastSta = -1, lastMin = -1;
  int sta = homeMode ? (WiFi.status() == WL_CONNECTED ? 1 : 0) : WiFi.softAPgetStationNum();
  uint32_t idle = millis() - wifiLastAct;
  int left = idle >= WIFI_IDLE_MS ? 0 : (int)((WIFI_IDLE_MS - idle + 59999) / 60000);
  if (!wifiMsgDirty && sta == lastSta && left == lastMin) return;
  wifiMsgDirty = false;
  lastSta = sta;
  lastMin = left;
  int sy = lcdH - 44;                   // step137: 下の 2行は画面の下(240 なら 196 = 今まで通り)
  lcd.fillRect(0, sy, 240, 44, COL_BG);
  lcd.setTextDatum(top_left);
  lcd.setFont(&fonts::lgfxJapanGothic_12);
  lcd.setTextColor(musicBroken ? COL_ERR : COL_ACC, COL_BG);
  lcd.drawString(wifiMsg, 6, sy + 2);
  lcd.setTextColor(COL_LABEL, COL_BG);
  char b[64];
  if (homeMode) snprintf(b, sizeof(b), "%s  あと%d分  戻る:終わる", sta ? "家の Wi-Fi" : "家の Wi-Fi が切れた", left);
  else snprintf(b, sizeof(b), "つないでいる %d台  あと%d分  戻る:終わる", sta, left);
  lcd.drawString(b, 6, sy + 24);
}

// 電池を読み(1秒ごと)、なくなれば電源を切る
void updateBattery() {
  static uint32_t lastRead = 0, lowSince = 0, acc = 0;
  static bool low = false, warned = false;
  uint32_t now = millis();
  if (lastRead != 0 && now - lastRead < 1000) return;
  lastRead = now;
  readUsb();                           // step134
  uint32_t mv = readBatteryMv();
  if (acc == 0 || mv < BAT_NONE_MV || batMv < BAT_NONE_MV) acc = mv * 16;
  else acc = acc - acc / 16 + mv;
  batMv = (acc + 8) / 16;
  if (!batteryPresent()) return;
  int p = batteryPercent(batMv);
  if (batPct == 0 || p <= batPct - 2 || p >= batPct + 5 || p == 0) batPct = p;
  if (usbPowered()) { low = false; return; }   // step134: USB の間は電池の低下で切らない
  if (batMv < BAT_OFF_MV) {
    if (!low) { low = true; lowSince = now; }
    if (now - lowSince >= BAT_OFF_SEC * 1000) powerOff("電池がなくなりました");
  } else low = false;
  if (batMv < BAT_WARN_MV && !warned) { warned = true; wifiSetMsg("電池が少なくなりました"); }
  else if (batMv > BAT_WARN_MV + 100) warned = false;
}

// step53: ページから頼まれた家の Wi-Fi を、本体の Wi-Fi を出したまま実際につないで確かめる(つながったら覚える)
void homeTestStep() {
  if (homeTest == 1) {
    Serial.printf("[Wi-Fi] 家の Wi-Fi「%s」を確かめます\n", homeTestSsid.c_str());
    wifiSetMsg("家の Wi-Fi を確かめています");
    WiFi.disconnect(false);
    if (homeTestPw.length()) WiFi.begin(homeTestSsid.c_str(), homeTestPw.c_str()); else WiFi.begin(homeTestSsid.c_str());
    homeTestAt = millis();
    homeTest = 2;
    return;
  }
  if (homeTest != 2) return;
  wl_status_t st = WiFi.status();
  uint32_t t = millis() - homeTestAt;
  bool ok = st == WL_CONNECTED;
  bool failed = t >= HOME_WAIT_MS || (t > 5000 && (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL));
  if (!ok && !failed) return;
  wifiTouch();
  if (ok) {
    String ip = WiFi.localIP().toString();
    Preferences pr;
    if (pr.begin("wifi", false)) { pr.putString("hs", homeTestSsid); pr.putString("hp", homeTestPw); pr.end(); }
    homeSsid = homeTestSsid;
    homePw = homeTestPw;
    homeNote = "「" + homeSsid + "」につながりました(IP " + ip + ")。覚えました。「家の Wi-Fi で入り直す」を押すか、次に Wi-Fi モードに入ると、家の Wi-Fi を使います";
    Serial.printf("[Wi-Fi] 家の Wi-Fi「%s」: つながりました IP %s(%lu ms)。覚えました\n", homeSsid.c_str(), ip.c_str(), (unsigned long)t);
  } else {
    homeNote = "「" + homeTestSsid + "」につながりませんでした。名前とパスワードを確かめてください(覚えていません)";
    Serial.printf("[Wi-Fi] 家の Wi-Fi「%s」: つながりません(状態 %d、%lu ms)\n", homeTestSsid.c_str(), (int)st, (unsigned long)t);
  }
  WiFi.disconnect(false);              // 本体の Wi-Fi は出したまま
  homeTestPw = "";
  homeTest = 0;
  wifiSetMsg(ok ? "家の Wi-Fi を覚えました" : "家の Wi-Fi につながりませんでした");
}

char serialLine[48];
int  serialLen = 0;

void setup() {
  pinMode(POWER_HOLD, OUTPUT);         // 何より先に電源を入れたままにする
  digitalWrite(POWER_HOLD, HIGH);
  gpio_hold_dis((gpio_num_t)LCD_BL);
  gpio_deep_sleep_hold_dis();
  Serial.begin(115200);
  delay(300);
  const esp_partition_t* run = esp_ota_get_running_partition();
  Serial.printf("[Wi-Fi] Wi-Fi ツール(%s)で起きました。場所 %s  内蔵RAMの空き %u\n", TOOL_VERSION, run ? run->label : "?",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  analogSetPinAttenuation(BAT_ADC, ADC_11db);

  pinMode(BTN_MENU, INPUT_PULLUP);
  pinMode(POWER_BTN, INPUT);
  if (digitalRead(POWER_BTN) == HIGH) btnPower.pressed = btnPower.lastRaw = btnPower.longFired = true;   // 押したままなら離すまで数えない
  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  if (!expanderConfig()) Serial.println("MCP23017 が見つかりません");
  rtcToolLoad();                       // step135: 時計を読んで ESP32 の時計に入れる

  {
    Preferences p;                     // step136: 液晶の高さ(音楽のプログラムと同じ NVS "fw" の "lcdh"、無ければ 240。step162 で 320 から変えた)
    int h = 240;
    if (p.begin("fw", true)) { h = p.getUShort("lcdh", 240); p.end(); }
    lcdH = (h == 320 ? 320 : 240);
    lcd.setPanelH(lcdH);
  }
  lcd.init();
  lcd.startWrite();
  lcd.writeCommand(0x01);              // SWRESET(RES を 3.3V に直結しているので、ソフトでリセット)
  lcd.endWrite();
  delay(150);
  ledcDetach(LCD_BL);
  lcd.init();
  lcd.setRotation(0);
  {
    Preferences p;                     // 明るさは音楽のプログラムの設定から
    if (p.begin("settings", true)) {
      int bl = p.getUChar("bl", BL_LEVEL_DEF);
      if (bl >= 0 && bl < (int)sizeof(BL_LEVELS)) blLevel = BL_LEVELS[bl];
      swapMB = p.getUChar("bswp", 0) == 1;       // step138
      p.end();
    }
  }
  screenMsg("Wi-Fi モード", "準備しています");
  batMv = readBatteryMv();
  if (batteryPresent()) batPct = batteryPercent(batMv);
  if (USB_SENSE) { analogSetPinAttenuation(USB_ADC, ADC_11db); readUsb(); }   // step134

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdOk = SD.begin(SD_CS, SPI, SD_SPI_HZ, "/sd", 4);
  Serial.printf("[Wi-Fi] SD: %s\n", sdOk ? "OK" : "読めません");
  if (sdOk && !SD.exists(NET_TOOL) && SD.exists(NET_TOOL_OLD)) SD.rename(NET_TOOL_OLD, NET_TOOL);   // step159: 入れ替えの途中で切れていたら戻す

  WiFi.persistent(false);              // step53: Wi-Fi の名前・パスワードは自分で NVS "wifi" に覚える(ライブラリに覚えさせない)
  {
    Preferences p;
    if (p.begin("wifi", true)) { homeSsid = p.getString("hs", ""); homePw = p.getString("hp", ""); p.end(); }
  }
  // step53: 家の Wi-Fi を覚えていれば、まずそこへつなぐ
  if (homeSsid.length()) {
    screenMsg("家の Wi-Fi につないでいます", homeSsid.c_str());
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(HOME_NAME);
    if (homePw.length()) WiFi.begin(homeSsid.c_str(), homePw.c_str()); else WiFi.begin(homeSsid.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < HOME_WAIT_MS) delay(100);
    homeMode = WiFi.status() == WL_CONNECTED;
    Serial.printf("[Wi-Fi] 家の Wi-Fi「%s」: %s(%lu ms)\n", homeSsid.c_str(),
                  homeMode ? ("つながりました IP " + WiFi.localIP().toString()).c_str() : "つながりません",
                  (unsigned long)(millis() - t0));
    if (!homeMode) {
      WiFi.disconnect(true);
      homeNote = "家の Wi-Fi「" + homeSsid + "」につながりませんでした。本体が Wi-Fi を出しています";
    }
  }
  if (!homeMode) WiFi.mode(WIFI_AP_STA);   // 先に Wi-Fi を動かすと、esp_random が本当の乱数になる。STA は家の Wi-Fi を探す・確かめるため
  {
    Preferences p;
    if (p.begin("wifi", false)) {
      wifiPw = p.getString("pw", "");
      if (wifiPw.length() != 8) {      // 初めて: 8文字を作って覚える(まぎらわしい 0 O 1 l I は使わない)
        static const char AL[] = "abcdefghjkmnpqrstuvwxyz23456789";
        wifiPw = "";
        for (int i = 0; i < 8; i++) wifiPw += AL[esp_random() % (sizeof(AL) - 1)];
        p.putString("pw", wifiPw);
        Serial.println("[Wi-Fi] パスワードを作って覚えました");
      }
      p.remove("go");                  // step51 の印が残っていれば消す
      p.end();
    }
  }
  uint8_t m[6];
  esp_read_mac(m, ESP_MAC_WIFI_SOFTAP);
  char s[32];
  snprintf(s, sizeof(s), "ESP32-Player-%02X%02X", m[4], m[5]);
  wifiSsid = s;
  if (homeMode) {
    bool md = MDNS.begin(HOME_NAME);
    if (md) MDNS.addService("http", "tcp", 80);
    Serial.printf("[Wi-Fi] %s.local: %s  電波 %d dBm\n", HOME_NAME, md ? "出しました" : "出せません", WiFi.RSSI());
  } else {
    bool ok = WiFi.softAP(wifiSsid.c_str(), wifiPw.c_str());
    Serial.printf("[Wi-Fi] アクセスポイント %s: %s  IP %s\n", wifiSsid.c_str(), ok ? "出しました" : "出せません",
                  WiFi.softAPIP().toString().c_str());
  }
  web = new WebServer(80);
  static const char* hdrs[] = { "Content-Type" };
  web->collectHeaders(hdrs, 1);        // Authorization はいつも集める(家の Wi-Fi で名前とパスワードを確かめる)
  wifiRoutes();
  web->begin();
  Serial.printf("[Wi-Fi] 準備できました。内蔵RAMの空き %u(最大のかたまり %u)。音楽のプログラム: %s\n",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                musicVersion().c_str());
  if (!sdOk) wifiSetMsg("SD カードが読めません(更新だけできます)");
  else if (homeNote.length()) wifiSetMsg("家の Wi-Fi につながりませんでした");
  wifiDrawAll();
  wifiTouch();
}

void loop() {
  static uint32_t lastLog = millis();
  web->handleClient();
  // ボタン: 戻る = 終わる、電源の長押し = 電源を切る。ほかは「何かした」として時間を延ばすだけ
  expanderRead();
  BtnEvent evBack = btnBack.poll(), evPower = btnPower.poll(), evMenu = btnMenu.poll();
  bool any = evBack || evPower || evMenu;
  for (Button& b : btnOther) if (b.poll()) any = true;   // 全部読む
  if (any) wifiTouch();
  if (evPower == EV_LONG) {
    if (netFlash) wifiSetMsg("書いています。電源は切れません");   // step159
    else powerOff("電源ボタン");
  }
  if ((swapMB ? evMenu : evBack) == EV_SHORT) wifiQuit("戻るボタン");   // step138: 入れ替えならメニューの場所のボタン
  updateBattery();
  homeTestStep();
  netStep();                           // step159
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (serialLen < (int)sizeof(serialLine) - 1) serialLine[serialLen++] = c; continue; }
    serialLine[serialLen] = 0;
    serialLen = 0;
    for (char* q = serialLine; *q; q++) *q = (char)tolower((unsigned char)*q);
    if (strcmp(serialLine, "back") == 0 || strcmp(serialLine, "wifi off") == 0) wifiQuit("シリアル");
    else if (strcmp(serialLine, "net check") == 0) { String e = netAskCheck(); Serial.printf("[更新] 確認: %s\n", e.length() ? e.c_str() : "始めます"); }   // step159
    else if (strcmp(serialLine, "net update") == 0) { String e = netStart(netTag); Serial.printf("[更新] 更新: %s\n", e.length() ? e.c_str() : "始めます"); }
    else if (strcmp(serialLine, "net") == 0) Serial.printf("[更新] %s\n", netJson().c_str());
    else if (strcmp(serialLine, "settings") == 0) Serial.printf("[Wi-Fi] 設定: %s\n", settingsJson().c_str());   // step54
    else Serial.printf("[Wi-Fi] %s / %s  つないでいる %d台  内蔵RAMの空き %u  電池 %d%%  音楽のプログラム %s%s(back か wifi off で終わる)\n",
                       homeMode ? homeSsid.c_str() : wifiSsid.c_str(), wifiIpText().c_str(), homeMode ? 1 : WiFi.softAPgetStationNum(),
                       (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), batPct, musicVersion().c_str(), musicBroken ? "(壊れている)" : "");
  }
  if (millis() - lastLog > 10000) {
    lastLog = millis();
    if (homeMode)
      Serial.printf("[Wi-Fi] 家の Wi-Fi %s  電波 %d dBm  内蔵RAMの空き %u 最小 %u  電池 %lumV\n",
                    WiFi.status() == WL_CONNECTED ? "つながっている" : "切れている", WiFi.RSSI(),
                    (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                    (unsigned long)batMv);
    else
      Serial.printf("[Wi-Fi] つないでいる %d台  内蔵RAMの空き %u 最小 %u  電池 %lumV\n", WiFi.softAPgetStationNum(),
                    (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                    (unsigned long)batMv);
  }
  if (wifiQuitAt && (int32_t)(millis() - wifiQuitAt) >= 0) { wifiQuitAt = 0; wifiQuit(wifiQuitWhy.c_str()); }
  if (!musicBroken && !upBusy && !fwBusy && !netBusy && !homeTest && millis() - wifiLastAct > WIFI_IDLE_MS) wifiQuit("10分 何もしなかった");
  wifiDrawStatus();
  delay(2);
}
