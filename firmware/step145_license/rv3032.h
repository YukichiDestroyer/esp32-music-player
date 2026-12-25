// step135: 時計(RTC)RV-3032-C7(I2C 0x51)を読み書きする。音楽のプログラムと Wi-Fi ツール(wifi_tool/ に同じ写し)で使う。
// レジスターの番地とビットは RV-3032-C7 Application Manual Rev 1.3(2023-05)から:
//   00h 1/100 秒、01h 秒、02h 分、03h 時(24時間)、04h 曜日(0〜6)、05h 日、06h 月、07h 年(00〜99 = 2000〜2099)。どれも BCD
//   0Dh 状態: bit7 THF・6 TLF・5 UF・4 TF・3 AF・2 EVF・1 PORF(電源が入り直した)・0 VLF(電圧が下がった)。0 を書くと消える
//   0Eh 温度の下: bit7〜4 TEMP[3:0]・3 EEF(EEPROM の書き込みの失敗)・2 EEbusy・1 CLKF・0 BSF。0Fh 温度の上 TEMP[11:4]
//   10h Control 1: bit2 EERD(1 = EEPROM から設定を自動で読み直さない。EEPROM を触る前に 1、終わったら 0)
//   3Dh EEADDR・3Eh EEDATA・3Fh EECMD(21h = 1バイト書く 約4.8ms、22h = 1バイト読む 約1.1ms)
//   C0h PMU(EEPROM の設定の写し。電源が入ると EEPROM から写る、約66ms): bit6 NCLKE(1 = CLKOUT を止める)・
//       bit5〜4 BSM(00 / 11 = 電池へ切り替えない、01 = 高い方、10 = VDD が 2.0V を切ったら)・bit3〜2 TCR・bit1〜0 TCM(00 = 充電しない)
//   買ったときの PMU は 00h = 電池へ切り替えない・CLKOUT に 32.768kHz が出る。なので 1回だけ 60h を EEPROM に書く(ensurePmu)
//   秒を書くと 1/100 秒は 0 になる。0Eh・0Fh 以外の時間のレジスターは、まとめて読む間は止めてある(読み途中で繰り上がらない)
#pragma once
#include <Arduino.h>
#include <Wire.h>

namespace rv {

const uint8_t ADDR = 0x51;
// NCLKE = 1(CLKOUT を止める)・BSM = 10(VDD が 2.0V を切ったら電池へ。電池向けの「LSM」)・TCR = 00・TCM = 00(充電しない。CR1220 は充電できない)
const uint8_t PMU_WANT = 0x60;
const uint8_t ST_PORF = 0x02, ST_VLF = 0x01;

struct Time {
  uint16_t year;    // 2000〜2099
  uint8_t  mon;     // 1〜12
  uint8_t  day;     // 1〜31
  uint8_t  hour;    // 0〜23
  uint8_t  min;
  uint8_t  sec;
  uint8_t  wday;    // 0 = 日曜 … 6 = 土曜(書くときは日付から決める)
  uint8_t  cs;      // 1/100 秒(読むときだけ)
};

void     use(TwoWire& w);                           // 使う I2C(Wire.begin は呼ぶ側で)
bool     present();                                 // 0x51 が答えるか
bool     readRegs(uint8_t reg, uint8_t* buf, uint8_t n);
bool     writeReg(uint8_t reg, uint8_t v);
bool     readTime(Time& t, uint8_t* status);         // 00h〜07h と 0Dh。status は無くてもよい
bool     timeOk(const Time& t);                      // 日付・時刻の範囲(うるう年も)
bool     lost(uint8_t status);                       // PORF か VLF = 時刻は信じられない
bool     writeTime(const Time& t);                   // 01h〜07h をまとめて書き、PORF・VLF を消す
bool     readTemp(float& c);                         // 温度(参考)
int      ensurePmu(uint8_t* before);                 // 0 = もう 60h、1 = 書いた、-1 = 失敗
bool     eeRead(uint8_t addr, uint8_t& v);            // EEPROM の 1バイト(写しではなく EEPROM そのもの)
int64_t  toEpoch(const Time& t);                     // 2000〜 の日時 → 1970-01-01 からの秒(時差は足さない)
void     fromEpoch(int64_t s, Time& t);
uint8_t  weekday(uint16_t y, uint8_t m, uint8_t d);  // 0 = 日曜
bool     parse(const char* s, Time& t);              // "2026-12-18 21:30:05" / "2026/12/18 21:30" / "20261218213005"
void     format(const Time& t, char* out, size_t n); // "2026-12-18 21:30:05"

}  // namespace rv
