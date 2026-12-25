// step135: 時計(RTC)RV-3032-C7。説明は rv3032.h
#include "rv3032.h"

namespace rv {

static TwoWire* W = &Wire;

static uint8_t bcd2(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static uint8_t tobcd(uint8_t v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }

static int64_t daysFromCivil(int64_t y, int m, int d) {   // 1970-01-01 からの日数(time_override.cpp と同じ式)
  y -= m <= 2;
  int64_t era = (y >= 0 ? y : y - 399) / 400;
  int64_t yoe = y - era * 400;
  int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

void use(TwoWire& w) { W = &w; }

bool present() {
  W->beginTransmission(ADDR);
  return W->endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
  W->beginTransmission(ADDR);
  W->write(reg);
  if (W->endTransmission(false) != 0) return false;
  if (W->requestFrom((int)ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = W->read();
  return true;
}

bool writeReg(uint8_t reg, uint8_t v) {
  W->beginTransmission(ADDR);
  W->write(reg);
  W->write(v);
  return W->endTransmission() == 0;
}

bool readTime(Time& t, uint8_t* status) {
  uint8_t r[14];                       // 00h〜0Dh
  if (!readRegs(0x00, r, sizeof(r))) return false;
  t.cs   = bcd2(r[0]);
  t.sec  = bcd2(r[1] & 0x7F);
  t.min  = bcd2(r[2] & 0x7F);
  t.hour = bcd2(r[3] & 0x3F);
  t.wday = r[4] & 0x07;
  t.day  = bcd2(r[5] & 0x3F);
  t.mon  = bcd2(r[6] & 0x1F);
  t.year = 2000 + bcd2(r[7]);
  if (status) *status = r[0x0D];
  return true;
}

static bool leap(uint16_t y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }

bool timeOk(const Time& t) {
  static const uint8_t DAYS[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
  if (t.year < 2000 || t.year > 2099 || t.mon < 1 || t.mon > 12 || t.day < 1) return false;
  uint8_t dm = DAYS[t.mon - 1] + (t.mon == 2 && leap(t.year) ? 1 : 0);
  return t.day <= dm && t.hour < 24 && t.min < 60 && t.sec < 60;
}

bool lost(uint8_t status) { return (status & (ST_PORF | ST_VLF)) != 0; }

uint8_t weekday(uint16_t y, uint8_t m, uint8_t d) {
  int64_t days = daysFromCivil(y, m, d);
  return (uint8_t)(((days % 7) + 11) % 7);   // 1970-01-01 は木曜(4)
}

bool writeTime(const Time& in) {
  if (!timeOk(in)) return false;
  W->beginTransmission(ADDR);
  W->write(0x01);                      // 秒から年まで続けて(秒を書くと 1/100 秒が 0 になる)
  W->write(tobcd(in.sec));
  W->write(tobcd(in.min));
  W->write(tobcd(in.hour));
  W->write(weekday(in.year, in.mon, in.day));
  W->write(tobcd(in.day));
  W->write(tobcd(in.mon));
  W->write(tobcd((uint8_t)(in.year - 2000)));
  if (W->endTransmission() != 0) return false;
  uint8_t st;
  if (!readRegs(0x0D, &st, 1)) return false;
  if (st & (ST_PORF | ST_VLF)) return writeReg(0x0D, st & ~(ST_PORF | ST_VLF));   // 0 を書いた所だけ消える
  return true;
}

bool readTemp(float& c) {
  uint8_t r[2];
  if (!readRegs(0x0E, r, 2)) return false;
  int16_t raw = (int16_t)(((uint16_t)r[1] << 8) | (r[0] & 0xF0)) >> 4;   // 12bit、1/16℃
  c = raw / 16.0f;
  return true;
}

static bool waitEe(uint32_t ms) {      // EEbusy(0Eh bit2)が 0 になるまで
  uint32_t t0 = millis();
  for (;;) {
    uint8_t v;
    if (!readRegs(0x0E, &v, 1)) return false;
    if (!(v & 0x04)) return true;
    if (millis() - t0 > ms) return false;
    delay(1);
  }
}

int ensurePmu(uint8_t* before) {
  if (!waitEe(120)) return -1;         // 電源が入った直後は EEPROM から写している(約66ms)
  uint8_t pmu;
  if (!readRegs(0xC0, &pmu, 1)) return -1;
  if (before) *before = pmu;
  if ((pmu & 0x7F) == PMU_WANT) return 0;
  uint8_t c1;
  if (!readRegs(0x10, &c1, 1)) return -1;
  bool ok = writeReg(0x10, c1 | 0x04); // EERD = 1(自動の読み直しを止める)
  ok = ok && waitEe(50);
  // 説明書: EEPROM を触る間は電池への切り替えを切っておく(BSM 00)。CLKOUT は先に止める
  ok = ok && writeReg(0xC0, PMU_WANT & ~0x30);
  ok = ok && writeReg(0x3D, 0xC0) && writeReg(0x3E, PMU_WANT) && writeReg(0x3F, 0x21);   // EEPROM の C0h に 1バイト
  if (ok) { delay(10); ok = waitEe(50); }
  uint8_t e = 0;
  if (ok) {                            // 書いた値を EEPROM から読み直して確かめる
    ok = writeReg(0x3D, 0xC0) && writeReg(0x3F, 0x22);
    if (ok) { delay(2); ok = waitEe(20) && readRegs(0x3E, &e, 1) && (e & 0x7F) == PMU_WANT; }
  }
  uint8_t tl;
  if (readRegs(0x0E, &tl, 1) && (tl & 0x08)) { ok = false; writeReg(0x0E, tl & ~0x08); }   // EEF(書き込みの失敗)を消す
  writeReg(0xC0, ok ? PMU_WANT : pmu); // 今の設定(写し)にも入れて、すぐ効かせる
  writeReg(0x10, c1 & ~0x04);          // EERD = 0
  return ok ? 1 : -1;
}

bool eeRead(uint8_t addr, uint8_t& v) {
  if (!waitEe(120)) return false;
  uint8_t c1;
  if (!readRegs(0x10, &c1, 1)) return false;
  bool ok = writeReg(0x10, c1 | 0x04) && waitEe(50);   // EERD = 1
  ok = ok && writeReg(0x3D, addr) && writeReg(0x3F, 0x22);   // 1バイト読む(約1.1ms)
  if (ok) { delay(2); ok = waitEe(20) && readRegs(0x3E, &v, 1); }
  writeReg(0x10, c1 & ~0x04);          // EERD = 0
  return ok;
}

int64_t toEpoch(const Time& t) {
  return daysFromCivil(t.year, t.mon, t.day) * 86400LL + t.hour * 3600LL + t.min * 60LL + t.sec;
}

void fromEpoch(int64_t s, Time& t) {
  int64_t days = s / 86400, rem = s % 86400;
  if (rem < 0) { rem += 86400; days--; }
  int64_t z = days + 719468;
  int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  int64_t doe = z - era * 146097;
  int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int64_t y = yoe + era * 400;
  int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int64_t mp = (5 * doy + 2) / 153;
  int d = (int)(doy - (153 * mp + 2) / 5 + 1);
  int m = (int)(mp < 10 ? mp + 3 : mp - 9);
  if (m <= 2) y++;
  t.year = (uint16_t)y; t.mon = (uint8_t)m; t.day = (uint8_t)d;
  t.hour = (uint8_t)(rem / 3600); t.min = (uint8_t)(rem / 60 % 60); t.sec = (uint8_t)(rem % 60);
  t.wday = (uint8_t)(((days % 7) + 11) % 7);
  t.cs = 0;
}

bool parse(const char* s, Time& t) {
  int v[6] = { 0, 0, 0, 0, 0, 0 }, n = 0;
  const char* p = s;
  while (*p && n < 6) {                // 数字のかたまりを順に(区切りは何でもよい)。14桁の続きは 4・2・2・2・2・2 に分ける
    while (*p && !isdigit((unsigned char)*p)) p++;
    if (!*p) break;
    const char* q = p;
    while (isdigit((unsigned char)*q)) q++;
    int len = (int)(q - p);
    if (n == 0 && (len == 14 || len == 12)) {
      char b[5] = { 0 };
      memcpy(b, p, 4); v[0] = atoi(b);
      for (int k = 0; k < (len - 4) / 2; k++) { char c[3] = { p[4 + k * 2], p[5 + k * 2], 0 }; v[1 + k] = atoi(c); }
      n = 1 + (len - 4) / 2;
      p = q;
      continue;
    }
    v[n++] = atoi(p);
    p = q;
  }
  if (n < 5) return false;             // 秒は無くてもよい
  t.year = (uint16_t)v[0]; t.mon = (uint8_t)v[1]; t.day = (uint8_t)v[2];
  t.hour = (uint8_t)v[3]; t.min = (uint8_t)v[4]; t.sec = (uint8_t)v[5];
  t.cs = 0;
  if (!timeOk(t)) return false;
  t.wday = weekday(t.year, t.mon, t.day);
  return true;
}

void format(const Time& t, char* out, size_t n) {
  snprintf(out, n, "%04u-%02u-%02u %02u:%02u:%02u", t.year, t.mon, t.day, t.hour, t.min, t.sec);
}

}  // namespace rv
