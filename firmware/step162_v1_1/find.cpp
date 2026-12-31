// step161: 曲を探すための、字のそろえ方と並べ方(find.h)
#include "find.h"
#include <string.h>

namespace tg { extern const uint16_t SJIS_TABLE[60 * 188]; }   // sjis_table.cpp

namespace fd {

const char* const SEC_NAMES[SEC_COUNT] = {
  "数字", "英字", "かな ア", "かな カ", "かな サ", "かな タ", "かな ナ", "かな ハ", "かな マ", "かな ヤ", "かな ラ", "かな ワ",
  "漢字 あ", "漢字 か", "漢字 さ", "漢字 た", "漢字 な", "漢字 は", "漢字 ま", "漢字 や", "漢字 ら", "漢字 わ", "漢字 ほか", "ほかの字",
};

// U+00C0〜U+017F のもとの英字(空白 = 字ではない)
static const char LATIN[] = "AAAAAAACEEEEIIIIDNOOOOO OUUUUYTSAAAAAAACEEEEIIIIDNOOOOO OUUUUYTYAAAAAACCCCCCCCDDDDEEEEEEEEEEGGGGGGGGHHHHIIIIIIIIIIIIJJKKKLLLLLLLLLLNNNNNNNNNOOOOOOOORRRRRRSSSSSSSSTTTTTTUUUUUUUUUUUUWWYYYZZZZZZS";
static_assert(sizeof(LATIN) == 0xC0 + 1, "LATIN");
// 半角カナ U+FF66〜U+FF9D
static const uint16_t HALF[] = { 0x30F2, 0x30A1, 0x30A3, 0x30A5, 0x30A7, 0x30A9, 0x30E3, 0x30E5, 0x30E7, 0x30C3, 0x30FC, 0x30A2, 0x30A4, 0x30A6, 0x30A8, 0x30AA, 0x30AB, 0x30AD, 0x30AF, 0x30B1, 0x30B3, 0x30B5, 0x30B7, 0x30B9, 0x30BB, 0x30BD, 0x30BF, 0x30C1, 0x30C4, 0x30C6, 0x30C8, 0x30CA, 0x30CB, 0x30CC, 0x30CD, 0x30CE, 0x30CF, 0x30D2, 0x30D5, 0x30D8, 0x30DB, 0x30DE, 0x30DF, 0x30E0, 0x30E1, 0x30E2, 0x30E4, 0x30E6, 0x30E8, 0x30E9, 0x30EA, 0x30EB, 0x30EC, 0x30ED, 0x30EF, 0x30F3 };
static_assert(sizeof(HALF) / 2 == 0xFF9D - 0xFF66 + 1, "HALF");

// 1字読む(おかしなバイトは 1バイトずつ飛ばして 0)
static uint32_t next1(const uint8_t*& p) {
  uint32_t c = *p++;
  if (c < 0x80) return c;
  int n = (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : 0;
  if (n == 0) return 0;
  c &= 0x3F >> n;
  for (int i = 0; i < n; i++) {
    if ((*p & 0xC0) != 0x80) return 0;
    c = (c << 6) | (*p++ & 0x3F);
  }
  return c;
}

// 濁点(半 = 半濁点)を付けた字。付かなければ 0
static uint16_t voiced(uint16_t c, bool semi) {
  if (c >= 0x30CF && c <= 0x30DB && (c - 0x30CF) % 3 == 0) return c + (semi ? 2 : 1);   // ハヒフヘホ
  if (semi) return 0;
  if (c >= 0x30AB && c <= 0x30C1 && (c - 0x30AB) % 2 == 0) return c + 1;               // カ〜チ
  if (c == 0x30C4 || c == 0x30C6 || c == 0x30C8) return c + 1;                         // ツテト
  if (c == 0x30A6) return 0x30F4;                                                      // ウ → ヴ
  return 0;
}

int fold(const char* s, uint16_t* out, int max) {
  int n = 0;
  const uint8_t* p = (const uint8_t*)s;
  while (*p && n < max) {
    uint32_t c = next1(p);
    if (c == 0x3099 || c == 0x309A || c == 0xFF9E || c == 0xFF9F) {
      if (n > 0) {
        uint16_t v = voiced(out[n - 1], c == 0x309A || c == 0xFF9F);
        if (v) out[n - 1] = v;
      }
      continue;
    }
    if (c >= 0xFF01 && c <= 0xFF5E) c -= 0xFEE0;
    if (c >= 0xFF66 && c <= 0xFF9D) c = HALF[c - 0xFF66];
    if (c >= 'a' && c <= 'z') c -= 32;
    else if (c >= 0xC0 && c < 0x180) c = (uint8_t)LATIN[c - 0xC0];
    else if (c >= 0x3041 && c <= 0x3096) c += 0x60;
    else if (c == 0x309D || c == 0x309E) c += 0x60;
    else if (c == 0x03C2) c = 0x03A3;
    else if ((c >= 0x03B1 && c <= 0x03C9) || (c >= 0x0430 && c <= 0x044F)) c -= 0x20;
    else if (c >= 0x0450 && c <= 0x045F) c -= 0x50;
    bool ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 0x30A1 && c <= 0x30FA) || (c >= 0x30FC && c <= 0x30FE) ||
              c == 0x3005 || c == 0x3007 || (c >= 0x3400 && c <= 0x4DBF) || (c >= 0x4E00 && c <= 0x9FFF) || (c >= 0xF900 && c <= 0xFAFF) ||
              (c >= 0x0386 && c <= 0x03FF) || (c >= 0x0400 && c <= 0x04FF) || (c >= 0xAC00 && c <= 0xD7A3);
    if (ok) out[n++] = (uint16_t)c;
  }
  return n;
}

bool scan(const uint16_t* t, const uint16_t* q, int qn, uint8_t* next) {
  bool hit = false;
  for (; *t; t++) {
    int k = 0;
    while (k < qn && t[k] == q[k]) k++;      // 終わりの 0 は q と合わないので、はみ出さない
    if (k < qn) continue;
    hit = true;
    uint16_t c = t[qn];
    if (c > 1) next[c >> 3] |= 1 << (c & 7);   // 1 = 曲名とアーティストの境
  }
  return hit;
}

static int kanaSec(uint16_t c) {
  static const uint16_t TOP[] = { 0x30AB, 0x30B5, 0x30BF, 0x30CA, 0x30CF, 0x30DE, 0x30E3, 0x30E9, 0x30EE };
  int k = 0;
  while (k < 9 && c >= TOP[k]) k++;
  return SEC_KANA + k;
}

void order(uint8_t* b, void (*add)(void*, uint16_t, uint8_t), void* ctx) {
  auto take = [&](uint32_t c) {
    if (!(b[c >> 3] & (1 << (c & 7)))) return false;
    b[c >> 3] &= ~(1 << (c & 7));
    return true;
  };
  for (uint32_t c = '0'; c <= '9'; c++) if (take(c)) add(ctx, c, SEC_NUM);
  for (uint32_t c = 'A'; c <= 'Z'; c++) if (take(c)) add(ctx, c, SEC_ALPHA);
  for (uint32_t c = 0x30A1; c <= 0x30FE; c++) if (take(c)) add(ctx, c, kanaSec(c));
  // 漢字: Shift_JIS の表の順。TOP = 下・些・他・奈・巴・摩・也・羅・倭・弌(第2水準の頭)の番号
  static const uint16_t TOP[] = { 1625, 2368, 3131, 3541, 3606, 4011, 4114, 4204, 4356, 4418 };
  int k = 0;
  for (int i = 1410; i < 60 * 188; i++) {      // 1410 = 亜
    while (k < 10 && i >= TOP[k]) k++;
    uint16_t c = tg::SJIS_TABLE[i];
    if (c && take(c)) add(ctx, c, SEC_KANJI + k);
  }
  for (uint32_t c = 2; c < 65536; c++) {
    if (b[c >> 3] == 0) { c |= 7; continue; }
    if (take(c)) add(ctx, c, (c >= 0x3400 && c <= 0x9FFF) || c >= 0xF900 ? SEC_KANJI2 : SEC_OTHER);
  }
}

void utf8(uint16_t c, char* o) {
  if (c < 0x80) *o++ = (char)c;
  else if (c < 0x800) { *o++ = (char)(0xC0 | (c >> 6)); *o++ = (char)(0x80 | (c & 0x3F)); }
  else { *o++ = (char)(0xE0 | (c >> 12)); *o++ = (char)(0x80 | ((c >> 6) & 0x3F)); *o++ = (char)(0x80 | (c & 0x3F)); }
  *o = 0;
}

int selfTest(const char** what) {
  int bad = 0;
  *what = "";
  auto fail = [&](const char* w) { if (bad++ == 0) *what = w; };
  static const struct { const char* in; const char* out; } F[] = {
    { "Let It Go!", "LETITGO" }, { "Ｌｅｔ　１", "LET1" }, { "Beyoncé Łódź", "BEYONCELODZ" }, { "さくら", "サクラ" }, { "ｶﾞﾝﾀﾞﾑ ﾊﾟﾌｪ", "ガンダムパフェ" },
    { "か\u3099き\u3099は\u309Aう\u3099", "ガギパヴ" }, { "夜に駆ける", "夜ニ駆ケル" }, { "人々〜★", "人々" }, { "スーパー", "スーパー" }, { "😀♪", "" }, { "\xFF" "a\xE3", "A" },
  };
  for (const auto& f : F) {
    uint16_t a[40];
    char g[128], *q = g;
    int n = fold(f.in, a, 40);
    *q = 0;
    for (int i = 0; i < n; i++) { utf8(a[i], q); q += strlen(q); }
    if (strcmp(g, f.out) != 0) fail(f.in);
  }
  return bad;
}

}  // namespace fd
