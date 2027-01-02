// step161: 曲を探すための、字のそろえ方と並べ方。Arduino に依存しない
// そろえる: 英字は大文字に(アクセント記号は取る)、全角の英数は半角に、ひらがなと半角カナは全角カタカナに。
//           濁点が別の字になっている名前(Mac で付けた名前)は 1字に合わせる。空白・記号・絵文字は無いものとして飛ばす
// 並べる: 数字 → 英字 → カタカナ → 漢字(JIS の順 = 第1水準は音読みの五十音順、第2水準は部首の順)→ そのほか
#pragma once
#include <stdint.h>

namespace fd {

const int SEC_NUM = 0, SEC_ALPHA = 1, SEC_KANA = 2, SEC_KANJI = 12, SEC_KANJI2 = 22, SEC_OTHER = 23, SEC_COUNT = 24;   // 仮名・漢字は あかさたなはまやらわ の 10 ずつ
extern const char* const SEC_NAMES[SEC_COUNT];

// s(UTF-8)をそろえて out に入れる(max 字まで)。入れた数を返す
int fold(const char* s, uint16_t* out, int max);
// text(0 で終わる)の中で q(qn 字)を探す。あれば true。next(65536 ビット)に、続く字の印を付ける(q が空なら出てくる字の全部)
bool scan(const uint16_t* text, const uint16_t* q, int qn, uint8_t* next);
// next の印の付いた字を並べて add で渡す(sec = SEC_xxx)。印は消える
void order(uint8_t* next, void (*add)(void* ctx, uint16_t c, uint8_t sec), void* ctx);
// 英数 = 0、かな = 1、漢字とそのほか = 2
inline int group(int sec) { return sec < SEC_KANA ? 0 : sec < SEC_KANJI ? 1 : 2; }
// 1字を UTF-8 に(out は 4バイト以上、\0 で終わる)
void utf8(uint16_t c, char* out);
// 試験。ちがう所の数を返し、最初に見つけた所の名前を what に
int selfTest(const char** what);

}  // namespace fd
