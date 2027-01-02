// step168: BT のペアリングと記録の形(.ino の関数の宣言より前に要る)
#pragma once
#include <stdint.h>
struct BtLine { uint32_t ms; char s[156]; };      // 記録の 1行
const int PR_NONE = 0, PR_SHOW = 1, PR_TYPE = 2, PR_CFM = 3, PR_PIN = 4, PR_WAIT = 5, PR_FAIL = 6;
#define BTA_F "%02X:%02X:%02X:%02X:%02X:%02X"
#define BTA(a) (a)[0], (a)[1], (a)[2], (a)[3], (a)[4], (a)[5]
