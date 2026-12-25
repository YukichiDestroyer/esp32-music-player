// step62: SD カードの形式を調べる・FAT32 に初期化する
// 動作確認済み(2026-11-22 実機、約 31GB のカード)
#pragma once
#include <Arduino.h>
#include <SPI.h>

namespace sdf {

enum Kind : uint8_t { K_NONE, K_READERR, K_FAT, K_EXFAT, K_NTFS, K_OTHER };

struct Info {
  Kind     kind    = K_NONE;
  uint32_t sectors = 0;       // 512 バイト単位
};

// 先頭の 512 バイトから形式を判定する(SD には触らない)
Kind classify(const uint8_t* s);
// MBR の最初のパーティションの開始位置(無ければ 0)
uint32_t firstPartition(const uint8_t* s);
// 容量に合わせたクラスタの大きさ(バイト)
uint32_t clusterBytes(uint32_t sectors);

// カードを読むだけで調べる。SD.begin が失敗した後、または SD.begin の前に呼ぶ
void probe(uint8_t cs, SPIClass& spi, uint32_t hz, Info& out);

// FAT32 に初期化する(中身は全部消える)。expectSectors と違うカードなら何もしない。
// 戻り値 0 = 成功、それ以外 = 失敗の番号
int format(uint8_t cs, SPIClass& spi, uint32_t hz, uint32_t expectSectors);

// 判定の試験(SD には触らない)。合格した数を返す
int selfTest(int& total);

}  // namespace sdf
