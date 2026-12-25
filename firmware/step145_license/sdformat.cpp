// step62: SD カードの形式を調べる・FAT32 に初期化する
// 動作確認済み(2026-11-22 実機、約 31GB のカード)
#include "sdformat.h"
#include <string.h>
#include "esp_heap_caps.h"
#include "sd_diskio.h"
#include "ff.h"
#include "diskio_impl.h"

namespace sdf {

static const uint32_t WORK_BYTES = 32 * 1024;   // 大きいほど FAT を速く書ける

static bool hasName(const uint8_t* s, int at, const char* name) {
  return memcmp(s + at, name, strlen(name)) == 0;
}

Kind classify(const uint8_t* s) {
  if (hasName(s, 3, "EXFAT   ")) return K_EXFAT;
  if (hasName(s, 3, "NTFS    ")) return K_NTFS;
  if (s[510] != 0x55 || s[511] != 0xAA) return K_OTHER;
  if (hasName(s, 82, "FAT32") || hasName(s, 54, "FAT")) return K_FAT;
  return K_OTHER;
}

uint32_t firstPartition(const uint8_t* s) {
  if (s[510] != 0x55 || s[511] != 0xAA) return 0;
  for (int i = 0; i < 4; i++) {
    const uint8_t* e = s + 446 + i * 16;
    if (e[4] == 0) continue;
    return e[8] | (e[9] << 8) | (e[10] << 16) | ((uint32_t)e[11] << 24);
  }
  return 0;
}

uint32_t clusterBytes(uint32_t sectors) {
  uint32_t gb = sectors / (2UL * 1024 * 1024);
  if (gb < 1) return 0;                 // 小さいカードは FatFs に任せる
  if (gb <= 16) return 8 * 1024;
  if (gb <= 32) return 16 * 1024;
  return 32 * 1024;
}

void probe(uint8_t cs, SPIClass& spi, uint32_t hz, Info& out) {
  out = Info();
  uint8_t pdrv = sdcard_init(cs, &spi, hz);
  if (pdrv == 0xFF) return;
  if (disk_initialize(pdrv) & STA_NOINIT) { sdcard_uninit(pdrv); return; }
  out.sectors = sdcard_num_sectors(pdrv);
  out.kind = K_READERR;
  uint8_t* b = (uint8_t*)malloc(512);
  if (b && out.sectors && sd_read_raw(pdrv, b, 0)) {
    Kind k = classify(b);
    if (k == K_OTHER) {
      uint32_t lba = firstPartition(b);
      if (lba == 0) out.kind = K_OTHER;                 // 区切りも形式も無い
      else if (lba < out.sectors && sd_read_raw(pdrv, b, lba)) out.kind = classify(b);
    } else {
      out.kind = k;
    }
  }
  free(b);
  sdcard_uninit(pdrv);
}

int format(uint8_t cs, SPIClass& spi, uint32_t hz, uint32_t expectSectors) {
  uint8_t pdrv = sdcard_init(cs, &spi, hz);
  if (pdrv == 0xFF) return -1;
  if (disk_initialize(pdrv) & STA_NOINIT) { sdcard_uninit(pdrv); return -2; }
  uint32_t sectors = sdcard_num_sectors(pdrv);
  if (sectors == 0 || sectors != expectSectors) { sdcard_uninit(pdrv); return -3; }   // 確かめた後にカードが替わった
  uint8_t* work = (uint8_t*)heap_caps_malloc(WORK_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint32_t len = WORK_BYTES;
  if (!work) { len = 4096; work = (uint8_t*)malloc(len); }
  if (!work) { sdcard_uninit(pdrv); return -4; }
  char drv[3] = { (char)('0' + pdrv), ':', 0 };
  uint32_t au = clusterBytes(sectors);
  MKFS_PARM opt = { (BYTE)(au ? FM_FAT32 : (FM_FAT | FM_FAT32)), 2, 0, 0, au };
  FRESULT r = f_mkfs(drv, &opt, work, len);
  free(work);
  sdcard_uninit(pdrv);
  return (int)r;
}

int selfTest(int& total) {
  static uint8_t s[512];
  int ok = 0;
  total = 0;
  auto check = [&](bool c, const char* name) {
    total++;
    if (c) ok++;
    Serial.printf("[SD初期化試験] %s: %s\n", name, c ? "OK" : "NG");
  };
  auto clear = [&]() { memset(s, 0, sizeof(s)); s[510] = 0x55; s[511] = 0xAA; };

  clear(); memcpy(s + 3, "EXFAT   ", 8);  check(classify(s) == K_EXFAT, "exFAT");
  clear(); memcpy(s + 3, "NTFS    ", 8);  check(classify(s) == K_NTFS, "NTFS");
  clear(); memcpy(s + 82, "FAT32   ", 8); check(classify(s) == K_FAT, "FAT32");
  clear(); memcpy(s + 54, "FAT16   ", 8); check(classify(s) == K_FAT, "FAT16");
  memset(s, 0, sizeof(s));                check(classify(s) == K_OTHER, "空のカード");
  clear(); s[446 + 4] = 0x0C; s[446 + 8] = 0x00; s[446 + 9] = 0x20;
  check(firstPartition(s) == 0x2000, "区切りの位置");
  clear();                                check(firstPartition(s) == 0, "区切りなし");
  check(clusterBytes(16UL * 2097152UL) == 8192, "16GB のクラスタ");
  check(clusterBytes(32UL * 2097152UL) == 16384, "32GB のクラスタ");
  check(clusterBytes(128UL * 2097152UL) == 32768, "128GB のクラスタ");
  return ok;
}

}  // namespace sdf
