# 使った部品の著作権とライセンス / Third-party notices

この本体のソフト(`firmware/`)は、次の部品を使っています。それぞれのライセンスの文は `licenses/` にあります。

This firmware contains the following third-party components. Full license texts are in `licenses/`.

| 部品 / Component | 著作権 / Copyright | ライセンス / License | 文 / Text |
|---|---|---|---|
| Helix MP3 / AAC decoder(arduino-libhelix 0.9.4 の中) | Copyright (c) 1995-2004 RealNetworks, Inc. | RealNetworks Public Source License 1.0 (RPSL) | `licenses/Helix-RPSL.txt`, `licenses/Helix-LICENSE.txt` |
| arduino-libhelix 0.9.4 | Phil Schatzmann | GNU GPL v3 | `LICENSE` |
| ESP32-A2DP 1.8.11 | Phil Schatzmann | Apache License 2.0 | `licenses/ESP32-A2DP-Apache-2.0.txt` |
| LovyanGFX 1.2.35 | Copyright (c) 2020 lovyan03 ほか(Adafruit Industries, Bodmer) | FreeBSD / BSD / MIT | `licenses/LovyanGFX-license.txt` |
| LovyanGFX の日本語フォント(lgfxJapanGothic、IPA フォントから作られたもの) | IPA | IPA Font License Agreement v1.0 | `licenses/IPA_Font_License_Agreement_v1.0.txt` |
| TJpgDec(LovyanGFX の中) | Copyright (C) 2019, ChaN | TJpgDec のライセンス | `licenses/other-notices.txt` |
| pngle・QR コード・miniz(LovyanGFX の中) | 各ファイルの頭のとおり | MIT / public domain | `licenses/other-notices.txt` |
| Opus 1.5.2(`firmware/step165_v1_2/src/opus`) | Copyright (c) Xiph.Org Foundation, Skype Limited ほか | BSD 3-Clause | `licenses/Opus-COPYING.txt` |
| stb_vorbis 1.25(`stb_vorbis_impl.h`) | Sean Barrett | public domain または MIT | `licenses/other-notices.txt` |
| Arduino core for ESP32 3.3.8 | Espressif Systems ほか | GNU LGPL 2.1 | https://github.com/espressif/arduino-esp32 |
| ESP-IDF(上の中。FreeRTOS・lwIP・Bluedroid・mbedTLS など) | Espressif Systems ほか | Apache 2.0 ほか(各部品) | https://github.com/espressif/esp-idf |

## Helix について / About Helix

Helix DNA Client technology included. Copyright (c) RealNetworks, Inc., 1995-2002. All rights reserved.

Helix の部分のソースは RPSL の条件で、ほかの部分と一緒にこのリポジトリで手に入ります。Helix のファイルは変えていません(arduino-libhelix 0.9.4 のまま)。

The Source Code of the Covered Code is available under the terms of the RPSL in this repository (the Helix files are unmodified, as distributed in arduino-libhelix 0.9.4).

## PC の道具がネットから読むもの / Loaded at run time by the PC tools

`pc_tools/lyrics_finder.html` は次のものを使うときにネットから読みます。このリポジトリには入っていません(not included in this repository)。

- Transformers.js(Hugging Face、Apache License 2.0、jsDelivr から)と Whisper のモデル(OpenAI。Hugging Face の onnx-community から): 「時間を合わせる」のとき
- LRCLIB(https://lrclib.net): 「探す」のとき。曲名・アーティスト・アルバム・長さを送ります。歌詞の著作権は、それぞれの権利者にあります

## 変えた部品 / Modified components

- stb_vorbis 1.25: 2か所(チャンネルの配列の大きさを `STB_VORBIS_MAX_CHANNELS` に、`crc_table` を PSRAM へ)。2026-12-11。
- Opus 1.5.2: ファイルを 1つのフォルダに平らに写し(`tools/vendor_opus.py`)、`#include` の道を直し、`opus_config.h` を足し、`stack_alloc.h` を ESP32 のタスクごとの疑似スタックに書き換えた。2026-12-11。

## ライセンス以外 / Other notes

- 「Bluetooth」はBluetooth SIG の商標です。このソフトは Bluetooth SIG の認証を受けていません。
- 視覚化の絵は自分で書いたもので、ほかのソフト(Goom・MilkDrop など)のコード・数値は使っていません。
