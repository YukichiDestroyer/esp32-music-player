# ESP32 音楽プレーヤー

**今の版: v1.0(2026-12-28)** — ビルド済みのファイルは [Releases](https://github.com/YukichiDestroyer/esp32-music-player/releases) にあります。

ESP32(ESP32-WROVER-E)で SD カードの曲を Bluetooth イヤホンや有線のイヤホンで鳴らす、ポケットに入る音楽プレーヤーのソフトです。

- 鳴らせる形: MP3・AAC/ALAC(.m4a)・FLAC・WAV・AIFF・Ogg Vorbis・Opus(8〜192kHz)
- 歌詞・アルバムアート・イコライザー・速さと高さ・クロスフェード・視覚化・アラームなど
- スマホの音を Bluetooth で受けて、有線のイヤホンで聞く「BT 受信機モード」
- 使い方は [docs/説明書.md](docs/説明書.md)、すぐ使い始める所だけは [docs/クイックスタート.md](docs/クイックスタート.md)

このソフトは、作者が Claude(Anthropic の AI)を使って作りました。Anthropic の公式の製品ではありません。

## ライセンス

このソフトは **GNU General Public License v3** で配っています([LICENSE](LICENSE))。
MP3・AAC のデコーダー(Helix)は **RealNetworks Public Source License 1.0** です。
使った部品の著作権とライセンスは [NOTICES.md](NOTICES.md) と `licenses/` にあります。

Helix DNA Client technology included. Copyright (c) RealNetworks, Inc., 1995-2002. All rights reserved.

## 中身

| フォルダ | 中身 |
|---|---|
| `firmware/step157_v1/` | 音楽のプログラム(Arduino のスケッチ) |
| `firmware/step157_v1/wifi_tool/` | Wi-Fi ツール(別のスケッチ。ビルドした .bin を SD の一番上に `wifitool.bin` で置く) |
| `firmware/step157_v1/tools/` | 表を作るスクリプト・試験のファイルを作るスクリプト(Python) |
| `pc_tools/` | PC の道具(ブラウザで開く): `lyrics_finder.html`(歌詞を探す・時間を合わせる)、`bpm_editor.html`(BPM を決める) |
| `docs/` | 使う人向けの説明書 |
| `licenses/` | 部品のライセンスの文 |

## ビルドと書き込み

1. Arduino IDE 2 に **esp32 by Espressif Systems 3.3.8** を入れる。
2. ライブラリ:
   - ESP32-A2DP 1.8.11(https://github.com/pschatzmann/ESP32-A2DP)
   - LovyanGFX 1.2.35(ライブラリマネージャ)
   - arduino-libhelix 0.9.4(https://github.com/pschatzmann/arduino-libhelix の ZIP を `libraries/arduino-libhelix` に)
3. ボード「ESP32 Dev Module」、Partition Scheme **8M with spiffs (3MB APP/1.5MB SPIFFS)**(`default_8MB`)、Flash Size **8MB**、PSRAM **Enabled**。
   arduino-cli なら `--fqbn esp32:esp32:esp32:PartitionScheme=default_8MB,FlashSize=8M,PSRAM=enabled`。
4. ビルドの場所は英数字だけのパスにする(日本語を含むとリンクで失敗することがある)。
5. `firmware/step157_v1` を開いて書き込む。本体の USB-C(CH340C)につなげば、ボタンを押さずに書き込める。
6. Wi-Fi ツール: `firmware/step157_v1/wifi_tool` を同じ設定でビルドし、できた `wifi_tool.ino.bin` を SD の一番上に `wifitool.bin` の名前で置く。

## ビルド済みのファイルを入れる

[Releases](https://github.com/YukichiDestroyer/esp32-music-player/releases) のファイルを使います(.bin は、このソフトが入っている本体の更新用です)。

- `esp32-music-player-v1.0.ino.bin`: 音楽のプログラム。Wi-Fi モードのページから送るか、名前を `update.bin` に変えて SD の一番上に置き、本体の 設定 > SD と更新 >「SD から更新」。
- `wifitool.bin`: Wi-Fi ツール。名前を変えずに SD の一番上に置きます。
- `lyrics_finder.html`・`bpm_editor.html`: PC の道具。ダウンロードして Edge か Chrome で開きます。使い方は説明書の 11章・13章。

## 書き換えたソフトを入れる

本体のソフトは自由に書き換えて入れられます(GPL v3)。上の手順で USB から書き込むか、ビルドした `.ino.bin` を SD の一番上に `update.bin` で置いて、本体の 設定 > SD と更新 > SD から更新 で入れられます。
