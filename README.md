# ESP32 音楽プレーヤー

**今の版: v1.5(2027-01-02)** — ビルド済みのファイルは [Releases](https://github.com/YukichiDestroyer/esp32-music-player/releases) にあります。

ESP32(ESP32-WROVER-E)で SD カードの曲を Bluetooth イヤホンや有線のイヤホンで鳴らす、ポケットに入る音楽プレーヤーのソフトです。

- 鳴らせる形: MP3・AAC/ALAC(.m4a)・FLAC・WAV・AIFF・Ogg Vorbis・Opus(8〜192kHz)。5.1ch・7.1ch の WAV・FLAC は左右に混ぜて鳴らす
- 歌詞・アルバムアート・イコライザー・速さと高さ・クロスフェード・視覚化・アラームなど
- 次に再生(曲を今の曲のすぐ後に割り込ませる)、区間リピート(曲の中の A から B までをくり返す)
- お気に入り、最近聞いた曲・よく聞く曲、名前の字から曲を探す、アルバムの絵(ジャケット)から選ぶ
- カセットテープのような音と画面の「カセットモード」(巻き戻し・早送りの音、回るリール)と、レコードが回る「レコードモード」
- 聴いた時間のまとめ(日・月・時間帯・アーティストごとのグラフ)
- 曲の始まりか途中を聴いて曲名を当てる「イントロ当て」クイズ
- イヤホンで、まわりから聞こえる感じにする「サラウンド」
- ペアリングで番号を使う Bluetooth(カーオーディオなど)にも対応(車種によってはつながらないことがあります)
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
| `firmware/step179_v1_5/` | 音楽のプログラム(Arduino のスケッチ) |
| `firmware/step179_v1_5/wifi_tool/` | Wi-Fi ツール(別のスケッチ。ビルドした .bin を SD の一番上に `wifitool.bin` で置く) |
| `firmware/step179_v1_5/tools/` | 表を作るスクリプト・試験のファイルを作るスクリプト(Python) |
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
5. `firmware/step179_v1_5` を開いて書き込む。本体の USB-C(CH340C)につなげば、ボタンを押さずに書き込める。
6. Wi-Fi ツール: `firmware/step179_v1_5/wifi_tool` を同じ設定でビルドし、できた `wifi_tool.ino.bin` を SD の一番上に `wifitool.bin` の名前で置く。

## ビルド済みのファイルを入れる

[Releases](https://github.com/YukichiDestroyer/esp32-music-player/releases) のファイルを使います(.bin は、このソフトが入っている本体の更新用です)。

- `esp32-music-player-v1.5.ino.bin`: 音楽のプログラム。Wi-Fi モードのページから送るか、名前を `update.bin` に変えて SD の一番上に置き、本体の 設定 > SD と更新 >「SD から更新」。
- `wifitool.bin`: Wi-Fi ツール。名前を変えずに SD の一番上に置きます。
- `lyrics_finder.html`・`bpm_editor.html`: PC の道具。ダウンロードして Edge か Chrome で開きます。使い方は説明書の 11章・13章。

v1.1 からは、本体を家の Wi-Fi につないで、Wi-Fi モードのページの「本体」>「最新版を確認」からも、2つの .bin をまとめて新しくできます。

## 液晶の大きさ

1.54インチ(240x240)と 2.0インチ(240x320)の ST7789 に対応しています。はじめは 240x240 です。
2.0インチの液晶を付けたときは、USB で PC につなぎ、Arduino IDE のシリアルモニタ(115200bps、改行は LF)で `lcdh 320` と送ります。本体が覚えて起動し直します。戻すときは `lcdh 240` です。
(v1.0 は、はじめが 240x320 でした。v1.0 で大きさを送ったことのない 2.0インチの本体は、v1.1 以降に更新したあと一度 `lcdh 320` を送ってください)

## 書き換えたソフトを入れる

本体のソフトは自由に書き換えて入れられます(GPL v3)。上の手順で USB から書き込むか、ビルドした `.ino.bin` を SD の一番上に `update.bin` で置いて、本体の 設定 > SD と更新 > SD から更新 で入れられます。
