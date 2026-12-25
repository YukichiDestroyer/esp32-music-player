# step106: oggtest 用の試験ファイルを作る(ffmpeg を使う)。step107: Opus を 4つ足した
#   python step107_opus/tools/make_ogg_tests.py  → step107_opus/oggtest/ に .ogg・.opus と答えの .wav(ffmpeg がデコードしたもの)
#   SD の /oggtest にフォルダごとコピーして、シリアル oggtest
#
#   s44.ogg  : ステレオ 44.1kHz q5(約160kbps)、タグ(日本語・曲順・ディスク)
#   s48.ogg  : ステレオ 48kHz q5
#   m44.ogg  : モノラル 44.1kHz q2
#   rg44.ogg : ステレオ 44.1kHz q0(約64kbps)、ReplayGain のタグ
#   hq44.ogg : ステレオ 44.1kHz q10(約500kbps。表が大きい = 作業用のメモリが一番要る)
#   ---- step107: Opus(答えは ffmpeg の libopus デコーダー。いつも 48kHz)----
#   o48.opus : ステレオ 48kHz 128kbps、タグ(日本語・曲順・ディスク)
#   o10.opus : ステレオ 96kbps・1パケット 10ms(パケットが多い = 重さの差を見る)
#   om.opus  : モノラル 16kbps(SILK・ハイブリッドの所を通す)
#   og.opus  : ステレオ 64kbps・1パケット 60ms、R128 のタグ、ヘッダーの音量 -3dB(ここで書き換える)
import os
import shutil
import struct
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "oggtest")
FF = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"
SEC = 20


def ff(*args):
    cmd = [FF, "-hide_banner", "-loglevel", "error", "-y"] + list(args)
    r = subprocess.run(cmd)
    if r.returncode != 0:
        raise RuntimeError("ffmpeg に失敗: " + " ".join(cmd))


def src(rate, mono):
    l = "0.3*sin(2*PI*(220+200*t)*t)+0.12*sin(2*PI*3000*t)*sin(2*PI*0.5*t)+0.08*sin(2*PI*7000*t)*(t/20)"
    r = "0.3*sin(2*PI*(330+150*t)*t)+0.1*sin(2*PI*1500*t)*cos(2*PI*0.3*t)+0.06*sin(2*PI*11000*t)"
    expr = l if mono else l + "|" + r
    return ["-f", "lavfi", "-i", f"aevalsrc=exprs='{expr}':s={rate}:d={SEC}"]


def make(name, rate, mono, q, meta):
    out = os.path.join(OUT, name + ".ogg")
    m = []
    for k, v in meta.items():
        m += ["-metadata", f"{k}={v}"]
    ff(*src(rate, mono), "-c:a", "libvorbis", "-q:a", str(q), *m, out)
    ff("-i", out, "-c:a", "pcm_s16le", "-f", "wav", os.path.join(OUT, name + ".wav"))


# ---- step107: Opus ----
def ogg_crc(data):
    crc = 0
    for b in data:
        crc ^= b << 24
        for _ in range(8):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def set_output_gain(path, gain_q8):
    # 最初のページ(OpusHead だけ)のヘッダーの音量を書き換えて、ページの CRC を付け直す
    b = bytearray(open(path, "rb").read())
    assert b[:4] == b"OggS"
    nseg = b[26]
    body = 27 + nseg
    plen = body + sum(b[27:27 + nseg])
    assert b[body:body + 8] == b"OpusHead"
    struct.pack_into("<h", b, body + 16, gain_q8)
    struct.pack_into("<I", b, 22, 0)
    struct.pack_into("<I", b, 22, ogg_crc(bytes(b[:plen])))
    open(path, "wb").write(b)


def make_opus(name, rate, mono, kbps, meta, extra=(), gain_q8=0):
    out = os.path.join(OUT, name + ".opus")
    m = []
    for k, v in meta.items():
        m += ["-metadata", f"{k}={v}"]
    ff(*src(rate, mono), "-c:a", "libopus", "-b:a", f"{kbps}k", *extra, *m, out)
    if gain_q8:
        set_output_gain(out, gain_q8)
    ff("-c:a", "libopus", "-i", out, "-c:a", "pcm_s16le", "-f", "wav", os.path.join(OUT, name + ".wav"))


def main():
    os.makedirs(OUT, exist_ok=True)
    make("s44", 44100, False, 5, {"title": "試験の曲 s44", "artist": "テスト", "album": "Ogg の試験",
                                  "album_artist": "みんな", "track": "3", "disc": "2"})
    make("s48", 48000, False, 5, {"title": "s48"})
    make("m44", 44100, True, 2, {"title": "m44 モノラル"})
    make("rg44", 44100, False, 0, {"title": "rg44", "REPLAYGAIN_TRACK_GAIN": "-6.50 dB", "REPLAYGAIN_TRACK_PEAK": "0.812345",
                                   "REPLAYGAIN_ALBUM_GAIN": "-5.25 dB", "REPLAYGAIN_ALBUM_PEAK": "0.900000"})
    make("hq44", 44100, False, 10, {"title": "hq44"})
    make_opus("o48", 48000, False, 128, {"title": "試験の曲 o48", "artist": "テスト", "album": "Opus の試験",
                                        "album_artist": "みんな", "track": "4", "disc": "1"})
    make_opus("o10", 48000, False, 96, {"title": "o10"}, extra=("-frame_duration", "10"))
    make_opus("om", 48000, True, 16, {"title": "om モノラル"})
    make_opus("og", 48000, False, 64, {"title": "og", "R128_TRACK_GAIN": "-1234", "R128_ALBUM_GAIN": "-512"},
              extra=("-frame_duration", "60"), gain_q8=-768)
    for f in sorted(os.listdir(OUT)):
        print(f, os.path.getsize(os.path.join(OUT, f)))


if __name__ == "__main__":
    main()
