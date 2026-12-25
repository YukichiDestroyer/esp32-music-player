# step111: pcmtest 用の試験ファイルを作る(ffmpeg を使う)
#   python step111_wav_mono/tools/make_pcm_tests.py  → step111_wav_mono/pcmtest/ に WAV・AIFF と答え(名前.ans.wav)
#   SD の /pcmtest にフォルダごとコピーして、シリアル pcmtest
#
#   答えは ffmpeg が 16bit にしたもの(チャンネルの数は元のまま。モノラルは本体が左右に同じ値を出す)。
#   ffmpeg の 16bit への直し方: 整数は上の 16bit(下を切り捨て)、浮動小数点は ×32768 して一番近い整数・端で止める、
#   符号なし 8bit は (x - 128) × 256。本体の pcmTo16St と同じ
#
#   m16.wav    : モノラル 44.1kHz 16bit
#   m24.wav    : モノラル 48kHz 24bit
#   u8.wav     : モノラル 44.1kHz 8bit(符号なし)
#   s32.wav    : ステレオ 44.1kHz 32bit(整数)
#   f32.wav    : ステレオ 48kHz 浮動小数点 32bit(1.0 を超える所もある = 端で止まる)
#   fm32.wav   : モノラル 44.1kHz 浮動小数点 32bit
#   x24.wav    : ステレオ 44.1kHz 24bit を WAVE_FORMAT_EXTENSIBLE で(ffmpeg の -rf64 ではなく、手で書き直す)
#   am16.aif   : AIFF モノラル 44.1kHz 16bit、タグ
#   as8.aif    : AIFF モノラル 44.1kHz 8bit(符号つき)
#   am24.aiff  : AIFF モノラル 48kHz 24bit
#   fl32.aifc  : AIFC の fl32(浮動小数点・大きい方から)ステレオ 44.1kHz
import os
import shutil
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "pcmtest")
FF = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"
SEC = 8


def ff(*args):
    cmd = [FF, "-hide_banner", "-loglevel", "error", "-y"] + list(args)
    r = subprocess.run(cmd)
    if r.returncode != 0:
        raise RuntimeError("ffmpeg に失敗: " + " ".join(cmd))


def src(rate, mono, loud=False):
    g = "1.3" if loud else "0.5"   # loud: 浮動小数点で 1.0 を超える所を作る(4〜5秒目)
    l = f"(if(between(t,4,5),{g},0.5))*sin(2*PI*(220+200*t)*t)+0.2*sin(2*PI*3000*t)*sin(2*PI*0.5*t)+0.1*(random(0)-0.5)"
    r = "0.5*sin(2*PI*(330+150*t)*t)+0.2*sin(2*PI*1500*t)*cos(2*PI*0.3*t)-0.4*sin(2*PI*50*t)"
    expr = l if mono else l + "|" + r
    return ["-f", "lavfi", "-i", f"aevalsrc=exprs='{expr}':s={rate}:d={SEC}"]


def ans(name):
    ff("-i", os.path.join(OUT, name), "-c:a", "pcm_s16le", "-f", "wav", os.path.join(OUT, os.path.splitext(name)[0] + ".ans.wav"))


def make(name, rate, mono, codec, fmt=None, loud=False, extra=()):
    out = os.path.join(OUT, name)
    f = ["-f", fmt] if fmt else []
    ff(*src(rate, mono, loud), "-c:a", codec, *extra, *f, out)
    ans(name)


def chunks(b):
    p = 12
    while p + 8 <= len(b):
        typ, sz = struct.unpack("<4sI", b[p:p + 8])
        yield p, typ, sz
        p += 8 + sz + (sz & 1)


# 普通の 24bit の WAV を WAVE_FORMAT_EXTENSIBLE に書き直す(ffmpeg は 16bit・2ch までは普通の形で書く)
def to_extensible(path):
    b = open(path, "rb").read()
    out = bytearray(b[:12])
    for p, typ, sz in chunks(b):
        body = b[p + 8:p + 8 + sz]
        if typ == b"fmt ":
            fmt, ch, rate, bps, align, bits = struct.unpack("<HHIIHH", body[:16])
            if fmt == 0xFFFE:
                return                 # もう EXTENSIBLE
            guid = struct.pack("<H", fmt) + bytes.fromhex("000000001000800000aa00389b71")
            body = struct.pack("<HHIIHH", 0xFFFE, ch, rate, bps, align, bits) + struct.pack("<HHI", 22, bits, 3) + guid
        out += typ + struct.pack("<I", len(body)) + body + (b"\0" if len(body) & 1 else b"")
    struct.pack_into("<I", out, 4, len(out) - 8)
    open(path, "wb").write(bytes(out))


def main():
    os.makedirs(OUT, exist_ok=True)
    make("m16.wav", 44100, True, "pcm_s16le")
    make("m24.wav", 48000, True, "pcm_s24le")
    make("u8.wav", 44100, True, "pcm_u8")
    make("s32.wav", 44100, False, "pcm_s32le")
    make("f32.wav", 48000, False, "pcm_f32le", loud=True)
    make("fm32.wav", 44100, True, "pcm_f32le", loud=True)
    make("x24.wav", 44100, False, "pcm_s24le")
    to_extensible(os.path.join(OUT, "x24.wav"))
    ans("x24.wav")
    make("am16.aif", 44100, True, "pcm_s16be", extra=("-write_id3v2", "1", "-metadata", "title=モノラルの AIFF", "-metadata", "artist=テスト歌手"))
    make("as8.aif", 44100, True, "pcm_s8")
    make("am24.aiff", 48000, True, "pcm_s24be")
    make("fl32.aifc", 44100, False, "pcm_f32be", fmt="aiff", loud=True)
    for f in sorted(os.listdir(OUT)):
        b = open(os.path.join(OUT, f), "rb").read(64)
        info = ""
        if b[:4] == b"RIFF":
            for p, typ, sz in chunks(open(os.path.join(OUT, f), "rb").read()):
                if typ == b"fmt ":
                    bb = open(os.path.join(OUT, f), "rb").read()[p + 8:p + 8 + min(sz, 26)]
                    fmt, ch, rate = struct.unpack("<HHI", bb[:8])
                    bits = struct.unpack("<H", bb[14:16])[0]
                    info = f"fmt {fmt:#x} {ch}ch {rate}Hz {bits}bit"
                    break
        print(f"  {f}  {os.path.getsize(os.path.join(OUT, f))} バイト  {b[:4]} {b[8:12]} {info}")


if __name__ == "__main__":
    sys.exit(main())
