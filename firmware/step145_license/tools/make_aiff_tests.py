# step109: aifftest 用の試験ファイルを作る(ffmpeg を使う)
#   python step109_aiff/tools/make_aiff_tests.py  → step109_aiff/aifftest/ に AIFF と答えの .wav(16bit の小さい方から)
#   SD の /aifftest にフォルダごとコピーして、シリアル aifftest
#
#   s16.aif    : AIFF ステレオ 44.1kHz 16bit、タグ(ID3 チャンク。日本語)・絵
#   s24.aiff   : AIFF ステレオ 48kHz 24bit。答えは 24bit の上の 16bit(下 8bit を切り捨て。再生と同じ)
#   sowt.aifc  : AIFC の sowt(小さい方から)ステレオ 44.1kHz 16bit
#   m16.aif    : AIFF モノラル 44.1kHz 16bit(読めるが、再生は WAV と同じでステレオだけなので「鳴らせない」と出る)
import os
import shutil
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "aifftest")
FF = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"
SEC = 12


def ff(*args):
    cmd = [FF, "-hide_banner", "-loglevel", "error", "-y"] + list(args)
    r = subprocess.run(cmd)
    if r.returncode != 0:
        raise RuntimeError("ffmpeg に失敗: " + " ".join(cmd))


def src(rate, mono):
    l = "0.5*sin(2*PI*(220+200*t)*t)+0.2*sin(2*PI*3000*t)*sin(2*PI*0.5*t)+0.1*(random(0)-0.5)"
    r = "0.5*sin(2*PI*(330+150*t)*t)+0.2*sin(2*PI*1500*t)*cos(2*PI*0.3*t)-0.4*sin(2*PI*50*t)"
    expr = l if mono else l + "|" + r
    return ["-f", "lavfi", "-i", f"aevalsrc=exprs='{expr}':s={rate}:d={SEC}"]


def wav16(name, ext):
    ff("-i", os.path.join(OUT, name + ext), "-c:a", "pcm_s16le", "-f", "wav", os.path.join(OUT, name + ".wav"))


# 24bit: ffmpeg で 24bit の wav にして、上の 16bit を取る
def wav24(name, ext):
    tmp = os.path.join(OUT, "_" + name + ".wav")
    ff("-i", os.path.join(OUT, name + ext), "-c:a", "pcm_s24le", "-f", "wav", tmp)
    b = open(tmp, "rb").read()
    p = 12
    while p + 8 <= len(b):
        typ, sz = struct.unpack("<4sI", b[p:p + 8])
        if typ == b"fmt ":
            ch, rate = struct.unpack("<HI", b[p + 10:p + 16])
        if typ == b"data":
            d = b[p + 8:p + 8 + sz]
            break
        p += 8 + sz + (sz & 1)
    out = bytearray(len(d) // 3 * 2)
    out[0::2] = d[1::3]
    out[1::2] = d[2::3]
    hdr = b"RIFF" + struct.pack("<I", 36 + len(out)) + b"WAVE" + b"fmt " + struct.pack("<IHHIIHH", 16, 1, ch, rate, rate * ch * 2, ch * 2, 16)
    open(os.path.join(OUT, name + ".wav"), "wb").write(hdr + b"data" + struct.pack("<I", len(out)) + bytes(out))
    os.remove(tmp)


def main():
    os.makedirs(OUT, exist_ok=True)
    tmp = os.path.join(OUT, "_cover.jpg")
    ff("-f", "lavfi", "-i", "color=c=0xc06030:s=200x200", "-frames:v", "1", tmp)
    ff(*src(44100, False), "-i", tmp, "-map", "0:a", "-map", "1:v", "-c:a", "pcm_s16be", "-c:v", "copy", "-write_id3v2", "1",
       "-metadata", "title=AIFF の曲", "-metadata", "artist=テスト歌手", "-metadata", "album=試験アルバム", "-metadata", "track=7",
       os.path.join(OUT, "s16.aif"))
    wav16("s16", ".aif")
    ff(*src(48000, False), "-c:a", "pcm_s24be", os.path.join(OUT, "s24.aiff"))
    wav24("s24", ".aiff")
    ff(*src(44100, False), "-c:a", "pcm_s16le", "-f", "aiff", os.path.join(OUT, "sowt.aifc"))
    wav16("sowt", ".aifc")
    ff(*src(44100, True), "-c:a", "pcm_s16be", os.path.join(OUT, "m16.aif"))
    wav16("m16", ".aif")
    os.remove(tmp)
    for f in sorted(os.listdir(OUT)):
        b = open(os.path.join(OUT, f), "rb").read(12)
        print(f"  {f}  {os.path.getsize(os.path.join(OUT, f))} バイト  {b[:4]} {b[8:12]}")


if __name__ == "__main__":
    sys.exit(main())
