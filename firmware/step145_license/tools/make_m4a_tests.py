# step97: m4atest 用の試験ファイルを作る(ffmpeg を使う)
#   python step97_m4a/tools/make_m4a_tests.py  → step97_m4a/m4atest/ に .m4a と答えの .wav(ffmpeg がデコードしたもの)
#   SD の /m4atest にフォルダごとコピーして、シリアル m4atest
#
#   s44.m4a    : ステレオ 44.1kHz 128kbps、moov が前(faststart)、タグ(日本語)・曲順・ディスク・絵
#   s48.m4a    : ステレオ 48kHz、moov が後ろ
#   m44.m4a    : モノラル 44.1kHz 64kbps
#   mf44.m4a   : Windows の AAC エンコーダー(aac_mf)。使えなければ作らない
#   smpb44.m4a : s44 と同じ音で moov が後ろのものから、edts を消して iTunSMPB と ReplayGain を足した(iTunes の形)。答えは元の .wav
#   step108: ALAC(答えとぴったり同じで合格)
#   a16.m4a    : ALAC ステレオ 44.1kHz 16bit、moov が前、タグ・絵
#   a24.m4a    : ALAC ステレオ 48kHz 24bit(下の 8bit を分けて入れる形)。答えは 24bit を ffmpeg で戻し、上の 16bit を取ったもの
#   am.m4a     : ALAC モノラル 44.1kHz 16bit、長さが半端(最後のかたまりが短い)
#   av.m4a     : ALAC ステレオ 44.1kHz 16bit、圧縮しない形(-compression_level 0)
#
# 合成音は PNS(雑音で置き換える。デコーダーごとに乱数が違う)が入らないよう、雑音を入れず -aac_pns 0 で作る
import os
import shutil
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "m4atest")
FF = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"
SEC = 20


def ff(*args):
    cmd = [FF, "-hide_banner", "-loglevel", "error", "-y"] + list(args)
    r = subprocess.run(cmd)
    if r.returncode != 0:
        raise RuntimeError("ffmpeg に失敗: " + " ".join(cmd))


def src(rate, mono, sec=SEC):
    l = "0.3*sin(2*PI*(220+200*t)*t)+0.12*sin(2*PI*3000*t)*sin(2*PI*0.5*t)+0.08*sin(2*PI*7000*t)*(t/20)"
    r = "0.3*sin(2*PI*(330+150*t)*t)+0.1*sin(2*PI*1500*t)*cos(2*PI*0.3*t)+0.06*sin(2*PI*11000*t)"
    expr = l if mono else l + "|" + r
    return ["-f", "lavfi", "-i", f"aevalsrc=exprs='{expr}':s={rate}:d={sec}"]


# step108: ALAC は無音のところと雑音のところも入れる(0 が続く読み方・大きい値の読み方を通す)
def src_alac(rate, mono, sec=SEC):
    g = "if(between(t,3,4),0,1)"                       # 3〜4秒は無音
    n = "if(between(t,6,7),0.5*(random(0)-0.5),0)"     # 6〜7秒は雑音
    l = f"({g})*(0.3*sin(2*PI*(220+200*t)*t)+0.12*sin(2*PI*3000*t)*sin(2*PI*0.5*t))+{n}"
    r = f"({g})*(0.3*sin(2*PI*(330+150*t)*t)+0.06*sin(2*PI*11000*t))+0.7*{n}"
    expr = l if mono else l + "|" + r
    return ["-f", "lavfi", "-i", f"aevalsrc=exprs='{expr}':s={rate}:d={sec}"]


# step108: 24bit の答え: ffmpeg で 24bit の wav に戻し、上の 16bit(下 8bit を切り捨て)の wav にする
def ref24(name):
    tmp = os.path.join(OUT, "_" + name + "24.wav")
    ff("-i", os.path.join(OUT, name + ".m4a"), "-c:a", "pcm_s24le", "-f", "wav", tmp)
    b = open(tmp, "rb").read()
    p = 12
    ch = rate = 0
    while p + 8 <= len(b):
        typ, sz = struct.unpack("<4sI", b[p:p + 8])
        if typ == b"fmt ":
            ch, rate = struct.unpack("<HI", b[p + 10:p + 16])
        if typ == b"data":
            d = b[p + 8:p + 8 + sz]
            break
        p += 8 + sz + (sz & 1)
    out = bytearray(len(d) // 3 * 2)
    out[0::2] = d[1::3]                # 24bit の真ん中と上のバイト = 8bit 右へずらしたもの
    out[1::2] = d[2::3]
    hdr = b"RIFF" + struct.pack("<I", 36 + len(out)) + b"WAVE" + b"fmt " + struct.pack("<IHHIIHH", 16, 1, ch, rate, rate * ch * 2, ch * 2, 16)
    open(os.path.join(OUT, name + ".wav"), "wb").write(hdr + b"data" + struct.pack("<I", len(out)) + bytes(out))
    os.remove(tmp)


def ref(name):
    ff("-i", os.path.join(OUT, name + ".m4a"), "-c:a", "pcm_s16le", "-f", "wav", os.path.join(OUT, name + ".wav"))


# ---- MP4 の箱をいじる(moov が後ろのファイルだけ。mdat の位置が変わらない) ----
def boxes(b, start, end):
    p = start
    while p + 8 <= end:
        sz, typ = struct.unpack(">I4s", b[p:p + 8])
        hl = 8
        if sz == 1:
            sz = struct.unpack(">Q", b[p + 8:p + 16])[0]
            hl = 16
        elif sz == 0:
            sz = end - p
        yield p, hl, sz, typ
        p += sz


def find(b, start, end, typ):
    for p, hl, sz, t in boxes(b, start, end):
        if t == typ:
            return p, hl, sz
    raise KeyError(typ)


def box(typ, payload):
    return struct.pack(">I4s", 8 + len(payload), typ) + payload


def freeform(name, value):
    mean = box(b"mean", b"\0\0\0\0" + b"com.apple.iTunes")
    nm = box(b"name", b"\0\0\0\0" + name.encode())
    data = box(b"data", struct.pack(">II", 1, 0) + value.encode())
    return box(b"----", mean + nm + data)


def make_smpb(srcname, dstname, length):
    b = bytearray(open(os.path.join(OUT, srcname + ".m4a"), "rb").read())
    moov = find(b, 0, len(b), b"moov")
    mp, mh, ms = moov
    # 音の trak の stsz の数
    trak = find(b, mp + mh, mp + ms, b"trak")
    mdia = find(b, trak[0] + trak[1], trak[0] + trak[2], b"mdia")
    minf = find(b, mdia[0] + mdia[1], mdia[0] + mdia[2], b"minf")
    stbl = find(b, minf[0] + minf[1], minf[0] + minf[2], b"stbl")
    stsz = find(b, stbl[0] + stbl[1], stbl[0] + stbl[2], b"stsz")
    count = struct.unpack(">I", b[stsz[0] + 16:stsz[0] + 20])[0]
    delay = 1024
    pad = count * 1024 - delay - length
    assert pad >= 0, (count, length)
    # edts を free にする(大きさはそのまま)
    edts = find(b, trak[0] + trak[1], trak[0] + trak[2], b"edts")
    b[edts[0] + 4:edts[0] + 8] = b"free"
    smpb = " 00000000 %08X %08X %016X 00000000 00000000 00000000 00000000 00000000 00000000 00000000 00000000" % (delay, pad, length)
    add = freeform("iTunSMPB", smpb) + freeform("replaygain_track_gain", "-6.50 dB") + freeform("replaygain_track_peak", "0.512345")
    udta = find(b, mp + mh, mp + ms, b"udta")
    meta = find(b, udta[0] + udta[1], udta[0] + udta[2], b"meta")
    ilst = find(b, meta[0] + meta[1] + 4, meta[0] + meta[2], b"ilst")
    ins = ilst[0] + ilst[2]
    b[ins:ins] = add
    for p, hl, sz in (moov, udta, meta, ilst):
        assert hl == 8
        struct.pack_into(">I", b, p, sz + len(add))
    assert mp + ms == len(b) - len(add), "moov が一番後ろではない"
    open(os.path.join(OUT, dstname + ".m4a"), "wb").write(b)
    print(f"  {dstname}: かたまり {count}、頭 {delay}、終わり {pad}、長さ {length}")


def wav_frames(name, ch):
    b = open(os.path.join(OUT, name + ".wav"), "rb").read()
    p = 12
    while p + 8 <= len(b):
        typ, sz = struct.unpack("<4sI", b[p:p + 8])
        if typ == b"data":
            return sz // (2 * ch)
        p += 8 + sz + (sz & 1)
    raise RuntimeError("data がない")


def main():
    os.makedirs(OUT, exist_ok=True)
    tmp = os.path.join(OUT, "_cover.jpg")
    ff("-f", "lavfi", "-i", "color=c=0x3060c0:s=200x200", "-frames:v", "1", tmp)
    aac = ["-c:a", "aac", "-aac_pns", "0"]
    # s44: タグと絵
    ff(*src(44100, False), "-i", tmp, "-map", "0:a", "-map", "1:v", *aac, "-b:a", "128k", "-c:v", "copy", "-disposition:v", "attached_pic",
       "-metadata", "title=試験の曲 テスト", "-metadata", "artist=テスト歌手", "-metadata", "album=試験アルバム",
       "-metadata", "album_artist=いろいろ", "-metadata", "track=3/10", "-metadata", "disc=1/2", "-movflags", "+faststart",
       os.path.join(OUT, "s44.m4a"))
    ref("s44")
    # s48: moov が後ろ
    ff(*src(48000, False), *aac, "-b:a", "128k", os.path.join(OUT, "s48.m4a"))
    ref("s48")
    # m44: モノラル
    ff(*src(44100, True), *aac, "-b:a", "64k", os.path.join(OUT, "m44.m4a"))
    ref("m44")
    # mf44: Windows のエンコーダー
    try:
        ff(*src(44100, False), "-c:a", "aac_mf", "-b:a", "128k", os.path.join(OUT, "mf44.m4a"))
        ref("mf44")
    except RuntimeError as e:
        print("  mf44 は作れませんでした:", e)
    # smpb44: moov が後ろの 44.1kHz を作り、iTunes の形にする(答えは元の .wav)
    ff(*src(44100, False), *aac, "-b:a", "128k", os.path.join(OUT, "_e44.m4a"))
    ref("_e44")
    make_smpb("_e44", "smpb44", wav_frames("_e44", 2))
    os.replace(os.path.join(OUT, "_e44.wav"), os.path.join(OUT, "smpb44.wav"))
    os.remove(os.path.join(OUT, "_e44.m4a"))
    # step108: ALAC
    ff(*src_alac(44100, False), "-i", tmp, "-map", "0:a", "-map", "1:v", "-c:a", "alac", "-sample_fmt", "s16p", "-c:v", "copy",
       "-disposition:v", "attached_pic", "-metadata", "title=ロスレスの曲", "-metadata", "artist=テスト歌手",
       "-metadata", "album=試験アルバム", "-metadata", "track=5/10", "-movflags", "+faststart", os.path.join(OUT, "a16.m4a"))
    ref("a16")
    ff(*src_alac(48000, False), "-c:a", "alac", "-sample_fmt", "s32p", "-bits_per_raw_sample", "24", os.path.join(OUT, "a24.m4a"))
    ref24("a24")
    ff(*src_alac(44100, True, 7.3456), "-c:a", "alac", "-sample_fmt", "s16p", os.path.join(OUT, "am.m4a"))
    ref("am")
    ff(*src_alac(44100, False), "-c:a", "alac", "-sample_fmt", "s16p", "-compression_level", "0", os.path.join(OUT, "av.m4a"))
    ref("av")
    os.remove(tmp)
    for f in sorted(os.listdir(OUT)):
        print(f"  {f}  {os.path.getsize(os.path.join(OUT, f))} バイト")


if __name__ == "__main__":
    sys.exit(main())
