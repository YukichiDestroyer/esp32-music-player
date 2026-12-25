# step115: シリアル ratetest の試験の曲を作る
#   python step115_any_rate/tools/make_rate_tests.py  → step115_any_rate/ratetest/(SD の /ratetest にコピーする)
#   どれも 3秒。左 = 1kHz −6dB、右 = 1kHz −12dB。88.2k より上は右に、半分にしたとき 12kHz に折り返す音(−12dB)も入れる
#   (フィルターがちゃんと落とせば 12kHz は出ない)。WAV は Python で書き、ほかは ffmpeg で WAV から作る。
#   名前の順に鳴る。.ogg と 名前に aac がある .m4a は圧縮で音が変わるので SN の合格を下げる(.ino の rateTestEnd)
import math, os, shutil, struct, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.dirname(HERE)
OUT = os.path.join(STEP, "ratetest")
TMP = os.path.join(OUT, "_tmp")
FF = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"
SECS = 3


def hi_tones(rate):
    # 半分にしたあと 12kHz に折り返す周波数
    if rate in (88200, 96000):
        return [rate // 2 - 12000]
    if rate in (176400, 192000):
        return [rate // 2 - 12000, rate // 4 - 12000]
    return []


def wav(path, rate, bits, aiff=False):
    n = rate * SECS
    hi = hi_tones(rate)
    full = (1 << (bits - 1)) - 1
    frames = bytearray()
    for i in range(n):
        t = i / rate
        s1 = math.sin(2 * math.pi * 1000 * t)
        l = 0.5 * s1
        r = 0.25 * s1 + sum(0.25 * math.sin(2 * math.pi * f * t) for f in hi)
        for v in (l, r):
            q = max(-full - 1, min(full, int(round(v * (full + 1)))))
            if bits == 16:
                frames += struct.pack(">h" if aiff else "<h", q)
            else:
                b = struct.pack("<i", q)[:3]
                frames += b[::-1] if aiff else b
    if aiff:
        # 80bit の周波数
        e = 16383 + 63
        m = rate
        while not m & (1 << 63):
            m <<= 1
            e -= 1
        ext = struct.pack(">HQ", e, m)
        comm = struct.pack(">hIh", 2, n, bits) + ext
        ssnd = struct.pack(">II", 0, 0) + bytes(frames)
        body = b"AIFF" + b"COMM" + struct.pack(">I", len(comm)) + comm + b"SSND" + struct.pack(">I", len(ssnd)) + ssnd
        open(path, "wb").write(b"FORM" + struct.pack(">I", len(body)) + body)
    else:
        fmt = struct.pack("<HHIIHH", 1, 2, rate, rate * 2 * bits // 8, 2 * bits // 8, bits)
        body = b"WAVE" + b"fmt " + struct.pack("<I", len(fmt)) + fmt + b"data" + struct.pack("<I", len(frames)) + bytes(frames)
        open(path, "wb").write(b"RIFF" + struct.pack("<I", len(body)) + body)


def ff(*args):
    cmd = [FF, "-hide_banner", "-loglevel", "error", "-y"] + list(args)
    if subprocess.run(cmd).returncode != 0:
        raise SystemExit("ffmpeg に失敗: " + " ".join(cmd))


def main():
    if os.path.isdir(OUT):
        shutil.rmtree(OUT)
    os.makedirs(TMP)
    W = lambda n: os.path.join(OUT, n)
    for name, rate, bits in (("w08k.wav", 8000, 16), ("w11k.wav", 11025, 16), ("w16k.wav", 16000, 16), ("w22k.wav", 22050, 16),
                             ("w24k.wav", 24000, 16), ("w32k.wav", 32000, 16), ("w44k.wav", 44100, 16), ("w48k.wav", 48000, 16),
                             ("w88k.wav", 88200, 16), ("w96k.wav", 96000, 24), ("w176k.wav", 176400, 16), ("w192k.wav", 192000, 16)):
        wav(W(name), rate, bits)
    wav(W("x96k.aif"), 96000, 16, aiff=True)
    # ffmpeg で作る元
    src = {}
    for rate, bits in ((88200, 16), (96000, 24), (192000, 24), (32000, 16), (22050, 16)):
        p = os.path.join(TMP, f"s{rate}_{bits}.wav")
        wav(p, rate, bits)
        src[(rate, bits)] = p
    ff("-i", src[(88200, 16)], "-c:a", "flac", W("f88k.flac"))
    ff("-i", src[(96000, 24)], "-c:a", "flac", "-sample_fmt", "s32", W("f96k.flac"))
    ff("-i", src[(192000, 24)], "-c:a", "flac", "-sample_fmt", "s32", W("f192k.flac"))
    ff("-i", src[(96000, 24)], "-c:a", "alac", "-sample_fmt", "s32p", W("a96k_alac.m4a"))
    ff("-i", src[(32000, 16)], "-c:a", "libvorbis", "-q:a", "6", W("v32k.ogg"))
    ff("-i", src[(22050, 16)], "-c:a", "libvorbis", "-q:a", "6", W("v22k.ogg"))
    ff("-i", src[(22050, 16)], "-c:a", "aac", "-b:a", "128k", W("c22k_aac.m4a"))
    shutil.rmtree(TMP)
    # ffprobe で周波数を確かめる
    fp = (shutil.which("ffprobe") or r"C:\ffmpeg\bin\ffprobe.exe")
    for n in sorted(os.listdir(OUT)):
        r = subprocess.run([fp, "-v", "error", "-select_streams", "a:0", "-show_entries", "stream=codec_name,sample_rate,sample_fmt,bits_per_raw_sample:format=duration",
                            "-of", "default=nw=1:nk=1", W(n)], capture_output=True, text=True).stdout.split()
        print(f"{n:16s} {os.path.getsize(W(n)):8d} バイト  {' '.join(r)}")


# シリアル rateload 用: 20秒の長い曲(SD から読む量を本物の曲に近くするため、1kHz に小さな雑音を混ぜて FLAC・ALAC が縮みすぎないように)
#   → step115_any_rate/rateload(SD の /rateload にコピーする)。雑音は 96k が −41dBFS くらい(約 3.5Mbps)、192k が −64dBFS くらい(約 5.5Mbps)
LOAD = os.path.join(STEP, "rateload")


def load_src(rate, amp):
    ch = f"0.5*sin(2*PI*1000*t)+{amp}*(random(0)*2-1)"
    ch2 = f"0.25*sin(2*PI*1000*t)+{amp}*(random(1)*2-1)"
    return ["-f", "lavfi", "-i", f"aevalsrc={ch}|{ch2}:s={rate}:d=20"]


def make_load():
    if os.path.isdir(LOAD):
        shutil.rmtree(LOAD)
    os.makedirs(LOAD)
    L = lambda n: os.path.join(LOAD, n)
    ff(*load_src(96000, 0.0155), "-c:a", "flac", "-sample_fmt", "s32", "-bits_per_raw_sample", "24", L("l1_f96k24.flac"))
    ff(*load_src(96000, 0.0155), "-c:a", "alac", "-sample_fmt", "s32p", L("l2_a96k24_alac.m4a"))
    ff(*load_src(192000, 0.001), "-c:a", "flac", "-sample_fmt", "s32", "-bits_per_raw_sample", "24", L("l3_f192k24.flac"))
    ff(*load_src(96000, 0.0155), "-c:a", "pcm_s24le", L("l4_w96k24.wav"))
    ff(*load_src(176400, 0.001), "-c:a", "pcm_s16le", L("l5_w176k16.wav"))
    ff(*load_src(192000, 0.001), "-c:a", "pcm_s16le", L("l6_w192k16.wav"))
    for n in sorted(os.listdir(LOAD)):
        sz = os.path.getsize(L(n))
        print(f"{n:20s} {sz:9d} バイト  1秒 {sz / 20 / 1024:6.0f} KB")


main()
make_load()
