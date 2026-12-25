# step113: pngtest 用の試験ファイルを作る(ffmpeg を使う)
#   python step113_png_art/tools/make_png_tests.py  → step113_png_art/pngtest/
#   SD の /pngtest にフォルダごとコピーして、シリアル pngtest
#
#   p_*.png: 本体が 240×240 に描いて、答え(名前.rgba = 240×240 の RGBA)と比べる。答えが無いもの(大きさが違う)は描けたら合格
#     p_rgb   : RGB 8bit(ffmpeg)
#     p_pal   : パレット(ffmpeg の palettegen)
#     p_gray  : グレー 8bit(ffmpeg)
#     p_ga    : グレー + 透明(ffmpeg、左は透明・真ん中は半分・右は不透明)
#     p_rgba  : RGB + 透明(同じ)
#     p_filt  : この道具で書く RGB。行ごとにフィルター 0〜4 を順に(Paeth なども戻せるか)
#     p_int   : この道具で書く RGB のインターレース(Adam7)
#     p_g16   : この道具で書くグレー 16bit(8bit の値 × 257 なので、上の 8bit が答え)
#     p_rgb48 : この道具で書く RGB 16bit(同じ)
#     p_big   : 1000×1000(縮める。答えなし)
#     p_small : 60×60(広げる。答えなし)
#   t_*: 曲の中の絵を取り出して、答え(名前.art.png / 名前.art.jpg)と同じか
#     t_mp3.mp3   : ID3 の APIC に 裏表紙の JPEG → 表紙の PNG。答え = PNG
#     t_jpg.mp3   : 表紙の JPEG だけ(今まで通り)
#     t_flac.flac : FLAC の PICTURE に 表紙の PNG
#     t_m4a.m4a   : M4A の covr に PNG(種類 14)
#     t_opus.opus : OpusTags の METADATA_BLOCK_PICTURE に 表紙の PNG
import os
import shutil
import struct
import subprocess
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "pngtest")
TMP = os.path.join(OUT, "_tmp")
FF = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"
sys.path.insert(0, HERE)
import make_oggart_tests as oa  # noqa: E402  (step112 の道具: Ogg のコメントを作り直す)


def ff(*args):
    cmd = [FF, "-hide_banner", "-loglevel", "error", "-y"] + list(args)
    if subprocess.run(cmd).returncode != 0:
        raise RuntimeError("ffmpeg に失敗: " + " ".join(cmd))


def raw(src, fmt, w=240, h=240):
    out = os.path.join(TMP, "raw.bin")
    ff("-i", src, "-vf", f"scale={w}:{h}", "-f", "rawvideo", "-pix_fmt", fmt, out)
    return open(out, "rb").read()


def answer(name, rgba):
    assert len(rgba) == 240 * 240 * 4
    open(os.path.join(OUT, os.path.splitext(name)[0] + ".rgba"), "wb").write(rgba)


# ---- 自分で書く PNG ----
def chunk(t, d):
    return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)


def paeth(a, b, c):
    p = a + b - c
    pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
    return a if pa <= pb and pa <= pc else (b if pb <= pc else c)


def filt_rows(rows, bpp, start=0):
    out = bytearray()
    prev = bytes(len(rows[0])) if rows else b""
    for y, row in enumerate(rows):
        ft = (y + start) % 5
        o = bytearray([ft])
        for i, x in enumerate(row):
            a = row[i - bpp] if i >= bpp else 0
            b = prev[i]
            c = prev[i - bpp] if i >= bpp else 0
            if ft == 0:
                v = x
            elif ft == 1:
                v = x - a
            elif ft == 2:
                v = x - b
            elif ft == 3:
                v = x - ((a + b) >> 1)
            else:
                v = x - paeth(a, b, c)
            o.append(v & 255)
        out += o
        prev = row
    return bytes(out)


def write_png(path, w, h, pix, ctype, depth, chans, interlace=False):
    bpp = max(1, chans * depth // 8)
    rowb = w * chans * depth // 8
    if not interlace:
        rows = [pix[y * rowb:(y + 1) * rowb] for y in range(h)]
        data = filt_rows(rows, bpp)
    else:
        data = b""
        passes = [(0, 0, 8, 8), (4, 0, 8, 8), (0, 4, 4, 8), (2, 0, 4, 4), (0, 2, 2, 4), (1, 0, 2, 2), (0, 1, 1, 2)]
        k = 0
        for x0, y0, dx, dy in passes:
            xs = list(range(x0, w, dx))
            ys = list(range(y0, h, dy))
            if not xs or not ys:
                continue
            rows = []
            for y in ys:
                r = bytearray()
                for x in xs:
                    r += pix[y * rowb + x * bpp:y * rowb + (x + 1) * bpp]
                rows.append(bytes(r))
            data += filt_rows(rows, bpp, k)
            k += len(rows)
    ihdr = struct.pack(">IIBBBBB", w, h, depth, ctype, 0, 0, 1 if interlace else 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(data, 9)) + chunk(b"IEND", b"")
    open(path, "wb").write(png)


def song(name, *extra):
    out = os.path.join(OUT, name)
    a = ["-f", "lavfi", "-i", "aevalsrc=exprs='0.3*sin(2*PI*440*t)|0.3*sin(2*PI*550*t)':s=44100:d=5"]
    ff(*a, *extra, out)
    return out


def main():
    if os.path.isdir(OUT):
        shutil.rmtree(OUT)
    os.makedirs(TMP)
    src = os.path.join(TMP, "src.png")
    ff("-f", "lavfi", "-i", "testsrc2=s=240x240", "-frames:v", "1", src)
    rgb = raw(src, "rgb24")
    # ffmpeg が書く PNG
    for name, fmt, vf in [("p_rgb.png", "rgb24", None), ("p_gray.png", "gray", None),
                          ("p_pal.png", None, "split[a][b];[a]palettegen=max_colors=64[p];[b][p]paletteuse=dither=none")]:
        out = os.path.join(OUT, name)
        if vf:
            ff("-i", src, "-filter_complex", vf, "-frames:v", "1", out)
        else:
            ff("-i", src, "-pix_fmt", fmt, out)
        answer(name, raw(out, "rgba"))
    alpha = "if(lt(X,80),0,if(gt(X,160),255,128))"
    for name, fmt in [("p_ga.png", "ya8"), ("p_rgba.png", "rgba")]:
        out = os.path.join(OUT, name)
        ff("-i", src, "-vf", f"format=rgba,geq=r='r(X,Y)':g='g(X,Y)':b='b(X,Y)':a='{alpha}',format={fmt}", "-frames:v", "1", out)
        answer(name, raw(out, "rgba"))
    # この道具で書く PNG(答えは元の値から)
    rgba = bytearray()
    for i in range(240 * 240):
        rgba += rgb[i * 3:i * 3 + 3] + b"\xff"
    write_png(os.path.join(OUT, "p_filt.png"), 240, 240, rgb, 2, 8, 3)
    answer("p_filt.png", bytes(rgba))
    write_png(os.path.join(OUT, "p_int.png"), 240, 240, rgb, 2, 8, 3, interlace=True)
    answer("p_int.png", bytes(rgba))
    gray = bytes((rgb[i * 3] * 77 + rgb[i * 3 + 1] * 150 + rgb[i * 3 + 2] * 29) >> 8 for i in range(240 * 240))
    write_png(os.path.join(OUT, "p_g16.png"), 240, 240, b"".join(struct.pack(">H", v * 257) for v in gray), 0, 16, 1)
    answer("p_g16.png", b"".join(bytes([v, v, v, 255]) for v in gray))
    write_png(os.path.join(OUT, "p_rgb48.png"), 240, 240, b"".join(struct.pack(">H", v * 257) for v in rgb), 2, 16, 3)
    answer("p_rgb48.png", bytes(rgba))
    ff("-f", "lavfi", "-i", "testsrc2=s=1000x1000", "-frames:v", "1", os.path.join(OUT, "p_big.png"))
    ff("-f", "lavfi", "-i", "smptebars=s=60x60", "-frames:v", "1", os.path.join(OUT, "p_small.png"))
    # 曲の中の絵
    front_png = os.path.join(TMP, "front.png")
    ff("-f", "lavfi", "-i", "testsrc2=s=300x300", "-frames:v", "1", front_png)
    back_jpg = os.path.join(TMP, "back.jpg")
    ff("-f", "lavfi", "-i", "smptebars=s=200x200", "-frames:v", "1", "-q:v", "5", back_jpg)
    front_jpg = os.path.join(TMP, "front.jpg")
    # runner 0194: ffmpeg はこの絵を yuvj444p・間引き 1×2 で書き、LovyanGFX(TJpgDec)は描けなかった(1×1・2×1・2×2 だけ)→ 4:2:0 にする
    ff("-f", "lavfi", "-i", "rgbtestsrc=s=200x200", "-frames:v", "1", "-pix_fmt", "yuvj420p", "-q:v", "5", front_jpg)
    png_b = open(front_png, "rb").read()
    jpg_b = open(front_jpg, "rb").read()

    def ans_art(name, data, ext):
        open(os.path.join(OUT, os.path.splitext(name)[0] + ".art." + ext), "wb").write(data)

    song("t_mp3.mp3", "-i", back_jpg, "-i", front_png, "-map", "0", "-map", "1", "-map", "2", "-c:a", "libmp3lame", "-b:a", "128k",
         "-c:v", "copy", "-id3v2_version", "3", "-metadata:s:v:0", "comment=Cover (back)", "-metadata:s:v:1", "comment=Cover (front)",
         "-metadata", "title=PNG の表紙")
    ans_art("t_mp3.mp3", png_b, "png")
    song("t_jpg.mp3", "-i", front_jpg, "-map", "0", "-map", "1", "-c:a", "libmp3lame", "-b:a", "128k", "-c:v", "copy",
         "-id3v2_version", "3", "-metadata:s:v:0", "comment=Cover (front)", "-metadata", "title=JPEG の表紙")
    ans_art("t_jpg.mp3", jpg_b, "jpg")
    song("t_flac.flac", "-i", front_png, "-map", "0", "-map", "1", "-c:a", "flac", "-c:v", "copy", "-disposition:v", "attached_pic",
         "-metadata:s:v", "comment=Cover (front)", "-metadata", "title=FLAC の PNG")
    ans_art("t_flac.flac", png_b, "png")
    song("t_m4a.m4a", "-i", front_png, "-map", "0", "-map", "1", "-c:a", "aac", "-b:a", "128k", "-c:v", "copy",
         "-disposition:v", "attached_pic", "-metadata", "title=M4A の PNG")
    ans_art("t_m4a.m4a", png_b, "png")
    opus = song("t_opus.opus", "-c:a", "libopus", "-b:a", "96k", "-ar", "48000", "-metadata", "title=Opus の PNG")
    oa.rebuild(opus, oa.make_comment([oa.picture(3, b"image/png", png_b, 300, 300)]))
    ans_art("t_opus.opus", png_b, "png")
    shutil.rmtree(TMP)
    for f in sorted(os.listdir(OUT)):
        print(f"  {f}  {os.path.getsize(os.path.join(OUT, f))} バイト")


if __name__ == "__main__":
    sys.exit(main())
