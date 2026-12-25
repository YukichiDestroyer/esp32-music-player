# step112: oggarttest 用の試験ファイルを作る(ffmpeg を使う)
#   python step112_ogg_art/tools/make_oggart_tests.py  → step112_ogg_art/oggart/ に .ogg・.opus と答え(名前.art.jpg)
#   SD の /oggart にフォルダごとコピーして、シリアル oggarttest。答えが無いファイルは「絵なし」が正しい
#
#   音は ffmpeg で作り、コメントのパケット(Vorbis の 2つ目・OpusTags)をこの道具で作り直して、頭のページを書き直す
#   (後ろの音のページはそのまま。ページの番号と CRC だけ付け直す)。絵は METADATA_BLOCK_PICTURE(base64 の FLAC の PICTURE)
#
#   va.ogg   : 裏表紙(4)の JPEG → 表紙(3)の JPEG。答え = 表紙
#   vo.ogg   : そのほか(0)の JPEG → 表紙の PNG。答え = そのほかの JPEG(PNG は使わない)
#   ob.opus  : 表紙の大きな JPEG(いくつものページにまたがる)
#   ws.opus  : 表紙の JPEG。base64 を 76 字ごとに改行(空白を飛ばせるか)
#   big.opus : 表紙の 1MB を超える JPEG → そのほかの小さな JPEG。答え = 小さな方
#   cov.ogg  : 古い COVERART(base64 の JPEG だけ)
#   png.opus : 表紙の PNG だけ → 絵なし
#   no.ogg   : 絵なし
import base64
import os
import shutil
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "oggart")
TMP = os.path.join(OUT, "_tmp")
FF = shutil.which("ffmpeg") or r"C:\ffmpeg\bin\ffmpeg.exe"


def ff(*args):
    cmd = [FF, "-hide_banner", "-loglevel", "error", "-y"] + list(args)
    if subprocess.run(cmd).returncode != 0:
        raise RuntimeError("ffmpeg に失敗: " + " ".join(cmd))


def image(name, w, h, q, src="testsrc2", noise=False):
    out = os.path.join(TMP, name)
    vf = f"color=c=gray:s={w}x{h},noise=alls=100:allf=t" if noise else f"{src}=s={w}x{h}"
    extra = ["-q:v", str(q)] if name.endswith(".jpg") else []
    ff("-f", "lavfi", "-i", vf, "-frames:v", "1", *extra, out)
    return open(out, "rb").read()


# ---- Ogg のページ ----
CRC = []
for i in range(256):
    r = i << 24
    for _ in range(8):
        r = ((r << 1) ^ 0x04C11DB7) if r & 0x80000000 else r << 1
    CRC.append(r & 0xFFFFFFFF)


def crc(b):
    c = 0
    for x in b:
        c = ((c << 8) & 0xFFFFFFFF) ^ CRC[((c >> 24) ^ x) & 0xFF]
    return c


def pages(b):
    p = 0
    while p < len(b):
        assert b[p:p + 4] == b"OggS", p
        n = b[p + 26]
        lace = b[p + 27:p + 27 + n]
        body = sum(lace)
        yield dict(flags=b[p + 5], gran=b[p + 6:p + 14], serial=b[p + 14:p + 18], lace=lace,
                   body=b[p + 27 + n:p + 27 + n + body])
        p += 27 + n + body


def page(flags, gran, serial, seq, lace, body):
    h = b"OggS\0" + bytes([flags]) + gran + serial + struct.pack("<I", seq) + b"\0\0\0\0" + bytes([len(lace)]) + bytes(lace)
    h = bytearray(h + body)
    struct.pack_into("<I", h, 22, crc(h))
    return bytes(h)


def rebuild(path, newComment):
    b = open(path, "rb").read()
    ps = list(pages(b))
    opus = ps[0]["body"].startswith(b"OpusHead")
    nhead = 2 if opus else 3
    packets, cur, used = [], b"", 0
    for i, pg in enumerate(ps):
        off = 0
        for l in pg["lace"]:
            cur += pg["body"][off:off + l]
            off += l
            if l < 255:
                packets.append(cur)
                cur = b""
        if len(packets) >= nhead:
            used = i + 1
            break
    assert len(packets) == nhead and cur == b""
    serial = ps[0]["serial"]
    packets[1] = newComment(packets[1], opus)
    out = [page(2, b"\0" * 8, serial, 0, [len(packets[0])], packets[0])]
    seq = 1
    # 残りの頭のパケットを並べて、255 区切りずつページに
    segs = []                          # (長さ, パケットがここで終わるか)
    data = b""
    for pk in packets[1:]:
        n = len(pk)
        while n >= 255:
            segs.append((255, False))
            n -= 255
        segs.append((n, True))
        data += pk
    pos, cont = 0, False
    while segs:
        take = segs[:255]
        segs = segs[255:]
        lace = [s for s, _ in take]
        body = data[pos:pos + sum(lace)]
        pos += sum(lace)
        ends = any(e for _, e in take)
        gran = b"\0" * 8 if ends else b"\xff" * 8
        out.append(page(1 if cont else 0, gran, serial, seq, lace, body))
        seq += 1
        cont = not take[-1][1]
    for pg in ps[used:]:
        out.append(page(pg["flags"], pg["gran"], serial, seq, list(pg["lace"]), pg["body"]))
        seq += 1
    open(path, "wb").write(b"".join(out))


def comments_of(pk, opus):
    p = 8 if opus else 7
    vl = struct.unpack("<I", pk[p:p + 4])[0]
    vendor = pk[p + 4:p + 4 + vl]
    p += 4 + vl
    n = struct.unpack("<I", pk[p:p + 4])[0]
    p += 4
    cs = []
    for _ in range(n):
        l = struct.unpack("<I", pk[p:p + 4])[0]
        cs.append(pk[p + 4:p + 4 + l])
        p += 4 + l
    return vendor, cs


def make_comment(extra):
    def f(pk, opus):
        vendor, cs = comments_of(pk, opus)
        cs = cs + extra
        b = (b"OpusTags" if opus else b"\x03vorbis") + struct.pack("<I", len(vendor)) + vendor + struct.pack("<I", len(cs))
        for c in cs:
            b += struct.pack("<I", len(c)) + c
        return b if opus else b + b"\x01"
    return f


def picture(ptype, mime, data, w=0, h=0, wrap=False):
    blk = struct.pack(">II", ptype, len(mime)) + mime + struct.pack(">I", 4) + b"desc" + struct.pack(">IIIII", w, h, 24, 0, len(data)) + data
    s = base64.b64encode(blk)
    if wrap:
        s = b"\n".join(s[i:i + 76] for i in range(0, len(s), 76))
    return b"METADATA_BLOCK_PICTURE=" + s


def song(name, title, extra):
    out = os.path.join(OUT, name)
    src = ["-f", "lavfi", "-i", "aevalsrc=exprs='0.4*sin(2*PI*(330+60*t)*t)|0.4*sin(2*PI*(440-40*t)*t)':s=48000:d=6"]
    codec = ["-c:a", "libopus", "-b:a", "96k"] if name.endswith(".opus") else ["-c:a", "libvorbis", "-q:a", "4", "-ar", "44100"]
    ff(*src, *codec, "-metadata", "title=" + title, "-metadata", "artist=絵の試験", "-metadata", "album=Ogg の絵", out)
    rebuild(out, make_comment(extra))


def answer(name, data):
    open(os.path.join(OUT, os.path.splitext(name)[0] + ".art.jpg"), "wb").write(data)


def main():
    if os.path.isdir(OUT):
        shutil.rmtree(OUT)
    os.makedirs(TMP)
    front = image("front.jpg", 240, 240, 3)
    back = image("back.jpg", 120, 120, 8, src="smptebars")
    other = image("other.jpg", 160, 160, 5, src="rgbtestsrc")
    pngf = image("front.png", 64, 64, 0)
    large = image("large.jpg", 900, 900, 2)
    huge = image("huge.jpg", 1400, 1400, 1, noise=True)
    if len(huge) <= 1024 * 1024:
        huge = image("huge.jpg", 2000, 2000, 1, noise=True)
    assert len(huge) > 1024 * 1024, len(huge)
    song("va.ogg", "裏表紙と表紙", [picture(4, b"image/jpeg", back, 120, 120), picture(3, b"image/jpeg", front, 240, 240)])
    answer("va.ogg", front)
    song("vo.ogg", "JPEG と PNG", [picture(0, b"image/jpeg", other, 160, 160), picture(3, b"image/png", pngf, 64, 64)])
    answer("vo.ogg", other)
    song("ob.opus", "大きな表紙", [picture(3, b"image/jpeg", large, 900, 900)])
    answer("ob.opus", large)
    song("ws.opus", "改行入り", [picture(3, b"image/jpeg", front, 240, 240, wrap=True)])
    answer("ws.opus", front)
    song("big.opus", "1MB を超える表紙", [picture(3, b"image/jpeg", huge), picture(0, b"image/jpeg", other)])
    answer("big.opus", other)
    song("cov.ogg", "古い COVERART", [b"COVERARTMIME=image/jpeg", b"COVERART=" + base64.b64encode(back)])
    answer("cov.ogg", back)
    song("png.opus", "PNG だけ", [picture(3, b"image/png", pngf, 64, 64)])
    song("no.ogg", "絵なし", [])
    shutil.rmtree(TMP)
    for f in sorted(os.listdir(OUT)):
        print(f"  {f}  {os.path.getsize(os.path.join(OUT, f))} バイト")


if __name__ == "__main__":
    sys.exit(main())
