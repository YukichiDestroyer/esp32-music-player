# step114: step112 の oggarttest の答えのうち、step113 で PNG を受けるようになって変わった 2つを作る。
#   python step114_stack_check/tools/make_oggart_png_answers.py
#   → step114_stack_check/oggart_add/ に vo.art.png・png.art.png
#   SD の /oggart にこの 2つを足す(vo.art.jpg は残してよい。oggarttest は .art.png を先に見る)。
#   絵は step112_ogg_art/oggart の曲から取り出す(作り直さないので同じ中身)。
import base64, os, re, struct, sys

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.dirname(HERE)
SRC = os.path.join(os.path.dirname(STEP), "step112_ogg_art", "oggart")
OUT = os.path.join(STEP, "oggart_add")


def packets_head(b):
    # 頭のページの中身をつなぐ(コメントのパケットが入っていれば十分)
    out = bytearray()
    p = 0
    while p + 27 <= len(b) and b[p:p + 4] == b"OggS":
        n = b[p + 26]
        lace = b[p + 27:p + 27 + n]
        body = p + 27 + n
        size = sum(lace)
        out += b[body:body + size]
        p = body + size
        if len(out) > 4 * 1024 * 1024:
            break
    return bytes(out)


def pictures(b):
    data = packets_head(b)
    for m in re.finditer(rb"METADATA_BLOCK_PICTURE=", data):
        s = m.end()
        e = s
        while e < len(data) and (chr(data[e]).isalnum() or data[e] in b"+/=-_\r\n "):
            e += 1
        raw = re.sub(rb"\s", b"", data[s:e]).replace(b"-", b"+").replace(b"_", b"/")
        raw = raw[:len(raw) // 4 * 4]
        try:
            pic = base64.b64decode(raw)
        except Exception:
            continue
        ptype, ml = struct.unpack(">II", pic[:8])
        mime = pic[8:8 + ml]
        q = 8 + ml
        dl = struct.unpack(">I", pic[q:q + 4])[0]
        q += 4 + dl + 16
        n = struct.unpack(">I", pic[q:q + 4])[0]
        yield ptype, mime, pic[q + 4:q + 4 + n]


def main():
    os.makedirs(OUT, exist_ok=True)
    for name in ("vo.ogg", "png.opus"):
        b = open(os.path.join(SRC, name), "rb").read()
        got = [d for t, m, d in pictures(b) if t == 3 and d[:4] == b"\x89PNG"]
        if len(got) != 1:
            sys.exit(f"{name}: 表紙の PNG が {len(got)} 個")
        dst = os.path.join(OUT, os.path.splitext(name)[0] + ".art.png")
        open(dst, "wb").write(got[0])
        print(f"{name} → {os.path.basename(dst)} {len(got[0])} バイト")


main()
