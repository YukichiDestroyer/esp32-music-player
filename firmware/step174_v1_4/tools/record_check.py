# step172: レコードモードの音の計算(record.h・cassette.h と同じ整数の計算)を PC で確かめて、聞いてみる WAV を作る
#   python record_check.py 出すフォルダ
import sys, os, math
import cassette_check as cc
from cassette_check import ONE, FS, SINE, clip, song, save, rms, jump

REV = 54106
UP, DOWN = ONE // (44100 * 7 // 10), ONE // (44100 * 11 // 10)
SURF, POP, PROB, THUMP = (0, 16, 40), (0, 900, 2600), (0, 4 * 97392, 9 * 97392), (0, 2600, 5200)
M = 0xFFFFFFFF
WSTEP = (54106, 108212, 162318)
WAMP = ((25166, 5033, 0), (83886, 16777, 0))
cc.UP, cc.DOWN, cc.WSTEP, cc.WAMP = UP, DOWN, WSTEP, ((0, 0, 0),) + WAMP      # ゆれは 1・2 番(本体では 3・4 番)


def xs(x): x ^= x << 13 & M; x ^= x >> 17; x ^= x << 5 & M; return x
def tdiv(a, b): return a // b if a >= 0 else -(-a // b)
def s16(v): return v - 65536 if v >= 32768 else v


class Noise:
    def __init__(s):
        s.s, s.t = 0x2468ACE1, 0x13579BDF; s.lp = [0, 0]; s.a = [0, 0]; s.b = [0, 0]; s.ph = 0
        s.scr = [0x30000000, 0xB4000000]; s.n = None; s.dp = s.env = 0; s.pops = 0
    def drop(s): s.n = 0; s.dp = 0; s.env = 1 << 24
    def rt(s): s.t = xs(s.t); return s.t
    def pop(s, amp, r):
        s.pops += 1; u = r >> 16 & 255
        v = amp * (24 + ((u * u >> 8) * u >> 8)) >> 8
        v *= 34 if r >> 14 & 1 else -34
        for c, q in ((0, 128 + (r & 127)), (1, 128 + (r >> 7 & 127))):
            assert abs(v * q) < 2 ** 31
            s.a[c] += v * q >> 8; s.b[c] += v * q >> 8
    def add(s, level, rate, out):
        if not level: s.n = None; return out
        surf, amp = SURF[level] * 64 * rate >> 24, POP[level] * rate >> 24
        prob, step = PROB[level] * rate >> 24, REV * rate >> 24
        res = []
        for f in out:
            s.s = xs(s.s); w0 = s.s
            if s.rt() < prob: s.pop(amp, s.rt())
            for k in (0, 1):
                if (s.scr[k] - s.ph & M) >= step: continue
                s.pop(amp // 2, s.rt() | 0x00800000)
                if s.t >> 28 < 2: s.scr[k] = s.rt()
            s.ph = s.ph + step & M; th = 0
            if s.n is not None:
                if s.n in (0, 1100, 2700): s.pop(POP[level] * 3 // 2, s.rt() | 0x00C00000)
                s.n += 1; s.dp = s.dp + 5356535 & M
                th = (SINE[s.dp >> 24] * THUMP[level] >> 15) * (s.env >> 9) >> 15
                s.env -= s.env >> 11
                if s.env < 16384: s.n = None
            o = []
            for c, w in ((0, s16(w0 & 65535)), (1, s16(w0 >> 16))):
                s.lp[c] += (w - s.lp[c]) >> 3; s.a[c] -= tdiv(s.a[c], 4); s.b[c] -= tdiv(s.b[c], 16)
                m = (w - (s.lp[c] >> 1)) * surf + (1 << 20); assert abs(m) < 2 ** 31
                o.append(clip(f[c] + (m >> 21) + tdiv(s.b[c] - s.a[c], 16) + th))
            res.append(tuple(o))
        return res


class Player(cc.Player):
    def __init__(s, src, wow=0, pop=0):
        super().__init__(src, wow, pop); s.z = Noise(); s.z.drop()


if __name__ == '__main__':
    d = sys.argv[1]; os.makedirs(d, exist_ok=True); ng = 0
    def ok(name, c, info=''):
        global ng
        ng += not c; print('OK' if c else 'NG', name, info)
    db = lambda v: 20 * math.log10(max(v, 1e-9) / 32768)
    sine = lambda f, sec, a=20000: [(int(a * math.sin(2 * math.pi * f * i / FS)),) * 2 for i in range(int(FS * sec))]
    for lv in (1, 2):
        z = Noise(); o = z.add(lv, ONE, [(0, 0)] * FS * 12)
        L = [v[0] for v in o]; q = sorted(rms(L[i:i + 441]) for i in range(0, len(L) - 441, 441))[len(L) // 882]
        ok('プチプチ%d' % lv, 12 * 4 * lv * .6 < z.pops < 12 * 13 * lv, '12秒に %d回 一番大きい %.0fdBFS ふだんのサー音 %.0fdBFS 平均 %.2f' % (z.pops, db(max(map(abs, L))), db(q), sum(L) / len(L)))
        ok('左右のずれ(直流)', abs(sum(L) / len(L)) < 8)
        z = Noise(); z.drop(); o = z.add(lv, ONE, [(0, 0)] * FS)
        ok('針の音', z.n is None, '一番大きい %.0fdBFS' % db(max(abs(v[0]) for v in o[:8000])))
        z = Noise(); z.drop(); z.add(lv, ONE, [(32767, -32768)] * FS); ok('大きい音に足してもあふれない', True)
    for wow, lo, hi in ((1, .12, .2), (2, .45, .65)):
        p = Player(sine(1000, 7), wow); p.g.rate = ONE; p.play(True, 6)
        y = [v[0] for v in p.out]; zc = [i - 1 - y[i - 1] / (y[i] - y[i - 1]) for i in range(1, len(y)) if y[i - 1] < 0 <= y[i]]
        fr = [20 * FS / (zc[i + 20] - zc[i]) / 1000 - 1 for i in range(0, len(zc) - 20, 5)]; dev = max(map(abs, fr)) * 100
        ok('ゆれ%d の幅' % wow, lo <= dev <= hi, '±%.2f%% 平均 %+.3f%%' % (dev, sum(fr) / len(fr) * 100))
    p = Player([(0, 0)] * 200000); p.play(True, .9); a = p.pos; p.play(False, 1.3); b = p.pos
    ok('動き出し・止まる長さ', abs(a / FS - .55) < .01 and abs((b - a) / FS - .55) < .01, '%.3f %.3f' % (a / FS, (b - a) / FS))
    s = sine(440, 4); p = Player(s, 1); p.play(True, 1.2); p.play(False, 1.3); p.play(True, 1); ok('段差', jump(p.out) <= jump(s) * 1.02 + 2)
    sg = song(13)
    for name, wow, pop in (('1_元の音', 0, 0), ('2_最初の設定(弱いゆれ・小さいプチプチ)', 1, 1), ('3_強いゆれ・大きいプチプチ', 2, 2)):
        p = Player(sg, wow, pop); p.g.rate = 0 if pop else ONE
        p.play(True, 7); p.play(False, 1.5 if pop else .1); p.play(True, 2.5); save(d + '/' + name + '.wav', p.out)
    print('全部 OK' if not ng else 'NG %d' % ng)