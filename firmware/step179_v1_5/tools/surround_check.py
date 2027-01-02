# step177: surround.h と同じ整数の計算を Python でして、聞こえ方の数字と、シリアル surtest の答えを出す(numpy が要る)
#   python surround_check.py
import math, struct
import numpy as np

RING, NEAR, WET = 512, 32, 4096
f32 = lambda v: struct.unpack('<f', struct.pack('<f', v))[0]
rnd = lambda v: int(math.floor(abs(v) + .5)) * (1 if v >= 0 else -1)
lpA = lambda fc, fs: rnd((1 - math.exp(-6.2831853 * fc / fs)) * 32768)
lpB = lambda fc, fs: rnd((1 - math.exp(-6.2831853 * fc / fs)) * 1024)
fr = lambda ms, fs: rnd(ms * fs / 1000)
clip = lambda v: max(-32768, min(32767, v))


def knee(v):
    T, M = 26000, 6767
    if v > T:
        o = min(v - T, 200000)
        return T + o * M // (o + M)
    if v < -T:
        o = min(-T - v, 200000)
        return -T - o * M // (o + M)
    return v


class Par:
    def __init__(p, mode, fs):
        s = mode >= 2
        p.mid = 5900 if s else 6060
        p.side = 7780 if s else 6060
        p.itd = fr(.40 if s else .26, fs)
        p.aF = lpB(600 if s else 700, fs)
        p.gFL, p.gFH = (3280, 490) if s else (3690, 900)
        p.d = [fr(x, fs / 2) for x in (7.3, 11.9, 16.3, 20.7)]
        p.g = [1720, 1310, 1060, 820] if s else [980, 740, 570, 410]
        p.aL, p.aH = lpB(5000, fs / 2), lpB(250, fs / 2)


class Core:
    def __init__(c, mode, fs, wet=0):
        c.p = Par(mode, fs)
        c.f = [(0, 0)] * RING
        c.n = [(0, 0)] * NEAR
        c.w = c.h = 0
        c.z = {k: [0, 0] for k in 'FLH'}
        c.hold = c.echo = (0, 0)
        c.wet = wet

    def lq(c, k, i, x, a):
        z = c.z[k]
        z[i] += (((x << 4) - z[i]) * a) >> 10
        return z[i] >> 4

    def mix(c, x, y): return clip(x + (((knee(y) - x) * c.wet) >> 12))

    def stereo(c, src):
        p, out = c.p, []
        for l, r in src:
            md, sd = ((l + r) * p.mid) >> 14, ((l - r) * p.side) >> 14
            u, v = md + sd, md - sd
            assert abs(u) <= 32768 and abs(v) <= 32768
            c.n[c.w % NEAR] = (u, v)
            o = c.n[(c.w - p.itd) % NEAR]
            a, b = c.lq('F', 0, o[1], p.aF), c.lq('F', 1, o[0], p.aF)
            yl = u + ((a * p.gFL + (o[1] - a) * p.gFH) >> 13)
            yr = v + ((b * p.gFL + (o[0] - b) * p.gFH) >> 13)
            if c.w & 1:
                c.f[c.h % RING] = ((c.hold[0] + u) >> 1, (c.hold[1] + v) >> 1)
                tl = tr = 0
                for k in range(4):
                    e = c.f[(c.h - p.d[k]) % RING]
                    x = (k & 1) ^ 1
                    tl += e[x] * p.g[k]
                    tr += e[x ^ 1] * p.g[k]
                c.h += 1
                c0, c1 = c.lq('L', 0, tl >> 13, p.aL), c.lq('L', 1, tr >> 13, p.aL)
                n = (c0 - c.lq('H', 0, c0, p.aH), c1 - c.lq('H', 1, c1, p.aH))
                yl, yr = yl + ((c.echo[0] + n[0]) >> 1), yr + ((c.echo[1] + n[1]) >> 1)
                c.echo = n
            else:
                c.hold = (u, v)
                yl, yr = yl + c.echo[0], yr + c.echo[1]
            out.append((c.mix(l, yl), c.mix(r, yr)))
            c.wet = min(WET, c.wet + 4)
            c.w += 1
        return out


class Rear:                                # 5.1ch などの後ろ。fl, fr(真ん中も), rl, rr は 16bit × 割合
    def __init__(c, mode, fs, wet=0):
        s = mode >= 2
        c.aN, c.gL, c.gH = lpA(3000, fs), 9011 if s else 8192, 3280 if s else 4506
        c.d, c.g = fr(9.1, fs), 2870 if s else 1640
        c.s, c.z, c.wet = [(0, 0)] * 1024, [0, 0], wet
        c.w = 0

    def lp(c, i, x):
        c.z[i] += (((x << 8) - c.z[i]) * c.aN) >> 15
        return c.z[i] >> 8

    def mix(c, src):
        out = []
        for fl, fr_, rl, rr in src:
            l, r = (rl + 16384) >> 15, (rr + 16384) >> 15
            c.s[c.w & 1023] = (l, r)
            o = c.s[(c.w - c.d) & 1023]
            a, b = c.lp(0, l), c.lp(1, r)
            yl, yr = (a * c.gL + (l - a) * c.gH + o[1] * c.g) >> 13, (b * c.gL + (r - b) * c.gH + o[0] * c.g) >> 13
            out.append((clip(((fl + 16384) >> 15) + l + (((yl - l) * c.wet) >> 12)), clip(((fr_ + 16384) >> 15) + r + (((yr - r) * c.wet) >> 12))))
            c.wet = min(WET, c.wet + 4)
            c.w += 1
        return out


def fnv(out):
    h = 2166136261
    for l, r in out:
        for v in (l, r):
            for b in (v & 255, v >> 8 & 255):
                h = ((h ^ b) * 16777619) & 0xffffffff
    return h


class Rng:                                 # xorshift32
    def __init__(g): g.x = 0x12345678
    def __call__(g):
        x = g.x
        x ^= x << 13 & 0xffffffff
        x ^= x >> 17
        x ^= x << 5 & 0xffffffff
        g.x = x
        return x


def s16(v, sh):
    v &= 0xffff
    return (v - 65536 if v & 0x8000 else v) >> sh


def db(x): return 20 * np.log10(np.maximum(np.abs(x), 1e-9))


def bands(y, fs=44100):
    Y = np.abs(np.fft.rfft(np.array(y, float), 16384))
    f = np.fft.rfftfreq(16384, 1 / fs)
    return [10 * np.log10(np.mean(Y[(f >= a) & (f < b)] ** 2) + 1e-9) for a, b in ((60, 200), (200, 700), (700, 2000), (2000, 5000), (5000, 9000), (9000, 16000))]


if __name__ == '__main__':
    N = 6000
    A = 16000
    print('帯域 60-200 / 200-700 / 700-2k / 2k-5k / 5k-9k / 9k-16k Hz(dB、元の音 = 0)')
    ref = bands([A])
    for mode in (1, 2):
        nm = {1: '弱い', 2: '強い'}[mode]
        for who, x in (('真ん中', (A, A)), ('左だけ', (A, 0))):
            o = Core(mode, 44100, WET).stereo([x] + [(0, 0)] * N)
            l, r = [v[0] for v in o], [v[1] for v in o]
            print('ステレオ %s %s 左耳 %s' % (nm, who, ' '.join('%5.1f' % (a - b) for a, b in zip(bands(l), ref))))
            if who == '左だけ': print('            右耳 %s' % ' '.join('%5.1f' % (a - b) for a, b in zip(bands(r), ref)))
        for who, x in (('前左', (A, 0, 0, 0)), ('後ろ左', (0, 0, A, 0))):
            o = Rear(mode, 44100, WET).mix([tuple(v * 32768 for v in x)] + [(0,) * 4] * N)
            o = Core(mode, 44100, WET).stereo(o)
            print('5.1ch %s %s 左耳 %s / 右耳 %s' % (nm, who, ' '.join('%5.1f' % (a - b) for a, b in zip(bands([v[0] for v in o]), ref)),
                                                 ' '.join('%5.1f' % (a - b) for a, b in zip(bands([v[1] for v in o]), ref))))
    # 大きさ(雑音。左右 半分くらい同じ)と、割れ方
    g = np.random.default_rng(1)
    c, a, b = g.normal(0, 1, (3, 9000))
    w = np.stack([c + .7 * a, c + .7 * b]) * 4000
    src = [tuple(int(v) for v in np.clip(p, -32768, 32767)) for p in w.T]
    for mode in (1, 2):
        o = np.array(Core(mode, 44100, WET).stereo(src), float)[2000:]
        print('大きさ ステレオ %d: %.1f dB' % (mode, 20 * math.log10(np.std(o) / np.std(np.array(src, float)[2000:]))))
    full = [((32767, 32767) if i // 300 % 2 else (-32768, -32768)) for i in range(3000)]
    o = np.array(Core(2, 44100, WET).stereo(full))
    print('いっぱいの音: 最大 %d 最小 %d' % (o.max(), o.min()))
    # surtest の答え: xorshift32 の音。前半は小さく、後半はいっぱい
    res = []
    for multi in (0, 1):
        for mode in (1, 2):
            r = Rng()
            src = []
            for i in range(5000):
                sh = 1 if i < 3000 else 0
                if not multi:
                    v = r()
                    src.append((s16(v, sh), s16(v >> 16, sh)))
                else:
                    v, u = r(), r()
                    src.append(tuple(k * 14000 for k in (s16(v, sh), s16(v >> 16, sh), s16(u, sh), s16(u >> 16, sh))))
            res.append(fnv(Rear(mode, 44100).mix(src) if multi else Core(mode, 44100).stereo(src)))
    print('SUR_ANS = { %s }' % ', '.join('0x%08Xu' % v for v in res))
