# step167: カセットモードの音の計算(cassette.h と同じ整数の計算)を PC で確かめて、聞いてみる WAV を作る
#   python cassette_check.py 出すフォルダ
import sys, os, math, wave, array, random
from make_cas_table import table, SINE

ONE = 1 << 24
DOWN = ONE // (44100 * 55 // 100)
UP = ONE // (44100 * 35 // 100)
FADE = 176
FS = 44100
TAPS = 8
COEF = table()
WSTEP = (58435, 165567, 710963)
WAMP = ((0, 0, 0), (30199, 13422, 8389), (105696, 46976, 30199))
HISS = (0, 45, 150)
M32 = 2 ** 32


def next_rate(r, run):
    if run: return min(ONE, r + UP)
    return 0 if r <= DOWN else r - DOWN


def clip(v): return max(-32768, min(32767, v))


class Glide:
    def __init__(s, wow=0):
        s.rate = 0; s.ph = 0; s.wp = [0, 0, 0]; s.wow = wow; s.h = [(0, 0)] * TAPS; s.lp = [0, 0]

    def mul(s): return ONE + sum((SINE[s.wp[i] >> 24] * WAMP[s.wow][i]) >> 15 for i in range(3))

    def need(s, run, n):
        r, ph, w, k = s.rate, s.ph, s.mul(), 0
        for _ in range(n):
            r = next_rate(r, run); ph += w if r == ONE else r * w >> 24
            while ph >= ONE: ph -= ONE; k += 1
        assert k <= n + 1
        return k

    def render(s, run, src, n):
        w = s.mul()
        for i in range(3): s.wp[i] = (s.wp[i] + WSTEP[i] * n) % M32
        b = s.h + src; at = 0; out = []
        for _ in range(n):
            s.rate = next_rate(s.rate, run); s.ph += w if s.rate == ONE else s.rate * w >> 24
            while s.ph >= ONE: s.ph -= ONE; at += 1
            c = COEF[s.ph >> 16]; o = []
            a = 32768 if s.rate >= ONE // 2 else s.rate >> 8
            v = 32768 if s.rate >= ONE // 4 else s.rate >> 7
            for ch in (0, 1):
                y = clip((8192 + sum(b[at + k][ch] * c[k] for k in range(TAPS))) >> 14)
                if a == 32768: s.lp[ch] = y * 16
                else:
                    s.lp[ch] += ((y * 16 - s.lp[ch]) * a) >> 15
                    y = ((s.lp[ch] >> 4) * v) >> 15
                assert -32768 <= y <= 32767
                o.append(y)
            out.append(tuple(o))
        assert at == len(src), (at, len(src))
        s.h = b[at:at + TAPS]
        return out


class Hiss:
    def __init__(s): s.s = 0x1234567; s.lp = [0, 0]
    def add(s, level, rate, out):
        amp = HISS[level] * 64 * rate >> 24
        if not amp: return out
        res = []
        for f in out:
            x = s.s; x ^= x << 13 & 0xFFFFFFFF; x ^= x >> 17; x ^= x << 5 & 0xFFFFFFFF; s.s = x
            w = [x & 0xFFFF, x >> 16]; o = []
            for c in (0, 1):
                v = w[c] - 65536 if w[c] >= 32768 else w[c]
                s.lp[c] += (v - s.lp[c]) >> 3
                m = (v - (s.lp[c] * 3 >> 2)) * amp + (1 << 20)
                assert abs(m) < 2 ** 31
                o.append(clip(f[c] + (m >> 21)))
            res.append(tuple(o))
        return res


def at(p, n, q, rev):
    i, f = q >> 16, (q & 0xFFFF) >> 1
    j = min(i + 1, n - 1)
    if rev: i, j = n - 1 - i, n - 1 - j
    return [p[i][c] + ((p[j][c] - p[i][c]) * f >> 15) for c in (0, 1)]


def wind(p, step, rev):
    n = len(p); end = n << 16; pos = 0; out = []
    assert end + step < 2**32
    while pos < end - 65536:
        a = at(p, n, pos, rev); q = pos + step // 2
        b = at(p, n, q if q < end else end - 1, rev)
        k, m = pos // step, (end - 65536 - pos) // step
        e = min(k, m)
        g = 8192 if e >= FADE else e * 8192 // FADE
        out.append(tuple((a[c] + b[c]) * g >> 15 for c in (0, 1)))
        pos += step
    return out


def song(sec):
    """作り物の曲(実際の曲は使わない): 太鼓・低音・分散和音"""
    rnd = random.Random(1); n = int(sec * FS); buf = [0.0] * n; bufr = [0.0] * n
    def tone(t0, dur, f, amp, pan, kind):
        a = int(t0 * FS)
        for i in range(int(dur * FS)):
            if a + i >= n: break
            t = i / FS; env = math.exp(-4 * t / dur) * min(1, t * 400)
            ph = 2 * math.pi * f * t
            v = math.sin(ph) + (0.4 * math.sin(2 * ph) + 0.2 * math.sin(3 * ph) if kind else 0)
            buf[a + i] += amp * v * env * (1 - pan); bufr[a + i] += amp * v * env * pan
    beat = 0.5; chords = [(57, 60, 64, 69), (53, 57, 60, 65), (48, 52, 55, 60), (55, 59, 62, 67)]
    f = lambda m: 440 * 2 ** ((m - 69) / 12)
    for b in range(int(sec / beat)):
        t = b * beat; ch = chords[(b // 4) % 4]
        a = int(t * FS)
        for i in range(int(0.18 * FS)):       # 大太鼓
            if a + i >= n: break
            x = i / FS; v = 0.5 * math.sin(2 * math.pi * (50 * x + 6 * (1 - math.exp(-30 * x)))) * math.exp(-18 * x)
            buf[a + i] += v; bufr[a + i] += v
        a = int((t + beat / 2) * FS)
        for i in range(int(0.05 * FS)):       # シンバル
            if a + i >= n: break
            v = 0.12 * rnd.uniform(-1, 1) * math.exp(-i / FS * 70)
            buf[a + i] += v; bufr[a + i] += v
        tone(t, 0.45, f(ch[0] - 24), 0.22, 0.5, 1)
        for k in range(2): tone(t + k * beat / 2, 0.4, f(ch[(b * 2 + k) % 4] + 12), 0.2, 0.35 + 0.3 * k, 1)
    pk = max(max(map(abs, buf)), max(map(abs, bufr)))
    return [(int(l / pk * 28000), int(r / pk * 28000)) for l, r in zip(buf, bufr)]


def save(path, fr):
    a = array.array('h')
    for l, r in fr: a.append(l); a.append(r)
    with wave.open(path, 'wb') as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(FS); w.writeframes(a.tobytes())


def jump(fr): return max(abs(fr[i][0] - fr[i - 1][0]) for i in range(1, len(fr)))


class Player:
    """casFill と同じ流れ"""
    def __init__(s, src, wow=0, hiss=0):
        s.src = src; s.pos = 0; s.g = Glide(wow); s.out = []; s.varied = False; s.prime = True; s.z = Hiss(); s.hiss = hiss
    def take(s, k): x = s.src[s.pos:s.pos + k]; s.pos += k; return x
    def play(s, run, sec, blk=64):
        left = int(sec * FS); g = s.g
        while left > 0:
            n = min(blk, left); left -= n
            if run and g.rate == ONE and not g.wow:
                o = []
                if s.varied: o = g.h[4:]; s.varied = False        # 受け取って まだ出していない 4フレームを先に
                o += s.take(n - len(o))
                g.h[:4] = o[-4:]; g.ph = 0; s.prime = True
            elif not run and g.rate == 0: o = [(0, 0)] * n
            else:
                if s.prime: g.h[4:] = s.take(4); s.prime = False
                o = g.render(run, s.take(g.need(run, n)), n); s.varied = True
            s.out += s.z.add(s.hiss, g.rate, o)
    def wind(s, d, sec, speed=2.6, piece=0.36):
        t = 0.0; tgt = s.pos; n = int(piece * FS); step = int(speed * 65536); last = 0
        while t < sec:
            k = 8 if t < 2 else 16 if t < 5 else 32
            tgt = max(0, min(len(s.src) - n, tgt + int(d * last * k * FS)))
            a = max(0, tgt - n) if d < 0 else tgt
            o = wind(s.src[a:a + n], step, d < 0); s.out += o; last = len(o) / FS; t += last
            if d < 0 and tgt == 0: break
        s.pos = tgt; s.g = Glide(s.g.wow); s.prime = True; s.varied = False


def rms(x): return math.sqrt(sum(v * v for v in x) / len(x))


if __name__ == '__main__':
    d = sys.argv[1]; os.makedirs(d, exist_ok=True)
    ng = 0
    def ok(name, c, info=''):
        global ng
        ng += not c; print('OK' if c else 'NG', name, info)
    sine = lambda f, sec, a=20000: [(int(a * math.sin(2 * math.pi * f * i / FS)),) * 2 for i in range(int(FS * sec))]
    # 1) 一番大きい音(±32767 の矩形波・雑音)でもあふれない(assert)。区切り方で変わらない
    rnd = random.Random(2)
    x = [(32767, -32768) if (i // 7) % 2 else (-32768, 32767) for i in range(60000)]
    for i in range(20000, 40000): x[i] = (rnd.choice((-32768, 32767)), rnd.randint(-32768, 32767))
    outs = []
    for blk in (64, 17, 5):
        p = Player(x); p.play(True, 0.5, blk); p.play(False, 0.6, blk); p.play(True, 0.2, blk); p.play(False, 0.4, blk); outs.append((p.out, p.pos))
    n = int(0.34 * FS)
    ok('区切り方で同じ', outs[0][0][:n] == outs[1][0][:n] == outs[2][0][:n] and max(o[1] for o in outs) - min(o[1] for o in outs) <= 2, [o[1] for o in outs])
    p = Player(x, 2, 2); p.play(True, 1); ok('大きい音 + 強いゆれ + 大きいサー音', True)
    # 2) 使う量: 止まるまで 約0.275秒分、動き出すまで 約0.175秒分
    p = Player([(0, 0)] * 100000); p.play(True, 0.4); a = p.pos; p.play(False, 0.6); b = p.pos
    ok('動き出しに使う長さ', abs(a / FS - 0.4 + 0.175) < 0.01, '%.3f秒' % (a / FS))
    ok('止まるまでに使う長さ', abs((b - a) / FS - 0.275) < 0.01, '%.3f秒' % ((b - a) / FS))
    # 3) つなぎ目で段差が出ない(440Hz)。途中で ゆれを入れる・切るときも
    s = sine(440, 4)
    p = Player(s); p.play(True, 1); p.play(False, 0.7); p.play(True, 1); p.g.wow = 1; p.play(True, 0.3); p.g.wow = 0; p.play(True, 0.3)
    ok('段差', jump(p.out) <= jump(s) * 1.02 + 2, '%d(元 %d)' % (jump(p.out), jump(s)))
    ok('止まったら無音', p.out[int(1.65 * FS)] == (0, 0))
    # 4) ゆれ: 高さの変わる幅・平均・ゆれ以外の雑音(高い音)
    for wow, lo, hi in ((1, 0.20, 0.33), (2, 0.70, 1.15)):
        p = Player(sine(1000, 7), wow); p.g.rate = ONE; p.play(True, 6)
        y = [v[0] for v in p.out]; zc = []
        for i in range(1, len(y)):
            if y[i - 1] < 0 <= y[i]: zc.append(i - 1 + -y[i - 1] / (y[i] - y[i - 1]))
        fr = [20 * FS / (zc[i + 20] - zc[i]) / 1000 - 1 for i in range(0, len(zc) - 20, 5)]
        dev = max(map(abs, fr)) * 100
        ok('ゆれ%d の幅' % wow, lo <= dev <= hi, '±%.2f%% 平均 %+.3f%% 使った長さ %.4f秒/6秒' % (dev, sum(fr) / len(fr) * 100, p.pos / FS))
        ok('ゆれ%d の大きさ' % wow, abs(20 * math.log10(rms(y) / rms([v[0] for v in s]))) < 0.05)
    for f in (1000, 6000, 12000, 16000):      # 同じ位置の本当の sin と比べる
        g = Glide(1); g.rate = ONE; src = sine(f, 1.2); pos = 3.0; e = []; ph = 0; at0 = 0
        g.h = src[:8]; at0 = 8; base = 0
        for _ in range(600):
            k = g.need(True, 64); w = g.mul(); ph0 = g.ph; o = g.render(True, src[at0:at0 + k], 64); at0 += k
            for i in range(64):
                t = base + 3 + (ph0 + w * (i + 1)) / ONE
                e.append(o[i][0] - 20000 * math.sin(2 * math.pi * f * t / FS))
            base += k
        sn = 20 * math.log10(20000 / math.sqrt(2) / rms(e)); ok('間の点 %dHz' % f, sn > (55 if f < 2000 else 40 if f < 10000 else 20), 'SN %.0fdB' % sn)
    # 5) サー音の大きさ
    for lv, w0, w1 in ((1, -64, -57), (2, -56, -49)):
        z = Hiss(); o = z.add(lv, ONE, [(0, 0)] * 44100); db = 20 * math.log10(rms([v[0] for v in o]) / 32768 * math.sqrt(2))
        c = sum(a * b for a, b in o) / 44100 / rms([v[0] for v in o]) ** 2
        ok('サー音%d' % lv, w0 < db < w1 and abs(c) < 0.05 and abs(sum(v[0] for v in o) / 44100) < 1, '%.1fdBFS 左右の似かた %.3f' % (db, c))
    # 6) 切れ端: 長さ・両端が 0・巻き戻しは逆向き(高さは 2.6倍)
    w = wind(s[:15876], int(2.6 * 65536), True)
    ok('切れ端の長さ', abs(len(w) - 15876 / 2.6) < 3, '%d フレーム = %.0fms' % (len(w), len(w) / 44.1))
    ok('切れ端の両端', abs(w[0][0]) < 200 and abs(w[-1][0]) < 200)
    zc = sum(1 for i in range(1, len(w)) if w[i - 1][0] < 0 <= w[i][0]) / (len(w) / FS)
    ok('切れ端の高さ', abs(zc / 440 - 2.6) < 0.05, '%.2f倍' % (zc / 440))
    ok('大きい音の切れ端', max(abs(v[0]) for v in wind(x[:15876], int(3 * 65536), False)) <= 16384)
    # 聞いてみる音
    sg = song(14)
    for name, wow, hiss in (('1_テープの音 なし', 0, 0), ('2_弱いゆれ・小さいサー音(最初の設定)', 1, 1), ('3_強いゆれ・大きいサー音', 2, 2)):
        p = Player(sg, wow, hiss); p.play(True, 6); p.play(False, 1); p.play(True, 2); save(d + '/' + name + '.wav', p.out)
    print('全部 OK' if not ng else 'NG %d' % ng)
