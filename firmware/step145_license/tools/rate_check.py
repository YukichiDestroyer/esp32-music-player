# step115: 周波数を直す所を PC で確かめる(ESP32 と同じ整数の計算)
#   python step115_any_rate/tools/rate_check.py
#   1) decimate.cpp(半分にする)を 88.2k・96k・176.4k・192k で: 1kHz の大きさ・SN・12kHz に折り返す音・区切り方で変わらないか
#   2) varresample.cpp(vr)を step 0.12〜0.73(8k〜32kHz、高さ 0 と −6)で、maxIn で分けて渡す: 1kHz の大きさ・SN・長さ
import math, os, random, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.dirname(HERE)


def table(name):
    src = open(os.path.join(STEP, "dec_tables.h"), encoding="utf-8").read()
    m = re.search(r"static const int16_t " + name + r"\[\d+\] = \{(.*?)\};", src, re.S)
    return [int(v) for v in m.group(1).replace("\n", " ").split(",") if v.strip()]


A, B = table("DEC_A"), table("DEC_B")
CHUNK = 576


def clip(v):
    return 32767 if v > 32767 else -32768 if v < -32768 else v


class Stage:
    def __init__(self, h):
        self.h = h
        self.half = len(h)
        self.keep = 4 * len(h) - 2
        self.w = [0] * (2 * self.keep)
        self.skip = False

    def run(self, x):  # x: 左右交互のリスト
        n = len(x) // 2
        w = self.w + x
        c = self.keep // 2
        out = []
        for j in range(n):
            sk = self.skip
            self.skip = not sk
            if sk:
                continue
            b = 2 * (j + c)
            l = 16384 + 16384 * w[b]
            r = 16384 + 16384 * w[b + 1]
            for k in range(self.half):
                m = 2 * (2 * k + 1)
                hh = self.h[k]
                l += hh * (w[b - m] + w[b + m])
                r += hh * (w[b + 1 - m] + w[b + 1 + m])
            assert -2 ** 31 <= l < 2 ** 31 and -2 ** 31 <= r < 2 ** 31
            out += [clip(l >> 15), clip(r >> 15)]
        self.w = w[len(w) - 2 * self.keep:]
        return out


def dec(x, stages, pieces):
    a, b = Stage(A), Stage(B)
    out = []
    p = 0
    for n in pieces:
        part = x[2 * p:2 * (p + n)]
        p += n
        q = 0
        while q < n:  # process は CHUNK ずつ
            k = min(CHUNK, n - q)
            seg = part[2 * q:2 * (q + k)]
            out += a.run(b.run(seg)) if stages == 2 else a.run(seg)
            q += k
    return out


def measure(y, rate, w0, cycles, f2=None):
    # 1kHz がちょうど cycles 回入る窓で、振幅(dBFS)・SN、f2 の振幅
    n = int(round(cycles * rate / 1000))
    res = []
    for ch in (0, 1):
        s = [y[2 * (w0 + i) + ch] for i in range(n)]
        C = sum(v * math.cos(2 * math.pi * 1000 * i / rate) for i, v in enumerate(s))
        S = sum(v * math.sin(2 * math.pi * 1000 * i / rate) for i, v in enumerate(s))
        a = 2 * math.hypot(C, S) / n
        pw = sum(v * v for v in s) / n
        sig = a * a / 2
        res.append((20 * math.log10(a / 32768), 10 * math.log10(sig / max(pw - sig, 1e-3))))
    a2 = None
    if f2:
        s = [y[2 * (w0 + i) + 1] for i in range(n)]
        C = sum(v * math.cos(2 * math.pi * f2 * i / rate) for i, v in enumerate(s))
        S = sum(v * math.sin(2 * math.pi * f2 * i / rate) for i, v in enumerate(s))
        a2 = 20 * math.log10(2 * math.hypot(C, S) / n / 32768 + 1e-12)
    return res, a2


def tone(rate, secs, hi):
    n = int(rate * secs)
    x = []
    for i in range(n):
        t = i / rate
        l = 16384 * math.sin(2 * math.pi * 1000 * t)
        r = 8192 * math.sin(2 * math.pi * 1000 * t) + sum(8192 * math.sin(2 * math.pi * f * t) for f in hi)
        x += [int(round(l)), clip(int(round(r)))]
    return x


def check_dec():
    ok = True
    for rate, stages, hi in ((88200, 1, [32100]), (96000, 1, [36000]), (176400, 2, [76200, 32100]), (192000, 2, [84000, 36000])):
        secs = 0.25
        x = tone(rate, secs, hi)
        n = len(x) // 2
        y = dec(x, stages, [n])
        rnd = random.Random(rate)
        pieces = []
        left = n
        while left:
            k = min(left, rnd.choice([1, 2, 3, 7, 100, 575, 576, 577, 1152, 1500]))
            pieces.append(k)
            left -= k
        y2 = dec(x, stages, pieces)
        same = y == y2
        out = rate >> stages
        (l, r), a12 = measure(y, out, out // 20, 100, 12000)
        good = same and abs(l[0] + 6.02) < 0.05 and abs(r[0] + 12.04) < 0.05 and l[1] > 80 and r[1] > 74 and a12 < -80
        ok &= good
        print(f"半分 {rate}Hz → {out}Hz: 長さ {len(y)//2}(入力 {n}) 1kHz 左 {l[0]:.3f}dB SN {l[1]:.1f}dB 右 {r[0]:.3f}dB SN {r[1]:.1f}dB"
              f" 12kHz {a12:.1f}dB 区切り方で同じ {same} {'OK' if good else 'NG'}")
    return ok


# ---- vr(varresample.cpp と同じ) ----
T, P, BETA = 32, 64, 7.0
D = (T - 1) / 2.0
MAX_IN = 1152
MAX_OUT = MAX_IN * 3 // 2 + 4


def i0(x):
    s = t = 1.0
    k = 1
    while True:
        h = x / (2 * k)
        t *= h * h
        s += t
        if t < 1e-12 * s:
            return s
        k += 1


def vr_coef(fc):
    ib = i0(BETA)
    coef = []
    for q in range(P + 1):
        phi = q / P
        h = []
        for k in range(T):
            u = k + phi - D
            x = 2 * fc * u
            s = 2 * fc if abs(x) < 1e-9 else math.sin(math.pi * x) / (math.pi * u)
            rr = u / (T / 2.0)
            w = 0 if abs(rr) >= 1 else i0(BETA * math.sqrt(1 - rr * rr)) / ib
            h.append(s * w)
        sm = sum(h)
        c = [int(math.floor(v / sm * 16384.0 + 0.5)) if v >= 0 else -int(math.floor(-v / sm * 16384.0 + 0.5)) for v in h]
        tot = sum(c)
        kmax = max(range(T), key=lambda k: abs(c[k]))
        c[kmax] += 16384 - tot
        coef.append(c)
    diff = [[coef[q + 1][k] - coef[q][k] for k in range(T)] for q in range(P)]
    return coef, diff


class VR:
    def __init__(self, step):
        self.coef, self.diff = vr_coef(0.45 / step if step > 1 else 0.45)
        self.si = int(step)
        self.sf = int((step - self.si) * 4294967296.0)
        self.idx = 0
        self.frac = 0
        self.work = [0] * (2 * (T - 1))
        self.step = step

    def max_in(self):
        m = (MAX_OUT - 2) * self.step
        return MAX_IN if m >= MAX_IN else max(1, int(m))

    def process(self, x):
        n = len(x) // 2
        assert n <= MAX_IN
        w = self.work + x
        out = []
        while self.idx < n:
            assert len(out) // 2 < MAX_OUT, "MAX_OUT に入りきらない"
            q = self.frac >> 26
            f = (self.frac >> 11) & 0x7FFF
            a, d = self.coef[q], self.diff[q]
            base = 2 * (self.idx + T - 1)
            l = r = 8192
            for k in range(T):
                c = a[k] + ((d[k] * f) >> 15)
                l += c * w[base - 2 * k]
                r += c * w[base - 2 * k + 1]
            out += [clip(l >> 14), clip(r >> 14)]
            nf = (self.frac + self.sf) & 0xFFFFFFFF
            self.idx += self.si + (1 if nf < self.frac else 0)
            self.frac = nf
        self.idx -= n
        self.work = w[len(w) - 2 * (T - 1):]
        return out


def check_vr():
    ok = True
    for rate, semi in ((8000, 0), (8000, -6), (11025, 0), (16000, 0), (22050, 0), (22050, -6), (32000, 0), (32000, -6), (37800, 0)):
        p = 2 ** (semi / 12)
        step = rate * p / 44100
        v = VR(step)
        secs = 0.3
        x = tone(rate, secs, [])
        n = len(x) // 2
        y = []
        pos = 0
        while pos < n:
            k = min(n - pos, v.max_in())
            y += v.process(x[2 * pos:2 * (pos + k)])
            pos += k
        out_rate = 44100
        f_seen = 1000 / p   # 高さ −6 なら低く聞こえる
        expect = n / step
        if semi == 0:
            (l, r), _ = measure(y, out_rate, 4410, 100)
            good = abs(l[0] + 6.02) < 0.1 and abs(r[0] + 12.04) < 0.1 and l[1] > (50 if rate < 16000 else 60) and abs(len(y) / 2 - expect) < 3
            print(f"vr {rate}Hz 高さ 0: step {step:.4f} 1回 {v.max_in()} フレームまで 長さ {len(y)//2}(計算 {expect:.0f}) 1kHz 左 {l[0]:.3f}dB SN {l[1]:.1f}dB 右 {r[0]:.3f}dB SN {r[1]:.1f}dB {'OK' if good else 'NG'}")
        else:
            good = abs(len(y) / 2 - expect) < 3
            print(f"vr {rate}Hz 高さ {semi}: step {step:.4f} 1回 {v.max_in()} フレームまで 長さ {len(y)//2}(計算 {expect:.0f}) MAX_OUT に入った {'OK' if good else 'NG'}")
        ok &= good
    return ok


if __name__ == "__main__":
    a = check_dec()
    b = check_vr()
    print("全部 OK" if a and b else "NG あり")
    sys.exit(0 if a and b else 1)
