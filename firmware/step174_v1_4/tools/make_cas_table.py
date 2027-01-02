# step167: cassette.h が使う表(8点 × 256 の、間の点を作るフィルターと、ゆれの sin)を作る
#   python make_cas_table.py 出すファイル(cas_table.h)
import math, sys

TAPS, PH, BETA = 8, 256, 4.0


def i0(x):
    s = t = 1.0
    for k in range(1, 40):
        t *= (x / 2 / k) ** 2; s += t
    return s


def table():
    rows = []
    for p in range(PH):
        d = p / PH; r = []
        for k in range(TAPS):
            x = k - 3 - d                       # 出す点は 3番目と 4番目の間
            w = i0(BETA * math.sqrt(max(0, 1 - (x / 4) ** 2))) / i0(BETA)
            r.append((1 if x == 0 else math.sin(math.pi * x) / (math.pi * x)) * w)
        s = sum(r); q = [round(v / s * 16384) for v in r]
        q[max(range(TAPS), key=lambda i: q[i])] += 16384 - sum(q)   # 合計はちょうど 1.0
        assert sum(map(abs, q)) * 32768 + 8192 < 2 ** 31
        rows.append(q)
    return rows


SINE = [round(32767 * math.sin(2 * math.pi * i / 256)) for i in range(256)]

if __name__ == '__main__':
    o = ['// step167: tools/make_cas_table.py が作った表(手で直さない)', '#pragma once', '#include <stdint.h>', 'namespace cas {',
         f'const int TAPS = {TAPS};', f'const int16_t COEF[{PH}][TAPS] = {{']
    o += ['  { ' + ', '.join(map(str, r)) + ' },' for r in table()]
    o += ['};', 'const int16_t SINE[256] = {']
    o += ['  ' + ', '.join(map(str, SINE[i:i + 16])) + ',' for i in range(0, 256, 16)]
    o += ['};', '}  // namespace cas', '']
    open(sys.argv[1], 'w', encoding='utf-8', newline='').write('\r\n'.join(o))
    for f in (1000, 5000, 10000, 13000, 16000, 18000):   # 間の点での大きさ(一番小さくなる真ん中)
        r = table()[128]
        re = sum(c * math.cos(2 * math.pi * f / 44100 * (k - 3.5)) for k, c in enumerate(r)) / 16384
        print(f'{f}Hz {20 * math.log10(abs(re)):.2f}dB', end='  ')
    print()
