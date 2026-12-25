# step115: 高い周波数(88.2k・96k・176.4k・192k)を半分ずつに落とすフィルター(ハーフバンド FIR)の係数を作る。
#   python step115_any_rate/tools/make_dec_tables.py  → step115_any_rate/dec_tables.h
#   ・A(鋭い方): 88.2k → 44.1k・96k → 48k。20kHz まで通し、出た後のナイキストより上を落とす
#   ・B(ゆるい方): 176.4k → 88.2k・192k → 96k(この後に A)。20kHz まで通し、A が通す所へ折り返す所だけ落とす
#   ハーフバンドは真ん中が 0.5、真ん中から偶数離れた所が 0 なので、奇数離れた所だけを表にする(左右同じ)。
#   Q15 の int16(落とす所は 約 -74dB。Q15 の丸めでこれより深くはならない。曲の 24kHz より上はもともと小さいので十分)。ESP32 は int32 で足すので、最大(32767 × 係数の絶対値の合計 × 32768)が int32 に入るか確かめる。
#   出る音: y = (16384×x[c] + Σ h[j]×(x[c-(2j+1)] + x[c+(2j+1)]) + 16384) >> 15
import math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "dec_tables.h")


def i0(x):
    s = t = 1.0
    k = 1
    while True:
        h = x / (2 * k)
        t *= h * h
        s += t
        if t < 1e-14 * s:
            return s
        k += 1


def halfband(L, beta):
    # L = 4K+3。窓つき sinc(切る所 0.25)。真ん中 c からの距離 m の係数
    assert L % 4 == 3
    c = (L - 1) // 2
    ib = i0(beta)
    h = []
    for n in range(L):
        m = n - c
        s = 0.5 if m == 0 else math.sin(math.pi * m / 2) / (math.pi * m)
        r = m / c
        w = i0(beta * math.sqrt(max(0.0, 1 - r * r))) / ib
        h.append(s * w)
    # 奇数離れた所(片側)を Q15 に。合計(真ん中 0.5 + 2×片側)を 1 にそろえる
    side = [h[c + 2 * j + 1] for j in range((c + 1) // 2)]
    tot = 0.5 + 2 * sum(side)
    side = [v / tot * 0.5 / 0.5 for v in side]
    q = [int(round(v * 32768)) for v in side]
    # 直流で 1 倍になるよう、一番大きい係数で端数を合わせる(16384 + 2Σq = 32768)
    err = 16384 - 2 * sum(q)
    if err % 2:
        raise SystemExit("合わせられない")
    q[0] += err // 2
    return q


def resp(q, f):
    # f は入力の速さに対する割合(0〜0.5)
    s = 0.5
    for j, v in enumerate(q):
        m = 2 * j + 1
        s += 2 * v / 32768 * math.cos(2 * math.pi * f * m)
    return s


def report(name, q, fs, pass_hz, stop_hz):
    pr = [resp(q, f / fs) for f in [i * pass_hz / 400 for i in range(401)]]
    st = [abs(resp(q, f / fs)) for f in [stop_hz + i * (fs / 2 - stop_hz) / 800 for i in range(801)]]
    ripple = 20 * math.log10(max(abs(x) for x in pr)) , 20 * math.log10(min(abs(x) for x in pr))
    stop = 20 * math.log10(max(st) + 1e-12)
    absum = (16384 + 2 * sum(abs(v) for v in q)) / 32768
    print(f"{name}: タップ {4 * len(q) - 1} 片側 {len(q)} 通す所 {ripple[1]:+.4f}〜{ripple[0]:+.4f}dB(〜{pass_hz/1000:g}kHz、{fs/1000:g}kHz)"
          f" 落とす所 {stop:.1f}dB({stop_hz/1000:g}kHz〜) 絶対値の合計 {absum:.4f} 最大 {32767*absum*32768:.3e}")
    if 32767 * absum * 32768 + 16384 >= 2 ** 31:
        raise SystemExit("int32 からあふれる")
    return ripple, stop


def main():
    # A: 88.2k → 44.1k で 20kHz まで通し、24.1kHz から落とす(96k なら 28kHz から)
    A = halfband(119, 8.6)
    # B: 176.4k → 88.2k。20kHz まで通し、68.2kHz から(88.2k にした後、A が通す 20kHz へ折り返す所)
    B = halfband(27, 8.5)
    ok = True
    r, s = report("A 88.2k", A, 88200, 20000, 24100); ok &= s < -70 and r[1] > -0.05
    r, s = report("A 96k  ", A, 96000, 20000, 28000)
    r, s = report("B 176.4k", B, 176400, 20000, 68200); ok &= s < -70 and r[1] > -0.01
    r, s = report("B 192k ", B, 192000, 20000, 76000)
    if not ok:
        raise SystemExit("目標に届かない")
    with open(OUT, "w", encoding="utf-8", newline="\n") as f:
        f.write("// step115: tools/make_dec_tables.py が作る(手で直さない)。ハーフバンドの片側(真ん中から奇数離れた所)、Q15\n")
        f.write("#pragma once\n#include <stdint.h>\n\n")
        for nm, q in (("DEC_A", A), ("DEC_B", B)):
            f.write(f"static const int {nm}_HALF = {len(q)};   // タップ {4 * len(q) - 1}\n")
            f.write(f"static const int16_t {nm}[{len(q)}] = {{\n")
            for i in range(0, len(q), 12):
                f.write("  " + ", ".join(str(v) for v in q[i:i + 12]) + ",\n")
            f.write("};\n\n")
    print("書いた:", OUT)


if __name__ == "__main__":
    main()
