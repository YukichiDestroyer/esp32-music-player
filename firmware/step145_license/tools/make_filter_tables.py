# step87: 起動を速くするため、48kHz の変換(resample48.cpp)と音の高さ(varresample.cpp)の係数の表を
# PC で前もって作り、filter_tables.h に書く。計算は ESP32 の init() / build(0.45) とまったく同じ。
# (ESP32 で毎回計算すると 約0.7秒かかっていた)
# 本体ではシリアルの tabcheck で、ESP32 で計算し直したものと表が同じか確かめられる。
# 使い方: python make_filter_tables.py   (同じフォルダの ../filter_tables.h を書き直す)
import math, os

def bessel_i0(x):
    s = 1.0; t = 1.0
    for k in range(1, 100):
        h = x / (2.0 * k)
        t *= h * h
        s += t
        if t < 1e-12 * s:
            break
    return s

def c_lround(v):          # C の lround(0.5 は 0 から遠い方へ)
    return int(math.floor(v + 0.5)) if v >= 0 else -int(math.floor(-v + 0.5))

def rs48():
    L, T, FC, BETA = 147, 32, 21000.0, 7.0
    N = L * T
    c = (N - 1) / 2.0
    fcn = FC / (48000.0 * L)
    i0b = bessel_i0(BETA)
    out = []
    for p in range(L):
        ph = []
        for k in range(T):
            j = p + k * L
            x = j - c
            s = 2 * fcn if x == 0 else math.sin(2 * math.pi * fcn * x) / (math.pi * x)
            r = 2.0 * j / (N - 1) - 1.0
            w = bessel_i0(BETA * math.sqrt(max(0.0, 1 - r * r))) / i0b
            ph.append(s * w)
        sm = 0.0                       # C と同じ順に足す
        for v in ph:
            sm += v
        q = [c_lround(v / sm * 32768.0) for v in ph]
        kmax = 0
        for k in range(T):
            if abs(q[k]) > abs(q[kmax]):
                kmax = k
        q[kmax] += 32768 - sum(q)
        out += q
    return out

def vr(fc=0.45):
    T, P, BETA = 32, 64, 7.0
    D = (T - 1) / 2.0
    i0b = bessel_i0(BETA)
    out = []
    for qi in range(P + 1):
        phi = qi / P
        h = []
        sm = 0.0
        for k in range(T):
            u = k + phi - D
            x = 2 * fc * u
            s = 2 * fc if abs(x) < 1e-9 else math.sin(math.pi * x) / (math.pi * u)
            r = u / (T / 2.0)
            w = 0.0 if abs(r) >= 1 else bessel_i0(BETA * math.sqrt(1 - r * r)) / i0b
            h.append(s * w)
            sm += s * w
        c = [c_lround(v / sm * 16384.0) for v in h]
        kmax = 0
        for k in range(T):
            if abs(c[k]) > abs(c[kmax]):
                kmax = k
        c[kmax] += 16384 - sum(c)
        out += c
    return out

def emit(name, vals, per=16):
    lines = []
    for i in range(0, len(vals), per):
        lines.append("  " + ", ".join(str(v) for v in vals[i:i + per]) + ",")
    return "const int16_t %s[%d] = {\n%s\n};\n" % (name, len(vals), "\n".join(lines))

a = rs48()
b = vr()
assert all(-32768 <= v <= 32767 for v in a + b)
path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "filter_tables.h")
with open(path, "w", encoding="utf-8", newline="\n") as f:
    f.write("// step87: tools/make_filter_tables.py が作った表(手で直さない)。起動のたびに計算していたものを前もって作った\n")
    f.write("// RS48_COEF: resample48.cpp の係数 [147][32](Q15)。VR_COEF_045: varresample.cpp の build(0.45) の係数 [65][32](Q14)\n")
    f.write("#pragma once\n#include <stdint.h>\n\n")
    f.write(emit("RS48_COEF", a))
    f.write("\n")
    f.write(emit("VR_COEF_045", b))
print("書きました:", os.path.normpath(path), len(a), len(b))
