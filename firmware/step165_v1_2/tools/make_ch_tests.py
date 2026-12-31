# step164: 3ch 以上の試験の曲を作る(ffmpeg が要る)
#   python make_ch_tests.py 出すフォルダ
#   chtest/ … 1秒の曲と答え(名前.ans.wav)。シリアル chtest で比べる。答えは downmix.h と同じ式を Python で計算したもの。
#             ffmpeg が自分で 2ch に混ぜたものとも近いか(式の向きや並びのまちがいが無いか)をここで確かめる
#   chload/ … 20秒の曲。シリアル chload で鳴らして、途切れないかを見る
import math, os, random, struct, subprocess, sys

out = sys.argv[1]
T, LD = os.path.join(out, 'chtest'), os.path.join(out, 'chload')
os.makedirs(T, exist_ok=True)
os.makedirs(LD, exist_ok=True)
f32 = lambda v: struct.unpack('<f', struct.pack('<f', v))[0]
DEF = {3: 0x7, 4: 0x33, 5: 0x37, 6: 0x3F, 7: 0x70F, 8: 0x63F}
c, h = f32(.7071), .5
L = [1, 0, c, 0, c, 0, 1, 0, h, c, 0]
R = [0, 1, c, 0, 0, c, 0, 1, h, 0, c]


def coefs(ch, mask):
    bits = [b for b in range(11) if mask >> b & 1][:ch]
    l, r = [L[b] for b in bits], [R[b] for b in bits]
    sl = sr = 0.0
    for a, b in zip(l, r):
        sl, sr = f32(sl + a), f32(sr + b)
    s = max(sl, sr, 1)
    return [int(f32(f32(v / s) * 32768)) for v in l], [int(f32(f32(v / s) * 32768)) for v in r]


def wav(path, ch, rate, bits, data, mask=None, flt=False):
    fmt = 3 if flt else 1
    al = ch * bits // 8
    if mask is None:
        f = struct.pack('<HHIIHH', fmt, ch, rate, rate * al, al, bits)
    else:
        f = struct.pack('<HHIIHHHHIH', 0xFFFE, ch, rate, rate * al, al, bits, 22, bits, mask, fmt) + bytes.fromhex('000000001000800000aa00389b71')
    open(path, 'wb').write(b'RIFF' + struct.pack('<I', 4 + 8 + len(f) + 8 + len(data)) + b'WAVEfmt ' + struct.pack('<I', len(f)) + f + b'data' + struct.pack('<I', len(data)) + data)


def ff(*a, inp=None):
    return subprocess.run(['ffmpeg', '-v', 'error', '-y', *a], input=inp, check=True, stdout=subprocess.PIPE).stdout


N = 48000
FR = [440, 660, 880, 60, 1320, 1760, 2200, 2640]
rnd = random.Random(164)


def signal(ch):                          # チャンネルごとにちがう高さ + 少しの雑音。終わりの 0.1 秒は全部が最大(割れないか)
    s = []
    for i in range(N):
        if i >= N - 4800:
            s.append([1.0 if (i // 480) % 2 else -1.0] * ch)
        else:
            s.append([.7 * math.sin(2 * math.pi * FR[k] * i / 48000) + .02 * (rnd.random() - .5) for k in range(ch)])
    return s


def make(name, ch, bits, mask=None, flt=False, flac=False):
    s = signal(ch)
    use = mask or DEF[ch]
    data, s16 = bytearray(), []
    for fr in s:
        row = []
        for v in fr:
            if flt:
                b = struct.pack('<f', v)
                x = struct.unpack('<f', b)[0] * 32768.0
                row.append(max(-32768, min(32767, round(x))))
            elif bits == 8:
                q = max(-128, min(127, round(v * 128)))
                b = bytes([q + 128])
                row.append(q << 8)
            else:
                m = 1 << (bits - 1)
                q = max(-m, min(m - 1, round(v * m)))
                b = q.to_bytes(bits // 8, 'little', signed=True)
                row.append(q >> (bits - 16))
            data += b
        s16.append(row)
    p = os.path.join(T, name + '.wav')
    wav(p, ch, 48000, bits, bytes(data), mask if not flac else use, flt)
    cl, cr = coefs(ch, use)
    ans = []
    for row in s16:
        a = (sum(v * g for v, g in zip(row, cl)) + 16384) >> 15
        b = (sum(v * g for v, g in zip(row, cr)) + 16384) >> 15
        assert -32768 <= a <= 32767 and -32768 <= b <= 32767
        ans += [a, b]
    wav(os.path.join(T, name + '.ans.wav'), 2, 48000, 16, struct.pack('<%dh' % len(ans), *ans))
    # ffmpeg に混ぜてもらったもの(並びは同じに指定)と比べる
    lay = {0x7: '3.0', 0x33: 'quad', 0x37: '5.0', 0x3F: '5.1', 0x60F: '5.1(side)', 0x70F: '6.1', 0x63F: '7.1'}[use]
    raw = ff('-channel_layout', lay, '-i', p, '-ac', '2', '-f', 'f32le', '-')
    g = struct.unpack('<%df' % (len(raw) // 4), raw)
    num = sum((x * 32768) ** 2 for x in g)
    # 全体の大きさは ffmpeg の設定で変わるので、一番合う倍率を掛けて残りを見る
    k = sum(x * 32768 * y for x, y in zip(g, ans)) / num
    err = sum((x * 32768 * k - y) ** 2 for x, y in zip(g, ans))
    snr = 10 * math.log10(sum(y * y for y in ans) / max(err, 1e-9))
    print('%-14s %dch 並び %X ffmpeg の倍率 %.3f 合い方 %.1fdB %s' % (name, ch, use, k, snr, 'OK' if snr > (40 if bits == 8 else 60) else 'NG'))
    if flac:
        q = os.path.join(T, name + '.flac')
        ff('-channel_layout', lay, '-i', p, '-c:a', 'flac', *(['-sample_fmt', 's32', '-bits_per_raw_sample', '24'] if bits == 24 else ['-sample_fmt', 's16']), q)
        os.remove(p)


make('w3_u8', 3, 8, 0x7)
make('w3_16', 3, 16, 0x7)
make('w4_16', 4, 16, 0x33)
make('w5_16', 5, 16, 0x37)
make('w6_16_nomask', 6, 16)
make('w6_16_side', 6, 16, 0x60F)
make('w6_24', 6, 24, 0x3F)
make('w6_f32', 6, 32, 0x3F, flt=True)
make('w7_16', 7, 16, 0x70F)
make('w8_16', 8, 16, 0x63F)
make('f3_16', 3, 16, flac=True)
make('f6_16', 6, 16, flac=True)
make('f6_24', 6, 24, flac=True)
make('f8_16', 8, 16, flac=True)


def load(name, ch, lay, rate, bits):
    src, lab = [], ''
    for k in range(ch):
        src += ['-f', 'lavfi', '-i', 'anoisesrc=c=pink:a=0.25:r=%d:d=20:s=%d' % (rate, k + 1)]
        lab += '[%d]' % k
    flt = '%sjoin=inputs=%d:channel_layout=%s' % (lab, ch, lay)
    fl = name.endswith('.flac')
    codec = ['-c:a', 'flac', '-sample_fmt', 's32' if bits == 24 else 's16'] + (['-bits_per_raw_sample', '24'] if bits == 24 else []) if fl else ['-c:a', 'pcm_s%dle' % bits]
    p = os.path.join(LD, name)
    ff(*src, '-filter_complex', flt, *codec, p)
    print('%-22s %d KB/秒' % (name, os.path.getsize(p) / 20 / 1024))


load('1_f6_16_44.flac', 6, '5.1', 44100, 16)
load('2_f6_16_48.flac', 6, '5.1', 48000, 16)
load('3_f6_24_48.flac', 6, '5.1', 48000, 24)
load('4_w6_16_48.wav', 6, '5.1', 48000, 16)
load('5_w6_24_48.wav', 6, '5.1', 48000, 24)
load('6_f8_16_48.flac', 8, '7.1', 48000, 16)
