# step79: 曲から BPM と最初の拍の位置を自動で出して、曲と同じ名前の .bpm を作る(PC で使う)
#
# 使い方(PowerShell):
#   py step79_bpm\tools\bpm_detect.py "D:\Music"            … フォルダの中の曲を全部(下のフォルダも)。.bpm がある曲は飛ばす
#   py step79_bpm\tools\bpm_detect.py "D:\Music\song.mp3"   … 1曲だけ
#   オプション: --force(.bpm があっても書き直す)、--dry(書かずに結果だけ出す)、--min 70 --max 180(BPM の範囲)
#
# 要るもの: Python 3、numpy、ffmpeg(PATH に入っていること)
#
# やり方(音の強さの変化から推定する。テンポが途中で変わる曲・拍がはっきりしない曲では外れることがある):
#   1. ffmpeg で頭から 8分まで(ふつうは曲全部)を 11025Hz のモノラルにして読む
#   2. 23ms ごとに周波数を見て、音が急に強くなった所の大きさ(オンセット)を並べる(低い音を重く)
#   3. オンセットの自己相関で、拍の間隔を探す(よくある 120 BPM 付近を少しだけ優先し、2拍先も見る)。
#      これは粗い(1フレームで数%)ので、±2% を 0.01 きざみで、曲全体で拍がいちばん揃う BPM に直す
#      (0.5% ずれると 3分の曲の終わりで約 1秒ずれ、クロスフェードの「拍の頭から」が合わなくなるため)
#   4. その間隔で、オンセットがいちばん重なる位置 = 拍の位置。4拍ごとの強さで小節の頭(1拍目)を選ぶ
#   5. .bpm に「BPM 最初の拍(秒)」と、どれくらい確かか(conf、0〜1)をコメントで書く
#
# 出てくる .bpm の例:  128.02 0.348  # auto bpm_detect.py conf=0.62
import argparse
import os
import subprocess
import sys

import numpy as np

SR = 11025              # 読む周波数
HOP = 256               # オンセットの間隔(約 23ms)
WIN = 1024
SECONDS = 480           # 頭から何秒を見るか(曲の終わりで拍がずれないよう、なるべく全部)
EXTS = (".mp3", ".wav", ".flac")


def load(path):
    cmd = ["ffmpeg", "-v", "error", "-nostdin", "-t", str(SECONDS), "-i", path, "-ac", "1", "-ar", str(SR), "-f", "s16le", "-"]
    out = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False)
    if out.returncode != 0 or len(out.stdout) < SR * 4:
        raise RuntimeError(out.stderr.decode("utf-8", "replace").strip() or "読めません")
    return np.frombuffer(out.stdout, dtype=np.int16).astype(np.float32) / 32768.0


def onset_envelope(x):
    n = 1 + (len(x) - WIN) // HOP
    idx = np.arange(WIN)[None, :] + HOP * np.arange(n)[:, None]
    frames = x[idx] * np.hanning(WIN)[None, :]
    mag = np.abs(np.fft.rfft(frames, axis=1))
    logm = np.log1p(100.0 * mag)
    flux = np.maximum(logm[1:] - logm[:-1], 0.0)
    freqs = np.fft.rfftfreq(WIN, 1.0 / SR)
    weight = np.where(freqs < 200, 2.0, np.where(freqs < 2000, 1.0, 0.5))   # キック・ベースを重く
    env = (flux * weight[None, :]).sum(axis=1)
    env = np.concatenate([[0.0], env])
    # ゆっくりした変化を引いて、尖った所だけにする
    k = int(0.5 * SR / HOP)
    smooth = np.convolve(env, np.ones(k) / k, mode="same")
    env = np.maximum(env - smooth, 0.0)
    return env / (env.max() + 1e-9)


def tempo(env, bmin, bmax):
    fps = SR / HOP
    e = env - env.mean()
    ac = np.correlate(e, e, mode="full")[len(e) - 1:]
    ac /= ac[0] + 1e-9
    lags = np.arange(len(ac))
    bpm_of = lambda lag: 60.0 * fps / lag
    lo = int(60.0 * fps / bmax)
    hi = int(60.0 * fps / bmin) + 1
    best, best_score = None, -1.0
    for lag in range(max(lo, 2), min(hi, len(ac) - 2)):
        b = bpm_of(lag)
        prior = np.exp(-0.5 * (np.log2(b / 120.0) / 0.9) ** 2)      # 120 付近を少しだけ
        score = ac[lag] * (0.6 + 0.4 * prior)
        if lag * 2 < len(ac):
            score += 0.5 * ac[lag * 2]                                # 2拍先も揃っていれば確か
        if score > best_score:
            best, best_score = lag, score
    # 放物線で小数まで
    y0, y1, y2 = ac[best - 1], ac[best], ac[best + 1]
    d = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) if (y0 - 2 * y1 + y2) != 0 else 0.0
    lag = best + max(-0.5, min(0.5, d))
    return bpm_of(lag), float(max(0.0, min(1.0, ac[best])))


def comb(env, bpm, phases):
    """拍の間隔 bpm で、各 phase(フレーム)から並べた拍の所のオンセットの合計(phases の数だけ)"""
    fps = SR / HOP
    period = 60.0 * fps / bpm
    n = len(env)
    k = np.arange(int((n - 2) / period))
    pos = phases[:, None] + k[None, :] * period
    pos = pos[:, :]
    ok = pos < n - 1
    i = np.where(ok, pos, 0).astype(int)
    f = np.where(ok, pos - i, 0.0)
    v = (1 - f) * env[i] + f * env[np.minimum(i + 1, n - 1)]
    return (v * ok).sum(axis=1)


def refine(env, bpm):
    """自己相関の BPM は粗い(1フレームで数%)。±2% を 0.01 きざみで、曲全体で拍がいちばん揃う BPM を探す"""
    fps = SR / HOP
    best_b, best_s = bpm, -1.0
    for b in np.arange(bpm * 0.98, bpm * 1.02, 0.01):
        period = 60.0 * fps / b
        s = comb(env, b, np.arange(0.0, period, 0.5)).max()
        if s > best_s:
            best_b, best_s = b, s
    return float(best_b)


def phase(env, bpm):
    fps = SR / HOP
    period = 60.0 * fps / bpm
    n = len(env)
    t = np.arange(n)
    best_phi, best = 0.0, -1.0
    for phi in np.arange(0.0, period, 0.25):                         # 1/4 フレームきざみ
        pos = np.arange(phi, n - 1, period)
        i = pos.astype(int)
        f = pos - i
        s = ((1 - f) * env[i] + f * env[i + 1]).sum()
        if s > best:
            best, best_phi = s, phi
    # 小節の頭: 4拍ごとの強さがいちばん大きい拍
    beats = np.arange(best_phi, n - 1, period)
    strength = env[beats.astype(int)]
    sums = [strength[j::4].sum() for j in range(4)]
    j = int(np.argmax(sums))
    first = best_phi + j * period
    return first / fps


def analyze(path, bmin, bmax):
    x = load(path)
    env = onset_envelope(x)
    bpm, conf = tempo(env, bmin, bmax)
    while bpm > bmax * 1.02: bpm /= 2                                # 範囲の外なら半分・倍に
    while bpm < bmin * 0.98: bpm *= 2
    bpm = refine(env, bpm)
    off = phase(env, bpm)
    return bpm, off, conf


def songs(target):
    if os.path.isfile(target):
        yield target
        return
    for root, _, files in os.walk(target):
        for f in sorted(files):
            if f.lower().endswith(EXTS) and not f.startswith("."):
                yield os.path.join(root, f)


def main():
    ap = argparse.ArgumentParser(description="曲から BPM と最初の拍を出して .bpm を作る")
    ap.add_argument("target", help="曲のファイルかフォルダ")
    ap.add_argument("--force", action="store_true", help=".bpm があっても書き直す")
    ap.add_argument("--dry", action="store_true", help="書かずに結果だけ出す")
    ap.add_argument("--min", type=float, default=70.0, help="BPM の下限(最初 70)")
    ap.add_argument("--max", type=float, default=180.0, help="BPM の上限(最初 180)")
    a = ap.parse_args()
    if not os.path.exists(a.target):
        print("ありません:", a.target)
        return 1
    done = skipped = failed = 0
    for p in songs(a.target):
        out = os.path.splitext(p)[0] + ".bpm"
        name = os.path.relpath(p, a.target) if os.path.isdir(a.target) else os.path.basename(p)
        if os.path.exists(out) and not a.force:
            print(f"飛ばす(.bpm あり): {name}")
            skipped += 1
            continue
        try:
            bpm, off, conf = analyze(p, a.min, a.max)
        except Exception as e:                                       # 読めない曲は飛ばして続ける
            print(f"読めません: {name}({e})")
            failed += 1
            continue
        line = f"{bpm:.2f} {off:.3f}  # auto bpm_detect.py conf={conf:.2f}\n"
        note = "(確かさが低い: 手で確かめてください)" if conf < 0.25 else ""
        print(f"{name}: BPM {bpm:.2f} 最初の拍 {off:.3f}秒 conf={conf:.2f}{note}")
        if not a.dry:
            with open(out, "w", encoding="utf-8", newline="\n") as f:
                f.write(line)
        done += 1
    print(f"作った {done}・飛ばした {skipped}・読めない {failed}" + ("(--dry なので書いていません)" if a.dry else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
