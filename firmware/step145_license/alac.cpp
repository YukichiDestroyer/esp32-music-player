// step108: ALAC(Apple ロスレス)の 1かたまりを戻す。説明は m4a.h。未検証
//   Apple が公開した ALAC の仕組み(要素の並び・数の読み方・予測・左右の混ぜ方)どおりに、ここで書き直した
//   かたまりの中: 要素(3bit の種類)が並び、END で終わる。SCE = 1チャンネル、CPE = 2チャンネル、DSE・FIL は飛ばす
#include "m4a.h"
#include <string.h>

namespace m4a {

// ---------------- ビットを読む ----------------
// buf の後ろに 0 が 32 バイトあるので、終わりを少し越えて覗いても大丈夫
static inline uint32_t peekBits(const uint8_t* b, uint32_t pos, int n) {   // n = 1〜32
  const uint8_t* q = b + (pos >> 3);
  uint64_t v = ((uint64_t)q[0] << 32) | ((uint64_t)q[1] << 24) | ((uint64_t)q[2] << 16) | ((uint64_t)q[3] << 8) | q[4];
  v <<= (pos & 7);
  v >>= (40 - n);
  return n == 32 ? (uint32_t)v : (uint32_t)v & ((1u << n) - 1);
}

struct BR {
  const uint8_t* b;
  uint32_t pos, end;                   // ビット
  bool bad;
  uint32_t get(int n) {
    if (n == 0) return 0;
    if (pos + (uint32_t)n > end) { bad = true; pos = end; return 0; }
    uint32_t v = peekBits(b, pos, n);
    pos += n;
    return v;
  }
  int32_t getS(int n) {                // 符号つき(n = 1〜32)
    uint32_t v = get(n);
    return n == 32 ? (int32_t)v : (int32_t)(v << (32 - n)) >> (32 - n);
  }
  void skip(uint32_t n) { if (pos + n > end || pos + n < pos) { bad = true; pos = end; } else pos += n; }
  void align() { pos = (pos + 7) & ~7u; if (pos > end) { bad = true; pos = end; } }
};

static inline int lead(uint32_t x) { return x ? __builtin_clz(x) : 32; }

// ---------------- 数の読み方(適応 Golomb) ----------------
const int QBSHIFT = 9;
const uint32_t QB = 1u << QBSHIFT;
const int MMULSHIFT = 2;
const int MDENSHIFT = QBSHIFT - MMULSHIFT - 1;
const uint32_t MOFF = 1u << (MDENSHIFT - 2);
const int BITOFF = 24;
const uint32_t N_MAX_MEAN_CLAMP = 0xFFFF;
const uint32_t N_MEAN_CLAMP_VAL = 0xFFFF;
const uint32_t MAX_PREFIX_16 = 9;
const uint32_t MAX_PREFIX_32 = 9;
const int MAX_DATATYPE_BITS_16 = 16;

// 0 の続く数を読む
static uint32_t dynGet(const uint8_t* b, uint32_t* bitPos, uint32_t m, uint32_t k) {
  uint32_t pos = *bitPos;
  uint32_t pre = (uint32_t)lead(~peekBits(b, pos, 32));
  uint32_t result;
  if (pre >= MAX_PREFIX_16) {
    pos += MAX_PREFIX_16;
    result = peekBits(b, pos, MAX_DATATYPE_BITS_16);
    pos += MAX_DATATYPE_BITS_16;
  } else {
    pos += pre + 1;
    uint32_t v = k ? peekBits(b, pos, (int)k) : 0;
    pos += k;
    result = pre * m + v - 1;
    if (v < 2) { result -= (v - 1); pos -= 1; }
  }
  *bitPos = pos;
  return result;
}

// 予測の残りを 1つ読む
static uint32_t dynGet32(const uint8_t* b, uint32_t* bitPos, uint32_t m, uint32_t k, int maxbits) {
  uint32_t pos = *bitPos;
  uint32_t result = (uint32_t)lead(~peekBits(b, pos, 32));
  if (result >= MAX_PREFIX_32) {
    result = peekBits(b, pos + MAX_PREFIX_32, maxbits);
    pos += MAX_PREFIX_32 + maxbits;
  } else {
    pos += result + 1;
    if (k != 1) {
      uint32_t v = peekBits(b, pos, (int)k);
      pos += k - 1;
      result *= m;
      if (v >= 2) { result += v - 1; pos += 1; }
    }
  }
  *bitPos = pos;
  return result;
}

// numSamples 個の予測の残りを pc に読む
static bool dynDecomp(BR& br, uint32_t mb0, uint32_t pb, uint32_t kb, uint32_t maxRun, int32_t* pc, uint32_t numSamples, int maxSize) {
  (void)maxRun;
  uint32_t wb = (1u << kb) - 1;
  uint32_t bitPos = br.pos;
  uint32_t mb = mb0;
  uint32_t zmode = 0;
  uint32_t c = 0;
  while (c < numSamples) {
    if (bitPos >= br.end) { br.bad = true; return false; }
    uint32_t m = mb >> QBSHIFT;
    uint32_t k = (uint32_t)(31 - lead(m + 3));   // lg3a
    if (k > kb) k = kb;
    m = (1u << k) - 1;
    uint32_t n = dynGet32(br.b, &bitPos, m, k, maxSize);
    uint32_t nd = n + zmode;
    int32_t mul = -(int32_t)(nd & 1);
    mul |= 1;
    pc[c++] = (int32_t)((nd + 1) >> 1) * mul;   // 一番下のビットが符号
    mb = pb * (n + zmode) + mb - ((pb * mb) >> QBSHIFT);
    if (n > N_MAX_MEAN_CLAMP) mb = N_MEAN_CLAMP_VAL;
    zmode = 0;
    if (((mb << MMULSHIFT) < QB) && c < numSamples) {   // 0 が続く
      zmode = 1;
      uint32_t k2 = (uint32_t)(lead(mb) - BITOFF + (int)((mb + MOFF) >> MDENSHIFT));
      uint32_t mz = ((1u << k2) - 1) & wb;
      uint32_t z = dynGet(br.b, &bitPos, mz, k2);
      if (c + z > numSamples) { br.bad = true; return false; }
      for (uint32_t j = 0; j < z; j++) pc[c++] = 0;
      if (z >= 65535) zmode = 0;
      mb = 0;
    }
  }
  if (bitPos > br.end) { br.bad = true; return false; }
  br.pos = bitPos;
  return true;
}

// ---------------- 予測を戻す ----------------
static inline int32_t signOf(int32_t i) { return (int32_t)(((uint32_t)-i) >> 31) | (i >> 31); }
static inline int32_t clip(int32_t v, uint32_t chanshift) { return (int32_t)((uint32_t)v << chanshift) >> chanshift; }

static void unpcBlock(const int32_t* pc1, int32_t* out, int32_t num, int16_t* coefs, int32_t numactive, uint32_t chanbits, uint32_t denshift) {
  uint32_t chanshift = 32 - chanbits;
  int32_t denhalf = denshift ? 1 << (denshift - 1) : 0;
  if (num <= 0) return;
  out[0] = pc1[0];
  if (numactive == 0) {
    if (num > 1 && pc1 != out) memcpy(&out[1], &pc1[1], (num - 1) * sizeof(int32_t));
    return;
  }
  if (numactive == 31) {               // 1つ前を足すだけ(pc1 と out が同じでもよい)
    int32_t prev = out[0];
    for (int32_t j = 1; j < num; j++) {
      prev = clip((int32_t)((uint32_t)pc1[j] + (uint32_t)prev), chanshift);
      out[j] = prev;
    }
    return;
  }
  int32_t lim = numactive + 1;
  for (int32_t j = 1; j <= numactive && j < num; j++) out[j] = clip((int32_t)((uint32_t)pc1[j] + (uint32_t)out[j - 1]), chanshift);
  for (int32_t j = lim; j < num; j++) {
    const int32_t* pout = out + j - 1;
    int32_t top = out[j - lim];
    uint32_t sum1 = 0;
    for (int32_t k = 0; k < numactive; k++) sum1 += (uint32_t)((int32_t)coefs[k] * (int32_t)((uint32_t)pout[-k] - (uint32_t)top));
    int32_t del = pc1[j];
    int32_t del0 = del;
    int32_t sg = signOf(del);
    del = (int32_t)((uint32_t)del + (uint32_t)top + (uint32_t)(((int32_t)(sum1 + (uint32_t)denhalf)) >> denshift));
    out[j] = clip(del, chanshift);
    if (sg > 0) {
      for (int32_t k = numactive - 1; k >= 0; k--) {
        int32_t dd = top - pout[-k];
        int32_t sgn = signOf(dd);
        coefs[k] -= (int16_t)sgn;
        del0 -= (numactive - k) * ((sgn * dd) >> denshift);
        if (del0 <= 0) break;
      }
    } else if (sg < 0) {
      for (int32_t k = numactive - 1; k >= 0; k--) {
        int32_t dd = top - pout[-k];
        int32_t sgn = signOf(dd);
        coefs[k] += (int16_t)sgn;
        del0 -= (numactive - k) * ((-sgn * dd) >> denshift);
        if (del0 >= 0) break;
      }
    }
  }
}

// ---------------- 1チャンネル分の予測の設定 ----------------
struct Pred {
  uint8_t mode, denShift, pbFactor, num;
  int16_t coefs[32];
};

static void readPred(BR& br, Pred& p) {
  uint32_t h = br.get(8);
  p.mode = (uint8_t)(h >> 4);
  p.denShift = (uint8_t)(h & 15);
  h = br.get(8);
  p.pbFactor = (uint8_t)(h >> 5);
  p.num = (uint8_t)(h & 31);
  for (int i = 0; i < p.num; i++) p.coefs[i] = (int16_t)br.get(16);
}

static bool decodeChan(BR& br, const AlacConfig& c, Pred& p, int32_t* pred, int32_t* out, uint32_t n, uint32_t chanBits) {
  if (!dynDecomp(br, c.mb, (c.pb * p.pbFactor) / 4, c.kb, c.maxRun, pred, n, (int)chanBits)) return false;
  if (p.mode != 0) unpcBlock(pred, pred, (int32_t)n, nullptr, 31, chanBits, 0);
  unpcBlock(pred, out, (int32_t)n, p.coefs, p.num, chanBits, p.denShift);
  return true;
}

// 出す: その深さの値を 16bit にする(下を切り捨て)
static inline int16_t to16(int32_t v, int depth) { return (int16_t)(depth > 16 ? v >> (depth - 16) : v); }

int alacDecode(const AlacConfig& c, const uint8_t* buf, uint32_t len, AlacWork& w, int16_t* out, int outCh) {
  BR br = { buf, 0, len * 8, false };
  const int depth = c.bitDepth;
  int chIdx = 0;
  int32_t got = -1;                    // このかたまりのサンプル数
  for (;;) {
    uint32_t tag = br.get(3);
    if (br.bad) return -1;
    if (tag == 7) break;               // END
    if (tag == 0 || tag == 3 || tag == 1) {   // SCE・LFE・CPE
      int nch = tag == 1 ? 2 : 1;
      br.get(4);                       // 要素の番号
      if (br.get(12) != 0) return -1;  // 使わない 12bit は 0
      uint32_t hb = br.get(4);
      bool partial = hb >> 3;
      uint32_t bytesShifted = (hb >> 1) & 3;
      bool escape = hb & 1;
      if (bytesShifted == 3) return -1;
      uint32_t n = c.frameLength;
      if (partial) n = br.get(32);
      if (br.bad || n == 0 || n > c.frameLength) return -1;
      if (got >= 0 && (uint32_t)got != n) return -1;
      got = (int32_t)n;
      if (chIdx + nch > outCh) return -1;
      int32_t* U = w.mixU;
      int32_t* V = w.mixV;
      int mixBits = 0, mixRes = 0;
      uint32_t shiftN = 0;             // ビット
      if (!escape) {
        mixBits = (int)br.get(8);
        mixRes = (int8_t)br.get(8);
        Pred pu, pv;
        readPred(br, pu);
        if (nch == 2) readPred(br, pv);
        int chanBits = depth - (int)bytesShifted * 8 + (nch == 2 ? 1 : 0);
        if (chanBits < 1 || chanBits > 32) return -1;
        BR shiftBr = br;
        shiftN = bytesShifted * 8;
        if (shiftN) br.skip(shiftN * nch * n);   // 下のビットは後ろの値の前に並ぶ
        if (br.bad) return -1;
        if (!decodeChan(br, c, pu, w.pred, U, n, (uint32_t)chanBits)) return -1;
        if (nch == 2 && !decodeChan(br, c, pv, w.pred, V, n, (uint32_t)chanBits)) return -1;
        if (shiftN) {
          for (uint32_t i = 0; i < n * nch; i++) w.shift[i] = (uint16_t)shiftBr.get((int)shiftN);
          if (shiftBr.bad) return -1;
        }
      } else {                         // 圧縮しないかたまり: そのまま並ぶ(下のビットの分けは無い)
        for (uint32_t i = 0; i < n; i++) {
          U[i] = br.getS(depth);
          if (nch == 2) V[i] = br.getS(depth);
        }
        if (br.bad) return -1;
      }
      // 混ぜ方を戻して、下のビットを足して出す
      int16_t* o = out + chIdx;
      if (nch == 1) {
        for (uint32_t i = 0; i < n; i++) {
          int32_t v = U[i];
          if (shiftN) v = (int32_t)(((uint32_t)v << shiftN) | w.shift[i]);
          o[i * outCh] = to16(v, depth);
        }
      } else {
        for (uint32_t i = 0; i < n; i++) {
          int32_t l, r;
          if (mixRes) {
            l = U[i] + V[i] - ((mixRes * V[i]) >> mixBits);
            r = l - V[i];
          } else {
            l = U[i];
            r = V[i];
          }
          if (shiftN) {
            l = (int32_t)(((uint32_t)l << shiftN) | w.shift[i * 2]);
            r = (int32_t)(((uint32_t)r << shiftN) | w.shift[i * 2 + 1]);
          }
          o[i * outCh] = to16(l, depth);
          o[i * outCh + 1] = to16(r, depth);
        }
      }
      chIdx += nch;
    } else if (tag == 4) {             // DSE: 飛ばす
      br.get(4);
      bool alignFlag = br.get(1);
      uint32_t cnt = br.get(8);
      if (cnt == 255) cnt += br.get(8);
      if (alignFlag) br.align();
      br.skip(cnt * 8);
    } else if (tag == 6) {             // FIL: 飛ばす
      uint32_t cnt = br.get(4);
      if (cnt == 15) cnt += br.get(8) - 1;
      br.skip(cnt * 8);
    } else {
      return -1;                       // CCE・PCE は使われない
    }
    if (br.bad) return -1;
  }
  if (got < 0 || chIdx != outCh) return -1;
  return got;
}

}  // namespace m4a
