// SPDX-License-Identifier: AGPL-3.0-or-later
// Self-contained RFC 1951 raw DEFLATE compressor (fixed Huffman + LZ77) for vmhud_bled.
// Produces raw DEFLATE streams compatible with Apple NSData(.zlib) and zlib inflateInit2(-15).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <vector>

namespace vmhud_ble {

namespace detail {

class BitWriter {
 public:
  explicit BitWriter(std::vector<uint8_t> &out) : out_(out) {}

  void putBitsLsb(uint32_t val, int nBits) {
    bitBuf_ |= (val << bitCnt_);
    bitCnt_ += nBits;
    while (bitCnt_ >= 8) {
      out_.push_back(static_cast<uint8_t>(bitBuf_ & 0xFFu));
      bitBuf_ >>= 8;
      bitCnt_ -= 8;
    }
  }

  void putBitsMsb(uint32_t code, int nBits) {
    uint32_t rev = 0;
    for (int i = 0; i < nBits; ++i) {
      rev = (rev << 1) | (code & 1u);
      code >>= 1;
    }
    putBitsLsb(rev, nBits);
  }

  void flush() {
    if (bitCnt_ > 0) {
      out_.push_back(static_cast<uint8_t>(bitBuf_ & 0xFFu));
      bitBuf_ = 0;
      bitCnt_ = 0;
    }
  }

 private:
  std::vector<uint8_t> &out_;
  uint32_t bitBuf_ = 0;
  int bitCnt_ = 0;
};

inline void emitFixedLitLen(BitWriter &bw, uint32_t sym) {
  if (sym <= 143u) {
    bw.putBitsMsb(0x30u + sym, 8);
  } else if (sym <= 255u) {
    bw.putBitsMsb(0x190u + (sym - 144u), 9);
  } else if (sym <= 279u) {
    bw.putBitsMsb(sym - 256u, 7);
  } else {
    bw.putBitsMsb(0xC0u + (sym - 280u), 8);
  }
}

inline void emitMatchLength(BitWriter &bw, size_t len) {
  static const uint16_t kLenBase[29] = {
      3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
      31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
  static const uint8_t kLenExtra[29] = {
      0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
      2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};

  if (len == 258u) {
    emitFixedLitLen(bw, 285u);
    return;
  }
  for (uint32_t i = 0; i < 28u; ++i) {
    if (len < static_cast<size_t>(kLenBase[i + 1u])) {
      emitFixedLitLen(bw, 257u + i);
      if (kLenExtra[i] > 0) {
        bw.putBitsLsb(static_cast<uint32_t>(len - kLenBase[i]), kLenExtra[i]);
      }
      return;
    }
  }
}

inline void emitMatchDist(BitWriter &bw, size_t dist) {
  if (dist <= 4u) {
    bw.putBitsMsb(static_cast<uint32_t>(dist - 1u), 5);
    return;
  }
  const uint32_t d = static_cast<uint32_t>(dist - 1u);
  uint32_t b = 2u;
  uint32_t t = d >> 2;
  while (t > 1u) {
    t >>= 1;
    ++b;
  }
  const uint32_t half = (d >> (b - 1u)) & 1u;
  const uint32_t code = 2u * b + half;
  const uint32_t base = (1u << b) + (half << (b - 1u)) + 1u;
  const int extraBits = static_cast<int>(b - 1u);
  bw.putBitsMsb(code, 5);
  bw.putBitsLsb(static_cast<uint32_t>(dist) - base, extraBits);
}

inline uint32_t hash3(const uint8_t *p) {
  const uint32_t v = static_cast<uint32_t>(p[0]) |
                     (static_cast<uint32_t>(p[1]) << 8) |
                     (static_cast<uint32_t>(p[2]) << 16);
  return ((v * 2654435761u) >> 20) & 0xFFFu;
}

}  // namespace detail

/// Compress `in[0..inLen)` as a single-block fixed-Huffman RFC 1951 raw DEFLATE stream.
inline bool deflateRaw(const uint8_t *in, size_t inLen, std::vector<uint8_t> &out) {
  out.clear();
  if (inLen > 0 && !in) return false;
  out.reserve(inLen / 2u + 64u);

  out.reserve((inLen / 4u) + 16u);
  detail::BitWriter bw(out);

  // Single final block (BFINAL=1), fixed Huffman (BTYPE=01).
  bw.putBitsLsb(1u, 1);
  bw.putBitsLsb(1u, 2);

  if (inLen > 0) {
    static constexpr size_t kWinSize = 32768u;
    static constexpr size_t kWinMask = kWinSize - 1u;
    static constexpr size_t kHashSize = 4096u;
    static constexpr size_t kMinMatch = 3u;
    static constexpr size_t kMaxMatch = 258u;
    static constexpr int kMaxChain = 24;

    std::vector<int32_t> head(kHashSize, -1);
    std::vector<int32_t> prev(kWinSize, -1);

    size_t pos = 0;
    while (pos < inLen) {
      size_t bestLen = 0;
      size_t bestDist = 0;

      if (pos + kMinMatch <= inLen) {
        const uint32_t h = detail::hash3(in + pos);
        int32_t cand = head[h];
        prev[pos & kWinMask] = cand;
        head[h] = static_cast<int32_t>(pos);

        const size_t maxAvail = (inLen - pos < kMaxMatch) ? (inLen - pos) : kMaxMatch;
        int chain = kMaxChain;
        while (cand >= 0 && chain-- > 0) {
          const size_t cpos = static_cast<size_t>(cand);
          if (pos - cpos > kWinSize) break;

          if (bestLen < kMinMatch || in[cpos + bestLen] == in[pos + bestLen]) {
            size_t mlen = 0;
            while (mlen < maxAvail && in[cpos + mlen] == in[pos + mlen]) {
              ++mlen;
            }
            if (mlen >= kMinMatch && mlen > bestLen) {
              bestLen = mlen;
              bestDist = pos - cpos;
              if (bestLen == maxAvail) break;
            }
          }
          cand = prev[cpos & kWinMask];
        }
      }

      if (bestLen >= kMinMatch) {
        detail::emitMatchLength(bw, bestLen);
        detail::emitMatchDist(bw, bestDist);

        // Index interior positions so subsequent matches stay dense.
        for (size_t k = 1; k < bestLen; ++k) {
          const size_t p = pos + k;
          if (p + kMinMatch <= inLen) {
            const uint32_t h = detail::hash3(in + p);
            prev[p & kWinMask] = head[h];
            head[h] = static_cast<int32_t>(p);
          }
        }
        pos += bestLen;
      } else {
        detail::emitFixedLitLen(bw, in[pos]);
        ++pos;
      }
    }
  }

  detail::emitFixedLitLen(bw, 256u);  // End-of-block symbol.
  bw.flush();
  return true;
}

}  // namespace vmhud_ble
