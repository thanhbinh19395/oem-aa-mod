// SPDX-License-Identifier: AGPL-3.0-or-later
// Portable C++11 binary parser & stream framer for iCar C33 / I3C / IP24 BLE TPMS
// notifications (0xFC framing with XOR checksum). Matches CarPlay Helper's FCParser.swift
// and TireModels.swift. Zero dynamic allocation; host-testable and ESP32/GCC 4.9.1 safe.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace vmhud {

enum TpmsHealth : uint8_t {
  kTpmsHealthNormal       = 0,
  kTpmsHealthLowPressure  = 1,
  kTpmsHealthHighPressure = 2,
  kTpmsHealthHighTemp     = 3,
  kTpmsHealthFault        = 4,
};

struct TpmsWheelReading {
  uint8_t wheel          = 0;     // 1=FL, 2=FR, 3=RL, 4=RR
  int16_t pressureBar100 = -1;    // Bar * 100 (e.g. 230 = 2.30 Bar = 33.4 PSI), -1 = unknown
  int16_t tempC          = -128;  // Celsius, -128 = unknown
  uint8_t alarm          = 0;     // 4 = sensor fault
};

enum TpmsEventKind : uint8_t {
  kTpmsEvtNone         = 0,
  kTpmsEvtTire         = 1,
  kTpmsEvtAckReset     = 2,
  kTpmsEvtAckSwap      = 3,
  kTpmsEvtSensorPairId = 4,
  kTpmsEvtAllSensorIds = 5,
};

struct TpmsEvent {
  TpmsEventKind    kind = kTpmsEvtNone;
  TpmsWheelReading reading{};
  uint8_t          swapW1 = 0;
  uint8_t          swapW2 = 0;
  uint8_t          pairWheel = 0;
  char             sensorIds[4][9]{};
};

inline uint8_t tpmsXorChecksum(const uint8_t *buf, size_t len) {
  uint8_t x = 0;
  if (!buf) return 0;
  for (size_t i = 0; i < len; ++i) {
    x ^= buf[i];
  }
  return x;
}

inline void tpmsFormatHex4(const uint8_t in[4], char out[9]) {
  static const char kHex[] = "0123456789ABCDEF";
  for (int i = 0; i < 4; ++i) {
    out[i * 2]     = kHex[(in[i] >> 4) & 0x0Fu];
    out[i * 2 + 1] = kHex[in[i] & 0x0Fu];
  }
  out[8] = '\0';
}

inline bool tpmsHasValidChecksum(const uint8_t *frame, size_t len) {
  if (!frame || len < 4u || frame[0] != 0xFCu) return false;
  const size_t lengthByte = frame[1];
  if (lengthByte < 2u || lengthByte > 32u) return false;
  if (len != lengthByte + 2u) return false;
  return tpmsXorChecksum(frame, lengthByte + 1u) == frame[lengthByte + 1u];
}

inline bool tpmsDecodeVerifiedFrame(const uint8_t *frame, size_t len, TpmsEvent &out) {
  out = TpmsEvent{};
  if (!frame || len < 4u || frame[0] != 0xFCu) return false;
  const uint8_t opcode = frame[1];

  switch (opcode) {
    case 0x02u:
      if (len == 4u && frame[2] == 0xD5u && frame[3] == 0x2Bu) {
        out.kind = kTpmsEvtAckReset;
        return true;
      }
      return false;

    case 0x04u:
      if (len == 6u && frame[2] == 0xE5u &&
          frame[3] >= 1u && frame[3] <= 4u &&
          frame[4] >= 1u && frame[4] <= 4u) {
        out.kind = kTpmsEvtAckSwap;
        out.swapW1 = frame[3];
        out.swapW2 = frame[4];
        return true;
      }
      return false;

    case 0x07u:
      if (len == 9u && frame[3] >= 1u && frame[3] <= 4u) {
        out.kind = kTpmsEvtSensorPairId;
        out.pairWheel = frame[3];
        tpmsFormatHex4(frame + 4, out.sensorIds[0]);
        return true;
      }
      return false;

    case 0x08u: {
      if (len < 9u || frame[3] < 1u || frame[3] > 4u) return false;
      const uint8_t t6 = frame[6];
      const uint8_t tempByte = (t6 == 0u) ? frame[7] : t6;
      out.kind = kTpmsEvtTire;
      out.reading.wheel = frame[3];
      out.reading.alarm = frame[4];
      out.reading.pressureBar100 = static_cast<int16_t>(static_cast<uint16_t>(frame[5]) * 10u);
      out.reading.tempC = static_cast<int16_t>(tempByte);
      return true;
    }

    case 0x09u: {
      if (len < 9u || frame[3] < 1u || frame[3] > 4u) return false;
      const uint32_t raw = (static_cast<uint32_t>(frame[5]) << 8) |
                           static_cast<uint32_t>(frame[6]);
      const uint32_t bar100 = (raw * 100u + 72u) / 145u;
      out.kind = kTpmsEvtTire;
      out.reading.wheel = frame[3];
      out.reading.alarm = frame[4];
      out.reading.pressureBar100 = static_cast<int16_t>((bar100 > 1000u) ? 1000u : bar100);
      out.reading.tempC = static_cast<int16_t>(frame[7]);
      return true;
    }

    case 0x11u:
      if (len != 19u) return false;
      out.kind = kTpmsEvtAllSensorIds;
      for (int i = 0; i < 4; ++i) {
        tpmsFormatHex4(frame + 2 + i * 4, out.sensorIds[i]);
      }
      return true;

    default:
      return false;
  }
}

class TpmsStreamFramer {
 public:
  static constexpr uint8_t kSyncByte = 0xFCu;
  static constexpr size_t  kMinLen   = 2u;
  static constexpr size_t  kMaxLen   = 32u;
  static constexpr size_t  kBufCap   = 512u;

  void reset() { len_ = 0u; }
  size_t bufferedBytes() const { return len_; }

  template <typename Fn>
  void feed(const uint8_t *data, size_t n, Fn cb) {
    if (!data || n == 0u) return;
    if (n >= kBufCap) {
      memcpy(buf_, data + (n - kBufCap), kBufCap);
      len_ = kBufCap;
    } else if (len_ + n > kBufCap) {
      const size_t drop = (len_ + n) - kBufCap;
      if (drop < len_) {
        memmove(buf_, buf_ + drop, len_ - drop);
        len_ -= drop;
      } else {
        len_ = 0u;
      }
      memcpy(buf_ + len_, data, n);
      len_ += n;
    } else {
      memcpy(buf_ + len_, data, n);
      len_ += n;
    }

    size_t cursor = 0u;
    while (cursor < len_) {
      if (buf_[cursor] != kSyncByte) {
        ++cursor;
        continue;
      }
      const size_t rem = len_ - cursor;
      if (rem < 2u) break;
      const size_t lengthByte = buf_[cursor + 1u];
      if (lengthByte < kMinLen || lengthByte > kMaxLen) {
        ++cursor;
        continue;
      }
      const size_t frameLen = lengthByte + 2u;
      if (rem < frameLen) break;

      if (tpmsHasValidChecksum(buf_ + cursor, frameLen)) {
        TpmsEvent ev;
        if (tpmsDecodeVerifiedFrame(buf_ + cursor, frameLen, ev)) {
          cb(ev);
        }
        cursor += frameLen;
      } else {
        ++cursor;
      }
    }

    if (cursor > 0u) {
      const size_t left = len_ - cursor;
      if (left > 0u) memmove(buf_, buf_ + cursor, left);
      len_ = left;
    }
  }

 private:
  uint8_t buf_[kBufCap]{};
  size_t  len_ = 0u;
};

inline size_t tpmsBuildTireSwapCmd(uint8_t w1, uint8_t w2, uint8_t out[6]) {
  if (!out || w1 < 1u || w1 > 4u || w2 < 1u || w2 > 4u || w1 == w2) return 0u;
  out[0] = 0xFCu;
  out[1] = 0x04u;
  out[2] = 0xE5u;
  out[3] = w1;
  out[4] = w2;
  out[5] = tpmsXorChecksum(out, 5u);
  return 6u;
}

inline TpmsHealth tpmsEvaluateHealth(int16_t bar100,
                                     int16_t tempC,
                                     uint8_t alarm,
                                     uint8_t minBar10,
                                     uint8_t maxBar10,
                                     uint8_t maxTempC) {
  if (alarm == 4u) return kTpmsHealthFault;
  if (bar100 > 0 && bar100 < static_cast<int16_t>(minBar10) * 10) return kTpmsHealthLowPressure;
  if (bar100 > 0 && bar100 > static_cast<int16_t>(maxBar10) * 10) return kTpmsHealthHighPressure;
  if (tempC > -128 && tempC > static_cast<int16_t>(maxTempC)) return kTpmsHealthHighTemp;
  return kTpmsHealthNormal;
}

}  // namespace vmhud
