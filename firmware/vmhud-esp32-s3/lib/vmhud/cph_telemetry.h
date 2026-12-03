// SPDX-License-Identifier: AGPL-3.0-or-later
// Portable 12-byte binary telemetry codec & distance-bucket delta policy for
// streaming VietMap iOS speed limits, prohibition signs, and approaching
// distances from vmhud-esp32-s3 (GATT service FFF8 / char FFF9) to CarPlay Helper.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "traffic_sign_classifier.h"

namespace vmhud {

static constexpr uint8_t kCphFrameMagic      = 0xA7;
static constexpr size_t  kCphMaxSignText     = 15;
static constexpr size_t  kCphMinFrameBytes   = 13;  // 0xA7, len, flags..signDist(9B), textLen(1B), xor(1B)
static constexpr size_t  kCphMaxFrameBytes   = kCphMinFrameBytes + kCphMaxSignText;  // 28 bytes max

static constexpr uint8_t kCphFlagVietMapConn = 0x01;
static constexpr uint8_t kCphFlagOverspeed   = 0x02;
static constexpr uint8_t kCphFlagNavActive   = 0x04;
static constexpr uint8_t kCphFlagCmuConn     = 0x08;
static constexpr uint8_t kCphFlagCmuDebug    = 0x10;

struct CphTelemetryState {
  bool     vietmapConnected   = false;
  bool     overspeed          = false;
  bool     navActive          = false;
  bool     cmuConnected       = false;
  bool     cmuDebugEnabled    = false;
  uint8_t  postedSpeedLimit   = 0;  // 5..200 km/h, 0 = none
  uint8_t  currentSpeed       = 0;  // 0..255 km/h clamped
  uint8_t  upcomingSpeedLimit = 0;  // 5..200 km/h, 0 = none
  uint16_t upcomingSpeedDistM = 0;  // meters from CMD 0x01 / 0x41, 0 = unknown
  uint8_t  activeSignCode     = 0;  // VietMapSignCode, 0 = none
  uint16_t activeSignDistM    = 0;  // meters from CMD 0x01 / 0x41, 0 = unspecified
  char     activeSignText[kCphMaxSignText + 1] = {0};  // Raw CMD 0x06 text (e.g. "250 m", "1.2 km")
};

inline bool operator==(const CphTelemetryState &a, const CphTelemetryState &b) {
  return a.vietmapConnected   == b.vietmapConnected   &&
         a.overspeed          == b.overspeed          &&
         a.navActive          == b.navActive          &&
         a.cmuConnected       == b.cmuConnected       &&
         a.cmuDebugEnabled    == b.cmuDebugEnabled    &&
         a.postedSpeedLimit   == b.postedSpeedLimit   &&
         a.currentSpeed       == b.currentSpeed       &&
         a.upcomingSpeedLimit == b.upcomingSpeedLimit &&
         a.upcomingSpeedDistM == b.upcomingSpeedDistM &&
         a.activeSignCode     == b.activeSignCode     &&
         a.activeSignDistM    == b.activeSignDistM    &&
         strcmp(a.activeSignText, b.activeSignText) == 0;
}

inline bool operator!=(const CphTelemetryState &a, const CphTelemetryState &b) {
  return !(a == b);
}

// Evaluate overspeed flag with +2 km/h set / 0 km/h clear hysteresis so minor
// GPS jitter around the limit does not flicker BLE & ActivityKit updates.
inline bool evaluateOverspeed(uint8_t postedLimit, uint16_t currentSpeedKmh,
                              bool prevOverspeed, uint8_t toleranceKmh = 2) {
  if (postedLimit < 5 || postedLimit > 200) return false;
  if (prevOverspeed) {
    return currentSpeedKmh > uint16_t(postedLimit);
  }
  return currentSpeedKmh > uint16_t(postedLimit) + uint16_t(toleranceKmh);
}

// Quantize raw approaching distance in meters into 2 coarse ActivityKit-safe display buckets:
//   0        -> 0 (no distance)
//   1..100   -> 100
//   101..500 -> 500
//   > 500    -> 501 (beyond 500m threshold: distance hidden on CarPlay UI)
inline uint16_t quantizeApproachBucket(uint16_t distM) {
  if (distM == 0)   return 0;
  if (distM <= 100) return 100;
  if (distM <= 500) return 500;
  return 501;
}

// Camera alerts (speed camera 0x20 and traffic camera 0x21) are disabled per user preference.
inline uint8_t cameraTypeToSignCode(uint8_t /*camType*/, uint16_t /*camDist*/) {
  return kSignNone;
}

inline bool extractCmd01CameraAlert(const Frame & /*frame*/,
                                    const CameraParseResult & /*cam*/,
                                    uint8_t &outSignCode,
                                    uint16_t &outDistM) {
  outSignCode = kSignNone;
  outDistM = 0;
  return false;
}

inline size_t encodeCphFrame(const CphTelemetryState &st, uint8_t out[kCphMaxFrameBytes]) {
  uint8_t flags = 0;
  if (st.vietmapConnected) flags |= kCphFlagVietMapConn;
  if (st.overspeed)        flags |= kCphFlagOverspeed;
  if (st.navActive)        flags |= kCphFlagNavActive;
  if (st.cmuConnected)     flags |= kCphFlagCmuConn;
  if (st.cmuDebugEnabled)  flags |= kCphFlagCmuDebug;

  size_t textLen = 0;
  if (st.vietmapConnected) {
    while (textLen < kCphMaxSignText && st.activeSignText[textLen] != '\0') {
      ++textLen;
    }
  }

  out[0]  = kCphFrameMagic;
  out[1]  = static_cast<uint8_t>(10u + textLen);  // bytes [2 .. 11+textLen] + XOR byte
  out[2]  = flags;
  out[3]  = (st.postedSpeedLimit >= 5 && st.postedSpeedLimit <= 200) ? st.postedSpeedLimit : 0;
  out[4]  = st.currentSpeed;
  out[5]  = (st.upcomingSpeedLimit >= 5 && st.upcomingSpeedLimit <= 200) ? st.upcomingSpeedLimit : 0;
  out[6]  = static_cast<uint8_t>((st.upcomingSpeedDistM >> 8) & 0xFFu);
  out[7]  = static_cast<uint8_t>(st.upcomingSpeedDistM & 0xFFu);
  out[8]  = st.activeSignCode;
  out[9]  = static_cast<uint8_t>((st.activeSignDistM >> 8) & 0xFFu);
  out[10] = static_cast<uint8_t>(st.activeSignDistM & 0xFFu);
  out[11] = static_cast<uint8_t>(textLen);
  if (textLen > 0) {
    memcpy(out + 12, st.activeSignText, textLen);
  }

  const size_t xorIdx = 12u + textLen;
  uint8_t x = 0;
  for (size_t i = 0; i < xorIdx; ++i) x ^= out[i];
  out[xorIdx] = x;
  return xorIdx + 1u;
}

inline bool decodeCphFrame(const uint8_t *buf, size_t len, CphTelemetryState &out) {
  if (!buf || len < kCphMinFrameBytes || len > kCphMaxFrameBytes) return false;
  if (buf[0] != kCphFrameMagic) return false;
  const size_t textLen = buf[11];
  if (textLen > kCphMaxSignText || len != kCphMinFrameBytes + textLen) return false;
  if (buf[1] != static_cast<uint8_t>(10u + textLen)) return false;

  uint8_t x = 0;
  for (size_t i = 0; i + 1 < len; ++i) x ^= buf[i];
  if (x != buf[len - 1]) return false;

  out = CphTelemetryState{};
  out.vietmapConnected   = (buf[2] & kCphFlagVietMapConn) != 0;
  out.overspeed          = (buf[2] & kCphFlagOverspeed) != 0;
  out.navActive          = (buf[2] & kCphFlagNavActive) != 0;
  out.cmuConnected       = (buf[2] & kCphFlagCmuConn) != 0;
  out.cmuDebugEnabled    = (buf[2] & kCphFlagCmuDebug) != 0;
  out.postedSpeedLimit   = buf[3];
  out.currentSpeed       = buf[4];
  out.upcomingSpeedLimit = buf[5];
  out.upcomingSpeedDistM = (uint16_t(buf[6]) << 8) | uint16_t(buf[7]);
  out.activeSignCode     = buf[8];
  out.activeSignDistM    = (uint16_t(buf[9]) << 8) | uint16_t(buf[10]);
  if (textLen > 0) {
    memcpy(out.activeSignText, buf + 12, textLen);
  }
  out.activeSignText[textLen] = '\0';
  return true;
}

// Parse CMD 0x06 distance strings (e.g. "295 m", "80m", "1.2 km", "0,4km") into quantized buckets so
// 1Hz meter/km countdowns do not spam BLE notifications and exhaust iOS ActivityKit budget.
inline bool quantizeOverlayMeterText(const char *txt, uint16_t &outBucket) {
  if (!txt || txt[0] == '\0') return false;
  size_t i = 0;
  while (txt[i] == ' ') ++i;
  if (txt[i] < '0' || txt[i] > '9') return false;
  uint32_t whole = 0;
  while (txt[i] >= '0' && txt[i] <= '9') {
    whole = whole * 10u + uint32_t(txt[i] - '0');
    if (whole > 60000u) return false;
    ++i;
  }
  uint32_t frac = 0;
  uint32_t fracScale = 1;
  bool hasFrac = false;
  if (txt[i] == '.' || txt[i] == ',') {
    hasFrac = true;
    ++i;
    while (txt[i] >= '0' && txt[i] <= '9') {
      if (fracScale < 1000u) {
        frac = frac * 10u + uint32_t(txt[i] - '0');
        fracScale *= 10u;
      }
      ++i;
    }
  }
  while (txt[i] == ' ') ++i;
  if ((txt[i] == 'k' || txt[i] == 'K') && (txt[i + 1] == 'm' || txt[i + 1] == 'M') &&
      txt[i + 2] == '\0') {
    uint32_t meters = whole * 1000u + (frac * 1000u + fracScale / 2u) / fracScale;
    if (meters > 60000u) meters = 60000u;
    outBucket = quantizeApproachBucket(static_cast<uint16_t>(meters));
    return true;
  }
  if (!hasFrac && (txt[i] == 'm' || txt[i] == 'M') && txt[i + 1] == '\0') {
    outBucket = quantizeApproachBucket(static_cast<uint16_t>(whole));
    return true;
  }
  return false;
}

// Returns true when two states differ in any CarPlay-visible semantic property
// (ignoring raw 1 km/h GPS speed drift, overspeed, and sub-bucket numeric/text meter ticks;
// overspeed is handled directly on the Mazda HUD instead of CarPlay Live Activity).
inline bool isCphSemanticChange(const CphTelemetryState &prev,
                                const CphTelemetryState &curr) {
  if (prev.vietmapConnected   != curr.vietmapConnected)   return true;
  if (prev.cmuConnected       != curr.cmuConnected)       return true;
  if (prev.cmuDebugEnabled    != curr.cmuDebugEnabled)    return true;
  if (prev.postedSpeedLimit   != curr.postedSpeedLimit)   return true;
  if (prev.upcomingSpeedLimit != curr.upcomingSpeedLimit) return true;
  if (prev.activeSignCode     != curr.activeSignCode)     return true;
  if (strcmp(prev.activeSignText, curr.activeSignText) != 0) {
    uint16_t prevTxtBucket = 0;
    uint16_t currTxtBucket = 0;
    if (quantizeOverlayMeterText(prev.activeSignText, prevTxtBucket) &&
        quantizeOverlayMeterText(curr.activeSignText, currTxtBucket)) {
      if (prevTxtBucket != currTxtBucket) return true;
    } else {
      return true;
    }
  }
  if (curr.activeSignText[0] == '\0' && curr.upcomingSpeedLimit != 0 &&
      quantizeApproachBucket(prev.upcomingSpeedDistM) !=
          quantizeApproachBucket(curr.upcomingSpeedDistM)) {
    return true;
  }
  if (curr.activeSignText[0] == '\0' && curr.activeSignCode != 0 &&
      quantizeApproachBucket(prev.activeSignDistM) !=
          quantizeApproachBucket(curr.activeSignDistM)) {
    return true;
  }
  return false;
}

}  // namespace vmhud
