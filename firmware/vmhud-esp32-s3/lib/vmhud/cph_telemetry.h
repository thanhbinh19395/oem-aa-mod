// SPDX-License-Identifier: AGPL-3.0-or-later
// Portable binary telemetry codec & distance-bucket delta policy for
// streaming VietMap iOS speed limits, sticky signs, upcoming alerts, and approaching
// distances from vmhud-esp32-s3 / vmhud_bled (GATT service FFF8 / char FFF9) to CarPlay Helper.
//
// Wire formats:
//   v2 (0xA8, fixed 17 bytes):
//     [0]=0xA8, [1]=14, [2]=flags, [3]=postedSpeedLimit, [4]=currentSpeed,
//     [5]=stickySign1, [6]=stickySign2, [7]=upcomingSpeedLimit,
//     [8..9]=upcomingSpeedDistM (BE16), [10]=activeSignCode,
//     [11..12]=activeSignDistM (BE16), [13]=upcomingSign2Code,
//     [14..15]=upcomingSign2DistM (BE16), [16]=XOR(0..15)
//   v1 (0xA7, legacy 13..28 bytes): accepted on decode for backward compatibility.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "traffic_sign_classifier.h"

namespace vmhud {

static constexpr uint8_t kCphFrameMagic      = 0xA7;
static constexpr uint8_t kCphV2FrameMagic    = 0xA8;
static constexpr size_t  kCphV2FrameBytes    = 17;
static constexpr size_t  kCphMaxSignText     = 15;
static constexpr size_t  kCphMinFrameBytes   = 13;  // v1: 0xA7, len, flags..signDist(9B), textLen(1B), xor(1B)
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
  uint8_t  stickySign1        = 0;  // VietMapSignCode, 0 = none (H50 CMD 0x02 stickyAlert1)
  uint8_t  stickySign2        = 0;  // VietMapSignCode, 0 = none (H50 CMD 0x02 stickyAlert2)
  uint8_t  upcomingSpeedLimit = 0;  // 5..200 km/h, 0 = none
  uint16_t upcomingSpeedDistM = 0;  // meters from CMD 0x03 / 0x01 / 0x41, 0 = unknown
  uint8_t  activeSignCode     = 0;  // VietMapSignCode, 0 = none (upcoming sign 1)
  uint16_t activeSignDistM    = 0;  // meters, 0 = unspecified
  uint8_t  upcomingSign2Code  = 0;  // VietMapSignCode, 0 = none (upcoming sign 2)
  uint16_t upcomingSign2DistM = 0;  // meters, 0 = unspecified
  char     activeSignText[kCphMaxSignText + 1] = {0};  // Legacy v1 CMD 0x06 text
};

inline bool operator==(const CphTelemetryState &a, const CphTelemetryState &b) {
  return a.vietmapConnected   == b.vietmapConnected   &&
         a.overspeed          == b.overspeed          &&
         a.navActive          == b.navActive          &&
         a.cmuConnected       == b.cmuConnected       &&
         a.cmuDebugEnabled    == b.cmuDebugEnabled    &&
         a.postedSpeedLimit   == b.postedSpeedLimit   &&
         a.currentSpeed       == b.currentSpeed       &&
         a.stickySign1        == b.stickySign1        &&
         a.stickySign2        == b.stickySign2        &&
         a.upcomingSpeedLimit == b.upcomingSpeedLimit &&
         a.upcomingSpeedDistM == b.upcomingSpeedDistM &&
         a.activeSignCode     == b.activeSignCode     &&
         a.activeSignDistM    == b.activeSignDistM    &&
         a.upcomingSign2Code  == b.upcomingSign2Code  &&
         a.upcomingSign2DistM == b.upcomingSign2DistM &&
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

// Quantize raw approaching distance in meters into 4 coarse ActivityKit-safe display buckets:
//   0        -> 0 (no distance)
//   1..50    -> 50
//   51..100  -> 100
//   101..300 -> 300
//   301..500 -> 500
//   > 500    -> 501 (beyond 500m threshold: distance hidden on CarPlay UI)
inline uint16_t quantizeApproachBucket(uint16_t distM) {
  if (distM == 0)   return 0;
  if (distM <= 50)  return 50;
  if (distM <= 100) return 100;
  if (distM <= 300) return 300;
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

  out[0]  = kCphV2FrameMagic;
  out[1]  = 14u;  // bytes [2 .. 15]
  out[2]  = flags;
  out[3]  = (st.postedSpeedLimit >= 5 && st.postedSpeedLimit <= 200) ? st.postedSpeedLimit : 0;
  out[4]  = st.currentSpeed;
  out[5]  = st.vietmapConnected ? st.stickySign1 : 0;
  out[6]  = st.vietmapConnected ? st.stickySign2 : 0;
  out[7]  = (st.upcomingSpeedLimit >= 5 && st.upcomingSpeedLimit <= 200) ? st.upcomingSpeedLimit : 0;
  out[8]  = static_cast<uint8_t>((st.upcomingSpeedDistM >> 8) & 0xFFu);
  out[9]  = static_cast<uint8_t>(st.upcomingSpeedDistM & 0xFFu);
  out[10] = st.vietmapConnected ? st.activeSignCode : 0;
  out[11] = static_cast<uint8_t>((st.activeSignDistM >> 8) & 0xFFu);
  out[12] = static_cast<uint8_t>(st.activeSignDistM & 0xFFu);
  out[13] = st.vietmapConnected ? st.upcomingSign2Code : 0;
  out[14] = static_cast<uint8_t>((st.upcomingSign2DistM >> 8) & 0xFFu);
  out[15] = static_cast<uint8_t>(st.upcomingSign2DistM & 0xFFu);

  uint8_t x = 0;
  for (size_t i = 0; i < 16u; ++i) x ^= out[i];
  out[16] = x;
  return kCphV2FrameBytes;
}

inline bool decodeCphFrame(const uint8_t *buf, size_t len, CphTelemetryState &out) {
  if (!buf || len < kCphMinFrameBytes || len > kCphMaxFrameBytes) return false;

  if (buf[0] == kCphV2FrameMagic) {
    if (len != kCphV2FrameBytes || buf[1] != 14u) return false;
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
    out.stickySign1        = buf[5];
    out.stickySign2        = buf[6];
    out.upcomingSpeedLimit = buf[7];
    out.upcomingSpeedDistM = (uint16_t(buf[8]) << 8) | uint16_t(buf[9]);
    out.activeSignCode     = buf[10];
    out.activeSignDistM    = (uint16_t(buf[11]) << 8) | uint16_t(buf[12]);
    out.upcomingSign2Code  = buf[13];
    out.upcomingSign2DistM = (uint16_t(buf[14]) << 8) | uint16_t(buf[15]);
    return true;
  }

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
  if (prev.stickySign1        != curr.stickySign1)        return true;
  if (prev.stickySign2        != curr.stickySign2)        return true;
  if (prev.upcomingSpeedLimit != curr.upcomingSpeedLimit) return true;
  if (prev.activeSignCode     != curr.activeSignCode)     return true;
  if (prev.upcomingSign2Code  != curr.upcomingSign2Code)  return true;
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
  if (curr.upcomingSign2Code != 0 &&
      quantizeApproachBucket(prev.upcomingSign2DistM) !=
          quantizeApproachBucket(curr.upcomingSign2DistM)) {
    return true;
  }
  return false;
}

}  // namespace vmhud
