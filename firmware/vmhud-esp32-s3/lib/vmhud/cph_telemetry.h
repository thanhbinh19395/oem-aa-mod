// SPDX-License-Identifier: AGPL-3.0-or-later
// Portable binary telemetry codec & distance-bucket delta policy for
// streaming VietMap iOS speed limits, sticky signs, upcoming alerts, and lane
// guidance from vmhud-esp32-s3 / vmhud_bled (GATT service FFF8 / char FFF9) to
// CarPlay Helper.
//
// Unified 0xA8 wire format (18 + laneCount bytes, 18..26 bytes total):
//   [0]               = 0xA8
//   [1]               = 15 + laneCount  (payload bytes [2 .. 16 + laneCount])
//   [2]               = flags
//   [3]               = postedSpeedLimit (5..200 km/h, 0 = none)
//   [4]               = currentSpeed (km/h)
//   [5]               = stickySign1 (VietMapSignCode, 0 = none)
//   [6]               = stickySign2 (VietMapSignCode, 0 = none)
//   [7]               = upcomingSpeedLimit (5..200 km/h, 0 = none)
//   [8..9]            = upcomingSpeedDistM (BE16)
//   [10]              = activeSignCode (VietMapSignCode, 0 = none)
//   [11..12]          = activeSignDistM (BE16)
//   [13]              = upcomingSign2Code (VietMapSignCode, 0 = none)
//   [14..15]          = upcomingSign2DistM (BE16)
//   [16]              = laneCount (0..8)
//   [17..17+N-1]      = Mazda OemLaneCode (1..70, left -> right)
//   [17+N]            = XOR(0 .. 16 + N)
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "traffic_sign_classifier.h"

namespace vmhud {

static constexpr uint8_t kCphV2FrameMagic    = 0xA8;
static constexpr size_t  kCphMinFrameBytes   = 18;  // 0 lanes
static constexpr size_t  kCphMaxFrameBytes   = 26;  // 8 lanes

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
  uint16_t upcomingSpeedDistM = 0;  // meters from CMD 0x03, 0 = unknown
  uint8_t  activeSignCode     = 0;  // VietMapSignCode, 0 = none (upcoming sign 1)
  uint16_t activeSignDistM    = 0;  // meters, 0 = unspecified
  uint8_t  upcomingSign2Code  = 0;  // VietMapSignCode, 0 = none (upcoming sign 2)
  uint16_t upcomingSign2DistM = 0;  // meters, 0 = unspecified
  uint8_t  laneCount          = 0;  // 0..8 active Mazda OemLaneCode slots
  uint8_t  lanes[8]           = {0};
};

inline bool operator==(const CphTelemetryState &a, const CphTelemetryState &b) {
  if (a.vietmapConnected   != b.vietmapConnected   ||
      a.overspeed          != b.overspeed          ||
      a.navActive          != b.navActive          ||
      a.cmuConnected       != b.cmuConnected       ||
      a.cmuDebugEnabled    != b.cmuDebugEnabled    ||
      a.postedSpeedLimit   != b.postedSpeedLimit   ||
      a.currentSpeed       != b.currentSpeed       ||
      a.stickySign1        != b.stickySign1        ||
      a.stickySign2        != b.stickySign2        ||
      a.upcomingSpeedLimit != b.upcomingSpeedLimit ||
      a.upcomingSpeedDistM != b.upcomingSpeedDistM ||
      a.activeSignCode     != b.activeSignCode     ||
      a.activeSignDistM    != b.activeSignDistM    ||
      a.upcomingSign2Code  != b.upcomingSign2Code  ||
      a.upcomingSign2DistM != b.upcomingSign2DistM ||
      a.laneCount          != b.laneCount) {
    return false;
  }
  const uint8_t n = (a.laneCount > 8u) ? 8u : a.laneCount;
  return (n == 0u) || (memcmp(a.lanes, b.lanes, n) == 0);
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

  const uint8_t nLanes = st.vietmapConnected
                             ? ((st.laneCount > 8u) ? 8u : st.laneCount)
                             : 0u;

  out[0]  = kCphV2FrameMagic;
  out[1]  = static_cast<uint8_t>(15u + nLanes);  // bytes [2 .. 16 + nLanes]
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
  out[16] = nLanes;
  for (uint8_t i = 0; i < nLanes; ++i) {
    out[17u + i] = st.lanes[i];
  }

  const size_t xorIdx = 17u + nLanes;
  uint8_t x = 0;
  for (size_t i = 0; i < xorIdx; ++i) x ^= out[i];
  out[xorIdx] = x;
  return xorIdx + 1u;
}

inline bool decodeCphFrame(const uint8_t *buf, size_t len, CphTelemetryState &out) {
  if (!buf || len < kCphMinFrameBytes || len > kCphMaxFrameBytes) return false;
  if (buf[0] != kCphV2FrameMagic) return false;

  const uint8_t nLanes = buf[16];
  if (nLanes > 8u || len != static_cast<size_t>(18u + nLanes)) return false;
  if (buf[1] != static_cast<uint8_t>(15u + nLanes)) return false;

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
  out.laneCount          = nLanes;
  for (uint8_t i = 0; i < nLanes; ++i) {
    out.lanes[i] = buf[17u + i];
  }
  return true;
}

// Returns true when two states differ in any CarPlay-visible semantic property
// (ignoring raw 1 km/h GPS speed drift and sub-bucket meter ticks).
inline bool isCphSemanticChange(const CphTelemetryState &prev,
                                const CphTelemetryState &curr) {
  if (prev.vietmapConnected   != curr.vietmapConnected)   return true;
  if (prev.overspeed          != curr.overspeed)          return true;
  if (prev.cmuConnected       != curr.cmuConnected)       return true;
  if (prev.cmuDebugEnabled    != curr.cmuDebugEnabled)    return true;
  if (prev.postedSpeedLimit   != curr.postedSpeedLimit)   return true;
  if (prev.stickySign1        != curr.stickySign1)        return true;
  if (prev.stickySign2        != curr.stickySign2)        return true;
  if (prev.upcomingSpeedLimit != curr.upcomingSpeedLimit) return true;
  if (prev.activeSignCode     != curr.activeSignCode)     return true;
  if (prev.upcomingSign2Code  != curr.upcomingSign2Code)  return true;
  if (prev.laneCount          != curr.laneCount)          return true;
  if (curr.laneCount > 0u) {
    const uint8_t n = (curr.laneCount > 8u) ? 8u : curr.laneCount;
    if (memcmp(prev.lanes, curr.lanes, n) != 0) return true;
  }
  if (curr.upcomingSpeedLimit != 0 &&
      quantizeApproachBucket(prev.upcomingSpeedDistM) !=
          quantizeApproachBucket(curr.upcomingSpeedDistM)) {
    return true;
  }
  if (curr.activeSignCode != 0 &&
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
