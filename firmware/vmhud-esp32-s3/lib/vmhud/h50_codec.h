// SPDX-License-Identifier: AGPL-3.0-or-later
// Portable VietMap Live H50 BLE protocol codec (GATT service FFFF / 9ABC write / 1234 notify).
//
// Wire framing (plaintext, zero-padded to a 16-byte multiple, AES-128-CBC with no padding):
//   [0..1]  0xA6 0x6A (header magic)
//   [2..5]  uint32 BE Unix timestamp (seconds)
//   [6..7]  uint16 BE length (TX from app: paddedSize; RX to app: 9 + payloadLen)
//   [8]     uint8 H50ProtocolCmd
//   [9..]   payload bytes
//   [9+N..] 0x0D 0x0A (CRLF trailer)
//   [...]   0x00 padding to multiple of 16 bytes
//
// Zero dynamic allocation; host-testable via injected AES-128-CBC callback.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "arrow_classifier.h"
#include "traffic_sign_classifier.h"

namespace vmhud {

static constexpr uint8_t kH50AesKey[16] = {
    'W', 'a', 'l', 'k', 'i', 'z', '5', '2', '8', '3', '2', 'i', 'L', 'o', 'c', 'k',
};

static constexpr uint8_t kH50AesIv[16] = {
    '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', 'A', 'B', 'C', 'D', 'E', 'F',
};

static constexpr uint8_t kH50Hdr0 = 0xA6;
static constexpr uint8_t kH50Hdr1 = 0x6A;
static constexpr uint8_t kH50Trl0 = 0x0D;
static constexpr uint8_t kH50Trl1 = 0x0A;

static constexpr size_t kH50MaxFrameBytes = 256;

enum H50Cmd : uint8_t {
  kH50CmdNone               = 0x00,
  kH50CmdSyncTime           = 0x01,
  kH50CmdSpeedLimitAndStick = 0x02,
  kH50CmdUpcomingAlert      = 0x03,
  kH50CmdRemainInfo         = 0x04,
  kH50CmdLaneInfo           = 0x05,
  kH50CmdDirectionInfo      = 0x06,
  kH50CmdSendImage          = 0x07,
  kH50CmdLeftType           = 0x08,
  kH50CmdQueryObdVersion    = 0x24,
  kH50CmdUpdateGpsSpeed     = 0x50,
  kH50CmdQuerySerial        = 0xFB,
  kH50CmdQueryVersion       = 0xFC,
};

enum H50UpcomingAlertType : uint8_t {
  kH50AlertNone                 = 0x00,
  kH50AlertTollFee              = 0x01,
  kH50AlertTunnel               = 0x02,
  kH50AlertTollFeeEtc           = 0x03,
  kH50AlertRailway              = 0x04,
  kH50AlertResidentialIn        = 0x05,
  kH50AlertResidentialOut       = 0x06,
  kH50AlertNationalRestArea     = 0x07,
  kH50AlertPenaltyCamera        = 0x08,
  kH50AlertTrafficCamera        = 0x09,
  kH50AlertSpeedLimitCamera     = 0x0A,
  kH50AlertNoPassingIn          = 0x0B,
  kH50AlertNoPassingOut         = 0x0C,
  kH50AlertSpeedLimitCheckpoint = 0x0D,
  kH50AlertStopLane             = 0x0E,
  kH50AlertSpeedLimit           = 0xF0,
};

enum H50StickyAlertType : uint8_t {
  kH50StickyNone          = 0,
  kH50StickyNoPassingIn   = 1,
  kH50StickyNoParkNoStop  = 2,
  kH50StickyNoParking     = 3,
  kH50StickyNoParkingOdd  = 4,
  kH50StickyNoParkingEven = 5,
};

enum H50LaneInfoType : uint8_t {
  kH50LaneNone                  = 0,
  kH50LaneLeft                  = 1,
  kH50LaneLeftRight             = 2,
  kH50LaneLeftUleft             = 3,
  kH50LaneRight                 = 4,
  kH50LaneStraight              = 5,
  kH50LaneStraightLeft          = 6,
  kH50LaneStraightLeftRight     = 7,
  kH50LaneStraightLeftRightUleft= 8,
  kH50LaneStraightLeftUleft     = 9,
  kH50LaneStraightRight         = 10,
  kH50LaneStraightRightUleft    = 11,
  kH50LaneStraightUleft         = 12,
  kH50LaneStraightUright        = 13,
  kH50LaneUleft                 = 14,
};

enum H50ManeuverType : uint8_t {
  kH50ManeuverNone                 = 0,
  kH50ManeuverArrive               = 1,
  kH50ManeuverDepartLeft           = 2,
  kH50ManeuverDepartRight          = 3,
  kH50ManeuverDepartStraight       = 4,
  kH50ManeuverEndOfRoadLeft        = 5,
  kH50ManeuverEndOfRoadRight       = 6,
  kH50ManeuverForkLeft             = 8,
  kH50ManeuverForkRight            = 9,
  kH50ManeuverForkSlightLeft       = 10,
  kH50ManeuverForkSlightRight      = 11,
  kH50ManeuverForkStraight         = 12,
  kH50ManeuverMergeLeft            = 13,
  kH50ManeuverMergeRight           = 14,
  kH50ManeuverMergeSlightLeft      = 15,
  kH50ManeuverMergeSlightRight     = 16,
  kH50ManeuverMergeStraight        = 17,
  kH50ManeuverRoundaboutLeft       = 23,
  kH50ManeuverRoundaboutRight      = 24,
  kH50ManeuverRoundaboutSharpLeft  = 25,
  kH50ManeuverRoundaboutSharpRight = 26,
  kH50ManeuverRoundaboutSlightLeft = 27,
  kH50ManeuverRoundaboutSlightRight= 28,
  kH50ManeuverRoundaboutStraight   = 29,
  kH50ManeuverRoundaboutUturn      = 30,
  kH50ManeuverTurnLeft             = 31,
  kH50ManeuverTurnRight            = 32,
  kH50ManeuverTurnSharpLeft        = 33,
  kH50ManeuverTurnSharpRight       = 34,
  kH50ManeuverTurnSlightLeft       = 35,
  kH50ManeuverTurnSlightRight      = 36,
  kH50ManeuverTurnStraight         = 37,
  kH50ManeuverUturn                = 39,
  kH50ManeuverRoadIconLeft         = 40,
  kH50ManeuverRoadIconRight        = 41,
};

// Injected AES-128-CBC helper (encrypt=true -> encrypt, encrypt=false -> decrypt).
// len is always a positive multiple of 16; in and out may alias.
using H50AesCbcFn = bool (*)(bool encrypt,
                             const uint8_t key[16],
                             const uint8_t iv[16],
                             const uint8_t *in,
                             uint8_t *out,
                             size_t len);

struct H50Frame {
  uint8_t        command     = 0;
  uint32_t       timestamp   = 0;
  uint16_t       wireLength  = 0;
  const uint8_t *payload     = nullptr;
  size_t         payloadSize = 0;
};

struct H50SpeedLimitState {
  uint8_t        currentSpeedLimit = 0;  // km/h, 0 = none
  uint8_t        stickyAlert1      = kH50StickyNone;
  uint8_t        stickyAlert2      = kH50StickyNone;
  const uint8_t *roadName          = nullptr;
  size_t         roadNameLen       = 0;
};

struct H50UpcomingSlot {
  uint8_t  type       = kH50AlertNone;
  uint32_t distanceM  = 0;
  uint8_t  speedLimit = 0;  // Non-zero when type == kH50AlertSpeedLimit (0xF0)
};

struct H50UpcomingAlerts {
  H50UpcomingSlot slot[2];
  uint8_t         upcomingSpeedLimit = 0;  // Extracted from any 0xF0 slot
  uint16_t        upcomingSpeedDistM = 0;
  uint8_t         signCode           = kSignNone;  // Closest non-speed sign
  uint16_t        signDistM          = 0;
  uint8_t         sign2Code          = kSignNone;  // Second non-speed sign
  uint16_t        sign2DistM         = 0;
};

struct H50DirectionInfo {
  uint8_t        maneuver    = kH50ManeuverNone;
  uint8_t        mazdaIcon   = kMazdaIconNone;
  uint32_t       distanceM   = 0;
  const uint8_t *roadName    = nullptr;
  size_t         roadNameLen = 0;
};

struct H50LaneInfo {
  bool    active      = false;
  uint8_t count       = 0;   // 0..8 extracted non-empty lanes (left -> right)
  uint8_t rawLanes[8] = {};  // H50LaneInfoType (0..14)
  uint8_t oemLanes[8] = {};  // Mazda OemLaneCode (0..70), 0 = empty/hidden
};

inline uint16_t h50Be16(const uint8_t *p) {
  return (static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]);
}

inline uint32_t h50Be24(const uint8_t *p) {
  return (static_cast<uint32_t>(p[0]) << 16) |
         (static_cast<uint32_t>(p[1]) << 8) |
         static_cast<uint32_t>(p[2]);
}

inline uint32_t h50Be32(const uint8_t *p) {
  return (static_cast<uint32_t>(p[0]) << 24) |
         (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) |
         static_cast<uint32_t>(p[3]);
}

inline uint8_t h50UpcomingAlertToSignCode(uint8_t alertType) {
  switch (alertType) {
    case kH50AlertTollFee:
    case kH50AlertTollFeeEtc:
      return kSignTollStation;
    case kH50AlertTunnel:
      return kSignTunnel;
    case kH50AlertRailway:
      return kSignRailway;
    case kH50AlertResidentialIn:
      return kSignResidentialStart;
    case kH50AlertResidentialOut:
      return kSignResidentialEnd;
    case kH50AlertNationalRestArea:
      return kSignRestArea;
    case kH50AlertPenaltyCamera:
      return kSignPenaltyCamera;
    case kH50AlertTrafficCamera:
      return kSignTrafficCamera;
    case kH50AlertSpeedLimitCamera:
      return kSignSpeedCamera;
    case kH50AlertNoPassingIn:
      return kSignNoPassingStart;
    case kH50AlertNoPassingOut:
      return kSignNoPassingEnd;
    case kH50AlertSpeedLimitCheckpoint:
      return kSignSpeedCheckpoint;
    case kH50AlertStopLane:
      return kSignStopLane;
    case kH50AlertSpeedLimit:
    default:
      return kSignNone;
  }
}

inline uint8_t h50StickyAlertToSignCode(uint8_t stickyType) {
  switch (stickyType) {
    case kH50StickyNoPassingIn:
      return kSignNoPassingStart;
    case kH50StickyNoParkNoStop:
      return kSignNoParkNoStop;
    case kH50StickyNoParking:
      return kSignNoParking;
    case kH50StickyNoParkingOdd:
      return kSignNoParkingOdd;
    case kH50StickyNoParkingEven:
      return kSignNoParkingEven;
    default:
      return kSignNone;
  }
}

inline uint8_t h50ManeuverToMazdaIcon(uint8_t maneuver) {
  switch (maneuver) {
    case kH50ManeuverNone:
      return kMazdaIconNone;
    case kH50ManeuverArrive:
      return 8;   // HUD_DESTINATION
    case kH50ManeuverDepartLeft:
    case kH50ManeuverEndOfRoadLeft:
    case kH50ManeuverTurnLeft:
    case kH50ManeuverRoadIconLeft:
      return 2;   // HUD_LEFT
    case kH50ManeuverDepartRight:
    case kH50ManeuverEndOfRoadRight:
    case kH50ManeuverTurnRight:
    case kH50ManeuverRoadIconRight:
      return 3;   // HUD_RIGHT
    case kH50ManeuverDepartStraight:
    case kH50ManeuverForkStraight:
    case kH50ManeuverMergeStraight:
    case kH50ManeuverTurnStraight:
      return 1;   // HUD_STRAIGHT
    case kH50ManeuverForkLeft:
      return 15;  // HUD_FORK_LEFT
    case kH50ManeuverForkRight:
      return 14;  // HUD_FORK_RIGHT
    case kH50ManeuverForkSlightLeft:
    case kH50ManeuverTurnSlightLeft:
      return 4;   // HUD_SLIGHT_LEFT
    case kH50ManeuverForkSlightRight:
    case kH50ManeuverTurnSlightRight:
      return 5;   // HUD_SLIGHT_RIGHT
    case kH50ManeuverMergeLeft:
    case kH50ManeuverMergeSlightLeft:
      return 16;  // HUD_MERGE_LEFT
    case kH50ManeuverMergeRight:
    case kH50ManeuverMergeSlightRight:
      return 17;  // HUD_MERGE_RIGHT
    case kH50ManeuverTurnSharpLeft:
      return 11;  // HUD_SHARP_LEFT
    case kH50ManeuverTurnSharpRight:
      return 9;   // HUD_SHARP_RIGHT
    case kH50ManeuverUturn:
      return 13;  // HUD_U_TURN_LEFT
    // Mazda HUD native right-hand-traffic roundabout bank (37..48, live-verified on CMU150):
    // 37=U-turn(6h), 39=SharpRight, 40=Right(3h), 42=SlightRight,
    // 43=Straight(12h), 45=SlightLeft, 46=Left(9h), 48=SharpLeft.
    case kH50ManeuverRoundaboutUturn:
      return 37;
    case kH50ManeuverRoundaboutSharpRight:
      return 39;
    case kH50ManeuverRoundaboutRight:
      return 40;
    case kH50ManeuverRoundaboutSlightRight:
      return 42;
    case kH50ManeuverRoundaboutStraight:
      return 43;
    case kH50ManeuverRoundaboutSlightLeft:
      return 45;
    case kH50ManeuverRoundaboutLeft:
      return 46;
    case kH50ManeuverRoundaboutSharpLeft:
      return 48;
    default:
      return kMazdaIconStraight;
  }
}

// Build an unencrypted, 16-byte-aligned H50 frame.
// When rxEndIdxMode is true (ESP32 -> VietMap Live replies on 1234), bytes [6..7] hold
// (9 + payloadLen) so VietMap Live's sublist(9, endIdx) extracts the exact payload string.
// When false (app -> HUD format), bytes [6..7] hold paddedSize.
inline size_t h50BuildPlainFrame(uint8_t cmd,
                                 const uint8_t *payload,
                                 size_t payloadLen,
                                 uint32_t timestamp,
                                 uint8_t *out,
                                 size_t outCap,
                                 bool rxEndIdxMode = true) {
  if (!out) return 0;
  const size_t minSize = payloadLen + 11u;  // 9B header + payload + 2B CRLF
  const size_t paddedSize = ((minSize + 15u) / 16u) * 16u;
  if (paddedSize > outCap || paddedSize > 0xFFFFu) return 0;

  memset(out, 0, paddedSize);
  out[0] = kH50Hdr0;
  out[1] = kH50Hdr1;
  out[2] = static_cast<uint8_t>((timestamp >> 24) & 0xFFu);
  out[3] = static_cast<uint8_t>((timestamp >> 16) & 0xFFu);
  out[4] = static_cast<uint8_t>((timestamp >> 8) & 0xFFu);
  out[5] = static_cast<uint8_t>(timestamp & 0xFFu);
  const uint16_t wireLen = rxEndIdxMode ? static_cast<uint16_t>(9u + payloadLen)
                                        : static_cast<uint16_t>(paddedSize);
  out[6] = static_cast<uint8_t>((wireLen >> 8) & 0xFFu);
  out[7] = static_cast<uint8_t>(wireLen & 0xFFu);
  out[8] = cmd;
  if (payload && payloadLen > 0) {
    memcpy(out + 9, payload, payloadLen);
  }
  out[9u + payloadLen] = kH50Trl0;
  out[10u + payloadLen] = kH50Trl1;
  return paddedSize;
}

inline size_t h50BuildEncryptedFrame(uint8_t cmd,
                                     const uint8_t *payload,
                                     size_t payloadLen,
                                     uint32_t timestamp,
                                     uint8_t *out,
                                     size_t outCap,
                                     H50AesCbcFn aes,
                                     bool rxEndIdxMode = true) {
  if (!aes) return 0;
  const size_t n = h50BuildPlainFrame(cmd, payload, payloadLen, timestamp, out, outCap, rxEndIdxMode);
  if (n == 0) return 0;
  if (!aes(true, kH50AesKey, kH50AesIv, out, out, n)) return 0;
  return n;
}

inline bool h50ParsePlainFrame(const uint8_t *plain, size_t plainLen, H50Frame &out) {
  if (!plain || plainLen < 16u || plain[0] != kH50Hdr0 || plain[1] != kH50Hdr1) {
    return false;
  }
  const uint32_t ts = h50Be32(plain + 2);
  const uint16_t wireLen = h50Be16(plain + 6);
  const uint8_t cmd = plain[8];

  // Locate the 0x0D 0x0A trailer searching backwards from the effective end of the frame.
  const size_t scanEnd = (wireLen >= 11u && wireLen <= plainLen) ? static_cast<size_t>(wireLen) : plainLen;
  size_t trailerPos = scanEnd;
  for (size_t i = scanEnd; i >= 11u; --i) {
    if (plain[i - 2u] == kH50Trl0 && plain[i - 1u] == kH50Trl1) {
      trailerPos = i - 2u;
      break;
    }
  }
  if (trailerPos == scanEnd || trailerPos < 9u) {
    // Fallback: if wireLen points directly to payload end (rxEndIdxMode), accept if CRLF follows.
    if (wireLen >= 9u && static_cast<size_t>(wireLen) + 2u <= plainLen &&
        plain[wireLen] == kH50Trl0 && plain[wireLen + 1u] == kH50Trl1) {
      trailerPos = wireLen;
    } else {
      return false;
    }
  }

  out.command = cmd;
  out.timestamp = ts;
  out.wireLength = wireLen;
  out.payload = plain + 9u;
  out.payloadSize = trailerPos - 9u;
  return true;
}

inline bool h50DecryptAndParse(const uint8_t *cipher,
                               size_t cipherLen,
                               H50AesCbcFn aes,
                               uint8_t *plainScratch,
                               size_t scratchCap,
                               H50Frame &out) {
  if (!cipher || !aes || !plainScratch) return false;
  if (cipherLen < 16u || (cipherLen % 16u) != 0 || cipherLen > scratchCap) return false;
  if (!aes(false, kH50AesKey, kH50AesIv, cipher, plainScratch, cipherLen)) return false;
  return h50ParsePlainFrame(plainScratch, cipherLen, out);
}

inline bool h50ParseSpeedLimitAndStick(const H50Frame &f, H50SpeedLimitState &out) {
  out = H50SpeedLimitState{};
  if (f.command != kH50CmdSpeedLimitAndStick || !f.payload || f.payloadSize < 3u) return false;
  out.currentSpeedLimit = f.payload[0];
  out.stickyAlert1 = f.payload[1];
  out.stickyAlert2 = f.payload[2];
  if (f.payloadSize >= 5u) {
    const size_t roadLen = f.payload[4];
    if (5u + roadLen <= f.payloadSize) {
      out.roadName = f.payload + 5u;
      out.roadNameLen = roadLen;
    }
  }
  return true;
}

inline bool h50ParseUpcomingAlert(const H50Frame &f, H50UpcomingAlerts &out) {
  out = H50UpcomingAlerts{};
  if (f.command != kH50CmdUpcomingAlert || !f.payload || f.payloadSize < 5u) return false;

  const size_t numSlots = (f.payloadSize >= 10u) ? 2u : 1u;
  uint8_t signs[2] = {kSignNone, kSignNone};
  uint32_t signDists[2] = {0, 0};
  size_t signCount = 0;

  for (size_t s = 0; s < numSlots; ++s) {
    const uint8_t *p = f.payload + s * 5u;
    const uint8_t type = p[0];
    const uint32_t dist = h50Be24(p + 1);
    const uint8_t spd = p[4];
    out.slot[s].type = type;
    out.slot[s].distanceM = dist;
    out.slot[s].speedLimit = spd;

    if (type == kH50AlertSpeedLimit && spd >= 5u && spd <= 200u) {
      if (out.upcomingSpeedLimit == 0 || dist < out.upcomingSpeedDistM) {
        out.upcomingSpeedLimit = spd;
        out.upcomingSpeedDistM = (dist > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(dist);
      }
    } else {
      const uint8_t sc = h50UpcomingAlertToSignCode(type);
      if (sc != kSignNone) {
        // Deduplicate identical sign codes, keeping the closer distance.
        bool merged = false;
        for (size_t k = 0; k < signCount; ++k) {
          if (signs[k] == sc) {
            if (dist < signDists[k]) signDists[k] = dist;
            merged = true;
            break;
          }
        }
        if (!merged && signCount < 2u) {
          signs[signCount] = sc;
          signDists[signCount] = dist;
          ++signCount;
        }
      }
    }
  }

  if (signCount == 2u && signDists[1] < signDists[0]) {
    const uint8_t tmpC = signs[0];
    const uint32_t tmpD = signDists[0];
    signs[0] = signs[1];
    signDists[0] = signDists[1];
    signs[1] = tmpC;
    signDists[1] = tmpD;
  }

  if (signCount >= 1u) {
    out.signCode = signs[0];
    out.signDistM = (signDists[0] > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(signDists[0]);
  }
  if (signCount >= 2u) {
    out.sign2Code = signs[1];
    out.sign2DistM = (signDists[1] > 0xFFFFu) ? 0xFFFFu : static_cast<uint16_t>(signDists[1]);
  }
  return true;
}

inline bool h50ParseDirectionInfo(const H50Frame &f, H50DirectionInfo &out) {
  out = H50DirectionInfo{};
  if (f.command != kH50CmdDirectionInfo || !f.payload || f.payloadSize < 4u) return false;
  out.maneuver = f.payload[0];
  out.mazdaIcon = h50ManeuverToMazdaIcon(out.maneuver);
  out.distanceM = h50Be24(f.payload + 1);
  if (f.payloadSize >= 6u) {
    const size_t roadLen = f.payload[5];
    if (6u + roadLen <= f.payloadSize) {
      out.roadName = f.payload + 6u;
      out.roadNameLen = roadLen;
    }
  }
  return true;
}

inline uint8_t h50MazdaIconToLaneDir(uint8_t mazdaIcon) {
  // Direction bitmask: 0x01=straight, 0x02=left, 0x04=right, 0x08=uleft.
  switch (mazdaIcon) {
    case 1:  // HUD_STRAIGHT
    case 43: // roundabout straight
      return 0x01u;
    case 2:  // HUD_LEFT
    case 4:  // HUD_SLIGHT_LEFT
    case 11: // HUD_SHARP_LEFT
    case 15: // HUD_FORK_LEFT
    case 16: // HUD_MERGE_LEFT
    case 45: // roundabout slight left
    case 46: // roundabout left
    case 48: // roundabout sharp left
      return 0x02u;
    case 3:  // HUD_RIGHT
    case 5:  // HUD_SLIGHT_RIGHT
    case 7:  // HUD_OFF_RAMP_RIGHT
    case 9:  // HUD_SHARP_RIGHT
    case 14: // HUD_FORK_RIGHT
    case 17: // HUD_MERGE_RIGHT
    case 39: // roundabout sharp right
    case 40: // roundabout right
    case 42: // roundabout slight right
      return 0x04u;
    case 13: // HUD_U_TURN_LEFT
    case 37: // roundabout u-turn
      return 0x08u;
    default:
      return 0x00u;
  }
}

inline uint8_t h50LaneTypeDirs(uint8_t laneType) {
  // Direction bitmask: 0x01=straight, 0x02=left, 0x04=right, 0x08=uleft.
  switch (laneType) {
    case kH50LaneLeft:                   return 0x02u;
    case kH50LaneLeftRight:              return 0x02u | 0x04u;
    case kH50LaneLeftUleft:              return 0x02u | 0x08u;
    case kH50LaneRight:                  return 0x04u;
    case kH50LaneStraight:               return 0x01u;
    case kH50LaneStraightLeft:           return 0x01u | 0x02u;
    case kH50LaneStraightLeftRight:      return 0x01u | 0x02u | 0x04u;
    case kH50LaneStraightLeftRightUleft: return 0x01u | 0x02u | 0x04u | 0x08u;
    case kH50LaneStraightLeftUleft:      return 0x01u | 0x02u | 0x08u;
    case kH50LaneStraightRight:          return 0x01u | 0x04u;
    case kH50LaneStraightRightUleft:     return 0x01u | 0x04u | 0x08u;
    case kH50LaneStraightUleft:          return 0x01u | 0x08u;
    case kH50LaneStraightUright:         return 0x01u | 0x04u;
    case kH50LaneUleft:                  return 0x08u;
    default:                             return 0x00u;
  }
}

inline void h50RecomputeOemLanes(H50LaneInfo &lane, uint8_t currentMazdaIcon) {
  memset(lane.oemLanes, 0, sizeof(lane.oemLanes));
  if (!lane.active || lane.count == 0u) return;

  const uint8_t n = (lane.count > 8u) ? 8u : lane.count;
  const uint8_t target = h50MazdaIconToLaneDir(currentMazdaIcon);
  bool anyMatch = false;
  if (target != 0u) {
    for (uint8_t i = 0; i < n; ++i) {
      if ((h50LaneTypeDirs(lane.rawLanes[i]) & target) != 0u) {
        anyMatch = true;
        break;
      }
    }
  }

  for (uint8_t i = 0; i < n; ++i) {
    const uint8_t t = lane.rawLanes[i];
    if (t == kH50LaneNone || t > kH50LaneUleft) {
      lane.oemLanes[i] = 0u;
      continue;
    }
    const bool rec = !anyMatch || ((h50LaneTypeDirs(t) & target) != 0u);
    if (rec) {
      // Use Mazda OEM detail codes (23..48) for combo lanes so basic Table A
      // clusters render distinct combo arrows instead of collapsing 8..19 to 1.
      switch (t) {
        case kH50LaneLeft:
          lane.oemLanes[i] = 6u;
          break;
        case kH50LaneRight:
          lane.oemLanes[i] = 3u;
          break;
        case kH50LaneStraight:
          lane.oemLanes[i] = 1u;
          break;
        case kH50LaneUleft:
          lane.oemLanes[i] = 7u;
          break;
        case kH50LaneLeftUleft:
          lane.oemLanes[i] = (target == 0x02u) ? 39u : (target == 0x08u ? 40u : 39u);
          break;
        case kH50LaneLeftRight:
          lane.oemLanes[i] = (target == 0x04u) ? 48u : 47u;
          break;
        case kH50LaneStraightLeft:
        case kH50LaneStraightLeftUleft:
        case kH50LaneStraightUleft:
          lane.oemLanes[i] = (target == 0x02u || target == 0x08u) ? 33u : 32u;
          break;
        case kH50LaneStraightRight:
        case kH50LaneStraightUright:
          lane.oemLanes[i] = (target == 0x04u) ? 31u : 30u;
          break;
        case kH50LaneStraightLeftRight:
        case kH50LaneStraightLeftRightUleft:
        case kH50LaneStraightRightUleft:
          lane.oemLanes[i] = (target == 0x02u || target == 0x08u) ? 35u
                             : (target == 0x04u)                  ? 36u
                                                                  : 34u;
          break;
        default:
          lane.oemLanes[i] = 0u;
          break;
      }
    } else {
      switch (t) {
        case kH50LaneLeft:
          lane.oemLanes[i] = 54u;
          break;
        case kH50LaneRight:
          lane.oemLanes[i] = 51u;
          break;
        case kH50LaneStraight:
          lane.oemLanes[i] = 49u;
          break;
        case kH50LaneUleft:
          lane.oemLanes[i] = 55u;
          break;
        case kH50LaneLeftUleft:
          lane.oemLanes[i] = 63u;
          break;
        case kH50LaneLeftRight:
          lane.oemLanes[i] = 67u;
          break;
        case kH50LaneStraightLeft:
        case kH50LaneStraightLeftUleft:
        case kH50LaneStraightUleft:
          lane.oemLanes[i] = 60u;
          break;
        case kH50LaneStraightRight:
        case kH50LaneStraightUright:
          lane.oemLanes[i] = 59u;
          break;
        case kH50LaneStraightLeftRight:
        case kH50LaneStraightLeftRightUleft:
        case kH50LaneStraightRightUleft:
          lane.oemLanes[i] = 61u;
          break;
        default:
          lane.oemLanes[i] = 0u;
          break;
      }
    }
  }
}

inline bool h50ParseLaneInfo(const H50Frame &f,
                             H50LaneInfo &out,
                             uint8_t currentMazdaIcon = 0u) {
  out = H50LaneInfo{};
  if (f.command != kH50CmdLaneInfo || !f.payload || f.payloadSize < 2u) return false;
  if (f.payload[0] == 0u) {
    return true;  // active=false, count=0
  }

  size_t slotCount = f.payload[1];
  const size_t avail = f.payloadSize - 2u;
  if (slotCount > avail) slotCount = avail;
  if (slotCount == 0u) {
    return true;
  }

  const uint8_t *slots = f.payload + 2u;
  size_t first = slotCount;
  size_t last = 0u;
  for (size_t i = 0; i < slotCount; ++i) {
    const uint8_t v = slots[i];
    if (v != kH50LaneNone && v <= kH50LaneUleft) {
      if (first == slotCount) first = i;
      last = i;
    }
  }
  if (first == slotCount) {
    return true;  // all zero / invalid -> inactive
  }

  size_t span = (last - first) + 1u;
  if (span > 8u) {
    first += (span - 8u) / 2u;
    span = 8u;
  }
  for (size_t i = 0; i < span; ++i) {
    const uint8_t v = slots[first + i];
    out.rawLanes[i] = (v <= kH50LaneUleft) ? v : 0u;
  }
  out.count = static_cast<uint8_t>(span);
  out.active = true;
  h50RecomputeOemLanes(out, currentMazdaIcon);
  return true;
}

inline bool h50ParseGpsSpeed(const H50Frame &f, uint8_t &outSpeedKmh) {
  if (f.command != kH50CmdUpdateGpsSpeed || !f.payload || f.payloadSize < 1u) return false;
  outSpeedKmh = f.payload[0];
  return true;
}

// Reassembles H50 AES-128-CBC frames written to GATT 9ABC (supports both single-packet
// writes with MTU >= frameLen and multi-chunk BLE writes).
template <size_t Cap = kH50MaxFrameBytes>
struct H50Receiver {
  uint8_t buf[Cap];
  size_t  len = 0;

  void reset() { len = 0; }

  template <typename OnFrameFn>
  void feed(const uint8_t *data, size_t n, H50AesCbcFn aes, OnFrameFn onFrame) {
    if (!data || n == 0 || !aes) return;

    // Fast path: single self-contained encrypted H50 frame in one BLE write.
    // If multiple 16-byte-aligned frames are concatenated in one write, fall through
    // to the stream reassembly loop so subsequent frames are not dropped.
    if (len == 0 && n >= 16u && (n % 16u) == 0 && n <= Cap) {
      uint8_t plain[Cap];
      H50Frame frame;
      if (h50DecryptAndParse(data, n, aes, plain, sizeof(plain), frame) &&
          (frame.wireLength == n || (frame.wireLength < n && (frame.wireLength % 16u) != 0))) {
        onFrame(frame);
        return;
      }
    }

    // Fragmented write accumulation.
    if (len + n > Cap) {
      len = 0;
      if (n > Cap) return;
    }
    memcpy(buf + len, data, n);
    len += n;

    // Once we have at least 16 bytes, decrypt block 0 to read the expected padded frame length.
    while (len >= 16u) {
      uint8_t blk0[16];
      if (!aes(false, kH50AesKey, kH50AesIv, buf, blk0, 16u)) {
        len = 0;
        return;
      }
      if (blk0[0] != kH50Hdr0 || blk0[1] != kH50Hdr1) {
        // Out of sync; discard buffer.
        len = 0;
        return;
      }
      const size_t expectedLen = h50Be16(blk0 + 6);
      if (expectedLen < 16u || (expectedLen % 16u) != 0 || expectedLen > Cap) {
        len = 0;
        return;
      }
      if (len < expectedLen) {
        return;  // Wait for remaining BLE chunks.
      }
      uint8_t plain[Cap];
      H50Frame frame;
      if (h50DecryptAndParse(buf, expectedLen, aes, plain, sizeof(plain), frame)) {
        onFrame(frame);
      }
      const size_t rem = len - expectedLen;
      if (rem > 0) {
        memmove(buf, buf + expectedLen, rem);
      }
      len = rem;
    }
  }
};

struct H50PendingReply {
  uint8_t  cmd       = 0;
  uint32_t timestamp = 0;
  uint8_t  attempts  = 0;
  uint32_t nextTryMs = 0;
};

template <size_t Cap = 8>
class H50ReplyQueue {
 public:
  void reset() {
    head_ = 0;
    tail_ = 0;
    count_ = 0;
  }

  bool empty() const { return count_ == 0; }
  size_t size() const { return count_; }

  bool push(uint8_t cmd, uint32_t timestamp, uint32_t nowMs = 0) {
    if (count_ >= Cap) return false;
    H50PendingReply &slot = items_[tail_];
    slot.cmd = cmd;
    slot.timestamp = timestamp;
    slot.attempts = 0u;
    slot.nextTryMs = nowMs;
    tail_ = (tail_ + 1u) % Cap;
    ++count_;
    return true;
  }

  const H50PendingReply *front() const {
    return (count_ == 0) ? nullptr : &items_[head_];
  }

  bool isFrontReady(uint32_t nowMs) const {
    const H50PendingReply *f = front();
    return f != nullptr && static_cast<int32_t>(nowMs - f->nextTryMs) >= 0;
  }

  void pop() {
    if (count_ == 0) return;
    head_ = (head_ + 1u) % Cap;
    --count_;
  }

  bool recordFrontFailure(uint32_t nowMs, uint32_t retryDelayMs, uint8_t maxAttempts) {
    if (count_ == 0) return false;
    H50PendingReply &f = items_[head_];
    if (++f.attempts >= maxAttempts) {
      pop();
      return false;
    }
    f.nextTryMs = nowMs + retryDelayMs;
    return true;
  }

 private:
  H50PendingReply items_[Cap];
  size_t          head_  = 0;
  size_t          tail_  = 0;
  size_t          count_ = 0;
};

}  // namespace vmhud
