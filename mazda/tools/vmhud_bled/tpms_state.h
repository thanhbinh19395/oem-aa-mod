// SPDX-License-Identifier: AGPL-3.0-or-later
// TPMS snapshot structs shared by esp32_serial_bridge.h, vmhud_engine.h, and osd_ws_server.h.
#pragma once

#include <stdint.h>
#include <string.h>

namespace vmhud_ble {

struct TpmsWheelState {
  int16_t  bar100 = -1;    // Bar * 100 (230 = 2.30 Bar), -1 = unreported
  int16_t  tempC  = -128;  // Celsius, -128 = unreported
  uint8_t  alarm  = 0;     // 4 = sensor fault
  uint16_t ageS   = 0;     // seconds since last reading (0..9999)
};

inline bool operator==(const TpmsWheelState &a, const TpmsWheelState &b) {
  return a.bar100 == b.bar100 && a.tempC == b.tempC &&
         a.alarm == b.alarm && (a.ageS > 90u) == (b.ageS > 90u);
}

struct TpmsScanItem {
  char     mac[18]  = {};
  uint8_t  addrType = 0;
  int8_t   rssi     = -127;
  char     name[32] = {};
  uint64_t seenMs   = 0;
};

inline bool operator==(const TpmsScanItem &a, const TpmsScanItem &b) {
  return a.addrType == b.addrType && a.rssi == b.rssi &&
         strcmp(a.mac, b.mac) == 0 && strcmp(a.name, b.name) == 0;
}

struct TpmsSnapshot {
  static constexpr size_t kMaxScanItems = 6u;

  bool           esp32Connected = false;
  bool           tpmsConnected  = false;
  bool           scanning       = false;
  char           devName[32]    = {};
  char           devMac[18]     = {};
  TpmsWheelState wheels[4]{};
  uint8_t        scanCount      = 0;
  TpmsScanItem   scanList[kMaxScanItems]{};
  uint32_t       swapSeq        = 0;
  uint8_t        lastSwapW1     = 0;
  uint8_t        lastSwapW2     = 0;
};

inline bool operator==(const TpmsSnapshot &a, const TpmsSnapshot &b) {
  if (a.esp32Connected != b.esp32Connected ||
      a.tpmsConnected  != b.tpmsConnected  ||
      a.scanning       != b.scanning       ||
      a.scanCount      != b.scanCount      ||
      a.swapSeq        != b.swapSeq        ||
      a.lastSwapW1     != b.lastSwapW1     ||
      a.lastSwapW2     != b.lastSwapW2) {
    return false;
  }
  if (strcmp(a.devName, b.devName) != 0 || strcmp(a.devMac, b.devMac) != 0) {
    return false;
  }
  for (int i = 0; i < 4; ++i) {
    if (!(a.wheels[i] == b.wheels[i])) return false;
  }
  const uint8_t n = (a.scanCount > TpmsSnapshot::kMaxScanItems)
                        ? static_cast<uint8_t>(TpmsSnapshot::kMaxScanItems)
                        : a.scanCount;
  for (uint8_t i = 0; i < n; ++i) {
    if (!(a.scanList[i] == b.scanList[i])) return false;
  }
  return true;
}

inline bool operator!=(const TpmsSnapshot &a, const TpmsSnapshot &b) {
  return !(a == b);
}

}  // namespace vmhud_ble
