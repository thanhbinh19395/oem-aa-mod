// SPDX-License-Identifier: AGPL-3.0-or-later
// Core VietMap H50 + CarPlay Helper + Mazda HUD state engine for vmhud_bled.
// Hardware-independent so host unit tests can exercise the entire BLE/HUD pipeline.
#pragma once

#include <fcntl.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <vector>

#include "aes128.h"
#include "ble_gatt_server.h"
#include "cph_telemetry.h"
#include "h50_codec.h"
#include "mini_deflate.h"
#include "tpms_state.h"

namespace vmhud_ble {

static inline bool isCameraSignCode(uint8_t code) {
  return code >= 0x20u && code <= 0x23u;
}

struct OsdSnapshot {
  bool     vietmapConnected   = false;
  bool     overspeed          = false;
  bool     navActive          = false;
  bool     laneActive         = false;
  uint8_t  postedSpeedLimit   = 0;
  int16_t  displaySpeedKmh    = -1;
  uint8_t  stickySign1        = 0;
  uint8_t  stickySign2        = 0;
  uint8_t  upcomingSpeedLimit = 0;
  uint16_t upcomingSpeedDistM = 0;
  uint8_t  upcomingSign1      = 0;
  uint16_t upcomingSign1DistM = 0;
  uint8_t  upcomingSign2      = 0;
  uint16_t upcomingSign2DistM = 0;
  uint8_t  navIcon            = 0;
  uint32_t navDistM           = 0;
  uint8_t      laneCount          = 0;
  uint8_t      lanes[8]           = {};
  TpmsSnapshot tpms{};
};

inline bool operator==(const OsdSnapshot &a, const OsdSnapshot &b) {
  if (a.vietmapConnected   != b.vietmapConnected   ||
      a.overspeed          != b.overspeed          ||
      a.navActive          != b.navActive          ||
      a.laneActive         != b.laneActive         ||
      a.postedSpeedLimit   != b.postedSpeedLimit   ||
      a.displaySpeedKmh    != b.displaySpeedKmh    ||
      a.stickySign1        != b.stickySign1        ||
      a.stickySign2        != b.stickySign2        ||
      a.upcomingSpeedLimit != b.upcomingSpeedLimit ||
      a.upcomingSpeedDistM != b.upcomingSpeedDistM ||
      a.upcomingSign1      != b.upcomingSign1      ||
      a.upcomingSign1DistM != b.upcomingSign1DistM ||
      a.upcomingSign2      != b.upcomingSign2      ||
      a.upcomingSign2DistM != b.upcomingSign2DistM ||
      a.navIcon            != b.navIcon            ||
      a.navDistM           != b.navDistM           ||
      a.laneCount          != b.laneCount) {
    return false;
  }
  const uint8_t n = (a.laneCount > 8u) ? 8u : a.laneCount;
  if (n != 0u && memcmp(a.lanes, b.lanes, n) != 0) return false;
  return a.tpms == b.tpms;
}

inline bool operator!=(const OsdSnapshot &a, const OsdSnapshot &b) {
  return !(a == b);
}

struct EngineCallbacks {
  void *ctx = nullptr;
  void (*writeSplim)(void *ctx, int limit) = nullptr;
  void (*clearSplim)(void *ctx) = nullptr;
  void (*writeOver)(void *ctx) = nullptr;
  void (*clearOver)(void *ctx) = nullptr;
  void (*writeNextSplim)(void *ctx, uint32_t id, int limit, uint32_t distM) = nullptr;
  void (*clearNextSplim)(void *ctx) = nullptr;
  void (*writeNav)(void *ctx, int icon, uint32_t distM, const char *road) = nullptr;
  void (*clearNav)(void *ctx) = nullptr;
  void (*writeLane)(void *ctx, const uint8_t lanes[8]) = nullptr;
  void (*clearLane)(void *ctx) = nullptr;
  void (*wakeHud)(void *ctx, char code) = nullptr;
  void (*setDebugMode)(void *ctx, int enabled) = nullptr;
  void (*setOverTol)(void *ctx, uint8_t tolKmh) = nullptr;
  void (*disconnectAcl)(void *ctx) = nullptr;
  void (*startWakeBeacon)(void *ctx, uint32_t seed) = nullptr;
  void (*stopWakeBeacon)(void *ctx) = nullptr;
  void (*onLog)(void *ctx, int isError, const char *msg) = nullptr;
};

class VmhudEngine {
 public:
  static constexpr uint64_t kVmUnsubGraceMs        = 1500ull;
  static constexpr uint64_t kVmOrphanAclGraceMs    = 12000ull;
  static constexpr uint64_t kH50ReplyRetryMs       = 40ull;
  static constexpr uint8_t  kH50ReplyMaxAttempts   = 10u;
  static constexpr uint64_t kH50SubReadyFallbackMs = 2000ull;
  static constexpr uint64_t kH50WriteReplyGraceMs  = 150ull;
  static constexpr uint64_t kWakePostReadyDelayMs  = 500ull;
  static constexpr uint64_t kSpeedStaleMs          = 5000ull;
  static constexpr uint64_t kNextClearDebounceMs   = 3000ull;
  static constexpr uint64_t kNextReemitMs          = 1000ull;
  static constexpr uint64_t kSplimRefreshMs        = 3000ull;
  static constexpr uint64_t kNavRefreshMs          = 2000ull;
  static constexpr uint64_t kLogAckTimeoutMs       = 5000ull;
  static constexpr size_t   kMaxRoadBytes          = 192u;
  static constexpr size_t   kMaxLogSlotBytes       = 64u * 1024u;
  static constexpr size_t   kMaxBridgeLogBytes     = 256u * 1024u;

  VmhudEngine(BleGattServer &gatt,
              const char *bridgeLogPath = "/tmp/carplay_bridge.log",
              const char *bledLogPath = "/tmp/vmhud_bled.log",
              const char *daemonLogPath = nullptr,
              const char *shimJsonPath = nullptr,
              const char *muxLogPath = nullptr,
              const char *bootLogPath = nullptr)
      : gatt_(gatt),
        bridgeLogPath_(bridgeLogPath),
        bledLogPath_(bledLogPath),
        daemonLogPath_(daemonLogPath),
        shimJsonPath_(shimJsonPath),
        muxLogPath_(muxLogPath),
        bootLogPath_(bootLogPath) {
    memset(lastEmitNavRoad_, 0, sizeof(lastEmitNavRoad_));
    memset(navRoad_, 0, sizeof(navRoad_));
    memset(lastCphWire_, 0, sizeof(lastCphWire_));
    refreshCphCharacteristic(0);
  }

  void setCallbacks(const EngineCallbacks &cb) { cb_ = cb; }
  void setDebugEnabled(bool en) {
    debugEnabled_ = en;
    cphForceNotify_ = true;
  }
  bool debugEnabled() const { return debugEnabled_; }
  void setLiveActivityEnabled(bool en) {
    if (liveActivityEnabled_ == en) return;
    liveActivityEnabled_ = en;
    refreshCphCharacteristic(0);
    if (!en) {
      if (wakeBeaconRequested_ && cb_.stopWakeBeacon) {
        cb_.stopWakeBeacon(cb_.ctx);
      }
      wakeBeaconRequested_ = false;
      cphForceNotify_ = false;
      if (subCph_ && lastCphNotified_.vietmapConnected) {
        if (gatt_.notifyCphTelemetry(lastCphWire_, lastCphWireLen_)) {
          lastCphNotified_ = lastCphBuilt_;
        }
      }
    } else {
      cphForceNotify_ = true;
    }
  }
  bool liveActivityEnabled() const { return liveActivityEnabled_; }
  void setCameraAlertsEnabled(bool en) {
    if (cameraAlertsEnabled_ == en) return;
    cameraAlertsEnabled_ = en;
  }
  bool cameraAlertsEnabled() const { return cameraAlertsEnabled_; }
  bool vietmapActive() const {
    return connected_ && (subH50_ || h50RxSeen_) && hudInfoOk_;
  }
  bool cphSubscribed() const { return subCph_; }
  uint8_t postedLimit() const { return postedLimit_; }

  void onBleConnect(uint64_t nowMs) {
    connected_ = true;
    connSinceMs_ = nowMs;
    hudInfoOk_ = false;
    hudInfoOkMs_ = 0;
    h50RxSeen_ = false;
    subH50_ = false;
    subH50SinceMs_ = 0;
    subCph_ = false;
    subCphLog_ = false;
    wakeBeaconRequested_ = false;
    vmUnsubWatchdogActive_ = false;
    vmUnsubWatchdogMs_ = 0;
    h50ReplyQueue_.reset();
    rxH50_.reset();
    resetH50LogState();
    logTxAbort();
    lastCphNotified_ = vmhud::CphTelemetryState{};
  }

  void onBleDisconnect(uint64_t nowMs) {
    connected_ = false;
    subCph_ = false;
    subCphLog_ = false;
    subH50_ = false;
    vmUnsubWatchdogActive_ = false;
    vmUnsubWatchdogMs_ = 0;
    wakeBeaconRequested_ = false;
    logTxAbort();
    resetVietMapSessionState(nowMs);
    lastCphNotified_ = vmhud::CphTelemetryState{};
    refreshCphCharacteristic(nowMs);
  }

  void onH50SubChange(uint16_t cccd, uint64_t nowMs) {
    const bool enabled = (cccd & 0x0001u) != 0;
    const bool wasVmSub = subH50_;
    subH50_ = enabled;
    if (enabled) {
      if (!wasVmSub) subH50SinceMs_ = nowMs;
      vmUnsubWatchdogActive_ = false;
    } else if (wasVmSub && !enabled) {
      resetVietMapSessionState(nowMs);
      vmUnsubWatchdogMs_ = nowMs;
      vmUnsubWatchdogActive_ = true;
    }
  }

  void onCphSubChange(uint16_t cccd, uint64_t nowMs) {
    const bool enabled = (cccd & 0x0001u) != 0;
    subCph_ = enabled;
    if (enabled) {
      cphForceNotify_ = true;
      if (wakeBeaconRequested_ && cb_.stopWakeBeacon) {
        cb_.stopWakeBeacon(cb_.ctx);
        wakeBeaconRequested_ = false;
      }
    }
    tick(nowMs);
  }

  void onCphLogSubChange(uint16_t cccd) {
    const bool enabled = (cccd & 0x0001u) != 0;
    subCphLog_ = enabled;
    if (!enabled) {
      logTxAbort();
    }
  }

  void onH50Write(const uint8_t *data, size_t len, uint64_t nowMs) {
    if (!data || len == 0) return;
    currentTickMs_ = nowMs;
    rxH50_.feed(data, len, aes128Cbc, [this](const vmhud::H50Frame &f) {
      handleH50Frame(f, currentTickMs_);
    });
  }

  void onCphCtrlWrite(const uint8_t *data, size_t len, uint64_t nowMs) {
    if (!data || len == 0) return;
    const uint8_t op = data[0];
    if (op == 0x01u && len >= 2u) {
      const bool en = (data[1] != 0);
      debugEnabled_ = en;
      if (cb_.setDebugMode) cb_.setDebugMode(cb_.ctx, en ? 1 : 0);
      if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, en ? 'D' : 'd');
      cphForceNotify_ = true;
      tick(nowMs);
    } else if (op == 0x02u && len >= 2u) {
      const bool wantDeflate = (len >= 3u) && ((data[2] & 0x01u) != 0);
      startLogTransfer(data[1], nowMs, wantDeflate);
    } else if (op == 0x04u) {
      logTxAbort();
    } else if (op == 0x05u && len >= 3u) {
      const uint16_t seq = static_cast<uint16_t>(data[1]) |
                           (static_cast<uint16_t>(data[2]) << 8);
      if (logTx_.active && logTx_.waitingAck && seq == logTx_.expectedAck) {
        logTx_.waitingAck = false;
        sendNextLogChunk(nowMs);
      }
    } else if (op == 0x06u && len >= 2u) {
      if (!liveActivityEnabled_) return;
      const uint8_t tol = (data[1] <= 20u) ? data[1] : 20u;
      overTol_ = tol;
      if (cb_.setOverTol) cb_.setOverTol(cb_.ctx, tol);
      if (cb_.onLog) {
        char lbuf[48];
        snprintf(lbuf, sizeof(lbuf), "CPH over_tol=%u", static_cast<unsigned>(tol));
        cb_.onLog(cb_.ctx, 0, lbuf);
      }
    }
  }

  void setOverTol(uint8_t tolKmh) {
    overTol_ = (tolKmh <= 20u) ? tolKmh : 20u;
  }

  // state: -1 = CAN inactive/fallback to GPS, 0 = CAN ok, 1 = CAN overspeed
  void onCanOverspeed(int8_t state, uint64_t nowMs) {
    if (state < 0) {
      canOverActive_ = false;
      canOverspeed_ = false;
    } else {
      canOverActive_ = true;
      canOverspeed_ = (state != 0);
    }
    refreshCphCharacteristic(nowMs);
    if (liveActivityEnabled_ && subCph_ &&
        (cphForceNotify_ || vmhud::isCphSemanticChange(lastCphNotified_, lastCphBuilt_))) {
      if (gatt_.notifyCphTelemetry(lastCphWire_, lastCphWireLen_)) {
        lastCphNotified_ = lastCphBuilt_;
        cphForceNotify_ = false;
      }
    }
  }

  // speedKmh < 0 clears CAN speed so display falls back to H50 GPS speed.
  void onCanSpeed(int16_t speedKmh, int8_t overState, uint64_t nowMs) {
    if (speedKmh < 0) {
      canSpeedKmh_ = -1;
      lastCanSpeedMs_ = 0;
    } else {
      canSpeedKmh_ = (speedKmh > 300) ? 300 : speedKmh;
      lastCanSpeedMs_ = nowMs;
    }
    onCanOverspeed(overState, nowMs);
  }

  const OsdSnapshot &osdSnapshot(uint64_t nowMs, uint32_t *outSeq = nullptr) {
    OsdSnapshot snap{};
    const bool vmActive = vietmapActive();
    snap.vietmapConnected = vmActive;

    const bool canSpeedFresh =
        canSpeedKmh_ >= 0 && lastCanSpeedMs_ != 0 &&
        (elapsedSince(nowMs, lastCanSpeedMs_) <= kSpeedStaleMs);
    const bool gpsSpeedFresh =
        vmActive && lastSpeedRxMs_ != 0 &&
        (elapsedSince(nowMs, lastSpeedRxMs_) <= kSpeedStaleMs);
    if (canSpeedFresh) {
      snap.displaySpeedKmh = canSpeedKmh_;
    } else if (gpsSpeedFresh) {
      snap.displaySpeedKmh = static_cast<int16_t>(currentSpeed_);
    } else {
      snap.displaySpeedKmh = -1;
    }

    if (vmActive) {
      const uint8_t validLim =
          (postedLimit_ >= 5u && postedLimit_ <= 200u) ? postedLimit_ : 0u;
      snap.postedSpeedLimit = validLim;
      snap.overspeed = (validLim != 0u) && (canOverActive_ ? canOverspeed_ : hudOverspeed_);
      snap.stickySign1 = h50StickySign1_;
      snap.stickySign2 = h50StickySign2_;

      if (nextLimit_ >= 5u && nextLimit_ <= 200u && nextLimit_ != validLim) {
        snap.upcomingSpeedLimit = nextLimit_;
        snap.upcomingSpeedDistM = nextDist_;
      }

      // Filter camera alerts (0x20..0x23) when disabled and promote slot 2 into slot 1.
      const uint8_t rawS[2] = {upcomingSignCode_, upcomingSign2Code_};
      const uint16_t rawD[2] = {upcomingSignDist_, upcomingSign2Dist_};
      uint8_t outS[2] = {vmhud::kSignNone, vmhud::kSignNone};
      uint16_t outD[2] = {0u, 0u};
      size_t outN = 0;
      for (size_t i = 0; i < 2u; ++i) {
        if (rawS[i] == vmhud::kSignNone) continue;
        if (!cameraAlertsEnabled_ && isCameraSignCode(rawS[i])) continue;
        if (outN > 0 && rawS[i] == outS[0]) continue;
        outS[outN] = rawS[i];
        outD[outN] = rawD[i];
        ++outN;
      }
      snap.upcomingSign1 = outS[0];
      snap.upcomingSign1DistM = outD[0];
      snap.upcomingSign2 = outS[1];
      snap.upcomingSign2DistM = outD[1];

      if (navGuiding_ && navIcon_ != 0u) {
        snap.navActive = true;
        snap.navIcon = navIcon_;
        snap.navDistM = navDist_;
      }

      if (laneActive_) {
        uint8_t n = 0;
        for (uint8_t i = 0; i < 8u; ++i) {
          if (lastEmitLane_[i] != 0u) {
            snap.lanes[n++] = lastEmitLane_[i];
          }
        }
        snap.laneCount = n;
        snap.laneActive = (n > 0u);
      }
    }

    if (!osdSnapInit_ || snap != lastOsdSnap_) {
      lastOsdSnap_ = snap;
      osdSnapInit_ = true;
      if (++osdSeq_ == 0u) osdSeq_ = 1u;
    }
    if (outSeq) *outSeq = osdSeq_;
    return lastOsdSnap_;
  }

  void tick(uint64_t nowMs) {
    // 1. Log ACK timeout
    if (logTx_.active && logTx_.waitingAck &&
        elapsedSince(nowMs, logTx_.lastTxMs) >= kLogAckTimeoutMs) {
      logTxAbort();
      notifyCphLogError(5u);
    }

    // 2. Nav updates & keepalive
    if (navOffReq_) {
      navOffReq_ = false;
      if (navGuiding_ || lastNavEmitted_) {
        navGuiding_ = false;
        navIcon_ = 0;
        navDist_ = 0;
        navRoad_[0] = '\0';
        emitNavOff();
      }
    }
    if (navDirty_) {
      navDirty_ = false;
      if (!pendingNavActive_) {
        if (navGuiding_ || lastNavEmitted_) {
          navGuiding_ = false;
          navIcon_ = 0;
          navDist_ = 0;
          navRoad_[0] = '\0';
          emitNavOff();
        }
      } else {
        navIcon_ = (pendingNavIcon_ != 0) ? pendingNavIcon_ : vmhud::kMazdaIconStraight;
        navGuiding_ = true;
        navDist_ = pendingNavDist_;
        snprintf(navRoad_, sizeof(navRoad_), "%s", pendingNavRoad_);
        const bool changed = (!lastNavEmitted_) ||
                             (navIcon_ != lastEmitNavIcon_) ||
                             (navDist_ != lastEmitNavDist_) ||
                             (strcmp(navRoad_, lastEmitNavRoad_) != 0);
        if (changed) {
          emitNav(navIcon_, navDist_, navRoad_, nowMs, true);
        }
      }
    }
    if (navGuiding_ && elapsedSince(nowMs, lastNavEmitMs_) >= kNavRefreshMs) {
      emitNav(navIcon_, navDist_, navRoad_, nowMs, false);
    }

    // 2b. Lane guidance updates & keepalive
    if (laneOffReq_) {
      laneOffReq_ = false;
      if (laneActive_ || lastLaneEmitted_) {
        laneActive_ = false;
        emitLaneOff();
      }
    }
    if (laneDirty_) {
      laneDirty_ = false;
      if (!pendingLaneActive_ || pendingLane_.count == 0u) {
        if (laneActive_ || lastLaneEmitted_) {
          laneActive_ = false;
          emitLaneOff();
        }
      } else {
        laneActive_ = true;
        const bool changed = (!lastLaneEmitted_) ||
                             (memcmp(pendingLane_.oemLanes, lastEmitLane_, sizeof(lastEmitLane_)) != 0);
        if (changed) {
          emitLane(pendingLane_.oemLanes, nowMs, true);
        }
      }
    }
    if (laneActive_ && elapsedSince(nowMs, lastLaneEmitMs_) >= kNavRefreshMs) {
      emitLane(lastEmitLane_, nowMs, false);
    }

    // 3. SPLIM keepalive
    const uint8_t lim = postedLimit_;
    if (lim >= 5u && lim <= 200u) {
      if (lim != lastEmittedLimit_ || elapsedSince(nowMs, lastSplimEmitMs_) >= kSplimRefreshMs) {
        emitSplim(lim, nowMs, lim != lastEmittedLimit_);
      }
    } else if (lastEmittedLimit_ != 0) {
      lastEmittedLimit_ = 0;
      if (cb_.clearSplim) cb_.clearSplim(cb_.ctx);
      if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
    }

    // 4. NEXTSPLIM edge-trigger latch
    if (nextResetReq_) {
      nextResetReq_ = false;
      latchedNextLimit_ = 0;
      nextAbsentSinceMs_ = 0;
      if (lastNextEmitted_) {
        lastNextEmitted_ = false;
        if (cb_.clearNextSplim) cb_.clearNextSplim(cb_.ctx);
        if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      }
    }

    uint8_t candNextLim = 0;
    uint16_t candNextDist = 0;
    if (nextLimit_ >= 5u && nextLimit_ <= 200u) {
      candNextLim = nextLimit_;
      candNextDist = nextDist_;
    }

    if (candNextLim >= 5u && candNextLim <= 200u && candNextLim != lim) {
      nextAbsentSinceMs_ = 0;
      if (candNextLim != latchedNextLimit_) {
        if (++nextAlertId_ == 0) nextAlertId_ = 1;
        latchedNextLimit_ = candNextLim;
        emitNextSplim(nextAlertId_, candNextLim, candNextDist, nowMs, true);
      } else {
        const uint16_t diff = (candNextDist > lastNextEmitDist_)
                                  ? (candNextDist - lastNextEmitDist_)
                                  : (lastNextEmitDist_ - candNextDist);
        if (elapsedSince(nowMs, lastNextEmitMs_) >= kNextReemitMs ||
            (candNextDist != lastNextEmitDist_ &&
             (candNextDist == 0 || lastNextEmitDist_ == 0 || diff >= 10u))) {
          emitNextSplim(nextAlertId_, candNextLim, candNextDist, nowMs,
                        candNextDist != lastNextEmitDist_);
        }
      }
    } else if (latchedNextLimit_ != 0) {
      bool clearLatched = false;
      if (lim == latchedNextLimit_) {
        clearLatched = true;
      } else if (nextAbsentSinceMs_ == 0) {
        nextAbsentSinceMs_ = nowMs;
      } else if (elapsedSince(nowMs, nextAbsentSinceMs_) >= kNextClearDebounceMs) {
        clearLatched = true;
      }
      if (clearLatched) {
        latchedNextLimit_ = 0;
        nextAbsentSinceMs_ = 0;
        if (lastNextEmitted_) {
          lastNextEmitted_ = false;
          if (cb_.clearNextSplim) cb_.clearNextSplim(cb_.ctx);
          if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
        }
      }
    }

    // 5. H50 handshake reply queue
    const bool vmLinkReady = subH50_ || h50RxSeen_;
    bool h50QueueEmpty = true;
    if (!connected_) {
      h50ReplyQueue_.reset();
    } else {
      h50QueueEmpty = h50ReplyQueue_.empty();
      if (!h50QueueEmpty && h50ReplyQueue_.isFrontReady(static_cast<uint32_t>(nowMs))) {
        const bool graceElapsed = elapsedSince(nowMs, connSinceMs_) >= kH50WriteReplyGraceMs;
        if (subH50_ || (h50RxSeen_ && graceElapsed)) {
          const vmhud::H50PendingReply item = *h50ReplyQueue_.front();
          if (sendH50Reply(item.cmd, item.timestamp, nowMs)) {
            h50ReplyQueue_.pop();
          } else {
            (void)h50ReplyQueue_.recordFrontFailure(
                static_cast<uint32_t>(nowMs),
                static_cast<uint32_t>(kH50ReplyRetryMs),
                kH50ReplyMaxAttempts);
          }
        }
      }
      h50QueueEmpty = h50ReplyQueue_.empty();
    }

    // Cached-reconnect fallback when parked
    if (connected_ && vmLinkReady && !hudInfoOk_ && h50QueueEmpty) {
      const uint64_t refMs = subH50_ ? subH50SinceMs_ : connSinceMs_;
      if (refMs != 0 && elapsedSince(nowMs, refMs) >= kH50SubReadyFallbackMs) {
        hudInfoOkMs_ = nowMs;
        hudInfoOk_ = true;
      }
    }

    const bool vmActive = connected_ && vmLinkReady && hudInfoOk_;

    // 6. Overspeed detection
    {
      const bool speedFresh = vmActive && lastSpeedRxMs_ != 0 &&
                              (elapsedSince(nowMs, lastSpeedRxMs_) <= kSpeedStaleMs);
      const uint16_t curSpd = speedFresh ? currentSpeed_ : 0u;
      if (overClearReq_) {
        overClearReq_ = false;
        hudOverspeed_ = false;
        if (lastEmittedOver_) emitOver(false, nowMs, true);
      }
      hudOverspeed_ = speedFresh ? vmhud::evaluateOverspeed(lim, curSpd, hudOverspeed_, overTol_) : false;
      if (hudOverspeed_ != lastEmittedOver_ ||
          (hudOverspeed_ && elapsedSince(nowMs, lastOverEmitMs_) >= kNavRefreshMs)) {
        emitOver(hudOverspeed_, nowMs, hudOverspeed_ != lastEmittedOver_);
      }
    }

    // 7. CarPlay Helper FFF9 telemetry
    refreshCphCharacteristic(nowMs);
    if (liveActivityEnabled_ && subCph_) {
      if (cphForceNotify_ || vmhud::isCphSemanticChange(lastCphNotified_, lastCphBuilt_)) {
        if (gatt_.notifyCphTelemetry(lastCphWire_, lastCphWireLen_)) {
          lastCphNotified_ = lastCphBuilt_;
          cphForceNotify_ = false;
        }
      }
    }

    // 8. Optional FFF8 wakeup beacon (attempts once per connect if supported)
    const bool wakeSettled = vmActive && (elapsedSince(nowMs, hudInfoOkMs_) >= kWakePostReadyDelayMs);
    const bool shouldWake = liveActivityEnabled_ && wakeSettled && !subCph_;
    if (shouldWake && !wakeBeaconRequested_) {
      wakeBeaconRequested_ = true;
      if (cb_.startWakeBeacon) {
        cb_.startWakeBeacon(cb_.ctx, static_cast<uint32_t>(nowMs ^ 0xA55A1234u));
      }
    } else if (!shouldWake && wakeBeaconRequested_) {
      wakeBeaconRequested_ = false;
      if (cb_.stopWakeBeacon) {
        cb_.stopWakeBeacon(cb_.ctx);
      }
    }

    // 9. Watchdogs: 1.5s unsubscribe release & 12s orphan ACL release
    if (vmUnsubWatchdogActive_) {
      if (subH50_) {
        vmUnsubWatchdogActive_ = false;
      } else if (elapsedSince(nowMs, vmUnsubWatchdogMs_) >= kVmUnsubGraceMs) {
        vmUnsubWatchdogActive_ = false;
        if (connected_ && cb_.disconnectAcl) cb_.disconnectAcl(cb_.ctx);
      }
    } else if (connected_ && !vmLinkReady) {
      if (elapsedSince(nowMs, connSinceMs_) >= kVmOrphanAclGraceMs) {
        connSinceMs_ = nowMs;
        if (cb_.disconnectAcl) cb_.disconnectAcl(cb_.ctx);
      }
    }
  }

  void clearAllEphemeralOutputs() {
    logTxAbort();
    if (cb_.clearSplim) cb_.clearSplim(cb_.ctx);
    if (cb_.clearOver) cb_.clearOver(cb_.ctx);
    if (cb_.clearNav) cb_.clearNav(cb_.ctx);
    if (cb_.clearLane) cb_.clearLane(cb_.ctx);
    if (cb_.clearNextSplim) cb_.clearNextSplim(cb_.ctx);
    if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  // Compute an adaptive poll timeout (ms) until the next active engine timer.
  // Eliminates idle 5 Hz polling when BLE is connected but quiet.
  int nextPollTimeoutMs(uint64_t nowMs) const {
    if (!connected_) {
      return 1000;
    }

    uint64_t minWait = 1000ull;
    auto considerDeadline = [&](uint64_t targetMs) {
      const uint64_t wait = (targetMs > nowMs) ? (targetMs - nowMs) : 0ull;
      if (wait < minWait) minWait = wait;
    };

    if (logTx_.active && logTx_.waitingAck) {
      considerDeadline(logTx_.lastTxMs + kLogAckTimeoutMs);
    }
    if (navGuiding_) {
      considerDeadline(lastNavEmitMs_ + kNavRefreshMs);
    }
    if (laneActive_) {
      considerDeadline(lastLaneEmitMs_ + kNavRefreshMs);
    }
    if (postedLimit_ >= 5u && postedLimit_ <= 200u) {
      considerDeadline(lastSplimEmitMs_ + kSplimRefreshMs);
    }
    if (hudOverspeed_) {
      considerDeadline(lastOverEmitMs_ + kNavRefreshMs);
    }
    if (lastSpeedRxMs_ != 0 && currentSpeed_ > 0 &&
        elapsedSince(nowMs, lastSpeedRxMs_) < kSpeedStaleMs) {
      considerDeadline(lastSpeedRxMs_ + kSpeedStaleMs);
    }
    if (latchedNextLimit_ != 0) {
      if (elapsedSince(nowMs, lastNextEmitMs_) < kNextReemitMs) {
        considerDeadline(lastNextEmitMs_ + kNextReemitMs);
      }
      if (nextAbsentSinceMs_ != 0 &&
          elapsedSince(nowMs, nextAbsentSinceMs_) < kNextClearDebounceMs) {
        considerDeadline(nextAbsentSinceMs_ + kNextClearDebounceMs);
      }
    }

    const bool vmLinkReady = subH50_ || h50RxSeen_;
    if (!h50ReplyQueue_.empty()) {
      const auto *front = h50ReplyQueue_.front();
      if (front) {
        const uint32_t now32 = static_cast<uint32_t>(nowMs);
        const int32_t diff = static_cast<int32_t>(front->nextTryMs - now32);
        const uint64_t wait = (diff > 0) ? static_cast<uint64_t>(diff) : kH50ReplyRetryMs;
        if (wait < minWait) minWait = wait;
      }
    }
    if (vmLinkReady && !hudInfoOk_ && h50ReplyQueue_.empty()) {
      const uint64_t refMs = subH50_ ? subH50SinceMs_ : connSinceMs_;
      if (refMs != 0) {
        considerDeadline(refMs + kH50SubReadyFallbackMs);
      }
    }
    if (liveActivityEnabled_ && vietmapActive() && !subCph_ && !wakeBeaconRequested_) {
      considerDeadline(hudInfoOkMs_ + kWakePostReadyDelayMs);
    }
    if (vmUnsubWatchdogActive_) {
      considerDeadline(vmUnsubWatchdogMs_ + kVmUnsubGraceMs);
    } else if (!vmLinkReady) {
      considerDeadline(connSinceMs_ + kVmOrphanAclGraceMs);
    }

    if (minWait < 20ull) minWait = 20ull;
    if (minWait > 1000ull) minWait = 1000ull;
    return static_cast<int>(minWait);
  }

 private:
  static inline uint64_t elapsedSince(uint64_t now, uint64_t ts) {
    return (now >= ts) ? (now - ts) : 0ull;
  }

  static void sanitizeRoadUtf8(const uint8_t *p, size_t n, char *out, size_t cap) {
    if (!out || cap == 0) return;
    size_t o = 0;
    if (p && n > 0) {
      for (size_t i = 0; i < n && p[i] && o + 1 < cap; ++i) {
        uint8_t c = p[i];
        if (c < 0x20 || c == 0x7F) {
          if (o > 0 && out[o - 1] != ' ') out[o++] = ' ';
        } else {
          out[o++] = static_cast<char>(c);
        }
      }
      if (o > 0 && o + 1 == cap) {
        size_t k = o;
        while (k > 0 && (static_cast<uint8_t>(out[k - 1]) & 0xC0u) == 0x80u) --k;
        if (k > 0) {
          uint8_t lead = static_cast<uint8_t>(out[k - 1]);
          size_t need = (lead < 0x80u) ? 1u : ((lead & 0xE0u) == 0xC0u) ? 2u :
                        ((lead & 0xF0u) == 0xE0u) ? 3u : 4u;
          if (o - (k - 1) < need) o = k - 1;
        }
      }
    }
    while (o > 0 && out[o - 1] == ' ') --o;
    size_t leadSpaces = 0;
    while (leadSpaces < o && out[leadSpaces] == ' ') ++leadSpaces;
    if (leadSpaces > 0) {
      o -= leadSpaces;
      memmove(out, out + leadSpaces, o);
    }
    out[o] = '\0';
  }

  static uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t len) {
    static const uint32_t kTbl[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
        0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
        0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
    };
    for (size_t i = 0; i < len; ++i) {
      crc ^= static_cast<uint32_t>(data[i]);
      crc = (crc >> 4) ^ kTbl[crc & 0x0Fu];
      crc = (crc >> 4) ^ kTbl[crc & 0x0Fu];
    }
    return crc;
  }

  void handleH50Frame(const vmhud::H50Frame &frame, uint64_t nowMs) {
    h50RxSeen_ = true;
    connSinceMs_ = nowMs;

    if (frame.command == vmhud::kH50CmdQuerySerial ||
        frame.command == vmhud::kH50CmdQueryVersion ||
        frame.command == vmhud::kH50CmdQueryObdVersion) {
      logRawH50Frame(frame);
      (void)h50ReplyQueue_.push(frame.command, frame.timestamp, static_cast<uint32_t>(nowMs));
      return;
    }

    if (!hudInfoOk_) {
      hudInfoOkMs_ = nowMs;
      hudInfoOk_ = true;
    }

    if (frame.command == vmhud::kH50CmdSpeedLimitAndStick) {
      vmhud::H50SpeedLimitState st;
      if (vmhud::h50ParseSpeedLimitAndStick(frame, st)) {
        postedLimit_ = (st.currentSpeedLimit >= 5u && st.currentSpeedLimit <= 200u)
                           ? st.currentSpeedLimit
                           : 0u;
        uint8_t s1 = vmhud::h50StickyAlertToSignCode(st.stickyAlert1);
        uint8_t s2 = vmhud::h50StickyAlertToSignCode(st.stickyAlert2);
        if (s2 == s1) s2 = vmhud::kSignNone;
        if (s1 == vmhud::kSignNone && s2 != vmhud::kSignNone) {
          s1 = s2;
          s2 = vmhud::kSignNone;
        }
        h50StickySign1_ = s1;
        h50StickySign2_ = s2;
        if (!h50Log_.splimInit ||
            h50Log_.postedLimit != postedLimit_ ||
            h50Log_.stickySign1 != h50StickySign1_ ||
            h50Log_.stickySign2 != h50StickySign2_) {
          h50Log_.splimInit = true;
          h50Log_.postedLimit = postedLimit_;
          h50Log_.stickySign1 = h50StickySign1_;
          h50Log_.stickySign2 = h50StickySign2_;
          if (cb_.onLog) {
            char lbuf[64];
            snprintf(lbuf, sizeof(lbuf), "H50 SPLIM lim=%u sticky=(%u,%u)",
                     static_cast<unsigned>(postedLimit_),
                     static_cast<unsigned>(h50StickySign1_),
                     static_cast<unsigned>(h50StickySign2_));
            cb_.onLog(cb_.ctx, 0, lbuf);
          }
        }
      }
      return;
    }

    if (frame.command == vmhud::kH50CmdUpcomingAlert) {
      vmhud::H50UpcomingAlerts up;
      if (vmhud::h50ParseUpcomingAlert(frame, up)) {
        if (up.upcomingSpeedLimit >= 5u && up.upcomingSpeedLimit <= 200u) {
          nextLimit_ = up.upcomingSpeedLimit;
          nextDist_ = up.upcomingSpeedDistM;
        } else {
          nextLimit_ = 0;
          nextDist_ = 0;
        }
        if (up.signCode != vmhud::kSignNone) {
          upcomingSignCode_ = up.signCode;
          upcomingSignDist_ = up.signDistM;
          upcomingSign2Code_ = up.sign2Code;
          upcomingSign2Dist_ = up.sign2DistM;
        } else {
          upcomingSignCode_ = vmhud::kSignNone;
          upcomingSignDist_ = 0;
          upcomingSign2Code_ = vmhud::kSignNone;
          upcomingSign2Dist_ = 0;
        }
        if (!h50Log_.upInit ||
            h50Log_.nextLimit != nextLimit_ ||
            h50Log_.nextDist != nextDist_ ||
            h50Log_.upSign != upcomingSignCode_ ||
            h50Log_.upDist != upcomingSignDist_ ||
            h50Log_.upSign2 != upcomingSign2Code_ ||
            h50Log_.upDist2 != upcomingSign2Dist_) {
          h50Log_.upInit = true;
          h50Log_.nextLimit = nextLimit_;
          h50Log_.nextDist = nextDist_;
          h50Log_.upSign = upcomingSignCode_;
          h50Log_.upDist = upcomingSignDist_;
          h50Log_.upSign2 = upcomingSign2Code_;
          h50Log_.upDist2 = upcomingSign2Dist_;
          if (cb_.onLog) {
            char lbuf[96];
            snprintf(lbuf, sizeof(lbuf), "H50 UP lim=%u@%um s1=%u@%um s2=%u@%um",
                     static_cast<unsigned>(nextLimit_),
                     static_cast<unsigned>(nextDist_),
                     static_cast<unsigned>(upcomingSignCode_),
                     static_cast<unsigned>(upcomingSignDist_),
                     static_cast<unsigned>(upcomingSign2Code_),
                     static_cast<unsigned>(upcomingSign2Dist_));
            cb_.onLog(cb_.ctx, 0, lbuf);
          }
        }
      }
      return;
    }

    if (frame.command == vmhud::kH50CmdLaneInfo) {
      const uint8_t activeIcon = pendingNavActive_ ? pendingNavIcon_ : (navGuiding_ ? navIcon_ : 0u);
      vmhud::H50LaneInfo info;
      if (vmhud::h50ParseLaneInfo(frame, info, activeIcon)) {
        pendingLaneActive_ = info.active && (info.count > 0u);
        pendingLane_ = info;
        laneDirty_ = true;
        if (!h50Log_.laneInit ||
            h50Log_.laneActive != pendingLaneActive_ ||
            memcmp(h50Log_.laneOem, info.oemLanes, sizeof(h50Log_.laneOem)) != 0) {
          h50Log_.laneInit = true;
          h50Log_.laneActive = pendingLaneActive_;
          memcpy(h50Log_.laneOem, info.oemLanes, sizeof(h50Log_.laneOem));
          if (cb_.onLog) {
            char lbuf[128];
            snprintf(lbuf, sizeof(lbuf),
                     "H50 LANE active=%d n=%u oem=[%u,%u,%u,%u,%u,%u,%u,%u]",
                     pendingLaneActive_ ? 1 : 0,
                     static_cast<unsigned>(info.count),
                     info.oemLanes[0], info.oemLanes[1], info.oemLanes[2], info.oemLanes[3],
                     info.oemLanes[4], info.oemLanes[5], info.oemLanes[6], info.oemLanes[7]);
            cb_.onLog(cb_.ctx, 0, lbuf);
          }
        }
      }
      return;
    }

    if (frame.command == vmhud::kH50CmdDirectionInfo) {
      vmhud::H50DirectionInfo dir;
      if (vmhud::h50ParseDirectionInfo(frame, dir)) {
        if (dir.maneuver == vmhud::kH50ManeuverNone || dir.mazdaIcon == vmhud::kMazdaIconNone) {
          pendingNavActive_ = false;
          pendingNavIcon_ = 0;
          pendingNavDist_ = 0;
          pendingNavRoad_[0] = '\0';
          pendingLaneActive_ = false;
          pendingLane_ = vmhud::H50LaneInfo{};
          laneDirty_ = true;
        } else {
          pendingNavActive_ = true;
          pendingNavIcon_ = dir.mazdaIcon;
          pendingNavDist_ = dir.distanceM;
          sanitizeRoadUtf8(dir.roadName, dir.roadNameLen, pendingNavRoad_, sizeof(pendingNavRoad_));
          if (pendingLaneActive_ && pendingLane_.count > 0u) {
            vmhud::h50RecomputeOemLanes(pendingLane_, pendingNavIcon_);
            laneDirty_ = true;
          }
        }
        navDirty_ = true;
        if (!h50Log_.navInit ||
            h50Log_.navActive != pendingNavActive_ ||
            h50Log_.navIcon != pendingNavIcon_ ||
            h50Log_.navDist != pendingNavDist_ ||
            strcmp(h50Log_.navRoad, pendingNavRoad_) != 0) {
          h50Log_.navInit = true;
          h50Log_.navActive = pendingNavActive_;
          h50Log_.navIcon = pendingNavIcon_;
          h50Log_.navDist = pendingNavDist_;
          snprintf(h50Log_.navRoad, sizeof(h50Log_.navRoad), "%s", pendingNavRoad_);
          if (cb_.onLog) {
            char lbuf[256];
            snprintf(lbuf, sizeof(lbuf), "H50 NAV active=%d icon=%u dist=%u road=\"%s\"",
                     pendingNavActive_ ? 1 : 0,
                     static_cast<unsigned>(pendingNavIcon_),
                     static_cast<unsigned>(pendingNavDist_),
                     pendingNavRoad_);
            cb_.onLog(cb_.ctx, 0, lbuf);
          }
        }
      }
      return;
    }

    if (frame.command == vmhud::kH50CmdUpdateGpsSpeed) {
      uint8_t spd = 0;
      if (vmhud::h50ParseGpsSpeed(frame, spd)) {
        currentSpeed_ = spd;
        lastSpeedRxMs_ = nowMs;
      }
      return;
    }

    logRawH50Frame(frame);
  }

  void logRawH50Frame(const vmhud::H50Frame &frame) {
    if (cb_.onLog) {
      char lbuf[64];
      snprintf(lbuf, sizeof(lbuf), "H50 FRAME cmd=0x%02X plen=%zu", frame.command, frame.payloadSize);
      cb_.onLog(cb_.ctx, 0, lbuf);
    }
  }

  void resetH50LogState() {
    h50Log_.splimInit = false;
    h50Log_.upInit = false;
    h50Log_.navInit = false;
    h50Log_.navRoad[0] = '\0';
    h50Log_.laneInit = false;
    h50Log_.laneActive = false;
    memset(h50Log_.laneOem, 0, sizeof(h50Log_.laneOem));
  }

  bool sendH50Reply(uint8_t cmd, uint32_t timestamp, uint64_t nowMs) {
    if (!connected_ || !(subH50_ || h50RxSeen_)) return false;
    const char *payload = nullptr;
    if (cmd == vmhud::kH50CmdQuerySerial) {
      payload = "VMS3SM000001";
    } else if (cmd == vmhud::kH50CmdQueryVersion) {
      payload = "V1.0.2,H50,1.0.0,2.2.2";
    } else if (cmd == vmhud::kH50CmdQueryObdVersion) {
      payload = "OBD1.0,1.0";
    } else {
      return false;
    }

    uint8_t frame[vmhud::kH50MaxFrameBytes];
    const size_t n = vmhud::h50BuildEncryptedFrame(
        cmd, reinterpret_cast<const uint8_t *>(payload), strlen(payload),
        timestamp, frame, sizeof(frame), aes128Cbc, true);
    if (n == 0) return false;

    const size_t maxChunk = (gatt_.mtu() > 23u) ? static_cast<size_t>(gatt_.mtu() - 3u) : 20u;
    const bool forceNotify = !subH50_ && h50RxSeen_;
    for (size_t off = 0; off < n; off += maxChunk) {
      const size_t chunk = (n - off < maxChunk) ? (n - off) : maxChunk;
      if (!gatt_.notifyH50(frame + off, chunk, forceNotify)) return false;
    }

    if (cmd == vmhud::kH50CmdQueryObdVersion && !hudInfoOk_) {
      hudInfoOkMs_ = nowMs;
      hudInfoOk_ = true;
    }
    if (cb_.onLog) {
      char lbuf[64];
      snprintf(lbuf, sizeof(lbuf), "H50 TX cmd=0x%02X (%zu B)", cmd, n);
      cb_.onLog(cb_.ctx, 0, lbuf);
    }
    return true;
  }

  void resetVietMapSessionState(uint64_t /*nowMs*/) {
    hudInfoOk_ = false;
    hudInfoOkMs_ = 0;
    h50RxSeen_ = false;
    subH50SinceMs_ = 0;
    h50ReplyQueue_.reset();
    h50StickySign1_ = vmhud::kSignNone;
    h50StickySign2_ = vmhud::kSignNone;
    rxH50_.reset();
    postedLimit_ = 0;
    currentSpeed_ = 0;
    lastSpeedRxMs_ = 0;
    overClearReq_ = true;
    upcomingSignCode_ = vmhud::kSignNone;
    upcomingSignDist_ = 0;
    upcomingSign2Code_ = vmhud::kSignNone;
    upcomingSign2Dist_ = 0;
    nextLimit_ = 0;
    nextDist_ = 0;
    nextResetReq_ = true;
    lastEmittedLimit_ = 0;
    pendingNavActive_ = false;
    pendingNavIcon_ = 0;
    pendingNavDist_ = 0;
    pendingNavRoad_[0] = '\0';
    navDirty_ = false;
    navOffReq_ = true;
    pendingLaneActive_ = false;
    pendingLane_ = vmhud::H50LaneInfo{};
    laneDirty_ = false;
    laneOffReq_ = true;
    cphForceNotify_ = true;
    resetH50LogState();

    clearAllEphemeralOutputs();
  }

  void emitSplim(uint8_t limit, uint64_t nowMs, bool wake) {
    if (limit < 5u || limit > 200u) return;
    lastEmittedLimit_ = limit;
    lastSplimEmitMs_ = nowMs;
    if (cb_.writeSplim) cb_.writeSplim(cb_.ctx, limit);
    if (wake && cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  void emitOver(bool over, uint64_t nowMs, bool wake) {
    lastEmittedOver_ = over;
    lastOverEmitMs_ = nowMs;
    if (over) {
      if (cb_.writeOver) cb_.writeOver(cb_.ctx);
    } else {
      if (cb_.clearOver) cb_.clearOver(cb_.ctx);
    }
    if (wake && cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  void emitNextSplim(uint32_t id, uint8_t lim, uint16_t distM, uint64_t nowMs, bool wake) {
    lastNextEmitted_ = true;
    lastNextEmitMs_ = nowMs;
    lastNextEmitDist_ = distM;
    if (cb_.writeNextSplim) cb_.writeNextSplim(cb_.ctx, id, lim, distM);
    if (wake && cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  void emitNav(uint8_t icon, uint32_t distM, const char *road, uint64_t nowMs, bool wake) {
    if (icon == 0 || icon > 60u) return;
    if (distM > 999000u) distM = 999000u;
    lastNavEmitted_ = true;
    lastEmitNavIcon_ = icon;
    lastEmitNavDist_ = distM;
    snprintf(lastEmitNavRoad_, sizeof(lastEmitNavRoad_), "%s", road ? road : "");
    lastNavEmitMs_ = nowMs;
    if (cb_.writeNav) cb_.writeNav(cb_.ctx, icon, distM, lastEmitNavRoad_);
    if (wake && cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  void emitNavOff() {
    lastNavEmitted_ = false;
    lastEmitNavIcon_ = 0;
    lastEmitNavDist_ = 0xFFFFFFFFu;
    lastEmitNavRoad_[0] = '\0';
    if (cb_.clearNav) cb_.clearNav(cb_.ctx);
    if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  void emitLane(const uint8_t lanes[8], uint64_t nowMs, bool wake) {
    lastLaneEmitted_ = true;
    memcpy(lastEmitLane_, lanes, sizeof(lastEmitLane_));
    lastLaneEmitMs_ = nowMs;
    if (cb_.writeLane) cb_.writeLane(cb_.ctx, lastEmitLane_);
    if (wake && cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  void emitLaneOff() {
    lastLaneEmitted_ = false;
    memset(lastEmitLane_, 0, sizeof(lastEmitLane_));
    if (cb_.clearLane) cb_.clearLane(cb_.ctx);
    if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  void refreshCphCharacteristic(uint64_t /*nowMs*/) {
    vmhud::CphTelemetryState st{};
    const bool vmActive = liveActivityEnabled_ && vietmapActive();
    st.vietmapConnected = vmActive;
    st.cmuConnected = true;
    st.cmuDebugEnabled = debugEnabled_;

    if (vmActive) {
      st.overspeed = canOverActive_ ? canOverspeed_ : hudOverspeed_;
      st.navActive = navGuiding_;
      st.postedSpeedLimit = (postedLimit_ >= 5u && postedLimit_ <= 200u) ? postedLimit_ : 0u;
      st.currentSpeed = 0;
      st.stickySign1 = h50StickySign1_;
      st.stickySign2 = h50StickySign2_;

      if (nextLimit_ >= 5u && nextLimit_ <= 200u &&
          nextLimit_ != postedLimit_) {
        st.upcomingSpeedLimit = nextLimit_;
        st.upcomingSpeedDistM = nextDist_;
      }

      if (upcomingSignCode_ != vmhud::kSignNone) {
        st.activeSignCode = upcomingSignCode_;
        st.activeSignDistM = upcomingSignDist_;
        st.upcomingSign2Code = upcomingSign2Code_;
        st.upcomingSign2DistM = (upcomingSign2Code_ != vmhud::kSignNone) ? upcomingSign2Dist_ : 0u;
      }

      if (laneActive_) {
        uint8_t n = 0;
        for (uint8_t i = 0; i < 8u; ++i) {
          if (lastEmitLane_[i] != 0u) {
            st.lanes[n++] = lastEmitLane_[i];
          }
        }
        st.laneCount = n;
      }
    }

    if (!cphWireInit_ || st != lastCphBuilt_) {
      lastCphWireLen_ = vmhud::encodeCphFrame(st, lastCphWire_);
      gatt_.setCphValue(lastCphWire_, lastCphWireLen_);
      lastCphBuilt_ = st;
      cphWireInit_ = true;
    }
  }

  static constexpr int kMaxLogSlots = 6;

  struct LogTransfer {
    bool                 active = false;
    bool                 compressed = false;
    std::vector<uint8_t> compBuf{};
    size_t               compOff = 0;
    int                  fds[kMaxLogSlots] = {-1, -1, -1, -1, -1, -1};
    size_t               rem[kMaxLogSlots] = {};
    const char          *hdr[kMaxLogSlots] = {};
    size_t               hdrOff[kMaxLogSlots] = {};
    size_t               hdrLen[kMaxLogSlots] = {};
    int                  slotCount = 0;
    int                  curSlot = 0;
    uint16_t             nextSeq = 0;
    uint16_t             expectedAck = 0;
    bool                 waitingAck = false;
    uint64_t             lastTxMs = 0;
    uint32_t             crc = 0;
  };

  void logTxAbort() {
    for (int i = 0; i < kMaxLogSlots; ++i) {
      if (logTx_.fds[i] >= 0) {
        close(logTx_.fds[i]);
        logTx_.fds[i] = -1;
      }
    }
    std::vector<uint8_t>().swap(logTx_.compBuf);
    logTx_.compOff = 0;
    logTx_.compressed = false;
    logTx_.active = false;
    logTx_.waitingAck = false;
  }

  void logTxAddSlot(const char *path, const char *header, size_t maxBytes = kMaxLogSlotBytes) {
    if (!path || logTx_.slotCount >= kMaxLogSlots) return;
    int fd = open(path, O_RDONLY);
    if (fd < 0) return;
    struct stat st {};
    if (fstat(fd, &st) != 0 || st.st_size <= 0) {
      close(fd);
      return;
    }
    size_t sz = static_cast<size_t>(st.st_size);
    if (maxBytes > 0u && sz > maxBytes) {
      const off_t skip = static_cast<off_t>(sz - maxBytes);
      if (lseek(fd, skip, SEEK_SET) == skip) {
        sz = maxBytes;
      }
    }
    int idx = logTx_.slotCount++;
    if (idx == 0 && header && header[0] == '\n') {
      ++header;
    }
    logTx_.fds[idx] = fd;
    logTx_.rem[idx] = sz;
    logTx_.hdr[idx] = header;
    logTx_.hdrOff[idx] = 0;
    logTx_.hdrLen[idx] = header ? strlen(header) : 0;
  }

  size_t logTxReadBytes(uint8_t *dst, size_t cap) {
    if (!logTx_.compBuf.empty()) {
      const size_t avail = (logTx_.compOff < logTx_.compBuf.size())
                               ? (logTx_.compBuf.size() - logTx_.compOff)
                               : 0u;
      const size_t take = (avail < cap) ? avail : cap;
      if (take > 0) {
        memcpy(dst, logTx_.compBuf.data() + logTx_.compOff, take);
        logTx_.compOff += take;
      }
      return take;
    }

    size_t got = 0;
    while (got < cap && logTx_.curSlot < logTx_.slotCount) {
      int s = logTx_.curSlot;
      if (logTx_.hdrOff[s] < logTx_.hdrLen[s]) {
        size_t avail = logTx_.hdrLen[s] - logTx_.hdrOff[s];
        size_t take = (avail < cap - got) ? avail : (cap - got);
        memcpy(dst + got, logTx_.hdr[s] + logTx_.hdrOff[s], take);
        logTx_.hdrOff[s] += take;
        got += take;
        continue;
      }
      if (logTx_.rem[s] > 0 && logTx_.fds[s] >= 0) {
        size_t want = (logTx_.rem[s] < cap - got) ? logTx_.rem[s] : (cap - got);
        ssize_t r = read(logTx_.fds[s], dst + got, want);
        if (r > 0) {
          got += static_cast<size_t>(r);
          logTx_.rem[s] -= static_cast<size_t>(r);
          continue;
        }
        logTx_.rem[s] = 0;
      }
      if (logTx_.fds[s] >= 0) {
        close(logTx_.fds[s]);
        logTx_.fds[s] = -1;
      }
      ++logTx_.curSlot;
    }
    return got;
  }

  void notifyCphLogError(uint8_t code) {
    const uint8_t pkt[2] = {0x13u, code};
    gatt_.notifyCphLog(pkt, sizeof(pkt));
  }

  void sendNextLogChunk(uint64_t nowMs) {
    if (!logTx_.active) return;
    const size_t mtuPayload = (gatt_.mtu() > 6u) ? static_cast<size_t>(gatt_.mtu() - 6u) : 17u;
    const size_t maxRaw = (mtuPayload < 180u) ? mtuPayload : 180u;
    uint8_t pkt[3 + 180];
    const size_t n = logTxReadBytes(pkt + 3, maxRaw);
    if (n == 0) {
      const uint32_t finalCrc = logTx_.crc ^ 0xFFFFFFFFu;
      const uint8_t endPkt[5] = {
          0x12u,
          static_cast<uint8_t>(finalCrc & 0xFFu),
          static_cast<uint8_t>((finalCrc >> 8) & 0xFFu),
          static_cast<uint8_t>((finalCrc >> 16) & 0xFFu),
          static_cast<uint8_t>((finalCrc >> 24) & 0xFFu),
      };
      gatt_.notifyCphLog(endPkt, sizeof(endPkt));
      logTxAbort();
      return;
    }

    logTx_.crc = crc32Update(logTx_.crc, pkt + 3, n);
    const uint16_t seq = logTx_.nextSeq++;
    pkt[0] = 0x11u;
    pkt[1] = static_cast<uint8_t>(seq & 0xFFu);
    pkt[2] = static_cast<uint8_t>((seq >> 8) & 0xFFu);
    if (!gatt_.notifyCphLog(pkt, 3u + n)) {
      logTxAbort();
      return;
    }
    logTx_.expectedAck = seq;
    logTx_.waitingAck = true;
    logTx_.lastTxMs = nowMs;
  }

  void startLogTransfer(uint8_t srcArg, uint64_t nowMs, bool wantDeflate = false) {
    logTxAbort();
    if (!subCphLog_) return;

    logTx_.slotCount = 0;
    logTx_.curSlot = 0;
    logTx_.nextSeq = 0;
    logTx_.expectedAck = 0;
    logTx_.waitingAck = false;
    logTx_.crc = 0xFFFFFFFFu;

    if (srcArg == 1u) {
      logTxAddSlot(bridgeLogPath_, nullptr, kMaxBridgeLogBytes);
    } else if (srcArg == 2u) {
      if (!daemonLogPath_ && !shimJsonPath_ && !muxLogPath_ && !bootLogPath_) {
        logTxAddSlot(bledLogPath_, nullptr, kMaxLogSlotBytes);
      } else {
        logTxAddSlot(daemonLogPath_, "=== vmhud_bled_daemon.log ===\n", kMaxLogSlotBytes);
        logTxAddSlot(bledLogPath_, "\n=== vmhud_bled.log ===\n", kMaxLogSlotBytes);
        logTxAddSlot(shimJsonPath_, "\n=== vmhud-ble/shim.json ===\n", kMaxLogSlotBytes);
        logTxAddSlot(muxLogPath_, "\n=== vmhud-ble/mux.log ===\n", kMaxLogSlotBytes);
        logTxAddSlot(bootLogPath_, "\n=== vmhud-ble/boot.log ===\n", kMaxLogSlotBytes);
      }
    } else {
      logTxAddSlot(bridgeLogPath_, "=== carplay_bridge.log ===\n", kMaxBridgeLogBytes);
      logTxAddSlot(daemonLogPath_, "\n=== vmhud_bled_daemon.log ===\n", kMaxLogSlotBytes);
      logTxAddSlot(bledLogPath_, "\n=== vmhud_bled.log ===\n", kMaxLogSlotBytes);
      logTxAddSlot(shimJsonPath_, "\n=== vmhud-ble/shim.json ===\n", kMaxLogSlotBytes);
      logTxAddSlot(muxLogPath_, "\n=== vmhud-ble/mux.log ===\n", kMaxLogSlotBytes);
      logTxAddSlot(bootLogPath_, "\n=== vmhud-ble/boot.log ===\n", kMaxLogSlotBytes);
    }

    size_t total = 0;
    for (int i = 0; i < logTx_.slotCount; ++i) {
      total += logTx_.hdrLen[i] + logTx_.rem[i];
    }
    if (total == 0) {
      logTxAbort();
      notifyCphLogError(2u);
      return;
    }

    if (wantDeflate) {
      std::vector<uint8_t> rawBuf(total);
      const size_t got = logTxReadBytes(rawBuf.data(), total);
      rawBuf.resize(got);
      for (int i = 0; i < kMaxLogSlots; ++i) {
        if (logTx_.fds[i] >= 0) {
          close(logTx_.fds[i]);
          logTx_.fds[i] = -1;
        }
      }
      if (rawBuf.empty()) {
        logTxAbort();
        notifyCphLogError(2u);
        return;
      }

      if (deflateRaw(rawBuf.data(), rawBuf.size(), logTx_.compBuf) &&
          !logTx_.compBuf.empty() &&
          logTx_.compBuf.size() < rawBuf.size()) {
        logTx_.compressed = true;
        logTx_.compOff = 0;
        logTx_.active = true;
        const size_t compTotal = logTx_.compBuf.size();
        const size_t rawTotal = rawBuf.size();
        const uint8_t beginPkt[9] = {
            0x14u,
            static_cast<uint8_t>(compTotal & 0xFFu),
            static_cast<uint8_t>((compTotal >> 8) & 0xFFu),
            static_cast<uint8_t>((compTotal >> 16) & 0xFFu),
            static_cast<uint8_t>((compTotal >> 24) & 0xFFu),
            static_cast<uint8_t>(rawTotal & 0xFFu),
            static_cast<uint8_t>((rawTotal >> 8) & 0xFFu),
            static_cast<uint8_t>((rawTotal >> 16) & 0xFFu),
            static_cast<uint8_t>((rawTotal >> 24) & 0xFFu),
        };
        if (!gatt_.notifyCphLog(beginPkt, sizeof(beginPkt))) {
          logTxAbort();
          return;
        }
        sendNextLogChunk(nowMs);
        return;
      }

      // Compression didn't shrink the payload; send raw bytes using legacy 0x10.
      logTx_.compBuf.swap(rawBuf);
      logTx_.compressed = false;
      logTx_.compOff = 0;
      total = logTx_.compBuf.size();
    }

    logTx_.active = true;
    const uint8_t beginPkt[5] = {
        0x10u,
        static_cast<uint8_t>(total & 0xFFu),
        static_cast<uint8_t>((total >> 8) & 0xFFu),
        static_cast<uint8_t>((total >> 16) & 0xFFu),
        static_cast<uint8_t>((total >> 24) & 0xFFu),
    };
    if (!gatt_.notifyCphLog(beginPkt, sizeof(beginPkt))) {
      logTxAbort();
      return;
    }
    sendNextLogChunk(nowMs);
  }

  BleGattServer &gatt_;
  EngineCallbacks cb_{};
  const char *bridgeLogPath_;
  const char *bledLogPath_;
  const char *daemonLogPath_;
  const char *shimJsonPath_;
  const char *muxLogPath_;
  const char *bootLogPath_;

  uint64_t currentTickMs_ = 0;
  bool connected_ = false;
  uint64_t connSinceMs_ = 0;
  bool hudInfoOk_ = false;
  uint64_t hudInfoOkMs_ = 0;
  bool h50RxSeen_ = false;
  bool subH50_ = false;
  uint64_t subH50SinceMs_ = 0;
  bool subCph_ = false;
  bool subCphLog_ = false;
  bool cphForceNotify_ = false;
  bool debugEnabled_ = false;
  bool liveActivityEnabled_ = true;
  bool cameraAlertsEnabled_ = false;
  bool wakeBeaconRequested_ = false;

  bool vmUnsubWatchdogActive_ = false;
  uint64_t vmUnsubWatchdogMs_ = 0;

  vmhud::H50ReplyQueue<8> h50ReplyQueue_{};
  vmhud::H50Receiver<vmhud::kH50MaxFrameBytes> rxH50_{};

  uint8_t postedLimit_ = 0;
  uint8_t h50StickySign1_ = vmhud::kSignNone;
  uint8_t h50StickySign2_ = vmhud::kSignNone;
  uint16_t currentSpeed_ = 0;
  uint64_t lastSpeedRxMs_ = 0;
  uint8_t upcomingSignCode_ = vmhud::kSignNone;
  uint16_t upcomingSignDist_ = 0;
  uint8_t upcomingSign2Code_ = vmhud::kSignNone;
  uint16_t upcomingSign2Dist_ = 0;
  uint8_t nextLimit_ = 0;
  uint16_t nextDist_ = 0;
  bool nextResetReq_ = false;
  bool overClearReq_ = false;

  bool pendingNavActive_ = false;
  uint8_t pendingNavIcon_ = 0;
  uint32_t pendingNavDist_ = 0;
  char pendingNavRoad_[kMaxRoadBytes + 1]{};
  bool navDirty_ = false;
  bool navOffReq_ = false;

  bool navGuiding_ = false;
  uint8_t navIcon_ = 0;
  uint32_t navDist_ = 0;
  char navRoad_[kMaxRoadBytes + 1]{};
  bool lastNavEmitted_ = false;
  uint8_t lastEmitNavIcon_ = 0;
  uint32_t lastEmitNavDist_ = 0xFFFFFFFFu;
  char lastEmitNavRoad_[kMaxRoadBytes + 1]{};
  uint64_t lastNavEmitMs_ = 0;

  bool pendingLaneActive_ = false;
  vmhud::H50LaneInfo pendingLane_{};
  bool laneDirty_ = false;
  bool laneOffReq_ = false;
  bool laneActive_ = false;
  bool lastLaneEmitted_ = false;
  uint8_t lastEmitLane_[8]{};
  uint64_t lastLaneEmitMs_ = 0;

  uint8_t lastEmittedLimit_ = 0;
  uint64_t lastSplimEmitMs_ = 0;

  bool hudOverspeed_ = false;
  bool lastEmittedOver_ = false;
  uint64_t lastOverEmitMs_ = 0;

  uint8_t overTol_ = 0;
  bool canOverActive_ = false;
  bool canOverspeed_ = false;
  int16_t canSpeedKmh_ = -1;
  uint64_t lastCanSpeedMs_ = 0;

  OsdSnapshot lastOsdSnap_{};
  bool osdSnapInit_ = false;
  uint32_t osdSeq_ = 1u;

  uint32_t nextAlertId_ = 1;
  uint8_t latchedNextLimit_ = 0;
  uint64_t nextAbsentSinceMs_ = 0;
  bool lastNextEmitted_ = false;
  uint64_t lastNextEmitMs_ = 0;
  uint16_t lastNextEmitDist_ = 0xFFFFu;

  vmhud::CphTelemetryState lastCphBuilt_{};
  vmhud::CphTelemetryState lastCphNotified_{};
  uint8_t lastCphWire_[vmhud::kCphMaxFrameBytes]{};
  size_t lastCphWireLen_ = 0;
  bool cphWireInit_ = false;

  struct H50LogState {
    bool     splimInit = false;
    uint8_t  postedLimit = 0;
    uint8_t  stickySign1 = 0;
    uint8_t  stickySign2 = 0;
    bool     upInit = false;
    uint8_t  nextLimit = 0;
    uint16_t nextDist = 0;
    uint8_t  upSign = 0;
    uint16_t upDist = 0;
    uint8_t  upSign2 = 0;
    uint16_t upDist2 = 0;
    bool     navInit = false;
    bool     navActive = false;
    uint8_t  navIcon = 0;
    uint32_t navDist = 0;
    char     navRoad[kMaxRoadBytes + 1]{};
    bool     laneInit = false;
    bool     laneActive = false;
    uint8_t  laneOem[8]{};
  } h50Log_{};

  LogTransfer logTx_{};
};

}  // namespace vmhud_ble
