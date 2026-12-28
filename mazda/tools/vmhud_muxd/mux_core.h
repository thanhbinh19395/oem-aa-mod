// SPDX-License-Identifier: AGPL-3.0-or-later
// Hardware-independent TI WL1283 UART HCI multiplexer core for vmhud_muxd.
// Zero dynamic allocation in the packet hot path; strictly prioritizes Mazda
// OEM bds (Classic BT / CarPlay) while exposing event-driven LE to vmhud_bled.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "common/vmhud_mux_ipc.h"

namespace vmhud_mux {

// Standard H4 packet types + TI HCILL single-byte sleep protocol.
static constexpr uint8_t kH4Cmd   = 0x01;
static constexpr uint8_t kH4Acl   = 0x02;
static constexpr uint8_t kH4Sco   = 0x03;
static constexpr uint8_t kH4Event = 0x04;

inline bool isHcillByte(uint8_t b) {
  return (b & 0xFCu) == 0x30u;  // 0x30..0x33
}

// HCI & TI WL1283 vendor-specific opcodes (verified against Mazda CMU150).
static constexpr uint16_t kOpDisconnect      = 0x0406;
static constexpr uint16_t kOpSetEventMask    = 0x0C01;
static constexpr uint16_t kOpReset           = 0x0C03;
static constexpr uint16_t kOpReadLocalVer    = 0x1001;
static constexpr uint16_t kOpReadBufferSize  = 0x1005;
static constexpr uint16_t kOpReadBdAddr      = 0x1009;
static constexpr uint16_t kOpLeReadBufSize   = 0x2002;
static constexpr uint16_t kOpLeSetAdvEnable  = 0x200A;
static constexpr uint16_t kOpLeSetScanEnable = 0x200C;
static constexpr uint16_t kOpLeConnCancel    = 0x200E;
static constexpr uint16_t kOpTiVsLeEnable    = 0xFD5B;
static constexpr uint16_t kOpTiVsAvprEnable  = 0xFD92;
static constexpr uint16_t kOpTiVsBaudSwitch  = 0xFF36;

enum CmdOwner : uint8_t {
  kOwnerNone = 0,
  kOwnerBds  = 1,
  kOwnerLe   = 2,
  kOwnerMux  = 3,
};

struct MuxCallbacks {
  void *ctx = nullptr;
  void (*sendChip)(void *ctx, const uint8_t *data, size_t len) = nullptr;
  void (*sendBds)(void *ctx, const uint8_t *data, size_t len) = nullptr;
  void (*sendLeHci)(void *ctx, const uint8_t *pkt, size_t len) = nullptr;
  void (*sendLeEvent)(void *ctx, uint8_t evtType, uint8_t flags) = nullptr;
  void (*onChipBaudSwitch)(void *ctx, uint32_t newBaud) = nullptr;
  void (*onBdsReady)(void *ctx) = nullptr;
  void (*onLog)(void *ctx, const char *msg) = nullptr;
};

struct MuxStats {
  uint64_t chipRxPkts = 0;
  uint64_t bdsTxPkts = 0;
  uint64_t leTxPkts = 0;
  uint64_t leDropPkts = 0;
  uint64_t hcillRx = 0;
  uint64_t hcillTx = 0;
  uint64_t bdsResets = 0;
  uint64_t leYields = 0;
  uint64_t bdsCmdTimeouts = 0;
  uint64_t leCmdTimeouts = 0;
  uint64_t muxCmdTimeouts = 0;
  uint32_t chipBaud = 115200;
  int      leHandle = -1;
  int      bdsReady = 0;
  int      leReady = 0;
  int      leOn = 0;
  int      avpr = 0;
  bool     leClientConnected = false;
};

// Streaming H4 + HCILL framer (zero dynamic allocation).
class H4Framer {
 public:
  static constexpr size_t kMaxPktBytes = 1040u;  // 1 + 4 + up to 1024 ACL payload

  void reset() {
    state_ = 0;
    pos_ = 0;
    need_ = 0;
  }

  template <typename Fn>
  void feed(const uint8_t *data, size_t len, bool allowHcill, Fn &&onPkt) {
    if (!data || len == 0) return;
    size_t off = 0;
    while (off < len) {
      if (state_ == 0) {
        const uint8_t b = data[off++];
        if (allowHcill && isHcillByte(b)) {
          onPkt(&b, 1u);
          continue;
        }
        if (b == kH4Cmd || b == kH4Sco) {
          buf_[0] = b;
          pos_ = 1u;
          need_ = 4u;  // type + 3-byte header
          state_ = 1;
        } else if (b == kH4Acl) {
          buf_[0] = b;
          pos_ = 1u;
          need_ = 5u;  // type + 4-byte header
          state_ = 1;
        } else if (b == kH4Event) {
          buf_[0] = b;
          pos_ = 1u;
          need_ = 3u;  // type + 2-byte header
          state_ = 1;
        }
        continue;
      }

      const size_t avail = len - off;
      const size_t rem = (need_ > pos_) ? (need_ - pos_) : 0u;
      if (rem == 0u || pos_ + rem > kMaxPktBytes) {
        reset();
        continue;
      }
      const size_t take = (avail < rem) ? avail : rem;
      memcpy(buf_ + pos_, data + off, take);
      pos_ += take;
      off += take;

      if (state_ == 1 && pos_ == need_) {
        size_t plen = 0;
        const uint8_t t = buf_[0];
        if (t == kH4Cmd || t == kH4Sco) {
          plen = buf_[3];
        } else if (t == kH4Event) {
          plen = buf_[2];
        } else if (t == kH4Acl) {
          plen = static_cast<size_t>(buf_[3]) | (static_cast<size_t>(buf_[4]) << 8);
        }
        if (pos_ + plen > kMaxPktBytes) {
          reset();
        } else if (plen == 0) {
          const size_t pktLen = pos_;
          uint8_t copy[kMaxPktBytes];
          memcpy(copy, buf_, pktLen);
          reset();
          onPkt(copy, pktLen);
        } else {
          need_ = pos_ + plen;
          state_ = 2;
        }
      } else if (state_ == 2 && pos_ == need_) {
        const size_t pktLen = pos_;
        uint8_t copy[kMaxPktBytes];
        memcpy(copy, buf_, pktLen);
        reset();
        onPkt(copy, pktLen);
      }
    }
  }

 private:
  uint8_t state_ = 0;
  size_t  pos_ = 0;
  size_t  need_ = 0;
  uint8_t buf_[kMaxPktBytes]{};
};

class MuxCore {
 public:
  static constexpr uint64_t kCmdTimeoutMs    = 4000ull;
  static constexpr uint64_t kAvprHoldMaxMs   = 1500ull;
  static constexpr size_t   kQueueCap        = 16u;
  static constexpr size_t   kMaxCmdBytes     = 260u;

  explicit MuxCore(uint32_t initialBaud = 115200u, uint64_t leDelayMs = 5000ull)
      : leDelayMs_(leDelayMs) {
    stats_.chipBaud = initialBaud;
  }

  void setCallbacks(const MuxCallbacks &cb) { cb_ = cb; }
  const MuxStats &stats() const { return stats_; }

  void setLeClientConnected(bool connected, uint64_t nowMs) {
    const bool was = stats_.leClientConnected;
    stats_.leClientConnected = connected;
    if (connected) {
      if (stats_.leReady) {
        notifyLeEvent(VMHUD_MUX_EVT_LE_READY, stats_.leOn ? 1u : 0u);
      } else {
        notifyLeEvent(VMHUD_MUX_EVT_LE_YIELD,
                      stats_.avpr ? VMHUD_YIELD_AVPR : VMHUD_YIELD_BDS_INIT);
      }
    } else if (was) {
      // LE client disconnected/crashed: drop any queued commands from the dead
      // client and clean up leftover LE state on the chip without touching bds!
      leCmdQ_.clear();
      if (stats_.leOn || stats_.leHandle >= 0 || inFlightOwner_ == kOwnerLe) {
        queueLeTeardown();
        pumpCmds(nowMs);
      }
    }
  }

  void onBdsReadyFlagSeen(uint64_t nowMs) {
    if (stats_.bdsReady) return;
    stats_.bdsReady = 1;
    bdsReadyAtMs_ = nowMs;
    logf("bds ready flag seen");
    if (cb_.onBdsReady) cb_.onBdsReady(cb_.ctx);
    evaluateLeReady(nowMs);
  }

  void feedChipBytes(const uint8_t *data, size_t len, uint64_t nowMs) {
    chipFramer_.feed(data, len, true, [this, nowMs](const uint8_t *pkt, size_t plen) {
      handleChipPacket(pkt, plen, nowMs);
    });
  }

  void feedBdsBytes(const uint8_t *data, size_t len, uint64_t nowMs) {
    bdsFramer_.feed(data, len, true, [this, nowMs](const uint8_t *pkt, size_t plen) {
      handleBdsPacket(pkt, plen, nowMs);
    });
  }

  // Receive one framed H4 packet from @vmhud_le (SOCK_SEQPACKET).
  void onLeHciPacket(const uint8_t *pkt, size_t len, uint64_t nowMs) {
    if (!pkt || len < 1u) return;
    if (!stats_.leReady) {
      ++stats_.leDropPkts;
      return;
    }

    if (pkt[0] == kH4Cmd) {
      if (len < 4u || len > kMaxCmdBytes || (4u + static_cast<size_t>(pkt[3])) != len) {
        ++stats_.leDropPkts;
        return;
      }
      const uint16_t op = le16(pkt + 1);
      if (!isLeCommandAllowed(op, pkt, len)) {
        ++stats_.leDropPkts;
        // Return HCI Command Complete with Command Disallowed (0x0C) so LE doesn't stall.
        uint8_t cc[7] = {kH4Event, 0x0E, 0x04, 0x01, pkt[1], pkt[2], 0x0C};
        sendLeHci(cc, sizeof(cc));
        return;
      }
      if (!leCmdQ_.push(pkt, len)) {
        ++stats_.leDropPkts;
        return;
      }
      pumpCmds(nowMs);
      return;
    }

    if (pkt[0] == kH4Acl) {
      if (len < 5u || (5u + static_cast<size_t>(le16(pkt + 3))) != len || stats_.leHandle < 0) {
        ++stats_.leDropPkts;
        return;
      }
      const uint16_t h = le16(pkt + 1) & 0x0FFFu;
      if (static_cast<int>(h) != stats_.leHandle) {
        ++stats_.leDropPkts;
        return;
      }
      ++stats_.leTxPkts;
      sendChip(pkt, len);
      return;
    }

    ++stats_.leDropPkts;
  }

  void tick(uint64_t nowMs) {
    // 1. Check in-flight command timeout so bds can never deadlock.
    if (inFlightOwner_ != kOwnerNone && elapsed(nowMs, inFlightSinceMs_) >= kCmdTimeoutMs) {
      if (inFlightOwner_ == kOwnerBds) {
        ++stats_.bdsCmdTimeouts;
        logf("bds cmd timeout");
      } else if (inFlightOwner_ == kOwnerLe) {
        ++stats_.leCmdTimeouts;
        logf("LE cmd timeout");
      } else if (inFlightOwner_ == kOwnerMux) {
        ++stats_.muxCmdTimeouts;
        logf("mux cmd timeout");
      }
      inFlightOwner_ = kOwnerNone;
      inFlightOpcode_ = 0;
      if (cmdCredits_ == 0) cmdCredits_ = 1;
    }

    // 2. Release held bds AVPR command once mux teardown finishes (or 1.5s safety cap).
    if (avprHeld_) {
      const bool teardownDone = muxCmdQ_.empty() && (inFlightOwner_ != kOwnerMux);
      const bool timedOut = elapsed(nowMs, avprHeldSinceMs_) >= kAvprHoldMaxMs;
      if (teardownDone || timedOut) {
        releaseHeldAvpr(nowMs);
      }
    }

    // 3. Evaluate LE delay window after bds_ready_flag.
    evaluateLeReady(nowMs);

    // 4. Pump queued commands (strict priority: mux teardown > bds > LE).
    pumpCmds(nowMs);
  }

  int nextPollTimeoutMs(uint64_t nowMs) const {
    if (avprHeld_ || inFlightOwner_ != kOwnerNone) {
      return 100;
    }
    if (stats_.bdsReady && !stats_.leReady && !stats_.avpr) {
      const uint64_t el = elapsed(nowMs, bdsReadyAtMs_);
      if (el < leDelayMs_) {
        const uint64_t rem = leDelayMs_ - el;
        return static_cast<int>((rem < 250ull) ? rem : 250ull);
      }
    }
    return 1000;
  }

  size_t formatStatsJson(char *out, size_t cap, uint64_t upSec) const {
    if (!out || cap == 0) return 0;
    int n = snprintf(
        out, cap,
        "{\"mux\":\"vmhud_muxd\",\"up_s\":%llu,\"chip_rx\":%llu,\"bds_tx\":%llu,"
        "\"le_tx\":%llu,\"le_drop\":%llu,\"le_handle\":%d,\"le_client\":%s,"
        "\"hcill_rx\":%llu,\"hcill_tx\":%llu,\"bds_resets\":%llu,\"le_yields\":%llu,"
        "\"bds_cmd_timeout\":%llu,\"le_cmd_timeout\":%llu,\"chip_baud\":%u,"
        "\"bds_ready\":%d,\"le_ready\":%d,\"avpr\":%d,\"le_on\":%d}",
        static_cast<unsigned long long>(upSec),
        static_cast<unsigned long long>(stats_.chipRxPkts),
        static_cast<unsigned long long>(stats_.bdsTxPkts),
        static_cast<unsigned long long>(stats_.leTxPkts),
        static_cast<unsigned long long>(stats_.leDropPkts),
        stats_.leHandle,
        stats_.leClientConnected ? "true" : "false",
        static_cast<unsigned long long>(stats_.hcillRx),
        static_cast<unsigned long long>(stats_.hcillTx),
        static_cast<unsigned long long>(stats_.bdsResets),
        static_cast<unsigned long long>(stats_.leYields),
        static_cast<unsigned long long>(stats_.bdsCmdTimeouts),
        static_cast<unsigned long long>(stats_.leCmdTimeouts),
        static_cast<unsigned>(stats_.chipBaud),
        stats_.bdsReady,
        stats_.leReady,
        stats_.avpr,
        stats_.leOn);
    if (n <= 0) return 0;
    return (static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : (cap - 1u);
  }

 private:
  struct CmdQueue {
    struct Entry {
      uint8_t data[kMaxCmdBytes]{};
      size_t  len = 0;
    };
    Entry  items[kQueueCap]{};
    size_t head = 0;
    size_t tail = 0;
    size_t count = 0;

    bool empty() const { return count == 0; }
    void clear() { head = tail = count = 0; }

    bool push(const uint8_t *d, size_t n) {
      if (count >= kQueueCap || !d || n == 0 || n > kMaxCmdBytes) return false;
      memcpy(items[tail].data, d, n);
      items[tail].len = n;
      tail = (tail + 1u) % kQueueCap;
      ++count;
      return true;
    }

    bool pushFront(const uint8_t *d, size_t n) {
      if (count >= kQueueCap || !d || n == 0 || n > kMaxCmdBytes) return false;
      head = (head + kQueueCap - 1u) % kQueueCap;
      memcpy(items[head].data, d, n);
      items[head].len = n;
      ++count;
      return true;
    }

    const Entry *front() const {
      return (count > 0) ? &items[head] : nullptr;
    }

    void pop() {
      if (count == 0) return;
      head = (head + 1u) % kQueueCap;
      --count;
    }
  };

  static uint16_t le16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
  }
  static uint32_t le32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
  }
  static uint64_t elapsed(uint64_t now, uint64_t ts) {
    return (now >= ts) ? (now - ts) : 0ull;
  }

  void logf(const char *msg) {
    if (cb_.onLog && msg) cb_.onLog(cb_.ctx, msg);
  }
  void sendChip(const uint8_t *d, size_t n) {
    if (cb_.sendChip && d && n > 0) cb_.sendChip(cb_.ctx, d, n);
  }
  void sendBds(const uint8_t *d, size_t n) {
    if (cb_.sendBds && d && n > 0) cb_.sendBds(cb_.ctx, d, n);
  }
  void sendLeHci(const uint8_t *d, size_t n) {
    if (cb_.sendLeHci && stats_.leClientConnected && d && n > 0) {
      cb_.sendLeHci(cb_.ctx, d, n);
    }
  }
  void notifyLeEvent(uint8_t evtType, uint8_t flags) {
    if (cb_.sendLeEvent && stats_.leClientConnected) {
      cb_.sendLeEvent(cb_.ctx, evtType, flags);
    }
  }

  bool isLeCommandAllowed(uint16_t op, const uint8_t *pkt, size_t len) const {
    const uint8_t ogf = static_cast<uint8_t>((op >> 10) & 0x3Fu);
    if (ogf == 0x08u) return true;  // All LE Controller commands (0x2000..0x20FF)
    if (op == kOpTiVsLeEnable) return true;
    if (op == kOpReadLocalVer || op == kOpReadBdAddr) return true;
    if (op == kOpDisconnect && len >= 6u && stats_.leHandle >= 0) {
      const uint16_t h = le16(pkt + 4) & 0x0FFFu;
      return static_cast<int>(h) == stats_.leHandle;
    }
    return false;
  }

  void yieldLe(uint8_t reason) {
    const bool wasReady = (stats_.leReady != 0);
    stats_.leReady = 0;
    leCmdQ_.clear();
    if (wasReady) {
      ++stats_.leYields;
      notifyLeEvent(VMHUD_MUX_EVT_LE_YIELD, reason);
    }
  }

  void queueLeTeardown() {
    // 1. Disable advertising
    static const uint8_t kAdvOff[5] = {kH4Cmd, 0x0A, 0x20, 0x01, 0x00};
    (void)muxCmdQ_.push(kAdvOff, sizeof(kAdvOff));
    // 2. Disable scanning
    static const uint8_t kScanOff[6] = {kH4Cmd, 0x0C, 0x20, 0x02, 0x00, 0x00};
    (void)muxCmdQ_.push(kScanOff, sizeof(kScanOff));
    // 3. Disconnect active LE link if any
    if (stats_.leHandle >= 0) {
      const uint16_t h = static_cast<uint16_t>(stats_.leHandle);
      const uint8_t disc[7] = {
          kH4Cmd, 0x06, 0x04, 0x03,
          static_cast<uint8_t>(h & 0xFFu),
          static_cast<uint8_t>((h >> 8) & 0xFFu),
          0x13u,
      };
      (void)muxCmdQ_.push(disc, sizeof(disc));
    }
    // 4. Disable TI WL1283 LE subsystem (0xFD5B: enable=0, load=0)
    static const uint8_t kLeOff[6] = {kH4Cmd, 0x5B, 0xFD, 0x02, 0x00, 0x00};
    (void)muxCmdQ_.push(kLeOff, sizeof(kLeOff));
  }

  void releaseHeldAvpr(uint64_t nowMs) {
    if (!avprHeld_) return;
    avprHeld_ = false;
    logf("LE torn down, releasing bds AVPR command");
    if (!bdsCmdQ_.pushFront(avprHeldBuf_, avprHeldLen_)) {
      ++stats_.bdsTxPkts;
      sendChip(avprHeldBuf_, avprHeldLen_);
    }
    avprHeldLen_ = 0;
    pumpCmds(nowMs);
  }

  void evaluateLeReady(uint64_t nowMs) {
    if (stats_.leReady) return;
    if (!stats_.bdsReady || stats_.avpr || avprHeld_) return;
    if (elapsed(nowMs, bdsReadyAtMs_) < leDelayMs_) return;
    stats_.leReady = 1;
    logf("LE available");
    notifyLeEvent(VMHUD_MUX_EVT_LE_READY, stats_.leOn ? 1u : 0u);
  }

  void handleBdsPacket(const uint8_t *pkt, size_t len, uint64_t nowMs) {
    if (len == 1u && isHcillByte(pkt[0])) {
      ++stats_.hcillTx;
      sendChip(pkt, 1u);
      return;
    }

    if (pkt[0] == kH4Cmd && len >= 4u) {
      uint8_t modBuf[kMaxCmdBytes];
      const uint8_t *sendPtr = pkt;
      const uint16_t op = le16(pkt + 1);

      if (op == kOpSetEventMask && len >= 12u) {
        // Merge LE Meta Event bit (bit 61 -> byte 7 bit 5 = 0x20) so WL1283 emits 0x3E.
        memcpy(modBuf, pkt, len);
        modBuf[11] |= 0x20u;
        sendPtr = modBuf;
      } else if (op == kOpReset) {
        ++stats_.bdsResets;
        stats_.leHandle = -1;
        stats_.leOn = 0;
        stats_.avpr = 0;
        avprHeld_ = false;
        muxCmdQ_.clear();
        yieldLe(VMHUD_YIELD_BDS_RESET);
        if (stats_.bdsReady) {
          bdsReadyAtMs_ = nowMs;  // Re-apply brief settle delay after bds HCI_Reset
        }
        logf("bds HCI_Reset");
      } else if (op == kOpTiVsBaudSwitch && len >= 8u) {
        pendingBaud_ = le32(pkt + 4);
      } else if (op == kOpTiVsAvprEnable && len >= 5u) {
        const bool enable = (pkt[4] != 0);
        if (enable) {
          stats_.avpr = 1;
          const bool leInFlight = (inFlightOwner_ == kOwnerLe);
          const bool needTeardown = (stats_.leOn != 0 || stats_.leHandle >= 0 || leInFlight);
          yieldLe(VMHUD_YIELD_AVPR);
          if (needTeardown && !avprHeld_ && len <= sizeof(avprHeldBuf_)) {
            logf("bds enables AVPR: LE yields first");
            memcpy(avprHeldBuf_, pkt, len);
            avprHeldLen_ = len;
            avprHeld_ = true;
            avprHeldSinceMs_ = nowMs;
            queueLeTeardown();
            pumpCmds(nowMs);
            return;
          }
        } else if (stats_.avpr) {
          logf("bds disabling AVPR: waiting for chip CC");
        }
      }

      if (bdsCmdQ_.push(sendPtr, len)) {
        pumpCmds(nowMs);
      } else {
        // Never drop bds commands: send directly as emergency fallback.
        ++stats_.bdsTxPkts;
        sendChip(sendPtr, len);
      }
      return;
    }

    // ACL / SCO from bds pass straight through to chip.
    ++stats_.bdsTxPkts;
    sendChip(pkt, len);
  }

  void handleChipPacket(const uint8_t *pkt, size_t len, uint64_t nowMs) {
    if (len == 1u && isHcillByte(pkt[0])) {
      ++stats_.hcillRx;
      sendBds(pkt, 1u);
      return;
    }
    ++stats_.chipRxPkts;

    if (pkt[0] == kH4Acl && len >= 5u) {
      const uint16_t h = le16(pkt + 1) & 0x0FFFu;
      if (stats_.leHandle >= 0 && static_cast<int>(h) == stats_.leHandle) {
        sendLeHci(pkt, len);
      } else {
        sendBds(pkt, len);
      }
      return;
    }

    if (pkt[0] == kH4Sco) {
      sendBds(pkt, len);
      return;
    }

    if (pkt[0] == kH4Event && len >= 3u) {
      handleChipEvent(pkt, len, nowMs);
      return;
    }

    sendBds(pkt, len);
  }

  void handleChipEvent(const uint8_t *pkt, size_t len, uint64_t nowMs) {
    const uint8_t evt = pkt[1];
    const uint8_t plen = pkt[2];

    // 1. Command Complete (0x0E)
    if (evt == 0x0E && plen >= 3u && len >= 6u) {
      const uint8_t numPkts = pkt[3];
      const uint16_t op = le16(pkt + 4);
      const uint8_t status = (len >= 7u) ? pkt[6] : 0x00u;
      if (numPkts > 0) cmdCredits_ = numPkts;

      if (op == 0x0000u) {
        // Unsolicited HCI NOP credit update — must not complete an in-flight command.
        sendBds(pkt, len);
        pumpCmds(nowMs);
        return;
      }

      CmdOwner owner = kOwnerBds;
      if (inFlightOwner_ != kOwnerNone && op == inFlightOpcode_) {
        owner = inFlightOwner_;
        inFlightOwner_ = kOwnerNone;
        inFlightOpcode_ = 0;
      }

      if (op == kOpTiVsLeEnable && (status == 0x00u || status == 0x0Cu)) {
        stats_.leOn = lastLeEnableArg_ ? 1 : 0;
        if (!lastLeEnableArg_) {
          stats_.leHandle = -1;
        }
      }

      if (owner == kOwnerBds) {
        sendBds(pkt, len);
        if (op == kOpTiVsBaudSwitch && status == 0x00u && pendingBaud_ != 0u) {
          const uint32_t nb = pendingBaud_;
          pendingBaud_ = 0;
          stats_.chipBaud = nb;
          if (cb_.onChipBaudSwitch) cb_.onChipBaudSwitch(cb_.ctx, nb);
        }
        if (op == kOpTiVsAvprEnable) {
          stats_.avpr = lastAvprEnableArg_ ? 1 : 0;
          if (!stats_.avpr) {
            logf("bds disabled AVPR: LE may run again");
            evaluateLeReady(nowMs);
          }
        }
      } else if (owner == kOwnerLe) {
        sendLeHci(pkt, len);
      } else if (owner == kOwnerMux) {
        if (avprHeld_ && muxCmdQ_.empty()) {
          releaseHeldAvpr(nowMs);
        }
      }
      pumpCmds(nowMs);
      return;
    }

    // 2. Command Status (0x0F)
    if (evt == 0x0F && plen >= 4u && len >= 7u) {
      const uint8_t numPkts = pkt[4];
      const uint16_t op = le16(pkt + 5);
      if (numPkts > 0) cmdCredits_ = numPkts;

      CmdOwner owner = kOwnerBds;
      if (inFlightOwner_ != kOwnerNone && op == inFlightOpcode_) {
        owner = inFlightOwner_;
        inFlightOwner_ = kOwnerNone;
        inFlightOpcode_ = 0;
      }

      if (owner == kOwnerBds) {
        sendBds(pkt, len);
      } else if (owner == kOwnerLe) {
        sendLeHci(pkt, len);
      } else if (owner == kOwnerMux) {
        if (avprHeld_ && muxCmdQ_.empty()) {
          releaseHeldAvpr(nowMs);
        }
      }
      pumpCmds(nowMs);
      return;
    }

    // 3. Number of Completed Packets (0x13) — split by handle!
    if (evt == 0x13 && plen >= 1u && len >= 4u) {
      if (stats_.leHandle < 0) {
        sendBds(pkt, len);
        return;
      }
      const uint8_t numH = pkt[3];
      uint8_t bdsBuf[260];
      uint8_t leBuf[260];
      uint8_t bdsCnt = 0;
      uint8_t leCnt = 0;
      size_t bdsPos = 4u;
      size_t lePos = 4u;

      for (uint8_t i = 0; i < numH && (4u + i * 4u + 4u) <= len; ++i) {
        const uint8_t *entry = pkt + 4u + i * 4u;
        const uint16_t h = le16(entry) & 0x0FFFu;
        if (static_cast<int>(h) == stats_.leHandle) {
          if (lePos + 4u <= sizeof(leBuf)) {
            memcpy(leBuf + lePos, entry, 4u);
            lePos += 4u;
            ++leCnt;
          }
        } else {
          if (bdsPos + 4u <= sizeof(bdsBuf)) {
            memcpy(bdsBuf + bdsPos, entry, 4u);
            bdsPos += 4u;
            ++bdsCnt;
          }
        }
      }

      if (bdsCnt > 0) {
        bdsBuf[0] = kH4Event;
        bdsBuf[1] = 0x13;
        bdsBuf[2] = static_cast<uint8_t>(1u + bdsCnt * 4u);
        bdsBuf[3] = bdsCnt;
        sendBds(bdsBuf, bdsPos);
      }
      if (leCnt > 0) {
        leBuf[0] = kH4Event;
        leBuf[1] = 0x13;
        leBuf[2] = static_cast<uint8_t>(1u + leCnt * 4u);
        leBuf[3] = leCnt;
        sendLeHci(leBuf, lePos);
      }
      return;
    }

    // 4. LE Meta Event (0x3E) — route exclusively to LE client!
    if (evt == 0x3E && plen >= 1u && len >= 4u) {
      const uint8_t sub = pkt[3];
      if ((sub == 0x01u || sub == 0x0Au) && len >= 7u && pkt[4] == 0x00u) {
        stats_.leHandle = static_cast<int>(le16(pkt + 5) & 0x0FFFu);
      }
      sendLeHci(pkt, len);
      return;
    }

    // 5. Disconnection Complete (0x05) — route LE handle to LE, Classic to bds.
    if (evt == 0x05 && plen >= 4u && len >= 7u) {
      const uint16_t h = le16(pkt + 4) & 0x0FFFu;
      if (stats_.leHandle >= 0 && static_cast<int>(h) == stats_.leHandle) {
        if (pkt[3] == 0x00u) {
          stats_.leHandle = -1;
        }
        sendLeHci(pkt, len);
        return;
      }
      sendBds(pkt, len);
      return;
    }

    // All other HCI events go to bds.
    sendBds(pkt, len);
  }

  void pumpCmds(uint64_t nowMs) {
    if (inFlightOwner_ != kOwnerNone || cmdCredits_ == 0) return;

    // Priority 1: mux-internal LE teardown commands (before releasing held AVPR).
    if (!muxCmdQ_.empty()) {
      const auto *e = muxCmdQ_.front();
      sendCommandToChip(kOwnerMux, e->data, e->len, nowMs);
      muxCmdQ_.pop();
      return;
    }

    // Priority 2: bds (Mazda OEM Bluetooth / CarPlay) always beats LE.
    if (!bdsCmdQ_.empty()) {
      const auto *e = bdsCmdQ_.front();
      ++stats_.bdsTxPkts;
      sendCommandToChip(kOwnerBds, e->data, e->len, nowMs);
      bdsCmdQ_.pop();
      return;
    }

    // Priority 3: LE commands (only when LE is allowed).
    if (stats_.leReady && !leCmdQ_.empty()) {
      const auto *e = leCmdQ_.front();
      ++stats_.leTxPkts;
      sendCommandToChip(kOwnerLe, e->data, e->len, nowMs);
      leCmdQ_.pop();
      return;
    }
  }

  void sendCommandToChip(CmdOwner owner, const uint8_t *pkt, size_t len, uint64_t nowMs) {
    const uint16_t op = (len >= 3u) ? le16(pkt + 1) : 0u;
    if (op == kOpTiVsLeEnable && len >= 5u) {
      lastLeEnableArg_ = (pkt[4] != 0);
    } else if (op == kOpTiVsAvprEnable && len >= 5u) {
      lastAvprEnableArg_ = (pkt[4] != 0);
    }
    inFlightOwner_ = owner;
    inFlightOpcode_ = op;
    inFlightSinceMs_ = nowMs;
    if (cmdCredits_ > 0) --cmdCredits_;
    sendChip(pkt, len);
  }

  MuxCallbacks cb_{};
  MuxStats     stats_{};
  H4Framer     chipFramer_{};
  H4Framer     bdsFramer_{};

  CmdQueue     muxCmdQ_{};
  CmdQueue     bdsCmdQ_{};
  CmdQueue     leCmdQ_{};

  CmdOwner     inFlightOwner_ = kOwnerNone;
  uint16_t     inFlightOpcode_ = 0;
  uint64_t     inFlightSinceMs_ = 0;
  uint8_t      cmdCredits_ = 1u;

  uint32_t     pendingBaud_ = 0;
  bool         lastLeEnableArg_ = false;
  bool         lastAvprEnableArg_ = false;

  uint64_t     leDelayMs_ = 5000ull;
  uint64_t     bdsReadyAtMs_ = 0;

  bool         avprHeld_ = false;
  uint8_t      avprHeldBuf_[kMaxCmdBytes]{};
  size_t       avprHeldLen_ = 0;
  uint64_t     avprHeldSinceMs_ = 0;
};

}  // namespace vmhud_mux
