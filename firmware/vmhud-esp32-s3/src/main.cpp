// VietMap Live (iPhone) → H50 BLE HUD emulator (FFFF / 9ABC / 1234) →
//   1. USB CDC "SPLIM", "NEXTSPLIM", "OVER", "NAV", "NAV OFF" for Mazda CMU
//   2. GATT FFF8 / FFF9 compact 0xA7 telemetry + wakeup beacon for CarPlay Helper
// Supports Headless (ESP32-S3 Super Mini) and Display (LilyGO T-Display S3 or I2C OLED).
// Codec: lib/vmhud/h50_codec.h + lib/vmhud/cph_telemetry.h (AGPL-3.0).

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <atomic>
#include <mutex>
#include "mbedtls/aes.h"
#include "hud_codec.h"
#include "h50_codec.h"
#include "cph_telemetry.h"
#include "display_ui.h"
#include "rgb_led.h"
#include "tpms_client.h"

static constexpr uint8_t  kAdvInstHud           = 0;
static constexpr uint8_t  kAdvInstWake          = 1;
static constexpr uint32_t kVmUnsubGraceMs       = 1500;
static constexpr uint32_t kVmOrphanAclGraceMs   = 12000;
static constexpr uint32_t kH50ReplyRetryMs      = 40;
static constexpr uint8_t  kH50ReplyMaxAttempts  = 10;
static constexpr uint32_t kH50SubReadyFallbackMs = 2000;
static constexpr uint32_t kH50WriteReplyGraceMs = 150;
static constexpr uint32_t kWakePostReadyDelayMs = 500;
static constexpr uint32_t kWakeRotateMs         = 4000;
static constexpr uint32_t kSignDistStaleMs      = 3500;
static constexpr uint32_t kSpeedStaleMs         = 5000;
static constexpr uint32_t kNextSourceStaleMs    = 5000;
static constexpr uint32_t kNextClearDebounceMs  = 3000;
static constexpr uint32_t kNextReemitMs         = 1000;
static constexpr uint32_t kKeepaliveMs          = 2000;
static constexpr uint32_t kNavKeepaliveMs       = 1500;
static constexpr size_t   kMaxRoadBytes         = 192;

static String g_name     = "VIETMAP-HUD-H50";
static String g_model    = "H50";
static String g_hw       = "1.0.0";
static String g_fw       = "1.0.2";
static String g_protocol = "2.2.2";
static String g_sid      = "VMS3SM000001";

static Preferences g_store;
static std::mutex g_cfgMutex;
static std::mutex g_serialMutex;

static std::atomic<bool>     g_connected{false};
static std::atomic<bool>     g_hudInfoOk{false};
static std::atomic<uint32_t> g_hudInfoOkMs{0};
static std::atomic<uint32_t> g_connSinceMs{0};
static std::atomic<uint16_t> g_conn{BLE_HS_CONN_HANDLE_NONE};

static NimBLECharacteristic *g_h50 = nullptr;
static NimBLECharacteristic *g_cph = nullptr;
static NimBLECharacteristic *g_cphLog = nullptr;
static std::atomic<bool>     g_subH50{false};
static std::atomic<uint32_t> g_subH50SinceMs{0};
static std::atomic<bool>     g_h50RxSeen{false};
static std::atomic<bool>     g_subCph{false};
static std::atomic<bool>     g_subCphLog{false};
static std::atomic<uint16_t> g_cphConn{BLE_HS_CONN_HANDLE_NONE};
static std::atomic<bool>     g_cphForceNotify{false};
static std::atomic<bool>     g_cphLogCancelReq{false};

struct CphCtrlCmd {
  uint8_t  op  = 0;
  uint16_t arg = 0;
};
static std::mutex g_cphCmdMutex;
static CphCtrlCmd g_cphCmdQueue[8];
static uint8_t    g_cphCmdHead = 0;
static uint8_t    g_cphCmdTail = 0;

static std::atomic<bool>     g_vmUnsubWatchdogActive{false};
static std::atomic<uint32_t> g_vmUnsubWatchdogMs{0};

static std::mutex              g_h50ReplyMutex;
static vmhud::H50ReplyQueue<8> g_h50ReplyQueue;
static std::atomic<uint8_t>    g_h50StickySign1{0};
static std::atomic<uint8_t>    g_h50StickySign2{0};
static std::atomic<uint32_t> g_h50PktCount{0};
static std::atomic<uint8_t>  g_h50LastCmd{0};
static std::atomic<uint8_t>  g_h50LastLen{0};
static std::atomic<uint8_t>  g_h50HsMask{0};

static bool     g_wakeAdvRunning   = false;
static uint32_t g_lastWakeRotateMs = 0;
static uint32_t g_lastAdvCheckMs   = 0;

static vmhud::H50Receiver<vmhud::kH50MaxFrameBytes> g_rxH50;

// Speed limit, GPS speed, upcoming speed limit, and upcoming sign state (BLE -> loop()).
static std::atomic<uint8_t>  g_postedLimit{0};
static std::atomic<uint16_t> g_currentSpeed{0};
static std::atomic<uint32_t> g_lastSpeedRxMs{0};
static std::atomic<uint8_t>  g_upcomingSignCode{0};
static std::atomic<uint16_t> g_upcomingSignDist{0};
static std::atomic<uint8_t>  g_upcomingSign2Code{0};
static std::atomic<uint16_t> g_upcomingSign2Dist{0};
static std::atomic<uint32_t> g_upcomingSignRxMs{0};
static std::atomic<uint8_t>  g_nextLimit{0};
static std::atomic<uint16_t> g_nextDist{0};
static std::atomic<uint32_t> g_nextRxMs{0};
static std::atomic<bool>     g_nextResetReq{false};
static std::atomic<bool>     g_overClearReq{false};
static std::atomic<bool>     g_cphNotifiedResetReq{false};

// loop()-owned CarPlay Helper, overspeed, and upcoming speed-limit edge-trigger latch state.
static vmhud::CphTelemetryState g_lastCphBuiltState;
static vmhud::CphTelemetryState g_lastCphNotified;
static uint8_t  g_lastCphWire[vmhud::kCphMaxFrameBytes] = {0};
static size_t   g_lastCphWireLen   = 0;
static bool     g_cphWireInit      = false;
static bool     g_hudOverspeed     = false;
static bool     g_lastEmittedOver  = false;
static uint32_t g_lastOverEmitMs   = 0;
static uint32_t g_nextAlertId      = 0;
static uint8_t  g_latchedNextLimit = 0;
static uint32_t g_nextAbsentSinceMs = 0;
static uint32_t g_lastNextEmitMs   = 0;
static uint16_t g_lastNextEmitDist = 0xFFFFu;

#if VMHUD_HAS_DISPLAY
static std::mutex g_roadMutex;
static String g_currentRoad = "";
#endif

// H50 turn-by-turn navigation handoff (BLE task -> loop() task).
struct PendingNav {
  bool     active     = false;
  uint8_t  directIcon = 0;
  uint32_t distance   = 0;
  char     road[kMaxRoadBytes + 1] = {0};
};
static std::mutex g_navMutex;
static PendingNav g_pendingNav;
static std::atomic<bool>     g_navDirty{false};
static std::atomic<bool>     g_navOffReq{false};

// loop()-owned active nav state & dedup.
static bool     g_navGuiding      = false;
static uint8_t  g_navIcon         = 0;
static uint32_t g_navDist         = 0;
static char     g_navRoad[kMaxRoadBytes + 1] = {0};
static uint8_t  g_lastEmitNavIcon = 0;
static uint32_t g_lastEmitNavDist = 0xFFFFFFFFu;
static char     g_lastEmitNavRoad[kMaxRoadBytes + 1] = {0};
static uint32_t g_lastNavEmitMs   = 0;

// H50 lane guidance handoff (BLE task -> loop() task).
static std::mutex g_laneMutex;
static vmhud::H50LaneInfo g_pendingLane;
static std::atomic<bool>  g_laneDirty{false};
static std::atomic<bool>  g_laneOffReq{false};

// loop()-owned active lane state & dedup.
static bool     g_laneActive        = false;
static uint8_t  g_laneOem[8]        = {0};
static uint8_t  g_lastEmitLane[8]   = {0};
static bool     g_lastLaneEmitted   = false;
static uint32_t g_lastLaneEmitMs    = 0;

// Telemetry counters & CMU serial link state.
static std::atomic<uint32_t> g_camPktCount{0};
static std::atomic<uint32_t> g_navPktCount{0};
static std::atomic<uint32_t> g_hbPktCount{0};
static std::atomic<uint32_t> g_splimTxCount{0};
static std::atomic<uint32_t> g_lastSplimMs{0};

static std::atomic<bool>     g_cmuConnected{false};
static std::atomic<bool>     g_cmuDebugEnabled{false};
static std::atomic<bool>     g_liveActivityEnabled{false};
static std::atomic<uint8_t>  g_overTol{0};
static std::atomic<int8_t>   g_canOverState{-1};
static std::atomic<uint32_t> g_lastCmuRxMs{0};
static char   g_cmuRxBuf[320];
static size_t g_cmuRxLen = 0;
static bool   g_cmuRxDiscard = false;

static TpmsClient            g_tpms;
static uint32_t              g_lastOsdEmitMs = 0;
static char                  g_lastOsdLine[160] = {0};

static std::atomic<uint8_t>  g_lastEmittedLimit{0};
static std::atomic<bool>     g_splimForceEmit{false};
static uint32_t              g_lastKeepaliveMs = 0;
static std::atomic<bool>     g_displayDirty{true};
static uint32_t              g_lastDisplayMs = 0;

static void serialWriteLine(const char *line, size_t len) {
  std::lock_guard<std::mutex> guard(g_serialMutex);
  Serial.write(reinterpret_cast<const uint8_t *>(line), len);
}

// Unsigned wrap-safe elapsed time for timestamps that may be written from Core 0
// (NimBLE) or later within the same loop() tick after `now = millis()` was sampled.
// A timestamp slightly ahead of `now` (diff >= 0x80000000) is treated as 0 ms elapsed.
static inline uint32_t elapsedSince(uint32_t now, uint32_t ts) {
  const uint32_t diff = now - ts;
  return (diff < 0x80000000u) ? diff : 0u;
}

#ifdef VMHUD_SERIAL_DEBUG
static void debugLogf(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0) {
    size_t len = (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1;
    serialWriteLine(buf, len);
  }
}
#else
#define debugLogf(...) ((void)0)
#endif

static bool h50AesCbc(bool encrypt,
                      const uint8_t key[16],
                      const uint8_t iv[16],
                      const uint8_t *in,
                      uint8_t *out,
                      size_t len) {
  if (!key || !iv || !in || !out || len == 0 || (len % 16u) != 0) {
    return false;
  }
  uint8_t ivWork[16];
  memcpy(ivWork, iv, 16);
  mbedtls_aes_context ctx;
  mbedtls_aes_init(&ctx);
  int rc = encrypt ? mbedtls_aes_setkey_enc(&ctx, key, 128)
                   : mbedtls_aes_setkey_dec(&ctx, key, 128);
  if (rc == 0) {
    rc = mbedtls_aes_crypt_cbc(&ctx,
                               encrypt ? MBEDTLS_AES_ENCRYPT : MBEDTLS_AES_DECRYPT,
                               len, ivWork, in, out);
  }
  mbedtls_aes_free(&ctx);
  return rc == 0;
}

#if VMHUD_HAS_DISPLAY
static String textUtf8(const uint8_t *p, size_t n) {
  String value;
  value.reserve(n);
  for (size_t i = 0; i < n && p[i]; i++) {
    value += (char)p[i];
  }
  return value;
}
#endif

// Sanitize UTF-8 road name into single-line NUL-terminated buffer without
// splitting multi-byte UTF-8 sequences. Strips CR/LF/control chars and trims ends.
static void sanitizeRoadUtf8(const uint8_t *p, size_t n, char *out, size_t cap) {
  if (!out || cap == 0) return;
  size_t o = 0;
  if (p && n > 0) {
    for (size_t i = 0; i < n && p[i] && o + 1 < cap; ++i) {
      uint8_t c = p[i];
      if (c < 0x20 || c == 0x7F) {
        if (o > 0 && out[o - 1] != ' ') out[o++] = ' ';
      } else {
        out[o++] = (char)c;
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

static void emitNav(uint8_t icon, uint32_t distM, const char *road) {
  if (icon == 0 || icon > 60) return;
  if (distM > 999000u) distM = 999000u;
  char buf[kMaxRoadBytes + 48];
  int n;
  if (road && road[0]) {
    n = snprintf(buf, sizeof(buf), "NAV %u %lu %s\n",
                 (unsigned)icon, (unsigned long)distM, road);
  } else {
    n = snprintf(buf, sizeof(buf), "NAV %u %lu\n",
                 (unsigned)icon, (unsigned long)distM);
  }
  if (n <= 0 || (size_t)n >= sizeof(buf)) return;
  g_lastEmitNavIcon = icon;
  g_lastEmitNavDist = distM;
  strncpy(g_lastEmitNavRoad, road ? road : "", kMaxRoadBytes);
  g_lastEmitNavRoad[kMaxRoadBytes] = '\0';
  g_lastNavEmitMs = millis();
  serialWriteLine(buf, (size_t)n);
}

static void emitNavOff() {
  static const char kNavOff[] = "NAV OFF\n";
  g_lastEmitNavIcon = 0;
  g_lastEmitNavDist = 0xFFFFFFFFu;
  g_lastEmitNavRoad[0] = '\0';
  g_lastNavEmitMs = millis();
  serialWriteLine(kNavOff, sizeof(kNavOff) - 1);
}

static void emitLane(const uint8_t lanes[8]) {
  if (!lanes) return;
  for (int i = 0; i < 8; ++i) {
    if (lanes[i] > 70u) return;
  }
  char buf[64];
  int n = snprintf(buf, sizeof(buf), "LANE %u %u %u %u %u %u %u %u\n",
                   (unsigned)lanes[0], (unsigned)lanes[1],
                   (unsigned)lanes[2], (unsigned)lanes[3],
                   (unsigned)lanes[4], (unsigned)lanes[5],
                   (unsigned)lanes[6], (unsigned)lanes[7]);
  if (n <= 0 || (size_t)n >= sizeof(buf)) return;
  memcpy(g_lastEmitLane, lanes, sizeof(g_lastEmitLane));
  g_lastLaneEmitted = true;
  g_lastLaneEmitMs = millis();
  serialWriteLine(buf, (size_t)n);
}

static void emitLaneOff() {
  static const char kLaneOff[] = "LANE OFF\n";
  memset(g_lastEmitLane, 0, sizeof(g_lastEmitLane));
  g_lastLaneEmitted = false;
  g_lastLaneEmitMs = millis();
  serialWriteLine(kLaneOff, sizeof(kLaneOff) - 1);
}

static void emitSplim(uint8_t limit) {
  if (limit < 5 || limit > 200) return;
  char buf[24];
  int n = snprintf(buf, sizeof(buf), "SPLIM %u\n", (unsigned)limit);
  if (n <= 0 || (size_t)n >= sizeof(buf)) return;
  const uint32_t now = millis();
  g_lastEmittedLimit.store(limit, std::memory_order_relaxed);
  g_lastKeepaliveMs = now;
  g_lastSplimMs.store(now, std::memory_order_relaxed);
  g_splimTxCount.fetch_add(1, std::memory_order_relaxed);
  g_displayDirty.store(true, std::memory_order_relaxed);
  serialWriteLine(buf, (size_t)n);
}

static void emitOver(bool over) {
  static const char kOverOn[]  = "OVER 1\n";
  static const char kOverOff[] = "OVER 0\n";
  g_lastEmittedOver = over;
  g_lastOverEmitMs = millis();
  serialWriteLine(over ? kOverOn : kOverOff, sizeof(kOverOn) - 1);
}

static void emitNextSplim(uint32_t alertId, uint8_t limit, uint16_t distM) {
  if (alertId == 0 || limit < 5 || limit > 200) return;
  char buf[40];
  int n = snprintf(buf, sizeof(buf), "NEXTSPLIM %lu %u %u\n",
                   (unsigned long)alertId, (unsigned)limit, (unsigned)distM);
  if (n <= 0 || (size_t)n >= sizeof(buf)) return;
  g_lastNextEmitMs = millis();
  g_lastNextEmitDist = distM;
  serialWriteLine(buf, (size_t)n);
}

// Called strictly from loop() (Core 1) so H50 handshake notifications never race across cores.
static bool sendH50Reply(uint8_t cmd, uint32_t timestamp) {
  if (g_h50 == nullptr) return false;
  const uint16_t connHandle = g_conn.load(std::memory_order_relaxed);
  const bool canNotify = g_subH50.load(std::memory_order_relaxed) ||
                         g_h50RxSeen.load(std::memory_order_acquire);
  if (!g_connected.load(std::memory_order_relaxed) ||
      !canNotify ||
      connHandle == BLE_HS_CONN_HANDLE_NONE) {
    return false;
  }
  String payload;
  {
    std::lock_guard<std::mutex> guard(g_cfgMutex);
    if (cmd == vmhud::kH50CmdQuerySerial) {
      payload = g_sid;
    } else if (cmd == vmhud::kH50CmdQueryVersion) {
      payload = "V" + g_fw + "," + g_model + "," + g_hw + "," + g_protocol;
    } else if (cmd == vmhud::kH50CmdQueryObdVersion) {
      payload = "OBD1.0,1.0";
    } else {
      return false;
    }
  }
  uint8_t frame[vmhud::kH50MaxFrameBytes];
  const size_t n = vmhud::h50BuildEncryptedFrame(
      cmd, reinterpret_cast<const uint8_t *>(payload.c_str()), payload.length(),
      timestamp, frame, sizeof(frame), h50AesCbc, /*rxEndIdxMode=*/true);
  if (n == 0) {
    debugLogf("[H50] build reply 0x%02X failed\n", cmd);
    return false;
  }
  const uint16_t peerMtu = NimBLEDevice::getServer()->getPeerMTU(connHandle);
  const size_t maxChunk = (peerMtu > 23u) ? static_cast<size_t>(peerMtu - 3u) : 20u;
  for (size_t offset = 0; offset < n; offset += maxChunk) {
    const size_t chunk = (n - offset < maxChunk) ? (n - offset) : maxChunk;
    if (offset > 0) delay(4);
    bool sent = g_h50->notify(frame + offset, chunk, connHandle);
    if (!sent) {
      delay(6);
      sent = g_h50->notify(frame + offset, chunk, connHandle);
    }
    if (!sent) {
      debugLogf("[H50] notify 0x%02X failed\n", cmd);
      return false;
    }
  }
  debugLogf("[H50] TX reply 0x%02X (%u B) payload=\"%s\"\n", cmd, (unsigned)n, payload.c_str());
  if (cmd == vmhud::kH50CmdQueryObdVersion) {
    if (!g_hudInfoOk.load(std::memory_order_relaxed)) {
      g_hudInfoOkMs.store(millis(), std::memory_order_relaxed);
    }
    g_hudInfoOk.store(true, std::memory_order_release);
    g_displayDirty.store(true, std::memory_order_relaxed);
  }
  return true;
}

static void onH50Frame(const vmhud::H50Frame &frame) {
  debugLogf("[H50] RX cmd=0x%02X plen=%u\n", frame.command, (unsigned)frame.payloadSize);
  const uint32_t now = millis();
  g_h50RxSeen.store(true, std::memory_order_release);
  g_connSinceMs.store(now, std::memory_order_relaxed);
  g_h50PktCount.fetch_add(1, std::memory_order_relaxed);
  g_h50LastCmd.store(frame.command, std::memory_order_relaxed);
  g_h50LastLen.store(frame.payloadSize > 255u ? 255u : static_cast<uint8_t>(frame.payloadSize),
                     std::memory_order_relaxed);
  g_displayDirty.store(true, std::memory_order_relaxed);

  // 3-step initial handshake (0xFB -> 0xFC -> 0x24): queue FIFO reply for loop().
  if (frame.command == vmhud::kH50CmdQuerySerial ||
      frame.command == vmhud::kH50CmdQueryVersion ||
      frame.command == vmhud::kH50CmdQueryObdVersion) {
    const uint8_t bit = (frame.command == vmhud::kH50CmdQuerySerial) ? 1u
                      : (frame.command == vmhud::kH50CmdQueryVersion) ? 2u : 4u;
    g_h50HsMask.fetch_or(bit, std::memory_order_relaxed);
    {
      std::lock_guard<std::mutex> guard(g_h50ReplyMutex);
      if (!g_h50ReplyQueue.push(frame.command, frame.timestamp, now)) {
        debugLogf("[H50] reply queue full, dropping cmd=0x%02X\n", frame.command);
      }
    }
    return;
  }

  // Any valid H50 telemetry frame confirms the session is live (handles cached reconnects).
  if (!g_hudInfoOk.load(std::memory_order_relaxed)) {
    g_hudInfoOkMs.store(millis(), std::memory_order_relaxed);
    g_hudInfoOk.store(true, std::memory_order_release);
  }

  if (frame.command == vmhud::kH50CmdSpeedLimitAndStick) {
    vmhud::H50SpeedLimitState st;
    if (vmhud::h50ParseSpeedLimitAndStick(frame, st)) {
      g_camPktCount.fetch_add(1, std::memory_order_relaxed);
      const uint8_t lim = (st.currentSpeedLimit >= 5u && st.currentSpeedLimit <= 200u)
                              ? st.currentSpeedLimit
                              : 0u;
      g_postedLimit.store(lim, std::memory_order_release);
      uint8_t s1 = vmhud::h50StickyAlertToSignCode(st.stickyAlert1);
      uint8_t s2 = vmhud::h50StickyAlertToSignCode(st.stickyAlert2);
      if (s2 == s1) s2 = vmhud::kSignNone;
      if (s1 == vmhud::kSignNone && s2 != vmhud::kSignNone) {
        s1 = s2;
        s2 = vmhud::kSignNone;
      }
      g_h50StickySign1.store(s1, std::memory_order_release);
      g_h50StickySign2.store(s2, std::memory_order_release);
#if VMHUD_HAS_DISPLAY
      if (st.roadName && st.roadNameLen > 0) {
        std::lock_guard<std::mutex> guard(g_roadMutex);
        g_currentRoad = textUtf8(st.roadName, st.roadNameLen);
      }
#endif
      debugLogf("[H50] SPLIM=%u sticky=(%u,%u)\n",
                (unsigned)lim, (unsigned)st.stickyAlert1, (unsigned)st.stickyAlert2);
    }
    return;
  }

  if (frame.command == vmhud::kH50CmdUpcomingAlert) {
    vmhud::H50UpcomingAlerts up;
    if (vmhud::h50ParseUpcomingAlert(frame, up)) {
      const uint32_t now = millis();
      g_camPktCount.fetch_add(1, std::memory_order_relaxed);
      if (up.upcomingSpeedLimit >= 5u && up.upcomingSpeedLimit <= 200u) {
        g_nextLimit.store(up.upcomingSpeedLimit, std::memory_order_release);
        g_nextDist.store(up.upcomingSpeedDistM, std::memory_order_relaxed);
        g_nextRxMs.store(now, std::memory_order_relaxed);
      } else {
        g_nextLimit.store(0, std::memory_order_release);
        g_nextDist.store(0, std::memory_order_relaxed);
      }
      if (up.signCode != vmhud::kSignNone) {
        g_upcomingSignCode.store(up.signCode, std::memory_order_release);
        g_upcomingSignDist.store(up.signDistM, std::memory_order_relaxed);
        g_upcomingSign2Code.store(up.sign2Code, std::memory_order_release);
        g_upcomingSign2Dist.store(up.sign2DistM, std::memory_order_relaxed);
        g_upcomingSignRxMs.store(now, std::memory_order_relaxed);
      } else {
        g_upcomingSignCode.store(vmhud::kSignNone, std::memory_order_release);
        g_upcomingSignDist.store(0, std::memory_order_relaxed);
        g_upcomingSign2Code.store(vmhud::kSignNone, std::memory_order_release);
        g_upcomingSign2Dist.store(0, std::memory_order_relaxed);
      }
      debugLogf("[H50] UPCOMING nextLim=%u(%um) sign=0x%02X(%um)\n",
                (unsigned)up.upcomingSpeedLimit, (unsigned)up.upcomingSpeedDistM,
                (unsigned)up.signCode, (unsigned)up.signDistM);
    }
    return;
  }

  if (frame.command == vmhud::kH50CmdLaneInfo) {
    uint8_t activeIcon = 0;
    {
      std::lock_guard<std::mutex> guard(g_navMutex);
      if (g_pendingNav.active) {
        activeIcon = g_pendingNav.directIcon;
      }
    }
    vmhud::H50LaneInfo info;
    if (vmhud::h50ParseLaneInfo(frame, info, activeIcon)) {
      {
        std::lock_guard<std::mutex> guard(g_laneMutex);
        g_pendingLane = info;
      }
      g_laneDirty.store(true, std::memory_order_release);
      debugLogf("[H50] LANE active=%d n=%u oem=[%u,%u,%u,%u,%u,%u,%u,%u]\n",
                info.active ? 1 : 0, (unsigned)info.count,
                (unsigned)info.oemLanes[0], (unsigned)info.oemLanes[1],
                (unsigned)info.oemLanes[2], (unsigned)info.oemLanes[3],
                (unsigned)info.oemLanes[4], (unsigned)info.oemLanes[5],
                (unsigned)info.oemLanes[6], (unsigned)info.oemLanes[7]);
    }
    return;
  }

  if (frame.command == vmhud::kH50CmdDirectionInfo) {
    vmhud::H50DirectionInfo dir;
    if (vmhud::h50ParseDirectionInfo(frame, dir)) {
      g_navPktCount.fetch_add(1, std::memory_order_relaxed);
      if (dir.maneuver == vmhud::kH50ManeuverNone || dir.mazdaIcon == vmhud::kMazdaIconNone) {
        {
          std::lock_guard<std::mutex> guard(g_navMutex);
          g_pendingNav.active = false;
          g_pendingNav.directIcon = 0;
          g_pendingNav.road[0] = '\0';
        }
        {
          std::lock_guard<std::mutex> guard(g_laneMutex);
          g_pendingLane = vmhud::H50LaneInfo{};
        }
        g_navDirty.store(true, std::memory_order_release);
        g_laneDirty.store(true, std::memory_order_release);
      } else {
        {
          std::lock_guard<std::mutex> guard(g_navMutex);
          g_pendingNav.active = true;
          g_pendingNav.directIcon = dir.mazdaIcon;
          g_pendingNav.distance = dir.distanceM;
          sanitizeRoadUtf8(dir.roadName, dir.roadNameLen, g_pendingNav.road, sizeof(g_pendingNav.road));
        }
        {
          std::lock_guard<std::mutex> guard(g_laneMutex);
          if (g_pendingLane.active && g_pendingLane.count > 0u) {
            vmhud::h50RecomputeOemLanes(g_pendingLane, dir.mazdaIcon);
            g_laneDirty.store(true, std::memory_order_release);
          }
        }
        g_navDirty.store(true, std::memory_order_release);
      }
      debugLogf("[H50] DIR mv=%u icon=%u dist=%lu\n",
                (unsigned)dir.maneuver, (unsigned)dir.mazdaIcon, (unsigned long)dir.distanceM);
    }
    return;
  }

  if (frame.command == vmhud::kH50CmdUpdateGpsSpeed) {
    uint8_t spd = 0;
    if (vmhud::h50ParseGpsSpeed(frame, spd)) {
      g_hbPktCount.fetch_add(1, std::memory_order_relaxed);
      g_currentSpeed.store(spd, std::memory_order_relaxed);
      g_lastSpeedRxMs.store(millis(), std::memory_order_relaxed);
      debugLogf("[H50] GPS speed=%u\n", (unsigned)spd);
    }
    return;
  }

  if (frame.command == vmhud::kH50CmdSyncTime) {
    g_hbPktCount.fetch_add(1, std::memory_order_relaxed);
  }
}

static void startConnectable() {
  NimBLEDevice::getAdvertising()->start(kAdvInstHud);
}

static void refreshWakeBeaconRandomAddr() {
  ble_addr_t rnd{};
  rnd.type = BLE_ADDR_RANDOM;
  esp_fill_random(rnd.val, sizeof(rnd.val));
  rnd.val[5] |= 0xC0u;
  rnd.val[0] = (rnd.val[0] & 0xFEu) | 0x02u;
  const int rc = ble_gap_ext_adv_set_addr(kAdvInstWake, &rnd);
  if (rc != 0) {
    debugLogf("[WAKE] set_addr rc=%d\n", rc);
  }
}

static void resetVietMapSessionState() {
  g_hudInfoOk.store(false, std::memory_order_release);
  g_hudInfoOkMs.store(0, std::memory_order_relaxed);
  g_h50RxSeen.store(false, std::memory_order_release);
  g_subH50SinceMs.store(0, std::memory_order_relaxed);
  {
    std::lock_guard<std::mutex> guard(g_h50ReplyMutex);
    g_h50ReplyQueue.reset();
  }
  g_h50StickySign1.store(vmhud::kSignNone, std::memory_order_release);
  g_h50StickySign2.store(vmhud::kSignNone, std::memory_order_release);
  g_h50HsMask.store(0, std::memory_order_relaxed);
  g_rxH50.reset();
  g_postedLimit.store(0, std::memory_order_release);
  g_currentSpeed.store(0, std::memory_order_relaxed);
  g_lastSpeedRxMs.store(0, std::memory_order_relaxed);
  g_overClearReq.store(true, std::memory_order_release);
  g_upcomingSignCode.store(vmhud::kSignNone, std::memory_order_release);
  g_upcomingSignDist.store(0, std::memory_order_relaxed);
  g_upcomingSign2Code.store(vmhud::kSignNone, std::memory_order_release);
  g_upcomingSign2Dist.store(0, std::memory_order_relaxed);
  g_nextLimit.store(0, std::memory_order_release);
  g_nextDist.store(0, std::memory_order_relaxed);
  g_nextResetReq.store(true, std::memory_order_release);
  g_lastEmittedLimit.store(0, std::memory_order_relaxed);
  g_splimForceEmit.store(false, std::memory_order_relaxed);
  {
    std::lock_guard<std::mutex> guard(g_navMutex);
    g_pendingNav.active = false;
    g_pendingNav.directIcon = 0;
    g_pendingNav.road[0] = '\0';
  }
  g_navDirty.store(false, std::memory_order_release);
  g_navOffReq.store(true, std::memory_order_release);
  {
    std::lock_guard<std::mutex> guard(g_laneMutex);
    g_pendingLane = vmhud::H50LaneInfo{};
  }
  g_laneDirty.store(false, std::memory_order_release);
  g_laneOffReq.store(true, std::memory_order_release);
  g_cphForceNotify.store(true, std::memory_order_release);
  g_displayDirty.store(true, std::memory_order_relaxed);
}

struct ServerCB : NimBLEServerCallbacks {
  void onConnect(NimBLEServer *server, NimBLEConnInfo &conn) override {
    if (server != nullptr) {
      server->updateConnParams(conn.getConnHandle(), 12, 24, 0, 400);
    }
    if (!g_connected.load(std::memory_order_acquire)) {
      g_conn.store(conn.getConnHandle(), std::memory_order_release);
      g_connSinceMs.store(millis(), std::memory_order_relaxed);
      g_connected.store(true, std::memory_order_release);
      g_hudInfoOk.store(false, std::memory_order_relaxed);
      g_hudInfoOkMs.store(0, std::memory_order_relaxed);
      g_h50RxSeen.store(false, std::memory_order_release);
      g_subH50SinceMs.store(0, std::memory_order_relaxed);
      {
        std::lock_guard<std::mutex> guard(g_h50ReplyMutex);
        g_h50ReplyQueue.reset();
      }
      g_h50HsMask.store(0, std::memory_order_relaxed);
      g_subH50.store(false, std::memory_order_relaxed);
      g_vmUnsubWatchdogActive.store(false, std::memory_order_relaxed);
      g_vmUnsubWatchdogMs.store(0, std::memory_order_relaxed);
      g_rxH50.reset();
      g_displayDirty.store(true, std::memory_order_relaxed);
    }
    debugLogf("[BLE] connected handle=%u\n", (unsigned)conn.getConnHandle());
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &conn, int reason) override {
    const uint16_t h = conn.getConnHandle();
    if (h == g_cphConn.load(std::memory_order_acquire)) {
      g_subCph.store(false, std::memory_order_release);
      if (g_subCphLog.exchange(false, std::memory_order_release)) {
        g_cphLogCancelReq.store(true, std::memory_order_release);
      }
      g_cphNotifiedResetReq.store(true, std::memory_order_release);
      g_cphConn.store(BLE_HS_CONN_HANDLE_NONE, std::memory_order_release);
    }
    if (h == g_conn.load(std::memory_order_acquire)) {
      g_connected.store(false, std::memory_order_release);
      g_conn.store(BLE_HS_CONN_HANDLE_NONE, std::memory_order_release);
      g_subH50.store(false, std::memory_order_relaxed);
      g_vmUnsubWatchdogActive.store(false, std::memory_order_release);
      g_vmUnsubWatchdogMs.store(0, std::memory_order_relaxed);
      resetVietMapSessionState();
      debugLogf("[BLE] disconnected reason=%d\n", reason);
      startConnectable();
    } else {
      debugLogf("[BLE] secondary disconnected handle=%u reason=%d\n", (unsigned)h, reason);
    }
  }
};

struct SubscribeCB : NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *c, NimBLEConnInfo &conn, uint16_t sub) override {
    const uint16_t h = conn.getConnHandle();
    const bool enabled = (sub & 1) != 0;
    if (c == g_cph) {
      g_subCph.store(enabled, std::memory_order_release);
      g_cphConn.store(enabled ? h : BLE_HS_CONN_HANDLE_NONE, std::memory_order_release);
      if (enabled) {
        g_cphForceNotify.store(true, std::memory_order_release);
        if (!g_subH50.load(std::memory_order_relaxed)) {
          startConnectable();
        }
      } else {
        g_cphNotifiedResetReq.store(true, std::memory_order_release);
      }
      debugLogf("[CPH] FFF9 sub=%u handle=%u\n", (unsigned)enabled, (unsigned)h);
      return;
    }
    if (c == g_cphLog) {
      g_subCphLog.store(enabled, std::memory_order_release);
      if (enabled) {
        g_cphConn.store(h, std::memory_order_release);
      } else {
        g_cphLogCancelReq.store(true, std::memory_order_release);
      }
      debugLogf("[CPH] FFFB sub=%u handle=%u\n", (unsigned)enabled, (unsigned)h);
      return;
    }

    if (!g_connected.load(std::memory_order_acquire) || !g_subH50.load(std::memory_order_relaxed)) {
      g_conn.store(h, std::memory_order_release);
      g_connected.store(true, std::memory_order_release);
    }
    if (h != g_conn.load(std::memory_order_acquire)) {
      return;
    }

    const bool wasVmSub = g_subH50.load(std::memory_order_relaxed);
    if (c == g_h50) {
      g_subH50.store(enabled, std::memory_order_relaxed);
    }
    const bool nowVmSub = g_subH50.load(std::memory_order_relaxed);
    if (nowVmSub) {
      if (!wasVmSub) {
        g_subH50SinceMs.store(millis(), std::memory_order_relaxed);
      }
      g_vmUnsubWatchdogActive.store(false, std::memory_order_release);
    } else if (wasVmSub && !nowVmSub) {
      resetVietMapSessionState();
      g_vmUnsubWatchdogMs.store(millis(), std::memory_order_relaxed);
      g_vmUnsubWatchdogActive.store(true, std::memory_order_release);
      debugLogf("[BLE] VietMap unsubscribed; armed 1.5s ACL release watchdog\n");
    }
    g_displayDirty.store(true, std::memory_order_relaxed);
    debugLogf("[BLE] 1234 notify sub=0x%04X\n", sub);
  }
};

struct H50WriteCB : NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &conn) override {
    const uint16_t h = conn.getConnHandle();
    if (!g_connected.load(std::memory_order_acquire) || !g_subH50.load(std::memory_order_relaxed)) {
      g_conn.store(h, std::memory_order_release);
      g_connected.store(true, std::memory_order_release);
    }
    if (h != g_conn.load(std::memory_order_acquire)) {
      return;
    }
    const std::string data = c->getValue();
    debugLogf("[W:9ABC] %u bytes\n", (unsigned)data.size());
    g_rxH50.feed(reinterpret_cast<const uint8_t *>(data.data()), data.size(), h50AesCbc, onH50Frame);
  }
};

struct CphCtrlWriteCB : NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &conn) override {
    const std::string data = c->getValue();
    if (data.empty()) return;
    g_cphConn.store(conn.getConnHandle(), std::memory_order_release);
    const uint8_t op = static_cast<uint8_t>(data[0]);
    uint16_t arg = 0;
    if ((op == 0x01 || op == 0x02) && data.size() >= 2) {
      arg = static_cast<uint8_t>(data[1]);
    } else if (op == 0x05 && data.size() >= 3) {
      arg = static_cast<uint16_t>(static_cast<uint8_t>(data[1]) |
                                  (static_cast<uint16_t>(static_cast<uint8_t>(data[2])) << 8));
    } else if (op == 0x06 && data.size() >= 2) {
      if (!g_liveActivityEnabled.load(std::memory_order_relaxed)) return;
      arg = static_cast<uint8_t>(data[1]);
    } else if (op != 0x04) {
      return;
    }
    std::lock_guard<std::mutex> guard(g_cphCmdMutex);
    const uint8_t nextTail = static_cast<uint8_t>((g_cphCmdTail + 1u) & 7u);
    if (nextTail != g_cphCmdHead) {
      g_cphCmdQueue[g_cphCmdTail].op = op;
      g_cphCmdQueue[g_cphCmdTail].arg = arg;
      g_cphCmdTail = nextTail;
    }
  }
};

static void applyAdvertising() {
  const std::string name(g_name.c_str());
  NimBLEDevice::setDeviceName(name);

  NimBLEExtAdvertising *adv = NimBLEDevice::getAdvertising();

  // Instance 0: Connectable legacy VIETMAP-HUD-H50 advertisement (FFFF ONLY).
  NimBLEExtAdvertisement primary0;
  primary0.setLegacyAdvertising(true);
  primary0.setConnectable(true);
  primary0.setScannable(true);
  primary0.setMinInterval(32);  // 20 ms
  primary0.setMaxInterval(56);  // 35 ms
  primary0.setFlags(0x06);
  primary0.addServiceUUID("FFFF");
  if (name.length() <= 18) {
    primary0.setName(name);
  }
  // Deterministic H50 static random MAC so iOS does not serve stale cached "VIETMAP-HUD" names.
  ble_addr_t h50Addr = *NimBLEDevice::getAddress().getBase();
  h50Addr.type = BLE_ADDR_RANDOM;
  h50Addr.val[5] |= 0xC0u;
  h50Addr.val[0] ^= 0x50u;
  primary0.setAddress(NimBLEAddress(h50Addr));

  NimBLEExtAdvertisement scanResp0;
  scanResp0.setName(name);

  adv->setInstanceData(kAdvInstHud, primary0);
  adv->setScanResponseData(kAdvInstHud, scanResp0);

  // Instance 1: Non-connectable FFF8 wakeup beacon for CarPlay Helper (ADV_NONCONN_IND).
  NimBLEExtAdvertisement wakeAdv;
  wakeAdv.setLegacyAdvertising(true);
  wakeAdv.setConnectable(false);
  wakeAdv.setScannable(false);
  wakeAdv.setMinInterval(320);  // 200 ms
  wakeAdv.setMaxInterval(400);  // 250 ms
  wakeAdv.setFlags(0x06);
  wakeAdv.addServiceUUID("FFF8");
  ble_addr_t rnd = *NimBLEDevice::getAddress().getBase();
  rnd.type = BLE_ADDR_RANDOM;
  rnd.val[5] |= 0xC0u;
  rnd.val[0] ^= 0x5Au;
  wakeAdv.setAddress(NimBLEAddress(rnd));
  adv->setInstanceData(kAdvInstWake, wakeAdv);
  g_wakeAdvRunning = false;

  startConnectable();
  Serial.printf("[ADV] name=%s adv=FFFF + FFF8 wake beacon configured\n", g_name.c_str());
}

void setup() {
  Serial.setRxBufferSize(2048);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(10);
  delay(400);
  Serial.println("\n[BOOT] vmhud-esp32-s3 — VietMap H50 BLE HUD → USB SPLIM");

  displayInit();
  rgbLedInit();

  if (g_store.begin("vmhud", false)) {
    g_name     = g_store.getString("name", g_name);
    g_model    = g_store.getString("model", g_model);
    g_hw       = g_store.getString("hw", g_hw);
    g_fw       = g_store.getString("fw", g_fw);
    g_protocol = g_store.getString("protocol", g_protocol);
    g_sid      = g_store.getString("sid", g_sid);
    g_liveActivityEnabled.store(g_store.getBool("live_act", false), std::memory_order_relaxed);
    if (g_name.indexOf("H50") < 0 && g_name.indexOf("h50") < 0) {
      g_name = "VIETMAP-HUD-H50";
      g_store.putString("name", g_name);
    }
    g_store.end();
  }

  NimBLEDevice::init(std::string(g_name.c_str()));
  NimBLEDevice::setMTU(247);
  NimBLEServer *server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCB());

  // Register H50 service (FFFF) FIRST so SwiftVietmapHudSdkPlugin discovers 9ABC/1234 immediately.
  const uint32_t writable = NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR;
  NimBLEService *h50 = server->createService("FFFF");
  g_h50 = h50->createCharacteristic("1234", NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  g_h50->setCallbacks(new SubscribeCB());
  h50->createCharacteristic("9ABC", writable)->setCallbacks(new H50WriteCB());
  h50->start();

  // CarPlay Helper shared-ACL telemetry & CMU diagnostics service (FFF8 / FFF9 / FFFA / FFFB).
  NimBLEService *cphSvc = server->createService("FFF8");
  g_cph = cphSvc->createCharacteristic("FFF9", NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  g_cph->setCallbacks(new SubscribeCB());
  cphSvc->createCharacteristic("FFFA", writable)->setCallbacks(new CphCtrlWriteCB());
  g_cphLog = cphSvc->createCharacteristic("FFFB", NIMBLE_PROPERTY::NOTIFY);
  g_cphLog->setCallbacks(new SubscribeCB());
  {
    vmhud::CphTelemetryState initSt{};
    g_lastCphWireLen = vmhud::encodeCphFrame(initSt, g_lastCphWire);
    g_cph->setValue(g_lastCphWire, g_lastCphWireLen);
    g_cphWireInit = true;
  }
  cphSvc->start();

  g_tpms.begin(g_store);

  applyAdvertising();
  rgbLedUpdate(vmhud::RgbConnState(false, false, false), millis());
  g_nextAlertId = (esp_random() & 0x0FFFFFFFu) | 1u;
}

static void notifyCphLog(const uint8_t *buf, size_t len) {
  if (!g_cphLog || !g_subCphLog.load(std::memory_order_acquire)) return;
  const uint16_t h = g_cphConn.load(std::memory_order_acquire);
  if (h == BLE_HS_CONN_HANDLE_NONE) return;
  g_cphLog->notify(buf, len, h);
}

static void notifyCphLogError(uint8_t errCode) {
  const uint8_t pkt[2] = {0x13u, errCode};
  notifyCphLog(pkt, sizeof(pkt));
}

static int b64Val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

static size_t decodeBase64Chunk(const char *src, uint8_t *dst, size_t dstCap) {
  if (!src) return 0;
  const size_t len = strlen(src);
  if (len == 0 || (len % 4u) != 0u) return 0;

  size_t out = 0;
  uint32_t acc = 0;
  int bits = 0;
  bool seenPad = false;
  for (size_t i = 0; i < len; ++i) {
    const char c = src[i];
    if (c == '=') {
      if (i < len - 2u) return 0;
      seenPad = true;
      continue;
    }
    if (seenPad) return 0;
    const int v = b64Val(c);
    if (v < 0) return 0;
    acc = (acc << 6) | static_cast<uint32_t>(v);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (out >= dstCap) return 0;
      dst[out++] = static_cast<uint8_t>((acc >> bits) & 0xFFu);
    }
  }
  return out;
}

static void processCphCommands() {
  if (g_cphLogCancelReq.exchange(false, std::memory_order_acquire)) {
    static const char kCancel[] = "LOGCANCEL\n";
    serialWriteLine(kCancel, sizeof(kCancel) - 1u);
  }
  while (true) {
    CphCtrlCmd cmd{};
    {
      std::lock_guard<std::mutex> guard(g_cphCmdMutex);
      if (g_cphCmdHead == g_cphCmdTail) break;
      cmd = g_cphCmdQueue[g_cphCmdHead];
      g_cphCmdHead = static_cast<uint8_t>((g_cphCmdHead + 1u) & 7u);
    }
    const bool cmuUp = g_cmuConnected.load(std::memory_order_relaxed);
    if (cmd.op == 0x01) {
      if (!cmuUp) {
        notifyCphLogError(1u);
        continue;
      }
      const char *line = cmd.arg ? "DBG 1\n" : "DBG 0\n";
      serialWriteLine(line, 6u);
    } else if (cmd.op == 0x02) {
      if (!cmuUp) {
        notifyCphLogError(1u);
        continue;
      }
      const char *line = "LOGPULL all\n";
      if (cmd.arg == 1u) line = "LOGPULL bridge\n";
      else if (cmd.arg == 2u) line = "LOGPULL serial\n";
      serialWriteLine(line, strlen(line));
    } else if (cmd.op == 0x04) {
      static const char kCancel[] = "LOGCANCEL\n";
      serialWriteLine(kCancel, sizeof(kCancel) - 1u);
    } else if (cmd.op == 0x05) {
      char ack[24];
      int n = snprintf(ack, sizeof(ack), "LOGACK %u\n", (unsigned)cmd.arg);
      if (n > 0 && (size_t)n < sizeof(ack)) {
        serialWriteLine(ack, (size_t)n);
      }
    } else if (cmd.op == 0x06) {
      if (g_liveActivityEnabled.load(std::memory_order_relaxed)) {
        const uint8_t tol = (cmd.arg <= 20u) ? static_cast<uint8_t>(cmd.arg) : 20u;
        g_overTol.store(tol, std::memory_order_relaxed);
      }
    }
  }
}

static void processCmuSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (g_cmuRxDiscard) {
        g_cmuRxDiscard = false;
        g_cmuRxLen = 0;
        continue;
      }
      g_cmuRxBuf[g_cmuRxLen] = '\0';
      if (g_cmuRxLen > 0 && strncmp(g_cmuRxBuf, "CMU:", 4) == 0) {
        g_lastCmuRxMs = millis();
        if (!g_cmuConnected.load(std::memory_order_relaxed)) {
          g_cmuConnected.store(true, std::memory_order_relaxed);
          g_splimForceEmit.store(true, std::memory_order_release);
          g_lastNavEmitMs = 0;
          g_lastOverEmitMs = 0;
          g_displayDirty.store(true, std::memory_order_relaxed);
          debugLogf("[CMU] splim service connected: %s\n", g_cmuRxBuf);
        }
        const char *msg = g_cmuRxBuf + 4;
        if (strncmp(msg, "HB DBG=", 7) == 0) {
          g_cmuDebugEnabled.store(msg[7] == '1', std::memory_order_relaxed);
        } else if (strncmp(msg, "LIVEACT ", 8) == 0) {
          const bool en = (msg[8] == '1');
          const bool prev = g_liveActivityEnabled.exchange(en, std::memory_order_relaxed);
          if (en != prev) {
            if (g_store.begin("vmhud", false)) {
              g_store.putBool("live_act", en);
              g_store.end();
            }
            if (en) g_cphForceNotify.store(true, std::memory_order_release);
          }
        } else if (strncmp(msg, "OVERTOL ", 8) == 0) {
          long v = strtol(msg + 8, nullptr, 10);
          if (v < 0) v = 0;
          if (v > 20) v = 20;
          g_overTol.store(static_cast<uint8_t>(v), std::memory_order_relaxed);
        } else if (strncmp(msg, "CANOVER ", 8) == 0) {
          long v = strtol(msg + 8, nullptr, 10);
          g_canOverState.store((v < 0) ? -1 : (v > 0 ? 1 : 0), std::memory_order_relaxed);
        } else if (strncmp(msg, "TPMS_SCAN ", 10) == 0) {
          if (msg[10] == '1') g_tpms.startScan(12000u);
          else g_tpms.stopScan();
        } else if (strncmp(msg, "TPMS_FORGET", 11) == 0) {
          g_tpms.forget();
        } else if (strncmp(msg, "TPMS_SWAP ", 10) == 0) {
          unsigned w1 = 0, w2 = 0;
          if (sscanf(msg + 10, "%u %u", &w1, &w2) == 2) {
            g_tpms.requestSwap(static_cast<uint8_t>(w1), static_cast<uint8_t>(w2));
          }
        } else if (strncmp(msg, "TPMS_PAIR ", 10) == 0) {
          char mac[18] = {0};
          unsigned at = 0;
          int consumed = 0;
          if (sscanf(msg + 10, "%17s %u%n", mac, &at, &consumed) >= 2) {
            const char *nm = msg + 10 + consumed;
            while (*nm == ' ') ++nm;
            g_tpms.pair(mac, static_cast<uint8_t>(at ? 1 : 0), nm);
          }
        } else if (strncmp(msg, "LOGB ", 5) == 0) {
          const uint32_t total = static_cast<uint32_t>(strtoul(msg + 5, nullptr, 10));
          const uint8_t pkt[5] = {
              0x10u,
              static_cast<uint8_t>(total & 0xFFu),
              static_cast<uint8_t>((total >> 8) & 0xFFu),
              static_cast<uint8_t>((total >> 16) & 0xFFu),
              static_cast<uint8_t>((total >> 24) & 0xFFu),
          };
          notifyCphLog(pkt, sizeof(pkt));
        } else if (strncmp(msg, "LOGD ", 5) == 0) {
          char *sp = nullptr;
          const uint16_t seq = static_cast<uint16_t>(strtoul(msg + 5, &sp, 10));
          if (sp && *sp == ' ') {
            static uint8_t pkt[3 + 184];
            pkt[0] = 0x11u;
            pkt[1] = static_cast<uint8_t>(seq & 0xFFu);
            pkt[2] = static_cast<uint8_t>((seq >> 8) & 0xFFu);
            const size_t rawLen = decodeBase64Chunk(sp + 1, pkt + 3, 184u);
            if (rawLen > 0) {
              notifyCphLog(pkt, 3u + rawLen);
            }
          }
        } else if (strncmp(msg, "LOGE ", 5) == 0) {
          const uint32_t crc = static_cast<uint32_t>(strtoul(msg + 5, nullptr, 16));
          const uint8_t pkt[5] = {
              0x12u,
              static_cast<uint8_t>(crc & 0xFFu),
              static_cast<uint8_t>((crc >> 8) & 0xFFu),
              static_cast<uint8_t>((crc >> 16) & 0xFFu),
              static_cast<uint8_t>((crc >> 24) & 0xFFu),
          };
          notifyCphLog(pkt, sizeof(pkt));
        } else if (strncmp(msg, "LOGERR ", 7) == 0) {
          const uint8_t errCode = static_cast<uint8_t>(strtoul(msg + 7, nullptr, 10));
          notifyCphLogError(errCode);
        }
      }
      g_cmuRxLen = 0;
    } else if (g_cmuRxDiscard) {
      continue;
    } else if (g_cmuRxLen + 1 < sizeof(g_cmuRxBuf)) {
      g_cmuRxBuf[g_cmuRxLen++] = c;
    } else {
      g_cmuRxLen = 0;
      g_cmuRxDiscard = true;
    }
  }
}

void loop() {
  const uint32_t now = millis();
  const uint8_t lim = g_postedLimit.load(std::memory_order_acquire);

  processCmuSerial();
  processCphCommands();

  if (g_cmuConnected.load(std::memory_order_relaxed) &&
      elapsedSince(now, g_lastCmuRxMs.load(std::memory_order_relaxed)) > 4500u) {
    g_cmuConnected.store(false, std::memory_order_relaxed);
    g_cmuDebugEnabled.store(false, std::memory_order_relaxed);
    g_displayDirty.store(true, std::memory_order_relaxed);
    debugLogf("[CMU] splim service disconnected (timeout)\n");
  }

  // Turn-by-turn navigation emission to Mazda CMU.
  if (g_navOffReq.exchange(false, std::memory_order_acquire)) {
    g_navGuiding = false;
    g_navIcon = 0;
    g_navDist = 0;
    g_navRoad[0] = '\0';
    emitNavOff();
  }

  if (g_navDirty.exchange(false, std::memory_order_acquire)) {
    bool     active = false;
    uint8_t  directIcon = 0;
    uint32_t dist = 0;
    char     roadCopy[kMaxRoadBytes + 1] = {0};
    {
      std::lock_guard<std::mutex> guard(g_navMutex);
      active = g_pendingNav.active;
      directIcon = g_pendingNav.directIcon;
      dist = g_pendingNav.distance;
      strncpy(roadCopy, g_pendingNav.road, kMaxRoadBytes);
      roadCopy[kMaxRoadBytes] = '\0';
    }
    if (!active) {
      if (g_navGuiding) {
        g_navGuiding = false;
        g_navIcon = 0;
        g_navDist = 0;
        g_navRoad[0] = '\0';
        emitNavOff();
      }
    } else {
      g_navIcon = (directIcon != 0) ? directIcon : vmhud::kMazdaIconStraight;
      g_navGuiding = true;
      g_navDist = dist;
      strncpy(g_navRoad, roadCopy, kMaxRoadBytes);
      g_navRoad[kMaxRoadBytes] = '\0';

      const bool changed = (g_navIcon != g_lastEmitNavIcon) ||
                           (g_navDist != g_lastEmitNavDist) ||
                           (strcmp(g_navRoad, g_lastEmitNavRoad) != 0);
      if (changed) {
        emitNav(g_navIcon, g_navDist, g_navRoad);
      }
    }
  }

  if (g_navGuiding && elapsedSince(now, g_lastNavEmitMs) >= kNavKeepaliveMs) {
    emitNav(g_navIcon, g_navDist, g_navRoad);
  }

  // Lane guidance emission to Mazda CMU.
  if (g_laneOffReq.exchange(false, std::memory_order_acquire)) {
    if (g_laneActive || g_lastLaneEmitted) {
      g_laneActive = false;
      memset(g_laneOem, 0, sizeof(g_laneOem));
      emitLaneOff();
    }
  }

  if (g_laneDirty.exchange(false, std::memory_order_acquire)) {
    vmhud::H50LaneInfo copy;
    {
      std::lock_guard<std::mutex> guard(g_laneMutex);
      copy = g_pendingLane;
    }
    if (!copy.active || copy.count == 0u) {
      if (g_laneActive || g_lastLaneEmitted) {
        g_laneActive = false;
        memset(g_laneOem, 0, sizeof(g_laneOem));
        emitLaneOff();
      }
    } else {
      g_laneActive = true;
      memcpy(g_laneOem, copy.oemLanes, sizeof(g_laneOem));
      if (!g_lastLaneEmitted || memcmp(g_laneOem, g_lastEmitLane, sizeof(g_lastEmitLane)) != 0) {
        emitLane(g_laneOem);
      }
    }
  }

  if (g_laneActive && elapsedSince(now, g_lastLaneEmitMs) >= kNavKeepaliveMs) {
    emitLane(g_laneOem);
  }

  // SPLIM USB serial keepalive / probe emission to CMU.
  if (lim >= 5 && lim <= 200) {
    const bool forceEmit = g_splimForceEmit.exchange(false, std::memory_order_acquire);
    if (forceEmit || lim != g_lastEmittedLimit.load(std::memory_order_relaxed) ||
        elapsedSince(now, g_lastKeepaliveMs) >= kKeepaliveMs) {
      emitSplim(lim);
    }
  } else {
    g_splimForceEmit.store(false, std::memory_order_relaxed);
    if (g_lastEmittedLimit.exchange(0, std::memory_order_relaxed) != 0) {
      serialWriteLine("SPLIM 0\n", 8);
    }
    if (!g_navGuiding && elapsedSince(now, g_lastKeepaliveMs) >= kKeepaliveMs) {
      g_lastKeepaliveMs = now;
      serialWriteLine("PING\n", 5);
    }
  }

  // Upcoming ("next") speed-limit edge-trigger latch -> NEXTSPLIM USB CDC.
  if (g_nextResetReq.exchange(false, std::memory_order_acquire)) {
    g_latchedNextLimit = 0;
    g_nextAbsentSinceMs = 0;
  }

  uint8_t  candNextLim  = 0;
  uint16_t candNextDist = 0;
  const uint8_t rawNext = g_nextLimit.load(std::memory_order_acquire);
  if (rawNext >= 5 && rawNext <= 200 &&
      elapsedSince(now, g_nextRxMs.load(std::memory_order_relaxed)) <= kNextSourceStaleMs) {
    candNextLim = rawNext;
    candNextDist = g_nextDist.load(std::memory_order_relaxed);
  }

  if (candNextLim >= 5 && candNextLim <= 200 && candNextLim != lim) {
    g_nextAbsentSinceMs = 0;
    if (candNextLim != g_latchedNextLimit) {
      if (++g_nextAlertId == 0) g_nextAlertId = 1;
      g_latchedNextLimit = candNextLim;
      emitNextSplim(g_nextAlertId, candNextLim, candNextDist);
      debugLogf("[NEXT] trigger id=%lu lim=%u dist=%u (cur=%u)\n",
                (unsigned long)g_nextAlertId, (unsigned)candNextLim,
                (unsigned)candNextDist, (unsigned)lim);
    } else {
      const uint16_t distDiff = (candNextDist > g_lastNextEmitDist)
                                    ? (candNextDist - g_lastNextEmitDist)
                                    : (g_lastNextEmitDist - candNextDist);
      if (elapsedSince(now, g_lastNextEmitMs) >= kNextReemitMs ||
          (candNextDist != g_lastNextEmitDist &&
           (candNextDist == 0 || g_lastNextEmitDist == 0 || distDiff >= 10u))) {
        emitNextSplim(g_nextAlertId, candNextLim, candNextDist);
      }
    }
  } else if (g_latchedNextLimit != 0) {
    if (lim == g_latchedNextLimit) {
      g_latchedNextLimit = 0;
      g_nextAbsentSinceMs = 0;
    } else if (g_nextAbsentSinceMs == 0) {
      g_nextAbsentSinceMs = now;
    } else if (elapsedSince(now, g_nextAbsentSinceMs) >= kNextClearDebounceMs) {
      g_latchedNextLimit = 0;
      g_nextAbsentSinceMs = 0;
    }
  }

  // Deliver queued H50 handshake replies (0xFB / 0xFC / 0x24) strictly on loop().
  const bool vmSub = g_subH50.load(std::memory_order_relaxed);
  const bool vmRxSeen = g_h50RxSeen.load(std::memory_order_acquire);
  const bool vmLinkReady = vmSub || vmRxSeen;
  bool h50QueueEmpty = true;
  if (!g_connected.load(std::memory_order_relaxed)) {
    std::lock_guard<std::mutex> guard(g_h50ReplyMutex);
    g_h50ReplyQueue.reset();
  } else {
    vmhud::H50PendingReply replyItem{};
    bool shouldSend = false;
    {
      std::lock_guard<std::mutex> guard(g_h50ReplyMutex);
      h50QueueEmpty = g_h50ReplyQueue.empty();
      if (!h50QueueEmpty && g_h50ReplyQueue.isFrontReady(now)) {
        const bool graceElapsed =
            elapsedSince(now, g_connSinceMs.load(std::memory_order_relaxed)) >= kH50WriteReplyGraceMs;
        if (vmSub || (vmRxSeen && graceElapsed)) {
          replyItem = *g_h50ReplyQueue.front();
          shouldSend = true;
        }
      }
    }
    if (shouldSend) {
      const bool ok = sendH50Reply(replyItem.cmd, replyItem.timestamp);
      std::lock_guard<std::mutex> guard(g_h50ReplyMutex);
      if (!g_h50ReplyQueue.empty()) {
        if (ok) {
          g_h50ReplyQueue.pop();
        } else if (!g_h50ReplyQueue.recordFrontFailure(now, kH50ReplyRetryMs, kH50ReplyMaxAttempts)) {
          debugLogf("[H50] Dropped reply cmd=0x%02X after %u attempts\n",
                    replyItem.cmd, (unsigned)kH50ReplyMaxAttempts);
        }
      }
      h50QueueEmpty = g_h50ReplyQueue.empty();
    }
  }

  // Cached-reconnect fallback when parked: if VietMap subscribed or wrote valid H50
  // frames without sending 0x24/telemetry while stationary, promote hudInfoOk after 2s.
  if (g_connected.load(std::memory_order_relaxed) && vmLinkReady &&
      !g_hudInfoOk.load(std::memory_order_acquire) && h50QueueEmpty) {
    const uint32_t refMs = vmSub ? g_subH50SinceMs.load(std::memory_order_relaxed)
                                 : g_connSinceMs.load(std::memory_order_relaxed);
    if (refMs != 0 && elapsedSince(now, refMs) >= kH50SubReadyFallbackMs) {
      g_hudInfoOkMs.store(now, std::memory_order_relaxed);
      g_hudInfoOk.store(true, std::memory_order_release);
      g_displayDirty.store(true, std::memory_order_relaxed);
      debugLogf("[H50] Promoted hudInfoOk via cached-reconnect fallback\n");
    }
  }

  // Self-heal connectable VIETMAP-HUD-H50 advertising whenever no VietMap peer is connected.
  if (!g_connected.load(std::memory_order_relaxed) && (now - g_lastAdvCheckMs) >= 1000u) {
    g_lastAdvCheckMs = now;
    if (!NimBLEDevice::getAdvertising()->isActive(kAdvInstHud)) {
      startConnectable();
    }
  }

  const bool vmActive = g_connected.load(std::memory_order_relaxed) && vmLinkReady &&
                        g_hudInfoOk.load(std::memory_order_acquire);

  // Overspeed detection ("OVER 1" / "OVER 0") for Mazda HUD.
  {
    const uint32_t spdRxMs = g_lastSpeedRxMs.load(std::memory_order_relaxed);
    const bool speedFresh = vmActive && spdRxMs != 0 && (elapsedSince(now, spdRxMs) <= kSpeedStaleMs);
    const uint16_t curSpd = speedFresh ? g_currentSpeed.load(std::memory_order_relaxed) : 0u;
    if (g_overClearReq.exchange(false, std::memory_order_acquire)) {
      g_hudOverspeed = false;
      if (g_lastEmittedOver) emitOver(false);
    }
    g_hudOverspeed = speedFresh
                         ? vmhud::evaluateOverspeed(lim, curSpd, g_hudOverspeed,
                                                    g_overTol.load(std::memory_order_relaxed))
                         : false;
    if (g_hudOverspeed != g_lastEmittedOver ||
        (g_hudOverspeed && elapsedSince(now, g_lastOverEmitMs) >= kKeepaliveMs)) {
      emitOver(g_hudOverspeed);
    }
  }

  // Publish CarPlay Helper telemetry frame on FFF9 (READ | NOTIFY).
  const bool liveActEn = g_liveActivityEnabled.load(std::memory_order_relaxed);
  if (g_cph != nullptr) {
    const bool cphVmActive = liveActEn && vmActive;
    vmhud::CphTelemetryState cphSt{};
    cphSt.vietmapConnected = cphVmActive;
    cphSt.cmuConnected = g_cmuConnected.load(std::memory_order_relaxed);
    cphSt.cmuDebugEnabled = cphSt.cmuConnected && g_cmuDebugEnabled.load(std::memory_order_relaxed);

    if (cphVmActive) {
      cphSt.overspeed = false;
      cphSt.navActive = g_navGuiding;
      cphSt.postedSpeedLimit = (lim >= 5 && lim <= 200) ? lim : 0;
      cphSt.currentSpeed = 0;
      cphSt.stickySign1 = g_h50StickySign1.load(std::memory_order_acquire);
      cphSt.stickySign2 = g_h50StickySign2.load(std::memory_order_acquire);

      const uint8_t nextLim = (candNextLim >= 5 && candNextLim <= 200 && candNextLim != lim) ? candNextLim : 0;
      cphSt.upcomingSpeedLimit = nextLim;
      cphSt.upcomingSpeedDistM = (nextLim != 0) ? candNextDist : 0;

      const uint8_t upSign = g_upcomingSignCode.load(std::memory_order_acquire);
      const uint16_t upDist = g_upcomingSignDist.load(std::memory_order_relaxed);
      const uint8_t upSign2 = g_upcomingSign2Code.load(std::memory_order_acquire);
      const uint16_t upDist2 = g_upcomingSign2Dist.load(std::memory_order_relaxed);
      const bool upFresh = (upSign != vmhud::kSignNone) &&
                           (elapsedSince(now, g_upcomingSignRxMs.load(std::memory_order_relaxed)) <= kSignDistStaleMs);
      if (upFresh) {
        cphSt.activeSignCode = upSign;
        cphSt.activeSignDistM = upDist;
        cphSt.upcomingSign2Code = upSign2;
        cphSt.upcomingSign2DistM = (upSign2 != vmhud::kSignNone) ? upDist2 : 0;
      }

      if (g_laneActive) {
        uint8_t n = 0;
        for (uint8_t i = 0; i < 8u; ++i) {
          if (g_laneOem[i] != 0u) {
            cphSt.lanes[n++] = g_laneOem[i];
          }
        }
        cphSt.laneCount = n;
      }
    }

    if (!g_cphWireInit || cphSt != g_lastCphBuiltState) {
      g_lastCphWireLen = vmhud::encodeCphFrame(cphSt, g_lastCphWire);
      g_cph->setValue(g_lastCphWire, g_lastCphWireLen);
      g_lastCphBuiltState = cphSt;
      g_cphWireInit = true;
    }

    if (g_cphNotifiedResetReq.exchange(false, std::memory_order_acquire)) {
      g_lastCphNotified = vmhud::CphTelemetryState{};
    }
    const bool forceCph = g_cphForceNotify.exchange(false, std::memory_order_acquire);
    if (g_subCph.load(std::memory_order_acquire)) {
      const uint16_t cphH = g_cphConn.load(std::memory_order_acquire);
      if (cphH != BLE_HS_CONN_HANDLE_NONE) {
        const bool needTeardown = !liveActEn && g_lastCphNotified.vietmapConnected;
        const bool needNormal = liveActEn && (forceCph || vmhud::isCphSemanticChange(g_lastCphNotified, cphSt));
        if (needTeardown || needNormal) {
          if (g_cph->notify(g_lastCphWire, g_lastCphWireLen, cphH)) {
            g_lastCphNotified = cphSt;
          } else if (forceCph && liveActEn) {
            g_cphForceNotify.store(true, std::memory_order_release);
          }
        }
      }
    }
  }

  // Emit unified OSD state snapshot line to CMU (independent of iOS Live Activity).
  {
    const uint32_t spdRxMs = g_lastSpeedRxMs.load(std::memory_order_relaxed);
    const int gpsSpd = (vmActive && spdRxMs != 0 && elapsedSince(now, spdRxMs) <= kSpeedStaleMs)
                           ? static_cast<int>(g_currentSpeed.load(std::memory_order_relaxed))
                           : -1;
    const int8_t canOv = g_canOverState.load(std::memory_order_relaxed);
    const bool effOver = (lim >= 5 && lim <= 200) && (canOv >= 0 ? (canOv != 0) : g_hudOverspeed);
    const uint8_t rawUp1 = vmActive ? g_upcomingSignCode.load(std::memory_order_acquire) : 0u;
    const bool upFresh = (rawUp1 != vmhud::kSignNone) &&
                         (elapsedSince(now, g_upcomingSignRxMs.load(std::memory_order_relaxed)) <= kSignDistStaleMs);
    const uint8_t upSign = upFresh ? rawUp1 : 0u;
    const uint16_t upDist = upFresh ? g_upcomingSignDist.load(std::memory_order_relaxed) : 0u;
    const uint8_t upSign2 = upFresh ? g_upcomingSign2Code.load(std::memory_order_acquire) : 0u;
    const uint16_t upDist2 = (upFresh && upSign2 != vmhud::kSignNone)
                                 ? g_upcomingSign2Dist.load(std::memory_order_relaxed)
                                 : 0u;
    const uint8_t nextLim = (vmActive && candNextLim >= 5 && candNextLim <= 200 && candNextLim != lim) ? candNextLim : 0u;
    const uint16_t nextDist = (nextLim != 0u) ? candNextDist : 0u;
    char osdLine[160];
    int on = snprintf(
        osdLine, sizeof(osdLine),
        "OSD %u %u %d %u %u %u %u %u %u %u %u %u %u %u %lu %u,%u,%u,%u,%u,%u,%u,%u\n",
        vmActive ? 1u : 0u,
        (unsigned)(vmActive ? lim : 0u),
        gpsSpd,
        effOver ? 1u : 0u,
        (unsigned)(vmActive ? g_h50StickySign1.load(std::memory_order_acquire) : 0u),
        (unsigned)(vmActive ? g_h50StickySign2.load(std::memory_order_acquire) : 0u),
        (unsigned)nextLim, (unsigned)nextDist,
        (unsigned)upSign, (unsigned)upDist,
        (unsigned)upSign2, (unsigned)upDist2,
        (vmActive && g_navGuiding) ? 1u : 0u,
        (unsigned)((vmActive && g_navGuiding) ? g_navIcon : 0u),
        (unsigned long)((vmActive && g_navGuiding) ? g_navDist : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[0] : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[1] : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[2] : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[3] : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[4] : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[5] : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[6] : 0u),
        (unsigned)(vmActive && g_laneActive ? g_laneOem[7] : 0u));
    if (on > 0 && static_cast<size_t>(on) < sizeof(osdLine)) {
      if (strcmp(osdLine, g_lastOsdLine) != 0 || elapsedSince(now, g_lastOsdEmitMs) >= kKeepaliveMs) {
        snprintf(g_lastOsdLine, sizeof(g_lastOsdLine), "%s", osdLine);
        g_lastOsdEmitMs = now;
        serialWriteLine(osdLine, static_cast<size_t>(on));
      }
    }
  }

  // Pump iCar C33 TPMS BLE Central client (independent of VietMap connection).
  g_tpms.tick(now, serialWriteLine);

  // Manage Instance 1 non-connectable FFF8 wakeup beacon for CarPlay Helper.
  const bool wakeSettled = liveActEn && vmActive &&
                           (elapsedSince(now, g_hudInfoOkMs.load(std::memory_order_relaxed)) >= kWakePostReadyDelayMs);
  const bool shouldWakeAdv = wakeSettled && !g_subCph.load(std::memory_order_acquire);
  if (shouldWakeAdv && !g_wakeAdvRunning) {
    NimBLEDevice::getAdvertising()->stop(kAdvInstWake);
    refreshWakeBeaconRandomAddr();
    if (NimBLEDevice::getAdvertising()->start(kAdvInstWake)) {
      g_wakeAdvRunning = true;
      g_lastWakeRotateMs = now;
      debugLogf("[WAKE] FFF8 beacon started\n");
    }
  } else if (shouldWakeAdv && g_wakeAdvRunning && (now - g_lastWakeRotateMs) >= kWakeRotateMs) {
    NimBLEDevice::getAdvertising()->stop(kAdvInstWake);
    refreshWakeBeaconRandomAddr();
    if (NimBLEDevice::getAdvertising()->start(kAdvInstWake)) {
      g_lastWakeRotateMs = now;
      debugLogf("[WAKE] FFF8 beacon rotated\n");
    } else {
      g_wakeAdvRunning = false;
    }
  } else if (!shouldWakeAdv && g_wakeAdvRunning) {
    NimBLEDevice::getAdvertising()->stop(kAdvInstWake);
    g_wakeAdvRunning = false;
    debugLogf("[WAKE] FFF8 beacon stopped\n");
  }

  // Enforce 1.5s lingering-ACL and 12.0s orphaned-ACL disconnect watchdogs.
  if (g_vmUnsubWatchdogActive.load(std::memory_order_acquire)) {
    if (vmSub) {
      g_vmUnsubWatchdogActive.store(false, std::memory_order_release);
    } else {
      const uint32_t unsubMs = g_vmUnsubWatchdogMs.load(std::memory_order_relaxed);
      if (elapsedSince(now, unsubMs) >= kVmUnsubGraceMs) {
        g_vmUnsubWatchdogActive.store(false, std::memory_order_release);
        const uint16_t h = g_conn.load(std::memory_order_acquire);
        if (h != BLE_HS_CONN_HANDLE_NONE) {
          debugLogf("[BLE] Force-releasing lingering ACL handle=%u\n", (unsigned)h);
          NimBLEDevice::getServer()->disconnect(h);
        }
      }
    }
  } else if (g_connected.load(std::memory_order_acquire) && !vmLinkReady) {
    if (elapsedSince(now, g_connSinceMs.load(std::memory_order_relaxed)) >= kVmOrphanAclGraceMs) {
      const uint16_t h = g_conn.load(std::memory_order_acquire);
      if (h != BLE_HS_CONN_HANDLE_NONE) {
        g_connSinceMs.store(now, std::memory_order_relaxed);
        debugLogf("[BLE] Force-releasing orphaned non-VietMap ACL handle=%u\n", (unsigned)h);
        NimBLEDevice::getServer()->disconnect(h);
      }
    }
  }

  const bool cphActive = g_subCph.load(std::memory_order_acquire) &&
                         (g_cphConn.load(std::memory_order_acquire) != BLE_HS_CONN_HANDLE_NONE);
  rgbLedUpdate(vmhud::RgbConnState(vmActive, g_cmuConnected.load(std::memory_order_relaxed), cphActive),
               now);

#if VMHUD_HAS_DISPLAY
  if (g_displayDirty.exchange(false, std::memory_order_relaxed) || (now - g_lastDisplayMs >= 500u)) {
    g_lastDisplayMs = now;

    DisplayState st;
    st.bleConnected     = g_connected.load(std::memory_order_relaxed);
    st.hudInfoOk        = g_hudInfoOk.load(std::memory_order_relaxed);
    st.notifySubscribed = vmSub;
    st.h50Mode          = vmSub;
    st.cphConnected     = cphActive;
    st.cmuConnected     = g_cmuConnected.load(std::memory_order_relaxed);
    st.overspeed        = g_hudOverspeed;
    st.postedLimit      = lim;
    st.nextLimit        = g_lastCphBuiltState.upcomingSpeedLimit;
    st.nextDist         = g_lastCphBuiltState.upcomingSpeedDistM;
    st.activeSignCode   = g_lastCphBuiltState.activeSignCode;
    st.activeSignDist   = g_lastCphBuiltState.activeSignDistM;
    st.navIcon          = g_navGuiding ? g_navIcon : 0;
    st.navDist          = g_navGuiding ? g_navDist : 0;
    st.currentSpeed     = g_currentSpeed.load(std::memory_order_relaxed);
    {
      std::lock_guard<std::mutex> guard(g_roadMutex);
      st.currentRoad = g_currentRoad;
    }
    st.lastEmittedLimit = g_lastEmittedLimit.load(std::memory_order_relaxed);
    st.splimTxCount     = g_splimTxCount.load(std::memory_order_relaxed);
    st.lastSplimMs      = g_lastSplimMs.load(std::memory_order_relaxed);
    st.camPktCount      = g_camPktCount.load(std::memory_order_relaxed);
    st.navPktCount      = g_navPktCount.load(std::memory_order_relaxed);
    st.hbPktCount       = g_hbPktCount.load(std::memory_order_relaxed);
    st.h50PktCount      = g_h50PktCount.load(std::memory_order_relaxed);
    st.h50LastCmd       = g_h50LastCmd.load(std::memory_order_relaxed);
    st.h50LastLen       = g_h50LastLen.load(std::memory_order_relaxed);
    st.h50HsMask        = g_h50HsMask.load(std::memory_order_relaxed);
    st.uptimeSec        = now / 1000u;

    displayUpdate(st);
  }
#endif

  delay(10);
}
