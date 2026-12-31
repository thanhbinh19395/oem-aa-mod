// SPDX-License-Identifier: AGPL-3.0-or-later
// ESP32-S3 USB CDC bridge for vmhud_bled --serial mode.
// Parses VietMap HUD lines (SPLIM/OVER/NEXTSPLIM/NAV/LANE/OSD) and iCar C33 TPMS
// lines (TPMS/TPMS_DEV/TPMS_SWAP_OK), forwards control commands back to ESP32,
// and produces unified OsdSnapshot structs for the Opera WebSocket server.
#pragma once

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include "tpms_state.h"
#include "vmhud_engine.h"

namespace vmhud_ble {

class Esp32SerialBridge {
 public:
  static constexpr uint64_t kSerialStaleMs  = 6000ull;
  static constexpr uint64_t kScanItemStale  = 15000ull;
  static constexpr uint64_t kScanAutoStopMs = 14000ull;
  static constexpr uint64_t kSpeedStaleMs   = 5000ull;
  static constexpr uint64_t kHbIntervalMs   = 2000ull;
  static constexpr uint64_t kReopenRetryMs  = 1500ull;

  using WriteFn = bool (*)(void *ctx, const char *data, size_t len);

  void setCallbacks(const EngineCallbacks &cb) { cb_ = cb; }
  void setWriteOverride(WriteFn fn, void *ctx) { writeFn_ = fn; writeCtx_ = ctx; }
  void setExplicitDevice(const char *dev) {
    snprintf(explicitDev_, sizeof(explicitDev_), "%s", dev ? dev : "");
  }

  void setCameraAlertsEnabled(bool en) { cameraAlertsEnabled_ = en; }
  void setLiveActivityEnabled(bool en) {
    if (liveActivityEnabled_ == en) return;
    liveActivityEnabled_ = en;
    sendLiveActivity();
  }
  void setOverTol(uint8_t tol) {
    overTol_ = (tol <= 20u) ? tol : 20u;
    sendOverTol();
  }
  void setDebugEnabled(bool en) {
    debugEnabled_ = en;
    sendHeartbeat();
  }

  int fd() const { return fd_; }
  bool isOpen() const { return fd_ >= 0 || writeFn_ != nullptr; }

  void closeSerial() {
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
    rxLen_ = 0u;
    rxDiscard_ = false;
  }

  void onCanOverspeed(int8_t overState, uint64_t nowMs) {
    if (overState < 0) {
      canOverActive_ = false;
      canOverspeed_ = false;
      lastCanOverMs_ = 0;
    } else {
      canOverActive_ = true;
      canOverspeed_ = (overState != 0);
      lastCanOverMs_ = nowMs ? nowMs : 1u;
    }
    if (overState != lastSentCanOver_) {
      lastSentCanOver_ = overState;
      char cmd[24];
      int n = snprintf(cmd, sizeof(cmd), "CANOVER %d", static_cast<int>(overState));
      if (n > 0) sendCmuCommand(cmd);
    }
  }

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

  bool sendCmuCommand(const char *cmd) {
    if (!cmd || !cmd[0]) return false;
    char buf[256];
    int n = snprintf(buf, sizeof(buf), "CMU:%s\n", cmd);
    if (n <= 0 || static_cast<size_t>(n) >= sizeof(buf)) return false;
    if (writeFn_) return writeFn_(writeCtx_, buf, static_cast<size_t>(n));
    if (fd_ < 0) return false;
    ssize_t w = write(fd_, buf, static_cast<size_t>(n));
    return w == static_cast<ssize_t>(n);
  }

  static bool isValidMac(const char *s) {
    if (!s || strlen(s) != 17u) return false;
    for (size_t i = 0; i < 17u; ++i) {
      if (i % 3u == 2u) {
        if (s[i] != ':') return false;
      } else if (!isxdigit(static_cast<unsigned char>(s[i]))) {
        return false;
      }
    }
    return true;
  }

  bool handleTpmsWsCmd(const char *cmd, uint64_t nowMs) {
    if (!cmd || !cmd[0]) return false;
    if (strcmp(cmd, "scan/1") == 0) {
      tpms_.scanning = true;
      tpms_.scanCount = 0;
      scanStartedMs_ = nowMs;
      return sendCmuCommand("TPMS_SCAN 1");
    }
    if (strcmp(cmd, "scan/0") == 0) {
      tpms_.scanning = false;
      return sendCmuCommand("TPMS_SCAN 0");
    }
    if (strcmp(cmd, "forget") == 0) {
      tpms_.tpmsConnected = false;
      tpms_.devMac[0] = '\0';
      tpms_.devName[0] = '\0';
      for (int i = 0; i < 4; ++i) tpms_.wheels[i] = TpmsWheelState{};
      return sendCmuCommand("TPMS_FORGET");
    }
    if (strncmp(cmd, "swap/", 5) == 0) {
      unsigned w1 = 0, w2 = 0;
      if (sscanf(cmd + 5, "%u/%u", &w1, &w2) != 2) return false;
      if (w1 < 1u || w1 > 4u || w2 < 1u || w2 > 4u || w1 == w2) return false;
      char out[32];
      snprintf(out, sizeof(out), "TPMS_SWAP %u %u", w1, w2);
      return sendCmuCommand(out);
    }
    if (strncmp(cmd, "pair/", 5) == 0) {
      char copy[128];
      snprintf(copy, sizeof(copy), "%s", cmd + 5);
      char *s1 = strchr(copy, '/');
      if (!s1) return false;
      *s1 = '\0';
      if (!isValidMac(copy)) return false;
      char *atStr = s1 + 1;
      char *s2 = strchr(atStr, '/');
      const char *name = "";
      if (s2) {
        *s2 = '\0';
        name = s2 + 1;
      }
      unsigned at = 0;
      if (atStr[0] == '1' && atStr[1] == '\0') at = 1u;
      else if (!(atStr[0] == '0' && atStr[1] == '\0')) return false;

      char cleanName[32];
      size_t o = 0;
      for (; name[o] != '\0' && o + 1u < sizeof(cleanName); ++o) {
        unsigned char c = static_cast<unsigned char>(name[o]);
        if (c < 0x20u || c == 0x7Fu || c == '|') break;
        cleanName[o] = static_cast<char>(c);
      }
      cleanName[o] = '\0';

      tpms_.scanning = false;
      char out[96];
      if (cleanName[0]) {
        snprintf(out, sizeof(out), "TPMS_PAIR %s %u %s", copy, at, cleanName);
      } else {
        snprintf(out, sizeof(out), "TPMS_PAIR %s %u", copy, at);
      }
      return sendCmuCommand(out);
    }
    return false;
  }

  void tick(uint64_t nowMs) {
    if (fd_ < 0 && !writeFn_ && nowMs >= nextOpenTryMs_) {
      nextOpenTryMs_ = nowMs + kReopenRetryMs;
      if (openSerialAuto()) {
        lastSentCanOver_ = -2;
        sendHeartbeat();
        sendLiveActivity();
        sendOverTol();
        if (canOverActive_) {
          sendCanOverNow();
        }
      }
    }

    if (canOverActive_ && lastCanOverMs_ != 0u &&
        elapsed(nowMs, lastCanOverMs_) > kSpeedStaleMs) {
      canOverActive_ = false;
      canOverspeed_ = false;
      lastCanOverMs_ = 0;
      if (lastSentCanOver_ != -1) {
        lastSentCanOver_ = -1;
        sendCmuCommand("CANOVER -1");
      }
    }

    if (isOpen() && (nowMs - lastHbMs_) >= kHbIntervalMs) {
      lastHbMs_ = nowMs;
      sendHeartbeat();
    }

    if (tpms_.esp32Connected && lastSerialRxMs_ != 0u &&
        elapsed(nowMs, lastSerialRxMs_) > kSerialStaleMs) {
      tpms_.esp32Connected = false;
      tpms_.tpmsConnected = false;
      tpms_.scanning = false;
      rawVmConnected_ = false;
      clearHudOutputs();
    }

    if (tpms_.scanning && scanStartedMs_ != 0u &&
        elapsed(nowMs, scanStartedMs_) >= kScanAutoStopMs) {
      tpms_.scanning = false;
    }

    // Prune stale scan entries.
    uint8_t out = 0;
    for (uint8_t i = 0; i < tpms_.scanCount; ++i) {
      if (elapsed(nowMs, tpms_.scanList[i].seenMs) <= kScanItemStale) {
        tpms_.scanList[out++] = tpms_.scanList[i];
      }
    }
    tpms_.scanCount = out;
  }

  void handleReadable(uint64_t nowMs) {
    if (fd_ < 0) return;
    char buf[512];
    bool gotAny = false;
    for (;;) {
      ssize_t n = read(fd_, buf, sizeof(buf));
      if (n > 0) {
        gotAny = true;
        for (ssize_t i = 0; i < n; ++i) {
          char c = buf[i];
          if (c == '\r') continue;
          if (c == '\n') {
            if (rxDiscard_) {
              rxDiscard_ = false;
              rxLen_ = 0u;
              continue;
            }
            rxBuf_[rxLen_] = '\0';
            if (rxLen_ > 0u) {
              feedLine(rxBuf_, nowMs);
            }
            rxLen_ = 0u;
          } else if (rxDiscard_) {
            continue;
          } else if (rxLen_ + 1u < sizeof(rxBuf_)) {
            rxBuf_[rxLen_++] = c;
          } else {
            rxLen_ = 0u;
            rxDiscard_ = true;
          }
        }
      } else if (n == 0) {
        if (!gotAny) closeSerial();
        return;
      } else {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return;
        closeSerial();
        return;
      }
    }
  }

  void feedLine(const char *line, uint64_t nowMs) {
    if (!line || !line[0]) return;
    const bool wasConn = tpms_.esp32Connected;
    lastSerialRxMs_ = nowMs ? nowMs : 1u;
    tpms_.esp32Connected = true;
    if (!wasConn) {
      sendHeartbeat();
      sendLiveActivity();
      sendOverTol();
      lastSentCanOver_ = -2;
      if (canOverActive_) {
        sendCanOverNow();
      }
    }

    if (strcmp(line, "PING") == 0) {
      return;
    }
    if (strncmp(line, "SPLIM ", 6) == 0) {
      int lim = atoi(line + 6);
      if (lim >= 5 && lim <= 200) {
        if (cb_.writeSplim) cb_.writeSplim(cb_.ctx, lim);
        if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      } else if (lim == 0) {
        if (cb_.clearSplim) cb_.clearSplim(cb_.ctx);
        if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      }
      return;
    }
    if (strncmp(line, "OVER ", 5) == 0) {
      int ov = atoi(line + 5);
      if (ov) {
        if (cb_.writeOver) cb_.writeOver(cb_.ctx);
      } else {
        if (cb_.clearOver) cb_.clearOver(cb_.ctx);
      }
      if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      return;
    }
    if (strncmp(line, "NEXTSPLIM ", 10) == 0) {
      unsigned id = 0, lim = 0, dist = 0;
      if (sscanf(line + 10, "%u %u %u", &id, &lim, &dist) == 3 && lim >= 5u && lim <= 200u) {
        if (cb_.writeNextSplim) cb_.writeNextSplim(cb_.ctx, id, static_cast<int>(lim), dist);
        if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      }
      return;
    }
    if (strcmp(line, "NAV OFF") == 0) {
      if (cb_.clearNav) cb_.clearNav(cb_.ctx);
      if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      return;
    }
    if (strncmp(line, "NAV ", 4) == 0) {
      int icon = 0;
      unsigned long dist = 0;
      int consumed = 0;
      if (sscanf(line + 4, "%d %lu%n", &icon, &dist, &consumed) >= 2 && icon >= 1 && icon <= 60) {
        const char *road = line + 4 + consumed;
        while (*road == ' ') ++road;
        if (cb_.writeNav) cb_.writeNav(cb_.ctx, icon, static_cast<uint32_t>(dist), road);
        if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      }
      return;
    }
    if (strcmp(line, "LANE OFF") == 0) {
      if (cb_.clearLane) cb_.clearLane(cb_.ctx);
      if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
      return;
    }
    if (strncmp(line, "LANE ", 5) == 0) {
      unsigned l[8] = {};
      if (sscanf(line + 5, "%u %u %u %u %u %u %u %u",
                 &l[0], &l[1], &l[2], &l[3], &l[4], &l[5], &l[6], &l[7]) == 8) {
        uint8_t lanes[8];
        bool ok = true;
        for (int i = 0; i < 8; ++i) {
          if (l[i] > 70u) { ok = false; break; }
          lanes[i] = static_cast<uint8_t>(l[i]);
        }
        if (ok) {
          if (cb_.writeLane) cb_.writeLane(cb_.ctx, lanes);
          if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
        }
      }
      return;
    }
    if (strncmp(line, "OSD ", 4) == 0) {
      parseOsdLine(line + 4, nowMs);
      return;
    }
    if (strcmp(line, "TPMS_SCAN_END") == 0) {
      tpms_.scanning = false;
      return;
    }
    if (strncmp(line, "TPMS_DEV ", 9) == 0) {
      parseTpmsDevLine(line + 9, nowMs);
      return;
    }
    if (strncmp(line, "TPMS_SWAP_OK ", 13) == 0) {
      unsigned w1 = 0, w2 = 0;
      if (sscanf(line + 13, "%u %u", &w1, &w2) == 2 &&
          w1 >= 1u && w1 <= 4u && w2 >= 1u && w2 <= 4u && w1 != w2) {
        tpms_.lastSwapW1 = static_cast<uint8_t>(w1);
        tpms_.lastSwapW2 = static_cast<uint8_t>(w2);
        if (++tpms_.swapSeq == 0u) tpms_.swapSeq = 1u;
      }
      return;
    }
    if (strncmp(line, "TPMS ", 5) == 0) {
      parseTpmsLine(line + 5);
      return;
    }
  }

  const OsdSnapshot &osdSnapshot(uint64_t nowMs, uint32_t *outSeq = nullptr) {
    OsdSnapshot snap{};
    const bool vmActive = rawVmConnected_ && tpms_.esp32Connected;
    snap.vietmapConnected = vmActive;

    const bool canFresh = canSpeedKmh_ >= 0 && lastCanSpeedMs_ != 0u &&
                          elapsed(nowMs, lastCanSpeedMs_) <= kSpeedStaleMs;
    const bool gpsFresh = vmActive && lastGpsRxMs_ != 0u &&
                          elapsed(nowMs, lastGpsRxMs_) <= kSpeedStaleMs;
    if (canFresh) {
      snap.displaySpeedKmh = canSpeedKmh_;
    } else if (gpsFresh) {
      snap.displaySpeedKmh = rawGpsSpeed_;
    } else {
      snap.displaySpeedKmh = -1;
    }

    if (vmActive) {
      const uint8_t lim = (rawLim_ >= 5u && rawLim_ <= 200u) ? rawLim_ : 0u;
      const bool canOverFresh = canOverActive_ && lastCanOverMs_ != 0u &&
                                elapsed(nowMs, lastCanOverMs_) <= kSpeedStaleMs;
      snap.postedSpeedLimit = lim;
      snap.overspeed = (lim != 0u) && (canOverFresh ? canOverspeed_ : rawOver_);
      snap.stickySign1 = rawSt1_;
      snap.stickySign2 = rawSt2_;
      if (rawNextLim_ >= 5u && rawNextLim_ <= 200u && rawNextLim_ != lim) {
        snap.upcomingSpeedLimit = rawNextLim_;
        snap.upcomingSpeedDistM = rawNextDist_;
      }

      const uint8_t rawS[2] = {rawU1_, rawU2_};
      const uint16_t rawD[2] = {rawU1d_, rawU2d_};
      uint8_t outS[2] = {0u, 0u};
      uint16_t outD[2] = {0u, 0u};
      size_t outN = 0;
      for (size_t i = 0; i < 2u; ++i) {
        if (rawS[i] == 0u) continue;
        if (!cameraAlertsEnabled_ && isCameraSignCode(rawS[i])) continue;
        if (outN > 0u && rawS[i] == outS[0]) continue;
        outS[outN] = rawS[i];
        outD[outN] = rawD[i];
        ++outN;
      }
      snap.upcomingSign1 = outS[0];
      snap.upcomingSign1DistM = outD[0];
      snap.upcomingSign2 = outS[1];
      snap.upcomingSign2DistM = outD[1];

      if (rawNav_ && rawNavIcon_ != 0u) {
        snap.navActive = true;
        snap.navIcon = rawNavIcon_;
        snap.navDistM = rawNavDist_;
      }

      uint8_t ln = 0;
      for (int i = 0; i < 8; ++i) {
        if (rawLanes_[i] != 0u) snap.lanes[ln++] = rawLanes_[i];
      }
      snap.laneCount = ln;
      snap.laneActive = (ln > 0u);
    }

    snap.tpms = tpms_;

    if (!snapInit_ || snap != lastSnap_) {
      lastSnap_ = snap;
      snapInit_ = true;
      if (++snapSeq_ == 0u) snapSeq_ = 1u;
    }
    if (outSeq) *outSeq = snapSeq_;
    return lastSnap_;
  }

 private:
  static inline uint64_t elapsed(uint64_t now, uint64_t ts) {
    return (now >= ts) ? (now - ts) : 0ull;
  }

  void sendHeartbeat() {
    sendCmuCommand(debugEnabled_ ? "HB DBG=1" : "HB DBG=0");
  }
  void sendLiveActivity() {
    sendCmuCommand(liveActivityEnabled_ ? "LIVEACT 1" : "LIVEACT 0");
  }
  void sendOverTol() {
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "OVERTOL %u", static_cast<unsigned>(overTol_));
    sendCmuCommand(cmd);
  }
  void sendCanOverNow() {
    const int8_t st = canOverActive_ ? (canOverspeed_ ? 1 : 0) : -1;
    lastSentCanOver_ = st;
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "CANOVER %d", static_cast<int>(st));
    sendCmuCommand(cmd);
  }

  void clearHudOutputs() {
    if (cb_.clearSplim) cb_.clearSplim(cb_.ctx);
    if (cb_.clearOver) cb_.clearOver(cb_.ctx);
    if (cb_.clearNav) cb_.clearNav(cb_.ctx);
    if (cb_.clearLane) cb_.clearLane(cb_.ctx);
    if (cb_.clearNextSplim) cb_.clearNextSplim(cb_.ctx);
    if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
  }

  bool openSerialAuto() {
    if (explicitDev_[0]) {
      return openSerialPath(explicitDev_);
    }
    static const char *const kPrefixes[] = {"ttyACM", "ttyUSB"};
    for (size_t p = 0; p < 2u; ++p) {
      DIR *dir = opendir("/dev");
      if (!dir) return false;
      const size_t plen = strlen(kPrefixes[p]);
      struct dirent *ent = nullptr;
      while ((ent = readdir(dir)) != nullptr) {
        if (strncmp(ent->d_name, kPrefixes[p], plen) == 0) {
          char cand[64];
          snprintf(cand, sizeof(cand), "/dev/%s", ent->d_name);
          if (openSerialPath(cand)) {
            closedir(dir);
            return true;
          }
        }
      }
      closedir(dir);
    }
    return false;
  }

  bool openSerialPath(const char *path) {
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return false;

    struct termios tio;
    memset(&tio, 0, sizeof(tio));
    if (tcgetattr(fd, &tio) == 0) {
      cfmakeraw(&tio);
      cfsetispeed(&tio, B115200);
      cfsetospeed(&tio, B115200);
      tio.c_cflag |= (CLOCAL | CREAD);
      tio.c_cc[VMIN] = 1;
      tio.c_cc[VTIME] = 0;
      (void)tcsetattr(fd, TCSANOW, &tio);
    }
    fd_ = fd;
    rxLen_ = 0u;
    rxDiscard_ = false;
    return true;
  }

  void parseOsdLine(const char *s, uint64_t nowMs) {
    unsigned c = 0, lim = 0, ov = 0, st1 = 0, st2 = 0, nlim = 0, nd = 0;
    unsigned u1 = 0, u1d = 0, u2 = 0, u2d = 0, nav = 0, ni = 0;
    int spd = -1;
    unsigned long ndi = 0;
    char lanesStr[64] = {};
    int got = sscanf(s, "%u %u %d %u %u %u %u %u %u %u %u %u %u %u %lu %63s",
                     &c, &lim, &spd, &ov, &st1, &st2, &nlim, &nd,
                     &u1, &u1d, &u2, &u2d, &nav, &ni, &ndi, lanesStr);
    if (got < 15) return;

    const bool prevVm = rawVmConnected_;
    const uint8_t prevLim = rawLim_;
    rawVmConnected_ = (c != 0u);
    rawLim_ = (lim <= 255u) ? static_cast<uint8_t>(lim) : 0u;
    rawGpsSpeed_ = (spd >= 0 && spd <= 300) ? static_cast<int16_t>(spd) : -1;
    if (rawGpsSpeed_ >= 0) lastGpsRxMs_ = nowMs ? nowMs : 1u;
    rawOver_ = (ov != 0u);
    rawSt1_ = static_cast<uint8_t>(st1 & 0xFFu);
    rawSt2_ = static_cast<uint8_t>(st2 & 0xFFu);
    rawNextLim_ = (nlim <= 255u) ? static_cast<uint8_t>(nlim) : 0u;
    rawNextDist_ = static_cast<uint16_t>((nd > 65535u) ? 65535u : nd);
    rawU1_ = static_cast<uint8_t>(u1 & 0xFFu);
    rawU1d_ = static_cast<uint16_t>((u1d > 65535u) ? 65535u : u1d);
    rawU2_ = static_cast<uint8_t>(u2 & 0xFFu);
    rawU2d_ = static_cast<uint16_t>((u2d > 65535u) ? 65535u : u2d);
    rawNav_ = (nav != 0u);
    rawNavIcon_ = static_cast<uint8_t>(ni & 0xFFu);
    rawNavDist_ = static_cast<uint32_t>(ndi);

    memset(rawLanes_, 0, sizeof(rawLanes_));
    if (got >= 16 && lanesStr[0]) {
      const char *p = lanesStr;
      for (int i = 0; i < 8 && *p; ++i) {
        unsigned long v = strtoul(p, const_cast<char **>(&p), 10);
        rawLanes_[i] = (v <= 70ul) ? static_cast<uint8_t>(v) : 0u;
        if (*p == ',') ++p;
        else break;
      }
    }
    if (prevVm && !rawVmConnected_) {
      clearHudOutputs();
    } else if (rawVmConnected_ && prevLim != 0u && rawLim_ == 0u) {
      if (cb_.clearSplim) cb_.clearSplim(cb_.ctx);
      if (cb_.clearOver) cb_.clearOver(cb_.ctx);
      if (cb_.wakeHud) cb_.wakeHud(cb_.ctx, 'W');
    }
  }

  void parseTpmsLine(const char *s) {
    char copy[320];
    snprintf(copy, sizeof(copy), "%s", s);
    char *bar1 = strchr(copy, '|');
    const char *name = "";
    const char *mac = "";
    if (bar1) {
      *bar1 = '\0';
      name = bar1 + 1;
      char *bar2 = strchr(bar1 + 1, '|');
      if (bar2) {
        *bar2 = '\0';
        mac = bar2 + 1;
      }
    }

    unsigned conn = 0;
    int p[4], t[4];
    unsigned a[4], age[4];
    int got = sscanf(copy, "%u %d %d %u %u %d %d %u %u %d %d %u %u %d %d %u %u",
                     &conn,
                     &p[0], &t[0], &a[0], &age[0],
                     &p[1], &t[1], &a[1], &age[1],
                     &p[2], &t[2], &a[2], &age[2],
                     &p[3], &t[3], &a[3], &age[3]);
    if (got != 17) return;

    tpms_.tpmsConnected = (conn != 0u);
    for (int i = 0; i < 4; ++i) {
      tpms_.wheels[i].bar100 = static_cast<int16_t>(p[i]);
      tpms_.wheels[i].tempC  = static_cast<int16_t>(t[i]);
      tpms_.wheels[i].alarm  = static_cast<uint8_t>(a[i] & 0xFFu);
      tpms_.wheels[i].ageS   = static_cast<uint16_t>((age[i] > 9999u) ? 9999u : age[i]);
    }
    snprintf(tpms_.devName, sizeof(tpms_.devName), "%s", name);
    snprintf(tpms_.devMac, sizeof(tpms_.devMac), "%s", mac);
  }

  void parseTpmsDevLine(const char *s, uint64_t nowMs) {
    char mac[18] = {};
    unsigned at = 0;
    int rssi = -127;
    int consumed = 0;
    if (sscanf(s, "%17s %u %d%n", mac, &at, &rssi, &consumed) < 3) return;
    if (!isValidMac(mac)) return;
    const char *name = s + consumed;
    while (*name == ' ') ++name;

    int idx = -1;
    for (uint8_t i = 0; i < tpms_.scanCount; ++i) {
      if (strcmp(tpms_.scanList[i].mac, mac) == 0) {
        idx = static_cast<int>(i);
        break;
      }
    }
    if (idx < 0) {
      if (tpms_.scanCount < TpmsSnapshot::kMaxScanItems) {
        idx = static_cast<int>(tpms_.scanCount++);
      } else {
        // Replace weakest entry if new one is stronger.
        int weak = 0;
        for (uint8_t i = 1; i < TpmsSnapshot::kMaxScanItems; ++i) {
          if (tpms_.scanList[i].rssi < tpms_.scanList[weak].rssi) weak = static_cast<int>(i);
        }
        if (rssi <= tpms_.scanList[weak].rssi) return;
        idx = weak;
      }
    }

    TpmsScanItem &it = tpms_.scanList[idx];
    snprintf(it.mac, sizeof(it.mac), "%s", mac);
    it.addrType = (at <= 1u) ? static_cast<uint8_t>(at) : 0u;
    it.rssi = static_cast<int8_t>((rssi < -127) ? -127 : (rssi > 0 ? 0 : rssi));
    snprintf(it.name, sizeof(it.name), "%s", name[0] ? name : "TPMS");
    it.seenMs = nowMs ? nowMs : 1u;

    // Sort scan list descending by RSSI.
    for (uint8_t i = 0; i < tpms_.scanCount; ++i) {
      for (uint8_t j = static_cast<uint8_t>(i + 1u); j < tpms_.scanCount; ++j) {
        if (tpms_.scanList[j].rssi > tpms_.scanList[i].rssi) {
          TpmsScanItem tmp = tpms_.scanList[i];
          tpms_.scanList[i] = tpms_.scanList[j];
          tpms_.scanList[j] = tmp;
        }
      }
    }
  }

  EngineCallbacks cb_{};
  WriteFn         writeFn_ = nullptr;
  void           *writeCtx_ = nullptr;
  char            explicitDev_[128] = {};
  int             fd_ = -1;
  char            rxBuf_[512]{};
  size_t          rxLen_ = 0u;
  bool            rxDiscard_ = false;

  bool     cameraAlertsEnabled_ = false;
  bool     liveActivityEnabled_ = false;
  uint8_t  overTol_ = 0u;
  bool     debugEnabled_ = false;

  int16_t  canSpeedKmh_ = -1;
  uint64_t lastCanSpeedMs_ = 0u;
  bool     canOverActive_ = false;
  bool     canOverspeed_ = false;
  uint64_t lastCanOverMs_ = 0u;
  int8_t   lastSentCanOver_ = -2;

  uint64_t lastSerialRxMs_ = 0u;
  uint64_t lastHbMs_ = 0u;
  uint64_t nextOpenTryMs_ = 0u;
  uint64_t scanStartedMs_ = 0u;

  bool     rawVmConnected_ = false;
  uint8_t  rawLim_ = 0u;
  int16_t  rawGpsSpeed_ = -1;
  uint64_t lastGpsRxMs_ = 0u;
  bool     rawOver_ = false;
  uint8_t  rawSt1_ = 0u;
  uint8_t  rawSt2_ = 0u;
  uint8_t  rawNextLim_ = 0u;
  uint16_t rawNextDist_ = 0u;
  uint8_t  rawU1_ = 0u;
  uint16_t rawU1d_ = 0u;
  uint8_t  rawU2_ = 0u;
  uint16_t rawU2d_ = 0u;
  bool     rawNav_ = false;
  uint8_t  rawNavIcon_ = 0u;
  uint32_t rawNavDist_ = 0u;
  uint8_t  rawLanes_[8]{};

  TpmsSnapshot tpms_{};
  OsdSnapshot  lastSnap_{};
  bool         snapInit_ = false;
  uint32_t     snapSeq_ = 1u;
};

}  // namespace vmhud_ble
