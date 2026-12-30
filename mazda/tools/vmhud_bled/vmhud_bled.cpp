// SPDX-License-Identifier: AGPL-3.0-or-later
//
// vmhud_bled — On-CMU BLE GATT bridge (VietMap H50 + CarPlay Helper FFF8)
// running over tpmsbt's ttyLE PTY, writing RAM-only /tmp/* files and waking
// libpatch-blmjcicarplay via abstract @vmhud_hud (<1 ms). Zero ESP32, zero eMMC wear.

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "ble_gatt_server.h"
#include "common/vmhud_ipc.h"
#include "esp32_serial_bridge.h"
#include "hci_le_transport.h"
#include "osd_ws_server.h"
#include "vmhud_engine.h"

namespace {

constexpr const char *kSplimPath       = "/tmp/splim";
constexpr const char *kSplimTmp        = "/tmp/splim.tmp";
constexpr const char *kSplimOverPath   = "/tmp/splim_over";
constexpr const char *kSplimOverTmp    = "/tmp/splim_over.tmp";
constexpr const char *kVmnavPath       = "/tmp/vmnav";
constexpr const char *kVmnavTmp        = "/tmp/vmnav.tmp";
constexpr const char *kVmlanePath      = "/tmp/vmlane";
constexpr const char *kVmlaneTmp       = "/tmp/vmlane.tmp";
constexpr const char *kVmnextPath      = "/tmp/vmnextsplim";
constexpr const char *kVmnextTmp       = "/tmp/vmnextsplim.tmp";
constexpr const char *kDebugFlagPath   = "/tmp/vmhud_debug";
constexpr const char *kDebugFlagTmp    = "/tmp/vmhud_debug.tmp";
constexpr const char *kBridgeLogPath   = "/tmp/carplay_bridge.log";
constexpr const char *kBledLogPath     = "/tmp/vmhud_bled.log";
constexpr const char *kDaemonLogPath   = "/tmp/vmhud_bled_daemon.log";
constexpr const char *kShimJsonPath    = "/tmp/vmhud-ble/shim.json";
constexpr const char *kMuxLogPath      = "/tmp/vmhud-ble/mux.log";
constexpr const char *kBootLogPath     = "/tmp/vmhud-ble/boot.log";
constexpr size_t      kBledLogMax      = 32u * 1024u;
constexpr const char *kLockPath        = "/tmp/vmhud_bled.lock";
constexpr const char *kHudWakeSockName = "vmhud_hud";
constexpr const char *kCanSockName     = "vmhud_can";
constexpr const char *kOverTolPersistDir  = "/data_persist/vmhud-ble";
constexpr const char *kOverTolPersistTmp  = "/data_persist/vmhud-ble/over_tol.tmp";
constexpr const char *kOverTolPersistPath = "/data_persist/vmhud-ble/over_tol";
constexpr const char *kOsdPrefsPath       = "/data_persist/vmhud-osd/prefs";
constexpr const char *kOsdTokenPath       = "/data_persist/vmhud-osd/token";
constexpr uint16_t    kOsdWsPort          = 8986u;
constexpr const char *kDefaultTtyLe       = "/tmp/vmhud-ble/ttyLE";

volatile sig_atomic_t g_stop = 0;
int g_lockFd = -1;
int g_wakeFd = -1;
int g_canFd = -1;
int g_logFd = -1;
bool g_debugEnabled = false;

void onSignal(int /*sig*/) { g_stop = 1; }

struct timespec monotonicTimespec() {
  struct timespec ts {};
#ifdef __linux__
  if (syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts) == 0) {
    return ts;
  }
#else
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
    return ts;
  }
#endif
  ts.tv_sec = time(nullptr);
  ts.tv_nsec = 0;
  return ts;
}

long monotonicSec() {
  return static_cast<long>(monotonicTimespec().tv_sec);
}

void closeBledLog() {
  if (g_logFd >= 0) {
    close(g_logFd);
    g_logFd = -1;
  }
}

void bledLogf(int isError, const char *fmt, ...) {
  if (!isError && !g_debugEnabled) return;

  char buf[320];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  size_t len = (static_cast<size_t>(n) < sizeof(buf)) ? static_cast<size_t>(n) : (sizeof(buf) - 1u);

  if (isError) {
    fprintf(stderr, "[VMHUD-BLE] %.*s%s", static_cast<int>(len), buf,
            (buf[len - 1u] == '\n') ? "" : "\n");
  }

  if (g_logFd < 0) {
    g_logFd = open(kBledLogPath, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
  }
  if (g_logFd >= 0) {
    struct stat st {};
    if (fstat(g_logFd, &st) == 0 && static_cast<size_t>(st.st_size) >= kBledLogMax) {
      (void)!ftruncate(g_logFd, 0);
    }
    const struct timespec ts = monotonicTimespec();
    char tbuf[32];
    const int tlen = snprintf(tbuf, sizeof(tbuf), "[%ld.%03ld] ",
                              static_cast<long>(ts.tv_sec),
                              static_cast<long>(ts.tv_nsec / 1000000L));
    if (tlen > 0) {
      const size_t tw = (static_cast<size_t>(tlen) < sizeof(tbuf))
                            ? static_cast<size_t>(tlen)
                            : (sizeof(tbuf) - 1u);
      (void)!write(g_logFd, tbuf, tw);
    }
    static const char kTag[] = "[VMHUD-BLE] ";
    (void)!write(g_logFd, kTag, sizeof(kTag) - 1u);
    (void)!write(g_logFd, buf, len);
    if (buf[len - 1u] != '\n') (void)!write(g_logFd, "\n", 1);
  }
}

bool atomicWriteFile(const char *tmpPath, const char *finalPath, const char *data, size_t len) {
  int fd = open(tmpPath, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) return false;
  ssize_t wn = write(fd, data, len);
  int cRc = close(fd);
  if (wn != static_cast<ssize_t>(len) || cRc != 0) {
    unlink(tmpPath);
    return false;
  }
  if (rename(tmpPath, finalPath) != 0) {
    unlink(tmpPath);
    return false;
  }
  return true;
}

void initWakeSocket() {
  if (g_wakeFd >= 0) return;
  int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
  if (fd < 0) return;
  int fl = fcntl(fd, F_GETFL, 0);
  if (fl >= 0) (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
  (void)fcntl(fd, F_SETFD, FD_CLOEXEC);
  g_wakeFd = fd;
}

void closeWakeSocket() {
  if (g_wakeFd >= 0) {
    close(g_wakeFd);
    g_wakeFd = -1;
  }
}

void initCanSocket() {
  if (g_canFd >= 0) return;
  int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
  if (fd < 0) return;
  int fl = fcntl(fd, F_GETFL, 0);
  if (fl >= 0) (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
  (void)fcntl(fd, F_SETFD, FD_CLOEXEC);

  struct sockaddr_un addr {};
  addr.sun_family = AF_UNIX;
  const size_t nameLen = strlen(kCanSockName);
  addr.sun_path[0] = '\0';
  memcpy(addr.sun_path + 1, kCanSockName, nameLen);
  const socklen_t addrLen =
      static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + 1u + nameLen);

  if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), addrLen) != 0) {
    bledLogf(1, "bind(@%s) failed: %s", kCanSockName, strerror(errno));
    close(fd);
    return;
  }
  g_canFd = fd;
}

void closeCanSocket() {
  if (g_canFd >= 0) {
    close(g_canFd);
    g_canFd = -1;
  }
}

uint8_t loadPersistedOverTol() {
  int fd = open(kOverTolPersistPath, O_RDONLY | O_CLOEXEC);
  if (fd < 0) return 0u;
  char buf[16];
  ssize_t n = read(fd, buf, sizeof(buf) - 1u);
  close(fd);
  if (n <= 0) return 0u;
  buf[n] = '\0';
  char *end = nullptr;
  long v = strtol(buf, &end, 10);
  if (end == buf || v < 0L || v > 20L) return 0u;
  return static_cast<uint8_t>(v);
}

void drainCanSocket(vmhud_ble::VmhudEngine &engine) {
  if (g_canFd < 0) return;
  uint8_t buf[64];
  ssize_t n;
  while ((n = recv(g_canFd, buf, sizeof(buf), MSG_DONTWAIT)) > 0) {
    const uint64_t nowMs = vmhud_ble::monotonicMs();
    if (n == 4 && buf[0] == 'S') {
      const int8_t overState = static_cast<int8_t>(buf[1]);
      const uint16_t rawSpd = static_cast<uint16_t>(buf[2]) |
                              (static_cast<uint16_t>(buf[3]) << 8);
      const int16_t kmh = (rawSpd == 0xFFFFu) ? -1 : static_cast<int16_t>(rawSpd);
      engine.onCanSpeed(kmh, overState, nowMs);
      continue;
    }
    for (ssize_t i = 0; i < n; ++i) {
      const char ch = static_cast<char>(buf[i]);
      if (ch == 'O') {
        engine.onCanOverspeed(1, nowMs);
      } else if (ch == 'o') {
        engine.onCanOverspeed(0, nowMs);
      } else if (ch == 'C') {
        engine.onCanOverspeed(-1, nowMs);
      }
    }
  }
}

bool notifyHudPacket(const void *buf, size_t len) {
  if (g_wakeFd < 0 || !buf || len == 0) return false;
  struct sockaddr_un addr {};
  addr.sun_family = AF_UNIX;
  const size_t nameLen = strlen(kHudWakeSockName);
  addr.sun_path[0] = '\0';
  memcpy(addr.sun_path + 1, kHudWakeSockName, nameLen);
  const socklen_t addrLen =
      static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + 1u + nameLen);
#ifdef MSG_NOSIGNAL
  const int flags = MSG_DONTWAIT | MSG_NOSIGNAL;
#else
  const int flags = MSG_DONTWAIT;
#endif
  ssize_t sent = sendto(g_wakeFd, buf, len, flags,
                        reinterpret_cast<const struct sockaddr *>(&addr), addrLen);
  return sent == static_cast<ssize_t>(len);
}

void notifyHudEvent(char code) {
  (void)notifyHudPacket(&code, 1u);
}

int acquireLock() {
  g_lockFd = open(kLockPath, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
  if (g_lockFd < 0) {
    fprintf(stderr, "[VMHUD-BLE] open lock failed: %s\n", strerror(errno));
    return -1;
  }
  if (flock(g_lockFd, LOCK_EX | LOCK_NB) != 0) {
    fprintf(stderr, "[VMHUD-BLE] already running (lock busy)\n");
    close(g_lockFd);
    g_lockFd = -1;
    return -1;
  }
  return 0;
}

void releaseLock() {
  if (g_lockFd >= 0) {
    flock(g_lockFd, LOCK_UN);
    close(g_lockFd);
    g_lockFd = -1;
  }
}

enum TmpSlot {
  kTmpSplim = 0,
  kTmpOver  = 1,
  kTmpNext  = 2,
  kTmpNav   = 3,
  kTmpLane  = 4,
};

struct DaemonCtx {
  vmhud_ble::HciLeTransport    *hci = nullptr;
  vmhud_ble::BleGattServer     *gatt = nullptr;
  vmhud_ble::VmhudEngine       *engine = nullptr;
  vmhud_ble::Esp32SerialBridge *serial = nullptr;
  vmhud_ble::OsdWsServer       *osd = nullptr;
  VmhudIpcPacket                ipcState;
  bool                          ipcDirty = false;
  bool                          tmpDirty[5] = {};
  bool                          needReAdv = false;
  bool                          muxLeReady = false;
};

bool pushIpcSnapshot(DaemonCtx *d) {
  if (!d) return false;
  const bool ok = notifyHudPacket(&d->ipcState, sizeof(d->ipcState));
  d->ipcDirty = !ok;
  return ok;
}

void cbWriteSplim(void *ctx, int limit) {
  if (limit < 5 || limit > 200) return;
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.splim = static_cast<uint8_t>(limit);
    if (pushIpcSnapshot(d)) {
      if (d->tmpDirty[kTmpSplim]) {
        unlink(kSplimPath);
        unlink(kSplimTmp);
        d->tmpDirty[kTmpSplim] = false;
      }
      return;
    }
  }
  char buf[48];
  int n = snprintf(buf, sizeof(buf), "%d %ld\n", limit, monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    if (atomicWriteFile(kSplimTmp, kSplimPath, buf, static_cast<size_t>(n)) && d) {
      d->tmpDirty[kTmpSplim] = true;
    }
  }
}

void cbClearSplim(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.splim = 0u;
    (void)pushIpcSnapshot(d);
    if (!d->tmpDirty[kTmpSplim]) return;
    d->tmpDirty[kTmpSplim] = false;
  }
  unlink(kSplimPath);
  unlink(kSplimTmp);
}

void cbWriteOver(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags |= VMHUD_IPC_FLAG_OVER;
    if (pushIpcSnapshot(d)) {
      if (d->tmpDirty[kTmpOver]) {
        unlink(kSplimOverPath);
        unlink(kSplimOverTmp);
        d->tmpDirty[kTmpOver] = false;
      }
      return;
    }
  }
  char buf[48];
  int n = snprintf(buf, sizeof(buf), "1 %ld\n", monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    if (atomicWriteFile(kSplimOverTmp, kSplimOverPath, buf, static_cast<size_t>(n)) && d) {
      d->tmpDirty[kTmpOver] = true;
    }
  }
}

void cbClearOver(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags &= static_cast<uint8_t>(~VMHUD_IPC_FLAG_OVER);
    (void)pushIpcSnapshot(d);
    if (!d->tmpDirty[kTmpOver]) return;
    d->tmpDirty[kTmpOver] = false;
  }
  unlink(kSplimOverPath);
  unlink(kSplimOverTmp);
}

void cbWriteNextSplim(void *ctx, uint32_t id, int limit, uint32_t distM) {
  if (id == 0 || limit < 5 || limit > 200 || distM > 999000u) return;
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags |= VMHUD_IPC_FLAG_NEXT;
    d->ipcState.next_id = id;
    d->ipcState.next_limit = static_cast<uint8_t>(limit);
    d->ipcState.next_dist_m = distM;
    if (pushIpcSnapshot(d)) {
      if (d->tmpDirty[kTmpNext]) {
        unlink(kVmnextPath);
        unlink(kVmnextTmp);
        d->tmpDirty[kTmpNext] = false;
      }
      return;
    }
  }
  char buf[80];
  int n = snprintf(buf, sizeof(buf), "%lu %d %lu %ld\n",
                   static_cast<unsigned long>(id), limit,
                   static_cast<unsigned long>(distM), monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    if (atomicWriteFile(kVmnextTmp, kVmnextPath, buf, static_cast<size_t>(n)) && d) {
      d->tmpDirty[kTmpNext] = true;
    }
  }
}

void cbClearNextSplim(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags &= static_cast<uint8_t>(~VMHUD_IPC_FLAG_NEXT);
    d->ipcState.next_id = 0u;
    d->ipcState.next_limit = 0u;
    d->ipcState.next_dist_m = 0u;
    (void)pushIpcSnapshot(d);
    if (!d->tmpDirty[kTmpNext]) return;
    d->tmpDirty[kTmpNext] = false;
  }
  unlink(kVmnextPath);
  unlink(kVmnextTmp);
}

void cbWriteNav(void *ctx, int icon, uint32_t distM, const char *road) {
  if (icon < 1 || icon > 60 || distM > 999000u) return;
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags |= VMHUD_IPC_FLAG_NAV;
    d->ipcState.nav_icon = static_cast<uint8_t>(icon);
    d->ipcState.nav_dist_m = distM;
    vmhud_ipc_set_road(&d->ipcState, road);
    if (pushIpcSnapshot(d)) {
      if (d->tmpDirty[kTmpNav]) {
        unlink(kVmnavPath);
        unlink(kVmnavTmp);
        d->tmpDirty[kTmpNav] = false;
      }
      return;
    }
  }
  char buf[320];
  int n;
  long ts = monotonicSec();
  if (road && road[0]) {
    n = snprintf(buf, sizeof(buf), "%d %lu %ld %s\n", icon,
                 static_cast<unsigned long>(distM), ts, road);
  } else {
    n = snprintf(buf, sizeof(buf), "%d %lu %ld\n", icon,
                 static_cast<unsigned long>(distM), ts);
  }
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    if (atomicWriteFile(kVmnavTmp, kVmnavPath, buf, static_cast<size_t>(n)) && d) {
      d->tmpDirty[kTmpNav] = true;
    }
  }
}

void cbClearNav(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags &= static_cast<uint8_t>(~VMHUD_IPC_FLAG_NAV);
    d->ipcState.nav_icon = 0u;
    d->ipcState.nav_dist_m = 0u;
    vmhud_ipc_set_road(&d->ipcState, nullptr);
    (void)pushIpcSnapshot(d);
    if (!d->tmpDirty[kTmpNav]) return;
    d->tmpDirty[kTmpNav] = false;
  }
  unlink(kVmnavPath);
  unlink(kVmnavTmp);
}

void cbWriteLane(void *ctx, const uint8_t lanes[8]) {
  if (!lanes) return;
  for (int i = 0; i < 8; ++i) {
    if (lanes[i] > 70u) return;
  }
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags |= VMHUD_IPC_FLAG_LANE;
    memcpy(d->ipcState.lanes, lanes, 8u);
    if (pushIpcSnapshot(d)) {
      if (d->tmpDirty[kTmpLane]) {
        unlink(kVmlanePath);
        unlink(kVmlaneTmp);
        d->tmpDirty[kTmpLane] = false;
      }
      return;
    }
  }
  char buf[64];
  int n = snprintf(buf, sizeof(buf), "%u %u %u %u %u %u %u %u %ld\n",
                   lanes[0], lanes[1], lanes[2], lanes[3],
                   lanes[4], lanes[5], lanes[6], lanes[7], monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    if (atomicWriteFile(kVmlaneTmp, kVmlanePath, buf, static_cast<size_t>(n)) && d) {
      d->tmpDirty[kTmpLane] = true;
    }
  }
}

void cbClearLane(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d) {
    d->ipcState.flags &= static_cast<uint8_t>(~VMHUD_IPC_FLAG_LANE);
    memset(d->ipcState.lanes, 0, 8u);
    (void)pushIpcSnapshot(d);
    if (!d->tmpDirty[kTmpLane]) return;
    d->tmpDirty[kTmpLane] = false;
  }
  unlink(kVmlanePath);
  unlink(kVmlaneTmp);
}

void cbWakeHud(void *ctx, char code) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (code == 'W' && d) {
    if (d->ipcDirty) {
      if (!pushIpcSnapshot(d)) {
        notifyHudEvent('W');
      }
    }
    return;
  }
  notifyHudEvent(code);
}

void applyDebugModeLocal(int enabled) {
  if (enabled) {
    (void)atomicWriteFile(kDebugFlagTmp, kDebugFlagPath, "1\n", 2u);
    g_debugEnabled = true;
    bledLogf(0, "debug mode ENABLED");
  } else {
    g_debugEnabled = false;
    closeBledLog();
    unlink(kDebugFlagPath);
    unlink(kDebugFlagTmp);
    (void)truncate(kBridgeLogPath, 0);
    (void)truncate(kBledLogPath, 0);
  }
}

void persistOverTolLocal(DaemonCtx *d, uint8_t tol) {
  const uint8_t clamped = (tol <= 20u) ? tol : 20u;
  struct stat st {};
  if (stat(kOverTolPersistDir, &st) == 0 && S_ISDIR(st.st_mode)) {
    char buf[16];
    int n = snprintf(buf, sizeof(buf), "%u\n", static_cast<unsigned>(clamped));
    if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
      (void)atomicWriteFile(kOverTolPersistTmp, kOverTolPersistPath, buf, static_cast<size_t>(n));
    }
  }
  if (d) {
    d->ipcState.over_tol = clamped;
    (void)pushIpcSnapshot(d);
  }
}

void cbSetDebugMode(void *ctx, int enabled) {
  applyDebugModeLocal(enabled);
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->osd && d->osd->isRunning()) {
    vmhud_ble::OsdPrefs p = d->osd->prefs();
    const uint8_t want = enabled ? 1u : 0u;
    if (p.debug != want) {
      p.debug = want;
      if (p.rev < 2147483647u) ++p.rev;
      else p.rev = 1u;
      d->osd->updatePrefsExternal(p);
    }
  }
}

void cbSetOverTol(void *ctx, uint8_t tol) {
  const uint8_t clamped = (tol <= 20u) ? tol : 20u;
  auto *d = static_cast<DaemonCtx *>(ctx);
  persistOverTolLocal(d, clamped);
  if (d && d->osd && d->osd->isRunning()) {
    vmhud_ble::OsdPrefs p = d->osd->prefs();
    if (p.overTol != clamped) {
      p.overTol = clamped;
      if (p.rev < 2147483647u) ++p.rev;
      else p.rev = 1u;
      d->osd->updatePrefsExternal(p);
    }
  }
}

void onOsdPrefsChanged(void *ctx, const vmhud_ble::OsdPrefs &prev, const vmhud_ble::OsdPrefs &next) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (!d) return;
  if (next.liveActivity != prev.liveActivity) {
    if (d->engine) d->engine->setLiveActivityEnabled(next.liveActivity != 0u);
    if (d->serial) d->serial->setLiveActivityEnabled(next.liveActivity != 0u);
    bledLogf(0, "OSD live_activity=%u", static_cast<unsigned>(next.liveActivity));
  }
  if (next.cameraAlerts != prev.cameraAlerts) {
    if (d->engine) d->engine->setCameraAlertsEnabled(next.cameraAlerts != 0u);
    if (d->serial) d->serial->setCameraAlertsEnabled(next.cameraAlerts != 0u);
    bledLogf(0, "OSD camera_alerts=%u", static_cast<unsigned>(next.cameraAlerts));
  }
  if (next.overTol != prev.overTol) {
    if (d->engine) d->engine->setOverTol(next.overTol);
    if (d->serial) d->serial->setOverTol(next.overTol);
    persistOverTolLocal(d, next.overTol);
    bledLogf(0, "OSD over_tol=%u", static_cast<unsigned>(next.overTol));
  }
  if (next.debug != prev.debug) {
    if (d->engine) d->engine->setDebugEnabled(next.debug != 0u);
    if (d->serial) d->serial->setDebugEnabled(next.debug != 0u);
    applyDebugModeLocal(next.debug ? 1 : 0);
    notifyHudEvent(next.debug ? 'D' : 'd');
  }
}

void onTpmsWsCmd(void *ctx, const char *cmd) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (!d || !d->serial || !cmd) return;
  if (!d->serial->handleTpmsWsCmd(cmd, vmhud_ble::monotonicMs())) {
    bledLogf(0, "TPMS cmd rejected: %s", cmd);
  }
}

void drainCanSocketSerial(vmhud_ble::Esp32SerialBridge &serial) {
  if (g_canFd < 0) return;
  uint8_t buf[64];
  ssize_t n;
  while ((n = recv(g_canFd, buf, sizeof(buf), MSG_DONTWAIT)) > 0) {
    const uint64_t nowMs = vmhud_ble::monotonicMs();
    if (n == 4 && buf[0] == 'S') {
      const int8_t overState = static_cast<int8_t>(buf[1]);
      const uint16_t rawSpd = static_cast<uint16_t>(buf[2]) |
                              (static_cast<uint16_t>(buf[3]) << 8);
      const int16_t kmh = (rawSpd == 0xFFFFu) ? -1 : static_cast<int16_t>(rawSpd);
      serial.onCanSpeed(kmh, overState, nowMs);
      continue;
    }
    for (ssize_t i = 0; i < n; ++i) {
      const char ch = static_cast<char>(buf[i]);
      if (ch == 'O') serial.onCanSpeed(-1, 1, nowMs);
      else if (ch == 'o') serial.onCanSpeed(-1, 0, nowMs);
      else if (ch == 'C') serial.onCanSpeed(-1, -1, nowMs);
    }
  }
}

void cbLog(void *, int isError, const char *msg);

int runSerialBridgeMode(const char *explicitDev) {
  signal(SIGPIPE, SIG_IGN);
  signal(SIGTERM, onSignal);
  signal(SIGINT, onSignal);

  long maxFd = sysconf(_SC_OPEN_MAX);
  if (maxFd < 256) maxFd = 256;
  if (maxFd > 1024) maxFd = 1024;
  for (int fd = 3; fd < static_cast<int>(maxFd); ++fd) close(fd);

  if (acquireLock() != 0) return 1;

  initWakeSocket();
  initCanSocket();

  cbClearSplim(nullptr);
  cbClearOver(nullptr);
  cbClearNav(nullptr);
  cbClearLane(nullptr);
  cbClearNextSplim(nullptr);

  vmhud_ble::OsdPrefs osdPrefs;
  if (!vmhud_ble::loadOsdPrefs(kOsdPrefsPath, osdPrefs)) {
    osdPrefs.overTol = loadPersistedOverTol();
  }
  if (osdPrefs.debug != 0u) {
    applyDebugModeLocal(1);
    notifyHudEvent('D');
  } else {
    unlink(kDebugFlagPath);
    unlink(kDebugFlagTmp);
    unlink(kBledLogPath);
    g_debugEnabled = false;
  }

  vmhud_ble::Esp32SerialBridge serial;
  vmhud_ble::OsdWsServer osdServer;

  DaemonCtx dctx;
  dctx.serial = &serial;
  dctx.osd = &osdServer;
  vmhud_ipc_init(&dctx.ipcState);
  dctx.ipcState.over_tol = osdPrefs.overTol;

  vmhud_ble::EngineCallbacks ecb;
  ecb.ctx = &dctx;
  ecb.writeSplim = cbWriteSplim;
  ecb.clearSplim = cbClearSplim;
  ecb.writeOver = cbWriteOver;
  ecb.clearOver = cbClearOver;
  ecb.writeNextSplim = cbWriteNextSplim;
  ecb.clearNextSplim = cbClearNextSplim;
  ecb.writeNav = cbWriteNav;
  ecb.clearNav = cbClearNav;
  ecb.writeLane = cbWriteLane;
  ecb.clearLane = cbClearLane;
  ecb.wakeHud = cbWakeHud;
  ecb.setDebugMode = cbSetDebugMode;
  ecb.setOverTol = cbSetOverTol;
  ecb.onLog = cbLog;
  serial.setCallbacks(ecb);
  serial.setExplicitDevice(explicitDev);
  serial.setLiveActivityEnabled(osdPrefs.liveActivity != 0u);
  serial.setCameraAlertsEnabled(osdPrefs.cameraAlerts != 0u);
  serial.setOverTol(osdPrefs.overTol);
  serial.setDebugEnabled(osdPrefs.debug != 0u);

  char osdToken[33] = {};
  if (vmhud_ble::loadOsdToken(kOsdTokenPath, osdToken)) {
    osdServer.configure(kOsdPrefsPath, osdToken, osdPrefs, onOsdPrefsChanged, &dctx, onTpmsWsCmd);
    if (osdServer.start("127.0.0.1", kOsdWsPort)) {
      fprintf(stderr, "[VMHUD-BLE] SERIAL mode OSD WS listening on 127.0.0.1:%u\n",
              static_cast<unsigned>(osdServer.boundPort()));
    } else {
      bledLogf(1, "OSD WS bind failed on 127.0.0.1:%u: %s",
               static_cast<unsigned>(kOsdWsPort), strerror(errno));
    }
  } else {
    osdServer.configure(kOsdPrefsPath, "", osdPrefs, onOsdPrefsChanged, &dctx, onTpmsWsCmd);
    fprintf(stderr, "[VMHUD-BLE] SERIAL mode OSD WS disabled (no token at %s)\n", kOsdTokenPath);
  }

  fprintf(stderr, "[VMHUD-BLE] SERIAL bridge started (dev=%s)\n",
          (explicitDev && explicitDev[0]) ? explicitDev : "auto ttyACM*/ttyUSB*");

  while (!g_stop) {
    struct pollfd pfds[10];
    size_t nfds = 0;
    int serIdx = -1;
    if (serial.fd() >= 0) {
      serIdx = static_cast<int>(nfds);
      pfds[nfds].fd = serial.fd();
      pfds[nfds].events = POLLIN;
      pfds[nfds].revents = 0;
      ++nfds;
    }
    int canIdx = -1;
    if (g_canFd >= 0) {
      canIdx = static_cast<int>(nfds);
      pfds[nfds].fd = g_canFd;
      pfds[nfds].events = POLLIN;
      pfds[nfds].revents = 0;
      ++nfds;
    }
    const size_t osdStart = nfds;
    const size_t osdCount = osdServer.fillPollFds(pfds + osdStart, 10u - osdStart);
    nfds += osdCount;

    int pr = poll(pfds, static_cast<nfds_t>(nfds), 250);
    if (pr < 0 && errno != EINTR) break;

    const uint64_t nowMs = vmhud_ble::monotonicMs();
    if (serIdx >= 0 && (pfds[serIdx].revents & (POLLERR | POLLHUP | POLLNVAL)) &&
        !(pfds[serIdx].revents & POLLIN)) {
      serial.closeSerial();
    } else if (serIdx >= 0 && (pfds[serIdx].revents & POLLIN)) {
      serial.handleReadable(nowMs);
    }
    if (canIdx >= 0 && (pfds[canIdx].revents & POLLIN)) {
      drainCanSocketSerial(serial);
    }
    if (osdServer.isRunning()) {
      osdServer.processPollIo(pfds + osdStart, osdCount, nowMs);
    }
    serial.tick(nowMs);
    if (osdServer.isRunning()) {
      uint32_t snapSeq = 0;
      const vmhud_ble::OsdSnapshot &snap = serial.osdSnapshot(nowMs, &snapSeq);
      osdServer.pushAndFlush(snap, snapSeq);
    }
  }

  osdServer.stop();
  serial.closeSerial();
  cbClearSplim(nullptr);
  cbClearOver(nullptr);
  cbClearNav(nullptr);
  cbClearLane(nullptr);
  cbClearNextSplim(nullptr);
  closeBledLog();
  closeCanSocket();
  closeWakeSocket();
  releaseLock();
  return 0;
}

void cbDisconnectAcl(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->hci && d->hci->isConnected()) {
    bledLogf(0, "disconnecting ACL handle=0x%03x", d->hci->connHandle());
    (void)d->hci->disconnect(0x13);
  }
}

void cbStartWakeBeacon(void *ctx, uint32_t seed) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->hci) {
    if (d->hci->startWakeupBeacon(seed)) {
      bledLogf(0, "FFF8 wakeup beacon started");
    } else {
      bledLogf(0, "FFF8 wakeup beacon unsupported while connected (using iOS fallback)");
    }
  }
}

void cbStopWakeBeacon(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->hci && d->hci->wakeBeaconActive()) {
    d->hci->stopAdvertising();
    bledLogf(0, "FFF8 wakeup beacon stopped");
  }
}

void cbLog(void *, int isError, const char *msg) {
  bledLogf(isError, "%s", msg ? msg : "");
}

void cbSendAtt(void *ctx, const uint8_t *pdu, size_t len) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (pdu && len >= 5u && pdu[0] == vmhud_ble::kAttErrorRsp) {
    const uint16_t hdl = static_cast<uint16_t>(pdu[2]) | (static_cast<uint16_t>(pdu[3]) << 8);
    bledLogf(0, "ATT ERR req=0x%02x hdl=0x%04x code=0x%02x", pdu[1], hdl, pdu[4]);
  }
  if (d && d->hci && !d->hci->queueAttPdu(pdu, len)) {
    bledLogf(1, "ATT TX queue full (op=0x%02x len=%zu)", (pdu && len > 0) ? pdu[0] : 0u, len);
  }
}

void cbH50Write(void *ctx, const uint8_t *data, size_t len) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  bledLogf(0, "H50 RX %zu bytes", len);
  if (d && d->engine) d->engine->onH50Write(data, len, vmhud_ble::monotonicMs());
}

void cbH50Sub(void *ctx, uint16_t cccd) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  bledLogf(0, "H50 SUB cccd=0x%04x", cccd);
  if (d && d->engine) d->engine->onH50SubChange(cccd, vmhud_ble::monotonicMs());
}

void cbCphCtrl(void *ctx, const uint8_t *data, size_t len) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->engine) d->engine->onCphCtrlWrite(data, len, vmhud_ble::monotonicMs());
}

void cbCphSub(void *ctx, uint16_t cccd) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  bledLogf(0, "CPH SUB cccd=0x%04x", cccd);
  if (d && d->engine) d->engine->onCphSubChange(cccd, vmhud_ble::monotonicMs());
}

void cbCphLogSub(void *ctx, uint16_t cccd) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->engine) d->engine->onCphLogSubChange(cccd);
}

void cbHciConnect(void *ctx, uint16_t handle) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  bledLogf(0, "CONNECTED handle=0x%03x", handle);
  if (d) d->needReAdv = false;
  if (d && d->gatt) d->gatt->resetConnectionState();
  if (d && d->engine) d->engine->onBleConnect(vmhud_ble::monotonicMs());
}

void cbHciDisconnect(void *ctx, uint16_t handle, uint8_t reason) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  bledLogf(0, "DISCONNECTED handle=0x%03x reason=0x%02x", handle, reason);
  if (d && d->gatt) d->gatt->resetConnectionState();
  if (d && d->engine) d->engine->onBleDisconnect(vmhud_ble::monotonicMs());
  if (d && !g_stop) {
    // Defer LE re-enable & re-advertising to the main loop so we exit feedRxBytes()
    // cleanly and wait for tpmsbt's shim.json le_ready=1 if LE was yielded.
    d->needReAdv = true;
  }
}

void cbMuxLeReady(void *ctx, bool leOn) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  bledLogf(0, "MUX EVT LE_READY (le_on=%d)", leOn ? 1 : 0);
  if (d) {
    d->muxLeReady = true;
    if (d->hci && !d->hci->isConnected()) {
      d->needReAdv = true;
    }
  }
}

void cbMuxLeYield(void *ctx, uint8_t reason) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  bledLogf(0, "MUX EVT LE_YIELD (reason=%u)", static_cast<unsigned>(reason));
  if (d) {
    d->muxLeReady = false;
    d->needReAdv = false;
  }
}

void cbHciAttPdu(void *ctx, const uint8_t *pdu, size_t len) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (g_debugEnabled && pdu && len >= 1u) {
    const uint16_t arg1 = (len >= 3u)
        ? (static_cast<uint16_t>(pdu[1]) | (static_cast<uint16_t>(pdu[2]) << 8))
        : 0u;
    bledLogf(0, "ATT RX op=0x%02x len=%zu arg=0x%04x", pdu[0], len, arg1);
  }
  if (d && d->gatt) {
    d->gatt->handleAttPdu(pdu, len);
    if (len >= 3u && pdu[0] == vmhud_ble::kAttExchangeMtuReq) {
      bledLogf(0, "ATT MTU=%u", d->gatt->mtu());
    }
  }
}

}  // namespace

int main(int argc, char **argv) {
  if (argc >= 2 && strcmp(argv[1], "--start-mux") == 0) {
    return vmhud_ble::runStartMux(argc, argv);
  }
  if (argc >= 2 && strcmp(argv[1], "--boot-strike") == 0) {
    return vmhud_ble::runBootStrike(argc, argv);
  }
  if (argc >= 2 && strcmp(argv[1], "--serial") == 0) {
    const char *dev = (argc >= 3 && argv[2][0] != '\0') ? argv[2] : getenv("SPLIM_SERIAL_DEV");
    return runSerialBridgeMode(dev);
  }

  signal(SIGPIPE, SIG_IGN);
  signal(SIGTERM, onSignal);
  signal(SIGINT, onSignal);

  long maxFd = sysconf(_SC_OPEN_MAX);
  if (maxFd < 256) maxFd = 256;
  if (maxFd > 1024) maxFd = 1024;
  for (int fd = 3; fd < static_cast<int>(maxFd); ++fd) {
    close(fd);
  }

  if (acquireLock() != 0) {
    return 1;
  }

  const char *ttyLePath = kDefaultTtyLe;
  if (argc >= 2 && argv[1][0] != '\0') {
    ttyLePath = argv[1];
  } else if (getenv("VMHUD_LE_PTY") && getenv("VMHUD_LE_PTY")[0] != '\0') {
    ttyLePath = getenv("VMHUD_LE_PTY");
  }

  initWakeSocket();
  initCanSocket();

  // Auto-reset ephemeral HUD state on daemon start.
  cbClearSplim(nullptr);
  cbClearOver(nullptr);
  cbClearNav(nullptr);
  cbClearLane(nullptr);
  cbClearNextSplim(nullptr);

  vmhud_ble::OsdPrefs osdPrefs;
  if (!vmhud_ble::loadOsdPrefs(kOsdPrefsPath, osdPrefs)) {
    osdPrefs.overTol = loadPersistedOverTol();
  }

  if (osdPrefs.debug != 0u) {
    applyDebugModeLocal(1);
    notifyHudEvent('D');
  } else {
    unlink(kDebugFlagPath);
    unlink(kDebugFlagTmp);
    unlink(kBledLogPath);
    g_debugEnabled = false;
  }

  vmhud_ble::BleGattServer gatt("VIETMAP-HUD-H50");
  vmhud_ble::HciLeTransport hci;
  vmhud_ble::VmhudEngine engine(gatt, kBridgeLogPath, kBledLogPath,
                                kDaemonLogPath, kShimJsonPath, kMuxLogPath, kBootLogPath);
  vmhud_ble::OsdWsServer osdServer;

  const uint8_t initOverTol = osdPrefs.overTol;
  DaemonCtx dctx;
  dctx.hci = &hci;
  dctx.gatt = &gatt;
  dctx.engine = &engine;
  dctx.osd = &osdServer;
  vmhud_ipc_init(&dctx.ipcState);
  dctx.ipcState.over_tol = initOverTol;
  engine.setOverTol(initOverTol);
  engine.setLiveActivityEnabled(osdPrefs.liveActivity != 0u);
  engine.setCameraAlertsEnabled(osdPrefs.cameraAlerts != 0u);
  engine.setDebugEnabled(osdPrefs.debug != 0u);

  char osdToken[33] = {};
  if (vmhud_ble::loadOsdToken(kOsdTokenPath, osdToken)) {
    osdServer.configure(kOsdPrefsPath, osdToken, osdPrefs, onOsdPrefsChanged, &dctx);
    if (osdServer.start("127.0.0.1", kOsdWsPort)) {
      fprintf(stderr, "[VMHUD-BLE] OSD WS listening on 127.0.0.1:%u\n",
              static_cast<unsigned>(osdServer.boundPort()));
    } else {
      bledLogf(1, "OSD WS bind failed on 127.0.0.1:%u: %s",
               static_cast<unsigned>(kOsdWsPort), strerror(errno));
    }
  } else {
    osdServer.configure(kOsdPrefsPath, "", osdPrefs, onOsdPrefsChanged, &dctx);
    bledLogf(0, "OSD WS disabled (no valid token at %s)", kOsdTokenPath);
  }

  vmhud_ble::GattCallbacks gcb;
  gcb.ctx = &dctx;
  gcb.sendAtt = cbSendAtt;
  gcb.onH50Write = cbH50Write;
  gcb.onH50SubChange = cbH50Sub;
  gcb.onCphCtrlWrite = cbCphCtrl;
  gcb.onCphSubChange = cbCphSub;
  gcb.onCphLogSubChange = cbCphLogSub;
  gatt.setCallbacks(gcb);

  vmhud_ble::HciCallbacks hcb;
  hcb.ctx = &dctx;
  hcb.onConnect = cbHciConnect;
  hcb.onDisconnect = cbHciDisconnect;
  hcb.onAttPdu = cbHciAttPdu;
  hcb.onLeReady = cbMuxLeReady;
  hcb.onLeYield = cbMuxLeYield;
  hcb.onLog = cbLog;
  hci.setCallbacks(hcb);

  vmhud_ble::EngineCallbacks ecb;
  ecb.ctx = &dctx;
  ecb.writeSplim = cbWriteSplim;
  ecb.clearSplim = cbClearSplim;
  ecb.writeOver = cbWriteOver;
  ecb.clearOver = cbClearOver;
  ecb.writeNextSplim = cbWriteNextSplim;
  ecb.clearNextSplim = cbClearNextSplim;
  ecb.writeNav = cbWriteNav;
  ecb.clearNav = cbClearNav;
  ecb.writeLane = cbWriteLane;
  ecb.clearLane = cbClearLane;
  ecb.wakeHud = cbWakeHud;
  ecb.setDebugMode = cbSetDebugMode;
  ecb.setOverTol = cbSetOverTol;
  ecb.disconnectAcl = cbDisconnectAcl;
  ecb.startWakeBeacon = cbStartWakeBeacon;
  ecb.stopWakeBeacon = cbStopWakeBeacon;
  ecb.onLog = cbLog;
  engine.setCallbacks(ecb);

  bool opened = false;
  const bool wantMuxSock = (ttyLePath[0] == '@');
  if (wantMuxSock) {
    opened = hci.openMuxSocket(ttyLePath + 1);
  } else {
    opened = hci.openPty(ttyLePath);
  }
  if (!opened) {
    bledLogf(1, "Cannot open LE transport %s: %s", ttyLePath, strerror(errno));
    closeCanSocket();
    closeWakeSocket();
    releaseLock();
    return 1;
  }

  if (hci.isSeqpacketMode()) {
    // Event-driven @vmhud_le mode: vmhud_muxd pushes EVT_LE_READY / EVT_LE_YIELD.
    // Wait for initial EVT_LE_READY (or process it in the main poll loop).
    fprintf(stderr, "[VMHUD-BLE] CONNECTED to %s (event-driven), waiting for LE_READY\n", ttyLePath);
  } else {
    if (!hci.initControllerAndAdvertise("VIETMAP-HUD-H50")) {
      bledLogf(1, "HCI LE initialization failed on %s", ttyLePath);
      hci.closePty();
      closeCanSocket();
      closeWakeSocket();
      releaseLock();
      return 1;
    }
    fprintf(stderr, "[VMHUD-BLE] ADVERTISING VIETMAP-HUD-H50 on %s\n", ttyLePath);
  }

  bool shimBaselineSet = false;
  uint64_t lastShimLeYields = 0;
  uint64_t lastShimBdsResets = 0;
  uint64_t lastShimCheckMs = 0;
  uint64_t reAdvRetryAtMs = 0;
  bool waitingLeReady = false;
  int reAdvFailCount = 0;
  int ghostHandleStrikes = 0;
  if (!hci.isSeqpacketMode()) {
    vmhud_ble::ShimStatus initSt{};
    if (vmhud_ble::readShimStatus(kShimJsonPath, initSt) && initSt.valid) {
      shimBaselineSet = true;
      lastShimLeYields = initSt.leYields;
      lastShimBdsResets = initSt.bdsResets;
    }
  }

  while (!g_stop) {
    int pollMs = engine.nextPollTimeoutMs(vmhud_ble::monotonicMs());
    if (!hci.isSeqpacketMode() && !hci.isConnected() && (dctx.needReAdv || waitingLeReady) && pollMs > 250) {
      pollMs = 250;
    }
    struct pollfd extraPfds[8];
    size_t extraCount = 0;
    int canIdx = -1;
    if (g_canFd >= 0) {
      canIdx = static_cast<int>(extraCount);
      extraPfds[extraCount].fd = g_canFd;
      extraPfds[extraCount].events = POLLIN;
      extraPfds[extraCount].revents = 0;
      ++extraCount;
    }
    const size_t osdStart = extraCount;
    const size_t osdCount = osdServer.fillPollFds(extraPfds + osdStart, 8u - osdStart);
    extraCount += osdCount;

    if (!hci.pollMulti(extraPfds, static_cast<nfds_t>(extraCount), pollMs)) {
      bledLogf(1, "LE transport lost on %s", ttyLePath);
      break;
    }
    if (canIdx >= 0 && (extraPfds[canIdx].revents & POLLIN)) {
      drainCanSocket(engine);
    }
    const uint64_t nowMs = vmhud_ble::monotonicMs();
    if (osdServer.isRunning()) {
      osdServer.processPollIo(extraPfds + osdStart, osdCount, nowMs);
    }
    engine.tick(nowMs);
    if (osdServer.isRunning()) {
      uint32_t snapSeq = 0;
      const vmhud_ble::OsdSnapshot &snap = engine.osdSnapshot(nowMs, &snapSeq);
      osdServer.pushAndFlush(snap, snapSeq);
    }

    if (hci.isSeqpacketMode()) {
      // Event-driven @vmhud_le mode: zero shim.json polling!
      if (hci.isConnected()) {
        dctx.needReAdv = false;
        reAdvFailCount = 0;
      } else if (!g_stop && dctx.muxLeReady && dctx.needReAdv && nowMs >= reAdvRetryAtMs) {
        if (hci.initControllerAndAdvertise("VIETMAP-HUD-H50")) {
          dctx.needReAdv = false;
          reAdvFailCount = 0;
          bledLogf(0, "ADVERTISING VIETMAP-HUD-H50 on %s", ttyLePath);
          fprintf(stderr, "[VMHUD-BLE] ADVERTISING VIETMAP-HUD-H50 on %s\n", ttyLePath);
        } else if (dctx.muxLeReady) {
          ++reAdvFailCount;
          reAdvRetryAtMs = nowMs + 1500ull;
          bledLogf(1, "Failed to arm LE advertising on %s (attempt %d/5)", ttyLePath, reAdvFailCount);
          if (reAdvFailCount >= 5) {
            g_stop = 1;
          }
        }
      }
      continue;
    }

    if (hci.isConnected()) {
      dctx.needReAdv = false;
      waitingLeReady = false;
      reAdvFailCount = 0;
      if ((nowMs - lastShimCheckMs) >= 2000ull) {
        lastShimCheckMs = nowMs;
        vmhud_ble::ShimStatus st{};
        if (vmhud_ble::readShimStatus(kShimJsonPath, st) && st.valid) {
          const bool resetsChanged = shimBaselineSet && (st.bdsResets != lastShimBdsResets);
          if (st.hasLeHandle && st.leHandle < 0) {
            ++ghostHandleStrikes;
          } else {
            ghostHandleStrikes = 0;
          }
          const bool ghostLink = (st.leOn == 0) || resetsChanged || (ghostHandleStrikes >= 2);
          lastShimBdsResets = st.bdsResets;
          lastShimLeYields = st.leYields;
          shimBaselineSet = true;
          if (ghostLink) {
            bledLogf(0, "Ghost LE link detected via shim.json (le_on=%d le_handle=%d resets=%llu), forcing local disconnect",
                     st.leOn, st.leHandle, static_cast<unsigned long long>(st.bdsResets));
            ghostHandleStrikes = 0;
            hci.forceLocalDisconnect(0x16);
          }
        }
      }
    } else if (!g_stop) {
      ghostHandleStrikes = 0;
      const bool shouldCheckShim =
          dctx.needReAdv || waitingLeReady || (nowMs - lastShimCheckMs) >= 1500ull;
      if (shouldCheckShim) {
        lastShimCheckMs = nowMs;
        vmhud_ble::ShimStatus st{};
        const bool hasShim = vmhud_ble::readShimStatus(kShimJsonPath, st) && st.valid;

        if (hasShim) {
          if (st.leReady == 0) {
            dctx.needReAdv = true;
            if (!waitingLeReady) {
              waitingLeReady = true;
              bledLogf(0, "LE yielded by mux (le_ready=0, le_on=%d, yields=%llu), waiting",
                       st.leOn, static_cast<unsigned long long>(st.leYields));
            }
          } else {
            const bool yieldsChanged = shimBaselineSet && (st.leYields != lastShimLeYields);
            const bool resetsChanged = shimBaselineSet && (st.bdsResets != lastShimBdsResets);
            if (st.leOn == 0 || yieldsChanged || resetsChanged) {
              if (!dctx.needReAdv) {
                bledLogf(0, "LE radio needs re-arm (le_on=%d yields=%llu->%llu resets=%llu->%llu)",
                         st.leOn,
                         static_cast<unsigned long long>(lastShimLeYields),
                         static_cast<unsigned long long>(st.leYields),
                         static_cast<unsigned long long>(lastShimBdsResets),
                         static_cast<unsigned long long>(st.bdsResets));
              }
              dctx.needReAdv = true;
            }
            lastShimLeYields = st.leYields;
            lastShimBdsResets = st.bdsResets;
            shimBaselineSet = true;
          }
        }

        const bool canReAdvNow = (!hasShim || st.leReady == 1);
        if (dctx.needReAdv && canReAdvNow && nowMs >= reAdvRetryAtMs) {
          if (hci.initControllerAndAdvertise(nullptr)) {
            dctx.needReAdv = false;
            waitingLeReady = false;
            reAdvFailCount = 0;
            vmhud_ble::ShimStatus postSt{};
            if (vmhud_ble::readShimStatus(kShimJsonPath, postSt) && postSt.valid) {
              shimBaselineSet = true;
              lastShimLeYields = postSt.leYields;
              lastShimBdsResets = postSt.bdsResets;
            }
            bledLogf(0, "Re-armed LE advertising (yields=%llu resets=%llu)",
                     static_cast<unsigned long long>(lastShimLeYields),
                     static_cast<unsigned long long>(lastShimBdsResets));
            fprintf(stderr, "[VMHUD-BLE] RE-ADVERTISING VIETMAP-HUD-H50 (yields=%llu resets=%llu)\n",
                    static_cast<unsigned long long>(lastShimLeYields),
                    static_cast<unsigned long long>(lastShimBdsResets));
          } else {
            ++reAdvFailCount;
            reAdvRetryAtMs = nowMs + 1500ull;
            bledLogf(1, "Failed to re-arm LE advertising (attempt %d/5)", reAdvFailCount);
            if (reAdvFailCount >= 5) {
              g_stop = 1;
            }
          }
        }
      }
    }
  }

  osdServer.stop();
  hci.stopAdvertising();
  if (hci.isConnected()) {
    (void)hci.disconnect(0x13);
  }
  engine.clearAllEphemeralOutputs();
  hci.closePty();
  closeBledLog();
  closeCanSocket();
  closeWakeSocket();
  releaseLock();
  return 0;
}
