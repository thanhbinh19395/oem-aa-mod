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
#include "hci_le_transport.h"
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
constexpr const char *kDefaultTtyLe    = "/tmp/vmhud-ble/ttyLE";

volatile sig_atomic_t g_stop = 0;
int g_lockFd = -1;
int g_wakeFd = -1;
int g_logFd = -1;
bool g_debugEnabled = false;

void onSignal(int /*sig*/) { g_stop = 1; }

struct timespec monotonicTimespec() {
  struct timespec ts {};
#ifdef __linux__
  if (syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts) == 0) {
    return ts;
  }
#endif
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
    return ts;
  }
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

void notifyHudEvent(char code) {
  if (g_wakeFd < 0) return;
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
  (void)sendto(g_wakeFd, &code, 1, flags,
               reinterpret_cast<const struct sockaddr *>(&addr), addrLen);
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

struct DaemonCtx {
  vmhud_ble::HciLeTransport *hci;
  vmhud_ble::BleGattServer  *gatt;
  vmhud_ble::VmhudEngine    *engine;
};

void cbWriteSplim(void *, int limit) {
  if (limit < 5 || limit > 200) return;
  char buf[48];
  int n = snprintf(buf, sizeof(buf), "%d %ld\n", limit, monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    (void)atomicWriteFile(kSplimTmp, kSplimPath, buf, static_cast<size_t>(n));
  }
}

void cbClearSplim(void *) {
  unlink(kSplimPath);
  unlink(kSplimTmp);
}

void cbWriteOver(void *) {
  char buf[48];
  int n = snprintf(buf, sizeof(buf), "1 %ld\n", monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    (void)atomicWriteFile(kSplimOverTmp, kSplimOverPath, buf, static_cast<size_t>(n));
  }
}

void cbClearOver(void *) {
  unlink(kSplimOverPath);
  unlink(kSplimOverTmp);
}

void cbWriteNextSplim(void *, uint32_t id, int limit, uint32_t distM) {
  if (id == 0 || limit < 5 || limit > 200 || distM > 999000u) return;
  char buf[80];
  int n = snprintf(buf, sizeof(buf), "%lu %d %lu %ld\n",
                   static_cast<unsigned long>(id), limit,
                   static_cast<unsigned long>(distM), monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    (void)atomicWriteFile(kVmnextTmp, kVmnextPath, buf, static_cast<size_t>(n));
  }
}

void cbClearNextSplim(void *) {
  unlink(kVmnextPath);
  unlink(kVmnextTmp);
}

void cbWriteNav(void *, int icon, uint32_t distM, const char *road) {
  if (icon < 1 || icon > 60 || distM > 999000u) return;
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
    (void)atomicWriteFile(kVmnavTmp, kVmnavPath, buf, static_cast<size_t>(n));
  }
}

void cbClearNav(void *) {
  unlink(kVmnavPath);
  unlink(kVmnavTmp);
}

void cbWriteLane(void *, const uint8_t lanes[8]) {
  if (!lanes) return;
  for (int i = 0; i < 8; ++i) {
    if (lanes[i] > 70u) return;
  }
  char buf[64];
  int n = snprintf(buf, sizeof(buf), "%u %u %u %u %u %u %u %u %ld\n",
                   lanes[0], lanes[1], lanes[2], lanes[3],
                   lanes[4], lanes[5], lanes[6], lanes[7], monotonicSec());
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) {
    (void)atomicWriteFile(kVmlaneTmp, kVmlanePath, buf, static_cast<size_t>(n));
  }
}

void cbClearLane(void *) {
  unlink(kVmlanePath);
  unlink(kVmlaneTmp);
}

void cbWakeHud(void *, char code) {
  notifyHudEvent(code);
}

void cbSetDebugMode(void *, int enabled) {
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

void cbDisconnectAcl(void *ctx) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->hci && d->hci->isConnected()) {
    fprintf(stderr, "[VMHUD-BLE] LOCAL DISCONNECT handle=0x%03x\n", d->hci->connHandle());
    fflush(stderr);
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
  fprintf(stderr, "[VMHUD-BLE] H50 SUB cccd=0x%04x\n", cccd);
  fflush(stderr);
  if (d && d->engine) d->engine->onH50SubChange(cccd, vmhud_ble::monotonicMs());
}

void cbCphCtrl(void *ctx, const uint8_t *data, size_t len) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->engine) d->engine->onCphCtrlWrite(data, len, vmhud_ble::monotonicMs());
}

void cbCphSub(void *ctx, uint16_t cccd) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  fprintf(stderr, "[VMHUD-BLE] CPH SUB cccd=0x%04x\n", cccd);
  fflush(stderr);
  if (d && d->engine) d->engine->onCphSubChange(cccd, vmhud_ble::monotonicMs());
}

void cbCphLogSub(void *ctx, uint16_t cccd) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  if (d && d->engine) d->engine->onCphLogSubChange(cccd);
}

void cbHciConnect(void *ctx, uint16_t handle) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  fprintf(stderr, "[VMHUD-BLE] CONNECTED handle=0x%03x\n", handle);
  fflush(stderr);
  bledLogf(0, "CONNECTED handle=0x%03x", handle);
  if (d && d->gatt) d->gatt->resetConnectionState();
  if (d && d->engine) d->engine->onBleConnect(vmhud_ble::monotonicMs());
}

void cbHciDisconnect(void *ctx, uint16_t handle, uint8_t reason) {
  auto *d = static_cast<DaemonCtx *>(ctx);
  fprintf(stderr, "[VMHUD-BLE] DISCONNECTED handle=0x%03x reason=0x%02x\n", handle, reason);
  fflush(stderr);
  bledLogf(0, "DISCONNECTED handle=0x%03x reason=0x%02x", handle, reason);
  if (d && d->gatt) d->gatt->resetConnectionState();
  if (d && d->engine) d->engine->onBleDisconnect(vmhud_ble::monotonicMs());
  if (d && d->hci && !g_stop) {
    if (!d->hci->startConnectableAdvertising()) {
      bledLogf(1, "Failed to restart advertising after disconnect");
      g_stop = 1;
    }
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
      fprintf(stderr, "[VMHUD-BLE] ATT MTU=%u\n", d->gatt->mtu());
      fflush(stderr);
    }
  }
}

}  // namespace

int main(int argc, char **argv) {
  if (argc >= 2 && strcmp(argv[1], "--start-mux") == 0) {
    return vmhud_ble::runStartMux(argc, argv);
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

  // Auto-reset ephemeral HUD & debug flags on daemon start.
  cbClearSplim(nullptr);
  cbClearOver(nullptr);
  cbClearNav(nullptr);
  cbClearLane(nullptr);
  cbClearNextSplim(nullptr);
  unlink(kDebugFlagPath);
  unlink(kDebugFlagTmp);
  unlink(kBledLogPath);
  g_debugEnabled = false;

  vmhud_ble::BleGattServer gatt("VIETMAP-HUD-H50");
  vmhud_ble::HciLeTransport hci;
  vmhud_ble::VmhudEngine engine(gatt, kBridgeLogPath, kBledLogPath,
                                kDaemonLogPath, kShimJsonPath, kMuxLogPath, kBootLogPath);

  DaemonCtx dctx {&hci, &gatt, &engine};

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
  ecb.disconnectAcl = cbDisconnectAcl;
  ecb.startWakeBeacon = cbStartWakeBeacon;
  ecb.stopWakeBeacon = cbStopWakeBeacon;
  ecb.onLog = cbLog;
  engine.setCallbacks(ecb);

  if (!hci.openPty(ttyLePath)) {
    bledLogf(1, "Cannot open dedicated LE PTY %s: %s", ttyLePath, strerror(errno));
    closeWakeSocket();
    releaseLock();
    return 1;
  }

  if (!hci.initControllerAndAdvertise("VIETMAP-HUD-H50")) {
    bledLogf(1, "HCI LE initialization failed on %s", ttyLePath);
    hci.closePty();
    closeWakeSocket();
    releaseLock();
    return 1;
  }

  fprintf(stderr, "[VMHUD-BLE] ADVERTISING VIETMAP-HUD-H50 on %s\n", ttyLePath);

  while (!g_stop) {
    const int pollMs = hci.isConnected() ? 200 : 1000;
    if (!hci.pollOnce(pollMs)) {
      bledLogf(1, "LE transport lost on %s", ttyLePath);
      break;
    }
    engine.tick(vmhud_ble::monotonicMs());
  }

  hci.stopAdvertising();
  if (hci.isConnected()) {
    (void)hci.disconnect(0x13);
  }
  engine.clearAllEphemeralOutputs();
  hci.closePty();
  closeBledLog();
  closeWakeSocket();
  releaseLock();
  return 0;
}
