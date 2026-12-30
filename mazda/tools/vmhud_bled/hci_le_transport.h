// SPDX-License-Identifier: AGPL-3.0-or-later
// Userspace HCI H4 LE transport over tpmsbt's dedicated ttyLE PTY, plus
// --start-mux PTY allocator (reserving PTYs <= 31 outside WAA scan range).
#pragma once

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/syscall.h>
#endif

#include "ble_gatt_server.h"
#include "common/vmhud_mux_ipc.h"

namespace vmhud_ble {

static constexpr uint8_t kH4Cmd   = 0x01;
static constexpr uint8_t kH4Acl   = 0x02;
static constexpr uint8_t kH4Event = 0x04;

static constexpr uint16_t kHciDisconnect          = 0x0406;
static constexpr uint16_t kHciLeReadBufSize          = 0x2002;
static constexpr uint16_t kHciLeReadLocalFeatures    = 0x2003;
static constexpr uint16_t kHciLeSetRandomAddr        = 0x2005;
static constexpr uint16_t kHciLeSetAdvParams         = 0x2006;
static constexpr uint16_t kHciLeSetAdvData           = 0x2008;
static constexpr uint16_t kHciLeSetAdvEnable         = 0x200A;
static constexpr uint16_t kHciLeReadSupportedStates  = 0x201C;
static constexpr uint16_t kHciTiVsLeEnable           = 0xFD5B;

inline uint64_t decodeLeSupportedStatesU64(const uint8_t states[8]) {
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) {
    v |= static_cast<uint64_t>(states[i]) << (i * 8);
  }
  return v;
}

inline void parseLeSupportedStatesSummary(const uint8_t states[8], char *out, size_t cap) {
  if (!out || cap == 0) return;
  const uint64_t m = decodeLeSupportedStatesU64(states);
  const int slavePScan = ((m & (1ULL << 26)) != 0) ? 1 : 0;
  const int slaveAScan = ((m & (1ULL << 27)) != 0) ? 1 : 0;
  const int initMaster = ((m & (1ULL << 28)) != 0) ? 1 : 0;
  const int connAdvSlave = ((m & (1ULL << 38)) != 0) ? 1 : 0;
  const int initSlave = ((m & (1ULL << 41)) != 0) ? 1 : 0;
  snprintf(out, cap,
           "LE_States=0x%016llx slave_pscan=%d slave_ascan=%d init_master=%d conn_adv_slave=%d init_slave=%d",
           static_cast<unsigned long long>(m),
           slavePScan, slaveAScan, initMaster, connAdvSlave, initSlave);
}

static constexpr uint16_t kL2capCidSig = 0x0005;
static constexpr uint16_t kL2capCidSmp = 0x0006;

inline uint64_t monotonicMs() {
  struct timespec ts {};
#ifdef __linux__
  if (syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts) == 0) {
    return static_cast<uint64_t>(ts.tv_sec) * 1000ull +
           static_cast<uint64_t>(ts.tv_nsec) / 1000000ull;
  }
  return static_cast<uint64_t>(time(nullptr)) * 1000ull;
#else
  if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
  return static_cast<uint64_t>(ts.tv_sec) * 1000ull +
         static_cast<uint64_t>(ts.tv_nsec) / 1000000ull;
#endif
}

static constexpr int kBootStrikeLimit = 5;

struct ShimStatus {
  bool     valid = false;
  int      leReady = 0;
  int      leOn = 0;
  bool     hasLeHandle = false;
  int      leHandle = -1;
  uint64_t leYields = 0;
  uint64_t bdsResets = 0;
};

inline bool extractJsonInt64(const char *json, const char *key, int64_t &outVal) {
  if (!json || !key) return false;
  const char *p = strstr(json, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == '\t') ++p;
  if (*p != '-' && (*p < '0' || *p > '9')) return false;
  char *end = nullptr;
  long long v = strtoll(p, &end, 10);
  if (end == p) return false;
  outVal = static_cast<int64_t>(v);
  return true;
}

inline bool extractJsonUint64(const char *json, const char *key, uint64_t &outVal) {
  if (!json || !key) return false;
  const char *p = strstr(json, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == '\t') ++p;
  if (*p < '0' || *p > '9') return false;
  char *end = nullptr;
  unsigned long long v = strtoull(p, &end, 10);
  if (end == p) return false;
  outVal = static_cast<uint64_t>(v);
  return true;
}

inline bool parseShimStatusJson(const char *json, ShimStatus &out) {
  out = ShimStatus{};
  if (!json || !json[0]) return false;
  uint64_t leReady = 0;
  uint64_t leOn = 0;
  if (!extractJsonUint64(json, "\"le_ready\":", leReady) ||
      !extractJsonUint64(json, "\"le_on\":", leOn)) {
    return false;
  }
  out.leReady = (leReady != 0) ? 1 : 0;
  out.leOn = (leOn != 0) ? 1 : 0;
  int64_t handleVal = -1;
  if (extractJsonInt64(json, "\"le_handle\":", handleVal)) {
    out.hasLeHandle = true;
    out.leHandle = static_cast<int>(handleVal);
  }
  (void)extractJsonUint64(json, "\"le_yields\":", out.leYields);
  (void)extractJsonUint64(json, "\"bds_resets\":", out.bdsResets);
  out.valid = true;
  return true;
}

inline bool readShimStatus(const char *path, ShimStatus &out) {
  out = ShimStatus{};
  if (!path || !path[0]) return false;
  int fd = open(path, O_RDONLY | O_CLOEXEC);
  if (fd < 0) return false;
  char buf[2048];
  ssize_t n = read(fd, buf, sizeof(buf) - 1u);
  close(fd);
  if (n <= 0) return false;
  buf[n] = '\0';
  return parseShimStatusJson(buf, out);
}

inline int readBootStrikeValue(const char *path) {
  int cur = 0;
  int rfd = open(path, O_RDONLY | O_CLOEXEC);
  if (rfd >= 0) {
    char buf[32];
    ssize_t n = read(rfd, buf, sizeof(buf) - 1u);
    close(rfd);
    if (n > 0) {
      buf[n] = '\0';
      char *end = nullptr;
      long v = strtol(buf, &end, 10);
      if (end != buf && v >= 0 && v < 1000) {
        cur = static_cast<int>(v);
      }
    }
  }
  return cur;
}

inline int runBootStrike(int argc, char **argv) {
  if (argc < 4 || !argv[2] || !argv[2][0] || !argv[3]) {
    fprintf(stderr, "Usage: %s --boot-strike <path> <check|inc|clear>\n", argv[0]);
    return 1;
  }
  const char *path = argv[2];
  const char *op = argv[3];
  int nextVal = 0;

  if (strcmp(op, "check") == 0) {
    const int cur = readBootStrikeValue(path);
    if (cur >= kBootStrikeLimit) {
      printf("SKIP %d\n", cur);
      return 2;
    }
    printf("%d\n", cur);
    return 0;
  } else if (strcmp(op, "inc") == 0) {
    const int cur = readBootStrikeValue(path);
    if (cur >= kBootStrikeLimit) {
      printf("SKIP %d\n", cur);
      return 2;
    }
    nextVal = cur + 1;
  } else if (strcmp(op, "clear") == 0) {
    nextVal = 0;
  } else {
    fprintf(stderr, "Unknown --boot-strike op: %s\n", op);
    return 1;
  }

  char tmpPath[512];
  int tn = snprintf(tmpPath, sizeof(tmpPath), "%s.tmp", path);
  if (tn <= 0 || static_cast<size_t>(tn) >= sizeof(tmpPath)) {
    return 1;
  }

  char outBuf[16];
  int on = snprintf(outBuf, sizeof(outBuf), "%d\n", nextVal);
  if (on <= 0 || static_cast<size_t>(on) >= sizeof(outBuf)) {
    return 1;
  }

  int wfd = open(tmpPath, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (wfd < 0) return 1;
  ssize_t wn = write(wfd, outBuf, static_cast<size_t>(on));
  int fsRc = fsync(wfd);
  int clRc = close(wfd);
  if (wn != static_cast<ssize_t>(on) || fsRc != 0 || clRc != 0) {
    unlink(tmpPath);
    return 1;
  }
  if (rename(tmpPath, path) != 0) {
    unlink(tmpPath);
    return 1;
  }

  // Surgical directory fsync instead of system-wide sync().
  char dirPath[512];
  const char *slash = strrchr(path, '/');
  if (slash) {
    size_t dlen = (slash == path) ? 1u : static_cast<size_t>(slash - path);
    if (dlen >= sizeof(dirPath)) dlen = sizeof(dirPath) - 1u;
    memcpy(dirPath, path, dlen);
    dirPath[dlen] = '\0';
  } else {
    strcpy(dirPath, ".");
  }
  int dfd = open(dirPath, O_RDONLY | O_CLOEXEC);
  if (dfd >= 0) {
    (void)fsync(dfd);
    close(dfd);
  }

  printf("%d\n", nextVal);
  return 0;
}

inline int parsePtsIndex(const char *path) {
  if (!path) return -1;
  static const char kPrefix[] = "/dev/pts/";
  if (strncmp(path, kPrefix, sizeof(kPrefix) - 1u) != 0) return -1;
  const char *p = path + sizeof(kPrefix) - 1u;
  if (*p < '0' || *p > '9') return -1;
  char *end = nullptr;
  long v = strtol(p, &end, 10);
  if (end == p || *end != '\0' || v < 0 || v > 65535) return -1;
  return static_cast<int>(v);
}

// Allocate and hold low PTYs (<= 31) so tpmsbt receives high PTY indices (> 31)
// outside the Wireless Android Auto discovery scan range, then fork/exec tpmsbt.
inline int runStartMux(int argc, char **argv) {
  if (argc < 6) {
    fprintf(stderr, "Usage: %s --start-mux <ttyBDS> <ttyLE> <pidfile> <tpmsbt> [args...]\n",
            argv[0]);
    return 2;
  }
  const char *ttyBds = argv[2];
  const char *ttyLe = argv[3];
  const char *pidFile = argv[4];
  const char *tpmsbtPath = argv[5];

  int heldFds[48];
  size_t heldCount = 0;
  auto releaseHeld = [&]() {
    for (size_t i = 0; i < heldCount; ++i) {
      if (heldFds[i] >= 0) close(heldFds[i]);
    }
    heldCount = 0;
  };

  while (heldCount < sizeof(heldFds) / sizeof(heldFds[0])) {
    int pfd = posix_openpt(O_RDWR | O_NOCTTY);
    if (pfd < 0) {
      fprintf(stderr, "reserve low PTYs: posix_openpt failed: %s\n", strerror(errno));
      releaseHeld();
      return 1;
    }
    (void)fcntl(pfd, F_SETFD, FD_CLOEXEC);
    const char *name = ptsname(pfd);
    int idx = parsePtsIndex(name);
    if (idx < 0) {
      fprintf(stderr, "Cannot verify PTY allocator: %s\n", name ? name : "(null)");
      close(pfd);
      releaseHeld();
      return 1;
    }
    if (idx > 31) {
      close(pfd);
      break;
    }
    heldFds[heldCount++] = pfd;
  }

  unlink(ttyBds);
  unlink(ttyLe);

  pid_t child = fork();
  if (child < 0) {
    fprintf(stderr, "fork radio mux failed: %s\n", strerror(errno));
    releaseHeld();
    return 1;
  }
  if (child == 0) {
    (void)setsid();
    execv(tpmsbtPath, &argv[5]);
    fprintf(stderr, "start radio mux (%s) failed: %s\n", tpmsbtPath, strerror(errno));
    _exit(127);
  }

  const uint64_t deadline = monotonicMs() + 5000ull;
  bool ready = false;
  char bdsTarget[128] = {0};
  char leTarget[128] = {0};

  while (monotonicMs() < deadline) {
    int st = 0;
    pid_t w = waitpid(child, &st, WNOHANG);
    if (w == child) {
      fprintf(stderr, "Radio mux exited during startup\n");
      releaseHeld();
      return 1;
    }

    ssize_t nb = readlink(ttyBds, bdsTarget, sizeof(bdsTarget) - 1u);
    ssize_t nl = readlink(ttyLe, leTarget, sizeof(leTarget) - 1u);
    if (nb > 0 && nl > 0) {
      bdsTarget[nb] = '\0';
      leTarget[nl] = '\0';
      int ib = parsePtsIndex(bdsTarget);
      int il = parsePtsIndex(leTarget);
      struct stat sb {};
      struct stat sl {};
      if (ib >= 0 && il >= 0 && stat(ttyBds, &sb) == 0 && stat(ttyLe, &sl) == 0) {
        if (ib <= 31 || il <= 31) {
          fprintf(stderr, "Mux allocated a PTY inside the WAA discovery range (bds=%s le=%s)\n",
                  bdsTarget, leTarget);
          kill(child, SIGTERM);
          releaseHeld();
          return 1;
        }
        ready = true;
        break;
      }
    }
    struct timespec nap {0, 20000000L};
    nanosleep(&nap, nullptr);
  }

  releaseHeld();

  if (!ready) {
    fprintf(stderr, "Radio mux did not obtain two high PTYs\n");
    kill(child, SIGTERM);
    return 1;
  }

  FILE *pf = fopen(pidFile, "w");
  if (!pf) {
    fprintf(stderr, "Cannot write mux pidfile %s: %s\n", pidFile, strerror(errno));
    kill(child, SIGTERM);
    return 1;
  }
  fprintf(pf, "%ld\n", static_cast<long>(child));
  fclose(pf);

  printf("RADIO_PTY bds=%s le=%s pid=%ld\n", bdsTarget, leTarget, static_cast<long>(child));
  return 0;
}

struct HciCallbacks {
  void *ctx = nullptr;
  void (*onConnect)(void *ctx, uint16_t handle) = nullptr;
  void (*onDisconnect)(void *ctx, uint16_t handle, uint8_t reason) = nullptr;
  void (*onAttPdu)(void *ctx, const uint8_t *pdu, size_t len) = nullptr;
  void (*onLeReady)(void *ctx, bool leOn) = nullptr;
  void (*onLeYield)(void *ctx, uint8_t reason) = nullptr;
  void (*onLog)(void *ctx, int isError, const char *msg) = nullptr;
};

class HciLeTransport {
 public:
  bool openMuxSocket(const char *sockName = VMHUD_MUX_SOCK_NAME) {
    closePty();
    if (!sockName || !sockName[0]) return false;
    struct sockaddr_un addr {};
    const size_t nlen = strlen(sockName);
    if (nlen >= sizeof(addr.sun_path) - 1u) return false;

    int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
    if (fd < 0) return false;
    (void)fcntl(fd, F_SETFD, FD_CLOEXEC);

    addr.sun_family = AF_UNIX;
    addr.sun_path[0] = '\0';
    memcpy(addr.sun_path + 1, sockName, nlen);
    const socklen_t alen =
        static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + 1u + nlen);

    if (connect(fd, reinterpret_cast<struct sockaddr *>(&addr), alen) != 0) {
      close(fd);
      return false;
    }
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    fd_ = fd;
    seqpacketMode_ = true;
    resetSession();
    return true;
  }

  bool openPty(const char *path) {
    closePty();
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;
    (void)fcntl(fd, F_SETFD, FD_CLOEXEC);

    struct termios tio {};
    if (tcgetattr(fd, &tio) == 0) {
      cfmakeraw(&tio);
      tio.c_cflag |= (CLOCAL | CREAD);
      tio.c_cc[VMIN] = 1;
      tio.c_cc[VTIME] = 0;
      (void)tcsetattr(fd, TCSANOW, &tio);
    }
    fd_ = fd;
    seqpacketMode_ = false;
    resetSession();
    return true;
  }

  void closePty() {
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
    seqpacketMode_ = false;
    resetSession();
  }

  int fd() const { return fd_; }
  bool isSeqpacketMode() const { return seqpacketMode_; }
  bool isConnected() const { return connHandle_ != 0xFFFFu; }
  uint16_t connHandle() const { return connHandle_; }
  bool nonconnSupported() const { return nonconnSupported_; }

  void setCallbacks(const HciCallbacks &cb) { cb_ = cb; }

  // Feed incoming H4 bytes directly (also usable in host unit tests).
  void feedRxBytes(const uint8_t *data, size_t len) {
    if (!data || len == 0) return;
    size_t off = 0;
    while (off < len) {
      if (h4State_ == 0) {
        feedRxByte(data[off++]);
        continue;
      }
      if (h4Pos_ >= sizeof(h4Buf_)) {
        h4State_ = 0;
        continue;
      }
      const size_t avail = len - off;
      const size_t need = (h4Need_ > h4Pos_) ? (h4Need_ - h4Pos_) : 0u;
      if (need == 0u || h4Pos_ + need > sizeof(h4Buf_)) {
        h4State_ = 0;
        continue;
      }
      const size_t take = (avail < need) ? avail : need;
      memcpy(h4Buf_ + h4Pos_, data + off, take);
      h4Pos_ += take;
      off += take;

      if (h4State_ == 1 && h4Pos_ == h4Need_) {
        size_t plen = (h4Type_ == kH4Event)
                          ? h4Buf_[1]
                          : (static_cast<size_t>(h4Buf_[2]) |
                             (static_cast<size_t>(h4Buf_[3]) << 8));
        if (h4Pos_ + plen > sizeof(h4Buf_)) {
          h4State_ = 0;
        } else if (plen == 0) {
          const uint8_t pktType = h4Type_;
          const size_t pktLen = h4Pos_;
          uint8_t pktCopy[sizeof(h4Buf_)];
          memcpy(pktCopy, h4Buf_, pktLen);
          h4State_ = 0;
          h4Pos_ = 0;
          h4Need_ = 0;
          dispatchH4Packet(pktType, pktCopy, pktLen);
        } else {
          h4Need_ = h4Pos_ + plen;
          h4State_ = 2;
        }
      } else if (h4State_ == 2 && h4Pos_ == h4Need_) {
        const uint8_t pktType = h4Type_;
        const size_t pktLen = h4Pos_;
        uint8_t pktCopy[sizeof(h4Buf_)];
        memcpy(pktCopy, h4Buf_, pktLen);
        h4State_ = 0;
        h4Pos_ = 0;
        h4Need_ = 0;
        dispatchH4Packet(pktType, pktCopy, pktLen);
      }
    }
  }

  bool pollMulti(struct pollfd *extraPfds, nfds_t extraCount, int timeoutMs) {
    if (fd_ < 0) return false;
    flushTxQueue();

    // Watchdog against stalled NOCP > 3s while fragments remain queued.
    if (txQueueCount_ > 0 && inflightPkts_ >= maxLePkts_ && lastTxAclMs_ != 0 &&
        (monotonicMs() - lastTxAclMs_) > 3000ull) {
      logf(1, "Controller did not acknowledge LE ACL fragment within 3s");
      return false;
    }

    static constexpr nfds_t kMaxExtra = 16;
    if (extraCount > kMaxExtra) extraCount = kMaxExtra;
    struct pollfd pfds[1 + kMaxExtra];
    pfds[0].fd = fd_;
    pfds[0].events = POLLIN;
    pfds[0].revents = 0;
    for (nfds_t i = 0; i < extraCount; ++i) {
      pfds[1 + i] = extraPfds[i];
      pfds[1 + i].revents = 0;
    }

    int pr = poll(pfds, 1 + extraCount, timeoutMs);
    if (pr < 0) {
      if (errno == EINTR) return true;
      return false;
    }
    if (pfds[0].revents & (POLLHUP | POLLERR | POLLNVAL)) {
      return false;
    }
    for (nfds_t i = 0; i < extraCount; ++i) {
      extraPfds[i].revents = pfds[1 + i].revents;
    }
    if (pfds[0].revents & POLLIN) {
      if (!drainTransportRx()) {
        return false;
      }
    }
    flushTxQueue();
    return true;
  }

  bool pollOnce(int timeoutMs, int extraFd = -1, bool *extraReadable = nullptr) {
    if (extraReadable) *extraReadable = false;
    if (extraFd >= 0) {
      struct pollfd extra = {extraFd, POLLIN, 0};
      if (!pollMulti(&extra, 1, timeoutMs)) return false;
      if (extraReadable && (extra.revents & POLLIN)) {
        *extraReadable = true;
      }
      return true;
    }
    return pollMulti(nullptr, 0, timeoutMs);
  }

  bool initControllerAndAdvertise(const char *advName = "VIETMAP-HUD-H50") {
    if (advName) {
      snprintf(advName_, sizeof(advName_), "%s", advName);
    }

    uint8_t status = 0xFF;
    uint8_t rsp[64] = {0};
    size_t rspLen = 0;

    static const uint8_t kLeEnable[2] = {0x01, 0x01};
    if (!sendCmdSync(kHciTiVsLeEnable, kLeEnable, sizeof(kLeEnable), &status, rsp, &rspLen) ||
        (status != 0x00 && status != 0x0C)) {
      logf(1, "HCI_VS_LE_Enable failed status=0x%02x", status);
      return false;
    }

    // Keep strict BT 4.0 / tpmsbt LE ACL pacing: 27-byte payload, 1 fragment in-flight
    // (waiting for EVT_NOCP before sending the next fragment).
    leAclMtu_ = 27u;
    maxLePkts_ = 1u;

    if (!sendCmdSync(kHciLeReadLocalFeatures, nullptr, 0, &status, rsp, &rspLen) ||
        status != 0x00) {
      logf(1, "HCI_LE_Read_Local_Supported_Features failed status=0x%02x", status);
      return false;
    }

    // One-time non-fatal multi-role capability probe for Phase 2 on-CMU TPMS.
    if (!leStatesProbed_) {
      leStatesProbed_ = true;
      if (rspLen >= 8u) {
        const uint64_t leFeat = decodeLeSupportedStatesU64(rsp);
        logf(0, "LE_Features=0x%016llx", static_cast<unsigned long long>(leFeat));
        fprintf(stderr, "[VMHUD-BLE] LE_Features=0x%016llx\n",
                static_cast<unsigned long long>(leFeat));
      }
      uint8_t stStatus = 0xFF;
      uint8_t stRsp[64] = {0};
      size_t stRspLen = 0;
      if (sendCmdSync(kHciLeReadSupportedStates, nullptr, 0, &stStatus, stRsp, &stRspLen) &&
          stStatus == 0x00 && stRspLen >= 8u) {
        char summary[160];
        parseLeSupportedStatesSummary(stRsp, summary, sizeof(summary));
        logf(0, "%s", summary);
        fprintf(stderr, "[VMHUD-BLE] %s\n", summary);
      } else {
        logf(0, "HCI_LE_Read_Supported_States unavailable status=0x%02x len=%zu",
             stStatus, stRspLen);
        fprintf(stderr, "[VMHUD-BLE] HCI_LE_Read_Supported_States unavailable status=0x%02x len=%zu\n",
                static_cast<unsigned>(stStatus), stRspLen);
      }
    }

    return startConnectableAdvertising();
  }

  bool startConnectableAdvertising() {
    uint8_t status = 0xFF;

    static const uint8_t kStaticAddr[6] = {0x31, 0x4E, 0x27, 0xB8, 0x59, 0xD6};
    (void)sendCmdSync(kHciLeSetAdvEnable, "\x00", 1, &status);

    if (!sendCmdSync(kHciLeSetRandomAddr, kStaticAddr, sizeof(kStaticAddr), &status) ||
        status != 0x00) {
      logf(1, "HCI_LE_Set_Random_Address failed status=0x%02x", status);
      return false;
    }

    // 100..150 ms ADV_IND, own_addr_type=random(1), all channels(7).
    static const uint8_t kAdvParams[15] = {
        0xA0, 0x00, 0xF0, 0x00, 0x00, 0x01, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00
    };
    if (!sendCmdSync(kHciLeSetAdvParams, kAdvParams, sizeof(kAdvParams), &status) ||
        status != 0x00) {
      logf(1, "HCI_LE_Set_Advertising_Parameters failed status=0x%02x", status);
      return false;
    }

    uint8_t advData[32];
    memset(advData, 0, sizeof(advData));
    size_t pos = 1u;
    advData[pos++] = 0x02; advData[pos++] = 0x01; advData[pos++] = 0x06;
    advData[pos++] = 0x05; advData[pos++] = 0x03;
    advData[pos++] = 0xF0; advData[pos++] = 0xFF;
    advData[pos++] = 0xFF; advData[pos++] = 0xFF;
    size_t nameLen = strlen(advName_);
    if (pos + 2u + nameLen > 32u) {
      nameLen = 32u - pos - 2u;
    }
    advData[pos++] = static_cast<uint8_t>(1u + nameLen);
    advData[pos++] = 0x09;
    memcpy(advData + pos, advName_, nameLen);
    pos += nameLen;
    advData[0] = static_cast<uint8_t>(pos - 1u);

    if (!sendCmdSync(kHciLeSetAdvData, advData, sizeof(advData), &status) || status != 0x00) {
      logf(1, "HCI_LE_Set_Advertising_Data failed status=0x%02x", status);
      return false;
    }

    static const uint8_t kEn = 0x01;
    if (!sendCmdSync(kHciLeSetAdvEnable, &kEn, 1, &status) || status != 0x00) {
      logf(1, "HCI_LE_Set_Advertising_Enable(1) failed status=0x%02x", status);
      return false;
    }
    wakeBeaconActive_ = false;
    return true;
  }

  // BT 4.0 (TI WL1283) shares a single advertising state machine with ACL;
  // do not issue ADV_NONCONN_IND commands while connected. CarPlayHelper uses
  // its background retrieveConnectedPeripherals fallback instead.
  bool startWakeupBeacon(uint32_t /*randSeed*/) {
    nonconnSupported_ = false;
    return false;
  }

  void stopAdvertising() {
    uint8_t status = 0;
    static const uint8_t kDis = 0x00;
    (void)sendCmdSync(kHciLeSetAdvEnable, &kDis, 1, &status);
    wakeBeaconActive_ = false;
  }

  bool wakeBeaconActive() const { return wakeBeaconActive_; }

  void forceLocalDisconnect(uint8_t reason = 0x16) {
    if (connHandle_ == 0xFFFFu) return;
    const uint16_t h = connHandle_;
    connHandle_ = 0xFFFFu;
    inflightPkts_ = 0;
    lastTxAclMs_ = 0;
    txQueueHead_ = 0;
    txQueueTail_ = 0;
    txQueueCount_ = 0;
    l2capNeed_ = 0;
    l2capPos_ = 0;
    wakeBeaconActive_ = false;
    if (cb_.onDisconnect) cb_.onDisconnect(cb_.ctx, h, reason);
  }

  bool disconnect(uint8_t reason = 0x13) {
    if (connHandle_ == 0xFFFFu) return false;
    uint8_t p[3] = {
        static_cast<uint8_t>(connHandle_ & 0xFFu),
        static_cast<uint8_t>((connHandle_ >> 8) & 0xFFu),
        reason
    };
    uint8_t status = 0xFF;
    if (!sendCmdSync(kHciDisconnect, p, sizeof(p), &status)) {
      return false;
    }
    if (status == 0x02) {
      // Unknown Connection Identifier: controller already dropped the link without 0x05.
      logf(0, "HCI_Disconnect status=0x02 (unknown handle), clearing local link");
      forceLocalDisconnect(0x16);
      return true;
    }
    return status == 0x00;
  }

  bool queueAttPdu(const uint8_t *pdu, size_t len) {
    return queueL2capPdu(kL2capCidAtt, pdu, len);
  }

  bool queueL2capPdu(uint16_t cid, const uint8_t *pdu, size_t len) {
    if (connHandle_ == 0xFFFFu || !pdu || len == 0 || len > 256u) return false;

    uint8_t l2cap[260];
    l2cap[0] = static_cast<uint8_t>(len & 0xFFu);
    l2cap[1] = static_cast<uint8_t>((len >> 8) & 0xFFu);
    l2cap[2] = static_cast<uint8_t>(cid & 0xFFu);
    l2cap[3] = static_cast<uint8_t>((cid >> 8) & 0xFFu);
    memcpy(l2cap + 4, pdu, len);
    const size_t total = 4u + len;

    const size_t maxFrag = (leAclMtu_ >= 27u && leAclMtu_ <= 64u) ? leAclMtu_ : 27u;
    const size_t needed = (total + maxFrag - 1u) / maxFrag;
    if (txQueueCount_ + needed > kTxQueueCap) {
      return false;
    }

    for (size_t off = 0; off < total; off += maxFrag) {
      const size_t chunk = (total - off < maxFrag) ? (total - off) : maxFrag;
      TxFrag &f = txQueue_[txQueueTail_];
      txQueueTail_ = (txQueueTail_ + 1u) % kTxQueueCap;
      ++txQueueCount_;

      const uint16_t hdrFlags = (off == 0) ? connHandle_ : static_cast<uint16_t>(connHandle_ | 0x1000u);
      f.pkt[0] = kH4Acl;
      f.pkt[1] = static_cast<uint8_t>(hdrFlags & 0xFFu);
      f.pkt[2] = static_cast<uint8_t>((hdrFlags >> 8) & 0xFFu);
      f.pkt[3] = static_cast<uint8_t>(chunk & 0xFFu);
      f.pkt[4] = static_cast<uint8_t>((chunk >> 8) & 0xFFu);
      memcpy(f.pkt + 5, l2cap + off, chunk);
      f.len = 5u + chunk;
    }

    flushTxQueue();
    return true;
  }

 private:
  static constexpr size_t kTxQueueCap = 32;

  struct TxFrag {
    uint8_t pkt[5 + 27]{};
    size_t  len = 0;
  };

  void logf(int isError, const char *fmt, ...) {
    if (!cb_.onLog) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    cb_.onLog(cb_.ctx, isError, buf);
  }

  void resetSession() {
    connHandle_ = 0xFFFFu;
    inflightPkts_ = 0;
    lastTxAclMs_ = 0;
    txQueueHead_ = 0;
    txQueueTail_ = 0;
    txQueueCount_ = 0;
    h4State_ = 0;
    h4Need_ = 0;
    h4Pos_ = 0;
    l2capNeed_ = 0;
    l2capPos_ = 0;
    l2capCid_ = 0;
    wakeBeaconActive_ = false;
  }

  bool drainTransportRx() {
    if (seqpacketMode_) {
      uint8_t frame[sizeof(VmhudMuxMsgHdr) + VMHUD_MUX_MAX_PAYLOAD];
      for (;;) {
        ssize_t n = recv(fd_, frame, sizeof(frame), MSG_DONTWAIT);
        if (n > 0) {
          if (static_cast<size_t>(n) >= sizeof(VmhudMuxMsgHdr)) {
            VmhudMuxMsgHdr hdr{};
            memcpy(&hdr, frame, sizeof(hdr));
            const size_t payLen = static_cast<size_t>(n) - sizeof(hdr);
            if (hdr.type == VMHUD_MUX_MSG_HCI_PKT && hdr.len <= payLen && hdr.len > 0) {
              feedRxBytes(frame + sizeof(hdr), hdr.len);
            } else if (hdr.type == VMHUD_MUX_EVT_LE_READY) {
              if (cb_.onLeReady) cb_.onLeReady(cb_.ctx, (hdr.flags & 0x01u) != 0);
            } else if (hdr.type == VMHUD_MUX_EVT_LE_YIELD) {
              waitCmdAborted_ = true;
              forceLocalDisconnect(0x16);
              if (cb_.onLeYield) cb_.onLeYield(cb_.ctx, hdr.flags);
            }
          }
        } else if (n == 0) {
          return false;
        } else {
          if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
          return false;
        }
      }
      return true;
    }

    uint8_t buf[512];
    for (;;) {
      ssize_t n = read(fd_, buf, sizeof(buf));
      if (n > 0) {
        feedRxBytes(buf, static_cast<size_t>(n));
      } else if (n == 0) {
        // On Linux PTYs with non-blocking termios, n == 0 can indicate an
        // empty buffer rather than hangup; POLLHUP/POLLERR/EIO handle real loss.
        break;
      } else {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
        return false;
      }
    }
    return true;
  }

  bool writeAll(const uint8_t *buf, size_t len) {
    if (fd_ < 0 || !buf || len == 0) return false;
    if (seqpacketMode_) {
      if (len > VMHUD_MUX_MAX_PAYLOAD) return false;
      uint8_t frame[sizeof(VmhudMuxMsgHdr) + VMHUD_MUX_MAX_PAYLOAD];
      VmhudMuxMsgHdr hdr{};
      hdr.type = VMHUD_MUX_MSG_HCI_PKT;
      hdr.flags = 0;
      hdr.len = static_cast<uint16_t>(len);
      memcpy(frame, &hdr, sizeof(hdr));
      memcpy(frame + sizeof(hdr), buf, len);
#ifdef MSG_NOSIGNAL
      const int sendFlags = MSG_NOSIGNAL;
#else
      const int sendFlags = 0;
#endif
      const uint64_t deadline = monotonicMs() + 2000ull;
      for (;;) {
        ssize_t w = send(fd_, frame, sizeof(hdr) + len, sendFlags | MSG_DONTWAIT);
        if (w == static_cast<ssize_t>(sizeof(hdr) + len)) return true;
        if (w < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
          if (monotonicMs() >= deadline) return false;
          struct pollfd pfd {fd_, POLLOUT, 0};
          (void)poll(&pfd, 1, 20);
          continue;
        }
        return false;
      }
    }

    size_t off = 0;
    const uint64_t deadline = monotonicMs() + 2000ull;
    while (off < len) {
      ssize_t w = write(fd_, buf + off, len - off);
      if (w > 0) {
        off += static_cast<size_t>(w);
        continue;
      }
      if (w < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
        if (monotonicMs() >= deadline) return false;
        struct pollfd pfd {fd_, POLLOUT, 0};
        (void)poll(&pfd, 1, 20);
        continue;
      }
      return false;
    }
    return true;
  }

  bool sendCmdSync(uint16_t opcode,
                   const void *params,
                   size_t plen,
                   uint8_t *outStatus,
                   uint8_t *outRsp = nullptr,
                   size_t *outRspLen = nullptr) {
    if (fd_ < 0 || plen > 255u) return false;
    uint8_t cmd[4 + 255];
    cmd[0] = kH4Cmd;
    cmd[1] = static_cast<uint8_t>(opcode & 0xFFu);
    cmd[2] = static_cast<uint8_t>((opcode >> 8) & 0xFFu);
    cmd[3] = static_cast<uint8_t>(plen);
    if (plen > 0 && params) memcpy(cmd + 4, params, plen);

    waitCmdDone_ = false;
    waitCmdAborted_ = false;
    waitCmdOpcode_ = opcode;
    waitCmdStatus_ = 0xFF;
    waitCmdRspLen_ = 0;

    if (!writeAll(cmd, 4u + plen)) return false;

    const uint64_t deadline = monotonicMs() + 4500ull;
    while (!waitCmdDone_ && !waitCmdAborted_) {
      uint64_t now = monotonicMs();
      if (now >= deadline) return false;
      int rem = static_cast<int>(deadline - now);
      if (rem > 100) rem = 100;
      struct pollfd pfd {fd_, POLLIN, 0};
      int pr = poll(&pfd, 1, rem);
      if (pr < 0) {
        if (errno == EINTR) continue;
        return false;
      }
      if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) return false;
      if (pfd.revents & POLLIN) {
        if (!drainTransportRx()) return false;
      }
    }
    if (waitCmdAborted_) return false;

    if (outStatus) *outStatus = waitCmdStatus_;
    if (outRsp && outRspLen) {
      const size_t n = (waitCmdRspLen_ < 64u) ? waitCmdRspLen_ : 64u;
      if (n > 0) memcpy(outRsp, waitCmdRsp_, n);
      *outRspLen = n;
    }
    return true;
  }

  void flushTxQueue() {
    if (fd_ < 0 || connHandle_ == 0xFFFFu) return;
    while (txQueueCount_ > 0 && inflightPkts_ < maxLePkts_) {
      const TxFrag &f = txQueue_[txQueueHead_];
      if (!writeAll(f.pkt, f.len)) {
        break;
      }
      txQueueHead_ = (txQueueHead_ + 1u) % kTxQueueCap;
      --txQueueCount_;
      ++inflightPkts_;
      lastTxAclMs_ = monotonicMs();
    }
  }

  void feedRxByte(uint8_t b) {
    if (h4State_ == 0) {
      if (b == kH4Event) {
        h4Type_ = b;
        h4State_ = 1;
        h4Pos_ = 0;
        h4Need_ = 2;
      } else if (b == kH4Acl) {
        h4Type_ = b;
        h4State_ = 1;
        h4Pos_ = 0;
        h4Need_ = 4;
      }
      return;
    }

    if (h4Pos_ < sizeof(h4Buf_)) {
      h4Buf_[h4Pos_++] = b;
    } else {
      h4State_ = 0;
      return;
    }

    if (h4State_ == 1 && h4Pos_ == h4Need_) {
      size_t plen = (h4Type_ == kH4Event)
                        ? h4Buf_[1]
                        : (static_cast<size_t>(h4Buf_[2]) |
                           (static_cast<size_t>(h4Buf_[3]) << 8));
      if (h4Pos_ + plen > sizeof(h4Buf_)) {
        h4State_ = 0;
        return;
      }
      if (plen == 0) {
        const uint8_t pktType = h4Type_;
        const size_t pktLen = h4Pos_;
        uint8_t pktCopy[sizeof(h4Buf_)];
        memcpy(pktCopy, h4Buf_, pktLen);
        h4State_ = 0;
        h4Pos_ = 0;
        h4Need_ = 0;
        dispatchH4Packet(pktType, pktCopy, pktLen);
      } else {
        h4Need_ = h4Pos_ + plen;
        h4State_ = 2;
      }
      return;
    }

    if (h4State_ == 2 && h4Pos_ == h4Need_) {
      const uint8_t pktType = h4Type_;
      const size_t pktLen = h4Pos_;
      uint8_t pktCopy[sizeof(h4Buf_)];
      memcpy(pktCopy, h4Buf_, pktLen);
      h4State_ = 0;
      h4Pos_ = 0;
      h4Need_ = 0;
      dispatchH4Packet(pktType, pktCopy, pktLen);
    }
  }

  void dispatchH4Packet(uint8_t type, const uint8_t *buf, size_t len) {
    if (type == kH4Event) {
      if (len < 2u) return;
      handleHciEvent(buf[0], buf + 2, buf[1]);
    } else if (type == kH4Acl) {
      if (len < 4u) return;
      const uint16_t hf = static_cast<uint16_t>(buf[0]) |
                          (static_cast<uint16_t>(buf[1]) << 8);
      const uint16_t h = hf & 0x0FFFu;
      const uint8_t pb = static_cast<uint8_t>((hf >> 12) & 0x03u);
      const size_t dlen = static_cast<size_t>(buf[2]) |
                          (static_cast<size_t>(buf[3]) << 8);
      handleAclData(h, pb, buf + 4, dlen);
    }
  }

  void handleHciEvent(uint8_t evt, const uint8_t *p, size_t plen) {
    if (evt == 0x0E && plen >= 4u) {
      // Command Complete
      uint16_t op = static_cast<uint16_t>(p[1]) | (static_cast<uint16_t>(p[2]) << 8);
      if (op == waitCmdOpcode_) {
        waitCmdStatus_ = p[3];
        waitCmdRspLen_ = (plen > 4u) ? (plen - 4u) : 0u;
        if (waitCmdRspLen_ > sizeof(waitCmdRsp_)) waitCmdRspLen_ = sizeof(waitCmdRsp_);
        if (waitCmdRspLen_ > 0) memcpy(waitCmdRsp_, p + 4, waitCmdRspLen_);
        waitCmdDone_ = true;
      }
    } else if (evt == 0x0F && plen >= 4u) {
      // Command Status
      uint16_t op = static_cast<uint16_t>(p[2]) | (static_cast<uint16_t>(p[3]) << 8);
      if (op == waitCmdOpcode_) {
        waitCmdStatus_ = p[0];
        waitCmdRspLen_ = 0;
        waitCmdDone_ = true;
      }
    } else if (evt == 0x13 && plen >= 1u) {
      // Number of Completed Packets
      const uint8_t numH = p[0];
      for (uint8_t i = 0; i < numH && (1u + i * 4u + 3u) < plen; ++i) {
        uint16_t h = (static_cast<uint16_t>(p[1 + i * 4u]) |
                      (static_cast<uint16_t>(p[2 + i * 4u]) << 8)) & 0x0FFFu;
        uint16_t done = static_cast<uint16_t>(p[3 + i * 4u]) |
                        (static_cast<uint16_t>(p[4 + i * 4u]) << 8);
        if (h == connHandle_) {
          inflightPkts_ = (done >= inflightPkts_) ? 0u : (inflightPkts_ - done);
        }
      }
      flushTxQueue();
    } else if (evt == 0x3E && plen >= 4u) {
      // LE Meta Event
      const uint8_t sub = p[0];
      if ((sub == 0x01 || sub == 0x0A) && plen >= 4u && p[1] == 0x00) {
        const uint16_t h = static_cast<uint16_t>(p[2]) |
                           (static_cast<uint16_t>(p[3] & 0x0Fu) << 8);
        connHandle_ = h;
        inflightPkts_ = 0;
        txQueueHead_ = 0;
        txQueueTail_ = 0;
        txQueueCount_ = 0;
        l2capNeed_ = 0;
        l2capPos_ = 0;
        wakeBeaconActive_ = false;
        if (cb_.onConnect) cb_.onConnect(cb_.ctx, h);
      }
    } else if (evt == 0x05 && plen >= 4u) {
      // Disconnection Complete
      if (p[0] == 0x00) {
        uint16_t h = static_cast<uint16_t>(p[1]) |
                     (static_cast<uint16_t>(p[2] & 0x0Fu) << 8);
        if (h == connHandle_) {
          const uint8_t reason = p[3];
          connHandle_ = 0xFFFFu;
          inflightPkts_ = 0;
          txQueueHead_ = 0;
          txQueueTail_ = 0;
          txQueueCount_ = 0;
          l2capNeed_ = 0;
          l2capPos_ = 0;
          wakeBeaconActive_ = false;
          if (cb_.onDisconnect) cb_.onDisconnect(cb_.ctx, h, reason);
        }
      }
    }
  }

  void handleAclData(uint16_t handle, uint8_t pb, const uint8_t *data, size_t len) {
    if (handle != connHandle_ || !data || len == 0) return;

    if (pb == 0x02 || pb == 0x00) {
      if (len < 4u) return;
      l2capNeed_ = static_cast<size_t>(data[0]) | (static_cast<size_t>(data[1]) << 8);
      l2capCid_ = static_cast<uint16_t>(data[2]) | (static_cast<uint16_t>(data[3]) << 8);
      if (l2capNeed_ == 0 || l2capNeed_ > sizeof(l2capBuf_)) {
        l2capNeed_ = 0;
        return;
      }
      const size_t copyLen = len - 4u;
      if (copyLen > l2capNeed_) {
        l2capNeed_ = 0;
        return;
      }
      memcpy(l2capBuf_, data + 4u, copyLen);
      l2capPos_ = copyLen;
    } else if (pb == 0x01) {
      if (l2capNeed_ == 0 || l2capPos_ + len > l2capNeed_) {
        l2capNeed_ = 0;
        l2capPos_ = 0;
        return;
      }
      memcpy(l2capBuf_ + l2capPos_, data, len);
      l2capPos_ += len;
    } else {
      return;
    }

    if (l2capNeed_ > 0 && l2capPos_ == l2capNeed_) {
      const size_t readyLen = l2capNeed_;
      const uint16_t readyCid = l2capCid_;
      l2capNeed_ = 0;
      l2capPos_ = 0;

      if (readyCid == kL2capCidAtt) {
        if (cb_.onAttPdu) cb_.onAttPdu(cb_.ctx, l2capBuf_, readyLen);
      } else if (readyCid == kL2capCidSig && readyLen >= 2u) {
        // Reject unknown L2CAP LE signaling requests cleanly.
        const uint8_t code = l2capBuf_[0];
        const uint8_t ident = l2capBuf_[1];
        logf(0, "L2CAP sig code=0x%02x id=0x%02x len=%zu", code, ident, readyLen);
        if (code != 0x01 && code != 0x13) {
          const uint8_t rej[6] = {0x01, ident, 0x02, 0x00, 0x00, 0x00};
          queueL2capPdu(kL2capCidSig, rej, sizeof(rej));
        }
      } else if (readyCid == kL2capCidSmp && readyLen >= 1u) {
        // Pairing Not Supported (0x05) so iOS falls back to unauthenticated GATT.
        logf(0, "L2CAP smp op=0x%02x len=%zu", l2capBuf_[0], readyLen);
        if (l2capBuf_[0] == 0x01 || l2capBuf_[0] == 0x0B) {
          const uint8_t fail[2] = {0x05, 0x05};
          queueL2capPdu(kL2capCidSmp, fail, sizeof(fail));
        }
      }
    }
  }

  int fd_ = -1;
  bool seqpacketMode_ = false;
  HciCallbacks cb_{};
  char advName_[24] = "VIETMAP-HUD-H50";
  uint16_t connHandle_ = 0xFFFFu;
  uint16_t leAclMtu_ = 27u;
  uint8_t maxLePkts_ = 1u;
  uint8_t inflightPkts_ = 0u;
  uint64_t lastTxAclMs_ = 0;
  bool nonconnSupported_ = true;
  bool wakeBeaconActive_ = false;
  bool leStatesProbed_ = false;

  TxFrag txQueue_[kTxQueueCap]{};
  size_t txQueueHead_ = 0;
  size_t txQueueTail_ = 0;
  size_t txQueueCount_ = 0;

  uint8_t h4State_ = 0;
  uint8_t h4Type_ = 0;
  size_t h4Need_ = 0;
  size_t h4Pos_ = 0;
  uint8_t h4Buf_[512]{};

  uint16_t l2capCid_ = 0;
  size_t l2capNeed_ = 0;
  size_t l2capPos_ = 0;
  uint8_t l2capBuf_[300]{};

  bool waitCmdDone_ = false;
  bool waitCmdAborted_ = false;
  uint16_t waitCmdOpcode_ = 0;
  uint8_t waitCmdStatus_ = 0;
  uint8_t waitCmdRsp_[64]{};
  size_t waitCmdRspLen_ = 0;
};

}  // namespace vmhud_ble
