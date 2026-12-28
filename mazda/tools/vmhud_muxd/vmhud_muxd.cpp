// SPDX-License-Identifier: AGPL-3.0-or-later
// vmhud_muxd — Self-hosted TI WL1283 UART HCI multiplexer for Mazda CMU150.
// Shares /dev/ttymxc3 between OEM bds (high PTY > 31) and vmhud_bled over
// an event-driven abstract AF_UNIX SOCK_SEQPACKET socket (@vmhud_le).
// Zero periodic /tmp writes; zero heap allocation in the packet loop.

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "mux_core.h"

namespace {

volatile sig_atomic_t g_stop = 0;
volatile sig_atomic_t g_dumpStats = 0;

void onStopSig(int) { g_stop = 1; }
void onDumpSig(int) { g_dumpStats = 1; }

uint64_t monotonicMs() {
  struct timespec ts {};
#ifdef __linux__
  if (syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts) == 0) {
    return static_cast<uint64_t>(ts.tv_sec) * 1000ull +
           static_cast<uint64_t>(ts.tv_nsec) / 1000000ull;
  }
#else
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
    return static_cast<uint64_t>(ts.tv_sec) * 1000ull +
           static_cast<uint64_t>(ts.tv_nsec) / 1000000ull;
  }
#endif
  return static_cast<uint64_t>(time(nullptr)) * 1000ull;
}

speed_t baudToSpeed(uint32_t baud, bool &standard) {
  standard = true;
  switch (baud) {
    case 9600:    return B9600;
    case 19200:   return B19200;
    case 38400:   return B38400;
    case 57600:   return B57600;
    case 115200:  return B115200;
    case 230400:  return B230400;
#ifdef B460800
    case 460800:  return B460800;
#endif
#ifdef B921600
    case 921600:  return B921600;
#endif
#ifdef B1000000
    case 1000000: return B1000000;
#endif
#ifdef B1152000
    case 1152000: return B1152000;
#endif
#ifdef B1500000
    case 1500000: return B1500000;
#endif
#ifdef B2000000
    case 2000000: return B2000000;
#endif
#ifdef B3000000
    case 3000000: return B3000000;
#endif
#ifdef B3500000
    case 3500000: return B3500000;
#endif
#ifdef B4000000
    case 4000000: return B4000000;
#endif
    default:
      standard = false;
      return B115200;
  }
}

bool configureUart(int fd, uint32_t baud, bool rtscts) {
  struct termios tio {};
  if (tcgetattr(fd, &tio) != 0) return false;
  cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD | CS8);
  tio.c_cflag &= static_cast<tcflag_t>(~(PARENB | CSTOPB));
  if (rtscts) {
    tio.c_cflag |= CRTSCTS;
  } else {
    tio.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
  }
  tio.c_cc[VMIN] = 1;
  tio.c_cc[VTIME] = 0;

  bool standard = false;
  speed_t spd = baudToSpeed(baud, standard);
  if (standard) {
    cfsetispeed(&tio, spd);
    cfsetospeed(&tio, spd);
    return tcsetattr(fd, TCSANOW, &tio) == 0;
  }

  if (tcsetattr(fd, TCSANOW, &tio) != 0) return false;
  return false;
}

bool writeAllFd(int fd, const uint8_t *buf, size_t len, uint64_t timeoutMs = 1500ull) {
  if (fd < 0 || !buf || len == 0) return false;
  size_t off = 0;
  const uint64_t deadline = monotonicMs() + timeoutMs;
  while (off < len) {
    ssize_t w = write(fd, buf + off, len - off);
    if (w > 0) {
      off += static_cast<size_t>(w);
      continue;
    }
    if (w < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
      if (monotonicMs() >= deadline) return false;
      struct pollfd pfd {fd, POLLOUT, 0};
      (void)poll(&pfd, 1, 10);
      continue;
    }
    return false;
  }
  return true;
}

int parsePtsIndex(const char *path) {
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

// Reserve low PTYs (<= 31) outside Wireless Android Auto scan range, fork/exec
// vmhud_muxd, wait for ttyBDS symlink to resolve to /dev/pts/N (N > 31).
int runStartMux(int argc, char **argv) {
  if (argc < 5) {
    fprintf(stderr, "Usage: %s --start-mux <ttyBDS> <pidfile> <vmhud_muxd> [args...]\n", argv[0]);
    return 2;
  }
  const char *ttyBds = argv[2];
  const char *pidFile = argv[3];
  const char *muxExe = argv[4];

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
      fprintf(stderr, "reserve low PTYs failed: %s\n", strerror(errno));
      releaseHeld();
      return 1;
    }
    (void)fcntl(pfd, F_SETFD, FD_CLOEXEC);
    const char *name = ptsname(pfd);
    int idx = parsePtsIndex(name);
    if (idx < 0) {
      fprintf(stderr, "cannot verify PTY allocator: %s\n", name ? name : "(null)");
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

  pid_t child = fork();
  if (child < 0) {
    fprintf(stderr, "fork vmhud_muxd failed: %s\n", strerror(errno));
    releaseHeld();
    return 1;
  }
  if (child == 0) {
    (void)setsid();
    execv(muxExe, &argv[4]);
    fprintf(stderr, "exec %s failed: %s\n", muxExe, strerror(errno));
    _exit(127);
  }

  const uint64_t deadline = monotonicMs() + 5000ull;
  bool ready = false;
  char bdsTarget[128] = {0};

  while (monotonicMs() < deadline) {
    int st = 0;
    if (waitpid(child, &st, WNOHANG) == child) {
      fprintf(stderr, "vmhud_muxd exited during startup\n");
      releaseHeld();
      return 1;
    }
    ssize_t nb = readlink(ttyBds, bdsTarget, sizeof(bdsTarget) - 1u);
    if (nb > 0) {
      bdsTarget[nb] = '\0';
      int ib = parsePtsIndex(bdsTarget);
      struct stat sb {};
      if (ib >= 0 && stat(ttyBds, &sb) == 0) {
        if (ib <= 31) {
          fprintf(stderr, "vmhud_muxd allocated low PTY %s\n", bdsTarget);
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
    fprintf(stderr, "vmhud_muxd did not obtain high PTY\n");
    kill(child, SIGTERM);
    return 1;
  }

  FILE *pf = fopen(pidFile, "w");
  if (!pf) {
    fprintf(stderr, "cannot write pidfile %s: %s\n", pidFile, strerror(errno));
    kill(child, SIGTERM);
    return 1;
  }
  fprintf(pf, "%ld\n", static_cast<long>(child));
  fclose(pf);

  printf("RADIO_PTY bds=%s pid=%ld\n", bdsTarget, static_cast<long>(child));
  return 0;
}

int bindAbstractSeqpacket(const char *sockName) {
  if (!sockName || !sockName[0]) return -1;
  struct sockaddr_un addr {};
  const size_t nlen = strlen(sockName);
  if (nlen >= sizeof(addr.sun_path) - 1u) return -1;

  int fd = socket(AF_UNIX, SOCK_SEQPACKET, 0);
  if (fd < 0) return -1;
  int fl = fcntl(fd, F_GETFL, 0);
  if (fl >= 0) (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
  (void)fcntl(fd, F_SETFD, FD_CLOEXEC);

  addr.sun_family = AF_UNIX;
  addr.sun_path[0] = '\0';
  memcpy(addr.sun_path + 1, sockName, nlen);
  const socklen_t alen =
      static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + 1u + nlen);

  if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), alen) != 0) {
    close(fd);
    return -1;
  }
  if (listen(fd, 4) != 0) {
    close(fd);
    return -1;
  }
  return fd;
}

bool sendMuxMsg(int fd, uint8_t type, uint8_t flags, const void *payload, size_t len) {
  if (fd < 0 || len > VMHUD_MUX_MAX_PAYLOAD) return false;
  uint8_t frame[sizeof(VmhudMuxMsgHdr) + VMHUD_MUX_MAX_PAYLOAD];
  VmhudMuxMsgHdr hdr{};
  hdr.type = type;
  hdr.flags = flags;
  hdr.len = static_cast<uint16_t>(len);
  memcpy(frame, &hdr, sizeof(hdr));
  if (len > 0 && payload) {
    memcpy(frame + sizeof(hdr), payload, len);
  }
#ifdef MSG_NOSIGNAL
  const int sendFlags = MSG_DONTWAIT | MSG_NOSIGNAL;
#else
  const int sendFlags = MSG_DONTWAIT;
#endif
  ssize_t s = send(fd, frame, sizeof(hdr) + len, sendFlags);
  return s == static_cast<ssize_t>(sizeof(hdr) + len);
}

void atomicWriteFile(const char *path, const char *data, size_t len) {
  if (!path || !path[0]) return;
  char tmp[512];
  int tn = snprintf(tmp, sizeof(tmp), "%s.tmp", path);
  if (tn <= 0 || static_cast<size_t>(tn) >= sizeof(tmp)) return;
  int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) return;
  ssize_t w = write(fd, data, len);
  int c = close(fd);
  if (w == static_cast<ssize_t>(len) && c == 0) {
    (void)rename(tmp, path);
  } else {
    unlink(tmp);
  }
}

struct RuntimeCtx {
  int chipFd = -1;
  int bdsFd = -1;
  int leClientFd = -1;
  const char *readyOutPath = nullptr;
  const char *statusPath = nullptr;
  uint64_t startMs = 0;
  vmhud_mux::MuxCore *mux = nullptr;
};

void cbSendChip(void *ctx, const uint8_t *d, size_t n) {
  auto *r = static_cast<RuntimeCtx *>(ctx);
  if (r && r->chipFd >= 0) (void)writeAllFd(r->chipFd, d, n);
}

void cbSendBds(void *ctx, const uint8_t *d, size_t n) {
  auto *r = static_cast<RuntimeCtx *>(ctx);
  if (r && r->bdsFd >= 0) (void)writeAllFd(r->bdsFd, d, n);
}

void cbSendLeHci(void *ctx, const uint8_t *pkt, size_t len) {
  auto *r = static_cast<RuntimeCtx *>(ctx);
  if (r && r->leClientFd >= 0) {
    (void)sendMuxMsg(r->leClientFd, VMHUD_MUX_MSG_HCI_PKT, 0u, pkt, len);
  }
}

void cbSendLeEvent(void *ctx, uint8_t evtType, uint8_t flags) {
  auto *r = static_cast<RuntimeCtx *>(ctx);
  if (r && r->leClientFd >= 0) {
    (void)sendMuxMsg(r->leClientFd, evtType, flags, nullptr, 0u);
  }
}

void cbOnChipBaudSwitch(void *ctx, uint32_t newBaud) {
  auto *r = static_cast<RuntimeCtx *>(ctx);
  if (!r || r->chipFd < 0) return;
  (void)tcdrain(r->chipFd);
  if (configureUart(r->chipFd, newBaud, true)) {
    fprintf(stderr, "vmhud_muxd: TI baud switch: chip UART now %u baud\n",
            static_cast<unsigned>(newBaud));
  } else {
    fprintf(stderr, "vmhud_muxd: TI baud switch to %u failed: %s\n",
            static_cast<unsigned>(newBaud), strerror(errno));
  }
}

void cbOnBdsReady(void *ctx) {
  auto *r = static_cast<RuntimeCtx *>(ctx);
  if (r && r->readyOutPath && r->readyOutPath[0]) {
    atomicWriteFile(r->readyOutPath, "1\n", 2u);
  }
}

void cbOnLog(void *, const char *msg) {
  if (msg) fprintf(stderr, "vmhud_muxd: %s\n", msg);
}

}  // namespace

int main(int argc, char **argv) {
  if (argc >= 2 && strcmp(argv[1], "--start-mux") == 0) {
    return runStartMux(argc, argv);
  }

  const char *chipPath = "/dev/ttymxc3";
  const char *bdsLink = "/tmp/vmhud-ble/ttyBDS";
  const char *readyFlag = "/tmp/bds_ready_flag";
  const char *readyOut = "/tmp/vmhud-ble/mux.ready";
  const char *statusPath = "/tmp/vmhud-ble/shim.json";
  uint32_t initBaud = 115200u;
  uint64_t leDelaySec = 5u;

  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--chip") == 0 && i + 1 < argc) {
      chipPath = argv[++i];
    } else if (strcmp(argv[i], "--bds") == 0 && i + 1 < argc) {
      bdsLink = argv[++i];
    } else if (strcmp(argv[i], "--baud") == 0 && i + 1 < argc) {
      initBaud = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
    } else if (strcmp(argv[i], "--ready-flag") == 0 && i + 1 < argc) {
      readyFlag = argv[++i];
    } else if (strcmp(argv[i], "--ready-out") == 0 && i + 1 < argc) {
      readyOut = argv[++i];
    } else if (strcmp(argv[i], "--status") == 0 && i + 1 < argc) {
      statusPath = argv[++i];
    } else if (strcmp(argv[i], "--le-delay") == 0 && i + 1 < argc) {
      leDelaySec = static_cast<uint64_t>(strtoull(argv[++i], nullptr, 10));
    }
  }

  signal(SIGPIPE, SIG_IGN);
  signal(SIGTERM, onStopSig);
  signal(SIGINT, onStopSig);
  signal(SIGUSR2, onDumpSig);

  int chipFd = open(chipPath, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (chipFd < 0) {
    fprintf(stderr, "vmhud_muxd: open %s failed: %s\n", chipPath, strerror(errno));
    return 1;
  }
  (void)fcntl(chipFd, F_SETFD, FD_CLOEXEC);
  if (!configureUart(chipFd, initBaud, true)) {
    fprintf(stderr, "vmhud_muxd: configureUart %s (%u) failed: %s\n",
            chipPath, static_cast<unsigned>(initBaud), strerror(errno));
    close(chipFd);
    return 1;
  }

  int bdsFd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (bdsFd < 0 || grantpt(bdsFd) != 0 || unlockpt(bdsFd) != 0) {
    fprintf(stderr, "vmhud_muxd: allocate BDS PTY failed: %s\n", strerror(errno));
    if (bdsFd >= 0) close(bdsFd);
    close(chipFd);
    return 1;
  }
  (void)fcntl(bdsFd, F_SETFD, FD_CLOEXEC);
  const char *slaveName = ptsname(bdsFd);
  if (!slaveName) {
    fprintf(stderr, "vmhud_muxd: ptsname failed\n");
    close(bdsFd);
    close(chipFd);
    return 1;
  }

  // Keep a dummy slave fd open for the daemon's lifetime so Linux never sets
  // TTY_OTHER_CLOSED on bdsFd (which would make poll() busy-spin on POLLHUP
  // before bds opens ttyBDS or if bds restarts) and raw termios persists.
  int slaveHoldFd = open(slaveName, O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (slaveHoldFd >= 0) {
    (void)configureUart(slaveHoldFd, initBaud, true);
  }

  // Bind @vmhud_le before publishing the ttyBDS symlink so --start-mux only
  // reports ready once both endpoints are live.
  int listenFd = bindAbstractSeqpacket(VMHUD_MUX_SOCK_NAME);
  if (listenFd < 0) {
    fprintf(stderr, "vmhud_muxd: bind(@%s) failed: %s\n",
            VMHUD_MUX_SOCK_NAME, strerror(errno));
    if (slaveHoldFd >= 0) close(slaveHoldFd);
    close(bdsFd);
    close(chipFd);
    return 1;
  }

  unlink(bdsLink);
  if (symlink(slaveName, bdsLink) != 0) {
    fprintf(stderr, "vmhud_muxd: symlink %s -> %s failed: %s\n",
            bdsLink, slaveName, strerror(errno));
    close(listenFd);
    if (slaveHoldFd >= 0) close(slaveHoldFd);
    close(bdsFd);
    close(chipFd);
    return 1;
  }

  fprintf(stderr, "vmhud_muxd: chip %s (%u baud), bds %s (%s), le @%s, delay %llu s\n",
          chipPath, static_cast<unsigned>(initBaud), bdsLink, slaveName,
          VMHUD_MUX_SOCK_NAME, static_cast<unsigned long long>(leDelaySec));

  vmhud_mux::MuxCore mux(initBaud, leDelaySec * 1000ull);
  RuntimeCtx rctx{};
  rctx.chipFd = chipFd;
  rctx.bdsFd = bdsFd;
  rctx.readyOutPath = readyOut;
  rctx.statusPath = statusPath;
  rctx.startMs = monotonicMs();
  rctx.mux = &mux;

  vmhud_mux::MuxCallbacks mcb{};
  mcb.ctx = &rctx;
  mcb.sendChip = cbSendChip;
  mcb.sendBds = cbSendBds;
  mcb.sendLeHci = cbSendLeHci;
  mcb.sendLeEvent = cbSendLeEvent;
  mcb.onChipBaudSwitch = cbOnChipBaudSwitch;
  mcb.onBdsReady = cbOnBdsReady;
  mcb.onLog = cbOnLog;
  mux.setCallbacks(mcb);

  uint64_t lastReadyFlagPollMs = 0;

  while (!g_stop) {
    const uint64_t nowMs = monotonicMs();
    if (!mux.stats().bdsReady && (nowMs - lastReadyFlagPollMs) >= 250ull) {
      lastReadyFlagPollMs = nowMs;
      if (readyFlag && access(readyFlag, F_OK) == 0) {
        mux.onBdsReadyFlagSeen(nowMs);
      }
    }

    if (g_dumpStats) {
      g_dumpStats = 0;
      char jbuf[512];
      size_t jlen = mux.formatStatsJson(jbuf, sizeof(jbuf), (nowMs - rctx.startMs) / 1000ull);
      if (jlen > 0 && statusPath && statusPath[0]) {
        atomicWriteFile(statusPath, jbuf, jlen);
      }
    }

    struct pollfd pfds[4] = {
        {chipFd, POLLIN, 0},
        {bdsFd, POLLIN, 0},
        {listenFd, POLLIN, 0},
        {rctx.leClientFd, POLLIN, 0},
    };
    const nfds_t nfds = (rctx.leClientFd >= 0) ? 4 : 3;
    const int timeoutMs = mux.nextPollTimeoutMs(nowMs);
    int pr = poll(pfds, nfds, timeoutMs);
    if (pr < 0) {
      if (errno == EINTR) continue;
      break;
    }

    const uint64_t rxMs = monotonicMs();

    // 1. Chip -> Host (highest priority)
    if (pfds[0].revents & POLLIN) {
      uint8_t buf[1024];
      for (;;) {
        ssize_t n = read(chipFd, buf, sizeof(buf));
        if (n > 0) {
          mux.feedChipBytes(buf, static_cast<size_t>(n), rxMs);
        } else {
          break;
        }
      }
    }
    if (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
      fprintf(stderr, "vmhud_muxd: chip UART lost\n");
      break;
    }

    // 2. bds -> Chip (always before LE)
    if (pfds[1].revents & POLLIN) {
      uint8_t buf[1024];
      for (;;) {
        ssize_t n = read(bdsFd, buf, sizeof(buf));
        if (n > 0) {
          mux.feedBdsBytes(buf, static_cast<size_t>(n), rxMs);
        } else {
          break;
        }
      }
    } else if (pfds[1].revents & POLLHUP) {
      // Defensive backoff if slaveHoldFd could not be opened.
      struct timespec nap {0, 10000000L};
      nanosleep(&nap, nullptr);
    }

    // 3. Existing @vmhud_le client messages (must run before accept so stale
    //    pfds[3].revents from a closing client never act on a newly accepted fd).
    if (nfds == 4 && rctx.leClientFd >= 0) {
      if (pfds[3].revents & POLLIN) {
        uint8_t frame[sizeof(VmhudMuxMsgHdr) + VMHUD_MUX_MAX_PAYLOAD];
        for (;;) {
          ssize_t n = recv(rctx.leClientFd, frame, sizeof(frame), MSG_DONTWAIT);
          if (n > 0) {
            if (static_cast<size_t>(n) >= sizeof(VmhudMuxMsgHdr)) {
              VmhudMuxMsgHdr hdr{};
              memcpy(&hdr, frame, sizeof(hdr));
              const size_t payLen = static_cast<size_t>(n) - sizeof(hdr);
              if (hdr.type == VMHUD_MUX_MSG_HCI_PKT && hdr.len <= payLen) {
                mux.onLeHciPacket(frame + sizeof(hdr), hdr.len, rxMs);
              } else if (hdr.type == VMHUD_MUX_REQ_STATS) {
                char jbuf[512];
                size_t jlen = mux.formatStatsJson(jbuf, sizeof(jbuf),
                                                  (rxMs - rctx.startMs) / 1000ull);
                (void)sendMuxMsg(rctx.leClientFd, VMHUD_MUX_RSP_STATS, 0u, jbuf, jlen);
              }
            }
          } else if (n == 0) {
            close(rctx.leClientFd);
            rctx.leClientFd = -1;
            mux.setLeClientConnected(false, rxMs);
            fprintf(stderr, "vmhud_muxd: @%s client disconnected\n", VMHUD_MUX_SOCK_NAME);
            break;
          } else {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
            close(rctx.leClientFd);
            rctx.leClientFd = -1;
            mux.setLeClientConnected(false, rxMs);
            break;
          }
        }
      }
      if (rctx.leClientFd >= 0 && (pfds[3].revents & (POLLHUP | POLLERR | POLLNVAL))) {
        close(rctx.leClientFd);
        rctx.leClientFd = -1;
        mux.setLeClientConnected(false, rxMs);
        fprintf(stderr, "vmhud_muxd: @%s client hangup\n", VMHUD_MUX_SOCK_NAME);
      }
    }

    // 4. Accept new @vmhud_le client
    if (pfds[2].revents & POLLIN) {
      int cfd = accept(listenFd, nullptr, nullptr);
      if (cfd >= 0) {
        int fl = fcntl(cfd, F_GETFL, 0);
        if (fl >= 0) (void)fcntl(cfd, F_SETFL, fl | O_NONBLOCK);
        (void)fcntl(cfd, F_SETFD, FD_CLOEXEC);
        if (rctx.leClientFd >= 0) {
          close(rctx.leClientFd);
          rctx.leClientFd = -1;
          mux.setLeClientConnected(false, rxMs);
        }
        rctx.leClientFd = cfd;
        mux.setLeClientConnected(true, rxMs);
        fprintf(stderr, "vmhud_muxd: @%s client connected\n", VMHUD_MUX_SOCK_NAME);
      }
    }

    mux.tick(rxMs);
  }

  if (rctx.leClientFd >= 0) close(rctx.leClientFd);
  close(listenFd);
  unlink(bdsLink);
  if (slaveHoldFd >= 0) close(slaveHoldFd);
  close(bdsFd);
  close(chipFd);
  return 0;
}
