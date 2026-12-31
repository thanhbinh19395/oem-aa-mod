// SPDX-License-Identifier: AGPL-3.0-or-later
// Zero-fork non-blocking RFC 6455 WebSocket push server for the Mazda CMU Opera
// overlay (vmhud_osd.js). Hardware-independent and host-testable in C++11 (GCC 4.9.1+).
#pragma once

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include "vmhud_engine.h"

namespace vmhud_ble {

struct OsdPrefs {
  uint8_t  mode         = 1;     // 0=off, 1..5=VietMap Live layouts
  uint16_t x            = 610;   // 0..800 px
  uint16_t y            = 24;    // 0..480 px
  uint8_t  opacity      = 100;   // 100 | 85 | 70 | 50
  uint8_t  showSpeed    = 1;     // 0 | 1
  uint8_t  showLanes    = 1;     // 0 | 1
  uint8_t  cameraAlerts = 0;     // 0 | 1
  uint8_t  liveActivity = 0;     // 0 | 1 (default off: standalone CMU mode)
  uint8_t  overTol      = 0;     // 0..20 km/h
  uint8_t  debug        = 0;     // 0 | 1
  uint32_t rev          = 0;     // 0..2147483647
  // TPMS floating bubble & thresholds
  uint8_t  tpmsMode     = 1;     // 0=off, 1=always show, 2=alert only
  uint16_t tpmsX        = 16;    // 0..800 px
  uint16_t tpmsY        = 24;    // 0..480 px
  uint8_t  tpmsUnit     = 0;     // 0=PSI, 1=Bar, 2=kPa
  uint8_t  tpmsTemp     = 0;     // 0=C, 1=F
  uint8_t  tpmsMinBar10 = 18;    // 12..25 (1.2..2.5 Bar)
  uint8_t  tpmsMaxBar10 = 32;    // 24..45 (2.4..4.5 Bar)
  uint8_t  tpmsMaxTempC = 70;    // 50..90 C
};

inline bool isValidOsdOpacity(uint8_t op) {
  return op == 100u || op == 85u || op == 70u || op == 50u;
}

inline bool isValidOsdToken(const char *tok) {
  if (!tok) return false;
  size_t len = 0;
  for (; tok[len] != '\0'; ++len) {
    const char c = tok[len];
    const bool ok = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
    if (!ok) return false;
  }
  return len == 32u;
}

inline bool loadOsdToken(const char *path, char out[33]) {
  if (!out) return false;
  out[0] = '\0';
  if (!path || !path[0]) return false;
  int fd = open(path, O_RDONLY | O_CLOEXEC);
  if (fd < 0) return false;
  char buf[64];
  ssize_t n = read(fd, buf, sizeof(buf) - 1u);
  close(fd);
  if (n <= 0) return false;
  buf[n] = '\0';
  while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' || buf[n - 1] == ' ' || buf[n - 1] == '\t')) {
    buf[--n] = '\0';
  }
  if (!isValidOsdToken(buf)) return false;
  memcpy(out, buf, 33u);
  return true;
}

inline bool parseUintStrict(const char *s, uint32_t maxVal, uint32_t &outVal) {
  if (!s || !s[0]) return false;
  uint64_t acc = 0;
  for (size_t i = 0; s[i] != '\0'; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    acc = acc * 10ull + static_cast<uint64_t>(s[i] - '0');
    if (acc > maxVal) return false;
  }
  outVal = static_cast<uint32_t>(acc);
  return true;
}

inline bool loadOsdPrefs(const char *path, OsdPrefs &out) {
  out = OsdPrefs{};
  if (!path || !path[0]) return false;
  int fd = open(path, O_RDONLY | O_CLOEXEC);
  if (fd < 0) return false;
  char buf[1536];
  ssize_t n = read(fd, buf, sizeof(buf) - 1u);
  close(fd);
  if (n <= 0) return false;
  buf[n] = '\0';

  bool anyParsed = false;
  char *line = buf;
  while (line && *line) {
    char *nl = strchr(line, '\n');
    if (nl) *nl = '\0';
    char *cr = strchr(line, '\r');
    if (cr) *cr = '\0';

    char *eq = strchr(line, '=');
    if (eq) {
      *eq = '\0';
      const char *k = line;
      const char *v = eq + 1;
      uint32_t val = 0;
      if (strcmp(k, "mode") == 0 && parseUintStrict(v, 5u, val)) {
        out.mode = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "x") == 0 && parseUintStrict(v, 800u, val)) {
        out.x = static_cast<uint16_t>(val); anyParsed = true;
      } else if (strcmp(k, "y") == 0 && parseUintStrict(v, 480u, val)) {
        out.y = static_cast<uint16_t>(val); anyParsed = true;
      } else if (strcmp(k, "opacity") == 0 && parseUintStrict(v, 100u, val) &&
                 isValidOsdOpacity(static_cast<uint8_t>(val))) {
        out.opacity = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "show_speed") == 0 && parseUintStrict(v, 1u, val)) {
        out.showSpeed = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "show_lanes") == 0 && parseUintStrict(v, 1u, val)) {
        out.showLanes = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "camera_alerts") == 0 && parseUintStrict(v, 1u, val)) {
        out.cameraAlerts = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "live_activity") == 0 && parseUintStrict(v, 1u, val)) {
        out.liveActivity = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "over_tol") == 0 && parseUintStrict(v, 20u, val)) {
        out.overTol = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "debug") == 0 && parseUintStrict(v, 1u, val)) {
        out.debug = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "rev") == 0 && parseUintStrict(v, 2147483647u, val)) {
        out.rev = val; anyParsed = true;
      } else if (strcmp(k, "tpms_mode") == 0 && parseUintStrict(v, 2u, val)) {
        out.tpmsMode = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "tpms_x") == 0 && parseUintStrict(v, 800u, val)) {
        out.tpmsX = static_cast<uint16_t>(val); anyParsed = true;
      } else if (strcmp(k, "tpms_y") == 0 && parseUintStrict(v, 480u, val)) {
        out.tpmsY = static_cast<uint16_t>(val); anyParsed = true;
      } else if (strcmp(k, "tpms_unit") == 0 && parseUintStrict(v, 2u, val)) {
        out.tpmsUnit = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "tpms_temp") == 0 && parseUintStrict(v, 1u, val)) {
        out.tpmsTemp = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "tpms_min") == 0 && parseUintStrict(v, 25u, val) && val >= 12u) {
        out.tpmsMinBar10 = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "tpms_max") == 0 && parseUintStrict(v, 45u, val) && val >= 24u) {
        out.tpmsMaxBar10 = static_cast<uint8_t>(val); anyParsed = true;
      } else if (strcmp(k, "tpms_tmax") == 0 && parseUintStrict(v, 90u, val) && val >= 50u) {
        out.tpmsMaxTempC = static_cast<uint8_t>(val); anyParsed = true;
      }
    }
    line = nl ? (nl + 1) : nullptr;
  }
  if (out.tpmsMinBar10 >= out.tpmsMaxBar10) {
    out.tpmsMinBar10 = 18u;
    out.tpmsMaxBar10 = 32u;
  }
  return anyParsed;
}

inline bool saveOsdPrefs(const char *path, const OsdPrefs &prefs) {
  if (!path || !path[0]) return false;
  char tmpPath[512];
  int tn = snprintf(tmpPath, sizeof(tmpPath), "%s.tmp", path);
  if (tn <= 0 || static_cast<size_t>(tn) >= sizeof(tmpPath)) return false;

  char body[576];
  int bn = snprintf(body, sizeof(body),
                    "mode=%u\n"
                    "x=%u\n"
                    "y=%u\n"
                    "opacity=%u\n"
                    "show_speed=%u\n"
                    "show_lanes=%u\n"
                    "camera_alerts=%u\n"
                    "live_activity=%u\n"
                    "over_tol=%u\n"
                    "debug=%u\n"
                    "rev=%u\n"
                    "tpms_mode=%u\n"
                    "tpms_x=%u\n"
                    "tpms_y=%u\n"
                    "tpms_unit=%u\n"
                    "tpms_temp=%u\n"
                    "tpms_min=%u\n"
                    "tpms_max=%u\n"
                    "tpms_tmax=%u\n",
                    static_cast<unsigned>(prefs.mode),
                    static_cast<unsigned>(prefs.x),
                    static_cast<unsigned>(prefs.y),
                    static_cast<unsigned>(prefs.opacity),
                    static_cast<unsigned>(prefs.showSpeed),
                    static_cast<unsigned>(prefs.showLanes),
                    static_cast<unsigned>(prefs.cameraAlerts),
                    static_cast<unsigned>(prefs.liveActivity),
                    static_cast<unsigned>(prefs.overTol),
                    static_cast<unsigned>(prefs.debug),
                    static_cast<unsigned>(prefs.rev),
                    static_cast<unsigned>(prefs.tpmsMode),
                    static_cast<unsigned>(prefs.tpmsX),
                    static_cast<unsigned>(prefs.tpmsY),
                    static_cast<unsigned>(prefs.tpmsUnit),
                    static_cast<unsigned>(prefs.tpmsTemp),
                    static_cast<unsigned>(prefs.tpmsMinBar10),
                    static_cast<unsigned>(prefs.tpmsMaxBar10),
                    static_cast<unsigned>(prefs.tpmsMaxTempC));
  if (bn <= 0 || static_cast<size_t>(bn) >= sizeof(body)) return false;

  int fd = open(tmpPath, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
  if (fd < 0) return false;
  size_t off = 0;
  while (off < static_cast<size_t>(bn)) {
    ssize_t wn = write(fd, body + off, static_cast<size_t>(bn) - off);
    if (wn <= 0) {
      close(fd);
      unlink(tmpPath);
      return false;
    }
    off += static_cast<size_t>(wn);
  }
  const int fsRc = fsync(fd);
  const int clRc = close(fd);
  if (fsRc != 0 || clRc != 0) {
    unlink(tmpPath);
    return false;
  }
  if (rename(tmpPath, path) != 0) {
    unlink(tmpPath);
    return false;
  }

  // Surgical directory fsync so sudden ignition-off keeps the renamed prefs file.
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
  return true;
}

// --- Self-contained RFC 3174 SHA-1 + Base64 for RFC 6455 handshake ----------

inline uint32_t sha1Rol(uint32_t v, unsigned bits) {
  return (v << bits) | (v >> (32u - bits));
}

inline void sha1Block(uint32_t h[5], const uint8_t block[64]) {
  uint32_t w[80];
  for (int i = 0; i < 16; ++i) {
    w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) |
           (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
           (static_cast<uint32_t>(block[i * 4 + 2]) << 8) |
           static_cast<uint32_t>(block[i * 4 + 3]);
  }
  for (int i = 16; i < 80; ++i) {
    w[i] = sha1Rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1u);
  }
  uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
  for (int i = 0; i < 80; ++i) {
    uint32_t f, k;
    if (i < 20) {
      f = (b & c) | ((~b) & d);
      k = 0x5A827999u;
    } else if (i < 40) {
      f = b ^ c ^ d;
      k = 0x6ED9EBA1u;
    } else if (i < 60) {
      f = (b & c) | (b & d) | (c & d);
      k = 0x8F1BBCDCu;
    } else {
      f = b ^ c ^ d;
      k = 0xCA62C1D6u;
    }
    uint32_t tmp = sha1Rol(a, 5u) + f + e + k + w[i];
    e = d;
    d = c;
    c = sha1Rol(b, 30u);
    b = a;
    a = tmp;
  }
  h[0] += a;
  h[1] += b;
  h[2] += c;
  h[3] += d;
  h[4] += e;
}

inline void sha1Compute(const uint8_t *data, size_t len, uint8_t out[20]) {
  uint32_t h[5] = {
      0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u
  };
  size_t off = 0;
  while (len - off >= 64u) {
    sha1Block(h, data + off);
    off += 64u;
  }
  uint8_t tail[128];
  memset(tail, 0, sizeof(tail));
  const size_t rem = len - off;
  if (rem > 0) memcpy(tail, data + off, rem);
  tail[rem] = 0x80u;
  const size_t totalBlocks = (rem + 9u <= 64u) ? 64u : 128u;
  const uint64_t bitLen = static_cast<uint64_t>(len) * 8ull;
  for (int i = 0; i < 8; ++i) {
    tail[totalBlocks - 1u - static_cast<size_t>(i)] =
        static_cast<uint8_t>((bitLen >> (i * 8)) & 0xFFu);
  }
  sha1Block(h, tail);
  if (totalBlocks == 128u) sha1Block(h, tail + 64);

  for (int i = 0; i < 5; ++i) {
    out[i * 4]     = static_cast<uint8_t>((h[i] >> 24) & 0xFFu);
    out[i * 4 + 1] = static_cast<uint8_t>((h[i] >> 16) & 0xFFu);
    out[i * 4 + 2] = static_cast<uint8_t>((h[i] >> 8) & 0xFFu);
    out[i * 4 + 3] = static_cast<uint8_t>(h[i] & 0xFFu);
  }
}

inline size_t base64Encode(const uint8_t *in, size_t len, char *out, size_t cap) {
  static const char kTbl[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const size_t need = ((len + 2u) / 3u) * 4u + 1u;
  if (!out || cap < need) return 0;
  size_t o = 0;
  for (size_t i = 0; i < len; i += 3u) {
    const uint32_t v = (static_cast<uint32_t>(in[i]) << 16) |
                       ((i + 1u < len ? static_cast<uint32_t>(in[i + 1u]) : 0u) << 8) |
                       (i + 2u < len ? static_cast<uint32_t>(in[i + 2u]) : 0u);
    out[o++] = kTbl[(v >> 18) & 0x3Fu];
    out[o++] = kTbl[(v >> 12) & 0x3Fu];
    out[o++] = (i + 1u < len) ? kTbl[(v >> 6) & 0x3Fu] : '=';
    out[o++] = (i + 2u < len) ? kTbl[v & 0x3Fu] : '=';
  }
  out[o] = '\0';
  return o;
}

inline bool computeWsAcceptKey(const char *clientKey, char out[32]) {
  static const char kGuid[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
  if (!clientKey || !out) return false;
  const size_t klen = strlen(clientKey);
  if (klen < 16u || klen > 64u) return false;
  char combined[128];
  const size_t glen = sizeof(kGuid) - 1u;
  if (klen + glen >= sizeof(combined)) return false;
  memcpy(combined, clientKey, klen);
  memcpy(combined + klen, kGuid, glen);
  uint8_t digest[20];
  sha1Compute(reinterpret_cast<const uint8_t *>(combined), klen + glen, digest);
  return base64Encode(digest, sizeof(digest), out, 32u) == 28u;
}

class OsdWsServer {
 public:
  static constexpr size_t   kMaxClients      = 4u;
  static constexpr size_t   kRxCap           = 2048u;
  static constexpr size_t   kTxCap           = 4096u;
  static constexpr uint64_t kHandshakeIdleMs = 2000ull;

  using PrefsChangedFn = void (*)(void *ctx, const OsdPrefs &prev, const OsdPrefs &next);
  using TpmsCmdFn      = void (*)(void *ctx, const char *cmd);

  OsdWsServer() {
    memset(token_, 0, sizeof(token_));
    memset(prefsPath_, 0, sizeof(prefsPath_));
  }

  ~OsdWsServer() { stop(); }

  OsdWsServer(const OsdWsServer &) = delete;
  OsdWsServer &operator=(const OsdWsServer &) = delete;

  void configure(const char *prefsPath,
                 const char *token,
                 const OsdPrefs &initialPrefs,
                 PrefsChangedFn onChanged = nullptr,
                 void *cbCtx = nullptr,
                 TpmsCmdFn onTpmsCmd = nullptr) {
    snprintf(prefsPath_, sizeof(prefsPath_), "%s", prefsPath ? prefsPath : "");
    if (isValidOsdToken(token)) {
      memcpy(token_, token, 33u);
    } else {
      token_[0] = '\0';
    }
    prefs_ = initialPrefs;
    onChanged_ = onChanged;
    cbCtx_ = cbCtx;
    onTpmsCmd_ = onTpmsCmd;
    ++prefsSeq_;
    if (prefsSeq_ == 0u) prefsSeq_ = 1u;
  }

  const OsdPrefs &prefs() const { return prefs_; }
  uint16_t boundPort() const { return boundPort_; }
  bool isRunning() const { return listenFd_ >= 0; }

  void updatePrefsExternal(const OsdPrefs &next) {
    prefs_ = next;
    ++prefsSeq_;
    if (prefsSeq_ == 0u) prefsSeq_ = 1u;
    if (prefsPath_[0] != '\0') {
      (void)saveOsdPrefs(prefsPath_, prefs_);
    }
  }

  bool start(const char *bindIp = "127.0.0.1", uint16_t port = 8986) {
    stop();
    if (token_[0] == '\0') return false;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;

    int one = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    setNonBlockCloexec(fd);

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (inet_pton(AF_INET, bindIp ? bindIp : "127.0.0.1", &addr.sin_addr) != 1) {
      close(fd);
      return false;
    }

    if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
      close(fd);
      return false;
    }
    if (listen(fd, 8) != 0) {
      close(fd);
      return false;
    }

    struct sockaddr_in bound;
    socklen_t blen = sizeof(bound);
    if (getsockname(fd, reinterpret_cast<struct sockaddr *>(&bound), &blen) == 0) {
      boundPort_ = ntohs(bound.sin_port);
    } else {
      boundPort_ = port;
    }
    listenFd_ = fd;
    return true;
  }

  void stop() {
    for (size_t i = 0; i < kMaxClients; ++i) {
      closeClient(i);
    }
    if (listenFd_ >= 0) {
      close(listenFd_);
      listenFd_ = -1;
    }
    boundPort_ = 0;
  }

  uint32_t combinedSeq(uint32_t snapSeq) const {
    uint32_t s = (snapSeq * 2654435761u) ^ (prefsSeq_ * 40503u);
    return (s == 0u) ? 1u : s;
  }

  size_t fillPollFds(struct pollfd *out, size_t cap) const {
    if (!out || listenFd_ < 0) return 0;
    size_t n = 0;
    if (n < cap) {
      out[n].fd = listenFd_;
      out[n].events = POLLIN;
      out[n].revents = 0;
      ++n;
    }
    for (size_t i = 0; i < kMaxClients && n < cap; ++i) {
      if (clients_[i].fd >= 0) {
        out[n].fd = clients_[i].fd;
        out[n].events = POLLIN | ((clients_[i].txOff < clients_[i].txLen) ? POLLOUT : 0);
        out[n].revents = 0;
        ++n;
      }
    }
    return n;
  }

  void processPollIo(const struct pollfd *pfds,
                     size_t count,
                     uint64_t nowMs) {
    if (listenFd_ < 0) return;

    // 1. Service existing clients (read / handshake timeout).
    for (size_t i = 0; i < kMaxClients; ++i) {
      if (clients_[i].fd < 0) continue;
      bool matched = false;
      short revents = 0;
      for (size_t p = 0; p < count; ++p) {
        if (pfds[p].fd == clients_[i].fd) {
          matched = true;
          revents = pfds[p].revents;
          break;
        }
      }
      if (matched && (revents & (POLLERR | POLLHUP | POLLNVAL)) && !(revents & POLLIN)) {
        closeClient(i);
        continue;
      }
      if (matched && (revents & POLLIN)) {
        handleClientRead(i, nowMs);
      }
      if (clients_[i].fd >= 0 && (!clients_[i].wsOpen || clients_[i].closeAfterTx) &&
          elapsed(nowMs, clients_[i].lastActiveMs) >= kHandshakeIdleMs) {
        closeClient(i);
        continue;
      }
    }

    // 2. Accept pending incoming connections.
    for (size_t p = 0; p < count; ++p) {
      if (pfds[p].fd == listenFd_ && (pfds[p].revents & POLLIN)) {
        acceptPending(nowMs);
        break;
      }
    }
  }

  void pushAndFlush(const OsdSnapshot &snap, uint32_t snapSeq) {
    if (listenFd_ < 0) return;

    // 3. Push latest state to any upgraded client whose lastSentSeq differs.
    const uint32_t cseq = combinedSeq(snapSeq);
    char json[2048];
    bool jsonBuilt = false;
    size_t jsonLen = 0;
    for (size_t i = 0; i < kMaxClients; ++i) {
      Client &c = clients_[i];
      if (c.fd < 0 || !c.wsOpen || c.closeAfterTx) continue;
      if (c.lastSentSeq == cseq) continue;
      if (!jsonBuilt) {
        jsonLen = buildStateJson(json, sizeof(json), snap, cseq);
        jsonBuilt = true;
      }
      if (enqueueWsFrame(i, 0x1u, reinterpret_cast<const uint8_t *>(json), jsonLen)) {
        c.lastSentSeq = cseq;
      }
    }

    // 4. Flush pending TX buffers.
    for (size_t i = 0; i < kMaxClients; ++i) {
      if (clients_[i].fd >= 0 && clients_[i].txOff < clients_[i].txLen) {
        flushClientTx(i);
      }
    }
  }

  void handlePollEvents(const struct pollfd *pfds,
                        size_t count,
                        const OsdSnapshot &snap,
                        uint32_t snapSeq,
                        uint64_t nowMs) {
    processPollIo(pfds, count, nowMs);
    pushAndFlush(snap, snapSeq);
  }

 private:
  struct Client {
    int      fd           = -1;
    bool     wsOpen       = false;
    bool     closeAfterTx = false;
    uint32_t lastSentSeq  = 0;
    uint64_t lastActiveMs = 0;
    size_t   rxLen        = 0;
    uint8_t  rx[kRxCap];
    size_t   txLen        = 0;
    size_t   txOff        = 0;
    uint8_t  tx[kTxCap];
  };

  static inline uint64_t elapsed(uint64_t now, uint64_t ts) {
    return (now >= ts) ? (now - ts) : 0ull;
  }

  static void setNonBlockCloexec(int fd) {
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int fdfl = fcntl(fd, F_GETFD, 0);
    if (fdfl >= 0) (void)fcntl(fd, F_SETFD, fdfl | FD_CLOEXEC);
  }

  void closeClient(size_t i) {
    if (clients_[i].fd >= 0) {
      close(clients_[i].fd);
      clients_[i].fd = -1;
    }
    clients_[i].wsOpen = false;
    clients_[i].closeAfterTx = false;
    clients_[i].lastSentSeq = 0;
    clients_[i].rxLen = 0;
    clients_[i].txLen = 0;
    clients_[i].txOff = 0;
  }

  void acceptPending(uint64_t nowMs) {
    for (;;) {
      struct sockaddr_in peer;
      socklen_t plen = sizeof(peer);
      int cfd = accept(listenFd_, reinterpret_cast<struct sockaddr *>(&peer), &plen);
      if (cfd < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return;
        return;
      }
      setNonBlockCloexec(cfd);
      int one = 1;
      (void)setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

      int slot = -1;
      for (size_t i = 0; i < kMaxClients; ++i) {
        if (clients_[i].fd < 0) {
          slot = static_cast<int>(i);
          break;
        }
      }
      if (slot < 0) {
        close(cfd);
        continue;
      }
      Client &c = clients_[slot];
      c.fd = cfd;
      c.wsOpen = false;
      c.closeAfterTx = false;
      c.lastSentSeq = 0;
      c.lastActiveMs = nowMs;
      c.rxLen = 0;
      c.txLen = 0;
      c.txOff = 0;
    }
  }

  bool enqueueRaw(size_t i, const uint8_t *data, size_t len) {
    Client &c = clients_[i];
    if (c.txOff == c.txLen) {
      c.txOff = 0;
      c.txLen = 0;
    } else if (c.txLen + len > kTxCap && c.txOff > 0) {
      const size_t rem = c.txLen - c.txOff;
      memmove(c.tx, c.tx + c.txOff, rem);
      c.txOff = 0;
      c.txLen = rem;
    }
    if (c.txLen + len > kTxCap) return false;
    if (len > 0) memcpy(c.tx + c.txLen, data, len);
    c.txLen += len;
    return true;
  }

  bool enqueueWsFrame(size_t i, uint8_t opcode, const uint8_t *payload, size_t len) {
    uint8_t hdr[4];
    size_t hlen = 0;
    hdr[0] = static_cast<uint8_t>(0x80u | (opcode & 0x0Fu));
    if (len <= 125u) {
      hdr[1] = static_cast<uint8_t>(len);
      hlen = 2u;
    } else if (len <= 0xFFFFu) {
      hdr[1] = 126u;
      hdr[2] = static_cast<uint8_t>((len >> 8) & 0xFFu);
      hdr[3] = static_cast<uint8_t>(len & 0xFFu);
      hlen = 4u;
    } else {
      return false;
    }
    Client &c = clients_[i];
    if (c.txOff == c.txLen) {
      c.txOff = 0;
      c.txLen = 0;
    } else if (c.txLen + hlen + len > kTxCap && c.txOff > 0) {
      const size_t rem = c.txLen - c.txOff;
      memmove(c.tx, c.tx + c.txOff, rem);
      c.txOff = 0;
      c.txLen = rem;
    }
    if (c.txLen + hlen + len > kTxCap) return false;
    memcpy(c.tx + c.txLen, hdr, hlen);
    if (payload && len > 0) memcpy(c.tx + c.txLen + hlen, payload, len);
    c.txLen += hlen + len;
    return true;
  }

  void enqueueHttpError(size_t i, const char *status) {
    char resp[160];
    int n = snprintf(resp, sizeof(resp),
                     "HTTP/1.1 %s\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
                     status);
    if (n > 0) {
      (void)enqueueRaw(i, reinterpret_cast<const uint8_t *>(resp), static_cast<size_t>(n));
    }
    clients_[i].closeAfterTx = true;
  }

  void flushClientTx(size_t i) {
    Client &c = clients_[i];
    while (c.txOff < c.txLen) {
#ifdef MSG_NOSIGNAL
      const int flags = MSG_NOSIGNAL;
#else
      const int flags = 0;
#endif
      ssize_t w = send(c.fd, c.tx + c.txOff, c.txLen - c.txOff, flags);
      if (w < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return;
        closeClient(i);
        return;
      }
      if (w == 0) {
        closeClient(i);
        return;
      }
      c.txOff += static_cast<size_t>(w);
    }
    c.txOff = 0;
    c.txLen = 0;
    if (c.closeAfterTx) {
      closeClient(i);
    }
  }

  static size_t appendJsonEscaped(char *out, size_t cap, size_t pos, const char *s) {
    if (pos + 2u >= cap) return pos;
    out[pos++] = '"';
    if (s) {
      for (size_t i = 0; s[i] != '\0' && pos + 3u < cap; ++i) {
        unsigned char c = static_cast<unsigned char>(s[i]);
        if (c == '"' || c == '\\') {
          if (pos + 4u >= cap) break;
          out[pos++] = '\\';
          out[pos++] = static_cast<char>(c);
        } else if (c >= 0x20u && c != 0x7Fu) {
          out[pos++] = static_cast<char>(c);
        }
      }
    }
    out[pos++] = '"';
    out[pos] = '\0';
    return pos;
  }

  size_t buildStateJson(char *out, size_t cap, const OsdSnapshot &snap, uint32_t cseq) const {
    char lanesBuf[64];
    size_t lpos = 0;
    lanesBuf[lpos++] = '[';
    const uint8_t ln = (snap.laneCount > 8u) ? 8u : snap.laneCount;
    for (uint8_t k = 0; k < ln && lpos + 6u < sizeof(lanesBuf); ++k) {
      if (k > 0) lanesBuf[lpos++] = ',';
      int w = snprintf(lanesBuf + lpos, sizeof(lanesBuf) - lpos, "%u",
                       static_cast<unsigned>(snap.lanes[k]));
      if (w > 0) lpos += static_cast<size_t>(w);
    }
    lanesBuf[lpos++] = ']';
    lanesBuf[lpos] = '\0';

    char nameEsc[80];
    nameEsc[0] = '\0';
    appendJsonEscaped(nameEsc, sizeof(nameEsc), 0u, snap.tpms.devName);
    char macEsc[40];
    macEsc[0] = '\0';
    appendJsonEscaped(macEsc, sizeof(macEsc), 0u, snap.tpms.devMac);

    char scanBuf[512];
    size_t spos = 0;
    scanBuf[spos++] = '[';
    const uint8_t sc = (snap.tpms.scanCount > TpmsSnapshot::kMaxScanItems)
                           ? static_cast<uint8_t>(TpmsSnapshot::kMaxScanItems)
                           : snap.tpms.scanCount;
    for (uint8_t k = 0; k < sc && spos + 96u < sizeof(scanBuf); ++k) {
      if (k > 0) scanBuf[spos++] = ',';
      const TpmsScanItem &it = snap.tpms.scanList[k];
      scanBuf[spos++] = '[';
      spos = appendJsonEscaped(scanBuf, sizeof(scanBuf), spos, it.mac);
      int w = snprintf(scanBuf + spos, sizeof(scanBuf) - spos, ",%u,%d,",
                       static_cast<unsigned>(it.addrType), static_cast<int>(it.rssi));
      if (w > 0) spos += static_cast<size_t>(w);
      spos = appendJsonEscaped(scanBuf, sizeof(scanBuf), spos, it.name);
      if (spos + 2u < sizeof(scanBuf)) scanBuf[spos++] = ']';
    }
    scanBuf[spos++] = ']';
    scanBuf[spos] = '\0';

    int n = snprintf(out, cap,
                     "{"
                     "\"seq\":%u,"
                     "\"c\":%u,"
                     "\"lim\":%u,"
                     "\"spd\":%d,"
                     "\"ov\":%u,"
                     "\"st1\":%u,"
                     "\"st2\":%u,"
                     "\"nlim\":%u,"
                     "\"nd\":%u,"
                     "\"u1\":%u,"
                     "\"u1d\":%u,"
                     "\"u2\":%u,"
                     "\"u2d\":%u,"
                     "\"nav\":%u,"
                     "\"ni\":%u,"
                     "\"ndi\":%u,"
                     "\"ln\":%s,"
                     "\"p\":{\"m\":%u,\"x\":%u,\"y\":%u,\"op\":%u,\"sp\":%u,\"ln\":%u,"
                     "\"cam\":%u,\"la\":%u,\"tol\":%u,\"dbg\":%u,\"rev\":%u},"
                     "\"tp\":{\"tm\":%u,\"tx\":%u,\"ty\":%u,\"tu\":%u,\"tt\":%u,"
                     "\"tmin\":%u,\"tmax\":%u,\"ttmax\":%u},"
                     "\"t\":{\"e\":%u,\"c\":%u,\"sc\":%u,\"nm\":%s,\"mac\":%s,\"sw\":%u,"
                     "\"w\":[[%d,%d,%u,%u],[%d,%d,%u,%u],[%d,%d,%u,%u],[%d,%d,%u,%u]],"
                     "\"sd\":%s}"
                     "}",
                     cseq,
                     snap.vietmapConnected ? 1u : 0u,
                     static_cast<unsigned>(snap.postedSpeedLimit),
                     static_cast<int>(snap.displaySpeedKmh),
                     snap.overspeed ? 1u : 0u,
                     static_cast<unsigned>(snap.stickySign1),
                     static_cast<unsigned>(snap.stickySign2),
                     static_cast<unsigned>(snap.upcomingSpeedLimit),
                     static_cast<unsigned>(snap.upcomingSpeedDistM),
                     static_cast<unsigned>(snap.upcomingSign1),
                     static_cast<unsigned>(snap.upcomingSign1DistM),
                     static_cast<unsigned>(snap.upcomingSign2),
                     static_cast<unsigned>(snap.upcomingSign2DistM),
                     snap.navActive ? 1u : 0u,
                     static_cast<unsigned>(snap.navIcon),
                     static_cast<unsigned>(snap.navDistM),
                     lanesBuf,
                     static_cast<unsigned>(prefs_.mode),
                     static_cast<unsigned>(prefs_.x),
                     static_cast<unsigned>(prefs_.y),
                     static_cast<unsigned>(prefs_.opacity),
                     static_cast<unsigned>(prefs_.showSpeed),
                     static_cast<unsigned>(prefs_.showLanes),
                     static_cast<unsigned>(prefs_.cameraAlerts),
                     static_cast<unsigned>(prefs_.liveActivity),
                     static_cast<unsigned>(prefs_.overTol),
                     static_cast<unsigned>(prefs_.debug),
                     static_cast<unsigned>(prefs_.rev),
                     static_cast<unsigned>(prefs_.tpmsMode),
                     static_cast<unsigned>(prefs_.tpmsX),
                     static_cast<unsigned>(prefs_.tpmsY),
                     static_cast<unsigned>(prefs_.tpmsUnit),
                     static_cast<unsigned>(prefs_.tpmsTemp),
                     static_cast<unsigned>(prefs_.tpmsMinBar10),
                     static_cast<unsigned>(prefs_.tpmsMaxBar10),
                     static_cast<unsigned>(prefs_.tpmsMaxTempC),
                     snap.tpms.esp32Connected ? 1u : 0u,
                     snap.tpms.tpmsConnected ? 1u : 0u,
                     snap.tpms.scanning ? 1u : 0u,
                     nameEsc,
                     macEsc,
                     snap.tpms.swapSeq,
                     static_cast<int>(snap.tpms.wheels[0].bar100), static_cast<int>(snap.tpms.wheels[0].tempC),
                     static_cast<unsigned>(snap.tpms.wheels[0].alarm), static_cast<unsigned>(snap.tpms.wheels[0].ageS),
                     static_cast<int>(snap.tpms.wheels[1].bar100), static_cast<int>(snap.tpms.wheels[1].tempC),
                     static_cast<unsigned>(snap.tpms.wheels[1].alarm), static_cast<unsigned>(snap.tpms.wheels[1].ageS),
                     static_cast<int>(snap.tpms.wheels[2].bar100), static_cast<int>(snap.tpms.wheels[2].tempC),
                     static_cast<unsigned>(snap.tpms.wheels[2].alarm), static_cast<unsigned>(snap.tpms.wheels[2].ageS),
                     static_cast<int>(snap.tpms.wheels[3].bar100), static_cast<int>(snap.tpms.wheels[3].tempC),
                     static_cast<unsigned>(snap.tpms.wheels[3].alarm), static_cast<unsigned>(snap.tpms.wheels[3].ageS),
                     scanBuf);
    if (n <= 0) return 0;
    return (static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : (cap - 1u);
  }

  void handleSaveText(const char *text) {
    if (strncmp(text, "tcmd/", 5) == 0) {
      if (onTpmsCmd_) {
        char cmd[128];
        size_t o = 0;
        for (const char *s = text + 5; *s && o + 1u < sizeof(cmd); ++s) {
          unsigned char c = static_cast<unsigned char>(*s);
          if (c < 0x20u || c == 0x7Fu || c == '|') continue;
          cmd[o++] = static_cast<char>(c);
        }
        cmd[o] = '\0';
        if (o > 0u) onTpmsCmd_(cbCtx_, cmd);
      }
      return;
    }

    if (strncmp(text, "tsave/", 6) == 0) {
      char copy[256];
      snprintf(copy, sizeof(copy), "%s", text + 6);
      const char *parts[9];
      size_t nparts = 0;
      char *cur = copy;
      while (cur && nparts < 9u) {
        parts[nparts++] = cur;
        char *next = strchr(cur, '/');
        if (!next) break;
        *next = '\0';
        cur = next + 1;
        if (nparts == 9u) return;
      }
      if (nparts != 9u) return;
      uint32_t vTm = 0, vTx = 0, vTy = 0, vTu = 0, vTt = 0;
      uint32_t vTmin = 0, vTmax = 0, vTtmax = 0, vRev = 0;
      if (!parseUintStrict(parts[0], 2u, vTm) ||
          !parseUintStrict(parts[1], 800u, vTx) ||
          !parseUintStrict(parts[2], 480u, vTy) ||
          !parseUintStrict(parts[3], 2u, vTu) ||
          !parseUintStrict(parts[4], 1u, vTt) ||
          !parseUintStrict(parts[5], 25u, vTmin) || vTmin < 12u ||
          !parseUintStrict(parts[6], 45u, vTmax) || vTmax < 24u ||
          vTmin >= vTmax ||
          !parseUintStrict(parts[7], 90u, vTtmax) || vTtmax < 50u ||
          !parseUintStrict(parts[8], 2147483647u, vRev)) {
        return;
      }
      const OsdPrefs prev = prefs_;
      prefs_.tpmsMode = static_cast<uint8_t>(vTm);
      prefs_.tpmsX = static_cast<uint16_t>(vTx);
      prefs_.tpmsY = static_cast<uint16_t>(vTy);
      prefs_.tpmsUnit = static_cast<uint8_t>(vTu);
      prefs_.tpmsTemp = static_cast<uint8_t>(vTt);
      prefs_.tpmsMinBar10 = static_cast<uint8_t>(vTmin);
      prefs_.tpmsMaxBar10 = static_cast<uint8_t>(vTmax);
      prefs_.tpmsMaxTempC = static_cast<uint8_t>(vTtmax);
      prefs_.rev = vRev;
      if (prefsPath_[0] != '\0' && !saveOsdPrefs(prefsPath_, prefs_)) {
        prefs_ = prev;
        return;
      }
      ++prefsSeq_;
      if (prefsSeq_ == 0u) prefsSeq_ = 1u;
      if (onChanged_) {
        onChanged_(cbCtx_, prev, prefs_);
      }
      return;
    }

    if (strncmp(text, "save/", 5) != 0) return;
    char copy[256];
    snprintf(copy, sizeof(copy), "%s", text + 5);
    const char *parts[11];
    size_t nparts = 0;
    char *cur = copy;
    while (cur && nparts < 11u) {
      parts[nparts++] = cur;
      char *next = strchr(cur, '/');
      if (!next) break;
      *next = '\0';
      cur = next + 1;
      if (nparts == 11u) return;  // extra trailing segments rejected
    }
    if (nparts != 10u && nparts != 11u) return;

    uint32_t vMode = 0, vX = 0, vY = 0, vOp = 0, vSp = 0;
    uint32_t vCam = 0, vLa = 0, vTol = 0, vDbg = 0, vRev = 0;
    uint32_t vLn = prefs_.showLanes;
    if (!parseUintStrict(parts[0], 5u, vMode) ||
        !parseUintStrict(parts[1], 800u, vX) ||
        !parseUintStrict(parts[2], 480u, vY) ||
        !parseUintStrict(parts[3], 100u, vOp) ||
        !isValidOsdOpacity(static_cast<uint8_t>(vOp)) ||
        !parseUintStrict(parts[4], 1u, vSp) ||
        !parseUintStrict(parts[5], 1u, vCam) ||
        !parseUintStrict(parts[6], 1u, vLa) ||
        !parseUintStrict(parts[7], 20u, vTol) ||
        !parseUintStrict(parts[8], 1u, vDbg) ||
        !parseUintStrict(parts[9], 2147483647u, vRev) ||
        (nparts == 11u && !parseUintStrict(parts[10], 1u, vLn))) {
      return;
    }

    const OsdPrefs prev = prefs_;
    prefs_.mode = static_cast<uint8_t>(vMode);
    prefs_.x = static_cast<uint16_t>(vX);
    prefs_.y = static_cast<uint16_t>(vY);
    prefs_.opacity = static_cast<uint8_t>(vOp);
    prefs_.showSpeed = static_cast<uint8_t>(vSp);
    if (nparts == 11u) prefs_.showLanes = static_cast<uint8_t>(vLn);
    prefs_.cameraAlerts = static_cast<uint8_t>(vCam);
    prefs_.liveActivity = static_cast<uint8_t>(vLa);
    prefs_.overTol = static_cast<uint8_t>(vTol);
    prefs_.debug = static_cast<uint8_t>(vDbg);
    prefs_.rev = vRev;

    if (prefsPath_[0] != '\0' && !saveOsdPrefs(prefsPath_, prefs_)) {
      prefs_ = prev;
      return;
    }
    ++prefsSeq_;
    if (prefsSeq_ == 0u) prefsSeq_ = 1u;
    if (onChanged_) {
      onChanged_(cbCtx_, prev, prefs_);
    }
  }

  static bool containsAsciiCaseInsensitive(const char *haystack, const char *needle) {
    if (!haystack || !needle || !needle[0]) return false;
    const size_t nlen = strlen(needle);
    for (size_t i = 0; haystack[i] != '\0'; ++i) {
      size_t k = 0;
      while (k < nlen && haystack[i + k] != '\0') {
        unsigned char a = static_cast<unsigned char>(haystack[i + k]);
        unsigned char b = static_cast<unsigned char>(needle[k]);
        if (a >= 'A' && a <= 'Z') a = static_cast<unsigned char>(a + ('a' - 'A'));
        if (b >= 'A' && b <= 'Z') b = static_cast<unsigned char>(b + ('a' - 'A'));
        if (a != b) break;
        ++k;
      }
      if (k == nlen) return true;
    }
    return false;
  }

  void processHandshake(size_t i) {
    Client &c = clients_[i];
    char *hdrEnd = strstr(reinterpret_cast<char *>(c.rx), "\r\n\r\n");
    if (!hdrEnd) return;
    const size_t consumed = static_cast<size_t>(hdrEnd - reinterpret_cast<char *>(c.rx)) + 4u;
    *hdrEnd = '\0';

    char *line = reinterpret_cast<char *>(c.rx);
    char *firstEnd = strstr(line, "\r\n");
    if (!firstEnd) {
      enqueueHttpError(i, "400 Bad Request");
      return;
    }
    *firstEnd = '\0';

    // Expect: GET /ws/<32-hex-token> HTTP/1.1
    if (strncmp(line, "GET /ws/", 8) != 0) {
      enqueueHttpError(i, "404 Not Found");
      return;
    }
    char *tok = line + 8;
    char *sp = strchr(tok, ' ');
    if (!sp || static_cast<size_t>(sp - tok) != 32u || memcmp(tok, token_, 32u) != 0) {
      enqueueHttpError(i, "404 Not Found");
      return;
    }

    // Parse Upgrade and Sec-WebSocket-Key headers case-insensitively.
    bool hasUpgradeWs = false;
    char clientKey[96];
    clientKey[0] = '\0';
    char *p = firstEnd + 2;
    while (p && *p) {
      char *nl = strstr(p, "\r\n");
      if (nl) *nl = '\0';
      if (strncasecmp(p, "Upgrade:", 8) == 0) {
        if (containsAsciiCaseInsensitive(p + 8, "websocket")) {
          hasUpgradeWs = true;
        }
      } else if (strncasecmp(p, "Sec-WebSocket-Key:", 18) == 0) {
        const char *val = p + 18;
        while (*val == ' ' || *val == '\t') ++val;
        snprintf(clientKey, sizeof(clientKey), "%s", val);
        size_t vl = strlen(clientKey);
        while (vl > 0 && (clientKey[vl - 1] == ' ' || clientKey[vl - 1] == '\t')) {
          clientKey[--vl] = '\0';
        }
      }
      p = nl ? (nl + 2) : nullptr;
    }

    char acceptKey[32];
    if (!hasUpgradeWs || !computeWsAcceptKey(clientKey, acceptKey)) {
      enqueueHttpError(i, "400 Bad Request");
      return;
    }

    char resp[256];
    int rn = snprintf(resp, sizeof(resp),
                      "HTTP/1.1 101 Switching Protocols\r\n"
                      "Upgrade: websocket\r\n"
                      "Connection: Upgrade\r\n"
                      "Sec-WebSocket-Accept: %s\r\n\r\n",
                      acceptKey);
    if (rn <= 0 || !enqueueRaw(i, reinterpret_cast<const uint8_t *>(resp), static_cast<size_t>(rn))) {
      closeClient(i);
      return;
    }

    // Shift any pipelined WS bytes after handshake header.
    const size_t rem = (c.rxLen > consumed) ? (c.rxLen - consumed) : 0u;
    if (rem > 0) memmove(c.rx, c.rx + consumed, rem);
    c.rxLen = rem;
    c.wsOpen = true;
    c.lastSentSeq = 0;  // Triggers immediate initial JSON push in handlePollEvents()
  }

  void processWsFrames(size_t i) {
    Client &c = clients_[i];
    while (c.fd >= 0 && c.wsOpen && !c.closeAfterTx) {
      if (c.rxLen < 2u) return;
      const uint8_t b0 = c.rx[0];
      const uint8_t b1 = c.rx[1];
      const uint8_t opcode = b0 & 0x0Fu;
      const bool masked = (b1 & 0x80u) != 0;
      uint64_t plen = b1 & 0x7Fu;
      size_t off = 2u;

      if ((b0 & 0x80u) == 0u || (b0 & 0x70u) != 0u) {
        // RFC 6455: require unfragmented frames (FIN=1) and zero RSV bits.
        (void)enqueueWsFrame(i, 0x8u, nullptr, 0u);
        c.closeAfterTx = true;
        return;
      }

      if (!masked) {
        // RFC 6455 requires all client -> server frames to be masked.
        (void)enqueueWsFrame(i, 0x8u, nullptr, 0u);
        c.closeAfterTx = true;
        return;
      }

      if (plen == 126u) {
        if (c.rxLen < off + 2u) return;
        plen = (static_cast<uint64_t>(c.rx[off]) << 8) | static_cast<uint64_t>(c.rx[off + 1u]);
        off += 2u;
      } else if (plen == 127u) {
        // Reject oversized frames (> kRxCap).
        (void)enqueueWsFrame(i, 0x8u, nullptr, 0u);
        c.closeAfterTx = true;
        return;
      }
      if (opcode >= 0x8u && plen > 125u) {
        // RFC 6455 §5.5: control frames must have payload <= 125 bytes.
        (void)enqueueWsFrame(i, 0x8u, nullptr, 0u);
        c.closeAfterTx = true;
        return;
      }
      if (plen > kRxCap - 16u) {
        (void)enqueueWsFrame(i, 0x8u, nullptr, 0u);
        c.closeAfterTx = true;
        return;
      }
      const size_t frameTotal = off + 4u + static_cast<size_t>(plen);
      if (c.rxLen < frameTotal) return;

      const uint8_t *mask = c.rx + off;
      uint8_t *payload = c.rx + off + 4u;
      const size_t payLen = static_cast<size_t>(plen);
      for (size_t k = 0; k < payLen; ++k) {
        payload[k] ^= mask[k & 3u];
      }

      if (opcode == 0x8u) {
        // Close frame: echo Close and drop after flush.
        (void)enqueueWsFrame(i, 0x8u, payload, payLen >= 2u ? 2u : 0u);
        c.closeAfterTx = true;
      } else if (opcode == 0x9u) {
        // Ping frame: reply Pong with identical payload.
        (void)enqueueWsFrame(i, 0xAu, payload, payLen);
      } else if (opcode == 0x1u) {
        // Text frame: save preferences command.
        char text[kRxCap];
        memcpy(text, payload, payLen);
        text[payLen] = '\0';
        handleSaveText(text);
      }
      // Consume frame.
      const size_t rem = c.rxLen - frameTotal;
      if (rem > 0) memmove(c.rx, c.rx + frameTotal, rem);
      c.rxLen = rem;
    }
  }

  void handleClientRead(size_t i, uint64_t nowMs) {
    Client &c = clients_[i];
    c.lastActiveMs = nowMs;
    if (c.rxLen + 1u >= kRxCap) {
      closeClient(i);
      return;
    }
    ssize_t r = recv(c.fd, c.rx + c.rxLen, kRxCap - 1u - c.rxLen, 0);
    if (r < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) return;
      closeClient(i);
      return;
    }
    if (r == 0) {
      closeClient(i);
      return;
    }
    c.rxLen += static_cast<size_t>(r);
    c.rx[c.rxLen] = '\0';

    if (!c.wsOpen) {
      processHandshake(i);
    }
    if (c.fd >= 0 && c.wsOpen && !c.closeAfterTx && c.rxLen > 0) {
      processWsFrames(i);
    }
  }

  int            listenFd_  = -1;
  uint16_t       boundPort_ = 0;
  char           token_[33];
  char           prefsPath_[512];
  OsdPrefs       prefs_{};
  uint32_t       prefsSeq_  = 1u;
  PrefsChangedFn onChanged_ = nullptr;
  void          *cbCtx_     = nullptr;
  TpmsCmdFn      onTpmsCmd_ = nullptr;
  Client         clients_[kMaxClients];
};

}  // namespace vmhud_ble
