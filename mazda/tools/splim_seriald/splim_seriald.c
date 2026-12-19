// SPDX-License-Identifier: AGPL-3.0-or-later
//
// splim_seriald — USB serial → /tmp/splim & /tmp/vmnav for Mazda Connect (CMU150).
// Copyright (C) 2026 KID MIXER-MODER.
//
// Part of an AGPL-3.0 work — see NOTICE.md for full attribution.
//
// Reads line-oriented "SPLIM <km/h>", "OVER <0|1>",
// "NEXTSPLIM <id> <km/h> <dist_m>", "NAV <icon> <dist_m> [road]", and "NAV OFF"
// from an ESP32 USB CDC port (ttyACM*/ttyUSB*) and atomically writes
// "/tmp/splim", "/tmp/splim_over", "/tmp/vmnextsplim", and "/tmp/vmnav"
// on RAM tmpfs (zero eMMC flash wear) for libpatch-blmjcicarplay.
//
// EXCLUSIVITY: a lock file under /tmp keeps a second instance from opening the
// same writer path. Prefer a single writer of splim (do not run OCR / a competing
// UDP writer at the same time).

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <dirent.h>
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
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysinfo.h>
#include <sys/un.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/syscall.h>
#endif

#include "common/vmhud_ipc.h"

#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif

// Stored in /tmp (tmpfs RAM) instead of /data_persist (eMMC flash) so the
// periodic timestamp refresh incurs ZERO flash wear and auto-cleans on boot.
#define SPLIM_PATH       "/tmp/splim"
#define SPLIM_TMP        "/tmp/splim.tmp"
#define SPLIM_OVER_PATH  "/tmp/splim_over"
#define SPLIM_OVER_TMP   "/tmp/splim_over.tmp"
#define VMNAV_PATH       "/tmp/vmnav"
#define VMNAV_TMP        "/tmp/vmnav.tmp"
#define VMLANE_PATH      "/tmp/vmlane"
#define VMLANE_TMP       "/tmp/vmlane.tmp"
#define VMNEXTSPLIM_PATH "/tmp/vmnextsplim"
#define VMNEXTSPLIM_TMP  "/tmp/vmnextsplim.tmp"
#define DEBUG_FLAG_PATH  "/tmp/vmhud_debug"
#define DEBUG_FLAG_TMP   "/tmp/vmhud_debug.tmp"
#define BRIDGE_LOG_PATH  "/tmp/carplay_bridge.log"
#define SERIAL_LOG_PATH  "/tmp/splim_seriald.log"
#define SERIAL_LOG_MAX   (64u * 1024u)
#define LOG_CHUNK_RAW    144u
#define LOG_ACK_TIMEOUT  5
#define LOCK_PATH      "/tmp/splim_seriald.lock"
// Abstract AF_UNIX SOCK_DGRAM endpoint listened to by blmjcicarplay (hud_send.cpp)
// for <1 ms event-driven wakeup whenever SPLIM/OVER/NEXTSPLIM/NAV or debug changes.
#define HUD_WAKE_SOCK_NAME "vmhud_hud"
#define DEFAULT_BAUD   B115200
#define SPLIM_LINE_MAX 384   // fits "NAV <icon> <dist_m> <utf8_road>" cleanly
#define VMNAV_ROAD_MAX 255
#define LOG_TAG        "[SPLIM-SERIAL] "
// The HUD treats splim as stale after 8 s (vmnav after 6 s) and the ESP32 re-sends
// every 1.5–2 s, so an unchanged value only needs a fresh timestamp this often.
#define REFRESH_SEC     3
#define NAV_REFRESH_SEC 2

static volatile sig_atomic_t g_stop = 0;
static int g_lock_fd = -1;
static int g_wake_fd = -1;
static int g_debug_enabled = 0;
static int g_serial_log_fd = -1;
static VmhudIpcPacket g_ipc;
static int g_ipc_dirty = 0;
static int g_tmp_dirty[5] = { 0, 0, 0, 0, 0 };

enum {
    TMP_SPLIM = 0,
    TMP_OVER  = 1,
    TMP_NEXT  = 2,
    TMP_NAV   = 3,
    TMP_LANE  = 4
};

static void on_signal(int sig) { (void)sig; g_stop = 1; }

static void close_serial_log(void)
{
    if (g_serial_log_fd >= 0) {
        close(g_serial_log_fd);
        g_serial_log_fd = -1;
    }
}

// Zero-overhead when debug is OFF for routine events; errors and debug-ON
// events append to /tmp/splim_seriald.log (capped at 64 KiB in RAM tmpfs).
static void serial_logf(int is_error, const char *fmt, ...)
{
    if (!is_error && !g_debug_enabled)
        return;

    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0)
        return;
    size_t len = (size_t)n < sizeof(buf) ? (size_t)n : (sizeof(buf) - 1u);

    if (g_serial_log_fd < 0) {
        g_serial_log_fd = open(SERIAL_LOG_PATH,
                               O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    }
    if (g_serial_log_fd >= 0) {
        struct stat st;
        if (fstat(g_serial_log_fd, &st) == 0 && (size_t)st.st_size >= SERIAL_LOG_MAX) {
            (void)!ftruncate(g_serial_log_fd, 0);
        }
        (void)!write(g_serial_log_fd, LOG_TAG, sizeof(LOG_TAG) - 1u);
        (void)!write(g_serial_log_fd, buf, len);
        if (buf[len - 1u] != '\n')
            (void)!write(g_serial_log_fd, "\n", 1);
    }
}

static void init_hud_wake_socket(void)
{
    if (g_wake_fd >= 0)
        return;
    int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0)
        return;
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0)
        (void)fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int fdfl = fcntl(fd, F_GETFD, 0);
    if (fdfl >= 0)
        (void)fcntl(fd, F_SETFD, fdfl | FD_CLOEXEC);
    g_wake_fd = fd;
}

static void close_hud_wake_socket(void)
{
    if (g_wake_fd >= 0) {
        close(g_wake_fd);
        g_wake_fd = -1;
    }
}

// Fire-and-forget datagram to wake hud_send.cpp's poll() immediately (<1 ms).
// Safe when blmjcicarplay is not running (ECONNREFUSED, non-blocking, ~2 us).
static int notify_hud_packet(const void *buf, size_t len)
{
    if (g_wake_fd < 0 || !buf || len == 0)
        return 0;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    const size_t name_len = sizeof(HUD_WAKE_SOCK_NAME) - 1;
    addr.sun_path[0] = '\0';
    memcpy(addr.sun_path + 1, HUD_WAKE_SOCK_NAME, name_len);
    const socklen_t addr_len =
        (socklen_t)(offsetof(struct sockaddr_un, sun_path) + 1 + name_len);
    ssize_t s = sendto(g_wake_fd, buf, len, MSG_DONTWAIT | MSG_NOSIGNAL,
                       (const struct sockaddr *)&addr, addr_len);
    return (s == (ssize_t)len) ? 1 : 0;
}

static void notify_hud_event(char code)
{
    (void)notify_hud_packet(&code, 1u);
}

static int push_ipc_snapshot(void)
{
    int ok = notify_hud_packet(&g_ipc, sizeof(g_ipc));
    g_ipc_dirty = !ok;
    return ok;
}

static void notify_hud_wakeup(void)
{
    if (g_ipc_dirty) {
        if (!push_ipc_snapshot())
            notify_hud_event('W');
    }
}

// Monotonic seconds via CLOCK_MONOTONIC syscall (no -lrt needed on glibc 2.11),
// matching blmjcicarplay's mono_ms() clock and immune to RTC / GPS / NTP jumps.
static long monotonic_sec(void)
{
#ifdef __linux__
    struct timespec ts;
    if (syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts) == 0)
        return (long)ts.tv_sec;
#endif
    struct sysinfo si;
    if (sysinfo(&si) == 0)
        return si.uptime;
    return (long)time(NULL);
}

static int acquire_lock(void)
{
    g_lock_fd = open(LOCK_PATH, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (g_lock_fd < 0) {
        fprintf(stderr, LOG_TAG "open lock: %s\n", strerror(errno));
        return -1;
    }
    if (flock(g_lock_fd, LOCK_EX | LOCK_NB) != 0) {
        fprintf(stderr, LOG_TAG "already running (lock busy)\n");
        close(g_lock_fd);
        g_lock_fd = -1;
        return -1;
    }
    return 0;
}

static void release_lock(void)
{
    if (g_lock_fd >= 0) {
        flock(g_lock_fd, LOCK_UN);
        close(g_lock_fd);
        g_lock_fd = -1;
    }
}

static void serial_send(int fd, const char *msg)
{
    if (fd < 0 || !msg)
        return;
    size_t len = strlen(msg);
    size_t off = 0;
    // Bounded non-blocking loop (<=80 ms) so CMU:LOGD lines never
    // short-write while a stalled USB CDC endpoint still can never hang the daemon.
    for (int tries = 0; off < len && tries < 16; tries++) {
        ssize_t w = write(fd, msg + off, len - off);
        if (w > 0) {
            off += (size_t)w;
            continue;
        }
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd = { fd, POLLOUT, 0 };
            if (poll(&pfd, 1, 5) <= 0)
                break;
            continue;
        }
        break;
    }
}

static int write_splim(int limit)
{
    if (limit < 5 || limit > 200)
        return -1;

    g_ipc.splim = (uint8_t)limit;
    if (push_ipc_snapshot()) {
        if (g_tmp_dirty[TMP_SPLIM]) {
            unlink(SPLIM_PATH);
            unlink(SPLIM_TMP);
            g_tmp_dirty[TMP_SPLIM] = 0;
        }
        return 0;
    }

    char buf[48];
    int blen = snprintf(buf, sizeof(buf), "%d %ld\n", limit, monotonic_sec());
    if (blen <= 0 || (size_t)blen >= sizeof(buf))
        return -1;

    int fd = open(SPLIM_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, LOG_TAG "open tmp: %s\n", strerror(errno));
        return -1;
    }
    ssize_t wn = write(fd, buf, (size_t)blen);
    int c_rc = close(fd);
    if (wn != (ssize_t)blen || c_rc != 0) {
        fprintf(stderr, LOG_TAG "write tmp: %s\n", strerror(errno));
        unlink(SPLIM_TMP);
        return -1;
    }
    if (rename(SPLIM_TMP, SPLIM_PATH) != 0) {
        fprintf(stderr, LOG_TAG "rename: %s\n", strerror(errno));
        unlink(SPLIM_TMP);
        return -1;
    }
    g_tmp_dirty[TMP_SPLIM] = 1;
    return 0;
}

static void clear_splim(void)
{
    g_ipc.splim = 0u;
    (void)push_ipc_snapshot();
    if (!g_tmp_dirty[TMP_SPLIM])
        return;
    g_tmp_dirty[TMP_SPLIM] = 0;
    unlink(SPLIM_PATH);
    unlink(SPLIM_TMP);
}

static void clear_splim_over(void)
{
    g_ipc.flags &= (uint8_t)(~VMHUD_IPC_FLAG_OVER);
    (void)push_ipc_snapshot();
    if (!g_tmp_dirty[TMP_OVER])
        return;
    g_tmp_dirty[TMP_OVER] = 0;
    unlink(SPLIM_OVER_PATH);
    unlink(SPLIM_OVER_TMP);
}

static int write_splim_over(void)
{
    g_ipc.flags |= VMHUD_IPC_FLAG_OVER;
    if (push_ipc_snapshot()) {
        if (g_tmp_dirty[TMP_OVER]) {
            unlink(SPLIM_OVER_PATH);
            unlink(SPLIM_OVER_TMP);
            g_tmp_dirty[TMP_OVER] = 0;
        }
        return 0;
    }

    char buf[48];
    int blen = snprintf(buf, sizeof(buf), "1 %ld\n", monotonic_sec());
    if (blen <= 0 || (size_t)blen >= sizeof(buf))
        return -1;

    int fd = open(SPLIM_OVER_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, LOG_TAG "open splim_over tmp: %s\n", strerror(errno));
        return -1;
    }
    ssize_t wn = write(fd, buf, (size_t)blen);
    int c_rc = close(fd);
    if (wn != (ssize_t)blen || c_rc != 0) {
        fprintf(stderr, LOG_TAG "write splim_over tmp: %s\n", strerror(errno));
        unlink(SPLIM_OVER_TMP);
        return -1;
    }
    if (rename(SPLIM_OVER_TMP, SPLIM_OVER_PATH) != 0) {
        fprintf(stderr, LOG_TAG "rename splim_over: %s\n", strerror(errno));
        unlink(SPLIM_OVER_TMP);
        return -1;
    }
    g_tmp_dirty[TMP_OVER] = 1;
    return 0;
}

static void clear_vmnav(void)
{
    g_ipc.flags &= (uint8_t)(~VMHUD_IPC_FLAG_NAV);
    g_ipc.nav_icon = 0u;
    g_ipc.nav_dist_m = 0u;
    vmhud_ipc_set_road(&g_ipc, NULL);
    (void)push_ipc_snapshot();
    if (!g_tmp_dirty[TMP_NAV])
        return;
    g_tmp_dirty[TMP_NAV] = 0;
    unlink(VMNAV_PATH);
    unlink(VMNAV_TMP);
}

static void clear_vmlane(void)
{
    g_ipc.flags &= (uint8_t)(~VMHUD_IPC_FLAG_LANE);
    memset(g_ipc.lanes, 0, 8u);
    (void)push_ipc_snapshot();
    if (!g_tmp_dirty[TMP_LANE])
        return;
    g_tmp_dirty[TMP_LANE] = 0;
    unlink(VMLANE_PATH);
    unlink(VMLANE_TMP);
}

static int write_vmlane(const unsigned int lanes[8])
{
    if (!lanes)
        return -1;
    for (int i = 0; i < 8; i++) {
        if (lanes[i] > 70u)
            return -1;
    }

    g_ipc.flags |= VMHUD_IPC_FLAG_LANE;
    for (int i = 0; i < 8; i++)
        g_ipc.lanes[i] = (uint8_t)lanes[i];
    if (push_ipc_snapshot()) {
        if (g_tmp_dirty[TMP_LANE]) {
            unlink(VMLANE_PATH);
            unlink(VMLANE_TMP);
            g_tmp_dirty[TMP_LANE] = 0;
        }
        return 0;
    }

    char buf[64];
    int blen = snprintf(buf, sizeof(buf), "%u %u %u %u %u %u %u %u %ld\n",
                        lanes[0], lanes[1], lanes[2], lanes[3],
                        lanes[4], lanes[5], lanes[6], lanes[7], monotonic_sec());
    if (blen <= 0 || (size_t)blen >= sizeof(buf))
        return -1;

    int fd = open(VMLANE_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, LOG_TAG "open vmlane tmp: %s\n", strerror(errno));
        return -1;
    }
    ssize_t wn = write(fd, buf, (size_t)blen);
    int c_rc = close(fd);
    if (wn != (ssize_t)blen || c_rc != 0) {
        fprintf(stderr, LOG_TAG "write vmlane tmp: %s\n", strerror(errno));
        unlink(VMLANE_TMP);
        return -1;
    }
    if (rename(VMLANE_TMP, VMLANE_PATH) != 0) {
        fprintf(stderr, LOG_TAG "rename vmlane: %s\n", strerror(errno));
        unlink(VMLANE_TMP);
        return -1;
    }
    g_tmp_dirty[TMP_LANE] = 1;
    return 0;
}

static void clear_vmnextsplim(void)
{
    g_ipc.flags &= (uint8_t)(~VMHUD_IPC_FLAG_NEXT);
    g_ipc.next_id = 0u;
    g_ipc.next_limit = 0u;
    g_ipc.next_dist_m = 0u;
    (void)push_ipc_snapshot();
    if (!g_tmp_dirty[TMP_NEXT])
        return;
    g_tmp_dirty[TMP_NEXT] = 0;
    unlink(VMNEXTSPLIM_PATH);
    unlink(VMNEXTSPLIM_TMP);
}

static int write_vmnextsplim(unsigned long alert_id, int limit, unsigned long dist_m)
{
    if (alert_id == 0 || limit < 5 || limit > 200 || dist_m > 999000UL)
        return -1;

    g_ipc.flags |= VMHUD_IPC_FLAG_NEXT;
    g_ipc.next_id = (uint32_t)alert_id;
    g_ipc.next_limit = (uint8_t)limit;
    g_ipc.next_dist_m = (uint32_t)dist_m;
    if (push_ipc_snapshot()) {
        if (g_tmp_dirty[TMP_NEXT]) {
            unlink(VMNEXTSPLIM_PATH);
            unlink(VMNEXTSPLIM_TMP);
            g_tmp_dirty[TMP_NEXT] = 0;
        }
        return 0;
    }

    char buf[80];
    int blen = snprintf(buf, sizeof(buf), "%lu %d %lu %ld\n",
                        alert_id, limit, dist_m, monotonic_sec());
    if (blen <= 0 || (size_t)blen >= sizeof(buf))
        return -1;

    int fd = open(VMNEXTSPLIM_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, LOG_TAG "open vmnextsplim tmp: %s\n", strerror(errno));
        return -1;
    }
    ssize_t wn = write(fd, buf, (size_t)blen);
    int c_rc = close(fd);
    if (wn != (ssize_t)blen || c_rc != 0) {
        fprintf(stderr, LOG_TAG "write vmnextsplim tmp: %s\n", strerror(errno));
        unlink(VMNEXTSPLIM_TMP);
        return -1;
    }
    if (rename(VMNEXTSPLIM_TMP, VMNEXTSPLIM_PATH) != 0) {
        fprintf(stderr, LOG_TAG "rename vmnextsplim: %s\n", strerror(errno));
        unlink(VMNEXTSPLIM_TMP);
        return -1;
    }
    g_tmp_dirty[TMP_NEXT] = 1;
    return 0;
}

static int write_vmnav(int icon, unsigned long dist_m, const char *road)
{
    if (icon < 1 || icon > 60 || dist_m > 999000UL)
        return -1;

    g_ipc.flags |= VMHUD_IPC_FLAG_NAV;
    g_ipc.nav_icon = (uint8_t)icon;
    g_ipc.nav_dist_m = (uint32_t)dist_m;
    vmhud_ipc_set_road(&g_ipc, road);
    if (push_ipc_snapshot()) {
        if (g_tmp_dirty[TMP_NAV]) {
            unlink(VMNAV_PATH);
            unlink(VMNAV_TMP);
            g_tmp_dirty[TMP_NAV] = 0;
        }
        return 0;
    }

    char buf[VMNAV_ROAD_MAX + 64];
    int blen;
    long ts = monotonic_sec();
    if (road && road[0]) {
        blen = snprintf(buf, sizeof(buf), "%d %lu %ld %s\n",
                        icon, dist_m, ts, road);
    } else {
        blen = snprintf(buf, sizeof(buf), "%d %lu %ld\n",
                        icon, dist_m, ts);
    }
    if (blen <= 0 || (size_t)blen >= sizeof(buf))
        return -1;

    int fd = open(VMNAV_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, LOG_TAG "open vmnav tmp: %s\n", strerror(errno));
        return -1;
    }
    ssize_t wn = write(fd, buf, (size_t)blen);
    int c_rc = close(fd);
    if (wn != (ssize_t)blen || c_rc != 0) {
        fprintf(stderr, LOG_TAG "write vmnav tmp: %s\n", strerror(errno));
        unlink(VMNAV_TMP);
        return -1;
    }
    if (rename(VMNAV_TMP, VMNAV_PATH) != 0) {
        fprintf(stderr, LOG_TAG "rename vmnav: %s\n", strerror(errno));
        unlink(VMNAV_TMP);
        return -1;
    }
    g_tmp_dirty[TMP_NAV] = 1;
    return 0;
}

static int configure_tty(int fd)
{
    struct termios tio;
    if (tcgetattr(fd, &tio) != 0)
        return -1;
    cfmakeraw(&tio);
    cfsetispeed(&tio, DEFAULT_BAUD);
    cfsetospeed(&tio, DEFAULT_BAUD);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;   // O_NONBLOCK + poll() drives waiting
    return tcsetattr(fd, TCSANOW, &tio);
}

static int open_device(const char *path)
{
    // Keep O_NONBLOCK after open: poll() handles waiting for RX, and non-blocking
    // writes prevent a stalled/unplugged CDC endpoint from hanging the daemon.
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        fd = open(path, O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return -1;
    if (configure_tty(fd) != 0) {
        close(fd);
        return -1;
    }
    // Discard stale boot chatter.
    tcflush(fd, TCIFLUSH);
    // Greet ESP32 that CMU splim service is ready
    serial_send(fd, "CMU:OK\n");
    return fd;
}

// Prefer explicit path; otherwise pick the first /dev/ttyACM* then ttyUSB*.
static int open_auto(char *chosen, size_t chosen_len)
{
    static const char *const prefixes[] = { "ttyACM", "ttyUSB", NULL };
    DIR *d = opendir("/dev");
    if (!d)
        return -1;

    for (int p = 0; prefixes[p]; p++) {
        struct dirent *ent;
        rewinddir(d);
        while ((ent = readdir(d)) != NULL) {
            if (strncmp(ent->d_name, prefixes[p], strlen(prefixes[p])) != 0)
                continue;
            char path[64];
            snprintf(path, sizeof(path), "/dev/%s", ent->d_name);
            int fd = open_device(path);
            if (fd >= 0) {
                snprintf(chosen, chosen_len, "%s", path);
                closedir(d);
                return fd;
            }
        }
    }
    closedir(d);
    return -1;
}

// Accept "SPLIM 60", optional CR, leading log noise on the same line ignored
// only when the line starts with SPLIM (ESP32 also prints [BOOT]/ debug).
static int parse_line(const char *line, int *out_limit)
{
    const char *p = line;
    while (*p == ' ' || *p == '\t')
        p++;
    if (strncmp(p, "SPLIM", 5) != 0)
        return -1;
    p += 5;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p < '0' || *p > '9')
        return -1;
    char *end = NULL;
    long v = strtol(p, &end, 10);
    if (end == p)
        return -1;
    // Only trailing blanks allowed. A line cut short by an unplug/reset and glued to
    // the next one ("SPLIM 6SPLIM 60") must be rejected, not read as limit 6.
    while (*end == ' ' || *end == '\t')
        end++;
    if (*end != '\0')
        return -1;
    if (v < 5 || v > 200)
        return -1;
    *out_limit = (int)v;
    return 0;
}

// Accept:
//   "NEXTSPLIM <id> <limit> <dist_m>"
static int parse_nextsplim_line(const char *line, unsigned long *out_id,
                                int *out_limit, unsigned long *out_dist)
{
    const char *p = line;
    while (*p == ' ' || *p == '\t')
        p++;
    if (strncmp(p, "NEXTSPLIM", 9) != 0 || (p[9] != ' ' && p[9] != '\t'))
        return -1;
    p += 9;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p < '0' || *p > '9')
        return -1;
    char *end = NULL;
    errno = 0;
    unsigned long id = strtoul(p, &end, 10);
    if (errno == ERANGE || end == p || (*end != ' ' && *end != '\t'))
        return -1;
    p = end;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p < '0' || *p > '9')
        return -1;
    errno = 0;
    long lim = strtol(p, &end, 10);
    if (errno == ERANGE || end == p || (*end != ' ' && *end != '\t'))
        return -1;
    p = end;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p < '0' || *p > '9')
        return -1;
    errno = 0;
    unsigned long dist = strtoul(p, &end, 10);
    if (errno == ERANGE || end == p)
        return -1;
    while (*end == ' ' || *end == '\t')
        end++;
    if (*end != '\0')
        return -1;
    if (id == 0 || lim < 5 || lim > 200 || dist > 999000UL)
        return -1;

    *out_id = id;
    *out_limit = (int)lim;
    *out_dist = dist;
    return 0;
}

// Accept:
//   "NAV OFF"
//   "NAV <icon> <dist_m>"
//   "NAV <icon> <dist_m> <road_utf8>"
static int parse_nav_line(const char *line, int *out_active, int *out_icon,
                          unsigned long *out_dist, char *out_road, size_t road_cap)
{
    const char *p = line;
    while (*p == ' ' || *p == '\t')
        p++;
    if (strncmp(p, "NAV", 3) != 0 || (p[3] != ' ' && p[3] != '\t'))
        return -1;
    p += 3;
    while (*p == ' ' || *p == '\t')
        p++;

    if (strncmp(p, "OFF", 3) == 0) {
        p += 3;
        while (*p == ' ' || *p == '\t')
            p++;
        if (*p != '\0')
            return -1;
        *out_active = 0;
        *out_icon = 0;
        *out_dist = 0;
        if (out_road && road_cap > 0) out_road[0] = '\0';
        return 0;
    }

    if (*p < '0' || *p > '9')
        return -1;
    char *end = NULL;
    long icon = strtol(p, &end, 10);
    if (end == p || (*end != ' ' && *end != '\t'))
        return -1;
    p = end;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p < '0' || *p > '9')
        return -1;
    unsigned long dist = strtoul(p, &end, 10);
    if (end == p || (*end != '\0' && *end != ' ' && *end != '\t'))
        return -1;

    if (icon == 0) {
        *out_active = 0;
        *out_icon = 0;
        *out_dist = 0;
        if (out_road && road_cap > 0) out_road[0] = '\0';
        return 0;
    }
    if (icon < 1 || icon > 60 || dist > 999000UL)
        return -1;

    p = end;
    while (*p == ' ' || *p == '\t')
        p++;

    if (out_road && road_cap > 0) {
        size_t o = 0;
        while (*p && o + 1 < road_cap) {
            unsigned char ch = (unsigned char)*p++;
            out_road[o++] = (ch < 0x20 || ch == 0x7F) ? ' ' : (char)ch;
        }
        // Back off if truncated mid-UTF-8 multi-byte sequence.
        if (*p && o > 0 && o + 1 == road_cap) {
            size_t k = o;
            while (k > 0 && ((unsigned char)out_road[k - 1] & 0xC0u) == 0x80u)
                k--;
            if (k > 0) {
                unsigned char lead = (unsigned char)out_road[k - 1];
                size_t need = (lead < 0x80u) ? 1u :
                              ((lead & 0xE0u) == 0xC0u) ? 2u :
                              ((lead & 0xF0u) == 0xE0u) ? 3u : 4u;
                if (o - (k - 1) < need)
                    o = k - 1;
            }
        }
        while (o > 0 && (out_road[o - 1] == ' ' || out_road[o - 1] == '\t'))
            o--;
        out_road[o] = '\0';
    }

    *out_active = 1;
    *out_icon = (int)icon;
    *out_dist = dist;
    return 0;
}

// Accept:
//   "LANE OFF"
//   "LANE <c0> <c1> <c2> <c3> <c4> <c5> <c6> <c7>" (each 0..70)
static int parse_lane_line(const char *line, int *out_active, unsigned int out_lanes[8])
{
    const char *p = line;
    while (*p == ' ' || *p == '\t')
        p++;
    if (strncmp(p, "LANE", 4) != 0 || (p[4] != ' ' && p[4] != '\t'))
        return -1;
    p += 4;
    while (*p == ' ' || *p == '\t')
        p++;

    if (strncmp(p, "OFF", 3) == 0) {
        p += 3;
        while (*p == ' ' || *p == '\t')
            p++;
        if (*p != '\0')
            return -1;
        *out_active = 0;
        memset(out_lanes, 0, 8 * sizeof(unsigned int));
        return 0;
    }

    int any_nonzero = 0;
    for (int i = 0; i < 8; i++) {
        while (*p == ' ' || *p == '\t')
            p++;
        if (*p < '0' || *p > '9')
            return -1;
        char *end = NULL;
        unsigned long v = strtoul(p, &end, 10);
        if (end == p || v > 70UL)
            return -1;
        if (i < 7 && *end != ' ' && *end != '\t')
            return -1;
        if (i == 7 && *end != '\0' && *end != ' ' && *end != '\t')
            return -1;
        out_lanes[i] = (unsigned int)v;
        if (v != 0UL) any_nonzero = 1;
        p = end;
    }
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p != '\0')
        return -1;

    *out_active = any_nonzero ? 1 : 0;
    return 0;
}

// Accept:
//   "OVER 0"
//   "OVER 1"
static int parse_over_line(const char *line, int *out_over)
{
    const char *p = line;
    while (*p == ' ' || *p == '\t')
        p++;
    if (strncmp(p, "OVER", 4) != 0 || (p[4] != ' ' && p[4] != '\t'))
        return -1;
    p += 4;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p != '0' && *p != '1')
        return -1;
    int v = (*p == '1') ? 1 : 0;
    p++;
    while (*p == ' ' || *p == '\t')
        p++;
    if (*p != '\0')
        return -1;
    *out_over = v;
    return 0;
}

typedef struct {
    int           last_limit;
    long          last_splim_mono;
    time_t        last_splim_wall;
    int           last_over;
    long          last_over_mono;
    time_t        last_over_wall;
    unsigned long last_next_id;
    int           last_next_limit;
    unsigned long last_next_dist;
    long          last_next_mono;
    time_t        last_next_wall;
    int           last_nav_active;
    int           last_nav_icon;
    unsigned long last_nav_dist;
    char          last_nav_road[VMNAV_ROAD_MAX + 1];
    long          last_nav_mono;
    time_t        last_nav_wall;
    int           last_lane_active;
    unsigned int  last_lanes[8];
    long          last_lane_mono;
    time_t        last_lane_wall;
} SerialState;

// Compact nibble-table IEEE 802.3 CRC32 (64 B table, L1-cache friendly on Cortex-A9).
static uint32_t crc32_update(uint32_t crc, const unsigned char *data, size_t len)
{
    static const uint32_t kTbl[16] = {
        0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
        0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
        0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
        0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
    };
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i];
        crc = (crc >> 4) ^ kTbl[crc & 0x0Fu];
        crc = (crc >> 4) ^ kTbl[crc & 0x0Fu];
    }
    return crc;
}

static size_t base64_encode(const unsigned char *in, size_t len, char *out)
{
    static const char kB64[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t i = 0, o = 0;
    while (i + 3 <= len) {
        uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
        out[o++] = kB64[(v >> 18) & 0x3Fu];
        out[o++] = kB64[(v >> 12) & 0x3Fu];
        out[o++] = kB64[(v >> 6) & 0x3Fu];
        out[o++] = kB64[v & 0x3Fu];
        i += 3;
    }
    if (i < len) {
        uint32_t v = (uint32_t)in[i] << 16;
        if (i + 1 < len) v |= (uint32_t)in[i + 1] << 8;
        out[o++] = kB64[(v >> 18) & 0x3Fu];
        out[o++] = kB64[(v >> 12) & 0x3Fu];
        out[o++] = (i + 1 < len) ? kB64[(v >> 6) & 0x3Fu] : '=';
        out[o++] = '=';
    }
    out[o] = '\0';
    return o;
}

static void send_cmu_hb(int fd)
{
    if (fd < 0)
        return;
    char hb[32];
    snprintf(hb, sizeof(hb), "CMU:HB DBG=%d\n", g_debug_enabled ? 1 : 0);
    serial_send(fd, hb);
}

static void set_debug_mode(int fd, int enabled)
{
    if (enabled) {
        int dfd = open(DEBUG_FLAG_TMP, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (dfd >= 0) {
            (void)!write(dfd, "1\n", 2);
            close(dfd);
            (void)rename(DEBUG_FLAG_TMP, DEBUG_FLAG_PATH);
        }
        g_debug_enabled = 1;
        notify_hud_event('D');
        serial_logf(0, "debug mode ENABLED");
    } else {
        g_debug_enabled = 0;
        close_serial_log();
        unlink(DEBUG_FLAG_PATH);
        unlink(DEBUG_FLAG_TMP);
        notify_hud_event('d');
        // Truncate both logs in-place so open O_APPEND fds reset cleanly to offset 0
        // and tmpfs RAM is reclaimed immediately.
        (void)truncate(BRIDGE_LOG_PATH, 0);
        (void)truncate(SERIAL_LOG_PATH, 0);
    }
    send_cmu_hb(fd);
}

// Zero-malloc streaming log transfer state (reads 180 B chunks directly from fds).
typedef struct {
    int         active;
    int         fds[2];
    size_t      rem[2];
    const char *hdr[2];
    size_t      hdr_off[2];
    size_t      hdr_len[2];
    int         slot_count;
    int         cur_slot;
    uint16_t    next_seq;
    uint16_t    expected_ack;
    int         waiting_ack;
    long        last_tx_mono;
    uint32_t    crc;
} LogTransfer;

static LogTransfer g_log_tx = { 0, { -1, -1 }, { 0, 0 }, { NULL, NULL }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0, 0, 0, 0 };

static void log_tx_abort(void)
{
    for (int i = 0; i < 2; i++) {
        if (g_log_tx.fds[i] >= 0) {
            close(g_log_tx.fds[i]);
            g_log_tx.fds[i] = -1;
        }
    }
    g_log_tx.active = 0;
    g_log_tx.waiting_ack = 0;
}

static size_t log_tx_read_bytes(unsigned char *dst, size_t cap)
{
    size_t got = 0;
    while (got < cap && g_log_tx.cur_slot < g_log_tx.slot_count) {
        int s = g_log_tx.cur_slot;
        if (g_log_tx.hdr_off[s] < g_log_tx.hdr_len[s]) {
            size_t avail = g_log_tx.hdr_len[s] - g_log_tx.hdr_off[s];
            size_t take = avail < (cap - got) ? avail : (cap - got);
            memcpy(dst + got, g_log_tx.hdr[s] + g_log_tx.hdr_off[s], take);
            g_log_tx.hdr_off[s] += take;
            got += take;
            continue;
        }
        if (g_log_tx.rem[s] > 0 && g_log_tx.fds[s] >= 0) {
            size_t want = g_log_tx.rem[s] < (cap - got) ? g_log_tx.rem[s] : (cap - got);
            ssize_t r = read(g_log_tx.fds[s], dst + got, want);
            if (r > 0) {
                got += (size_t)r;
                g_log_tx.rem[s] -= (size_t)r;
                continue;
            }
            // EOF or read error on this slot — advance to next slot.
            g_log_tx.rem[s] = 0;
        }
        if (g_log_tx.fds[s] >= 0) {
            close(g_log_tx.fds[s]);
            g_log_tx.fds[s] = -1;
        }
        g_log_tx.cur_slot++;
    }
    return got;
}

static void log_tx_send_next(int fd)
{
    if (!g_log_tx.active || fd < 0)
        return;

    static unsigned char raw[LOG_CHUNK_RAW];
    static char b64[(LOG_CHUNK_RAW / 3u) * 4u + 8u];
    static char line[sizeof(b64) + 32u];

    size_t n = log_tx_read_bytes(raw, LOG_CHUNK_RAW);
    if (n == 0) {
        uint32_t final_crc = g_log_tx.crc ^ 0xFFFFFFFFu;
        snprintf(line, sizeof(line), "CMU:LOGE %08x\n", (unsigned)final_crc);
        serial_send(fd, line);
        log_tx_abort();
        return;
    }

    g_log_tx.crc = crc32_update(g_log_tx.crc, raw, n);
    base64_encode(raw, n, b64);
    uint16_t seq = g_log_tx.next_seq++;
    snprintf(line, sizeof(line), "CMU:LOGD %u %s\n", (unsigned)seq, b64);
    serial_send(fd, line);
    g_log_tx.expected_ack = seq;
    g_log_tx.waiting_ack = 1;
    g_log_tx.last_tx_mono = monotonic_sec();
}

static void log_tx_add_slot(const char *path, const char *header)
{
    if (g_log_tx.slot_count >= 2)
        return;
    int lfd = open(path, O_RDONLY | O_CLOEXEC);
    if (lfd < 0)
        return;
    struct stat st;
    if (fstat(lfd, &st) != 0 || st.st_size <= 0) {
        close(lfd);
        return;
    }
    int idx = g_log_tx.slot_count++;
    g_log_tx.fds[idx] = lfd;
    g_log_tx.rem[idx] = (size_t)st.st_size;
    g_log_tx.hdr[idx] = header;
    g_log_tx.hdr_off[idx] = 0;
    g_log_tx.hdr_len[idx] = header ? strlen(header) : 0;
}

static void log_tx_start(int fd, const char *src)
{
    log_tx_abort();
    g_log_tx.slot_count = 0;
    g_log_tx.cur_slot = 0;
    g_log_tx.next_seq = 0;
    g_log_tx.expected_ack = 0;
    g_log_tx.waiting_ack = 0;
    g_log_tx.crc = 0xFFFFFFFFu;

    if (strcmp(src, "bridge") == 0) {
        log_tx_add_slot(BRIDGE_LOG_PATH, NULL);
    } else if (strcmp(src, "serial") == 0) {
        log_tx_add_slot(SERIAL_LOG_PATH, NULL);
    } else {
        log_tx_add_slot(BRIDGE_LOG_PATH, "=== carplay_bridge.log ===\n");
        log_tx_add_slot(SERIAL_LOG_PATH, "\n=== splim_seriald.log ===\n");
    }

    size_t total = 0;
    for (int i = 0; i < g_log_tx.slot_count; i++) {
        total += g_log_tx.hdr_len[i] + g_log_tx.rem[i];
    }
    if (total == 0) {
        log_tx_abort();
        serial_send(fd, "CMU:LOGERR 2\n");
        return;
    }

    g_log_tx.active = 1;
    char hdr[48];
    snprintf(hdr, sizeof(hdr), "CMU:LOGB %lu\n", (unsigned long)total);
    serial_send(fd, hdr);
    log_tx_send_next(fd);
}

static void reset_ephemeral_files(SerialState *st)
{
    log_tx_abort();
    clear_splim();
    clear_splim_over();
    clear_vmnav();
    clear_vmlane();
    clear_vmnextsplim();
    if (st) {
        st->last_limit = -1;
        st->last_splim_mono = -100;
        st->last_over = 0;
        st->last_over_mono = -100;
        st->last_nav_active = 0;
        st->last_lane_active = 0;
        memset(st->last_lanes, 0, sizeof(st->last_lanes));
        st->last_lane_mono = -100;
        st->last_next_id = 0;
    }
    notify_hud_wakeup();
}

static void feed_byte(int fd, char *buf, size_t *len, int *discard,
                      unsigned char c, SerialState *st)
{
    if (c == '\r')
        return;
    if (c == '\n') {
        if (*discard) {
            *discard = 0;
            *len = 0;
            return;
        }
        buf[*len] = '\0';
        if (*len > 0) {
            int limit = 0;
            int over_val = 0;
            unsigned long next_id = 0;
            int next_limit = 0;
            unsigned long next_dist = 0;
            int nav_active = 0;
            int nav_icon = 0;
            unsigned long nav_dist = 0;
            char nav_road[VMNAV_ROAD_MAX + 1];
            int lane_active = 0;
            unsigned int lane_vals[8];

            if (parse_line(buf, &limit) == 0) {
                long   now_mono = monotonic_sec();
                time_t now_wall = time(NULL);
                // Rewrite on change, monotonic refresh cadence, or wall-clock jump.
                if (limit != st->last_limit ||
                    now_mono - st->last_splim_mono >= REFRESH_SEC ||
                    now_wall < st->last_splim_wall ||
                    now_wall - st->last_splim_wall >= REFRESH_SEC) {
                    if (write_splim(limit) == 0) {
                        st->last_splim_mono = now_mono;
                        st->last_splim_wall = now_wall;
                        if (limit != st->last_limit) {
                            serial_logf(0, "splim=%d km/h", limit);
                            st->last_limit = limit;
                            notify_hud_wakeup();
                        }
                    }
                }
                // Send ACK back to ESP32 so ESP32 knows the splim service wrote the limit
                if (fd >= 0) {
                    char ack[32];
                    snprintf(ack, sizeof(ack), "CMU:ACK %d\n", limit);
                    serial_send(fd, ack);
                }
            } else if (parse_over_line(buf, &over_val) == 0) {
                if (!over_val) {
                    if (st->last_over) {
                        clear_splim_over();
                        st->last_over = 0;
                        notify_hud_wakeup();
                        serial_logf(0, "over=0");
                    }
                    if (fd >= 0)
                        serial_send(fd, "CMU:OVERACK 0\n");
                } else {
                    long   now_mono = monotonic_sec();
                    time_t now_wall = time(NULL);
                    if (!st->last_over ||
                        now_mono - st->last_over_mono >= NAV_REFRESH_SEC ||
                        now_wall < st->last_over_wall ||
                        now_wall - st->last_over_wall >= NAV_REFRESH_SEC) {
                        if (write_splim_over() == 0) {
                            st->last_over_mono = now_mono;
                            st->last_over_wall = now_wall;
                            if (!st->last_over) {
                                st->last_over = 1;
                                notify_hud_wakeup();
                                serial_logf(0, "over=1");
                            }
                        }
                    }
                    if (fd >= 0)
                        serial_send(fd, "CMU:OVERACK 1\n");
                }
            } else if (parse_nextsplim_line(buf, &next_id, &next_limit, &next_dist) == 0) {
                long   now_mono = monotonic_sec();
                time_t now_wall = time(NULL);
                int changed = (next_id != st->last_next_id) ||
                              (next_limit != st->last_next_limit) ||
                              (next_dist != st->last_next_dist);
                if (changed ||
                    now_mono - st->last_next_mono >= NAV_REFRESH_SEC ||
                    now_wall < st->last_next_wall ||
                    now_wall - st->last_next_wall >= NAV_REFRESH_SEC) {
                    if (write_vmnextsplim(next_id, next_limit, next_dist) == 0) {
                        st->last_next_mono = now_mono;
                        st->last_next_wall = now_wall;
                        if (next_id != st->last_next_id || next_limit != st->last_next_limit) {
                            serial_logf(0, "nextsplim id=%lu lim=%d dist=%lu",
                                        next_id, next_limit, next_dist);
                        }
                        st->last_next_id = next_id;
                        st->last_next_limit = next_limit;
                        st->last_next_dist = next_dist;
                        if (changed) {
                            notify_hud_wakeup();
                        }
                    }
                }
                if (fd >= 0) {
                    char ack[32];
                    snprintf(ack, sizeof(ack), "CMU:NEXTACK %lu\n", next_id);
                    serial_send(fd, ack);
                }
            } else if (parse_nav_line(buf, &nav_active, &nav_icon, &nav_dist,
                                      nav_road, sizeof(nav_road)) == 0) {
                if (!nav_active) {
                    if (st->last_nav_active) {
                        clear_vmnav();
                        st->last_nav_active = 0;
                        st->last_nav_icon = 0;
                        st->last_nav_dist = 0;
                        st->last_nav_road[0] = '\0';
                        notify_hud_wakeup();
                        serial_logf(0, "nav=OFF");
                    }
                    if (fd >= 0)
                        serial_send(fd, "CMU:NAVACK 0\n");
                } else {
                    long   now_mono = monotonic_sec();
                    time_t now_wall = time(NULL);
                    int changed = (!st->last_nav_active) ||
                                  (nav_icon != st->last_nav_icon) ||
                                  (nav_dist != st->last_nav_dist) ||
                                  (strcmp(nav_road, st->last_nav_road) != 0);
                    if (changed ||
                        now_mono - st->last_nav_mono >= NAV_REFRESH_SEC ||
                        now_wall < st->last_nav_wall ||
                        now_wall - st->last_nav_wall >= NAV_REFRESH_SEC) {
                        if (write_vmnav(nav_icon, nav_dist, nav_road) == 0) {
                            st->last_nav_mono = now_mono;
                            st->last_nav_wall = now_wall;
                            if (changed) {
                                st->last_nav_active = 1;
                                st->last_nav_icon = nav_icon;
                                st->last_nav_dist = nav_dist;
                                snprintf(st->last_nav_road, sizeof(st->last_nav_road),
                                         "%s", nav_road);
                                notify_hud_wakeup();
                                serial_logf(0, "nav icon=%d dist=%lu road=\"%s\"",
                                            nav_icon, nav_dist, nav_road);
                            }
                        }
                    }
                    if (fd >= 0) {
                        char ack[32];
                        snprintf(ack, sizeof(ack), "CMU:NAVACK %d\n", nav_icon);
                        serial_send(fd, ack);
                    }
                }
            } else if (parse_lane_line(buf, &lane_active, lane_vals) == 0) {
                if (!lane_active) {
                    if (st->last_lane_active) {
                        clear_vmlane();
                        st->last_lane_active = 0;
                        memset(st->last_lanes, 0, sizeof(st->last_lanes));
                        notify_hud_wakeup();
                        serial_logf(0, "lane=OFF");
                    }
                } else {
                    long   now_mono = monotonic_sec();
                    time_t now_wall = time(NULL);
                    int changed = (!st->last_lane_active) ||
                                  (memcmp(lane_vals, st->last_lanes, sizeof(lane_vals)) != 0);
                    if (changed ||
                        now_mono - st->last_lane_mono >= NAV_REFRESH_SEC ||
                        now_wall < st->last_lane_wall ||
                        now_wall - st->last_lane_wall >= NAV_REFRESH_SEC) {
                        if (write_vmlane(lane_vals) == 0) {
                            st->last_lane_mono = now_mono;
                            st->last_lane_wall = now_wall;
                            if (changed) {
                                st->last_lane_active = 1;
                                memcpy(st->last_lanes, lane_vals, sizeof(lane_vals));
                                notify_hud_wakeup();
                                serial_logf(0, "lane=[%u,%u,%u,%u,%u,%u,%u,%u]",
                                            lane_vals[0], lane_vals[1], lane_vals[2], lane_vals[3],
                                            lane_vals[4], lane_vals[5], lane_vals[6], lane_vals[7]);
                            }
                        }
                    }
                }
            } else if (strcmp(buf, "DBG 1") == 0) {
                set_debug_mode(fd, 1);
            } else if (strcmp(buf, "DBG 0") == 0) {
                set_debug_mode(fd, 0);
            } else if (strncmp(buf, "LOGPULL ", 8) == 0) {
                log_tx_start(fd, buf + 8);
            } else if (strncmp(buf, "LOGACK ", 7) == 0) {
                unsigned long seq = strtoul(buf + 7, NULL, 10);
                if (g_log_tx.active && g_log_tx.waiting_ack &&
                    (uint16_t)seq == g_log_tx.expected_ack) {
                    g_log_tx.waiting_ack = 0;
                    log_tx_send_next(fd);
                }
            } else if (strcmp(buf, "LOGCANCEL") == 0) {
                log_tx_abort();
            } else if (strncmp(buf, "PING", 4) == 0 || strncmp(buf, "#", 1) == 0) {
                // Reply to ping/keepalive from ESP32
                serial_send(fd, "CMU:PONG\n");
            }
        }
        *len = 0;
        return;
    }
    if (*discard)
        return;
    if (*len + 1 < SPLIM_LINE_MAX)
        buf[(*len)++] = (char)c;
    else {
        // Line exceeded SPLIM_LINE_MAX: ignore remaining bytes until '\n'
        // rather than treating the tail as a new line.
        *discard = 1;
        *len = 0;
    }
}

int main(int argc, char **argv)
{
    signal(SIGPIPE, SIG_IGN);
    signal(SIGTERM, on_signal);
    signal(SIGINT,  on_signal);

    // Close any inherited non-CLOEXEC fds from launcher (D-Bus sockets, logs, etc.).
    long max_fd = sysconf(_SC_OPEN_MAX);
    if (max_fd < 256) max_fd = 256;
    if (max_fd > 1024) max_fd = 1024;
    for (int fd = 3; fd < (int)max_fd; fd++)
        close(fd);

    if (acquire_lock() != 0)
        return 1;

    init_hud_wake_socket();
    vmhud_ipc_init(&g_ipc);

    // Ensure stale fallback files from a prior crash are cleaned up.
    for (int i = 0; i < 5; i++) g_tmp_dirty[i] = 1;
    clear_splim_over();
    clear_vmnav();
    clear_vmlane();
    clear_vmnextsplim();
    g_tmp_dirty[TMP_SPLIM] = 0;
    // Auto-reset debug state and serial log on boot/daemon startup.
    unlink(DEBUG_FLAG_PATH);
    unlink(DEBUG_FLAG_TMP);
    unlink(SERIAL_LOG_PATH);
    g_debug_enabled = 0;

    const char *want = NULL;
    if (argc >= 2 && argv[1][0])
        want = argv[1];
    else if (getenv("SPLIM_SERIAL_DEV") && getenv("SPLIM_SERIAL_DEV")[0])
        want = getenv("SPLIM_SERIAL_DEV");

    char path[64] = "";
    int fd = -1;
    SerialState st;
    memset(&st, 0, sizeof(st));
    st.last_limit = -1;
    st.last_splim_mono = -100;
    st.last_over_mono = -100;
    st.last_next_mono = -100;
    st.last_nav_mono = -100;
    long last_hb_mono = 0;
    char line[SPLIM_LINE_MAX];
    size_t llen = 0;
    int discard = 0;

    fprintf(stderr, LOG_TAG "starting (want=%s)\n",
            want ? want : "auto ttyACM*/ttyUSB*");

    while (!g_stop) {
        if (fd < 0) {
            if (want) {
                snprintf(path, sizeof(path), "%s", want);
                fd = open_device(want);
            } else {
                fd = open_auto(path, sizeof(path));
            }
            if (fd < 0) {
                sleep(2);
                continue;
            }
            fprintf(stderr, LOG_TAG "opened %s\n", path);
            llen = 0;
            discard = 0;
            last_hb_mono = monotonic_sec();
            send_cmu_hb(fd);
        }

        // Wait with poll(), not a bare read(): once the ESP32 is unplugged the tty is
        // hung up and read() returns 0 forever, which would spin the CPU and never
        // reopen. poll() times out when idle (lets us notice g_stop) and reports a
        // hangup explicitly.
        struct pollfd pfd = { fd, POLLIN, 0 };
        int pr = poll(&pfd, 1, 1000);
        if (pr < 0) {
            if (errno == EINTR)
                continue;
            fprintf(stderr, LOG_TAG "poll: %s — reopening\n", strerror(errno));
            close(fd);
            fd = -1;
            close_serial_log();
            reset_ephemeral_files(&st);
            sleep(1);
            continue;
        }

        // Periodic monotonic heartbeat every 2 s regardless of RX chatter, so
        // ESP32 never falsely times out while receiving non-SPLIM debug lines.
        long now_mono = monotonic_sec();
        if (now_mono - last_hb_mono >= 2 && fd >= 0) {
            last_hb_mono = now_mono;
            send_cmu_hb(fd);
        }

        // Guard against stalled BLE ACK during LOGPULL so CMU never holds fds open.
        if (g_log_tx.active && g_log_tx.waiting_ack &&
            now_mono - g_log_tx.last_tx_mono >= LOG_ACK_TIMEOUT) {
            log_tx_abort();
            if (fd >= 0)
                serial_send(fd, "CMU:LOGERR 5\n");
        }

        if (pr == 0)
            continue;   // idle

        if (pfd.revents & POLLIN) {
            unsigned char chunk[64];
            ssize_t n = read(fd, chunk, sizeof(chunk));
            if (n < 0) {
                if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)
                    continue;
                fprintf(stderr, LOG_TAG "read error (%s) — reopening\n", strerror(errno));
                close(fd);
                fd = -1;
                close_serial_log();
                reset_ephemeral_files(&st);
                sleep(1);
                continue;
            }
            if (n == 0) {
                fprintf(stderr, LOG_TAG "port lost (hangup) — reopening\n");
                close(fd);
                fd = -1;
                close_serial_log();
                reset_ephemeral_files(&st);
                sleep(1);
                continue;
            }
            for (ssize_t i = 0; i < n; i++)
                feed_byte(fd, line, &llen, &discard, chunk[i], &st);
        }

        if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
            fprintf(stderr, LOG_TAG "port hangup/error (0x%x) — reopening\n",
                    (unsigned)pfd.revents);
            close(fd);
            fd = -1;
            close_serial_log();
            reset_ephemeral_files(&st);
            sleep(1);
            continue;
        }
    }

    close_serial_log();
    reset_ephemeral_files(&st);
    if (fd >= 0)
        close(fd);
    close_hud_wake_socket();
    release_lock();
    return 0;
}
