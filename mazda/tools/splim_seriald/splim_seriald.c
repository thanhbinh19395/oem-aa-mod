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
#include <stddef.h>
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
#define VMNEXTSPLIM_PATH "/tmp/vmnextsplim"
#define VMNEXTSPLIM_TMP  "/tmp/vmnextsplim.tmp"
#define LOCK_PATH      "/tmp/splim_seriald.lock"
// Abstract AF_UNIX SOCK_DGRAM endpoint listened to by blmjcicarplay (hud_send.cpp)
// for <1 ms event-driven wakeup whenever SPLIM/OVER/NEXTSPLIM/NAV changes.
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

static void on_signal(int sig) { (void)sig; g_stop = 1; }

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

// Fire-and-forget 1-byte datagram to wake hud_send.cpp's poll() immediately (<1 ms).
// Safe when blmjcicarplay is not running (ECONNREFUSED, non-blocking, ~2 us).
static void notify_hud_wakeup(void)
{
    if (g_wake_fd < 0)
        return;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    const size_t name_len = sizeof(HUD_WAKE_SOCK_NAME) - 1;
    addr.sun_path[0] = '\0';
    memcpy(addr.sun_path + 1, HUD_WAKE_SOCK_NAME, name_len);
    const socklen_t addr_len =
        (socklen_t)(offsetof(struct sockaddr_un, sun_path) + 1 + name_len);
    static const char kPing = 'W';
    (void)sendto(g_wake_fd, &kPing, 1, MSG_DONTWAIT | MSG_NOSIGNAL,
                 (const struct sockaddr *)&addr, addr_len);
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
    // fd is O_NONBLOCK so a stalled USB CDC endpoint can never hang the daemon.
    (void)write(fd, msg, len);
}

static int write_splim(int limit)
{
    if (limit < 5 || limit > 200)
        return -1;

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
    return 0;
}

static void clear_splim(void)
{
    unlink(SPLIM_PATH);
    unlink(SPLIM_TMP);
}

static void clear_splim_over(void)
{
    unlink(SPLIM_OVER_PATH);
    unlink(SPLIM_OVER_TMP);
}

static int write_splim_over(void)
{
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
    return 0;
}

static void clear_vmnav(void)
{
    unlink(VMNAV_PATH);
    unlink(VMNAV_TMP);
}

static void clear_vmnextsplim(void)
{
    unlink(VMNEXTSPLIM_PATH);
    unlink(VMNEXTSPLIM_TMP);
}

static int write_vmnextsplim(unsigned long alert_id, int limit, unsigned long dist_m)
{
    if (alert_id == 0 || limit < 5 || limit > 200 || dist_m > 999000UL)
        return -1;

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
    return 0;
}

static int write_vmnav(int icon, unsigned long dist_m, const char *road)
{
    if (icon < 1 || icon > 60 || dist_m > 999000UL)
        return -1;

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
} SerialState;

static void reset_ephemeral_files(SerialState *st)
{
    clear_splim();
    clear_splim_over();
    clear_vmnav();
    clear_vmnextsplim();
    if (st) {
        st->last_limit = -1;
        st->last_splim_mono = -100;
        st->last_over = 0;
        st->last_over_mono = -100;
        st->last_nav_active = 0;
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
                            fprintf(stderr, LOG_TAG "splim=%d km/h\n", limit);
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
                        fprintf(stderr, LOG_TAG "over=0\n");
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
                                fprintf(stderr, LOG_TAG "over=1\n");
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
                            fprintf(stderr, LOG_TAG "nextsplim id=%lu lim=%d dist=%lu\n",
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
                        fprintf(stderr, LOG_TAG "nav=OFF\n");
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
                                fprintf(stderr, LOG_TAG "nav icon=%d dist=%lu road=\"%s\"\n",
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

    clear_splim_over();
    clear_vmnav();
    clear_vmnextsplim();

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
            reset_ephemeral_files(&st);
            sleep(1);
            continue;
        }

        // Periodic monotonic heartbeat every 2 s regardless of RX chatter, so
        // ESP32 never falsely times out while receiving non-SPLIM debug lines.
        long now_mono = monotonic_sec();
        if (now_mono - last_hb_mono >= 2 && fd >= 0) {
            last_hb_mono = now_mono;
            serial_send(fd, "CMU:HB\n");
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
                reset_ephemeral_files(&st);
                sleep(1);
                continue;
            }
            if (n == 0) {
                fprintf(stderr, LOG_TAG "port lost (hangup) — reopening\n");
                close(fd);
                fd = -1;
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
            reset_ephemeral_files(&st);
            sleep(1);
            continue;
        }
    }

    reset_ephemeral_files(&st);
    if (fd >= 0)
        close(fd);
    close_hud_wake_socket();
    release_lock();
    return 0;
}
