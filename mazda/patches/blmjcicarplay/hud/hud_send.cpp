// SPDX-License-Identifier: AGPL-3.0-or-later
//
// Adapted from headunit (https://github.com/Trevelopment/headunit),
// licensed under GNU AGPL v3.
// See NOTICE.md at the repo root for the full attribution.
//
// HUD output module — converts the AAP nav events surfaced by nav.cpp
// into Mazda "Active Driving Display" HUD frames.
//
// === Transport: OEM libjcidbus (NOT dbus-c++) ================
//
// This module talks to com.jci.vbs.navi through the OEM's own
// libjcidbus + libjcivbsnaviclient C libraries (see oem/), NOT the
// vendored dbus-c++ proxies. Reasons (all observed on real cars during
// this project's own testing):
//   * libjcidbus disables libdbus exit-on-disconnect, so a private
//     service-bus teardown (e.g. an AndroidAuto<->CarPlay source
//     switch) is NON-FATAL — it no longer raises a self-directed
//     SIGSEGV that kills {L_jciCARPLAY} (= the "đi 1 lúc bị reboot" bug).
//   * libjcidbus runs its OWN I/O worker thread, so there is no
//     dispatcher WE own polling a dead socket after a drop (= the
//     "mất HUD sau 1 lúc" bug) and no use-after-free at teardown.
//   * All D-Bus bring-up happens on the sender thread, so creating an
//     AA session never blocks on a synchronous HUD probe.
// This replaces the previous dbus-c++ path and its hand-rolled
// reconnect/leak/outer-catch workarounds (the OEM lib handles it).
//
// === Producer / consumer ====================================
//
// On every 0x500 / 0x501 / 0x502 event nav.cpp pushes via the hud_on_*
// functions (SDK protobuf-decode thread — MUST NOT block): write the
// seqlock-protected snapshot, bump g_seq twice, notify the sender cv.
// The sender thread re-reads the snapshot, diffs vs the previous, and
// makes the warranted OEM calls (SetHUDDisplayMsgReq for the
// maneuver/distance block, SetHUD_Display_Msg2 for the road strip).
// Coalescing (seqlock + "latest wins") means a burst of updates folds
// into one send.

#include "../patch.h"
#include "hud_send.h"
#include "next_splim_policy.h"            // 10s "Tốc độ tiếp theo" alert + nav queue
#include "../oem/libjcivbsnaviclient.h"   // OEM transport (libjcidbus + VBS_NAVI_*)
#include "../oem/libjcivbsbcmclient.h"    // CAN vehicle speed (CarSpeedResp, live 10 Hz)
#include "../oem/libjcivbsvdtclient.h"    // CAN vehicle speed fallback (Veh_V_ActlEng)
#include "common/oem_lane_glyph.h"        // OEM lane code -> cluster glyph (Table A/B)
#include "common/thread_util.h"           // preload_thread_create (256 KiB bounded stack)
#include "common/translit.h"              // hud_translit::fold() — shared Latin street-name fold
#include "common/vmhud_ipc.h"             // binary @vmhud_hud datagram IPC

#include <cstring>
#include <cstddef>
#include <atomic>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#ifdef __linux__
#include <sys/syscall.h>
#endif

// [2026-06-13 #3] Defined in nav.cpp — flags the nav-side selection/emit state for reset on the
// next maneuver (msgrcv thread) so the HUD repaints when a route is re-started after a nav-off.
extern "C" void nav_request_reset(void);

namespace {

// ===== [VN-PATCH] Vietnamese UTF-8 normalization =============================
//
// Mazda HUD cluster ECU font (baked into HUD firmware) renders 1-byte ASCII
// and 2-byte UTF-8 (Latin-1 Supp + Latin Extended-A/B: ô ư ơ â ê ă đ á à) but
// silently DROPS 3-byte UTF-8. Vietnamese precomposed chars with 2 stacked
// diacritics (ề ớ ấ …) live in Latin Extended Additional U+1E00.. and are
// 3-byte, so without patch "về hướng Gia Mô" shows as "v  hư ng Gia Mô".
//
// Fix: fold the U+1E00..U+1EFF block to the nearest renderable base, keeping
// the circumflex/horn/breve (ề->ê, ớ->ơ, ấ->â) and dropping only the tone.
// This is the SAME fold the Android Auto patch uses — see common/translit.h
// (hud_translit::fold) for the full table + rationale. CarPlay passes '?' as
// the unrenderable placeholder so a non-VN 3-/4-byte char keeps a visible slot
// instead of rendering ECU font garbage; AA passes 0 (leaves it blank).

// Well-known name we acquire on the service bus (libjcidbus registers it
// via dbus_bus_request_name). A novel name avoids colliding with the real
// com.jci.vbs.navi service (which we only send method calls to). MUST also
// differ from the AA shim's name "com.jci.aapa.hud": on a unit where BOTH the
// AA (jciAAPA) and CarPlay (jciCARPLAY) shims run, the 2nd process to request
// the SAME well-known name fails dbus_bus_request_name -> JCIDBUS_conn_connect
// returns 0 -> sender thread exits -> no HUD. So CarPlay uses its own name.
constexpr const char *kBusName = "com.jci.carplay.hud";
#ifdef __linux__
// Abstract AF_UNIX SOCK_DGRAM endpoint signaled by splim_seriald on any
// SPLIM / OVER / NEXTSPLIM / NAV change for <1 ms HUD wakeup.
constexpr const char *kHudWakeSockName = "vmhud_hud";
// Abstract AF_UNIX SOCK_DGRAM endpoint on vmhud_bled receiving 1-byte CAN
// overspeed transitions ('O' = over, 'o' = ok, 'C' = CAN inactive/clear).
constexpr const char *kCanOverSockName = "vmhud_can";
#endif

// === Mazda HUD turn-icon enum =================================
//
// Mirrors `NaviTurns` in reference hud.h. These are the integer
// codes the HUD ECU interprets — the OEM glyph atlas is baked
// into the ECU firmware and is out of our scope. Same numbering
// as the reference, no remapping.
enum MazdaIcon : uint8_t {
    HUD_STRAIGHT          = 1,
    HUD_LEFT              = 2,
    HUD_RIGHT             = 3,
    HUD_SLIGHT_LEFT       = 4,
    HUD_SLIGHT_RIGHT      = 5,
    HUD_OFF_RAMP_RIGHT    = 7,
    HUD_DESTINATION       = 8,
    HUD_SHARP_RIGHT       = 9,
    HUD_U_TURN_RIGHT      = 10,
    HUD_SHARP_LEFT        = 11,
    HUD_FLAG              = 12,
    HUD_U_TURN_LEFT       = 13,
    HUD_FORK_RIGHT        = 14,
    HUD_FORK_LEFT         = 15,
    HUD_MERGE_LEFT        = 16,
    HUD_MERGE_RIGHT       = 17,
    HUD_OFF_RAMP_LEFT     = 30,
    HUD_DESTINATION_LEFT  = 33,
    HUD_DESTINATION_RIGHT = 34,
    HUD_FLAG_LEFT         = 35,
    HUD_FLAG_RIGHT        = 36,
};

// === Android turn_event → Mazda icon ==========================
//
// Lookup: kTurnIcons[android_turn_event][side_index]
//   side_index: 0=LEFT, 1=RIGHT, 2=UNSPECIFIED/STRAIGHT
//
// Indexed by hu.proto NAVTurnMessage.TURN_EVENT (0..19, sparse at
// 15 and 18). A `0` entry means "no glyph" — the HUD draws blank.
// ROUNDABOUT_ENTER_AND_EXIT (13) is handled separately by
// roundabout_icon() because the icon depends on exit angle.
//
// This table is copied verbatim from reference hud.cpp's turns[][]
// (just renamed). The reference table has been validated on real
// cars; do not "improve" it without a road test.
constexpr uint8_t kTurnIcons[20][3] = {
    /*  0 TURN_UNKNOWN                  */ {0, 0, 0},
    /*  1 TURN_DEPART                   */ {HUD_FLAG_LEFT, HUD_FLAG_RIGHT, HUD_FLAG},
    /*  2 TURN_NAME_CHANGE              */ {HUD_STRAIGHT, HUD_STRAIGHT, HUD_STRAIGHT},
    /*  3 TURN_SLIGHT_TURN              */ {HUD_SLIGHT_LEFT, HUD_SLIGHT_RIGHT, HUD_STRAIGHT},
    /*  4 TURN_TURN                     */ {HUD_LEFT, HUD_RIGHT, HUD_STRAIGHT},
    /*  5 TURN_SHARP_TURN               */ {HUD_SHARP_LEFT, HUD_SHARP_RIGHT, HUD_STRAIGHT},
    /*  6 TURN_U_TURN                   */ {HUD_U_TURN_LEFT, HUD_U_TURN_RIGHT, HUD_STRAIGHT},
    /*  7 TURN_ON_RAMP                  */ {HUD_LEFT, HUD_RIGHT, HUD_STRAIGHT},
    /*  8 TURN_OFF_RAMP                 */ {HUD_OFF_RAMP_LEFT, HUD_OFF_RAMP_RIGHT, HUD_STRAIGHT},
    /*  9 TURN_FORK                     */ {HUD_FORK_LEFT, HUD_FORK_RIGHT, HUD_STRAIGHT},
    /* 10 TURN_MERGE                    */ {HUD_MERGE_LEFT, HUD_MERGE_RIGHT, HUD_STRAIGHT},
    /* 11 TURN_ROUNDABOUT_ENTER         */ {0, 0, 0},
    /* 12 TURN_ROUNDABOUT_EXIT          */ {0, 0, 0},
    /* 13 TURN_ROUNDABOUT_ENTER_AND_EXIT*/ {0, 0, 0},  // handled by roundabout_icon()
    /* 14 TURN_STRAIGHT                 */ {HUD_STRAIGHT, HUD_STRAIGHT, HUD_STRAIGHT},
    /* 15 unassigned in proto           */ {0, 0, 0},
    /* 16 TURN_FERRY_BOAT               */ {0, 0, 0},
    /* 17 TURN_FERRY_TRAIN              */ {0, 0, 0},
    /* 18 unassigned in proto           */ {0, 0, 0},
    /* 19 TURN_DESTINATION              */ {HUD_DESTINATION_LEFT, HUD_DESTINATION_RIGHT, HUD_DESTINATION},
};

// Roundabout exit icon — 12 directional roundabout glyphs per
// side, indexed by exit angle (rounded to nearest 30°). Offsets
// 37 (right-hand traffic) and 49 (left-hand traffic) come from
// the reference implementation; the HUD ECU has roundabout
// glyphs at IDs 37..48 and 49..60.
uint8_t roundabout_icon(int32_t degrees, int32_t side_index_lr)
{
    // [BUILD-20] Reflect + 180° offset BEFORE bucketing into 12 × 30° sectors.
    // The Mazda HUD roundabout bank's sector 0 (icon 37/49) points DOWN (6 o'clock =
    // the entry leg) and its sector index runs COUNTER-clockwise, whereas iAP2
    // junctionElementExitAngle is 0=straight-ahead, +=right/CW. So feed d = 180 - bearing.
    // Verified LIVE on the HUD via /tmp/hudtest (RHT bank 37..48): straight(0)->icon43=UP,
    // right(+90)->icon40=RIGHT, left(270)->icon46=LEFT, behind(180)->icon37=DOWN.
    // (d+15)/30 rounds to nearest 30°; %12 wraps [345,360) back to sector 0.
    int32_t d = (180 - degrees) % 360;
    if (d < 0) d += 360;
    uint8_t nearest = static_cast<uint8_t>(((d + 15) / 30) % 12);
    uint8_t offset  = (side_index_lr == 0) ? 49 : 37;
    return static_cast<uint8_t>(nearest + offset);
}

// === Distance-unit enum translation ===========================
//
// hu.proto DISPLAY_DISTANCE_UNIT:
//   1=METERS, 2=KILOMETERS10, 3=KILOMETERS, 4=MILES10,
//   5=MILES,  6=FEET
//
// Mazda HUD (HudDistanceUnit in reference hud.h):
//   1=METERS, 2=MILES, 3=KILOMETERS, 4=YARDS, 5=FEET
uint8_t map_distance_unit(uint32_t android_unit)
{
    switch (android_unit) {
    case 1: return 1;  // METERS       -> METERS
    case 2: return 3;  // KILOMETERS10 -> KILOMETERS
    case 3: return 3;  // KILOMETERS   -> KILOMETERS
    case 4: return 2;  // MILES10      -> MILES
    case 5: return 2;  // MILES        -> MILES
    case 6: return 5;  // FEET         -> FEET
    default: return 0; // Unknown — HUD will render nothing.
    }
}

// === Shared snapshot (seqlock-protected) ======================
struct NaviSnapshot {
    // [VN-PATCH] Buffer 256 to fit long Vietnamese street names (each VN
    // char with diacritic = 2-3 bytes in UTF-8).
    char     road_name[256];     // NUL-terminated UTF-8
    uint32_t turn_side;          // proto TURN_SIDE: 1=L, 2=R, 3=U
    uint32_t turn_event;         // proto TURN_EVENT: 0..19 sparse
    int32_t  turn_angle;         // degrees, signed
    int32_t  turn_number;        // maneuver / exit number
    int32_t  distance_dec;       // value * 10 (one decimal place)
    uint8_t  distance_unit;      // ALREADY mapped to Mazda enum
    int32_t  time_until;         // seconds — ETA to next maneuver
    uint32_t direct_icon;        // [VIETMAP-BLE] 0 = resolve via kTurnIcons/roundabout; 1..60 = direct MazdaIcon
    uint8_t  lanes[8];           // [VIETMAP-BLE] OEM lane codes (0..70, 0 = hidden) left->right
};

NaviSnapshot            g_snapshot   = {};
std::atomic<uint32_t>   g_seq{0};
int                     g_wake_pipe[2] = {-1, -1};
std::atomic<int>        g_wake_write_fd{-1};
std::atomic<bool>       g_active{false};        // sender pipeline live (setup done)
std::atomic<bool>       g_stop{false};          // stop requested
std::atomic<bool>       g_splim_ipc_seen{false};// true once splim_seriald/vmhud_bled wakeup arrives -> throttle idle file polls to 2s
std::atomic<bool>       g_have_guidance{false}; // [KEEPALIVE] route active -> re-assert HUD frame each tick
std::atomic<bool>       g_clear_req{false};     // [NAV-END] in-app nav-off (TBT off, CarPlay still connected) -> blank maneuver, KEEP sign
std::atomic<bool>       g_fullclear_req{false}; // [NAV-END] session gone / phone unplugged (cp_deactive_cb) -> FULL wipe incl sign

// === OEM connection state =====================================
//
// The connection handle is created and owned by the sender thread for
// its whole lifetime. libjcidbus runs its OWN I/O worker thread, so —
// unlike the old dbus-c++ path — we run no event loop ourselves and
// have nothing polling a dead socket after a source switch.
void *g_conn = nullptr;

// HUD-present gate, fail-OPEN. Default false (= "not known absent" -> send).
// A one-shot VBS_NAVI_GetHUDStatus reply flips this true only on a no-HUD
// car. Fail-open means a lost/late reply never silences us for the drive
// (replaces the old synchronous probe + background re-probe). The cost is a
// few harmless frames on a no-HUD car until the reply lands.
std::atomic<bool> g_hud_absent{false};

// === Mazda CAN vehicle speed state (BCM primary + VDT fallback) ===
std::atomic<uint16_t> g_can_speed_kmh{0};
std::atomic<int64_t>  g_can_speed_ms{0};
std::atomic<int64_t>  g_bcm_speed_ms{0};
std::atomic<bool>     g_splim_active{false};

pthread_t g_sender_thread       = 0;
bool      g_sender_thread_up    = false;

// libjcidbus connection error callback (stored at conn+0x10 and invoked
// as cb(conn, closure) on connection-level errors). Must be non-NULL —
// the library dereferences and calls it. Trivial + non-throwing; with
// exit-on-disconnect disabled, a bus drop is no longer fatal.
extern "C" void hud_dbus_error_cb(void *conn, void *closure)
{
    (void)conn; (void)closure;
    LOGW("hud sender: libjcidbus signalled a service-bus connection error "
         "(non-fatal; exit-on-disconnect is off)");
}

// VBS_NAVI_GetHUDStatus async reply. ABI from the decompiled trampoline:
// cb(conn, status_byte, user). A zero status byte means no HUD installed.
extern "C" void hud_status_cb(void *conn, unsigned char status, void *user)
{
    (void)conn; (void)user;
    const bool absent = (status == 0);
    g_hud_absent.store(absent, std::memory_order_release);
    LOGD("hud sender: GetHUDStatus reply = %u (%s)",
         static_cast<unsigned>(status), absent ? "no HUD" : "HUD present");
}

// Zero-allocation stack read of a tiny runtime flag/status file (avoids fopen's
// heap FILE + 4 KiB buffer alloc/free on every 2 Hz tick, and enforces O_CLOEXEC).
static ssize_t read_tiny_file(const char *path, char *buf, size_t cap)
{
    int fd = ::open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    ssize_t n = ::read(fd, buf, cap - 1);
    ::close(fd);
    if (n <= 0) return -1;
    buf[n] = '\0';
    return n;
}

// Monotonic milliseconds without -lrt or std::chrono::steady_clock
// (glibc 2.11 + libstdc++ 6.0.14 safe; immune to GPS/NTP wall-clock jumps).
static int64_t mono_ms()
{
    struct timespec ts = {0, 0};
#ifdef __linux__
    if (::syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts) != 0) {
        return static_cast<int64_t>(std::time(nullptr)) * 1000LL;
    }
#else
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return static_cast<int64_t>(std::time(nullptr)) * 1000LL;
    }
#endif
    return static_cast<int64_t>(ts.tv_sec) * 1000LL +
           static_cast<int64_t>(ts.tv_nsec) / 1000000LL;
}

// Validate a timestamp written by splim_seriald. Supports both CLOCK_MONOTONIC
// seconds (< 1e9, immune to GPS/NTP wall-clock jumps) and legacy Unix epoch
// seconds (>= 1e9) for mixed-version compatibility.
static bool is_ts_fresh(long ts, long max_age_sec)
{
    long now = (ts < 1000000000L)
        ? static_cast<long>(mono_ms() / 1000LL)
        : static_cast<long>(std::time(nullptr));
    return (now - ts <= max_age_sec) && (ts - now <= 2);
}

// [VN-PATCH] Speed limit written by splim_seriald ("<limit> <ts>") on
// RAM tmpfs (/tmp/splim — zero eMMC flash VFS lookups or wear). Returns km/h,
// or 0 if missing / stale / clock-skewed / implausible.
static uint16_t read_splim()
{
    char buf[64];
    if (read_tiny_file("/tmp/splim", buf, sizeof(buf)) <= 0) {
        return 0;
    }
    int limit = 0; long ts = 0;
    if (std::sscanf(buf, "%d %ld", &limit, &ts) < 2) return 0;
    if (!is_ts_fresh(ts, 8) || limit < 5 || limit > 200) return 0;
    return static_cast<uint16_t>(limit);
}

// [OVERSPEED] Read the over-speed flag written by splim_seriald ("1 <ts>")
// on RAM tmpfs (/tmp/splim_over — zero eMMC flash VFS lookups when absent).
// Rejects stale (>6s) or future-skewed (>2s) records.
static bool read_over()
{
    char buf[32];
    if (read_tiny_file("/tmp/splim_over", buf, sizeof(buf)) <= 0) {
        return false;
    }
    int v = 0;
    long ts = 0;
    int n = std::sscanf(buf, "%d %ld", &v, &ts);
    if (n < 1 || v != 1) return false;
    if (n >= 2 && !is_ts_fresh(ts, 6)) return false;
    return true;
}

// [VIETMAP-BLE] Read VietMap Live iPhone turn-by-turn navigation written by
// splim_seriald ("<icon> <dist_m> <ts>[ <road_utf8>]") in RAM tmpfs.
// Returns true iff a fresh, valid navigation frame is present.
static bool read_vmnav(NaviSnapshot &out)
{
    char buf[384];
    if (read_tiny_file("/tmp/vmnav", buf, sizeof(buf)) <= 0) return false;

    // Strip trailing CR/LF so road_name stays single-line.
    size_t len = std::strlen(buf);
    while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) {
        buf[--len] = '\0';
    }
    if (buf[0] < '0' || buf[0] > '9') return false;

    unsigned int icon = 0;
    unsigned long dist_m = 0;
    long ts = 0;
    int consumed = 0;
    if (std::sscanf(buf, "%u %lu %ld%n", &icon, &dist_m, &ts, &consumed) < 3) {
        return false;
    }
    if (!is_ts_fresh(ts, 6)) return false;
    if (icon < 1u || icon > 60u || dist_m > 999000ul) return false;

    std::memset(&out, 0, sizeof(out));
    out.direct_icon = icon;
    if (dist_m < 1000ul) {
        out.distance_dec  = static_cast<int32_t>(dist_m * 10ul);
        out.distance_unit = 1;  // METERS
    } else {
        out.distance_dec  = static_cast<int32_t>(dist_m / 100ul);
        out.distance_unit = 3;  // KILOMETERS
    }

    const char *road = buf + consumed;
    while (*road == ' ' || *road == '\t') ++road;
    if (*road) {
        const size_t max = sizeof(out.road_name) - 1;
        size_t n = strnlen(road, max + 1);
        if (n > max) {
            n = max;
            while (n > 0 && (static_cast<unsigned char>(road[n]) & 0xC0u) == 0x80u) {
                --n;
            }
        }
        std::memcpy(out.road_name, road, n);
        out.road_name[n] = '\0';
    }
    return true;
}

// [VIETMAP-BLE] Read VietMap Live H50 lane guidance written by vmhud_bled /
// splim_seriald ("<c0> <c1> <c2> <c3> <c4> <c5> <c6> <c7> <ts>") in RAM tmpfs.
// Returns true iff a fresh lane array with at least one non-zero lane is present.
static bool read_vmlane(uint8_t out_lanes[8])
{
    char buf[96];
    if (read_tiny_file("/tmp/vmlane", buf, sizeof(buf)) <= 0) return false;
    if (buf[0] < '0' || buf[0] > '9') return false;

    unsigned int vals[8] = {};
    long ts = 0;
    if (std::sscanf(buf, "%u %u %u %u %u %u %u %u %ld",
                    &vals[0], &vals[1], &vals[2], &vals[3],
                    &vals[4], &vals[5], &vals[6], &vals[7], &ts) < 9) {
        return false;
    }
    if (!is_ts_fresh(ts, 6)) return false;

    bool any_nonzero = false;
    for (int i = 0; i < 8; ++i) {
        if (vals[i] > 70u) return false;
        out_lanes[i] = static_cast<uint8_t>(vals[i]);
        if (vals[i] != 0u) any_nonzero = true;
    }
    return any_nonzero;
}

// [VIETMAP-BLE] Read upcoming speed-limit alert written by splim_seriald
// ("<id> <limit> <dist_m> <ts>") in RAM tmpfs (/tmp/vmnextsplim).
static bool read_vmnextsplim(hud_next_splim::IncomingAlert &out)
{
    char buf[64];
    if (read_tiny_file("/tmp/vmnextsplim", buf, sizeof(buf)) <= 0) return false;
    if (buf[0] < '0' || buf[0] > '9') return false;

    unsigned long id = 0;
    unsigned int lim = 0;
    unsigned long dist_m = 0;
    long ts = 0;
    if (std::sscanf(buf, "%lu %u %lu %ld", &id, &lim, &dist_m, &ts) < 4) {
        return false;
    }
    if (!is_ts_fresh(ts, 8)) return false;
    if (id == 0ul || lim < 5u || lim > 200u || dist_m > 999000ul) return false;

    out.id     = static_cast<uint32_t>(id);
    out.limit  = static_cast<uint16_t>(lim);
    out.dist_m = static_cast<uint32_t>(dist_m);
    return true;
}

// Length-bounded copy without strncpy's full-buffer zero-fill.
static inline void copy_cstr(char *dst, size_t cap, const char *src)
{
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = strnlen(src, cap - 1);
    if (n > 0) std::memcpy(dst, src, n);
    dst[n] = '\0';
}

static bool has_visible_road(const char *s)
{
    if (!s) return false;
    while (*s == ' ' || *s == '\t') ++s;
    return *s != '\0';
}

// Build the HUD snapshot shown during the 10-second upcoming speed-limit alert.
// Uses HUD_STRAIGHT so the Mazda cluster keeps the street-name strip visible
// (nextManeuverInfo == 0 hides guidancePointName on Mazda HUD).
static void make_next_splim_snap(uint32_t dist_m, NaviSnapshot &out)
{
    std::memset(&out, 0, sizeof(out));
    out.direct_icon = MazdaIcon::HUD_STRAIGHT;
    if (dist_m > 0u && dist_m < 1000u) {
        out.distance_dec  = static_cast<int32_t>(dist_m * 10u);
        out.distance_unit = 1;  // METERS
    } else if (dist_m >= 1000u) {
        out.distance_dec  = static_cast<int32_t>(dist_m / 100u);
        out.distance_unit = 3;  // KILOMETERS
    } else {
        out.distance_dec  = 0;
        out.distance_unit = 1;  // METERS (never emit unit=0 with live icon)
    }
    copy_cstr(out.road_name, sizeof(out.road_name), hud_next_splim::kAlertLabel);
}

// Override the street-name strip with "QUÁ TỐC" while overspeeding, preserving any active
// turn arrow + distance, or asserting HUD_STRAIGHT (0 m) when idle so Mazda's HUD ECU
// displays guidancePointName (nextManeuverInfo == 0 hides guidancePointName on Mazda HUD).
static void apply_overspeed_snap(NaviSnapshot &s)
{
    const bool has_maneuver =
        (s.direct_icon != 0) ||
        (s.turn_event != 0 && s.turn_event < 20 &&
         (s.turn_event == 13 || kTurnIcons[s.turn_event][0] != 0 ||
          kTurnIcons[s.turn_event][1] != 0 || kTurnIcons[s.turn_event][2] != 0));
    if (!has_maneuver) {
        s.direct_icon   = MazdaIcon::HUD_STRAIGHT;
        s.distance_dec  = 0;
        s.distance_unit = 1;  // METERS (never emit unit=0 with live icon)
    }
    copy_cstr(s.road_name, sizeof(s.road_name), hud_next_splim::kOverspeedLabel);
}

// Wake the sender thread via the non-blocking self-pipe (lock-free, no lost wakeup).
inline void wake_sender()
{
    const int fd = g_wake_write_fd.load(std::memory_order_acquire);
    if (fd >= 0) {
        const char b = 'W';
        (void)::write(fd, &b, 1);
    }
}

// VBS_VDT_Veh_V_ActlEng CAN signal callback (0.01 km/h per LSB, 0xFFFF invalid).
// Fallback only: ignored while live 10 Hz BCM CarSpeedResp is fresh (<= 3 s)
// so calibration differences between VDT and BCM cannot jitter g_can_speed_kmh.
extern "C" void hud_vdt_speed_cb(void *conn, uint16_t raw, void *user)
{
    (void)conn; (void)user;
    if (raw == 0xFFFFu) return;

    const int64_t now = mono_ms();
    const int64_t bcm_ms = g_bcm_speed_ms.load(std::memory_order_acquire);
    if (bcm_ms > 0 && (now - bcm_ms) <= 3000LL) return;

    uint16_t kmh = static_cast<uint16_t>((static_cast<uint32_t>(raw) + 50u) / 100u);
    if (kmh > 300u) kmh = 300u;

    const uint16_t prev = g_can_speed_kmh.exchange(kmh, std::memory_order_acq_rel);
    g_can_speed_ms.store(now, std::memory_order_release);

    static std::atomic<uint32_t> s_cb_count{0};
    const uint32_t n = s_cb_count.fetch_add(1, std::memory_order_relaxed);
    const uint16_t diff = (kmh >= prev) ? static_cast<uint16_t>(kmh - prev)
                                        : static_cast<uint16_t>(prev - kmh);
    if (__builtin_expect(libpatch_is_debug_enabled(), 0) && (n < 3u || diff >= 10u)) {
        LOGD("can_speed: raw=%u -> %u km/h",
             static_cast<unsigned>(raw), static_cast<unsigned>(kmh));
    }

    if (kmh != prev) {
        static std::atomic<int64_t> s_last_vdt_wake_ms{0};
        if (g_splim_active.load(std::memory_order_relaxed)) {
            wake_sender();
        } else {
            const int64_t last_w = s_last_vdt_wake_ms.load(std::memory_order_relaxed);
            if ((now - last_w) >= 200LL) {
                s_last_vdt_wake_ms.store(now, std::memory_order_relaxed);
                wake_sender();
            }
        }
    }
}

// VBS_BCM_CarSpeedResp CAN signal callback (0.01 km/h per LSB with +10000 offset).
// Verified live on-car at 10 Hz continuous via dbus-monitor (10000 = 0 km/h).
extern "C" void hud_bcm_speed_cb(void *conn, uint32_t raw, void *user)
{
    (void)conn; (void)user;
    if (raw < 10000u || raw > 40000u) return;

    uint16_t kmh = static_cast<uint16_t>((raw - 10000u + 50u) / 100u);
    if (kmh > 300u) kmh = 300u;

    const int64_t now = mono_ms();
    const uint16_t prev = g_can_speed_kmh.exchange(kmh, std::memory_order_acq_rel);
    g_bcm_speed_ms.store(now, std::memory_order_release);
    g_can_speed_ms.store(now, std::memory_order_release);

    static std::atomic<uint32_t> s_bcm_cb_count{0};
    const uint32_t n = s_bcm_cb_count.fetch_add(1, std::memory_order_relaxed);
    const uint16_t diff = (kmh >= prev) ? static_cast<uint16_t>(kmh - prev)
                                        : static_cast<uint16_t>(prev - kmh);
    if (__builtin_expect(libpatch_is_debug_enabled(), 0) && (n < 3u || diff >= 10u)) {
        LOGD("bcm_speed: raw=%u -> %u km/h",
             static_cast<unsigned>(raw), static_cast<unsigned>(kmh));
    }

    if (kmh != prev) {
        static std::atomic<int64_t> s_last_bcm_wake_ms{0};
        if (g_splim_active.load(std::memory_order_relaxed)) {
            wake_sender();
        } else {
            const int64_t last_w = s_last_bcm_wake_ms.load(std::memory_order_relaxed);
            if ((now - last_w) >= 200LL) {
                s_last_bcm_wake_ms.store(now, std::memory_order_relaxed);
                wake_sender();
            }
        }
    }
}

// Non-blocking 4-byte datagram to vmhud_bled (@vmhud_can) carrying live CAN speed
// and overspeed state: ['S', over_state (-1/0/1), speed_lo, speed_hi].
// speed_kmh = -1 (0xFFFF) marks unavailable/stale vehicle speed.
static bool send_can_telemetry(int8_t over_state, int16_t speed_kmh)
{
#ifdef __linux__
    static int s_can_fd = -1;
    if (s_can_fd < 0) {
        int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
        if (fd < 0) return false;
        int fl = ::fcntl(fd, F_GETFL, 0);
        if (fl >= 0) (void)::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        int fdfl = ::fcntl(fd, F_GETFD, 0);
        if (fdfl >= 0) (void)::fcntl(fd, F_SETFD, fdfl | FD_CLOEXEC);
        s_can_fd = fd;
    }

    const uint16_t spd_u16 = (speed_kmh >= 0) ? static_cast<uint16_t>(speed_kmh) : 0xFFFFu;
    const uint8_t pkt[4] = {
        static_cast<uint8_t>('S'),
        static_cast<uint8_t>(over_state),
        static_cast<uint8_t>(spd_u16 & 0xFFu),
        static_cast<uint8_t>((spd_u16 >> 8) & 0xFFu),
    };

    struct sockaddr_un addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    const size_t name_len = std::strlen(kCanOverSockName);
    addr.sun_path[0] = '\0';
    std::memcpy(addr.sun_path + 1, kCanOverSockName, name_len);
    const socklen_t addr_len =
        static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + 1 + name_len);
#ifdef MSG_NOSIGNAL
    const int flags = MSG_DONTWAIT | MSG_NOSIGNAL;
#else
    const int flags = MSG_DONTWAIT;
#endif
    const ssize_t sent = ::sendto(s_can_fd, pkt, sizeof(pkt), flags,
                                  reinterpret_cast<const struct sockaddr *>(&addr), addr_len);
    return sent == static_cast<ssize_t>(sizeof(pkt));
#else
    (void)over_state; (void)speed_kmh;
    return false;
#endif
}

struct HudRenderCache {
    bool     valid = false;
    bool     dbg_hijacked = false;
    bool     has_lanes = false;
    uint32_t icon = 0;
    char     folded_road[sizeof(NaviSnapshot::road_name)] = {};
    uint8_t  wire_lanes[8] = {};
};

struct HudLogState {
    bool     valid = false;
    uint32_t icon  = 0;
    uint16_t dist  = 0;
    uint8_t  unit  = 0;
    uint16_t splim = 0;
    uint8_t  sync  = 0;
    char     road[sizeof(NaviSnapshot::road_name)] = {};
    uint8_t  lanes[8] = {};
};
HudLogState g_last_logged_hud = {};

// Helper: snap vs prev → which OEM HUD calls to make. sender_main owns the
// prev/sync_bit/cache state and threads them through. Returns false on a send
// error so the caller can log; the periodic re-assert retries next tick.
bool send_one(const NaviSnapshot &cur,
              const NaviSnapshot &prev,
              uint8_t            &sync_bit,
              uint16_t            splim,
              bool                splim_changed,
              bool                force,
              HudRenderCache     &cache,
              bool                force_sync_bump = false,
              bool               *maneuver_changed_out = nullptr)
{
    // HUD reported absent by GetHUDStatus — drain the snapshot but emit
    // nothing (producers keep updating it regardless).
    if (g_hud_absent.load(std::memory_order_acquire)) return true;

    // Any maneuver-field change (road, turn type/side/number, direct icon, or lanes)
    // must still trigger a SEND so Msg1/Msg2/SetRecommLaneReq stay in sync.
    const bool lanes_changed =
        (std::memcmp(cur.lanes, prev.lanes, sizeof(cur.lanes)) != 0);
    bool maneuver_changed = (std::strncmp(cur.road_name, prev.road_name,
                                          sizeof(cur.road_name)) != 0) ||
                            cur.direct_icon != prev.direct_icon ||
                            cur.turn_event  != prev.turn_event  ||
                            cur.turn_side   != prev.turn_side   ||
                            cur.turn_number != prev.turn_number ||
                            lanes_changed;
    if (maneuver_changed_out) *maneuver_changed_out = maneuver_changed;
    bool distance_changed = maneuver_changed ||
                            cur.distance_dec  != prev.distance_dec  ||
                            cur.distance_unit != prev.distance_unit ||
                            cur.turn_angle    != prev.turn_angle;

    // [KEEPALIVE] `force` = periodic re-assert (re-send the same frame so the
    // cluster ECU doesn't age out the maneuver). Skip only if nothing changed
    // AND this is not a forced re-assert.
    if (!maneuver_changed && !distance_changed && !splim_changed && !force && !force_sync_bump)
        return true;  // nothing to send = OK (not a failure)

    const bool need_send = (distance_changed || splim_changed || force || force_sync_bump);
    if (!need_send) return true;

    // Plain-C OEM wire structs (zero heap alloc on every 2 Hz keepalive push).
    VbsNaviHudDisplay disp = {};
    VbsNaviHudMsg2    msg2 = {};

    const bool debug_now = __builtin_expect(libpatch_is_debug_enabled(), 0);
    const bool recompute_road_icon =
        !cache.valid || maneuver_changed || (cur.turn_angle != prev.turn_angle) ||
        (cache.dbg_hijacked && !debug_now);

    if (maneuver_changed || force_sync_bump) {
        // Per reference: bump 1..7 cyclically so cluster refreshes street-name page.
        sync_bit = static_cast<uint8_t>((sync_bit % 7) + 1);
    }

    if (recompute_road_icon) {
        copy_cstr(cache.folded_road, sizeof(cache.folded_road), cur.road_name);
        hud_translit::fold(cache.folded_road, '?');
        if (cache.folded_road[0] == '\0') {
            cache.folded_road[0] = ' ';
            cache.folded_road[1] = '\0';
        }

        uint32_t icon = 0;
        if (cur.direct_icon != 0) {
            icon = cur.direct_icon;
        } else if (cur.turn_event == 13 /*TURN_ROUNDABOUT_ENTER_AND_EXIT*/) {
            int32_t side_lr = (cur.turn_side == 1) ? 0 : 1;
            icon = roundabout_icon(cur.turn_angle, side_lr);
        } else if (cur.turn_event < 20) {
            int32_t side_idx = static_cast<int32_t>(cur.turn_side) - 1;
            if (side_idx < 0 || side_idx > 2) side_idx = 2;
            icon = kTurnIcons[cur.turn_event][side_idx];
        }

        cache.dbg_hijacked = false;
        if (debug_now && icon == 0 && cur.turn_event != 0) {
            snprintf(cache.folded_road, sizeof(cache.folded_road), "EV=%u S=%u A=%d",
                     static_cast<unsigned>(cur.turn_event),
                     static_cast<unsigned>(cur.turn_side),
                     static_cast<int>(cur.turn_angle));
            if (!maneuver_changed) {
                sync_bit = static_cast<uint8_t>((sync_bit % 7) + 1);
            }
            icon = MazdaIcon::HUD_STRAIGHT;
            cache.dbg_hijacked = true;
        }
        cache.icon = icon;
    } else if (debug_now && cache.icon == 0 && cur.turn_event != 0 && !cache.dbg_hijacked) {
        snprintf(cache.folded_road, sizeof(cache.folded_road), "EV=%u S=%u A=%d",
                 static_cast<unsigned>(cur.turn_event),
                 static_cast<unsigned>(cur.turn_side),
                 static_cast<int>(cur.turn_angle));
        if (!maneuver_changed) {
            sync_bit = static_cast<uint8_t>((sync_bit % 7) + 1);
        }
        cache.icon = MazdaIcon::HUD_STRAIGHT;
        cache.dbg_hijacked = true;
    }

    if (!cache.valid || lanes_changed) {
        bool has_lanes = false;
        for (int i = 0; i < 8; ++i) {
            const uint8_t code = cur.lanes[i];
            if (code != OEM_LANE_NONE) {
                has_lanes = true;
                cache.wire_lanes[i] = oem_lane_glyph(static_cast<OemLaneCode>(code), OEM_LANE_TABLE_A);
            } else {
                cache.wire_lanes[i] = kVbsLaneHidden;
            }
        }
        cache.has_lanes = has_lanes;
    }
    cache.valid = true;

    msg2.guidancePointName = cache.folded_road;
    msg2.syncBit           = sync_bit;

    int32_t draw = cur.distance_dec;
    if (draw < 0)      draw = 0;
    if (draw > 0xFFFF) draw = 0xFFFF;
    disp.nextManeuverInfo  = cache.icon;
    disp.distanceValue     = cache.icon ? static_cast<uint16_t>(draw) : static_cast<uint16_t>(0);
    disp.distanceUnit      = cache.icon ? (cur.distance_unit ? cur.distance_unit
                                                             : static_cast<uint8_t>(1))
                                        : static_cast<uint8_t>(0);
    disp.displaySpeedLimit = splim;
    disp.displaySpeedUnit  = static_cast<uint8_t>(splim ? 1 : 0);
    disp.text_ID3          = sync_bit;

    const bool log_changed =
        !g_last_logged_hud.valid ||
        g_last_logged_hud.icon  != disp.nextManeuverInfo ||
        g_last_logged_hud.dist  != disp.distanceValue ||
        g_last_logged_hud.unit  != disp.distanceUnit ||
        g_last_logged_hud.splim != disp.displaySpeedLimit ||
        g_last_logged_hud.sync  != disp.text_ID3 ||
        std::strncmp(g_last_logged_hud.road, cache.folded_road, sizeof(g_last_logged_hud.road)) != 0 ||
        std::memcmp(g_last_logged_hud.lanes, cur.lanes, sizeof(g_last_logged_hud.lanes)) != 0;

    if (log_changed) {
        LOGV("hud_send: SetHUDDisplayMsgReq icon=%u dist=%u unit=%u splim=%u sync=%u",
             static_cast<unsigned>(disp.nextManeuverInfo),
             static_cast<unsigned>(disp.distanceValue),
             static_cast<unsigned>(disp.distanceUnit),
             static_cast<unsigned>(disp.displaySpeedLimit),
             static_cast<unsigned>(disp.text_ID3));
    }
    int rc = VBS_NAVI_SetHUDDisplayMsgReq(g_conn, &disp, nullptr, nullptr, nullptr);
    if (rc != 0) {
        g_last_logged_hud.valid = false;
        LOGE("hud_send: SetHUDDisplayMsgReq failed rc=%d", rc);
        return false;
    }

    if (log_changed) {
        LOGV("hud_send: SetHUD_Display_Msg2 road=\"%s\" sync=%u",
             cache.folded_road, static_cast<unsigned>(msg2.syncBit));
    }
    rc = VBS_NAVI_TMC_SetHUD_Display_Msg2(g_conn, &msg2, nullptr, nullptr, nullptr);
    if (rc != 0) {
        g_last_logged_hud.valid = false;
        LOGE("hud_send: SetHUD_Display_Msg2 failed rc=%d", rc);
        return false;
    }

    if (lanes_changed || ((force || force_sync_bump) && cache.has_lanes)) {
        const uint8_t *lane_data  = cache.wire_lanes;
        const uint32_t lane_count = sizeof(cache.wire_lanes);
        int lrc = VBS_NAVI_SetRecommLaneReq(g_conn, &lane_data, &lane_count,
                                            nullptr, nullptr);
        if (log_changed || lrc != 0) {
            LOGV("hud_send: SetRecommLaneReq sync=%u [%u %u %u %u %u %u %u %u] rc=%d",
                 static_cast<unsigned>(sync_bit),
                 cache.wire_lanes[0], cache.wire_lanes[1], cache.wire_lanes[2], cache.wire_lanes[3],
                 cache.wire_lanes[4], cache.wire_lanes[5], cache.wire_lanes[6], cache.wire_lanes[7], lrc);
        }
        if (lrc != 0) {
            LOGE("hud_send: SetRecommLaneReq failed rc=%d", lrc);
            if (lanes_changed && !cache.has_lanes) {
                g_last_logged_hud.valid = false;
                return false;
            }
        }
    }

    if (log_changed) {
        g_last_logged_hud.valid = true;
        g_last_logged_hud.icon  = disp.nextManeuverInfo;
        g_last_logged_hud.dist  = disp.distanceValue;
        g_last_logged_hud.unit  = disp.distanceUnit;
        g_last_logged_hud.splim = disp.displaySpeedLimit;
        g_last_logged_hud.sync  = disp.text_ID3;
        copy_cstr(g_last_logged_hud.road, sizeof(g_last_logged_hud.road), cache.folded_road);
        std::memcpy(g_last_logged_hud.lanes, cur.lanes, sizeof(g_last_logged_hud.lanes));
    }
    return true;
}

// Push a blank maneuver frame + blank street strip to WIPE the HUD.
bool send_clear(uint8_t &sync_bit, HudRenderCache &cache)
{
    if (g_conn == nullptr) return false;
    if (g_hud_absent.load(std::memory_order_acquire)) return true;   // no HUD -> nothing to wipe

    VbsNaviHudDisplay disp = {};                 // all-zero -> blank maneuver/distance/splim
    int rc = VBS_NAVI_SetHUDDisplayMsgReq(g_conn, &disp, nullptr, nullptr, nullptr);
    if (rc != 0) { LOGE("hud_send: clear Msg1 failed rc=%d", rc); return false; }

    sync_bit = static_cast<uint8_t>((sync_bit % 7) + 1);   // bump -> cluster re-pages the strip
    VbsNaviHudMsg2 msg2 = {};
    const char *blank = " ";                     // empty -> ECU draws garbage; a space = clean blank
    msg2.guidancePointName = blank;
    msg2.syncBit           = sync_bit;
    rc = VBS_NAVI_TMC_SetHUD_Display_Msg2(g_conn, &msg2, nullptr, nullptr, nullptr);
    if (rc != 0) { LOGE("hud_send: clear Msg2 failed rc=%d", rc); return false; }

    static const uint8_t kClearLanes[8] = {
        kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden,
        kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden,
    };
    const uint8_t *lane_data  = kClearLanes;
    const uint32_t lane_count = sizeof(kClearLanes);
    (void)VBS_NAVI_SetRecommLaneReq(g_conn, &lane_data, &lane_count, nullptr, nullptr);

    cache.valid = false;
    g_last_logged_hud.valid = false;
    LOGD("hud_send: HUD cleared (blank maneuver + street + lanes)");
    return true;
}

// Bring up the OEM service-bus connection. Runs ON the sender thread so
// session start stays cheap. Creates+connects the libjcidbus connection
// (which disables exit-on-disconnect), starts its worker, fires a one-shot
// fail-open HUD-presence probe. Returns true once the connection is up.
bool sender_setup()
{
    if (g_stop.load(std::memory_order_relaxed)) return false;

    g_conn = JCIDBUS_conn_create(reinterpret_cast<void *>(&hud_dbus_error_cb), 0);
    if (g_conn == nullptr) {
        LOGC("hud sender: JCIDBUS_conn_create failed (OEM symbols unavailable?) "
             "— no HUD this session");
        return false;
    }

    LOGD("hud sender: connecting to service bus as %s", kBusName);
    if (JCIDBUS_conn_connect(g_conn, kBusName, kJciServiceBus, nullptr) == 0) {
        LOGE("hud sender: JCIDBUS_conn_connect failed — no HUD this session");
        JCIDBUS_conn_free(g_conn);
        g_conn = nullptr;
        return false;
    }

    JCIDBUS_worker_start(g_conn);
    LOGD("hud sender: service bus connected, worker started");

    if (g_stop.load(std::memory_order_relaxed)) return false;

    VBS_NAVI_GetHUDStatus(g_conn, reinterpret_cast<void *>(&hud_status_cb), nullptr);
    LOGD("hud sender: HUD-status probe sent (sending enabled, fail-open)");

    int brc = VBS_BCM_CarSpeedResp_enable(g_conn, 1, &hud_bcm_speed_cb, nullptr);
    LOGD("hud sender: BCM CarSpeedResp subscribe rc=%d", brc);

    int vrc = VBS_VDT_Veh_V_ActlEng_enable(g_conn, 1, &hud_vdt_speed_cb, nullptr);
    LOGD("hud sender: VDT Veh_V_ActlEng subscribe rc=%d", vrc);
    return true;
}

// Clear the HUD and release the OEM connection. Runs on the sender thread as
// it winds down (it owns the connection). Safe when setup never completed
// (NULL g_conn skips everything). CLEAN teardown — the thing the old dbus-c++
// dispatcher never did (it was left polling a dead socket). No leak needed.
void sender_teardown()
{
    if (g_conn == nullptr) return;

    if (!g_hud_absent.load(std::memory_order_acquire)) {
        VbsNaviHudDisplay clear = {};   // all fields zero -> blank the HUD
        int rc = VBS_NAVI_SetHUDDisplayMsgReq(g_conn, &clear, nullptr, nullptr, nullptr);
        if (rc != 0) LOGE("hud sender: clear-frame send failed rc=%d", rc);
        else         LOGD("hud sender: sent HUD clear frame");
        static const uint8_t kClearLanes[8] = {
            kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden,
            kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden, kVbsLaneHidden,
        };
        const uint8_t *lane_data  = kClearLanes;
        const uint32_t lane_count = sizeof(kClearLanes);
        (void)VBS_NAVI_SetRecommLaneReq(g_conn, &lane_data, &lane_count, nullptr, nullptr);
        usleep(50 * 1000);   // let the worker flush the clear before we stop it
    }

    (void)VBS_BCM_CarSpeedResp_enable(g_conn, 0, nullptr, nullptr);
    (void)VBS_VDT_Veh_V_ActlEng_enable(g_conn, 0, nullptr, nullptr);
    JCIDBUS_worker_stop(g_conn);
    JCIDBUS_conn_disconnect(g_conn);
    JCIDBUS_conn_free(g_conn);
    g_conn = nullptr;
    LOGD("hud sender: worker stopped, connection freed");
}

// Open and bind the abstract AF_UNIX SOCK_DGRAM socket (\0vmhud_hud) used by
// splim_seriald to wake us in <1 ms whenever SPLIM/OVER/NEXTSPLIM/NAV changes.
// Returns fd >= 0 on success, or -1 (caller falls back to 500 ms polling).
static int open_wake_socket()
{
#ifdef __linux__
    int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    int fl = ::fcntl(fd, F_GETFL, 0);
    if (fl >= 0) (void)::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int fdfl = ::fcntl(fd, F_GETFD, 0);
    if (fdfl >= 0) (void)::fcntl(fd, F_SETFD, fdfl | FD_CLOEXEC);

    struct sockaddr_un addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    const size_t name_len = std::strlen(kHudWakeSockName);
    addr.sun_path[0] = '\0';
    std::memcpy(addr.sun_path + 1, kHudWakeSockName, name_len);
    const socklen_t addr_len =
        static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + 1 + name_len);

    if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), addr_len) != 0) {
        LOGW("hud ticker: bind(@%s) failed errno=%d — falling back to 500ms poll",
             kHudWakeSockName, errno);
        ::close(fd);
        return -1;
    }
    LOGD("hud ticker: listening on abstract @%s for <1ms splim/nav wakeups", kHudWakeSockName);
    return fd;
#else
    return -1;
#endif
}

// Decode a validated binary VmhudIpcPacket directly into the cached HUD fields.
struct VmhudIpcInbox {
    bool           has_pkt = false;
    bool           legacy_wake = false;
    int64_t        last_pkt_ms = 0;
    VmhudIpcPacket pkt = {};
};

static void apply_ipc_packet(const VmhudIpcPacket &p,
                             uint16_t &cached_splim,
                             bool &cached_over,
                             uint8_t &cached_over_tol,
                             bool &cached_has_inc,
                             hud_next_splim::IncomingAlert &cached_inc_alert,
                             bool &cached_has_vmnav,
                             NaviSnapshot &cached_vmnav,
                             bool &cached_has_vmlane,
                             uint8_t cached_vmlane[8])
{
    cached_splim    = p.splim;
    cached_over     = (cached_splim != 0u) && ((p.flags & VMHUD_IPC_FLAG_OVER) != 0u);
    cached_over_tol = (p.over_tol <= 20u) ? p.over_tol : 0u;

    if ((p.flags & VMHUD_IPC_FLAG_NEXT) != 0u &&
        p.next_id != 0u && p.next_limit >= 5u && p.next_limit <= 200u) {
        cached_has_inc = true;
        cached_inc_alert.id     = p.next_id;
        cached_inc_alert.limit  = p.next_limit;
        cached_inc_alert.dist_m = p.next_dist_m;
    } else {
        cached_has_inc = false;
    }

    if ((p.flags & VMHUD_IPC_FLAG_NAV) != 0u && p.nav_icon >= 1u && p.nav_icon <= 60u) {
        cached_has_vmnav = true;
        std::memset(&cached_vmnav, 0, sizeof(cached_vmnav));
        cached_vmnav.direct_icon = p.nav_icon;
        if (p.nav_dist_m < 1000u) {
            cached_vmnav.distance_dec  = static_cast<int32_t>(p.nav_dist_m * 10u);
            cached_vmnav.distance_unit = 1;  // METERS
        } else {
            cached_vmnav.distance_dec  = static_cast<int32_t>(p.nav_dist_m / 100u);
            cached_vmnav.distance_unit = 3;  // KILOMETERS
        }
        const size_t rlen = (p.road_len <= VMHUD_IPC_MAX_ROAD) ? p.road_len : VMHUD_IPC_MAX_ROAD;
        if (rlen > 0u) {
            const size_t cap = sizeof(cached_vmnav.road_name) - 1u;
            const size_t n = (rlen < cap) ? rlen : cap;
            std::memcpy(cached_vmnav.road_name, p.road, n);
            cached_vmnav.road_name[n] = '\0';
        }
    } else {
        cached_has_vmnav = false;
    }

    bool any_lane = false;
    if ((p.flags & VMHUD_IPC_FLAG_LANE) != 0u) {
        for (int i = 0; i < 8; ++i) {
            cached_vmlane[i] = p.lanes[i];
            if (p.lanes[i] != 0u) any_lane = true;
        }
    } else {
        std::memset(cached_vmlane, 0, 8u);
    }
    cached_has_vmlane = any_lane;
}

// Drain the abstract @vmhud_hud socket (binary VmhudIpcPacket or 1-byte control).
static bool drain_wake_socket(int wake_fd, VmhudIpcInbox &inbox)
{
    bool telemetry_wake = false;
    if (wake_fd < 0) return false;
    uint8_t buf[256];
    ssize_t rn;
    while ((rn = ::recv(wake_fd, buf, sizeof(buf), MSG_DONTWAIT)) > 0) {
        if (rn == static_cast<ssize_t>(sizeof(VmhudIpcPacket)) &&
            vmhud_ipc_validate(buf, static_cast<size_t>(rn))) {
            std::memcpy(&inbox.pkt, buf, sizeof(VmhudIpcPacket));
            inbox.has_pkt = true;
            inbox.last_pkt_ms = mono_ms();
            telemetry_wake = true;
            continue;
        }
        for (ssize_t i = 0; i < rn; ++i) {
            if (buf[i] == 'D') {
                libpatch_set_runtime_debug(true);
                LOGD("=== runtime debug ENABLED ===");
            } else if (buf[i] == 'd') {
                libpatch_set_runtime_debug(false);
                carplay_truncate_log();
            } else {
                inbox.legacy_wake = true;
                telemetry_wake = true;
            }
        }
    }
    if (telemetry_wake) {
        g_splim_ipc_seen.store(true, std::memory_order_relaxed);
    }
    return telemetry_wake;
}

static void drain_wake_pipe(int read_fd)
{
    if (read_fd < 0) return;
    char drain[32];
    while (::read(read_fd, drain, sizeof(drain)) > 0) {
    }
}

void *sender_main(void *)
{
    // All D-Bus bring-up on this thread -> session start is never blocked.
    if (!sender_setup()) {
        sender_teardown();
        LOGD("hud sender: setup did not complete; thread exiting");
        return nullptr;
    }
    g_active.store(true, std::memory_order_release);
    LOGD("hud sender: HUD plumbing ready (OEM transport)");

    // Open @vmhud_hud directly on the sender thread (eliminates the separate
    // splim_ticker_main thread, its 256 KiB stack, and the extra condvar hop).
    int  wake_fd = open_wake_socket();
    bool poll_pipe = (g_wake_pipe[0] >= 0);

    // [VIETMAP-BLE] Auto-launch splim_seriald (ESP32 CDC "SPLIM" → /tmp/splim,
    // "NAV" → /tmp/vmnav) unless on-CMU BLE (vmhud_bled) is enabled. Clear
    // LD_PRELOAD/LD_LIBRARY_PATH so the child daemon never maps libpatch-blmjcicarplay.so.
    {
        const bool on_cmu_ble =
            (::access("/data_persist/vmhud-ble/enable-auto", F_OK) == 0) ||
            (::access("/tmp/vmhud-ble/waa-coexist.ready", F_OK) == 0);
        if (on_cmu_ble) {
            LOGD("hud sender: on-CMU BLE active — skipping splim_seriald auto-launch");
        } else {
            (void)system("LD_PRELOAD= LD_LIBRARY_PATH= pgrep splim_seriald >/dev/null 2>&1 || "
                         "LD_PRELOAD= LD_LIBRARY_PATH= pgrep vmhud_bled >/dev/null 2>&1 || "
                         "LD_PRELOAD= LD_LIBRARY_PATH= setsid sh /data_persist/splim_seriald_start.sh >/dev/null 2>&1 &");
        }
    }

    NaviSnapshot   prev = {};
    HudRenderCache render_cache = {};
    uint8_t        sync_bit = 0;
    uint32_t       last_processed = 0;
    uint16_t       prev_splim = 0;
    bool           prev_over = false;
    bool           prev_vmnav = false;
    bool           pending_restore = false;
    bool           ipc_woke = false;
    bool           ipc_binary_active = false;
    VmhudIpcInbox  ipc_inbox = {};
    int64_t        last_ipc_pkt_ms = 0;
    constexpr int64_t kRoadRebumpDelayMs    = 1500LL;
    constexpr int64_t kRoadPeriodicRebumpMs = 5000LL;
    constexpr int64_t kRoadGlitchRebumpMs   = 800LL;
    int64_t        road_rebump_due_ms = 0;
    bool           keepalive_due = false;
    int64_t        next_keepalive_ms = mono_ms() + 500LL;
    int64_t        last_file_poll_ms = 0;
    uint16_t       cached_splim = 0;
    bool           cached_over = false;
    uint8_t        cached_over_tol = 0;
    bool           can_over_active = false;
    bool           can_over = false;
    int64_t        can_over_clear_since_ms = 0;
    constexpr int64_t kCanOverClearHoldMs = 1500LL;
    int8_t         last_sent_can_over = -2;
    int16_t        last_sent_can_kmh = -2;
    int64_t        last_can_tx_ms = 0;
    bool           cached_has_inc = false;
    hud_next_splim::IncomingAlert cached_inc_alert = {};
    bool           cached_has_vmnav = false;
    NaviSnapshot   cached_vmnav = {};
    bool           cached_has_vmlane = false;
    uint8_t        cached_vmlane[8] = {};
    hud_next_splim::AlertController next_ctrl;

    // [NAV-END] Fresh bring-up: if no route is active (neither CarPlay iAP2 nor
    // VietMap BLE), wipe any maneuver the cluster ECU retained from a previous
    // session / cold boot.
    NaviSnapshot init_vmnav = {};
    if (!g_have_guidance.load(std::memory_order_relaxed) && !read_vmnav(init_vmnav)) {
        if (send_clear(sync_bit, render_cache))
            LOGD("hud sender: startup HUD clear (no active route)");
    }

    while (!g_stop.load(std::memory_order_relaxed)) {
      try {  // [STABILITY] no exception may escape this thread (std::terminate -> SIGABRT -> reboot)
        // Seqlock read of g_snapshot. Consistent iff seq is even before AND
        // after the memcpy AND they match. Retry on tear.
        NaviSnapshot snap;
        uint32_t s1, s2;
        for (;;) {
            s1 = g_seq.load(std::memory_order_acquire);
            if (s1 & 1u) { sched_yield(); continue; }
            std::memcpy(&snap, &g_snapshot, sizeof(snap));
            std::atomic_thread_fence(std::memory_order_acquire);
            s2 = g_seq.load(std::memory_order_relaxed);
            if (s1 == s2) break;
        }

        const int64_t now_ms = mono_ms();
        if (ipc_inbox.has_pkt) {
            ipc_inbox.has_pkt = false;
            ipc_inbox.legacy_wake = false;
            if (!ipc_binary_active) {
                // Re-sync current CAN speed & overspeed state if vmhud_bled just came up or restarted.
                last_sent_can_over = -2;
                last_sent_can_kmh = -2;
            }
            ipc_binary_active = true;
            last_ipc_pkt_ms = ipc_inbox.last_pkt_ms;
            apply_ipc_packet(ipc_inbox.pkt, cached_splim, cached_over, cached_over_tol,
                             cached_has_inc, cached_inc_alert,
                             cached_has_vmnav, cached_vmnav,
                             cached_has_vmlane, cached_vmlane);
            ipc_woke = false;
        } else if (ipc_binary_active) {
            const int64_t age_ms = now_ms - last_ipc_pkt_ms;
            if (age_ms > 8000LL || ipc_inbox.legacy_wake) {
                ipc_binary_active = false;
                cached_splim = 0;
                cached_over = false;
                cached_has_inc = false;
                cached_has_vmnav = false;
                cached_has_vmlane = false;
                std::memset(cached_vmlane, 0, sizeof(cached_vmlane));
                last_file_poll_ms = 0;
            } else if (age_ms > 6000LL) {
                cached_over = false;
                cached_has_vmnav = false;
                cached_has_vmlane = false;
                std::memset(cached_vmlane, 0, sizeof(cached_vmlane));
            }
        }

        if (!ipc_binary_active) {
            // Once legacy event-driven wakeups are active, only re-poll /tmp/*
            // every 2 s in steady state for staleness expiry (75% fewer file syscalls);
            // any real change wakes us immediately via ipc_woke (<1 ms).
            const int64_t poll_interval_ms =
                g_splim_ipc_seen.load(std::memory_order_relaxed) ? 2000LL : 500LL;
            const bool should_poll_files =
                ipc_woke || ipc_inbox.legacy_wake || (last_file_poll_ms == 0) ||
                ((now_ms - last_file_poll_ms) >= poll_interval_ms);
            ipc_woke = false;
            ipc_inbox.legacy_wake = false;

            if (should_poll_files) {
                last_file_poll_ms = now_ms;
                cached_splim = read_splim();
                cached_over = (cached_splim != 0 && read_over());
                cached_has_inc = read_vmnextsplim(cached_inc_alert);
                cached_has_vmnav = (!g_have_guidance.load(std::memory_order_acquire) &&
                                    read_vmnav(cached_vmnav));
                cached_has_vmlane = read_vmlane(cached_vmlane);
            }
        }

        uint16_t splim = cached_splim;
        bool splim_changed = (splim != prev_splim);
        const bool splim_ok = (splim >= 5 && splim <= 200);
        g_splim_active.store(splim_ok, std::memory_order_relaxed);

        const int64_t can_ms = g_can_speed_ms.load(std::memory_order_acquire);
        const bool can_fresh = (can_ms > 0) && ((now_ms - can_ms) <= 3000LL);
        bool over = cached_over;
        if (can_fresh) {
            const uint16_t can_kmh = g_can_speed_kmh.load(std::memory_order_acquire);
            if (splim_ok) {
                if (!can_over) {
                    can_over_clear_since_ms = 0;
                    can_over = (can_kmh > static_cast<uint16_t>(splim + cached_over_tol));
                } else if (cached_over_tol > 0u) {
                    can_over_clear_since_ms = 0;
                    can_over = (can_kmh > splim);
                } else if (can_kmh > splim) {
                    can_over_clear_since_ms = 0;
                } else if (can_kmh < splim) {
                    can_over_clear_since_ms = 0;
                    can_over = false;
                } else {
                    // can_kmh == splim with over_tol == 0: hold briefly before clearing so
                    // 10 Hz BCM rounding at splim+0.50 km/h never flaps HUD / BLE alerts.
                    if (can_over_clear_since_ms == 0) {
                        can_over_clear_since_ms = now_ms;
                    } else if ((now_ms - can_over_clear_since_ms) >= kCanOverClearHoldMs) {
                        can_over_clear_since_ms = 0;
                        can_over = false;
                    }
                }
                can_over_active = true;
                over = can_over;
            } else {
                can_over = false;
                can_over_clear_since_ms = 0;
                can_over_active = false;
            }
            const int8_t over_state = splim_ok ? (can_over ? 1 : 0) : -1;
            const int16_t spd_s16 = static_cast<int16_t>(can_kmh);
            const bool over_tx_changed = (over_state != last_sent_can_over);
            const bool spd_keepalive = (now_ms - last_can_tx_ms) >= 2000LL;
            const bool spd_tx_due =
                ((spd_s16 != last_sent_can_kmh) && ((now_ms - last_can_tx_ms) >= 200LL)) ||
                spd_keepalive;
            if ((over_tx_changed || spd_tx_due) && send_can_telemetry(over_state, spd_s16)) {
                last_sent_can_over = over_state;
                last_sent_can_kmh = spd_s16;
                last_can_tx_ms = now_ms;
            }
        } else {
            can_over = false;
            can_over_clear_since_ms = 0;
            if (can_over_active || last_sent_can_over != -1 || last_sent_can_kmh >= 0) {
                if (send_can_telemetry(-1, -1)) {
                    last_sent_can_over = -1;
                    last_sent_can_kmh = -1;
                    last_can_tx_ms = now_ms;
                } else {
                    last_sent_can_over = -2;
                    last_sent_can_kmh = -2;
                }
                can_over_active = false;
            }
            over = cached_over;
        }
        const bool over_changed = (over != prev_over);
        const uint16_t painted = splim;

        static const NaviSnapshot kBlankSnap = {};

        // Process explicit clear requests FIRST so a clear isn't preceded by a
        // redundant maneuver send on the same wake.
        bool full_req = g_fullclear_req.exchange(false, std::memory_order_acquire);
        bool nav_req  = g_clear_req.exchange(false, std::memory_order_acquire);
        if (full_req) {
            LOGD("hud: CarPlay session gone -> full HUD wipe (incl sign)");
            next_ctrl.on_full_clear();
            pending_restore = false;
            road_rebump_due_ms = 0;
            ipc_binary_active = false;
            last_file_poll_ms = 0;
            cached_splim = 0;
            cached_over = false;
            can_over = false;
            can_over_clear_since_ms = 0;
            if (can_over_active || last_sent_can_over != -1) {
                const int16_t spd_s16 = can_fresh ? static_cast<int16_t>(g_can_speed_kmh.load(std::memory_order_acquire)) : -1;
                if (send_can_telemetry(-1, spd_s16)) {
                    last_sent_can_over = -1;
                    last_sent_can_kmh = spd_s16;
                    last_can_tx_ms = now_ms;
                } else {
                    last_sent_can_over = -2;
                    last_sent_can_kmh = -2;
                }
                can_over_active = false;
            }
            g_splim_active.store(false, std::memory_order_relaxed);
            cached_has_inc = false;
            cached_has_vmnav = false;
            cached_has_vmlane = false;
            std::memset(cached_vmlane, 0, sizeof(cached_vmlane));
            if (send_clear(sync_bit, render_cache)) {
                g_have_guidance.store(false, std::memory_order_relaxed);
                prev           = {};
                prev_splim     = 0;
                prev_over      = false;
                prev_vmnav     = false;
                last_processed = g_seq.load(std::memory_order_acquire);
                nav_request_reset();
            }
        } else {
            const hud_next_splim::IncomingAlert &inc_alert = cached_inc_alert;
            const bool has_inc = cached_has_inc;
            bool cp_guiding = g_have_guidance.load(std::memory_order_acquire);
            const bool was_cp_guiding = cp_guiding;

            if (nav_req) {
                g_have_guidance.store(false, std::memory_order_relaxed);
                cp_guiding = false;
                nav_request_reset();
                last_processed = g_seq.load(std::memory_order_acquire);
            }

            const hud_next_splim::StepResult ns =
                next_ctrl.step(now_ms, has_inc ? &inc_alert : nullptr, cp_guiding);

            if (ns.just_ended) {
                pending_restore = true;
                LOGD("hud: next-speed-limit 10s alert finished -> restoring queued HUD state");
            }

            bool run_nav_clear = false;
            if (nav_req) {
                run_nav_clear = next_ctrl.on_nav_clear();
            }
            if (ns.run_deferred_clear) {
                run_nav_clear = true;
            }

            if (ns.active) {
                road_rebump_due_ms = 0;
                if (s2 != last_processed) {
                    last_processed = s2;
                    next_ctrl.on_nav_update();
                }
                NaviSnapshot alert_snap;
                make_next_splim_snap(next_ctrl.dist_m(), alert_snap);
                if (cached_has_vmlane) {
                    std::memcpy(alert_snap.lanes, cached_vmlane, sizeof(alert_snap.lanes));
                }
                const bool alert_lanes_changed =
                    (std::memcmp(alert_snap.lanes, prev.lanes, sizeof(prev.lanes)) != 0);
                if (ns.changed || over_changed || (over && splim_changed) || alert_lanes_changed || keepalive_due) {
                    const uint16_t eff_splim = over ? splim : next_ctrl.limit();
                    if (over) {
                        apply_overspeed_snap(alert_snap);
                    }
                    if (ns.changed) {
                        LOGD("hud: next-speed-limit alert -> %u km/h dist=%u m (10s hold)",
                             static_cast<unsigned>(next_ctrl.limit()),
                             static_cast<unsigned>(next_ctrl.dist_m()));
                    }
                    if (send_one(alert_snap, prev, sync_bit,
                                 /*splim=*/eff_splim,
                                 /*splim_changed=*/ns.changed || over_changed || (eff_splim != prev_splim),
                                 /*force=*/true, render_cache)) {
                        prev            = alert_snap;
                        prev_splim      = eff_splim;
                        prev_over       = over;
                        prev_vmnav      = false;
                        pending_restore = false;
                    }
                }
            } else if (run_nav_clear) {
                NaviSnapshot vmnav_snap;
                bool have_vmnav_handover = false;
                if (ipc_binary_active && cached_has_vmnav) {
                    vmnav_snap = cached_vmnav;
                    if (cached_has_vmlane) {
                        std::memcpy(vmnav_snap.lanes, cached_vmlane, sizeof(vmnav_snap.lanes));
                    }
                    have_vmnav_handover = true;
                } else if (!ipc_binary_active && read_vmnav(vmnav_snap)) {
                    cached_vmnav = vmnav_snap;
                    cached_has_vmnav = true;
                    if (read_vmlane(cached_vmlane)) {
                        cached_has_vmlane = true;
                        std::memcpy(vmnav_snap.lanes, cached_vmlane, sizeof(vmnav_snap.lanes));
                    } else {
                        cached_has_vmlane = false;
                        std::memset(cached_vmlane, 0, sizeof(cached_vmlane));
                    }
                    have_vmnav_handover = true;
                }
                if (have_vmnav_handover) {
                    if (over) {
                        apply_overspeed_snap(vmnav_snap);
                    }
                    const bool handover_needed =
                        was_cp_guiding || !prev_vmnav || splim_changed || over_changed || pending_restore ||
                        vmnav_snap.direct_icon   != prev.direct_icon   ||
                        vmnav_snap.distance_dec  != prev.distance_dec  ||
                        vmnav_snap.distance_unit != prev.distance_unit ||
                        std::memcmp(vmnav_snap.lanes, prev.lanes, sizeof(prev.lanes)) != 0 ||
                        std::strncmp(vmnav_snap.road_name, prev.road_name, sizeof(prev.road_name)) != 0;
                    if (handover_needed) {
                        LOGD("hud: CarPlay iAP2 TBT off -> keeping VietMap BLE nav");
                        bool maneuver_changed = false;
                        if (send_one(vmnav_snap, prev, sync_bit, painted,
                                     splim_changed || over_changed || pending_restore,
                                     /*force=*/true, render_cache,
                                     /*force_sync_bump=*/false, &maneuver_changed)) {
                            prev            = vmnav_snap;
                            prev_splim      = splim;
                            prev_over       = over;
                            prev_vmnav      = true;
                            pending_restore = false;
                            if (maneuver_changed) {
                                road_rebump_due_ms =
                                    (render_cache.icon != 0 && has_visible_road(render_cache.folded_road))
                                        ? (now_ms + kRoadRebumpDelayMs)
                                        : 0;
                            }
                        }
                    } else if (render_cache.icon != 0 && has_visible_road(render_cache.folded_road)) {
                        const int64_t glitch_due = now_ms + kRoadGlitchRebumpMs;
                        if (road_rebump_due_ms == 0 || glitch_due < road_rebump_due_ms) {
                            road_rebump_due_ms = glitch_due;
                        }
                    }
                } else {
                    road_rebump_due_ms = 0;
                    LOGD("hud: CarPlay TBT off (still connected) -> maneuver off, keep sign");
                    if (splim > 0 || cached_has_vmlane) {
                        NaviSnapshot idle_snap = kBlankSnap;
                        if (cached_has_vmlane) {
                            std::memcpy(idle_snap.lanes, cached_vmlane, sizeof(idle_snap.lanes));
                            idle_snap.direct_icon   = MazdaIcon::HUD_STRAIGHT;
                            idle_snap.distance_dec  = 0;
                            idle_snap.distance_unit = 1;  // METERS
                        }
                        if (over) {
                            apply_overspeed_snap(idle_snap);
                        }
                        if (send_one(idle_snap, prev, sync_bit, painted,
                                     /*splim_changed=*/true, /*force=*/true, render_cache)) {
                            prev            = idle_snap;
                            prev_splim      = splim;
                            prev_over       = over;
                            prev_vmnav      = false;
                            pending_restore = false;
                        }
                    } else if (send_clear(sync_bit, render_cache)) {
                        prev            = {};
                        prev_splim      = 0;
                        prev_over       = false;
                        prev_vmnav      = false;
                        pending_restore = false;
                    }
                }
            } else {
                const bool using_vmnav = (!cp_guiding && cached_has_vmnav);
                NaviSnapshot curSnap =
                    cp_guiding  ? snap :
                    using_vmnav ? cached_vmnav : kBlankSnap;
                if (cached_has_vmlane) {
                    std::memcpy(curSnap.lanes, cached_vmlane, sizeof(curSnap.lanes));
                    if (!cp_guiding && !using_vmnav &&
                        curSnap.direct_icon == 0 && curSnap.turn_event == 0) {
                        curSnap.direct_icon   = MazdaIcon::HUD_STRAIGHT;
                        curSnap.distance_dec  = 0;
                        curSnap.distance_unit = 1;  // METERS
                    }
                }
                if (over) {
                    apply_overspeed_snap(curSnap);
                }

                const bool vmnav_ended = (prev_vmnav && !using_vmnav && !cp_guiding);
                const bool vmlane_changed =
                    (std::memcmp(curSnap.lanes, prev.lanes, sizeof(prev.lanes)) != 0);
                const bool vmnav_changed =
                    (!cp_guiding) &&
                    (using_vmnav != prev_vmnav ||
                     (using_vmnav &&
                      (curSnap.direct_icon   != prev.direct_icon   ||
                       curSnap.distance_dec  != prev.distance_dec  ||
                       curSnap.distance_unit != prev.distance_unit ||
                       std::memcmp(curSnap.lanes, prev.lanes, sizeof(prev.lanes)) != 0 ||
                       std::strncmp(curSnap.road_name, prev.road_name, sizeof(prev.road_name)) != 0)));
                const bool rebump_now =
                    (road_rebump_due_ms != 0 && now_ms >= road_rebump_due_ms && (cp_guiding || using_vmnav));

                if ((pending_restore && !cp_guiding && !using_vmnav) || vmnav_ended) {
                    road_rebump_due_ms = 0;
                    if (vmnav_ended) {
                        LOGD("hud: VietMap BLE nav ended -> maneuver off (splim=%u)",
                             static_cast<unsigned>(splim));
                    }
                    if (splim > 0 || cached_has_vmlane) {
                        if (send_one(curSnap, prev, sync_bit, painted,
                                     /*splim_changed=*/true, /*force=*/true, render_cache)) {
                            prev            = curSnap;
                            prev_splim      = splim;
                            prev_over       = over;
                            prev_vmnav      = false;
                            last_processed  = s2;
                            pending_restore = false;
                        }
                    } else if (send_clear(sync_bit, render_cache)) {
                        prev            = {};
                        prev_splim      = 0;
                        prev_over       = false;
                        prev_vmnav      = false;
                        last_processed  = s2;
                        pending_restore = false;
                    }
                } else if (pending_restore || over_changed || s2 != last_processed || splim_changed || vmnav_changed || vmlane_changed) {
                    if (!cp_guiding && !using_vmnav && splim == 0 && !cached_has_vmlane) {
                        road_rebump_due_ms = 0;
                        if (send_clear(sync_bit, render_cache)) {
                            prev            = {};
                            prev_splim      = 0;
                            prev_over       = false;
                            prev_vmnav      = false;
                            last_processed  = s2;
                            pending_restore = false;
                        }
                    } else {
                        bool maneuver_changed = false;
                        if (send_one(curSnap, prev, sync_bit, painted,
                                     splim_changed || over_changed || pending_restore,
                                     /*force=*/pending_restore || over_changed || rebump_now,
                                     render_cache, /*force_sync_bump=*/rebump_now,
                                     &maneuver_changed)) {
                            prev            = curSnap;
                            prev_splim      = splim;
                            prev_over       = over;
                            prev_vmnav      = using_vmnav;
                            last_processed  = s2;
                            pending_restore = false;
                            if (maneuver_changed) {
                                road_rebump_due_ms =
                                    (render_cache.icon != 0 && has_visible_road(render_cache.folded_road))
                                        ? (now_ms + kRoadRebumpDelayMs)
                                        : 0;
                            } else if (rebump_now) {
                                road_rebump_due_ms =
                                    (render_cache.icon != 0 && has_visible_road(render_cache.folded_road))
                                        ? (now_ms + kRoadPeriodicRebumpMs)
                                        : 0;
                            }
                        }
                    }
                } else if ((cp_guiding || using_vmnav || prev_splim != 0 || cached_has_vmlane) && (keepalive_due || rebump_now)) {
                    if (send_one(prev, prev, sync_bit, painted, false,
                                 /*force=*/true, render_cache,
                                 /*force_sync_bump=*/rebump_now) &&
                        rebump_now) {
                        road_rebump_due_ms =
                            (render_cache.icon != 0 && has_visible_road(render_cache.folded_road))
                                ? (now_ms + kRoadPeriodicRebumpMs)
                                : 0;
                    }
                }
            }
        }
        keepalive_due = false;

        if (g_stop.load(std::memory_order_relaxed)) break;

        // If another CarPlay snapshot/clear arrived while sending, don't block.
        const bool work_pending =
            g_clear_req.load(std::memory_order_acquire) ||
            g_fullclear_req.load(std::memory_order_acquire) ||
            (g_seq.load(std::memory_order_acquire) != last_processed);

        int wait_ms = 0;
        if (!work_pending) {
            const int64_t tnow = mono_ms();
            int64_t rem = next_keepalive_ms - tnow;
            if (rem < 0) rem = 0;
            if (rem > 500) rem = 500;
            wait_ms = static_cast<int>(rem);
        }

        struct pollfd pfds[2];
        int nfds = 0;
        int pipe_idx = -1;
        int sock_idx = -1;
        if (poll_pipe && g_wake_pipe[0] >= 0) {
            pipe_idx = nfds;
            pfds[nfds].fd = g_wake_pipe[0];
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            ++nfds;
        }
        if (wake_fd >= 0) {
            sock_idx = nfds;
            pfds[nfds].fd = wake_fd;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            ++nfds;
        }

        int pr = 0;
        if (nfds > 0) {
            pr = ::poll(pfds, static_cast<nfds_t>(nfds), wait_ms);
            if (pr > 0) {
                if (pipe_idx >= 0) {
                    if (pfds[pipe_idx].revents & POLLIN) {
                        drain_wake_pipe(g_wake_pipe[0]);
                    }
                    if (pfds[pipe_idx].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                        LOGW("hud sender: wake pipe error revents=0x%x — disabling pipe poll",
                             static_cast<unsigned>(pfds[pipe_idx].revents));
                        poll_pipe = false;
                    }
                }
                if (sock_idx >= 0) {
                    if (pfds[sock_idx].revents & POLLIN) {
                        if (drain_wake_socket(wake_fd, ipc_inbox)) {
                            ipc_woke = true;
                        }
                    }
                    if (pfds[sock_idx].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                        LOGW("hud sender: wake socket error revents=0x%x — closing",
                             static_cast<unsigned>(pfds[sock_idx].revents));
                        ::close(wake_fd);
                        wake_fd = -1;
                    }
                }
            } else if (pr < 0 && errno != EINTR) {
                LOGW("hud sender: poll failed errno=%d — backing off", errno);
                usleep(50 * 1000);
            }
        } else if (wait_ms > 0) {
            usleep(static_cast<useconds_t>(wait_ms) * 1000u);
        }

        const int64_t after_ms = mono_ms();
        if (after_ms >= next_keepalive_ms || (nfds > 0 && pr == 0 && !work_pending)) {
            keepalive_due = true;
            next_keepalive_ms = after_ms + 500LL;
        }
      } catch (...) {
        // [STABILITY] Swallow everything: a thrown exception escaping this thread
        // aborts jciCARPLAY (-> reboot). Log, brief back-off, keep looping.
        LOGE("hud: sender loop exception swallowed — continuing (no thread escape)");
        usleep(200 * 1000);
      }
    }

    // Wind down: stop producers from mattering, close wake socket, clear + free.
    g_active.store(false, std::memory_order_release);
    if (wake_fd >= 0) {
        ::close(wake_fd);
    }
    sender_teardown();
    LOGD("hud sender: thread exiting cleanly");
    return nullptr;
}

// Seqlock write helpers used by hud_on_* below.
inline void seqlock_begin() { g_seq.fetch_add(1, std::memory_order_acq_rel); }
inline void seqlock_end()   { g_seq.fetch_add(1, std::memory_order_acq_rel);
                              wake_sender(); }

} // namespace

// === Lifecycle (called from lifecycle.cpp PLT shims) ==========

void hud_send_start(void)
{
    if (g_sender_thread_up) {
        LOGD("hud_send_start: already running");
        return;
    }
    if (::pipe(g_wake_pipe) != 0) {
        LOGC("hud_send_start: failed to create wakeup pipe errno=%d", errno);
        g_wake_pipe[0] = -1;
        g_wake_pipe[1] = -1;
        return;
    }
    for (int i = 0; i < 2; ++i) {
        int fl = ::fcntl(g_wake_pipe[i], F_GETFL, 0);
        if (fl >= 0) (void)::fcntl(g_wake_pipe[i], F_SETFL, fl | O_NONBLOCK);
        int fdfl = ::fcntl(g_wake_pipe[i], F_GETFD, 0);
        if (fdfl >= 0) (void)::fcntl(g_wake_pipe[i], F_SETFD, fdfl | FD_CLOEXEC);
    }
    g_wake_write_fd.store(g_wake_pipe[1], std::memory_order_release);

    g_stop.store(false, std::memory_order_release);
    g_active.store(false, std::memory_order_release);

    if (preload_thread_create(&g_sender_thread, sender_main, nullptr) != 0) {
        LOGC("hud_send_start: failed to spawn sender thread");
        g_wake_write_fd.store(-1, std::memory_order_release);
        ::close(g_wake_pipe[0]);
        ::close(g_wake_pipe[1]);
        g_wake_pipe[0] = -1;
        g_wake_pipe[1] = -1;
        return;
    }
    g_sender_thread_up = true;
    LOGD("hud_send_start: sender thread spawned (OEM D-Bus setup deferred to thread)");
}

void hud_send_stop(void)
{
    if (!g_sender_thread_up) return;

    g_stop.store(true, std::memory_order_release);
    g_have_guidance.store(false, std::memory_order_relaxed);
    wake_sender();

    pthread_join(g_sender_thread, nullptr);
    g_sender_thread_up = false;
    g_sender_thread    = 0;
    g_active.store(false, std::memory_order_release);
    g_wake_write_fd.store(-1, std::memory_order_release);
    if (g_wake_pipe[0] >= 0) { ::close(g_wake_pipe[0]); g_wake_pipe[0] = -1; }
    if (g_wake_pipe[1] >= 0) { ::close(g_wake_pipe[1]); g_wake_pipe[1] = -1; }
    LOGD("hud_send_stop: sender thread stopped, OEM D-Bus released");
}

// [NAV-END] Request an immediate HUD wipe. Called from the OEM CarPlay TBT-status callback
// (devmgr_shim cp_*_cb, running on the HMI D-Bus worker thread) when CarPlay nav goes inactive
// (TurnByTurnEntity != CARPLAY, or session deactivated). Cross-thread safe: it ONLY sets an
// atomic flag and wakes the sender; the sender does the actual send_clear on its own thread, so
// there is never a second writer to the seqlock-protected snapshot.
void hud_request_clear(void)
{
    g_clear_req.store(true, std::memory_order_release);
    wake_sender();
}

void hud_request_fullclear(void)
{
    g_fullclear_req.store(true, std::memory_order_release);
    wake_sender();
}

// === Producer side (runs on the SDK callback thread) ==========

void hud_on_status(uint32_t status)
{
    // [RESUME-FIX] Always keep g_snapshot current (no g_active gate) so a
    // late-starting sender replays the live maneuver on HUD bring-up after a
    // mid-nav power-cycle.
    if (status != 1u) {
        g_have_guidance.store(false, std::memory_order_release);  // [KEEPALIVE] route ended
        seqlock_begin();
        std::memset(&g_snapshot, 0, sizeof(g_snapshot));
        seqlock_end();
    } else {
        g_have_guidance.store(true, std::memory_order_release);   // [KEEPALIVE] route active
        wake_sender();   // wake sender to re-evaluate promptly on route start
    }
}

void hud_on_next_turn(const char *road_name,
                      uint32_t    turn_side,
                      uint32_t    turn_event,
                      int32_t     turn_angle,
                      int32_t     turn_number)
{
    seqlock_begin();
    if (road_name) {
        // [VN-PATCH] Smart UTF-8 truncation: don't cut mid multi-byte sequence
        // (VN diacritic chars are 2-3 bytes; a mid-sequence cut -> invalid UTF-8).
        const size_t max = sizeof(g_snapshot.road_name) - 1;
        size_t n = strnlen(road_name, max + 1);
        if (n > max) {
            n = max;
            while (n > 0 &&
                   (static_cast<unsigned char>(road_name[n]) & 0xC0) == 0x80) {
                n--;
            }
        }
        std::memcpy(g_snapshot.road_name, road_name, n);
        g_snapshot.road_name[n] = '\0';
    } else {
        g_snapshot.road_name[0] = '\0';
    }
    g_snapshot.turn_side   = turn_side;
    g_snapshot.turn_event  = turn_event;
    g_snapshot.turn_angle  = turn_angle;
    g_snapshot.turn_number = turn_number;
    // Publish g_have_guidance BEFORE seqlock_end() wakes the sender so the
    // sender never sees the new snapshot while g_have_guidance is still false.
    g_have_guidance.store(true, std::memory_order_release);
    seqlock_end();
}

void hud_on_distance(int32_t  /*distance_meters*/,
                     int32_t  time_until_seconds,
                     int32_t  display_distance,
                     uint32_t display_distance_unit)
{
    seqlock_begin();
    g_snapshot.distance_dec  = display_distance / 100;   // raw*1000 (proto) -> raw*10 (HUD)
    g_snapshot.distance_unit = map_distance_unit(display_distance_unit);
    g_snapshot.time_until    = time_until_seconds;
    seqlock_end();
}
