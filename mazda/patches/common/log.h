// Shared logging helper used across all patches.
//
// Define LOG_TAG (subsystem) and LIBPATCH_NAME (the libpatch-<name>
// the messages should be tagged with) before including this header.
// Each patch supplies a thin local log.h that sets LIBPATCH_NAME and
// includes this file, so per-TU includes stay `#include "../log.h"`.
//
// Coarse log helpers. The launcher PID's stderr is captured by sm
// into the device log. Each message carries the library name, the
// subsystem tag, and a level letter, so they're easy to grep:
//
//   [libpatch-blmjciaapa][TOUCH][V]  verbose
//   [libpatch-svcjcinavi][MERGE][D]  debug
//
// Levels are runtime-gated by an atomic threshold (defaulting to
// LOG_LEVEL_ERROR in normal operation and switched to LOG_LEVEL_VERBOSE
// at runtime when debug mode is enabled). The cold formatting path lives
// out-of-line so disabled call sites compile to a single relaxed atomic
// load + unlikely branch with zero argument evaluation or I-cache bloat.

#ifndef LIBPATCH_COMMON_LOG_H
#define LIBPATCH_COMMON_LOG_H

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <stdint.h>
#ifdef __linux__
#  include <sys/syscall.h>
#  include <unistd.h>
#endif

// Library name woven into every line. A patch's local log.h defines
// this before including; fall back to a neutral label otherwise.
#ifndef LIBPATCH_NAME
#  define LIBPATCH_NAME "patch"
#endif

// Output sink for every emitted line. Defaults to stderr (captured by sm
// into the device log for most services). A patch whose stderr is NOT
// captured — e.g. blmjcicarplay, whose jciCARPLAY stderr is swallowed by
// syslog-ng — defines this before including to redirect to its own FILE*
// (e.g. `(g_logf ? g_logf : stderr)`). Evaluated only when a line passes
// the runtime level check.
#ifndef LIBPATCH_LOG_SINK
#  define LIBPATCH_LOG_SINK stderr
#endif

#define LOG_LEVEL_VERBOSE  0
#define LOG_LEVEL_DEBUG    1
#define LOG_LEVEL_WARN     2
#define LOG_LEVEL_ERROR    3
#define LOG_LEVEL_CRITICAL 4
#define LOG_LEVEL_SILENT   5

#ifndef LOG_LEVEL
#  define LOG_LEVEL_DEFAULT LOG_LEVEL_ERROR
#else
#  define LOG_LEVEL_DEFAULT LOG_LEVEL
#endif

// Process-wide (per-DSO) runtime log level. Function-local static in an
// inline function has vague linkage so all TUs in one .so share one atomic.
inline std::atomic<uint8_t> &libpatch_runtime_log_level_ref(void)
{
    static std::atomic<uint8_t> s_level(static_cast<uint8_t>(LOG_LEVEL_DEFAULT));
    return s_level;
}

inline uint8_t libpatch_runtime_log_level(void)
{
    return libpatch_runtime_log_level_ref().load(std::memory_order_relaxed);
}

inline void libpatch_set_runtime_debug(bool enabled)
{
    libpatch_runtime_log_level_ref().store(
        enabled ? static_cast<uint8_t>(LOG_LEVEL_VERBOSE)
                : static_cast<uint8_t>(LOG_LEVEL_ERROR),
        std::memory_order_relaxed);
}

inline bool libpatch_is_debug_enabled(void)
{
    return libpatch_runtime_log_level() <= static_cast<uint8_t>(LOG_LEVEL_DEBUG);
}

// Subsystem tag for this translation unit. Define before including
// to override; defaults to "CORE" for loader / lifecycle TUs.
#ifndef LOG_TAG
#  define LOG_TAG "CORE"
#endif

// Out-of-line cold emitter to keep ARM Cortex-A9 L1 I-cache compact on hot paths.
inline __attribute__((cold, noinline, format(printf, 3, 4)))
void libpatch_log_emit_cold(std::FILE *lf, const char *prefix, const char *fmt, ...)
{
    if (!lf) lf = stderr;
    struct timespec ts = {0, 0};
#ifdef __linux__
    if (::syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts) != 0) {
        ts.tv_sec = std::time(nullptr);
        ts.tv_nsec = 0;
    }
#else
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        ts.tv_sec = std::time(nullptr);
        ts.tv_nsec = 0;
    }
#endif
    flockfile(lf);
    std::fprintf(lf, "[%ld.%03ld] ",
                 static_cast<long>(ts.tv_sec),
                 static_cast<long>(ts.tv_nsec / 1000000L));
    std::fputs(prefix, lf);
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(lf, fmt, ap);
    va_end(ap);
    std::fputc('\n', lf);
    // Line-buffered sinks (_IOLBF) already flush on '\n'; explicit fflush is
    // only needed for stderr/unconfigured sinks if not line-buffered.
    if (lf == stderr) std::fflush(lf);
    funlockfile(lf);
}

#define LOG_EMIT_IF(lvl, tag, fmt, ...)                                        \
    do {                                                                       \
        if (__builtin_expect(libpatch_runtime_log_level() <= (lvl), 0)) {      \
            libpatch_log_emit_cold(                                            \
                (LIBPATCH_LOG_SINK),                                           \
                "[libpatch-" LIBPATCH_NAME "][" LOG_TAG "][" tag "] ",         \
                fmt, ##__VA_ARGS__);                                           \
        }                                                                      \
    } while (0)

#define LOGV(fmt, ...) LOG_EMIT_IF(LOG_LEVEL_VERBOSE,  "V", fmt, ##__VA_ARGS__)
#define LOGD(fmt, ...) LOG_EMIT_IF(LOG_LEVEL_DEBUG,    "D", fmt, ##__VA_ARGS__)
// Convenience alias: LOGI maps to LOGD
#define LOGI(fmt, ...) LOGD(fmt, ##__VA_ARGS__)
#define LOGW(fmt, ...) LOG_EMIT_IF(LOG_LEVEL_WARN,     "W", fmt, ##__VA_ARGS__)
#define LOGE(fmt, ...) LOG_EMIT_IF(LOG_LEVEL_ERROR,    "E", fmt, ##__VA_ARGS__)
#define LOGC(fmt, ...) LOG_EMIT_IF(LOG_LEVEL_CRITICAL, "C", fmt, ##__VA_ARGS__)

#endif // LIBPATCH_COMMON_LOG_H
