#!/bin/sh
# Preflight UART HCI mux setup before bds starts.
# Includes a 5-strike deadman switch so five consecutive failed boots auto-bypass
# the mux and leave stock /jci/bds/BdsConfiguration.xml completely untouched.

base=/data_persist/vmhud-ble
run=/tmp/vmhud-ble
config=/jci/bds/BdsConfiguration.xml
physical=/dev/ttymxc3
PATH=/usr/sbin:/usr/bin:/sbin:/bin:/jci/bin
export PATH

[ -f "$base/enable-auto" ] || exit 0
[ "$(id -u)" = 0 ] || { echo 'BLE boot hook requires root.' >&2; exit 0; }

umask 077
mkdir -p "$run" 2>/dev/null || exit 0
exec >>"$run/boot.log" 2>&1

skip() {
    printf 'SKIPPED: %s\n' "$*"
    exit 0
}

if [ -x "$base/vmhud_muxd" ]; then
    use_self_mux=1
elif [ -x "$base/tpmsbt" ]; then
    use_self_mux=0
else
    skip "missing executable $base/vmhud_muxd or $base/tpmsbt"
fi
[ -x "$base/vmhud_bled" ] || skip "missing executable $base/vmhud_bled"
[ -c "$physical" ] || skip "radio UART missing"
[ ! -e /tmp/bds_ready_flag ] || skip "bds already initialized"

# Anti-bootloop deadman switch pre-check (read-only): if 5 consecutive boots
# failed to reach bds_ready, bypass before touching the radio UART.
"$base/vmhud_bled" --boot-strike "$base/boot_strikes" check >/dev/null
strike_rc=$?
if [ "$strike_rc" -eq 2 ]; then
    skip "boot_strikes >= 5 (auto-disabled to prevent bootloop)"
elif [ "$strike_rc" -ne 0 ]; then
    skip "cannot read boot_strikes guard"
fi

if pidof bds >/dev/null 2>&1 ||
   pidof bds.real >/dev/null 2>&1 ||
   pidof vmhud_muxd >/dev/null 2>&1 ||
   pidof tpmsbt >/dev/null 2>&1; then
    skip "existing Bluetooth owner"
fi

if awk -v path="$config" '$2 == path || $2 == "/jci/bds" {mounted=1} END {exit !mounted}' /proc/mounts; then
    skip "another Bluetooth configuration is already mounted"
fi
[ ! -e /tmp/BdsConfiguration.xml ] || skip "another temporary BDS configuration is active"

if ! awk -v phys="$physical" -v dst="$run/ttyBDS" '
    {
        if (index($0, "transportType=\"UART\"")) has_uart = 1
        if (index($0, "initialBaudRate=\"115200\"")) has_baud = 1
        if (gsub("serPort=\"" phys "\"", "serPort=\"" dst "\"")) has_ser = 1
        if (gsub("phyport=\"" phys "\"", "phyport=\"" dst "\"")) has_phy = 1
        print
    }
    END {
        if (!has_uart || !has_baud || !has_ser || !has_phy) exit 1
    }
' "$config" >"$run/BdsConfiguration.xml"; then
    rm -f "$run/BdsConfiguration.xml"
    skip "unexpected BDS configuration"
fi

# Stock bds may run as cmu; expose only the RAM config and PTY.
chmod 755 "$run" && chmod 644 "$run/BdsConfiguration.xml" || skip "cannot set BDS access"

(set -C; : >/tmp/waa_no_spawn) 2>/dev/null || skip "WAA autospawn flag already set"
trap 'rm -f /tmp/waa_no_spawn' EXIT
if pidof waa_bt_daemon >/dev/null 2>&1; then
    skip "WAA daemon already running; leaving stock UART"
fi

if [ "$use_self_mux" -eq 1 ]; then
    "$base/vmhud_muxd" --start-mux "$run/ttyBDS" "$run/mux.pid" \
        "$base/vmhud_muxd" --chip "$physical" --bds "$run/ttyBDS" \
        --baud 115200 --ready-flag /tmp/bds_ready_flag --ready-out "$run/mux.ready" \
        --status "$run/shim.json" --le-delay 5 \
        </dev/null >>"$run/mux.log" 2>&1 || skip "could not start vmhud_muxd"
else
    : >"$run/le_gate" || skip "cannot open LE gate"
    "$base/vmhud_bled" --start-mux "$run/ttyBDS" "$run/ttyLE" "$run/mux.pid" \
        "$base/tpmsbt" --chip "$physical" --bds "$run/ttyBDS" --le "$run/ttyLE" \
        --baud 115200 --status "$run/shim.json" --ready-flag /tmp/bds_ready_flag \
        --le-delay 5 --classic-quiet 0 --le-gate "$run/le_gate" \
        </dev/null >>"$run/mux.log" 2>&1 || skip "could not allocate radio PTYs"
fi

mux_pid=$(cat "$run/mux.pid" 2>/dev/null)
if [ -z "$mux_pid" ] || [ ! -c "$run/ttyBDS" ] || [ -e /tmp/bds_ready_flag ]; then
    [ -n "$mux_pid" ] && kill "$mux_pid" 2>/dev/null
    skip "mux PTY unavailable or bds already initialized"
fi
if [ "$use_self_mux" -eq 0 ] && [ ! -c "$run/ttyLE" ]; then
    kill "$mux_pid" 2>/dev/null
    skip "legacy ttyLE unavailable"
fi

pty=$(readlink "$run/ttyBDS" 2>/dev/null)
case "$pty" in
    /dev/pts/[0-9]*) ;;
    *) kill "$mux_pid" 2>/dev/null; skip "unexpected BDS PTY: $pty" ;;
esac

if ! chown cmu "$pty"; then
    kill "$mux_pid" 2>/dev/null
    skip "cannot grant cmu access to BDS PTY"
fi

# Only increment boot_strikes right before bind-mounting BdsConfiguration.xml
# so harmless preflight skips never burn strikes.
next_strikes=$("$base/vmhud_bled" --boot-strike "$base/boot_strikes" inc)
strike_rc=$?
if [ "$strike_rc" -eq 2 ]; then
    kill "$mux_pid" 2>/dev/null
    skip "boot_strikes >= 5 (auto-disabled to prevent bootloop)"
elif [ "$strike_rc" -ne 0 ]; then
    kill "$mux_pid" 2>/dev/null
    skip "cannot persist boot_strikes guard"
fi

if ! mount --bind "$run/BdsConfiguration.xml" "$config"; then
    kill "$mux_pid" 2>/dev/null
    skip "RAM bind mount failed"
fi

rm -f /tmp/waa_no_spawn || skip "could not release WAA autospawn flag"
trap - EXIT
: >"$run/waa-coexist.ready"
printf 'READY: high radio PTYs allocated, mux active (strike=%s).\n' "$next_strikes"
exit 0
