#!/bin/sh
# Preflight UART HCI mux setup before bds starts.
# Includes a 2-strike deadman switch so two consecutive failed boots auto-bypass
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

# Anti-bootloop deadman switch: allow at most 2 consecutive unconfirmed boots.
strikes=0
if [ -r "$base/boot_strikes" ]; then
    raw_strikes=$(cat "$base/boot_strikes" 2>/dev/null)
    case "$raw_strikes" in
        ''|*[!0-9]*) strikes=0 ;;
        *) strikes=$raw_strikes ;;
    esac
fi
if [ "$strikes" -ge 2 ]; then
    skip "boot_strikes=$strikes >= 2 (auto-disabled to prevent bootloop)"
fi
next_strikes=$((strikes + 1))
if printf '%s\n' "$next_strikes" > "$base/boot_strikes.tmp" 2>/dev/null &&
   mv -f "$base/boot_strikes.tmp" "$base/boot_strikes" 2>/dev/null; then
    sync
else
    rm -f "$base/boot_strikes.tmp" 2>/dev/null
    skip "cannot persist boot_strikes guard"
fi

[ -x "$base/tpmsbt" ] || skip "missing executable $base/tpmsbt"
[ -x "$base/vmhud_bled" ] || skip "missing executable $base/vmhud_bled"
[ -c "$physical" ] || skip "radio UART missing"
[ ! -e /tmp/bds_ready_flag ] || skip "bds already initialized"

for exe in /proc/[0-9]*/exe; do
    target=$(readlink "$exe" 2>/dev/null) || continue
    case "$target" in
        /jci/bds/bds|/jci/bds/bds.real|*/tpmsbt)
            skip "existing Bluetooth owner: $target" ;;
    esac
done

if awk -v path="$config" '$2 == path || $2 == "/jci/bds" {mounted=1} END {exit !mounted}' /proc/mounts; then
    skip "another Bluetooth configuration is already mounted"
fi
[ ! -e /tmp/BdsConfiguration.xml ] || skip "another temporary BDS configuration is active"

grep -q 'transportType="UART"' "$config" || skip "non-UART configuration"
grep -q 'initialBaudRate="115200"' "$config" || skip "unexpected initial baud"
grep -q "serPort=\"$physical\"" "$config" || skip "unexpected serPort"
grep -q "phyport=\"$physical\"" "$config" || skip "unexpected phyport"

sed -e "s@serPort=\"$physical\"@serPort=\"$run/ttyBDS\"@" \
    -e "s@phyport=\"$physical\"@phyport=\"$run/ttyBDS\"@" \
    "$config" >"$run/BdsConfiguration.xml" || skip "could not copy Bluetooth configuration"
grep -q "serPort=\"$run/ttyBDS\"" "$run/BdsConfiguration.xml" || skip "cannot verify RAM config"

# Stock bds may run as cmu; expose only the RAM config and PTY.
chmod 755 "$run" && chmod 644 "$run/BdsConfiguration.xml" || skip "cannot set BDS access"

(set -C; : >/tmp/waa_no_spawn) 2>/dev/null || skip "WAA autospawn flag already set"
trap 'rm -f /tmp/waa_no_spawn' EXIT
if pidof waa_bt_daemon >/dev/null 2>&1; then
    skip "WAA daemon already running; leaving stock UART"
fi

: >"$run/le_gate" || skip "cannot open LE gate"
"$base/vmhud_bled" --start-mux "$run/ttyBDS" "$run/ttyLE" "$run/mux.pid" \
    "$base/tpmsbt" --chip "$physical" --bds "$run/ttyBDS" --le "$run/ttyLE" \
    --baud 115200 --status "$run/shim.json" --ready-flag /tmp/bds_ready_flag \
    --le-delay 5 --classic-quiet 0 --le-gate "$run/le_gate" \
    </dev/null >>"$run/mux.log" 2>&1 || skip "could not allocate radio PTYs"

mux_pid=$(cat "$run/mux.pid" 2>/dev/null)
if [ -z "$mux_pid" ] || [ ! -c "$run/ttyBDS" ] || [ ! -c "$run/ttyLE" ] || [ -e /tmp/bds_ready_flag ]; then
    [ -n "$mux_pid" ] && kill "$mux_pid" 2>/dev/null
    skip "mux PTYs unavailable or bds already initialized"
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

if ! mount --bind "$run/BdsConfiguration.xml" "$config"; then
    kill "$mux_pid" 2>/dev/null
    skip "RAM bind mount failed"
fi

rm -f /tmp/waa_no_spawn || skip "could not release WAA autospawn flag"
trap - EXIT
: >"$run/waa-coexist.ready"
printf 'READY: high radio PTYs allocated, mux active (strike=%s).\n' "$next_strikes"
exit 0
