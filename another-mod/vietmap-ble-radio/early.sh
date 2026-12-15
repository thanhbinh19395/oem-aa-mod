#!/bin/sh
# Called by the Service Manager preflight before bds.
base=/data_persist/vietmap-ble-radio
run=/tmp/vietmap-ble-radio
config=/jci/bds/BdsConfiguration.xml
physical=/dev/ttymxc3
PATH=/usr/sbin:/usr/bin:/sbin:/bin:/jci/bin
export PATH

[ -f "$base/enable-auto" ] || exit 0
[ "$(id -u)" = 0 ] || { echo 'BLE boot hook requires root for the RAM bind mount.' >&2; exit 0; }
# Clear any persisted sample even if mux initialization is skipped this boot.
: > /data_persist/vm_spl.txt || exit 0
umask 077
mkdir "$run" 2>/dev/null || exit 0
exec >>"$run/boot.log" 2>&1

skip() {
    printf 'SKIPPED: %s\n' "$*"
    exit 0
}

[ -x "$base/tpmsbt" ] || skip "missing executable $base/tpmsbt"
[ -x "$base/vietmap-h50" ] || skip "missing executable $base/vietmap-h50"
[ -r "$base/H50WireParameters.bin" ] || skip "missing H50 wire parameters"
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
# The stock service may run as cmu. Only expose its config and PTY.
chmod 755 "$run" && chmod 644 "$run/BdsConfiguration.xml" || skip "cannot set BDS access"

# Pause autospawn only while temporary low PTYs are reserved. Never take
# ownership of a flag from another caller or stop an existing WAA daemon.
(set -C; : > /tmp/waa_no_spawn) 2>/dev/null || skip "WAA autospawn flag already set"
trap 'rm -f /tmp/waa_no_spawn' EXIT
if pidof waa_bt_daemon >/dev/null 2>&1; then
    skip "WAA daemon already running; leaving stock UART"
fi

: >"$run/le_gate" || skip "cannot open LE gate"
# Avoid tearing down H50 for the five-second phone activity window. The mux
# continues to apply its separate BDS, AVPR and controller flow-control rules.
"$base/vietmap-h50" --start-mux "$run/ttyBDS" "$run/ttyLE" "$run/mux.pid" \
    "$base/tpmsbt" --chip "$physical" --bds "$run/ttyBDS" --le "$run/ttyLE" \
    --baud 115200 --status "$run/shim.json" --ready-flag /tmp/bds_ready_flag \
    --le-delay 5 --classic-quiet 0 --le-gate "$run/le_gate" \
    </dev/null >>"$run/mux.log" 2>&1 || skip "could not allocate radio PTYs outside the WAA scan range"
mux_pid=$(cat "$run/mux.pid")
if [ ! -c "$run/ttyBDS" ] || [ ! -c "$run/ttyLE" ] || [ -e /tmp/bds_ready_flag ]; then
    kill "$mux_pid" 2>/dev/null
    skip "mux PTYs unavailable or bds already initialized"
fi
pty=$(readlink "$run/ttyBDS")
case "$pty" in
    /dev/pts/[0-9]*) ;;
    *) kill "$mux_pid" 2>/dev/null; skip "unexpected BDS PTY" ;;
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
printf 'READY: high radio PTYs allocated, WAA autospawn enabled.\n'
exit 0
