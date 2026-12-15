#!/bin/sh
# Supervised vmhud_bled receiver started by Service Manager after bds.
# Clears the boot_strikes deadman counter once bds is confirmed healthy.

base=/data_persist/vmhud-ble
state=/tmp/vmhud-ble
PATH=/usr/sbin:/usr/bin:/sbin:/bin:/jci/bin
export PATH

[ -f "$base/enable-auto" ] && [ -f "$state/waa-coexist.ready" ] || exit 0
mkdir "$state/lock" 2>/dev/null || exit 0
trap 'rmdir "$state/lock" 2>/dev/null' EXIT

child=
trap 'if [ -n "$child" ]; then kill -TERM "$child" 2>/dev/null; wait "$child"; fi; exit 0' HUP INT TERM

strikes_cleared=0
while [ -f "$base/enable-auto" ]; do
    mux_pid=$(cat "$state/mux.pid" 2>/dev/null) || exit 1
    mux_exe=$(readlink "/proc/$mux_pid/exe" 2>/dev/null) || exit 1
    case "$mux_exe" in
        /data_persist/vmhud-ble/tpmsbt|/tmp/mnt/data_persist/vmhud-ble/tpmsbt|/mnt/data_persist/vmhud-ble/tpmsbt) ;;
        *) exit 1 ;;
    esac

    if [ "$strikes_cleared" -eq 0 ] &&
       [ -e /tmp/bds_ready_flag ] &&
       grep -q '"bds_ready":1' "$state/shim.json" 2>/dev/null; then
        if printf '0\n' > "$base/boot_strikes.tmp" 2>/dev/null &&
           mv -f "$base/boot_strikes.tmp" "$base/boot_strikes" 2>/dev/null; then
            sync
        else
            rm -f "$base/boot_strikes.tmp" 2>/dev/null
        fi
        strikes_cleared=1
    fi

    if [ -c "$state/ttyLE" ] &&
       grep -q '"bds_ready":1' "$state/shim.json" 2>/dev/null &&
       grep -q '"le_ready":1' "$state/shim.json" 2>/dev/null; then
        if [ -f /tmp/vmhud_bled_daemon.log ]; then
            mv -f /tmp/vmhud_bled_daemon.log /tmp/vmhud_bled_daemon.prev.log
        fi
        unset LD_PRELOAD LD_LIBRARY_PATH
        "$base/vmhud_bled" "$state/ttyLE" </dev/null >/tmp/vmhud_bled_daemon.log 2>&1 &
        child=$!
        wait "$child"
        child=
        sleep 3
    else
        sleep 1
    fi
done
exit 0
