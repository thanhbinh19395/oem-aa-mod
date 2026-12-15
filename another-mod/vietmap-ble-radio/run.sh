#!/bin/sh
set -eu
base=/data_persist/vietmap-ble-radio
run=/tmp/vietmap-ble-radio

case "${1:-}" in
    arm)
        [ "$(id -u)" = 0 ] || { echo "Use the root SSH shell."; exit 1; }
        wrapper=/jci/scripts/vietmap-ble-before-bds.sh
        if [ ! -x "$wrapper" ] || ! grep -Fq 'sh /data_persist/vietmap-ble-radio/early.sh' "$wrapper"; then
            echo "Missing compatible boot hook $wrapper. No test armed."
            exit 1
        fi
        if grep -Fq '/data_persist/vietmap-ble-radio/early.sh' /jci/scripts/stage_3.sh; then
            echo 'Remove the old VietMap test line from stage_3.sh before arming.'
            exit 1
        fi
        for config in /jci/sm/sm.conf /jci/sm/sm_WCP.conf; do
            if ! awk '
                /<service[[:space:]]/ {inside_bds = /name="bds"/}
                /<\/service>/ {inside_bds = 0}
                /name="vietmap_ble_before_bds"/ && /ready_flag="\/tmp\/vietmap_ble_before_bds.ready"/ {service++}
                inside_bds && /value="vietmap_ble_before_bds"/ {dependency++}
                END {exit !(service == 1 && dependency == 1)}
            ' "$config"; then
                echo "Missing test service or bds dependency in $config. No test armed."
                exit 1
            fi
        done
        [ -r "$base/H50WireParameters.bin" ] || { echo 'Missing H50WireParameters.bin.'; exit 1; }
        chmod 755 "$base/tpmsbt" "$base/vietmap-h50"
        touch "$base/next-boot"
        sync
        echo "Armed for one boot. Reboot the CMU now."
        ;;
    capture)
        if [ ! -f "$run/waa-coexist.ready" ] || [ ! -c "$run/ttyLE" ]; then
            echo "Test mux not ready. Inspect $run/boot.log and $run/mux.log."
            exit 1
        fi
        pid=$(cat "$run/mux.pid")
        process=$(readlink "/proc/$pid/exe" 2>/dev/null || true)
        case "$process" in
            /data_persist/vietmap-ble-radio/tpmsbt|/tmp/mnt/data_persist/vietmap-ble-radio/tpmsbt|/mnt/data_persist/vietmap-ble-radio/tpmsbt) ;;
            *) echo 'Test mux is no longer active.'; exit 1 ;;
        esac
        bds_pty=$(readlink "$run/ttyBDS")
        found=no
        for exe in /proc/[0-9]*/exe; do
            owner=$(readlink "$exe" 2>/dev/null) || continue
            case "$owner" in /jci/bds/bds|/jci/bds/bds.real) ;; *) continue ;; esac
            for fd in "${exe%/exe}"/fd/*; do
                if [ "$(readlink "$fd" 2>/dev/null || true)" = "$bds_pty" ]; then
                    found=yes
                    break 2
                fi
            done
        done
        [ "$found" = yes ] || { echo 'bds did not open the test PTY. Reboot to restore stock routing.'; exit 1; }
        if ! mkdir "$run/lock" 2>/dev/null; then
            echo 'A test is already running. If it was forcibly killed, reboot.'
            exit 1
        fi
        trap 'rmdir "$run/lock"' EXIT
        tries=0
        while ! grep -q '"bds_ready":1' "$run/shim.json" 2>/dev/null ||
              ! grep -q '"le_ready":1' "$run/shim.json" 2>/dev/null; do
            if [ "$tries" -ge 60 ]; then
                echo "LE still unavailable; inspect $run/shim.json while Wireless Android Auto is active." >&2
                exit 1
            fi
            [ "$tries" -ne 0 ] || echo 'Waiting for the radio mux to allow BLE (up to 60 seconds).'
            sleep 1
            tries=$((tries + 1))
        done
        "$base/vietmap-h50" "$base/H50WireParameters.bin"
        ;;
    *)
        echo "Usage: sh run.sh arm|capture"
        exit 2
        ;;
esac
