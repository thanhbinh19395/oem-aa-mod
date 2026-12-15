#!/bin/sh
# Service Manager preflight hook (runs before bds).
# Always touches ready_flag on EXIT so bds is never blocked or delayed.
trap ': >/tmp/vmhud_ble_before_bds.ready' EXIT
if [ -f /data_persist/vmhud-ble/enable-auto ]; then
    sh /data_persist/vmhud-ble/early.sh
fi
exit 0
