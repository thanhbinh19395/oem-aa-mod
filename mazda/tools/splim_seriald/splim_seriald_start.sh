#!/bin/sh
# splim_seriald_start.sh — launcher for the USB serial → /data_persist/splim bridge.
#
# Installed to /data_persist/splim_seriald_start.sh — the exact path the HUD
# bridge invokes (see hud_send.cpp):
#   pgrep splim_seriald >/dev/null 2>&1 || setsid sh /data_persist/splim_seriald_start.sh &
#
# Optional: set SPLIM_SERIAL_DEV=/dev/ttyACM0 in this file if auto-detect fails.
# `exec` replaces this shell so the running process is named "splim_seriald".

# ESP32 native USB CDC on CMU150 (FW 74.00.324A) needs cdc-acm. Deliberately the
# only module loaded: the firmware targets native CDC, so the USB-UART drivers
# (ftdi_sio, pl2303) would just add kernel code that can bind unrelated devices.
export PATH="/sbin:/usr/sbin:$PATH"
modprobe cdc-acm 2>/dev/null

# Never inherit jciCARPLAY's LD_PRELOAD / LD_LIBRARY_PATH into splim_seriald.
unset LD_PRELOAD LD_LIBRARY_PATH

# Uncomment to pin a device:
# export SPLIM_SERIAL_DEV=/dev/ttyACM0

# Prefer unified vmhud_bled --serial (supports VietMap HUD + OSD + iCar C33 TPMS);
# fall back to legacy splim_seriald if vmhud_bled is absent.
if [ -x /data_persist/oem-aa-mod/vmhud_bled ]; then
    if [ -f /tmp/vmhud_bled_daemon.log ]; then
        mv -f /tmp/vmhud_bled_daemon.log /tmp/vmhud_bled_daemon.prev.log
    fi
    if [ -n "${SPLIM_SERIAL_DEV:-}" ]; then
        exec /data_persist/oem-aa-mod/vmhud_bled --serial "$SPLIM_SERIAL_DEV" >/tmp/vmhud_bled_daemon.log 2>&1
    else
        exec /data_persist/oem-aa-mod/vmhud_bled --serial >/tmp/vmhud_bled_daemon.log 2>&1
    fi
fi

exec /data_persist/oem-aa-mod/splim_seriald
