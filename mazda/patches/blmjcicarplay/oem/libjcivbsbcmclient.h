// SPDX-License-Identifier: AGPL-3.0-or-later
//
// CarPlay -> HUD bridge for Mazda Connect (CMU150).
//
// OEM D-Bus BCM bindings (libjcivbsbcmclient, layered on libjcidbus).
//
// Self-resolving thunk for subscribing to the CAN vehicle speed signal
// `CarSpeedResp` on `com.jci.vbs.bcm`. If the library or symbol is missing,
// the thunk degrades to a benign failure return (-1) instead of crashing.
//
// ABI verified from Mazda Connect FW 74.00.324A (libjcivbsbcmclient.so):
//   - `VBS_BCM_CarSpeedResp_enable(conn, enable, cb, user)` -> int (0 = OK)
//   - Signal handler: `signal_vbs_bcm_uint32` (`JCIDBUS_elem_get_ui32`) -> cb(conn, raw, user)
//   - Units: 0.01 km/h per LSB with +10000 offset (10000 = 0 km/h, 16000 = 60 km/h).
//   - Verified live on-car at 10 Hz continuous via dbus-monitor.

#ifndef LIBPATCH_BLMJCICARPLAY_LIBJCIVBSBCMCLIENT_H
#define LIBPATCH_BLMJCICARPLAY_LIBJCIVBSBCMCLIENT_H

#include <stdint.h>

extern "C" {

typedef void (*VbsBcmUint32Cb)(void *conn, uint32_t value, void *user);

int VBS_BCM_CarSpeedResp_enable(void *conn, int enable,
                                VbsBcmUint32Cb cb, void *user);

}  // extern "C"

#endif  // LIBPATCH_BLMJCICARPLAY_LIBJCIVBSBCMCLIENT_H
