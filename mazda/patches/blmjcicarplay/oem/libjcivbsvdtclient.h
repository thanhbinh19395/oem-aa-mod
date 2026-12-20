// SPDX-License-Identifier: AGPL-3.0-or-later
//
// CarPlay -> HUD bridge for Mazda Connect (CMU150).
//
// OEM D-Bus VDT bindings (libjcivbsvdtclient, layered on libjcidbus).
//
// Self-resolving thunk for subscribing to the CAN vehicle speed signal
// `Veh_V_ActlEng` on `com.jci.vbs.vdt`. If the library or symbol is missing,
// the thunk degrades to a benign failure return (-1) instead of crashing.
//
// ABI verified from Mazda Connect FW 74.00.324A (libjcivbsvdtclient.so):
//   - `VBS_VDT_Veh_V_ActlEng_enable(conn, enable, cb, user)` -> int (0 = OK)
//   - Signal handler: `signal_vbs_vdt_uint16` -> cb(conn, raw, user)
//   - Units: 0.01 km/h per LSB; 0xFFFF indicates invalid/unavailable.

#ifndef LIBPATCH_BLMJCICARPLAY_LIBJCIVBSVDTCLIENT_H
#define LIBPATCH_BLMJCICARPLAY_LIBJCIVBSVDTCLIENT_H

#include <stdint.h>

extern "C" {

typedef void (*VbsVdtUint16Cb)(void *conn, uint16_t val, void *user);

int VBS_VDT_Veh_V_ActlEng_enable(void *conn, int enable,
                                 VbsVdtUint16Cb cb, void *user);

}  // extern "C"

#endif  // LIBPATCH_BLMJCICARPLAY_LIBJCIVBSVDTCLIENT_H
