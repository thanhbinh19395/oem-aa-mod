// SPDX-License-Identifier: AGPL-3.0-or-later
//
// CarPlay -> HUD bridge for Mazda Connect (CMU150).
//
// Self-resolving thunk for libjcivbsvdtclient (`VBS_VDT_Veh_V_ActlEng_enable`).
// See libjcivbsvdtclient.h for the verified FW 74.00.324A ABI.

#define LOG_TAG "LIBJCIVBSVDTCLIENT"
#include "../log.h"

#include "libjcivbsvdtclient.h"
#include "oem_thunk.h"

#include <dlfcn.h>

namespace {

void *oem_sym(const char *name)
{
    static void *handle = dlopen("libjcivbsvdtclient.so",
                                 RTLD_NOW | RTLD_GLOBAL);
    void *sym = dlsym(handle ? handle : RTLD_DEFAULT, name);
    if (sym == nullptr) {
        LOGW("oem: dlsym(%s) failed: %s", name, dlerror());
    }
    return sym;
}

} // namespace

OEM_THUNK(int, VBS_VDT_Veh_V_ActlEng_enable,
          (void *conn, int enable, VbsVdtUint16Cb cb, void *user),
          (conn, enable, cb, user), -1)
