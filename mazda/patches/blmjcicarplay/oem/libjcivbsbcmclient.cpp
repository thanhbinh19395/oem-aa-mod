// SPDX-License-Identifier: AGPL-3.0-or-later
//
// CarPlay -> HUD bridge for Mazda Connect (CMU150).
//
// Self-resolving thunk for libjcivbsbcmclient (`VBS_BCM_CarSpeedResp_enable`).
// See libjcivbsbcmclient.h for the verified FW 74.00.324A ABI.

#define LOG_TAG "LIBJCIVBSBCMCLIENT"
#include "../log.h"

#include "libjcivbsbcmclient.h"
#include "oem_thunk.h"

#include <dlfcn.h>

namespace {

void *oem_sym(const char *name)
{
    static void *handle = dlopen("libjcivbsbcmclient.so",
                                 RTLD_NOW | RTLD_GLOBAL);
    void *sym = dlsym(handle ? handle : RTLD_DEFAULT, name);
    if (sym == nullptr) {
        LOGW("oem: dlsym(%s) failed: %s", name, dlerror());
    }
    return sym;
}

} // namespace

OEM_THUNK(int, VBS_BCM_CarSpeedResp_enable,
          (void *conn, int enable, VbsBcmUint32Cb cb, void *user),
          (conn, enable, cb, user), -1)
