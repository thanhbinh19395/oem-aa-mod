/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Shared binary IPC packet sent over the abstract AF_UNIX SOCK_DGRAM socket
 * (@vmhud_hud) from vmhud_bled / splim_seriald to blmjcicarplay (hud_send.cpp).
 *
 * C (gnu11) and C++11 compatible, fixed 228-byte layout with zero implicit
 * padding on ARM32 and x86_64.
 */

#ifndef LIBPATCH_COMMON_VMHUD_IPC_H
#define LIBPATCH_COMMON_VMHUD_IPC_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VMHUD_IPC_MAGIC_0   'V'
#define VMHUD_IPC_MAGIC_1   'M'
#define VMHUD_IPC_MAGIC_2   'H'
#define VMHUD_IPC_MAGIC_3   '1'
#define VMHUD_IPC_VERSION   1u
#define VMHUD_IPC_MAX_ROAD  192u

#define VMHUD_IPC_FLAG_OVER 0x01u
#define VMHUD_IPC_FLAG_NAV  0x02u
#define VMHUD_IPC_FLAG_LANE 0x04u
#define VMHUD_IPC_FLAG_NEXT 0x08u

typedef struct VmhudIpcPacket {
    uint8_t  magic[4];      /* 'V', 'M', 'H', '1' */
    uint8_t  version;       /* VMHUD_IPC_VERSION */
    uint8_t  flags;         /* VMHUD_IPC_FLAG_* */
    uint8_t  splim;         /* 0 or 5..200 km/h */
    uint8_t  nav_icon;      /* 0 or 1..60 */
    uint32_t nav_dist_m;    /* 0..999000 m */
    uint32_t next_id;       /* monotonic alert id (>= 1 when NEXT set) */
    uint8_t  next_limit;    /* 0 or 5..200 km/h */
    uint8_t  over_tol;      /* overspeed tolerance 0..20 km/h (default 0) */
    uint8_t  reserved0[2];  /* explicit alignment padding */
    uint32_t next_dist_m;   /* 0..999000 m */
    uint8_t  lanes[8];      /* OEM lane codes 0..70 */
    uint8_t  road_len;      /* 0..VMHUD_IPC_MAX_ROAD */
    uint8_t  reserved1[3];  /* explicit alignment padding */
    char     road[VMHUD_IPC_MAX_ROAD]; /* UTF-8 road name, NUL-padded */
} VmhudIpcPacket;

#ifdef __cplusplus
static_assert(sizeof(VmhudIpcPacket) == 228u, "VmhudIpcPacket must be 228 bytes");
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(VmhudIpcPacket) == 228u, "VmhudIpcPacket must be 228 bytes");
#endif

static inline void vmhud_ipc_init(VmhudIpcPacket *pkt)
{
    if (!pkt) return;
    memset(pkt, 0, sizeof(*pkt));
    pkt->magic[0] = (uint8_t)VMHUD_IPC_MAGIC_0;
    pkt->magic[1] = (uint8_t)VMHUD_IPC_MAGIC_1;
    pkt->magic[2] = (uint8_t)VMHUD_IPC_MAGIC_2;
    pkt->magic[3] = (uint8_t)VMHUD_IPC_MAGIC_3;
    pkt->version  = (uint8_t)VMHUD_IPC_VERSION;
}

static inline void vmhud_ipc_set_road(VmhudIpcPacket *pkt, const char *road)
{
    if (!pkt) return;
    memset(pkt->road, 0, sizeof(pkt->road));
    if (!road || !road[0]) {
        pkt->road_len = 0u;
        return;
    }
    size_t n = strnlen(road, VMHUD_IPC_MAX_ROAD);
    if (n == VMHUD_IPC_MAX_ROAD && road[n] != '\0') {
        while (n > 0u && (((uint8_t)road[n]) & 0xC0u) == 0x80u) {
            --n;
        }
    }
    if (n > 0u) {
        memcpy(pkt->road, road, n);
    }
    pkt->road_len = (uint8_t)n;
}

static inline int vmhud_ipc_validate(const void *buf, size_t len)
{
    const VmhudIpcPacket *p;
    size_t i;
    if (!buf || len != sizeof(VmhudIpcPacket)) return 0;
    p = (const VmhudIpcPacket *)buf;
    if (p->magic[0] != (uint8_t)VMHUD_IPC_MAGIC_0 ||
        p->magic[1] != (uint8_t)VMHUD_IPC_MAGIC_1 ||
        p->magic[2] != (uint8_t)VMHUD_IPC_MAGIC_2 ||
        p->magic[3] != (uint8_t)VMHUD_IPC_MAGIC_3 ||
        p->version  != (uint8_t)VMHUD_IPC_VERSION) {
        return 0;
    }
    if (p->road_len > (uint8_t)VMHUD_IPC_MAX_ROAD) return 0;
    if (p->splim != 0u && (p->splim < 5u || p->splim > 200u)) return 0;
    if (p->nav_icon > 60u) return 0;
    if (p->nav_dist_m > 999000u) return 0;
    if (p->next_limit != 0u && (p->next_limit < 5u || p->next_limit > 200u)) return 0;
    if (p->over_tol > 20u) return 0;
    if (p->next_dist_m > 999000u) return 0;
    for (i = 0u; i < 8u; ++i) {
        if (p->lanes[i] > 70u) return 0;
    }
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* LIBPATCH_COMMON_VMHUD_IPC_H */
