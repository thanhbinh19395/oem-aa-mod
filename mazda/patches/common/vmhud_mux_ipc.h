// SPDX-License-Identifier: AGPL-3.0-or-later
// Framed binary IPC protocol over abstract AF_UNIX SOCK_SEQPACKET (@vmhud_le)
// between vmhud_muxd (UART HCI mux for TI WL1283) and vmhud_bled (BLE GATT).
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VMHUD_MUX_SOCK_NAME "vmhud_le"
#define VMHUD_MUX_MAX_PAYLOAD 520u

enum VmhudMuxMsgType {
  VMHUD_MUX_MSG_HCI_PKT  = 0x01,  // Bidirectional: payload is complete H4 packet
  VMHUD_MUX_EVT_LE_READY = 0x02,  // Mux -> BLE: LE radio is available (flags: bit0 = le_on)
  VMHUD_MUX_EVT_LE_YIELD = 0x03,  // Mux -> BLE: LE radio yielded/reset (flags: VmhudMuxYieldReason)
  VMHUD_MUX_REQ_STATS    = 0x04,  // BLE/diag -> Mux: request on-demand JSON status snapshot
  VMHUD_MUX_RSP_STATS    = 0x05,  // Mux -> BLE/diag: UTF-8 JSON status snapshot
};

enum VmhudMuxYieldReason {
  VMHUD_YIELD_NONE      = 0x00,
  VMHUD_YIELD_AVPR      = 0x01,  // bds enabled TI WL1283 AVPR (0xFD92)
  VMHUD_YIELD_BDS_RESET = 0x02,  // bds issued HCI_Reset (0x0C03)
  VMHUD_YIELD_BDS_INIT  = 0x03,  // bds not yet ready / delay window
  VMHUD_YIELD_CLIENT    = 0x04,  // LE client reconnected / reset
};

typedef struct VmhudMuxMsgHdr {
  uint8_t  type;
  uint8_t  flags;
  uint16_t len;
} VmhudMuxMsgHdr;

#ifdef __cplusplus
}
#endif
