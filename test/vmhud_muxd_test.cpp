// SPDX-License-Identifier: AGPL-3.0-or-later
// Host unit test suite for vmhud_muxd (TI WL1283 UART HCI mux + @vmhud_le IPC).

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <vector>

#include "mux_core.h"

namespace {

struct MockWire {
  std::vector<std::vector<uint8_t>> toChip;
  std::vector<std::vector<uint8_t>> toBds;
  std::vector<std::vector<uint8_t>> toLeHci;
  std::vector<std::pair<uint8_t, uint8_t>> toLeEvents;
  uint32_t lastBaud = 0;
  int bdsReadyCallbacks = 0;

  void clear() {
    toChip.clear();
    toBds.clear();
    toLeHci.clear();
    toLeEvents.clear();
  }
};

void wireMux(vmhud_mux::MuxCore &mux, MockWire &w) {
  vmhud_mux::MuxCallbacks cb{};
  cb.ctx = &w;
  cb.sendChip = [](void *ctx, const uint8_t *d, size_t n) {
    static_cast<MockWire *>(ctx)->toChip.emplace_back(d, d + n);
  };
  cb.sendBds = [](void *ctx, const uint8_t *d, size_t n) {
    static_cast<MockWire *>(ctx)->toBds.emplace_back(d, d + n);
  };
  cb.sendLeHci = [](void *ctx, const uint8_t *d, size_t n) {
    static_cast<MockWire *>(ctx)->toLeHci.emplace_back(d, d + n);
  };
  cb.sendLeEvent = [](void *ctx, uint8_t evtType, uint8_t flags) {
    static_cast<MockWire *>(ctx)->toLeEvents.emplace_back(evtType, flags);
  };
  cb.onChipBaudSwitch = [](void *ctx, uint32_t baud) {
    static_cast<MockWire *>(ctx)->lastBaud = baud;
  };
  cb.onBdsReady = [](void *ctx) {
    static_cast<MockWire *>(ctx)->bdsReadyCallbacks++;
  };
  mux.setCallbacks(cb);
}

void feedCc(vmhud_mux::MuxCore &mux, uint16_t op, uint8_t status, uint64_t nowMs) {
  const uint8_t cc[7] = {
      vmhud_mux::kH4Event, 0x0E, 0x04, 0x01,
      static_cast<uint8_t>(op & 0xFFu),
      static_cast<uint8_t>((op >> 8) & 0xFFu),
      status,
  };
  mux.feedChipBytes(cc, sizeof(cc), nowMs);
}

uint16_t cmdOp(const std::vector<uint8_t> &pkt) {
  assert(pkt.size() >= 4u && pkt[0] == vmhud_mux::kH4Cmd);
  return static_cast<uint16_t>(pkt[1]) | (static_cast<uint16_t>(pkt[2]) << 8);
}

void testBootSetEventMaskBaudSwitchAndLeReady() {
  vmhud_mux::MuxCore mux(115200u, 5000ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  // Before bds_ready, LE client gets EVT_LE_YIELD(BDS_INIT)
  assert(w.toLeEvents.size() == 1u);
  assert(w.toLeEvents[0].first == VMHUD_MUX_EVT_LE_YIELD);
  assert(w.toLeEvents[0].second == VMHUD_YIELD_BDS_INIT);
  w.clear();

  // 1. bds sends HCI_Reset (0x0C03)
  const uint8_t resetCmd[4] = {0x01, 0x03, 0x0C, 0x00};
  mux.feedBdsBytes(resetCmd, sizeof(resetCmd), 200);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x0C03u);
  assert(mux.stats().bdsResets == 1u);
  feedCc(mux, 0x0C03u, 0x00u, 210);
  assert(w.toBds.size() == 1u);
  w.clear();

  // 2. bds sends Set_Event_Mask (0x0C01) without LE Meta bit -> mux merges 0x20 into byte 7
  const uint8_t maskCmd[12] = {0x01, 0x01, 0x0C, 0x08, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x1F};
  mux.feedBdsBytes(maskCmd, sizeof(maskCmd), 300);
  assert(w.toChip.size() == 1u);
  assert(w.toChip[0][11] == 0x3Fu);  // 0x1F | 0x20
  feedCc(mux, 0x0C01u, 0x00u, 310);
  w.clear();

  // 3. bds sends TI baud switch (0xFF36 -> 3000000 = 0x002DC6C0)
  const uint8_t baudCmd[8] = {0x01, 0x36, 0xFF, 0x04, 0xC0, 0xC6, 0x2D, 0x00};
  mux.feedBdsBytes(baudCmd, sizeof(baudCmd), 400);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0xFF36u);
  assert(w.lastBaud == 0u);  // switches only after CC status=0
  feedCc(mux, 0xFF36u, 0x00u, 410);
  assert(w.lastBaud == 3000000u);
  assert(mux.stats().chipBaud == 3000000u);
  w.clear();

  // 4. bds_ready_flag seen -> LE becomes ready after 5s delay and pushes EVT_LE_READY
  mux.onBdsReadyFlagSeen(1000);
  assert(w.bdsReadyCallbacks == 1);
  assert(mux.stats().bdsReady == 1 && mux.stats().leReady == 0);
  mux.tick(5999);
  assert(mux.stats().leReady == 0);
  mux.tick(6000);
  assert(mux.stats().leReady == 1);
  assert(w.toLeEvents.size() == 1u);
  assert(w.toLeEvents[0].first == VMHUD_MUX_EVT_LE_READY);
  printf("  [PASS] testBootSetEventMaskBaudSwitchAndLeReady\n");
}

void testHcillPassThrough() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);

  // Chip sends HCILL GO_TO_SLEEP_IND (0x30) followed immediately by an H4 event
  const uint8_t stream[] = {0x30, 0x04, 0x0F, 0x04, 0x00, 0x01, 0x03, 0x0C};
  mux.feedChipBytes(stream, sizeof(stream), 100);
  assert(w.toBds.size() == 2u);
  assert(w.toBds[0].size() == 1u && w.toBds[0][0] == 0x30u);
  assert(w.toBds[1].size() == 7u && w.toBds[1][0] == 0x04u);
  assert(mux.stats().hcillRx == 1u);

  // bds sends HCILL WAKE_UP_IND (0x32)
  const uint8_t wake = 0x32;
  mux.feedBdsBytes(&wake, 1u, 110);
  assert(w.toChip.size() == 1u && w.toChip[0].size() == 1u && w.toChip[0][0] == 0x32u);
  assert(mux.stats().hcillTx == 1u);
  printf("  [PASS] testHcillPassThrough\n");
}

void testLeFilterAndBdsStrictPriority() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);
  w.clear();

  // Forbidden commands from LE must be blocked and return CC status=0x0C
  const uint8_t leReset[4] = {0x01, 0x03, 0x0C, 0x00};
  mux.onLeHciPacket(leReset, sizeof(leReset), 200);
  assert(w.toChip.empty());
  assert(w.toLeHci.size() == 1u && w.toLeHci[0][6] == 0x0Cu);
  w.clear();

  // Allowed TI VS LE Enable (0xFD5B) from LE
  const uint8_t leEn[6] = {0x01, 0x5B, 0xFD, 0x02, 0x01, 0x01};
  mux.onLeHciPacket(leEn, sizeof(leEn), 300);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0xFD5Bu);

  // While 0xFD5B is in-flight, queue an LE command AND a bds command -> bds MUST go next!
  const uint8_t leAdv[5] = {0x01, 0x0A, 0x20, 0x01, 0x01};
  const uint8_t bdsCmd[4] = {0x01, 0x01, 0x10, 0x00};
  mux.onLeHciPacket(leAdv, sizeof(leAdv), 305);
  mux.feedBdsBytes(bdsCmd, sizeof(bdsCmd), 306);
  assert(w.toChip.size() == 1u);  // still waiting for 0xFD5B CC

  w.clear();
  feedCc(mux, 0xFD5Bu, 0x00u, 310);
  assert(mux.stats().leOn == 1);
  assert(w.toLeHci.size() == 1u);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x1001u);  // bds beat LE!

  w.clear();
  feedCc(mux, 0x1001u, 0x00u, 320);
  assert(w.toBds.size() == 1u);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x200Au);  // now LE goes
  printf("  [PASS] testLeFilterAndBdsStrictPriority\n");
}

void testNocpSplitAclAndDisconnectRouting() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);
  w.clear();

  // LE Connection Complete (handle = 0x0010)
  const uint8_t leConn[7] = {0x04, 0x3E, 0x04, 0x01, 0x00, 0x10, 0x00};
  mux.feedChipBytes(leConn, sizeof(leConn), 200);
  assert(mux.stats().leHandle == 0x0010);
  assert(w.toLeHci.size() == 1u && w.toBds.empty());
  w.clear();

  // Mixed NOCP (Classic 0x0001 count=2, LE 0x0010 count=1)
  const uint8_t nocp[12] = {
      0x04, 0x13, 0x09, 0x02,
      0x01, 0x00, 0x02, 0x00,
      0x10, 0x00, 0x01, 0x00,
  };
  mux.feedChipBytes(nocp, sizeof(nocp), 210);
  assert(w.toBds.size() == 1u && w.toBds[0].size() == 8u);
  assert(w.toBds[0][3] == 0x01u && w.toBds[0][4] == 0x01u);  // only Classic handle
  assert(w.toLeHci.size() == 1u && w.toLeHci[0].size() == 8u);
  assert(w.toLeHci[0][3] == 0x01u && w.toLeHci[0][4] == 0x10u);  // only LE handle
  w.clear();

  // ACL routing
  const uint8_t aclClassic[7] = {0x02, 0x01, 0x20, 0x02, 0x00, 0xAA, 0xBB};
  const uint8_t aclLe[7]      = {0x02, 0x10, 0x20, 0x02, 0x00, 0xCC, 0xDD};
  mux.feedChipBytes(aclClassic, sizeof(aclClassic), 220);
  mux.feedChipBytes(aclLe, sizeof(aclLe), 221);
  assert(w.toBds.size() == 1u && w.toBds[0][5] == 0xAAu);
  assert(w.toLeHci.size() == 1u && w.toLeHci[0][5] == 0xCCu);
  w.clear();

  // Disconnect Classic 0x0001 -> bds only; LE handle stays 0x0010
  const uint8_t discClassic[7] = {0x04, 0x05, 0x04, 0x00, 0x01, 0x00, 0x13};
  mux.feedChipBytes(discClassic, sizeof(discClassic), 230);
  assert(w.toBds.size() == 1u && w.toLeHci.empty() && mux.stats().leHandle == 0x0010);
  w.clear();

  // Disconnect LE 0x0010 -> LE only; leHandle becomes -1
  const uint8_t discLe[7] = {0x04, 0x05, 0x04, 0x00, 0x10, 0x00, 0x08};
  mux.feedChipBytes(discLe, sizeof(discLe), 240);
  assert(w.toLeHci.size() == 1u && w.toBds.empty() && mux.stats().leHandle == -1);
  printf("  [PASS] testNocpSplitAclAndDisconnectRouting\n");
}

void testAvprYieldTeardownAndInstantRecovery() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);

  // Enable LE + connect handle 0x0010
  const uint8_t leEn[6] = {0x01, 0x5B, 0xFD, 0x02, 0x01, 0x01};
  mux.onLeHciPacket(leEn, sizeof(leEn), 150);
  feedCc(mux, 0xFD5Bu, 0x00u, 160);
  const uint8_t leConn[7] = {0x04, 0x3E, 0x04, 0x01, 0x00, 0x10, 0x00};
  mux.feedChipBytes(leConn, sizeof(leConn), 170);
  assert(mux.stats().leOn == 1 && mux.stats().leHandle == 0x0010);
  w.clear();

  // bds sends TI VS AVPR Enable (0xFD92, enable=1)
  const uint8_t avprOn[9] = {0x01, 0x92, 0xFD, 0x05, 0x01, 0x00, 0x01, 0x00, 0x00};
  mux.feedBdsBytes(avprOn, sizeof(avprOn), 300);

  // Immediately pushes EVT_LE_YIELD(AVPR) and holds 0xFD92 while tearing down LE!
  assert(mux.stats().avpr == 1 && mux.stats().leReady == 0);
  assert(w.toLeEvents.size() == 1u);
  assert(w.toLeEvents[0].first == VMHUD_MUX_EVT_LE_YIELD);
  assert(w.toLeEvents[0].second == VMHUD_YIELD_AVPR);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x200Au);  // Adv_Enable(0) first!

  // Complete teardown sequence: 0x200A -> 0x200C -> 0x0406 -> 0xFD5B -> then 0xFD92 released!
  feedCc(mux, 0x200Au, 0x00u, 310);
  assert(cmdOp(w.toChip.back()) == 0x200Cu);
  feedCc(mux, 0x200Cu, 0x00u, 320);
  assert(cmdOp(w.toChip.back()) == 0x0406u);
  const uint8_t csDisc[7] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x06, 0x04};
  mux.feedChipBytes(csDisc, sizeof(csDisc), 330);
  assert(cmdOp(w.toChip.back()) == 0xFD5Bu);
  feedCc(mux, 0xFD5Bu, 0x00u, 340);
  assert(mux.stats().leOn == 0);
  assert(cmdOp(w.toChip.back()) == 0xFD92u);  // Held bds AVPR command released!
  feedCc(mux, 0xFD92u, 0x00u, 350);
  w.clear();

  // bds disables AVPR (0xFD92, enable=0) -> instant EVT_LE_READY push!
  const uint8_t avprOff[9] = {0x01, 0x92, 0xFD, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00};
  mux.feedBdsBytes(avprOff, sizeof(avprOff), 500);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0xFD92u);
  feedCc(mux, 0xFD92u, 0x00u, 510);
  assert(mux.stats().avpr == 0 && mux.stats().leReady == 1);
  assert(w.toLeEvents.size() == 1u && w.toLeEvents[0].first == VMHUD_MUX_EVT_LE_READY);
  printf("  [PASS] testAvprYieldTeardownAndInstantRecovery\n");
}

void testAvprWhileLeEnableInFlight() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);
  w.clear();

  // LE sends 0xFD5B(1) — in-flight, stats.leOn is still 0 until CC returns.
  const uint8_t leEn[6] = {0x01, 0x5B, 0xFD, 0x02, 0x01, 0x01};
  mux.onLeHciPacket(leEn, sizeof(leEn), 150);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0xFD5Bu);
  assert(mux.stats().leOn == 0);
  w.clear();

  // bds sends AVPR enable (0xFD92, enable=1) while 0xFD5B(1) is still in-flight!
  const uint8_t avprOn[9] = {0x01, 0x92, 0xFD, 0x05, 0x01, 0x00, 0x01, 0x00, 0x00};
  mux.feedBdsBytes(avprOn, sizeof(avprOn), 155);
  assert(w.toChip.empty());  // must wait for 0xFD5B(1) CC, then tear down LE first
  assert(w.toLeEvents.size() == 1u && w.toLeEvents[0].first == VMHUD_MUX_EVT_LE_YIELD);

  // CC for 0xFD5B(1) arrives -> mux MUST run LE teardown before releasing 0xFD92!
  feedCc(mux, 0xFD5Bu, 0x00u, 160);
  assert(mux.stats().leOn == 1);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x200Au);
  feedCc(mux, 0x200Au, 0x00u, 170);
  assert(cmdOp(w.toChip.back()) == 0x200Cu);
  feedCc(mux, 0x200Cu, 0x00u, 180);
  assert(cmdOp(w.toChip.back()) == 0xFD5Bu);
  feedCc(mux, 0xFD5Bu, 0x00u, 190);
  assert(mux.stats().leOn == 0);
  assert(cmdOp(w.toChip.back()) == 0xFD92u);  // AVPR only sent after LE is off!
  printf("  [PASS] testAvprWhileLeEnableInFlight\n");
}

void testLeHandleClearedOnTiVsLeDisable() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);

  const uint8_t leEn[6] = {0x01, 0x5B, 0xFD, 0x02, 0x01, 0x01};
  mux.onLeHciPacket(leEn, sizeof(leEn), 110);
  feedCc(mux, 0xFD5Bu, 0x00u, 120);
  const uint8_t leConn[7] = {0x04, 0x3E, 0x04, 0x01, 0x00, 0x10, 0x00};
  mux.feedChipBytes(leConn, sizeof(leConn), 130);
  assert(mux.stats().leHandle == 0x0010);
  w.clear();

  // Client disconnects while a queued LE command is still pending:
  // leCmdQ_ must be cleared and teardown runs 0x200A, 0x200C, 0x0406, 0xFD5B(0).
  // Even without a Disconnection Complete (0x05) event, 0xFD5B(0) CC must clear leHandle!
  const uint8_t staleAdv[5] = {0x01, 0x0A, 0x20, 0x01, 0x01};
  const uint8_t badLenCmd[5] = {0x01, 0x0A, 0x20, 0x05, 0x01};  // truncated H4 cmd
  mux.onLeHciPacket(badLenCmd, sizeof(badLenCmd), 195);
  assert(w.toChip.empty() && mux.stats().leDropPkts == 1u);
  mux.onLeHciPacket(staleAdv, sizeof(staleAdv), 196);
  // 196 sent staleAdv in-flight; queue a second one behind it before disconnect
  mux.onLeHciPacket(staleAdv, sizeof(staleAdv), 197);
  w.clear();
  mux.setLeClientConnected(false, 200);
  // Complete the in-flight staleAdv -> teardown must run, queued staleAdv must NOT!
  feedCc(mux, 0x200Au, 0x00u, 205);
  assert(cmdOp(w.toChip.back()) == 0x200Au && w.toChip.back()[4] == 0x00u);
  feedCc(mux, 0x200Au, 0x00u, 210);
  feedCc(mux, 0x200Cu, 0x00u, 220);
  const uint8_t csDisc[7] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x06, 0x04};
  mux.feedChipBytes(csDisc, sizeof(csDisc), 230);
  assert(cmdOp(w.toChip.back()) == 0xFD5Bu);
  w.clear();
  feedCc(mux, 0xFD5Bu, 0x00u, 240);
  assert(mux.stats().leOn == 0 && mux.stats().leHandle == -1);
  assert(w.toChip.empty());  // stale queued LE command was cleared!
  printf("  [PASS] testLeHandleClearedOnTiVsLeDisable\n");
}

void testUnsolicitedNopCcDoesNotHijackInFlight() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);
  w.clear();

  // LE sends 0x200A
  const uint8_t leAdv[5] = {0x01, 0x0A, 0x20, 0x01, 0x01};
  mux.onLeHciPacket(leAdv, sizeof(leAdv), 150);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x200Au);
  w.clear();

  // Chip sends unsolicited NOP CC (0x0000) -> goes to bds, does NOT clear LE in-flight!
  feedCc(mux, 0x0000u, 0x00u, 155);
  assert(w.toBds.size() == 1u && w.toLeHci.empty());
  w.clear();

  // Real CC for 0x200A arrives -> still routed to LE, NOT leaked to bds!
  feedCc(mux, 0x200Au, 0x00u, 160);
  assert(w.toLeHci.size() == 1u && w.toBds.empty());
  printf("  [PASS] testUnsolicitedNopCcDoesNotHijackInFlight\n");
}

void testBackToBackAvprEnableDisableWhileHeld() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);

  const uint8_t leEn[6] = {0x01, 0x5B, 0xFD, 0x02, 0x01, 0x01};
  mux.onLeHciPacket(leEn, sizeof(leEn), 110);
  feedCc(mux, 0xFD5Bu, 0x00u, 120);
  w.clear();

  // bds sends AVPR enable=1 (held during teardown) followed immediately by AVPR enable=0
  const uint8_t avprOn[9]  = {0x01, 0x92, 0xFD, 0x05, 0x01, 0x00, 0x01, 0x00, 0x00};
  const uint8_t avprOff[9] = {0x01, 0x92, 0xFD, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00};
  mux.feedBdsBytes(avprOn, sizeof(avprOn), 200);
  mux.feedBdsBytes(avprOff, sizeof(avprOff), 205);

  // Teardown finishes: 0x200A -> 0x200C -> 0xFD5B(0)
  feedCc(mux, 0x200Au, 0x00u, 210);
  feedCc(mux, 0x200Cu, 0x00u, 220);
  feedCc(mux, 0xFD5Bu, 0x00u, 230);

  // Held AVPR enable=1 MUST go before enable=0, and LE must NOT re-enable on enable=1 CC!
  assert(cmdOp(w.toChip.back()) == 0xFD92u && w.toChip.back()[4] == 0x01u);
  w.clear();
  feedCc(mux, 0xFD92u, 0x00u, 240);
  assert(mux.stats().avpr == 1 && mux.stats().leReady == 0);
  assert(w.toLeEvents.empty());
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0xFD92u && w.toChip[0][4] == 0x00u);

  // Now enable=0 CC completes -> avpr=0 and EVT_LE_READY is pushed!
  w.clear();
  feedCc(mux, 0xFD92u, 0x00u, 250);
  assert(mux.stats().avpr == 0 && mux.stats().leReady == 1);
  assert(w.toLeEvents.size() == 1u && w.toLeEvents[0].first == VMHUD_MUX_EVT_LE_READY);
  printf("  [PASS] testBackToBackAvprEnableDisableWhileHeld\n");
}

void testCmdTimeoutRecovery() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  MockWire w;
  wireMux(mux, w);
  mux.setLeClientConnected(true, 100);
  mux.onBdsReadyFlagSeen(100);
  w.clear();

  // LE sends a command that never gets CC; bds queues a command behind it.
  const uint8_t leAdv[5] = {0x01, 0x0A, 0x20, 0x01, 0x01};
  const uint8_t bdsCmd[4] = {0x01, 0x01, 0x10, 0x00};
  mux.onLeHciPacket(leAdv, sizeof(leAdv), 1000);
  mux.feedBdsBytes(bdsCmd, sizeof(bdsCmd), 1010);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x200Au);

  // After 4000ms timeout, tick() recovers and dispatches bds command.
  w.clear();
  mux.tick(5000);
  assert(mux.stats().leCmdTimeouts == 1u);
  assert(w.toChip.size() == 1u && cmdOp(w.toChip[0]) == 0x1001u);
  printf("  [PASS] testCmdTimeoutRecovery\n");
}

void testStatsJsonFormat() {
  vmhud_mux::MuxCore mux(3000000u, 0ull);
  char buf[512];
  size_t n = mux.formatStatsJson(buf, sizeof(buf), 42u);
  assert(n > 0u);
  assert(strstr(buf, "\"mux\":\"vmhud_muxd\"") != nullptr);
  assert(strstr(buf, "\"chip_baud\":3000000") != nullptr);
  assert(strstr(buf, "\"le_handle\":-1") != nullptr);
  printf("  [PASS] testStatsJsonFormat\n");
}

}  // namespace

int main() {
  printf("Running vmhud_muxd host unit tests...\n");
  testBootSetEventMaskBaudSwitchAndLeReady();
  testHcillPassThrough();
  testLeFilterAndBdsStrictPriority();
  testNocpSplitAclAndDisconnectRouting();
  testAvprYieldTeardownAndInstantRecovery();
  testAvprWhileLeEnableInFlight();
  testLeHandleClearedOnTiVsLeDisable();
  testUnsolicitedNopCcDoesNotHijackInFlight();
  testBackToBackAvprEnableDisableWhileHeld();
  testCmdTimeoutRecovery();
  testStatsJsonFormat();
  printf("All vmhud_muxd tests passed!\n");
  return 0;
}
