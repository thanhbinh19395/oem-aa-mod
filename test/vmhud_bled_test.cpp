// SPDX-License-Identifier: AGPL-3.0-or-later
// Host unit test suite for vmhud_bled (AES-128-CBC, ATT/GATT server,
// HCI L2CAP reassembly, H50 handshake & telemetry, CPH 0xA7, FFFA/FFFB log pull).

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <vector>
#include <string>
#include <zlib.h>

#include "aes128.h"
#include "ble_gatt_server.h"
#include "common/vmhud_ipc.h"
#include "esp32_serial_bridge.h"
#include "hci_le_transport.h"
#include "osd_ws_server.h"
#include "tpms_c33.h"
#include "vmhud_engine.h"

namespace {

uint32_t crc32Full(const uint8_t *data, size_t len) {
  static const uint32_t kTbl[16] = {
      0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
      0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
      0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
      0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu,
  };
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    crc = (crc >> 4) ^ kTbl[crc & 0x0Fu];
    crc = (crc >> 4) ^ kTbl[crc & 0x0Fu];
  }
  return crc ^ 0xFFFFFFFFu;
}

void testAes128CbcNistAndH50() {
  // NIST SP 800-38A F.2.1 CBC-AES128 Encrypt/Decrypt vector
  static const uint8_t key[16] = {
      0x2b,0x7e,0x15,0x16,0x28,0xae,0xd2,0xa6,
      0xab,0xf7,0x15,0x88,0x09,0xcf,0x4f,0x3c
  };
  static const uint8_t iv[16] = {
      0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,
      0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f
  };
  static const uint8_t pt[32] = {
      0x6b,0xc1,0xbe,0xe2,0x2e,0x40,0x9f,0x96,0xe9,0x3d,0x7e,0x11,0x73,0x93,0x17,0x2a,
      0xae,0x2d,0x8a,0x57,0x1e,0x03,0xac,0x9c,0x9e,0xb7,0x6f,0xac,0x45,0xaf,0x8e,0x51
  };
  static const uint8_t ctExpected[32] = {
      0x76,0x49,0xab,0xac,0x81,0x19,0xb2,0x46,0xce,0xe9,0x8e,0x9b,0x12,0xe9,0x19,0x7d,
      0x50,0x86,0xcb,0x9b,0x50,0x72,0x19,0xee,0x95,0xdb,0x11,0x3a,0x91,0x76,0x78,0xb2
  };

  uint8_t buf[32];
  memcpy(buf, pt, sizeof(pt));
  // Test in-place encryption & decryption (in == out aliasing)
  assert(vmhud_ble::aes128Cbc(true, key, iv, buf, buf, sizeof(buf)));
  assert(memcmp(buf, ctExpected, sizeof(ctExpected)) == 0);
  assert(vmhud_ble::aes128Cbc(false, key, iv, buf, buf, sizeof(buf)));
  assert(memcmp(buf, pt, sizeof(pt)) == 0);

  // H50 frame round-trip
  uint8_t enc[64];
  const uint8_t payload[5] = {60, 0, 0, 0, 0};
  size_t n = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, payload, sizeof(payload), 0x12345678u,
      enc, sizeof(enc), vmhud_ble::aes128Cbc, false);
  assert(n == 16u);
  uint8_t plain[64];
  vmhud::H50Frame frame;
  assert(vmhud::h50DecryptAndParse(enc, n, vmhud_ble::aes128Cbc, plain, sizeof(plain), frame));
  assert(frame.command == vmhud::kH50CmdSpeedLimitAndStick);
  assert(frame.timestamp == 0x12345678u);
  assert(frame.payloadSize == 5u);
  assert(frame.payload[0] == 60);
  printf("  [PASS] testAes128CbcNistAndH50\n");
}

struct MockHarness {
  vmhud_ble::BleGattServer gatt{"VIETMAP-HUD-H50"};
  vmhud_ble::VmhudEngine *engine = nullptr;

  std::vector<std::vector<uint8_t>> attTx;
  std::vector<std::vector<uint8_t>> h50Notifies;
  std::vector<std::vector<uint8_t>> cphNotifies;
  std::vector<std::vector<uint8_t>> cphLogNotifies;

  int lastSplim = 0;
  int clearSplimCount = 0;
  int overState = 0;
  uint32_t lastNextId = 0;
  int lastNextLim = 0;
  uint32_t lastNextDist = 0;
  int clearNextCount = 0;
  int lastNavIcon = 0;
  uint32_t lastNavDist = 0;
  std::string lastNavRoad;
  int clearNavCount = 0;
  uint8_t lastLanes[8] = {};
  int writeLaneCount = 0;
  int clearLaneCount = 0;
  std::vector<char> wakeCodes;
  int debugSet = -1;
  int lastOverTol = -1;
  int disconnectCount = 0;
  int wakeBeaconStarts = 0;
  int wakeBeaconStops = 0;
  uint64_t nowMs = 1000;
};

void hSendAtt(void *ctx, const uint8_t *pdu, size_t len) {
  auto *h = static_cast<MockHarness *>(ctx);
  std::vector<uint8_t> v(pdu, pdu + len);
  h->attTx.push_back(v);
  if (len >= 3 && pdu[0] == vmhud_ble::kAttHandleValNotify) {
    uint16_t hdl = static_cast<uint16_t>(pdu[1]) | (static_cast<uint16_t>(pdu[2]) << 8);
    std::vector<uint8_t> val(pdu + 3, pdu + len);
    if (hdl == vmhud_ble::kHdlH50NotifyVal) h->h50Notifies.push_back(val);
    else if (hdl == vmhud_ble::kHdlCphTelVal) h->cphNotifies.push_back(val);
    else if (hdl == vmhud_ble::kHdlCphLogVal) h->cphLogNotifies.push_back(val);
  }
}

void hOnH50Write(void *ctx, const uint8_t *d, size_t n) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->engine->onH50Write(d, n, h->nowMs);
}
void hOnH50Sub(void *ctx, uint16_t cccd) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->engine->onH50SubChange(cccd, h->nowMs);
}
void hOnCphCtrl(void *ctx, const uint8_t *d, size_t n) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->engine->onCphCtrlWrite(d, n, h->nowMs);
}
void hOnCphSub(void *ctx, uint16_t cccd) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->engine->onCphSubChange(cccd, h->nowMs);
}
void hOnCphLogSub(void *ctx, uint16_t cccd) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->engine->onCphLogSubChange(cccd);
}

void hWriteSplim(void *ctx, int lim) { static_cast<MockHarness *>(ctx)->lastSplim = lim; }
void hClearSplim(void *ctx) { auto *h = static_cast<MockHarness *>(ctx); h->lastSplim = 0; h->clearSplimCount++; }
void hWriteOver(void *ctx) { static_cast<MockHarness *>(ctx)->overState = 1; }
void hClearOver(void *ctx) { static_cast<MockHarness *>(ctx)->overState = 0; }
void hWriteNext(void *ctx, uint32_t id, int lim, uint32_t dist) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->lastNextId = id; h->lastNextLim = lim; h->lastNextDist = dist;
}
void hClearNext(void *ctx) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->lastNextId = 0; h->lastNextLim = 0; h->clearNextCount++;
}
void hWriteNav(void *ctx, int icon, uint32_t dist, const char *road) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->lastNavIcon = icon; h->lastNavDist = dist; h->lastNavRoad = road ? road : "";
}
void hClearNav(void *ctx) {
  auto *h = static_cast<MockHarness *>(ctx);
  h->lastNavIcon = 0; h->lastNavRoad.clear(); h->clearNavCount++;
}
void hWriteLane(void *ctx, const uint8_t lanes[8]) {
  auto *h = static_cast<MockHarness *>(ctx);
  memcpy(h->lastLanes, lanes, 8);
  h->writeLaneCount++;
}
void hClearLane(void *ctx) {
  auto *h = static_cast<MockHarness *>(ctx);
  memset(h->lastLanes, 0, 8);
  h->clearLaneCount++;
}
void hWakeHud(void *ctx, char code) { static_cast<MockHarness *>(ctx)->wakeCodes.push_back(code); }
void hSetDebug(void *ctx, int en) { static_cast<MockHarness *>(ctx)->debugSet = en; }
void hSetOverTol(void *ctx, uint8_t tol) { static_cast<MockHarness *>(ctx)->lastOverTol = static_cast<int>(tol); }
void hDisc(void *ctx) { static_cast<MockHarness *>(ctx)->disconnectCount++; }
void hStartWake(void *ctx, uint32_t) { static_cast<MockHarness *>(ctx)->wakeBeaconStarts++; }
void hStopWake(void *ctx) { static_cast<MockHarness *>(ctx)->wakeBeaconStops++; }

void wireHarness(MockHarness &h, vmhud_ble::VmhudEngine &eng) {
  h.engine = &eng;
  vmhud_ble::GattCallbacks gcb;
  gcb.ctx = &h;
  gcb.sendAtt = hSendAtt;
  gcb.onH50Write = hOnH50Write;
  gcb.onH50SubChange = hOnH50Sub;
  gcb.onCphCtrlWrite = hOnCphCtrl;
  gcb.onCphSubChange = hOnCphSub;
  gcb.onCphLogSubChange = hOnCphLogSub;
  h.gatt.setCallbacks(gcb);

  vmhud_ble::EngineCallbacks ecb;
  ecb.ctx = &h;
  ecb.writeSplim = hWriteSplim;
  ecb.clearSplim = hClearSplim;
  ecb.writeOver = hWriteOver;
  ecb.clearOver = hClearOver;
  ecb.writeNextSplim = hWriteNext;
  ecb.clearNextSplim = hClearNext;
  ecb.writeNav = hWriteNav;
  ecb.clearNav = hClearNav;
  ecb.writeLane = hWriteLane;
  ecb.clearLane = hClearLane;
  ecb.wakeHud = hWakeHud;
  ecb.setDebugMode = hSetDebug;
  ecb.setOverTol = hSetOverTol;
  ecb.disconnectAcl = hDisc;
  ecb.startWakeBeacon = hStartWake;
  ecb.stopWakeBeacon = hStopWake;
  eng.setCallbacks(ecb);
}

void testGattDiscoveryAndH50EndToEnd() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/tmp/nonexistent_bridge.log", "/tmp/nonexistent_bled.log");
  wireHarness(h, eng);
  eng.onBleConnect(h.nowMs);

  // 1. Exchange MTU -> 247
  {
    const uint8_t req[3] = {vmhud_ble::kAttExchangeMtuReq, 247, 0};
    h.attTx.clear();
    h.gatt.handleAttPdu(req, sizeof(req));
    assert(h.attTx.size() == 1);
    assert(h.attTx[0][0] == vmhud_ble::kAttExchangeMtuRsp);
    assert(h.gatt.mtu() == 247);
  }

  // 2. Primary Service Discovery (Read By Group Type 0x2800) finds FFFF and FFF8
  {
    const uint8_t req[7] = {vmhud_ble::kAttReadByGroupReq, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x28};
    h.attTx.clear();
    h.gatt.handleAttPdu(req, sizeof(req));
    assert(h.attTx.size() == 1);
    assert(h.attTx[0][0] == vmhud_ble::kAttReadByGroupRsp);
    // Should contain 4 primary services (1800, 1801, FFFF, FFF8) -> 2 + 4*6 = 26 bytes
    assert(h.attTx[0].size() == 26u);
  }

  // 3. Find By Type Value for FFF8
  {
    const uint8_t req[9] = {vmhud_ble::kAttFindByTypeValReq, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x28, 0xF8, 0xFF};
    h.attTx.clear();
    h.gatt.handleAttPdu(req, sizeof(req));
    assert(h.attTx.size() == 1);
    assert(h.attTx[0][0] == vmhud_ble::kAttFindByTypeValRsp);
    uint16_t start = static_cast<uint16_t>(h.attTx[0][1]) | (static_cast<uint16_t>(h.attTx[0][2]) << 8);
    assert(start == vmhud_ble::kHdlCphSvc);
  }

  // 4. Subscribe H50 1234 CCCD
  {
    const uint8_t req[5] = {vmhud_ble::kAttWriteReq, vmhud_ble::kHdlH50NotifyCccd, 0x00, 0x01, 0x00};
    h.attTx.clear();
    h.gatt.handleAttPdu(req, sizeof(req));
    assert(h.attTx.size() == 1 && h.attTx[0][0] == vmhud_ble::kAttWriteRsp);
  }

  // 5. Subscribe CPH FFF9 CCCD
  {
    const uint8_t req[5] = {vmhud_ble::kAttWriteReq, vmhud_ble::kHdlCphTelCccd, 0x00, 0x01, 0x00};
    h.gatt.handleAttPdu(req, sizeof(req));
    assert(h.gatt.cphTelCccd() == 1);
  }

  // 6. Send H50 handshake (0xFB, 0xFC, 0x24) via PrepareWrite + ExecuteWrite on 9ABC
  for (uint8_t cmd : {vmhud::kH50CmdQuerySerial, vmhud::kH50CmdQueryVersion, vmhud::kH50CmdQueryObdVersion}) {
    uint8_t frame[32];
    size_t flen = vmhud::h50BuildEncryptedFrame(cmd, nullptr, 0, 1700000000u, frame, sizeof(frame),
                                                vmhud_ble::aes128Cbc, false);
    assert(flen == 16u);
    uint8_t wcmd[3 + 16];
    wcmd[0] = vmhud_ble::kAttWriteCmd;
    wcmd[1] = vmhud_ble::kHdlH50WriteVal;
    wcmd[2] = 0x00;
    memcpy(wcmd + 3, frame, flen);
    h.gatt.handleAttPdu(wcmd, sizeof(wcmd));
    h.nowMs += 20;
    eng.tick(h.nowMs);
  }
  assert(h.h50Notifies.size() == 3u);
  assert(eng.vietmapActive());

  // Decrypt first reply (0xFB serial) and check payload
  {
    uint8_t plain[64];
    vmhud::H50Frame rf;
    assert(vmhud::h50DecryptAndParse(h.h50Notifies[0].data(), h.h50Notifies[0].size(),
                                     vmhud_ble::aes128Cbc, plain, sizeof(plain), rf));
    assert(rf.command == vmhud::kH50CmdQuerySerial);
    assert(rf.payloadSize == strlen("VMS3SM000001"));
    assert(memcmp(rf.payload, "VMS3SM000001", rf.payloadSize) == 0);
  }

  // 7. Send Speed Limit (60 km/h) + sticky No Passing, Upcoming (50 km/h @ 250m + Toll @ 400m),
  //    Roundabout Left @ 180m "Nguyễn Văn Linh", and GPS speed 68 km/h -> triggers OVER 1
  {
    uint8_t spPayload[5] = {60, vmhud::kH50StickyNoPassingIn, vmhud::kH50StickyNoParkingOdd, 0, 0};
    uint8_t frame[64];
    size_t n = vmhud::h50BuildEncryptedFrame(vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload),
                                             1700000001u, frame, sizeof(frame), vmhud_ble::aes128Cbc, false);
    uint8_t wcmd[3 + 64] = {vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlH50WriteVal, 0x00};
    memcpy(wcmd + 3, frame, n);
    h.gatt.handleAttPdu(wcmd, 3 + n);

    uint8_t upPayload[10] = {
        vmhud::kH50AlertSpeedLimit, 0x00, 0x00, 250, 50,
        vmhud::kH50AlertTollFee, 0x00, 0x01, 0x90, 0  // 400m
    };
    n = vmhud::h50BuildEncryptedFrame(vmhud::kH50CmdUpcomingAlert, upPayload, sizeof(upPayload),
                                      1700000002u, frame, sizeof(frame), vmhud_ble::aes128Cbc, false);
    memcpy(wcmd + 3, frame, n);
    h.gatt.handleAttPdu(wcmd, 3 + n);

    const char *road = "Nguyễn Văn Linh";
    uint8_t dirPayload[6 + 32] = {vmhud::kH50ManeuverRoundaboutLeft, 0x00, 0x00, 180, 0,
                                  static_cast<uint8_t>(strlen(road))};
    memcpy(dirPayload + 6, road, strlen(road));
    n = vmhud::h50BuildEncryptedFrame(vmhud::kH50CmdDirectionInfo, dirPayload, 6 + strlen(road),
                                      1700000003u, frame, sizeof(frame), vmhud_ble::aes128Cbc, false);
    memcpy(wcmd + 3, frame, n);
    h.gatt.handleAttPdu(wcmd, 3 + n);

    uint8_t spdPayload[1] = {68};
    n = vmhud::h50BuildEncryptedFrame(vmhud::kH50CmdUpdateGpsSpeed, spdPayload, 1,
                                      1700000004u, frame, sizeof(frame), vmhud_ble::aes128Cbc, false);
    memcpy(wcmd + 3, frame, n);
    h.gatt.handleAttPdu(wcmd, 3 + n);

    h.nowMs += 50;
    eng.tick(h.nowMs);
  }

  assert(h.lastSplim == 60);
  assert(h.overState == 1);
  assert(h.lastNextLim == 50 && h.lastNextDist == 250);
  assert(h.lastNavIcon == 46 && h.lastNavDist == 180 && h.lastNavRoad == "Nguyễn Văn Linh");
  assert(!h.cphNotifies.empty());

  vmhud::CphTelemetryState cphSt;
  assert(vmhud::decodeCphFrame(h.cphNotifies.back().data(), h.cphNotifies.back().size(), cphSt));
  assert(h.cphNotifies.back().data()[0] == vmhud::kCphV2FrameMagic);
  assert(h.cphNotifies.back().size() == vmhud::kCphMinFrameBytes);
  assert(cphSt.vietmapConnected);
  assert(cphSt.cmuConnected);
  assert(cphSt.postedSpeedLimit == 60);
  assert(cphSt.stickySign1 == vmhud::kSignNoPassingStart);
  assert(cphSt.stickySign2 == vmhud::kSignNoParkingOdd);
  assert(cphSt.upcomingSpeedLimit == 50);
  assert(cphSt.upcomingSpeedDistM == 250);
  assert(cphSt.activeSignCode == vmhud::kSignTollStation);
  assert(cphSt.activeSignDistM == 400);

  // 8. Unsubscribe H50 -> resets outputs + arms 1.5s disconnect watchdog
  {
    const uint8_t req[5] = {vmhud_ble::kAttWriteReq, vmhud_ble::kHdlH50NotifyCccd, 0x00, 0x00, 0x00};
    h.gatt.handleAttPdu(req, sizeof(req));
    assert(h.lastSplim == 0);
    assert(h.overState == 0);
    assert(h.lastNavIcon == 0);
    h.nowMs += 1600;
    eng.tick(h.nowMs);
    assert(h.disconnectCount == 1);
  }
  // 9. Cached-CCCD reconnect: VietMap writes 0xFB/0xFC/0x24 without rewriting 1234 CCCD.
  //    After kH50WriteReplyGraceMs, replies must still be sent and vietmapActive() must become true.
  {
    MockHarness hc;
    vmhud_ble::VmhudEngine engc(hc.gatt, "/tmp/nonexistent_bridge.log", "/tmp/nonexistent_bled.log");
    wireHarness(hc, engc);
    engc.onBleConnect(hc.nowMs);
    const uint8_t mtuReq[3] = {vmhud_ble::kAttExchangeMtuReq, 247, 0};
    hc.gatt.handleAttPdu(mtuReq, sizeof(mtuReq));
    assert(hc.gatt.h50Cccd() == 0);

    for (uint8_t cmd : {vmhud::kH50CmdQuerySerial, vmhud::kH50CmdQueryVersion, vmhud::kH50CmdQueryObdVersion}) {
      uint8_t frame[32];
      size_t flen = vmhud::h50BuildEncryptedFrame(cmd, nullptr, 0, 1700000100u, frame, sizeof(frame),
                                                  vmhud_ble::aes128Cbc, false);
      uint8_t wcmd[3 + 16];
      wcmd[0] = vmhud_ble::kAttWriteCmd;
      wcmd[1] = vmhud_ble::kHdlH50WriteVal;
      wcmd[2] = 0x00;
      memcpy(wcmd + 3, frame, flen);
      hc.gatt.handleAttPdu(wcmd, sizeof(wcmd));
    }
    // Before 150ms grace elapses, no replies sent yet.
    hc.nowMs += 50;
    engc.tick(hc.nowMs);
    assert(hc.h50Notifies.empty());

    // After 150ms grace elapses, each tick flushes one queued reply even with cccdH50 == 0.
    hc.nowMs += 150;
    engc.tick(hc.nowMs);
    engc.tick(hc.nowMs);
    engc.tick(hc.nowMs);
    assert(hc.h50Notifies.size() == 3u);
    assert(engc.vietmapActive());
  }
  printf("  [PASS] testGattDiscoveryAndH50EndToEnd\n");
}

void testFffaFffbDebugAndLogTransfer() {
  char bridgePath[] = "/tmp/vmhud_test_bridge_XXXXXX";
  char bledPath[] = "/tmp/vmhud_test_bled_XXXXXX";
  int fd1 = mkstemp(bridgePath);
  int fd2 = mkstemp(bledPath);
  assert(fd1 >= 0 && fd2 >= 0);
  const char *msg1 = "bridge line 1\n";
  const char *msg2 = "bled line 2\n";
  assert(write(fd1, msg1, strlen(msg1)) == static_cast<ssize_t>(strlen(msg1)));
  assert(write(fd2, msg2, strlen(msg2)) == static_cast<ssize_t>(strlen(msg2)));
  close(fd1);
  close(fd2);

  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, bridgePath, bledPath);
  wireHarness(h, eng);
  eng.onBleConnect(h.nowMs);

  // Subscribe FFFB
  const uint8_t subLog[5] = {vmhud_ble::kAttWriteReq, vmhud_ble::kHdlCphLogCccd, 0x00, 0x01, 0x00};
  h.gatt.handleAttPdu(subLog, sizeof(subLog));

  // Toggle debug ON via FFFA (0x01 0x01)
  const uint8_t dbgOn[5] = {vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphCtrlVal, 0x00, 0x01, 0x01};
  h.gatt.handleAttPdu(dbgOn, sizeof(dbgOn));
  assert(h.debugSet == 1);
  assert(eng.debugEnabled());
  assert(!h.wakeCodes.empty() && h.wakeCodes.back() == 'D');

  // Pull all logs via FFFA (0x02 0x00)
  const uint8_t pullAll[5] = {vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphCtrlVal, 0x00, 0x02, 0x00};
  h.gatt.handleAttPdu(pullAll, sizeof(pullAll));
  assert(h.cphLogNotifies.size() == 2u);  // 0x10 begin + first 0x11 chunk
  assert(h.cphLogNotifies[0][0] == 0x10u);

  uint32_t total = static_cast<uint32_t>(h.cphLogNotifies[0][1]) |
                   (static_cast<uint32_t>(h.cphLogNotifies[0][2]) << 8) |
                   (static_cast<uint32_t>(h.cphLogNotifies[0][3]) << 16) |
                   (static_cast<uint32_t>(h.cphLogNotifies[0][4]) << 24);

  std::vector<uint8_t> received;
  size_t idx = 1;
  while (idx < h.cphLogNotifies.size()) {
    const auto &pkt = h.cphLogNotifies[idx++];
    if (pkt[0] == 0x11u) {
      uint16_t seq = static_cast<uint16_t>(pkt[1]) | (static_cast<uint16_t>(pkt[2]) << 8);
      received.insert(received.end(), pkt.begin() + 3, pkt.end());
      const uint8_t ack[6] = {
          vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphCtrlVal, 0x00,
          0x05, static_cast<uint8_t>(seq & 0xFFu), static_cast<uint8_t>((seq >> 8) & 0xFFu)
      };
      h.gatt.handleAttPdu(ack, sizeof(ack));
    } else if (pkt[0] == 0x12u) {
      uint32_t rxCrc = static_cast<uint32_t>(pkt[1]) |
                       (static_cast<uint32_t>(pkt[2]) << 8) |
                       (static_cast<uint32_t>(pkt[3]) << 16) |
                       (static_cast<uint32_t>(pkt[4]) << 24);
      assert(received.size() == total);
      assert(rxCrc == crc32Full(received.data(), received.size()));
    }
  }
  assert(received.size() == total);

  // Pull srcArg=2 (CMU BLE / Serial) with daemon, shim.json, mux.log, boot.log
  {
    char daemonPath[] = "/tmp/vmhud_test_daemon_XXXXXX";
    char shimPath[]   = "/tmp/vmhud_test_shim_XXXXXX";
    char muxPath[]    = "/tmp/vmhud_test_mux_XXXXXX";
    char bootPath[]   = "/tmp/vmhud_test_boot_XXXXXX";
    int fds[4] = {mkstemp(daemonPath), mkstemp(shimPath), mkstemp(muxPath), mkstemp(bootPath)};
    const char *msgs[4] = {"daemon log\n", "{\"le_ready\":1}\n", "mux ready\n", "READY\n"};
    for (int i = 0; i < 4; ++i) {
      assert(fds[i] >= 0);
      assert(write(fds[i], msgs[i], strlen(msgs[i])) == static_cast<ssize_t>(strlen(msgs[i])));
      close(fds[i]);
    }

    MockHarness h2;
    vmhud_ble::VmhudEngine eng2(h2.gatt, bridgePath, bledPath,
                                daemonPath, shimPath, muxPath, bootPath);
    wireHarness(h2, eng2);
    eng2.onBleConnect(h2.nowMs);
    h2.gatt.handleAttPdu(subLog, sizeof(subLog));
    const uint8_t pullBle[5] = {vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphCtrlVal, 0x00, 0x02, 0x02};
    h2.gatt.handleAttPdu(pullBle, sizeof(pullBle));
    assert(h2.cphLogNotifies.size() >= 2u && h2.cphLogNotifies[0][0] == 0x10u);

    uint32_t total2 = static_cast<uint32_t>(h2.cphLogNotifies[0][1]) |
                      (static_cast<uint32_t>(h2.cphLogNotifies[0][2]) << 8) |
                      (static_cast<uint32_t>(h2.cphLogNotifies[0][3]) << 16) |
                      (static_cast<uint32_t>(h2.cphLogNotifies[0][4]) << 24);
    std::vector<uint8_t> rx2;
    bool gotEnd = false;
    size_t i2 = 1;
    while (i2 < h2.cphLogNotifies.size()) {
      const auto &pkt = h2.cphLogNotifies[i2++];
      if (pkt[0] == 0x11u) {
        uint16_t seq = static_cast<uint16_t>(pkt[1]) | (static_cast<uint16_t>(pkt[2]) << 8);
        rx2.insert(rx2.end(), pkt.begin() + 3, pkt.end());
        const uint8_t ack[6] = {
            vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphCtrlVal, 0x00,
            0x05, static_cast<uint8_t>(seq & 0xFFu), static_cast<uint8_t>((seq >> 8) & 0xFFu)
        };
        h2.gatt.handleAttPdu(ack, sizeof(ack));
      } else if (pkt[0] == 0x12u) {
        uint32_t rxCrc = static_cast<uint32_t>(pkt[1]) |
                         (static_cast<uint32_t>(pkt[2]) << 8) |
                         (static_cast<uint32_t>(pkt[3]) << 16) |
                         (static_cast<uint32_t>(pkt[4]) << 24);
        assert(rx2.size() == total2);
        assert(rxCrc == crc32Full(rx2.data(), rx2.size()));
        gotEnd = true;
      }
    }
    assert(gotEnd);
    std::string text2(rx2.begin(), rx2.end());
    assert(text2.find("=== vmhud_bled_daemon.log ===") == 0);
    assert(text2.find("daemon log\n") != std::string::npos);
    assert(text2.find("bled line 2\n") != std::string::npos);
    assert(text2.find("{\"le_ready\":1}\n") != std::string::npos);
    assert(text2.find("mux ready\n") != std::string::npos);
    assert(text2.find("READY\n") != std::string::npos);

    unlink(daemonPath);
    unlink(shimPath);
    unlink(muxPath);
    unlink(bootPath);
  }

  unlink(bridgePath);
  unlink(bledPath);
  printf("  [PASS] testFffaFffbDebugAndLogTransfer\n");
}

void testHciAclReassembly() {
  struct HciObs {
    uint16_t connHandle = 0;
    uint16_t discHandle = 0;
    std::vector<uint8_t> lastAtt;
  } obs;

  vmhud_ble::HciLeTransport hci;
  vmhud_ble::HciCallbacks cb;
  cb.ctx = &obs;
  cb.onConnect = [](void *c, uint16_t h) { static_cast<HciObs *>(c)->connHandle = h; };
  cb.onDisconnect = [](void *c, uint16_t h, uint8_t) { static_cast<HciObs *>(c)->discHandle = h; };
  cb.onAttPdu = [](void *c, const uint8_t *p, size_t n) {
    static_cast<HciObs *>(c)->lastAtt.assign(p, p + n);
  };
  hci.setCallbacks(cb);

  // LE Connection Complete event: H4(04), evt(3E), plen(13), sub(01), st(00), handle(0x0040)
  const uint8_t connEvt[22] = {
      0x04, 0x3E, 19, 0x01, 0x00, 0x40, 0x00, 0x01, 0x00,
      0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x18, 0x00, 0x00, 0x00, 0x90, 0x01, 0x00
  };
  hci.feedRxBytes(connEvt, sizeof(connEvt));
  assert(obs.connHandle == 0x0040u);
  assert(hci.isConnected());

  // Fragmented ATT Read By Group Type across two ACL packets (PB=0x02 then PB=0x01)
  const uint8_t frag1[5 + 4 + 4] = {
      0x02, 0x40, 0x20, 0x08, 0x00,
      0x07, 0x00, 0x04, 0x00,  // L2CAP len=7, CID=0x0004
      0x10, 0x01, 0x00, 0xFF
  };
  const uint8_t frag2[5 + 3] = {
      0x02, 0x40, 0x10, 0x03, 0x00,
      0xFF, 0x00, 0x28
  };
  hci.feedRxBytes(frag1, sizeof(frag1));
  assert(obs.lastAtt.empty());
  hci.feedRxBytes(frag2, sizeof(frag2));
  assert(obs.lastAtt.size() == 7u);
  assert(obs.lastAtt[0] == 0x10 && obs.lastAtt[5] == 0x00 && obs.lastAtt[6] == 0x28);

  // Disconnection Complete
  const uint8_t discEvt[7] = {0x04, 0x05, 0x04, 0x00, 0x40, 0x00, 0x13};
  hci.feedRxBytes(discEvt, sizeof(discEvt));
  assert(obs.discHandle == 0x0040u);
  assert(!hci.isConnected());
  printf("  [PASS] testHciAclReassembly\n");
}

std::string inflateRawZlib(const std::vector<uint8_t> &comp, size_t expectedRaw) {
  z_stream zs{};
  assert(inflateInit2(&zs, -MAX_WBITS) == Z_OK);
  std::vector<uint8_t> out(expectedRaw + 64u);
  zs.next_in = const_cast<Bytef *>(comp.data());
  zs.avail_in = static_cast<uInt>(comp.size());
  zs.next_out = out.data();
  zs.avail_out = static_cast<uInt>(out.size());
  int rc = inflate(&zs, Z_FINISH);
  assert(rc == Z_STREAM_END);
  assert(zs.total_out == expectedRaw);
  inflateEnd(&zs);
  return std::string(reinterpret_cast<const char *>(out.data()), zs.total_out);
}

void testDeflateRawAndCompressedLogTransfer() {
  // 1. Empty input -> valid 2-byte empty raw DEFLATE stream
  {
    std::vector<uint8_t> comp;
    assert(vmhud_ble::deflateRaw(nullptr, 0, comp));
    assert(comp.size() == 2u && comp[0] == 0x03u && comp[1] == 0x00u);
    assert(inflateRawZlib(comp, 0).empty());
  }

  // 2. Repetitive log sample (>40 KiB, spans >32 KiB LZ77 window)
  std::string sample;
  for (int i = 0; i < 600; ++i) {
    char line[128];
    snprintf(line, sizeof(line),
             "[123.%03d] [libpatch-blmjcicarplay][CORE][V] hud_send: SetHUDDisplayMsgReq icon=3 dist=%d unit=1 splim=50 sync=1\n",
             i % 1000, (6 - (i / 100)) * 1000);
    sample += line;
  }
  {
    std::vector<uint8_t> comp;
    assert(vmhud_ble::deflateRaw(reinterpret_cast<const uint8_t *>(sample.data()), sample.size(), comp));
    assert(comp.size() * 100u < sample.size() * 15u);
    assert(inflateRawZlib(comp, sample.size()) == sample);
  }

  // 3. End-to-end 0x02 <src> 0x01 compressed log pull via VmhudEngine (0x14 + 0x11 + 0x12)
  char bridgePath[] = "/tmp/vmhud_test_comp_bridge_XXXXXX";
  int bfd = mkstemp(bridgePath);
  assert(bfd >= 0);
  assert(write(bfd, sample.data(), sample.size()) == static_cast<ssize_t>(sample.size()));
  close(bfd);

  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, bridgePath, "/tmp/nonexistent_bled.log");
  wireHarness(h, eng);
  eng.onBleConnect(h.nowMs);
  const uint8_t mtuReq[3] = {vmhud_ble::kAttExchangeMtuReq, 247, 0};
  h.gatt.handleAttPdu(mtuReq, sizeof(mtuReq));
  const uint8_t subLog[5] = {vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphLogCccd, 0x00, 0x01, 0x00};
  h.gatt.handleAttPdu(subLog, sizeof(subLog));

  // Pull bridge log with deflate flag = 0x01
  const uint8_t pullComp[6] = {vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphCtrlVal, 0x00, 0x02, 0x01, 0x01};
  h.gatt.handleAttPdu(pullComp, sizeof(pullComp));
  assert(h.cphLogNotifies.size() == 2u);
  assert(h.cphLogNotifies[0].size() == 9u);
  assert(h.cphLogNotifies[0][0] == 0x14u);

  uint32_t compTotal = static_cast<uint32_t>(h.cphLogNotifies[0][1]) |
                       (static_cast<uint32_t>(h.cphLogNotifies[0][2]) << 8) |
                       (static_cast<uint32_t>(h.cphLogNotifies[0][3]) << 16) |
                       (static_cast<uint32_t>(h.cphLogNotifies[0][4]) << 24);
  uint32_t rawTotal = static_cast<uint32_t>(h.cphLogNotifies[0][5]) |
                      (static_cast<uint32_t>(h.cphLogNotifies[0][6]) << 8) |
                      (static_cast<uint32_t>(h.cphLogNotifies[0][7]) << 16) |
                      (static_cast<uint32_t>(h.cphLogNotifies[0][8]) << 24);
  assert(rawTotal == sample.size());
  assert(compTotal < rawTotal);

  std::vector<uint8_t> rxComp;
  bool gotEnd = false;
  size_t idx = 1;
  while (idx < h.cphLogNotifies.size()) {
    const auto &pkt = h.cphLogNotifies[idx++];
    if (pkt[0] == 0x11u) {
      uint16_t seq = static_cast<uint16_t>(pkt[1]) | (static_cast<uint16_t>(pkt[2]) << 8);
      rxComp.insert(rxComp.end(), pkt.begin() + 3, pkt.end());
      const uint8_t ack[6] = {
          vmhud_ble::kAttWriteCmd, vmhud_ble::kHdlCphCtrlVal, 0x00,
          0x05, static_cast<uint8_t>(seq & 0xFFu), static_cast<uint8_t>((seq >> 8) & 0xFFu)
      };
      h.gatt.handleAttPdu(ack, sizeof(ack));
    } else if (pkt[0] == 0x12u) {
      uint32_t rxCrc = static_cast<uint32_t>(pkt[1]) |
                       (static_cast<uint32_t>(pkt[2]) << 8) |
                       (static_cast<uint32_t>(pkt[3]) << 16) |
                       (static_cast<uint32_t>(pkt[4]) << 24);
      assert(rxComp.size() == compTotal);
      assert(rxCrc == crc32Full(rxComp.data(), rxComp.size()));
      gotEnd = true;
    }
  }
  assert(gotEnd);
  assert(inflateRawZlib(rxComp, rawTotal) == sample);

  unlink(bridgePath);
  printf("  [PASS] testDeflateRawAndCompressedLogTransfer\n");
}

void testH50LaneGuidanceEndToEnd() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/tmp/no_bridge_lane.log", "/tmp/no_bled_lane.log");
  wireHarness(h, eng);

  h.nowMs = 1000;
  eng.onBleConnect(h.nowMs);
  eng.onH50SubChange(0x0001u, h.nowMs);
  {
    const uint8_t mtuReq[3] = {vmhud_ble::kAttExchangeMtuReq, 0xB9, 0x00};  // 185
    h.gatt.handleAttPdu(mtuReq, sizeof(mtuReq));
    const uint8_t req[5] = {vmhud_ble::kAttWriteReq, vmhud_ble::kHdlCphTelCccd, 0x00, 0x01, 0x00};
    h.gatt.handleAttPdu(req, sizeof(req));
    assert(h.gatt.cphTelCccd() == 1);
  }

  auto sendH50 = [&](uint8_t cmd, const uint8_t *payload, size_t plen) {
    uint8_t frame[256];
    size_t n = vmhud::h50BuildEncryptedFrame(
        cmd, payload, plen, 1000u, frame, sizeof(frame), vmhud_ble::aes128Cbc, false);
    assert(n > 0);
    eng.onH50Write(frame, n, h.nowMs);
    eng.tick(h.nowMs);
  };

  // 1. Send 0x05 lane info first (no maneuver yet -> all lanes recommended)
  const uint8_t lanes4[11] = {
      1, 9, 0, 0,
      vmhud::kH50LaneLeft, vmhud::kH50LaneStraight,
      vmhud::kH50LaneStraightRight, vmhud::kH50LaneRight,
      0, 0, 0
  };
  sendH50(vmhud::kH50CmdLaneInfo, lanes4, sizeof(lanes4));
  assert(h.writeLaneCount == 1);
  assert(h.lastLanes[0] == 6 && h.lastLanes[1] == 1 && h.lastLanes[2] == 30 && h.lastLanes[3] == 3);
  assert(!h.cphNotifies.empty());
  {
    vmhud::CphTelemetryState cph;
    const auto &pkt = h.cphNotifies.back();
    assert(pkt.size() == 22u && vmhud::decodeCphFrame(pkt.data(), pkt.size(), cph));
    assert(cph.laneCount == 4 && cph.lanes[0] == 6 && cph.lanes[1] == 1 &&
           cph.lanes[2] == 30 && cph.lanes[3] == 3);
  }

  // 2. Send 0x06 right-turn maneuver -> recomputes & re-emits lanes with right highlighted
  const uint8_t dirRight[6] = {vmhud::kH50ManeuverTurnRight, 0x00, 0x00, 0xFA, 0, 0};
  h.nowMs += 100;
  sendH50(vmhud::kH50CmdDirectionInfo, dirRight, sizeof(dirRight));
  assert(h.lastNavIcon == 3 && h.lastNavDist == 250);
  assert(h.writeLaneCount == 2);
  assert(h.lastLanes[0] == 54 && h.lastLanes[1] == 49 && h.lastLanes[2] == 31 && h.lastLanes[3] == 3);
  {
    vmhud::CphTelemetryState cph;
    const auto &pkt = h.cphNotifies.back();
    assert(pkt.size() == 22u && vmhud::decodeCphFrame(pkt.data(), pkt.size(), cph));
    assert(cph.laneCount == 4 && cph.lanes[0] == 54 && cph.lanes[1] == 49 &&
           cph.lanes[2] == 31 && cph.lanes[3] == 3);
  }

  // 3. 2 s keepalive refresh re-emits unchanged lanes
  h.nowMs += vmhud_ble::VmhudEngine::kNavRefreshMs;
  eng.tick(h.nowMs);
  assert(h.writeLaneCount == 3);

  // 4. activeFlag=0 clears lanes
  const uint8_t lanesOff[11] = {0, 9, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  const int clearsBefore = h.clearLaneCount;
  h.nowMs += 100;
  sendH50(vmhud::kH50CmdLaneInfo, lanesOff, sizeof(lanesOff));
  assert(h.clearLaneCount == clearsBefore + 1);
  assert(h.lastLanes[0] == 0);
  {
    vmhud::CphTelemetryState cph;
    const auto &pkt = h.cphNotifies.back();
    assert(pkt.size() == 18u && vmhud::decodeCphFrame(pkt.data(), pkt.size(), cph));
    assert(cph.laneCount == 0);
  }

  // 5. Re-enable lanes, then nav-off (0x06 maneuver=0) clears lanes
  h.nowMs += 100;
  sendH50(vmhud::kH50CmdLaneInfo, lanes4, sizeof(lanes4));
  assert(h.writeLaneCount == 4);
  const uint8_t dirOff[4] = {vmhud::kH50ManeuverNone, 0, 0, 0};
  h.nowMs += 100;
  sendH50(vmhud::kH50CmdDirectionInfo, dirOff, sizeof(dirOff));
  assert(h.clearLaneCount == clearsBefore + 2);

  // 6. Re-enable lanes, then BLE disconnect clears lanes
  h.nowMs += 100;
  sendH50(vmhud::kH50CmdLaneInfo, lanes4, sizeof(lanes4));
  assert(h.writeLaneCount == 5);
  eng.onBleDisconnect(h.nowMs);
  assert(h.clearLaneCount == clearsBefore + 3);
  printf("  [PASS] testH50LaneGuidanceEndToEnd\n");
}

void testBootStrikeHelper() {
  char path[128];
  snprintf(path, sizeof(path), "/tmp/vmhud_boot_strike_test_%d", static_cast<int>(getpid()));
  unlink(path);

  char prog[] = "vmhud_bled";
  char cmd[] = "--boot-strike";
  char opChk[] = "check";
  char opInc[] = "inc";
  char opClr[] = "clear";
  char *argvChk[] = {prog, cmd, path, opChk};
  char *argvInc[] = {prog, cmd, path, opInc};
  char *argvClr[] = {prog, cmd, path, opClr};

  assert(vmhud_ble::runBootStrike(4, argvChk) == 0);  // absent -> 0
  for (int i = 0; i < vmhud_ble::kBootStrikeLimit; ++i) {
    assert(vmhud_ble::runBootStrike(4, argvChk) == 0);
    assert(vmhud_ble::runBootStrike(4, argvInc) == 0);
  }
  assert(vmhud_ble::runBootStrike(4, argvChk) == 2);  // >= limit -> skip
  assert(vmhud_ble::runBootStrike(4, argvInc) == 2);  // >= limit -> skip

  FILE *f = fopen(path, "r");
  assert(f != nullptr);
  int val = -1;
  assert(fscanf(f, "%d", &val) == 1 && val == vmhud_ble::kBootStrikeLimit);
  fclose(f);

  assert(vmhud_ble::runBootStrike(4, argvClr) == 0);  // -> 0
  assert(vmhud_ble::runBootStrike(4, argvChk) == 0);
  f = fopen(path, "r");
  assert(f != nullptr);
  val = -1;
  assert(fscanf(f, "%d", &val) == 1 && val == 0);
  fclose(f);

  unlink(path);
  printf("  [PASS] testBootStrikeHelper\n");
}

void testShimStatusParsing() {
  const char *activeJson =
      "{\"version\":\"2.1.4\",\"pid\":2415,\"le_handle\":-1,\"bds_resets\":3,\"le_yields\":2,"
      "\"bds_ready\":1,\"le_ready\":1,\"le_on\":0}";
  vmhud_ble::ShimStatus st{};
  assert(vmhud_ble::parseShimStatusJson(activeJson, st));
  assert(st.valid);
  assert(st.leReady == 1);
  assert(st.leOn == 0);
  assert(st.hasLeHandle && st.leHandle == -1);
  assert(st.leYields == 2u);
  assert(st.bdsResets == 3u);

  // Connected handle (positive integer)
  const char *connJson = "{\"le_handle\":16,\"le_ready\":1,\"le_on\":1}";
  vmhud_ble::ShimStatus stConn{};
  assert(vmhud_ble::parseShimStatusJson(connJson, stConn));
  assert(stConn.valid && stConn.hasLeHandle && stConn.leHandle == 16);

  // Missing required fields -> invalid
  vmhud_ble::ShimStatus bad{};
  assert(!vmhud_ble::parseShimStatusJson("{\"bds_ready\":1}", bad));
  assert(!bad.valid);

  // File round-trip
  char path[128];
  snprintf(path, sizeof(path), "/tmp/vmhud_shim_test_%d.json", static_cast<int>(getpid()));
  FILE *f = fopen(path, "w");
  assert(f != nullptr);
  fputs("{\"le_handle\":-1,\"le_ready\":0,\"le_on\":0,\"le_yields\":5,\"bds_resets\":4}", f);
  fclose(f);
  vmhud_ble::ShimStatus fromFile{};
  assert(vmhud_ble::readShimStatus(path, fromFile));
  assert(fromFile.valid && fromFile.leReady == 0 && fromFile.leOn == 0);
  assert(fromFile.hasLeHandle && fromFile.leHandle == -1);
  assert(fromFile.leYields == 5u && fromFile.bdsResets == 4u);
  unlink(path);
  printf("  [PASS] testShimStatusParsing\n");
}

void testForceLocalDisconnect() {
  vmhud_ble::HciLeTransport hci;
  struct Cap {
    int connects = 0;
    int disconnects = 0;
    uint16_t lastDiscHandle = 0;
    uint8_t lastDiscReason = 0;
  } cap;
  vmhud_ble::HciCallbacks cb;
  cb.ctx = &cap;
  cb.onConnect = [](void *ctx, uint16_t) { static_cast<Cap *>(ctx)->connects++; };
  cb.onDisconnect = [](void *ctx, uint16_t h, uint8_t reason) {
    auto *c = static_cast<Cap *>(ctx);
    c->disconnects++;
    c->lastDiscHandle = h;
    c->lastDiscReason = reason;
  };
  hci.setCallbacks(cb);

  // Feed LE Connection Complete (handle 0x0010)
  const uint8_t connEvt[] = {0x04, 0x3E, 0x04, 0x01, 0x00, 0x10, 0x00};
  hci.feedRxBytes(connEvt, sizeof(connEvt));
  assert(hci.isConnected());
  assert(hci.connHandle() == 0x0010u);
  assert(cap.connects == 1);

  // Force local disconnect -> clears state and invokes onDisconnect once
  hci.forceLocalDisconnect(0x16);
  assert(!hci.isConnected());
  assert(cap.disconnects == 1);
  assert(cap.lastDiscHandle == 0x0010u);
  assert(cap.lastDiscReason == 0x16u);

  // Idempotent when already disconnected
  hci.forceLocalDisconnect(0x16);
  assert(cap.disconnects == 1);
  printf("  [PASS] testForceLocalDisconnect\n");
}

void testHciFeedRxBytesBackToBack() {
  vmhud_ble::HciLeTransport hci;
  struct RxCap {
    int connects = 0;
    uint16_t handle = 0;
    std::vector<std::vector<uint8_t>> att;
  } cap;

  vmhud_ble::HciCallbacks cb;
  cb.ctx = &cap;
  cb.onConnect = [](void *ctx, uint16_t handle) {
    auto *c = static_cast<RxCap *>(ctx);
    c->connects++;
    c->handle = handle;
  };
  cb.onAttPdu = [](void *ctx, const uint8_t *pdu, size_t len) {
    auto *c = static_cast<RxCap *>(ctx);
    c->att.emplace_back(pdu, pdu + len);
  };
  hci.setCallbacks(cb);

  // Back-to-back H4 LE Connection Complete event + full ACL Exchange MTU Req
  // + fragmented ACL packet in one buffer (exercises block-copy path).
  const uint8_t stream[] = {
      // LE Meta Event: Connection Complete (handle=0x0041)
      0x04, 0x3E, 0x05, 0x01, 0x00, 0x41, 0x00, 0x00,
      // Complete ACL (PB=0x02, handle=0x0041, dlen=7): L2CAP len=3, cid=0x0004, MTU req=247
      0x02, 0x41, 0x20, 0x07, 0x00, 0x03, 0x00, 0x04, 0x00, 0x02, 0xF7, 0x00,
      // Fragment 1 (PB=0x02, handle=0x0041, dlen=5): L2CAP len=3, cid=0x0004, op=0x0A
      0x02, 0x41, 0x20, 0x05, 0x00, 0x03, 0x00, 0x04, 0x00, 0x0A,
      // Fragment 2 (PB=0x01, handle=0x0041, dlen=2): handle=0x0015
      0x02, 0x41, 0x10, 0x02, 0x00, 0x15, 0x00,
  };
  hci.feedRxBytes(stream, sizeof(stream));
  assert(cap.connects == 1 && cap.handle == 0x0041);
  assert(cap.att.size() == 2u);
  assert(cap.att[0].size() == 3u && cap.att[0][0] == 0x02 && cap.att[0][1] == 0xF7);
  assert(cap.att[1].size() == 3u && cap.att[1][0] == 0x0A && cap.att[1][1] == 0x15);
  printf("  [PASS] testHciFeedRxBytesBackToBack\n");
}

void testNextPollTimeoutAdaptive() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt);
  vmhud_ble::EngineCallbacks cb;
  cb.ctx = &h;
  cb.writeSplim = [](void *ctx, int lim) { static_cast<MockHarness *>(ctx)->lastSplim = lim; };
  eng.setCallbacks(cb);

  // Disconnected -> 1000 ms
  assert(eng.nextPollTimeoutMs(1000) == 1000);

  // Connected, idle (no H50 yet) -> bounded to 1000 ms (orphan ACL watchdog at 12 s)
  eng.onBleConnect(1000);
  assert(eng.nextPollTimeoutMs(1000) == 1000);
  // Near orphan ACL watchdog expiry (11.8 s elapsed -> 200 ms left)
  assert(eng.nextPollTimeoutMs(12800) == 200);

  // Active H50 reply waiting -> tight timeout (<= 40 ms)
  uint8_t q[16];
  size_t qlen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdQuerySerial, nullptr, 0, 123u, q, sizeof(q), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(q, qlen, 13000);
  assert(eng.nextPollTimeoutMs(13000) <= 40);

  // After handshake completes and splim active, poll relaxes up to 1000 ms
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x15\x00\x01\x00"), 5);
  eng.onH50SubChange(1, 13000);
  // Simulate reply send failure via null callback doesn't pop; reset via disconnect/reconnect
  eng.onBleDisconnect(13100);
  eng.onBleConnect(14000);
  eng.onH50SubChange(1, 14000);
  const uint8_t spPayload[5] = {60, 0, 0, 0, 0};
  uint8_t spEnc[32];
  size_t spLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload), 124u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, spLen, 14000);
  eng.tick(14000);
  // Right after tick (wakeBeaconRequested_ will be scheduled at +500ms)
  int tAfter = eng.nextPollTimeoutMs(14000);
  assert(tAfter >= 20 && tAfter <= 500);
  eng.tick(14600);
  // Once settled, steady-state splim keepalive (3000ms) clamps to 1000 ms
  assert(eng.nextPollTimeoutMs(14600) == 1000);
  // 200ms before 3000ms splim refresh (14000 + 3000 = 17000) -> 200ms
  assert(eng.nextPollTimeoutMs(16800) == 200);

  // Stale GPS speed & upcoming alert must NOT pin poll timeout to 20ms (busy spin).
  const uint8_t spdPayload[1] = {55};
  uint8_t spdEnc[16];
  size_t spdLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpdateGpsSpeed, spdPayload, sizeof(spdPayload), 125u,
      spdEnc, sizeof(spdEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spdEnc, spdLen, 17000);
  const uint8_t upPayload[8] = {vmhud::kH50AlertSpeedLimit, 0x00, 0x01, 0x2C, 80, 0, 0, 0};
  uint8_t upEnc[32];
  size_t upLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpcomingAlert, upPayload, sizeof(upPayload), 126u,
      upEnc, sizeof(upEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(upEnc, upLen, 17000);
  eng.tick(17000);
  // Advance past stale deadlines (5s speed / 5s next alert), run tick(), then verify
  // nextPollTimeoutMs stays relaxed at 1000ms instead of pinning to 20ms.
  eng.tick(25000);
  assert(eng.nextPollTimeoutMs(25000) == 1000);
  printf("  [PASS] testNextPollTimeoutAdaptive\n");
}

void testVmhudIpcPacketValidationAndRoundTrip() {
  VmhudIpcPacket p;
  vmhud_ipc_init(&p);
  assert(sizeof(p) == 228u);
  assert(vmhud_ipc_validate(&p, sizeof(p)) == 1);

  p.flags = VMHUD_IPC_FLAG_OVER | VMHUD_IPC_FLAG_NAV | VMHUD_IPC_FLAG_LANE | VMHUD_IPC_FLAG_NEXT;
  p.splim = 60u;
  p.nav_icon = 2u;
  p.nav_dist_m = 350u;
  p.next_id = 7u;
  p.next_limit = 80u;
  p.next_dist_m = 400u;
  p.lanes[0] = 1u;
  p.lanes[1] = 30u;
  vmhud_ipc_set_road(&p, "Nguyễn Thị Minh Khai");
  assert(vmhud_ipc_validate(&p, sizeof(p)) == 1);

  // Reject bad magic, wrong length, out-of-range fields
  assert(vmhud_ipc_validate(&p, sizeof(p) - 1u) == 0);
  VmhudIpcPacket bad = p;
  bad.magic[0] = 'X';
  assert(vmhud_ipc_validate(&bad, sizeof(bad)) == 0);
  bad = p;
  bad.splim = 250u;
  assert(vmhud_ipc_validate(&bad, sizeof(bad)) == 0);
  bad = p;
  bad.lanes[2] = 71u;
  assert(vmhud_ipc_validate(&bad, sizeof(bad)) == 0);
  bad = p;
  bad.road_len = 200u;
  assert(vmhud_ipc_validate(&bad, sizeof(bad)) == 0);
  bad = p;
  bad.nav_icon = 61u;
  assert(vmhud_ipc_validate(&bad, sizeof(bad)) == 0);
  bad = p;
  bad.over_tol = 21u;
  assert(vmhud_ipc_validate(&bad, sizeof(bad)) == 0);
  p.over_tol = 5u;
  assert(vmhud_ipc_validate(&p, sizeof(p)) == 1);

  // Long UTF-8 string truncation must stay valid UTF-8 and <= VMHUD_IPC_MAX_ROAD
  std::string longUtf8;
  for (int i = 0; i < 80; ++i) longUtf8 += "Đường ";
  vmhud_ipc_set_road(&p, longUtf8.c_str());
  assert(p.road_len <= VMHUD_IPC_MAX_ROAD);
  assert(vmhud_ipc_validate(&p, sizeof(p)) == 1);
  // Last byte must not be a truncated UTF-8 lead byte
  if (p.road_len > 0) {
    assert((static_cast<uint8_t>(p.road[p.road_len - 1]) & 0xC0u) != 0xC0u);
  }
  printf("  [PASS] testVmhudIpcPacketValidationAndRoundTrip\n");
}

void testLogPullTailCapWithDeflate() {
  char logPath[128];
  snprintf(logPath, sizeof(logPath), "/tmp/vmhud_tailcap_test_%d.log", static_cast<int>(getpid()));
  const size_t totalSize = 128u * 1024u;
  std::string content;
  content.reserve(totalSize);
  for (size_t i = 0; i < totalSize / 64u; ++i) {
    char line[65];
    snprintf(line, sizeof(line), "line=%04zu payload=AAAABBBBCCCCDDDDEEEEFFFFGGGGHHHHIIIIJJJJ\n", i);
    content.append(line, 64u);
  }
  FILE *f = fopen(logPath, "wb");
  assert(f != nullptr);
  assert(fwrite(content.data(), 1, content.size(), f) == content.size());
  fclose(f);

  const std::string expectedTail = content.substr(content.size() - vmhud_ble::VmhudEngine::kMaxLogSlotBytes);

  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", logPath);
  vmhud_ble::EngineCallbacks cb;
  cb.ctx = &h;
  eng.setCallbacks(cb);
  vmhud_ble::GattCallbacks gcb;
  gcb.ctx = &h;
  gcb.sendAtt = hSendAtt;
  h.gatt.setCallbacks(gcb);

  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x02\xF7\x00"), 3);  // MTU 247
  eng.onBleConnect(1000);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x28\x00\x01\x00"), 5);  // sub FFFB
  eng.onCphLogSubChange(1);

  const uint8_t pullCmd[3] = {0x02u, 0x02u, 0x01u};  // src=bled, deflate=1
  eng.onCphCtrlWrite(pullCmd, sizeof(pullCmd), 1000);

  assert(!h.cphLogNotifies.empty());
  assert(h.cphLogNotifies[0][0] == 0x14u);  // compressed begin
  const uint32_t rawLen =
      static_cast<uint32_t>(h.cphLogNotifies[0][5]) |
      (static_cast<uint32_t>(h.cphLogNotifies[0][6]) << 8) |
      (static_cast<uint32_t>(h.cphLogNotifies[0][7]) << 16) |
      (static_cast<uint32_t>(h.cphLogNotifies[0][8]) << 24);
  assert(rawLen == vmhud_ble::VmhudEngine::kMaxLogSlotBytes);

  std::vector<uint8_t> comp;
  uint32_t endCrc = 0;
  bool gotEnd = false;
  for (size_t safety = 0; safety < 2000 && !gotEnd; ++safety) {
    const auto &pkt = h.cphLogNotifies.back();
    if (pkt[0] == 0x11u) {
      const uint16_t seq = static_cast<uint16_t>(pkt[1]) | (static_cast<uint16_t>(pkt[2]) << 8);
      comp.insert(comp.end(), pkt.begin() + 3, pkt.end());
      const uint8_t ack[3] = {0x05u, static_cast<uint8_t>(seq & 0xFFu), static_cast<uint8_t>(seq >> 8)};
      eng.onCphCtrlWrite(ack, sizeof(ack), 1000 + safety);
    } else if (pkt[0] == 0x12u) {
      endCrc = static_cast<uint32_t>(pkt[1]) |
               (static_cast<uint32_t>(pkt[2]) << 8) |
               (static_cast<uint32_t>(pkt[3]) << 16) |
               (static_cast<uint32_t>(pkt[4]) << 24);
      gotEnd = true;
    } else {
      assert(false && "unexpected log packet");
    }
  }
  assert(gotEnd);
  assert(crc32Full(comp.data(), comp.size()) == endCrc);

  std::vector<uint8_t> out(rawLen);
  z_stream zs{};
  assert(inflateInit2(&zs, -15) == Z_OK);
  zs.next_in = comp.data();
  zs.avail_in = static_cast<uInt>(comp.size());
  zs.next_out = out.data();
  zs.avail_out = static_cast<uInt>(out.size());
  assert(inflate(&zs, Z_FINISH) == Z_STREAM_END);
  assert(zs.total_out == rawLen);
  inflateEnd(&zs);
  assert(memcmp(out.data(), expectedTail.data(), rawLen) == 0);

  unlink(logPath);
  printf("  [PASS] testLogPullTailCapWithDeflate\n");
}

void testOverTolAndCanOverspeed() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", "/nonexistent_bled.log");
  vmhud_ble::EngineCallbacks cb;
  cb.ctx = &h;
  cb.setOverTol = [](void *ctx, uint8_t tol) {
    static_cast<MockHarness *>(ctx)->lastOverTol = static_cast<int>(tol);
  };
  eng.setCallbacks(cb);
  vmhud_ble::GattCallbacks gcb;
  gcb.ctx = &h;
  gcb.sendAtt = hSendAtt;
  h.gatt.setCallbacks(gcb);

  // op=0x06 sets overspeed tolerance and clamps > 20 to 20
  const uint8_t tol3[2] = {0x06u, 3u};
  eng.onCphCtrlWrite(tol3, sizeof(tol3), 1000);
  assert(h.lastOverTol == 3);
  const uint8_t tol99[2] = {0x06u, 99u};
  eng.onCphCtrlWrite(tol99, sizeof(tol99), 1000);
  assert(h.lastOverTol == 20);

  // Connect H50 + subscribe H50 (0x0015) and CPH FFF9 (0x0023)
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x02\xF7\x00"), 3);  // MTU 247
  eng.onBleConnect(1000);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x15\x00\x01\x00"), 5);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x23\x00\x01\x00"), 5);
  eng.onH50SubChange(1, 1000);
  eng.onCphSubChange(1, 1000);
  const uint8_t spPayload[5] = {60, 0, 0, 0, 0};
  uint8_t spEnc[32];
  size_t spLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload), 100u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, spLen, 1000);
  eng.tick(1000);
  const size_t baseNotifies = h.cphNotifies.size();
  assert(baseNotifies >= 1);

  // CAN overspeed ON -> sets st.overspeed = true and immediately emits 0xA8 notify
  eng.onCanOverspeed(1, 1100);
  assert(h.cphNotifies.size() == baseNotifies + 1);
  vmhud::CphTelemetryState dec{};
  assert(vmhud::decodeCphFrame(h.cphNotifies.back().data(), h.cphNotifies.back().size(), dec));
  assert(dec.overspeed == true);

  // Duplicate CAN overspeed ON -> suppressed (no extra notify)
  eng.onCanOverspeed(1, 1200);
  assert(h.cphNotifies.size() == baseNotifies + 1);

  // CAN overspeed OFF -> clears st.overspeed and immediately emits 0xA8 notify
  eng.onCanOverspeed(0, 1300);
  assert(h.cphNotifies.size() == baseNotifies + 2);
  assert(vmhud::decodeCphFrame(h.cphNotifies.back().data(), h.cphNotifies.back().size(), dec));
  assert(dec.overspeed == false);

  // CAN inactive -> falls back cleanly (no crash, remains false when GPS speed absent)
  eng.onCanOverspeed(-1, 1400);
  assert(h.cphNotifies.size() == baseNotifies + 2);

  // Default tolerance = 0 check via evaluateOverspeed
  assert(vmhud::evaluateOverspeed(50, 50, false, 0) == false);
  assert(vmhud::evaluateOverspeed(50, 51, false, 0) == true);
  assert(vmhud::evaluateOverspeed(50, 50, true, 0) == false);
  printf("  [PASS] testOverTolAndCanOverspeed\n");
}

void testUpcomingAlertPersistsWhileStationaryUntilCleared() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", "/nonexistent_bled.log");
  wireHarness(h, eng);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x02\xF7\x00"), 3);
  eng.onBleConnect(1000);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x15\x00\x01\x00"), 5);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x23\x00\x01\x00"), 5);
  eng.onH50SubChange(1, 1000);
  eng.onCphSubChange(1, 1000);

  const uint8_t spPayload[5] = {60, 0, 0, 0, 0};
  uint8_t spEnc[32];
  size_t spLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload), 100u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, spLen, 1000);

  // Send H50 0x03 with upcoming speed limit 50 @ 250m and upcoming residential-in @ 200m
  const uint8_t upPayload[10] = {
      vmhud::kH50AlertSpeedLimit, 0x00, 0x00, 0xFA, 50,
      vmhud::kH50AlertResidentialIn, 0x00, 0x00, 0xC8, 0,
  };
  uint8_t upEnc[32];
  size_t upLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpcomingAlert, upPayload, sizeof(upPayload), 101u,
      upEnc, sizeof(upEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(upEnc, upLen, 1000);
  eng.tick(1000);

  assert(!h.cphNotifies.empty());
  vmhud::CphTelemetryState dec{};
  assert(vmhud::decodeCphFrame(h.cphNotifies.back().data(), h.cphNotifies.back().size(), dec));
  assert(dec.upcomingSpeedLimit == 50);
  assert(dec.upcomingSpeedDistM == 250);
  assert(dec.activeSignCode == vmhud::kSignResidentialStart);
  assert(dec.activeSignDistM == 200);

  // Advance 25 seconds with no retransmission (simulating H50 shouldSend dedup while stopped).
  // Both upcoming speed limit and secondary sign MUST remain present.
  const size_t notifiesBeforeWait = h.cphNotifies.size();
  eng.tick(26000);
  assert(h.cphNotifies.size() == notifiesBeforeWait);
  assert(vmhud::decodeCphFrame(h.cphNotifies.back().data(), h.cphNotifies.back().size(), dec));
  assert(dec.upcomingSpeedLimit == 50);
  assert(dec.upcomingSpeedDistM == 250);
  assert(dec.activeSignCode == vmhud::kSignResidentialStart);
  assert(dec.activeSignDistM == 200);

  // Explicit H50 0x03 clear frame removes both immediately.
  const uint8_t clrPayload[10] = {};
  uint8_t clrEnc[32];
  size_t clrLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpcomingAlert, clrPayload, sizeof(clrPayload), 102u,
      clrEnc, sizeof(clrEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(clrEnc, clrLen, 26500);
  eng.tick(26500);
  assert(h.cphNotifies.size() == notifiesBeforeWait + 1);
  assert(vmhud::decodeCphFrame(h.cphNotifies.back().data(), h.cphNotifies.back().size(), dec));
  assert(dec.upcomingSpeedLimit == 0);
  assert(dec.activeSignCode == vmhud::kSignNone);

  // After kNextClearDebounceMs (3s), engine MUST invoke clearNextSplim so
  // stale VMHUD_IPC_FLAG_NEXT does not linger in VmhudIpcPacket.
  const int clearsBefore = h.clearNextCount;
  eng.tick(29500);
  assert(h.clearNextCount == clearsBefore + 1);
  assert(h.lastNextId == 0);
  assert(h.lastNextLim == 0);

  // Case 2: Upcoming speed limit 80 -> posted limit becomes 80 -> immediate clearNextSplim.
  const uint8_t up80Payload[10] = {
      vmhud::kH50AlertSpeedLimit, 0x00, 0x00, 0x96, 80,
      0, 0, 0, 0, 0,
  };
  size_t up80Len = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpcomingAlert, up80Payload, sizeof(up80Payload), 103u,
      upEnc, sizeof(upEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(upEnc, up80Len, 30000);
  eng.tick(30000);
  assert(h.lastNextLim == 80);
  assert(h.lastNextId != 0);

  const uint8_t sp80Payload[5] = {80, 0, 0, 0, 0};
  size_t sp80Len = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, sp80Payload, sizeof(sp80Payload), 104u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, sp80Len, 31000);
  const int clearsBeforeZone = h.clearNextCount;
  eng.tick(31000);
  assert(h.clearNextCount == clearsBeforeZone + 1);
  assert(h.lastNextId == 0);
  assert(h.lastNextLim == 0);
  printf("  [PASS] testUpcomingAlertPersistsWhileStationaryUntilCleared\n");
}

void testLiveActivityToggle() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", "/nonexistent_bled.log");
  wireHarness(h, eng);
  eng.setLiveActivityEnabled(false);
  assert(!eng.liveActivityEnabled());

  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x02\xF7\x00"), 3);
  eng.onBleConnect(1000);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x15\x00\x01\x00"), 5);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x12\x23\x00\x01\x00"), 5);
  eng.onH50SubChange(1, 1000);
  eng.onCphSubChange(1, 1000);

  const uint8_t spPayload[5] = {60, 0, 0, 0, 0};
  uint8_t spEnc[32];
  size_t spLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload), 100u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, spLen, 1000);
  eng.tick(1000);
  eng.tick(2000);
  eng.onCanOverspeed(1, 2100);
  assert(h.cphNotifies.empty());
  assert(h.wakeBeaconStarts == 0);

  // Even without CPH subscription, wake beacon must stay suppressed while disabled.
  eng.onCphSubChange(0, 2200);
  eng.tick(3500);
  assert(h.wakeBeaconStarts == 0);

  // ATT Read on FFF9 (0x0022) while disabled must keep cmuConnected=true but mask
  // vietmapConnected=false and postedSpeedLimit=0 so TPMS wakeup cannot flash Live Activity.
  auto readFff9 = [&]() -> std::vector<uint8_t> {
    h.attTx.clear();
    const uint8_t rdReq[3] = {vmhud_ble::kAttReadReq, 0x22, 0x00};
    h.gatt.handleAttPdu(rdReq, sizeof(rdReq));
    assert(h.attTx.size() == 1);
    assert(h.attTx[0][0] == vmhud_ble::kAttReadRsp);
    assert(h.attTx[0].size() >= 19u);
    assert(h.attTx[0][1] == vmhud::kCphV2FrameMagic);
    return h.attTx[0];
  };
  {
    auto rsp = readFff9();
    assert((rsp[3] & vmhud::kCphFlagCmuConn) != 0);
    assert((rsp[3] & vmhud::kCphFlagVietMapConn) == 0);
    assert(rsp[4] == 0);
  }

  // Re-enabling Live Activity immediately permits FFF9 notify & wake beacon.
  eng.setLiveActivityEnabled(true);
  assert(eng.liveActivityEnabled());
  eng.onCphSubChange(1, 3600);
  assert(!h.cphNotifies.empty());
  assert((h.cphNotifies.back()[2] & vmhud::kCphFlagVietMapConn) != 0);
  assert(h.cphNotifies.back()[3] == 60);

  // Disabling while subscribed emits exactly ONE teardown notify (vietmapConnected=0, lim=0),
  // and subsequent H50 speed-limit updates emit ZERO additional notifies and stay masked on read.
  const size_t notifiesBeforeDisable = h.cphNotifies.size();
  eng.setLiveActivityEnabled(false);
  assert(h.cphNotifies.size() == notifiesBeforeDisable + 1u);
  assert((h.cphNotifies.back()[2] & vmhud::kCphFlagCmuConn) != 0);
  assert((h.cphNotifies.back()[2] & vmhud::kCphFlagVietMapConn) == 0);
  assert(h.cphNotifies.back()[3] == 0);

  const uint8_t spPayload80[5] = {80, 0, 0, 0, 0};
  uint8_t spEnc80[32];
  size_t spLen80 = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload80, sizeof(spPayload80), 101u,
      spEnc80, sizeof(spEnc80), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc80, spLen80, 3650);
  eng.tick(3650);
  assert(h.cphNotifies.size() == notifiesBeforeDisable + 1u);
  {
    auto rsp = readFff9();
    assert((rsp[3] & vmhud::kCphFlagCmuConn) != 0);
    assert((rsp[3] & vmhud::kCphFlagVietMapConn) == 0);
    assert(rsp[4] == 0);
  }

  // Re-enable, unsubscribe, wait for wake beacon, then disable to verify stopWakeBeacon.
  eng.setLiveActivityEnabled(true);
  eng.onCphSubChange(0, 3700);
  eng.tick(4500);
  assert(h.wakeBeaconStarts == 1);

  eng.setLiveActivityEnabled(false);
  assert(h.wakeBeaconStops >= 1);

  // While disabled, FFFA op=0x06 (over_tol auto-sync from CarPlay Helper) must be ignored.
  eng.setOverTol(5);
  const uint8_t tol0[2] = {0x06u, 0u};
  eng.onCphCtrlWrite(tol0, sizeof(tol0), 4600);
  assert(h.lastOverTol == -1);
  eng.setLiveActivityEnabled(true);
  const uint8_t tol3[2] = {0x06u, 3u};
  eng.onCphCtrlWrite(tol3, sizeof(tol3), 4700);
  assert(h.lastOverTol == 3);

  // After BLE disconnect + reconnect, stale lastCphNotified_ must NOT cause a spurious teardown.
  eng.onCphSubChange(1, 4750);
  assert((h.cphNotifies.back()[2] & vmhud::kCphFlagVietMapConn) != 0);
  eng.onBleDisconnect(4800);
  eng.onBleConnect(4900);
  eng.onCphSubChange(1, 4950);
  const size_t notifiesBeforeNewSessionDisable = h.cphNotifies.size();
  eng.setLiveActivityEnabled(false);
  assert(h.cphNotifies.size() == notifiesBeforeNewSessionDisable);
  printf("  [PASS] testLiveActivityToggle\n");
}

void testCameraAlertsAndPromotion() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", "/nonexistent_bled.log");
  wireHarness(h, eng);
  h.gatt.handleAttPdu(reinterpret_cast<const uint8_t *>("\x02\xF7\x00"), 3);
  eng.onBleConnect(1000);
  eng.onH50SubChange(1, 1000);

  const uint8_t spPayload[5] = {80, vmhud::kH50StickyNoPassingIn, 0, 0, 0};
  uint8_t spEnc[32];
  size_t spLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload), 100u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, spLen, 1000);

  // Slot 0: speed camera (0x20, 150m), Slot 1: residential start (0x12, 300m)
  const uint8_t upPayload[10] = {
      vmhud::kH50AlertSpeedLimitCamera, 0x00, 0x00, 0x96, 0,
      vmhud::kH50AlertResidentialIn, 0x00, 0x01, 0x2C, 0,
  };
  uint8_t upEnc[32];
  size_t upLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpcomingAlert, upPayload, sizeof(upPayload), 101u,
      upEnc, sizeof(upEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(upEnc, upLen, 1000);
  eng.tick(1000);

  // Camera alerts default OFF: speed camera filtered out, residential promoted to slot 1.
  uint32_t seq1 = 0;
  const vmhud_ble::OsdSnapshot s1 = eng.osdSnapshot(1000, &seq1);
  assert(s1.vietmapConnected);
  assert(s1.postedSpeedLimit == 80);
  assert(s1.stickySign1 == vmhud::kSignNoPassingStart);
  assert(s1.upcomingSign1 == vmhud::kSignResidentialStart);
  assert(s1.upcomingSign1DistM == 300);
  assert(s1.upcomingSign2 == vmhud::kSignNone);

  // Calling again without change must NOT bump seq.
  uint32_t seq1b = 0;
  (void)eng.osdSnapshot(1050, &seq1b);
  assert(seq1b == seq1);

  // Enabling camera alerts restores speed camera at slot 1 and bumps seq.
  eng.setCameraAlertsEnabled(true);
  uint32_t seq2 = 0;
  const vmhud_ble::OsdSnapshot s2 = eng.osdSnapshot(1100, &seq2);
  assert(seq2 != seq1);
  assert(s2.upcomingSign1 == vmhud::kSignSpeedCamera);
  assert(s2.upcomingSign1DistM == 150);
  assert(s2.upcomingSign2 == vmhud::kSignResidentialStart);
  assert(s2.upcomingSign2DistM == 300);
  printf("  [PASS] testCameraAlertsAndPromotion\n");
}

void testCanSpeedPriorityAndGpsFallback() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", "/nonexistent_bled.log");
  wireHarness(h, eng);
  eng.onBleConnect(1000);
  eng.onH50SubChange(1, 1000);

  const uint8_t spPayload[5] = {60, 0, 0, 0, 0};
  uint8_t spEnc[32];
  size_t spLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload), 100u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, spLen, 1000);

  // H50 GPS speed = 42 km/h
  const uint8_t gpsPayload[1] = {42};
  uint8_t gpsEnc[32];
  size_t gpsLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpdateGpsSpeed, gpsPayload, sizeof(gpsPayload), 101u,
      gpsEnc, sizeof(gpsEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(gpsEnc, gpsLen, 1000);
  eng.tick(1000);

  assert(eng.osdSnapshot(1000).displaySpeedKmh == 42);

  // CAN speed = 55 km/h supersedes GPS speed while fresh
  eng.onCanSpeed(55, 0, 1200);
  assert(eng.osdSnapshot(1500).displaySpeedKmh == 55);
  assert(!eng.osdSnapshot(1500).overspeed);

  // CAN speed = 68 km/h overspeed
  eng.onCanSpeed(68, 1, 2000);
  assert(eng.osdSnapshot(2000).displaySpeedKmh == 68);
  assert(eng.osdSnapshot(2000).overspeed);

  // After CAN goes stale (> 5 s), falls back to fresh GPS speed if updated
  eng.onH50Write(gpsEnc, gpsLen, 7500);
  assert(eng.osdSnapshot(7600).displaySpeedKmh == 42);

  // Clearing CAN speed with -1 falls back cleanly
  eng.onCanSpeed(-1, -1, 7700);
  assert(eng.osdSnapshot(7700).displaySpeedKmh == 42);
  // Both stale -> -1
  assert(eng.osdSnapshot(15000).displaySpeedKmh == -1);
  printf("  [PASS] testCanSpeedPriorityAndGpsFallback\n");
}

void testOsdSnapshotUltraAndSeq() {
  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", "/nonexistent_bled.log");
  wireHarness(h, eng);
  eng.onBleConnect(1000);
  eng.onH50SubChange(1, 1000);

  // Direction info: TurnLeft (31 -> Mazda icon 2), 350m, "Le Loi"
  uint8_t dirPayload[12] = {vmhud::kH50ManeuverTurnLeft, 0, 0x01, 0x5E, 0, 0, 'L', 'e', ' ', 'L', 'o', 'i'};
  uint8_t dirEnc[32];
  size_t dirLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdDirectionInfo, dirPayload, sizeof(dirPayload), 100u,
      dirEnc, sizeof(dirEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(dirEnc, dirLen, 1000);

  // Lane info: 3 active lanes (Straight, StraightLeft, Right) in 11-byte H50 0x05 format
  const uint8_t lanePayload[11] = {
      1, 9, 0, 0,
      vmhud::kH50LaneStraight,
      vmhud::kH50LaneStraightLeft,
      vmhud::kH50LaneRight,
      0, 0, 0, 0,
  };
  uint8_t laneEnc[32];
  size_t laneLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdLaneInfo, lanePayload, sizeof(lanePayload), 101u,
      laneEnc, sizeof(laneEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(laneEnc, laneLen, 1000);
  eng.tick(1000);

  uint32_t seq = 0;
  const vmhud_ble::OsdSnapshot snap = eng.osdSnapshot(1000, &seq);
  assert(snap.navActive);
  assert(snap.navIcon == 2);
  assert(snap.navDistM == 350);
  assert(snap.laneActive);
  assert(snap.laneCount == 3);
  assert(seq >= 1);
  printf("  [PASS] testOsdSnapshotUltraAndSeq\n");
}

void testLeSupportedStatesSummary() {
  char buf[160];
  // BT 4.0 mask (bits 0..28, no bit 38 / 41)
  const uint8_t bt40[8] = {0xFF, 0xFF, 0xFF, 0x1F, 0x00, 0x00, 0x00, 0x00};
  vmhud_ble::parseLeSupportedStatesSummary(bt40, buf, sizeof(buf));
  assert(strstr(buf, "LE_States=0x000000001fffffff") != nullptr);
  assert(strstr(buf, "slave_pscan=1") != nullptr);
  assert(strstr(buf, "slave_ascan=1") != nullptr);
  assert(strstr(buf, "init_master=1") != nullptr);
  assert(strstr(buf, "conn_adv_slave=0") != nullptr);
  assert(strstr(buf, "init_slave=0") != nullptr);

  // BT 4.1+ full 42-bit mask (0x000003ffffffffff)
  const uint8_t bt41[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x00, 0x00};
  vmhud_ble::parseLeSupportedStatesSummary(bt41, buf, sizeof(buf));
  assert(strstr(buf, "LE_States=0x000003ffffffffff") != nullptr);
  assert(strstr(buf, "conn_adv_slave=1") != nullptr);
  assert(strstr(buf, "init_slave=1") != nullptr);
  printf("  [PASS] testLeSupportedStatesSummary\n");
}

void testSha1AndWsAcceptKey() {
  // Official RFC 6455 Section 1.3 handshake test vector
  char accept[32] = {};
  assert(vmhud_ble::computeWsAcceptKey("dGhlIHNhbXBsZSBub25jZQ==", accept));
  assert(strcmp(accept, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") == 0);
  // Reject too-short key
  assert(!vmhud_ble::computeWsAcceptKey("short", accept));
  printf("  [PASS] testSha1AndWsAcceptKey\n");
}

static void wsPump(vmhud_ble::OsdWsServer &srv,
                   int cfd,
                   std::string &rxBuf,
                   const vmhud_ble::OsdSnapshot &snap,
                   uint32_t snapSeq,
                   int iters = 15,
                   uint64_t nowMs = 1000) {
  for (int iter = 0; iter < iters; ++iter) {
    struct pollfd pfds[8];
    size_t n = srv.fillPollFds(pfds, 8);
    assert(n < 8);
    pfds[n].fd = cfd;
    pfds[n].events = POLLIN;
    pfds[n].revents = 0;
    int pr = poll(pfds, static_cast<nfds_t>(n + 1), 10);
    srv.handlePollEvents(pfds, n, snap, snapSeq, nowMs + static_cast<uint64_t>(iter));
    if (pr > 0 && (pfds[n].revents & (POLLIN | POLLHUP))) {
      char buf[1024];
      ssize_t rn = recv(cfd, buf, sizeof(buf), MSG_DONTWAIT);
      if (rn > 0) {
        rxBuf.append(buf, static_cast<size_t>(rn));
      } else if (rn == 0) {
        break;
      }
    }
  }
}

static void wsSendMaskedFrame(int cfd, uint8_t opcode, const uint8_t *payload, size_t len) {
  const uint8_t mask[4] = {0x37, 0xFA, 0x21, 0x3D};
  std::vector<uint8_t> frame;
  frame.push_back(static_cast<uint8_t>(0x80u | (opcode & 0x0Fu)));
  if (len <= 125u) {
    frame.push_back(static_cast<uint8_t>(0x80u | len));
  } else {
    frame.push_back(static_cast<uint8_t>(0x80u | 126u));
    frame.push_back(static_cast<uint8_t>((len >> 8) & 0xFFu));
    frame.push_back(static_cast<uint8_t>(len & 0xFFu));
  }
  frame.insert(frame.end(), mask, mask + 4);
  for (size_t i = 0; i < len; ++i) {
    frame.push_back(static_cast<uint8_t>(payload[i] ^ mask[i & 3u]));
  }
  ssize_t wn = send(cfd, frame.data(), frame.size(), 0);
  assert(wn == static_cast<ssize_t>(frame.size()));
}

static bool wsPopServerFrame(std::string &buf, uint8_t &outOpcode, std::string &outPayload) {
  if (buf.size() < 2u) return false;
  const uint8_t b0 = static_cast<uint8_t>(buf[0]);
  const uint8_t b1 = static_cast<uint8_t>(buf[1]);
  assert((b1 & 0x80u) == 0u);  // server -> client frames must be unmasked
  size_t plen = b1 & 0x7Fu;
  size_t off = 2u;
  if (plen == 126u) {
    if (buf.size() < 4u) return false;
    plen = (static_cast<size_t>(static_cast<uint8_t>(buf[2])) << 8) |
           static_cast<size_t>(static_cast<uint8_t>(buf[3]));
    off = 4u;
  }
  if (buf.size() < off + plen) return false;
  outOpcode = b0 & 0x0Fu;
  outPayload.assign(buf.data() + off, plen);
  buf.erase(0, off + plen);
  return true;
}

static int tcpConnectLoopback(uint16_t port) {
  int cfd = socket(AF_INET, SOCK_STREAM, 0);
  assert(cfd >= 0);
  struct sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  assert(connect(cfd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == 0);
  return cfd;
}

void testOsdWsServerLoopback() {
  const char *prefsPath = "/tmp/test_vmhud_osd_ws_prefs";
  const char *tok = "0123456789abcdef0123456789abcdef";
  unlink(prefsPath);

  struct CbState {
    int calls = 0;
    vmhud_ble::OsdPrefs last{};
  } cbs;

  vmhud_ble::OsdWsServer srv;
  vmhud_ble::OsdPrefs initPrefs;
  srv.configure(prefsPath, tok, initPrefs,
                [](void *ctx, const vmhud_ble::OsdPrefs &, const vmhud_ble::OsdPrefs &next) {
                  auto *s = static_cast<CbState *>(ctx);
                  ++s->calls;
                  s->last = next;
                },
                &cbs);
  assert(srv.start("127.0.0.1", 0));
  assert(srv.boundPort() != 0);

  vmhud_ble::OsdSnapshot snap;
  snap.vietmapConnected = true;
  snap.postedSpeedLimit = 60;
  snap.displaySpeedKmh = 54;
  snap.overspeed = false;
  snap.stickySign1 = vmhud::kSignNoPassingStart;
  snap.upcomingSpeedLimit = 80;
  snap.upcomingSpeedDistM = 200;
  snap.laneActive = true;
  snap.laneCount = 2;
  snap.lanes[0] = 49;
  snap.lanes[1] = 1;

  // 1. Bad token rejected with 404 Not Found
  {
    int badFd = tcpConnectLoopback(srv.boundPort());
    std::string badReq =
        "GET /ws/deadbeefdeadbeefdeadbeefdeadbeef HTTP/1.1\r\n"
        "Host: 127.0.0.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
    assert(send(badFd, badReq.data(), badReq.size(), 0) == static_cast<ssize_t>(badReq.size()));
    std::string badRx;
    wsPump(srv, badFd, badRx, snap, 7);
    assert(badRx.find("404 Not Found") != std::string::npos);
    close(badFd);
  }

  // 2. Valid RFC 6455 handshake + automatic initial JSON push
  int cfd = tcpConnectLoopback(srv.boundPort());
  std::string hsReq =
      std::string("GET /ws/") + tok + " HTTP/1.1\r\n"
      "Host: 127.0.0.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
  assert(send(cfd, hsReq.data(), hsReq.size(), 0) == static_cast<ssize_t>(hsReq.size()));

  std::string rx;
  wsPump(srv, cfd, rx, snap, 7);
  size_t hdrEnd = rx.find("\r\n\r\n");
  assert(hdrEnd != std::string::npos);
  std::string hsResp = rx.substr(0, hdrEnd);
  assert(hsResp.find("101 Switching Protocols") != std::string::npos);
  assert(hsResp.find("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") != std::string::npos);
  rx.erase(0, hdrEnd + 4u);

  uint8_t op = 0;
  std::string payload;
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0x1u);
  assert(payload.find("\"lim\":60") != std::string::npos);
  assert(payload.find("\"spd\":54") != std::string::npos);
  assert(payload.find("\"m\":1") != std::string::npos);
  assert(payload.find("\"cam\":0") != std::string::npos);
  assert(payload.find("\"la\":0") != std::string::npos);
  assert(payload.find("\"ln\":[49,1]") != std::string::npos);

  // 3. No duplicate push when state/seq unchanged
  wsPump(srv, cfd, rx, snap, 7, 5);
  assert(!wsPopServerFrame(rx, op, payload));

  // 4. Immediate push when snapSeq changes
  snap.displaySpeedKmh = 61;
  snap.overspeed = true;
  wsPump(srv, cfd, rx, snap, 8, 5);
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0x1u);
  assert(payload.find("\"spd\":61") != std::string::npos);
  assert(payload.find("\"ov\":1") != std::string::npos);

  // 5. Client Ping (0x89) -> server Pong (0x8A) echoing exact payload
  const uint8_t pingData[4] = {'p', 'i', 'n', 'g'};
  wsSendMaskedFrame(cfd, 0x9u, pingData, sizeof(pingData));
  wsPump(srv, cfd, rx, snap, 8, 5);
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0xAu);
  assert(payload == "ping");

  // 6. Client Text save command -> callback + persistence + push ACK
  const char *saveCmd = "save/5/120/40/85/1/1/0/3/1/7";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(saveCmd), strlen(saveCmd));
  wsPump(srv, cfd, rx, snap, 8, 5);
  assert(cbs.calls == 1);
  assert(cbs.last.mode == 5 && cbs.last.x == 120 && cbs.last.y == 40);
  assert(cbs.last.opacity == 85 && cbs.last.cameraAlerts == 1 && cbs.last.overTol == 3);
  assert(cbs.last.liveActivity == 0 && cbs.last.debug == 1 && cbs.last.rev == 7);
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0x1u);
  assert(payload.find("\"m\":5") != std::string::npos);
  assert(payload.find("\"cam\":1") != std::string::npos);

  vmhud_ble::OsdPrefs reloaded;
  assert(vmhud_ble::loadOsdPrefs(prefsPath, reloaded));
  assert(reloaded.mode == 5 && reloaded.x == 120 && reloaded.y == 40);
  assert(reloaded.opacity == 85 && reloaded.cameraAlerts == 1 && reloaded.overTol == 3);
  assert(reloaded.liveActivity == 0 && reloaded.debug == 1 && reloaded.rev == 7);

  // 7. Invalid save bounds ignored (prefs untouched)
  const char *badSave = "save/9/120/40/85/1/1/0/3/1/8";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(badSave), strlen(badSave));
  wsPump(srv, cfd, rx, snap, 8, 5);
  assert(cbs.calls == 1);
  assert(srv.prefs().mode == 5 && srv.prefs().rev == 7);

  // 8. Client Close frame (0x88) -> server echoes Close frame cleanly
  const uint8_t closeCode[2] = {0x03, 0xE8};  // 1000 Normal Closure
  wsSendMaskedFrame(cfd, 0x8u, closeCode, sizeof(closeCode));
  wsPump(srv, cfd, rx, snap, 8, 5);
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0x8u);

  close(cfd);
  srv.stop();
  unlink(prefsPath);
  printf("  [PASS] testOsdWsServerLoopback\n");
}

void testOsdWsServerEdgeCases() {
  const char *prefsPath = "/tmp/test_vmhud_osd_ws_edge_prefs";
  const char *tok = "fedcba9876543210fedcba9876543210";
  unlink(prefsPath);

  MockHarness h;
  vmhud_ble::VmhudEngine eng(h.gatt, "/nonexistent_bridge.log", "/nonexistent_bled.log");
  wireHarness(h, eng);
  eng.onBleConnect(1000);
  eng.onH50SubChange(1, 1000);

  // Active speed limit + speed camera (0x20, 150m) + residential (0x12, 300m)
  const uint8_t spPayload[5] = {60, 0, 0, 0, 0};
  uint8_t spEnc[32];
  size_t spLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdSpeedLimitAndStick, spPayload, sizeof(spPayload), 100u,
      spEnc, sizeof(spEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(spEnc, spLen, 1000);

  const uint8_t upPayload[10] = {
      vmhud::kH50AlertSpeedLimitCamera, 0x00, 0x00, 0x96, 0,
      vmhud::kH50AlertResidentialIn, 0x00, 0x01, 0x2C, 0,
  };
  uint8_t upEnc[32];
  size_t upLen = vmhud::h50BuildEncryptedFrame(
      vmhud::kH50CmdUpcomingAlert, upPayload, sizeof(upPayload), 101u,
      upEnc, sizeof(upEnc), vmhud_ble::aes128Cbc, false);
  eng.onH50Write(upEnc, upLen, 1000);
  eng.tick(1000);

  vmhud_ble::OsdWsServer srv;
  vmhud_ble::OsdPrefs initPrefs;
  srv.configure(prefsPath, tok, initPrefs,
                [](void *ctx, const vmhud_ble::OsdPrefs &prev, const vmhud_ble::OsdPrefs &next) {
                  auto *e = static_cast<vmhud_ble::VmhudEngine *>(ctx);
                  if (next.cameraAlerts != prev.cameraAlerts) {
                    e->setCameraAlertsEnabled(next.cameraAlerts != 0u);
                  }
                },
                &eng);
  assert(srv.start("127.0.0.1", 0));

  auto pumpTwoPhase = [&](int cfd, std::string &rxBuf, int iters = 15, uint64_t nowMs = 1000) {
    for (int iter = 0; iter < iters; ++iter) {
      struct pollfd pfds[8];
      size_t n = srv.fillPollFds(pfds, 8);
      assert(n < 8);
      pfds[n].fd = cfd;
      pfds[n].events = POLLIN;
      pfds[n].revents = 0;
      int pr = poll(pfds, static_cast<nfds_t>(n + 1), 10);
      const uint64_t t = nowMs + static_cast<uint64_t>(iter);
      srv.processPollIo(pfds, n, t);
      eng.tick(t);
      uint32_t seq = 0;
      const vmhud_ble::OsdSnapshot &snap = eng.osdSnapshot(t, &seq);
      srv.pushAndFlush(snap, seq);
      if (pr > 0 && (pfds[n].revents & (POLLIN | POLLHUP))) {
        char buf[1024];
        ssize_t rn = recv(cfd, buf, sizeof(buf), MSG_DONTWAIT);
        if (rn > 0) {
          rxBuf.append(buf, static_cast<size_t>(rn));
        } else if (rn == 0) {
          break;
        }
      }
    }
  };

  // 1. Missing Upgrade: websocket header -> 400 Bad Request
  {
    int fd = tcpConnectLoopback(srv.boundPort());
    std::string req =
        std::string("GET /ws/") + tok + " HTTP/1.1\r\n"
        "Host: 127.0.0.1\r\nConnection: Upgrade\r\n"
        "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
    assert(send(fd, req.data(), req.size(), 0) == static_cast<ssize_t>(req.size()));
    std::string rx;
    pumpTwoPhase(fd, rx);
    assert(rx.find("400 Bad Request") != std::string::npos);
    close(fd);
  }

  // 2. Split HTTP upgrade handshake across two send() calls + initial state
  int cfd = tcpConnectLoopback(srv.boundPort());
  std::string hsPart1 =
      std::string("GET /ws/") + tok + " HTTP/1.1\r\nHost: 127.0.0.1\r\nUp";
  std::string hsPart2 =
      "grade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
  assert(send(cfd, hsPart1.data(), hsPart1.size(), 0) == static_cast<ssize_t>(hsPart1.size()));
  std::string rx;
  pumpTwoPhase(cfd, rx, 5);
  assert(rx.empty());
  assert(send(cfd, hsPart2.data(), hsPart2.size(), 0) == static_cast<ssize_t>(hsPart2.size()));
  pumpTwoPhase(cfd, rx);

  size_t hdrEnd = rx.find("\r\n\r\n");
  assert(hdrEnd != std::string::npos);
  assert(rx.substr(0, hdrEnd).find("101 Switching Protocols") != std::string::npos);
  rx.erase(0, hdrEnd + 4u);

  uint8_t op = 0;
  std::string payload;
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0x1u);
  assert(payload.find("\"cam\":0") != std::string::npos);
  assert(payload.find("\"u1\":18") != std::string::npos);  // residential promoted while cam=0
  assert(payload.find("\"u2\":0") != std::string::npos);

  // 3. Two-phase atomic toggle: cam=0 -> cam=1 pushes BOTH cam:1 AND u1:32, u2:18 in one frame
  const char *enableCam = "save/1/610/24/100/1/1/0/0/0/1";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(enableCam), strlen(enableCam));
  pumpTwoPhase(cfd, rx, 5);
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0x1u);
  assert(payload.find("\"cam\":1") != std::string::npos);
  assert(payload.find("\"u1\":32") != std::string::npos);  // 0x20 speed camera
  assert(payload.find("\"u2\":18") != std::string::npos);  // 0x12 residential

  // 4. Unmasked client frame -> server sends Close (0x8)
  const uint8_t unmasked[4] = {0x81, 0x02, 'h', 'i'};
  assert(send(cfd, unmasked, sizeof(unmasked), 0) == static_cast<ssize_t>(sizeof(unmasked)));
  pumpTwoPhase(cfd, rx, 5);
  assert(wsPopServerFrame(rx, op, payload));
  assert(op == 0x8u);
  close(cfd);

  // 5. Fragmented (FIN=0) client frame -> server sends Close (0x8)
  {
    int ffd = tcpConnectLoopback(srv.boundPort());
    std::string req = hsPart1 + hsPart2;
    assert(send(ffd, req.data(), req.size(), 0) == static_cast<ssize_t>(req.size()));
    std::string frx;
    pumpTwoPhase(ffd, frx);
    size_t fe = frx.find("\r\n\r\n");
    assert(fe != std::string::npos);
    frx.erase(0, fe + 4u);
    assert(wsPopServerFrame(frx, op, payload));  // consume initial state

    const uint8_t frag[8] = {0x01, 0x82, 0x11, 0x22, 0x33, 0x44, 'h' ^ 0x11, 'i' ^ 0x22};
    assert(send(ffd, frag, sizeof(frag), 0) == static_cast<ssize_t>(sizeof(frag)));
    pumpTwoPhase(ffd, frx, 5);
    assert(wsPopServerFrame(frx, op, payload));
    assert(op == 0x8u);
    close(ffd);
  }

  // 6. Stalled handshake client is reaped after kHandshakeIdleMs (2 s)
  {
    int sfd = tcpConnectLoopback(srv.boundPort());
    std::string dummy;
    pumpTwoPhase(sfd, dummy, 2, 2000);
    struct pollfd pfds[8];
    assert(srv.fillPollFds(pfds, 8) == 2u);  // listenFd + stalled client
    srv.processPollIo(pfds, 2u, 2000ull + vmhud_ble::OsdWsServer::kHandshakeIdleMs + 10ull);
    assert(srv.fillPollFds(pfds, 8) == 1u);  // only listenFd remains
    close(sfd);
  }

  srv.stop();
  unlink(prefsPath);
  printf("  [PASS] testOsdWsServerEdgeCases\n");
}

void testTpmsC33Codec() {
  vmhud::TpmsStreamFramer framer;
  std::vector<vmhud::TpmsEvent> events;
  auto emit = [&](const vmhud::TpmsEvent &e) { events.push_back(e); };

  // 1. Standard 0x08 reading: wheel 1, alarm 0, P=23 (2.30 Bar), T=34 C
  uint8_t f08[10] = {0xFC, 0x08, 0x00, 0x01, 0x00, 23, 34, 0, 0, 0};
  f08[9] = vmhud::tpmsXorChecksum(f08, 9);
  // Feed split across two chunks preceded by junk noise
  const uint8_t junk[3] = {0xAA, 0xFC, 0xFF};
  framer.feed(junk, sizeof(junk), emit);
  framer.feed(f08, 4, emit);
  assert(events.empty());
  framer.feed(f08 + 4, 6, emit);
  assert(events.size() == 1);
  assert(events[0].kind == vmhud::kTpmsEvtTire);
  assert(events[0].reading.wheel == 1);
  assert(events[0].reading.pressureBar100 == 230);
  assert(events[0].reading.tempC == 34);
  assert(events[0].reading.alarm == 0);

  // 2. High-precision 0x09 reading: wheel 2, raw=334 (334*100/145 ≈ 230 -> 2.30 Bar), T=41 C
  uint8_t f09[11] = {0xFC, 0x09, 0x00, 0x02, 0x00, 0x01, 0x4E, 41, 0, 0, 0};
  f09[10] = vmhud::tpmsXorChecksum(f09, 10);
  framer.feed(f09, sizeof(f09), emit);
  assert(events.size() == 2);
  assert(events[1].reading.wheel == 2);
  assert(events[1].reading.pressureBar100 == 230);
  assert(events[1].reading.tempC == 41);

  // 3. Swap command builder & ACK 0x04
  uint8_t swapCmd[6] = {};
  assert(vmhud::tpmsBuildTireSwapCmd(1, 1, swapCmd) == 0u);
  assert(vmhud::tpmsBuildTireSwapCmd(0, 2, swapCmd) == 0u);
  assert(vmhud::tpmsBuildTireSwapCmd(1, 3, swapCmd) == 6u);
  assert(swapCmd[0] == 0xFC && swapCmd[1] == 0x04 && swapCmd[2] == 0xE5);
  framer.feed(swapCmd, sizeof(swapCmd), emit);
  assert(events.size() == 3);
  assert(events[2].kind == vmhud::kTpmsEvtAckSwap);
  assert(events[2].swapW1 == 1 && events[2].swapW2 == 3);

  // 4. Health evaluation thresholds
  assert(vmhud::tpmsEvaluateHealth(230, 35, 0, 18, 32, 70) == vmhud::kTpmsHealthNormal);
  assert(vmhud::tpmsEvaluateHealth(170, 35, 0, 18, 32, 70) == vmhud::kTpmsHealthLowPressure);
  assert(vmhud::tpmsEvaluateHealth(330, 35, 0, 18, 32, 70) == vmhud::kTpmsHealthHighPressure);
  assert(vmhud::tpmsEvaluateHealth(230, 75, 0, 18, 32, 70) == vmhud::kTpmsHealthHighTemp);
  assert(vmhud::tpmsEvaluateHealth(230, 35, 4, 18, 32, 70) == vmhud::kTpmsHealthFault);

  // 5. All 4 sensor IDs (0x11)
  uint8_t f11[19] = {
      0xFC, 0x11,
      0x11, 0x22, 0x33, 0x44,
      0x55, 0x66, 0x77, 0x88,
      0x99, 0xAA, 0xBB, 0xCC,
      0xDD, 0xEE, 0xFF, 0x01,
      0x00,
  };
  f11[18] = vmhud::tpmsXorChecksum(f11, 18);
  framer.feed(f11, sizeof(f11), emit);
  assert(events.size() == 4);
  assert(events[3].kind == vmhud::kTpmsEvtAllSensorIds);
  assert(strcmp(events[3].sensorIds[0], "11223344") == 0);
  assert(strcmp(events[3].sensorIds[3], "DDEEFF01") == 0);

  printf("  [PASS] testTpmsC33Codec\n");
}

void testEsp32SerialBridge() {
  std::vector<std::string> txLines;
  int splim = 0;
  bool over = false;
  int navIcon = 0;
  uint8_t lanes[8] = {};

  vmhud_ble::Esp32SerialBridge br;
  vmhud_ble::EngineCallbacks cb;
  cb.ctx = &txLines;
  cb.writeSplim = [](void *, int) {};
  br.setWriteOverride(
      [](void *ctx, const char *data, size_t len) -> bool {
        static_cast<std::vector<std::string> *>(ctx)->emplace_back(data, len);
        return true;
      },
      &txLines);
  struct HudRec {
    int *splim;
    bool *over;
    int *navIcon;
    uint8_t *lanes;
    int clearSplimCnt;
    int clearOverCnt;
    int clearNavCnt;
    int clearLaneCnt;
    int clearNextCnt;
  } rec{&splim, &over, &navIcon, lanes, 0, 0, 0, 0, 0};
  cb.ctx = &rec;
  cb.writeSplim = [](void *c, int l) { *static_cast<HudRec *>(c)->splim = l; };
  cb.clearSplim = [](void *c) { ++static_cast<HudRec *>(c)->clearSplimCnt; *static_cast<HudRec *>(c)->splim = 0; };
  cb.writeOver = [](void *c) { *static_cast<HudRec *>(c)->over = true; };
  cb.clearOver = [](void *c) { ++static_cast<HudRec *>(c)->clearOverCnt; *static_cast<HudRec *>(c)->over = false; };
  cb.clearNextSplim = [](void *c) { ++static_cast<HudRec *>(c)->clearNextCnt; };
  cb.writeNav = [](void *c, int icon, uint32_t, const char *) { *static_cast<HudRec *>(c)->navIcon = icon; };
  cb.clearNav = [](void *c) { ++static_cast<HudRec *>(c)->clearNavCnt; *static_cast<HudRec *>(c)->navIcon = 0; };
  cb.writeLane = [](void *c, const uint8_t l[8]) { memcpy(static_cast<HudRec *>(c)->lanes, l, 8); };
  cb.clearLane = [](void *c) { ++static_cast<HudRec *>(c)->clearLaneCnt; memset(static_cast<HudRec *>(c)->lanes, 0, 8); };
  br.setCallbacks(cb);

  br.feedLine("SPLIM 60", 1000);
  br.feedLine("OVER 1", 1000);
  br.feedLine("NAV 2 350 Le Loi", 1000);
  br.feedLine("LANE 49 1 33 0 0 0 0 0", 1000);
  assert(splim == 60 && over && navIcon == 2 && lanes[1] == 1 && lanes[2] == 33);

  // OSD with speed camera (32=0x20) + residential (18=0x12)
  br.feedLine("OSD 1 60 48 0 16 0 80 200 32 150 18 300 1 2 350 49,1,33,0,0,0,0,0", 1100);
  br.setCameraAlertsEnabled(false);
  auto s1 = br.osdSnapshot(1100);
  assert(s1.vietmapConnected && s1.postedSpeedLimit == 60 && s1.displaySpeedKmh == 48);
  assert(s1.upcomingSign1 == 18 && s1.upcomingSign2 == 0);  // camera filtered out
  assert(s1.laneCount == 3);

  // CAN speed overrides GPS speed; 1-byte CAN overspeed preserves CAN speed
  br.onCanSpeed(55, 0, 1200);
  br.setCameraAlertsEnabled(true);
  auto s2 = br.osdSnapshot(1200);
  assert(s2.displaySpeedKmh == 55 && !s2.overspeed);
  assert(s2.upcomingSign1 == 32 && s2.upcomingSign2 == 18);

  br.onCanOverspeed(1, 1250);
  auto s2b = br.osdSnapshot(1250);
  assert(s2b.displaySpeedKmh == 55 && s2b.overspeed);

  // TPMS telemetry + scan + TPMS_SCAN_END + swap ACK
  br.feedLine("TPMS 1 230 34 0 2 235 35 0 3 165 38 0 1 225 33 0 4|iCar-C33|AA:BB:CC:DD:EE:FF", 1300);
  br.feedLine("TPMS_DEV 11:22:33:44:55:66 0 -70 TPMS-Weak", 1300);
  br.feedLine("TPMS_DEV AA:BB:CC:DD:EE:FF 1 -52 iCar-C33", 1300);
  br.feedLine("TPMS_SWAP_OK 1 3", 1300);
  uint32_t seqTpms1 = 0;
  auto s3 = br.osdSnapshot(1300, &seqTpms1);
  assert(s3.tpms.esp32Connected && s3.tpms.tpmsConnected);
  assert(s3.tpms.wheels[0].bar100 == 230 && s3.tpms.wheels[2].bar100 == 165);
  assert(strcmp(s3.tpms.devName, "iCar-C33") == 0);
  assert(s3.tpms.scanCount == 2);
  assert(strcmp(s3.tpms.scanList[0].mac, "AA:BB:CC:DD:EE:FF") == 0);  // sorted by RSSI desc
  assert(s3.tpms.swapSeq == 1 && s3.tpms.lastSwapW1 == 1 && s3.tpms.lastSwapW2 == 3);

  // ageS increments within <= 90 do NOT bump snapSeq; crossing 90 -> 91 DOES
  br.feedLine("TPMS 1 230 34 0 88 235 35 0 3 165 38 0 1 225 33 0 4|iCar-C33|AA:BB:CC:DD:EE:FF", 1310);
  uint32_t seqTpms2 = 0;
  (void)br.osdSnapshot(1310, &seqTpms2);
  assert(seqTpms2 == seqTpms1);
  br.feedLine("TPMS 1 230 34 0 91 235 35 0 3 165 38 0 1 225 33 0 4|iCar-C33|AA:BB:CC:DD:EE:FF", 1320);
  uint32_t seqTpms3 = 0;
  (void)br.osdSnapshot(1320, &seqTpms3);
  assert(seqTpms3 != seqTpms2);

  // Command validation & formatting + TPMS_SCAN_END clears scanning immediately
  txLines.clear();
  assert(!br.handleTpmsWsCmd("pair/INVALID/0/x", 1400));
  assert(!br.handleTpmsWsCmd("swap/2/2", 1400));
  assert(br.handleTpmsWsCmd("scan/1", 1400));
  assert(br.osdSnapshot(1400).tpms.scanning);
  br.feedLine("TPMS_SCAN_END", 1410);
  assert(!br.osdSnapshot(1410).tpms.scanning);
  assert(br.handleTpmsWsCmd("pair/AA:BB:CC:DD:EE:FF/1/iCar-C33", 1420));
  assert(br.handleTpmsWsCmd("swap/1/3", 1420));
  assert(br.handleTpmsWsCmd("forget", 1420));
  assert(txLines.size() == 4);
  assert(txLines[0] == "CMU:TPMS_SCAN 1\n");
  assert(txLines[1] == "CMU:TPMS_PAIR AA:BB:CC:DD:EE:FF 1 iCar-C33\n");
  assert(txLines[2] == "CMU:TPMS_SWAP 1 3\n");
  assert(txLines[3] == "CMU:TPMS_FORGET\n");

  // OSD 0 (VietMap disconnect) immediately clears all HUD outputs
  br.feedLine("OSD 0 0 -1 0 0 0 0 0 0 0 0 0 0 0 0 0,0,0,0,0,0,0,0", 1500);
  assert(rec.clearSplimCnt >= 1 && rec.clearOverCnt >= 1 &&
         rec.clearNavCnt >= 1 && rec.clearLaneCnt >= 1 && rec.clearNextCnt >= 1);

  // Re-send OSD 1 with GPS overspeed=0; stale CAN overspeed (> 5s) expires & emits CANOVER -1
  txLines.clear();
  br.feedLine("OSD 1 60 48 0 0 0 0 0 0 0 0 0 0 0 0 0,0,0,0,0,0,0,0", 1550);
  br.onCanOverspeed(1, 1550);
  assert(br.osdSnapshot(1550).overspeed);
  txLines.clear();
  br.tick(6600);
  assert(!br.osdSnapshot(6600).overspeed);
  bool sawCanOverOff = false;
  for (const auto &l : txLines) {
    if (l == "CMU:CANOVER -1\n") sawCanOverOff = true;
  }
  assert(sawCanOverOff);

  // Serial timeout expires ESP32 & VietMap cleanly
  br.tick(15000);
  auto s4 = br.osdSnapshot(15000);
  assert(!s4.tpms.esp32Connected && !s4.vietmapConnected);
  printf("  [PASS] testEsp32SerialBridge\n");
}

void testOsdWsServerTpmsAndLegacyPrefs() {
  const char *prefsPath = "/tmp/test_vmhud_osd_tpms_prefs";
  const char *tok = "abcdef0123456789abcdef0123456789";
  unlink(prefsPath);

  // 1. Legacy prefs file without tpms_* keys keeps TPMS defaults
  {
    FILE *f = fopen(prefsPath, "w");
    assert(f != nullptr);
    fprintf(f, "mode=2\nx=90\ny=128\nopacity=85\nrev=4\n");
    fclose(f);
    vmhud_ble::OsdPrefs lp;
    assert(vmhud_ble::loadOsdPrefs(prefsPath, lp));
    assert(lp.mode == 2 && lp.x == 90 && lp.y == 128 && lp.opacity == 85 && lp.rev == 4);
    assert(lp.showLanes == 1);
    assert(lp.tpmsMode == 1 && lp.tpmsUnit == 0 && lp.tpmsMinBar10 == 18 && lp.tpmsMaxBar10 == 32);
  }

  std::vector<std::string> tpmsCmds;
  vmhud_ble::OsdWsServer srv;
  vmhud_ble::OsdPrefs initP;
  assert(vmhud_ble::loadOsdPrefs(prefsPath, initP));
  srv.configure(prefsPath, tok, initP, nullptr, &tpmsCmds,
                [](void *ctx, const char *cmd) {
                  static_cast<std::vector<std::string> *>(ctx)->emplace_back(cmd);
                });
  assert(srv.start("127.0.0.1", 0));

  vmhud_ble::OsdSnapshot snap;
  snap.tpms.esp32Connected = true;
  snap.tpms.tpmsConnected = true;
  snap.tpms.wheels[0].bar100 = 230;
  snap.tpms.wheels[0].tempC = 34;
  snprintf(snap.tpms.devName, sizeof(snap.tpms.devName), "iCar\"C33");

  int cfd = tcpConnectLoopback(srv.boundPort());
  std::string hsReq = std::string("GET /ws/") + tok + " HTTP/1.1\r\n"
      "Host: 127.0.0.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
  assert(send(cfd, hsReq.data(), hsReq.size(), 0) == static_cast<ssize_t>(hsReq.size()));
  std::string rx;
  wsPump(srv, cfd, rx, snap, 1);
  size_t he = rx.find("\r\n\r\n");
  assert(he != std::string::npos);
  rx.erase(0, he + 4u);

  uint8_t op = 0;
  std::string payload;
  assert(wsPopServerFrame(rx, op, payload));
  assert(payload.find("\"nm\":\"iCar\\\"C33\"") != std::string::npos);
  assert(payload.find("[230,34,0,0]") != std::string::npos);

  // 2. tsave updates & persists TPMS prefs; invalid tmin >= tmax rejected
  const char *tsaveBad = "tsave/2/40/60/1/1/32/28/75/5";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(tsaveBad), strlen(tsaveBad));
  wsPump(srv, cfd, rx, snap, 1, 5);
  assert(srv.prefs().tpmsUnit == 0);

  const char *tsaveOk = "tsave/2/40/60/1/1/19/34/75/6";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(tsaveOk), strlen(tsaveOk));
  wsPump(srv, cfd, rx, snap, 1, 5);
  assert(srv.prefs().tpmsMode == 2 && srv.prefs().tpmsX == 40 && srv.prefs().tpmsY == 60);
  assert(srv.prefs().tpmsUnit == 1 && srv.prefs().tpmsTemp == 1);
  assert(srv.prefs().tpmsMinBar10 == 19 && srv.prefs().tpmsMaxBar10 == 34 && srv.prefs().tpmsMaxTempC == 75);

  vmhud_ble::OsdPrefs reloaded;
  assert(vmhud_ble::loadOsdPrefs(prefsPath, reloaded));
  assert(reloaded.tpmsMode == 2 && reloaded.tpmsUnit == 1 && reloaded.tpmsMaxTempC == 75);

  // 3. tcmd forwarded cleanly
  const char *tcmd = "tcmd/scan/1";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(tcmd), strlen(tcmd));
  wsPump(srv, cfd, rx, snap, 1, 5);
  assert(tpmsCmds.size() == 1 && tpmsCmds[0] == "scan/1");

  // 4. 11-segment save toggles show_lanes=0 and persists; 10-segment legacy save preserves it
  const char *saveLnOff = "save/2/90/128/85/1/0/0/2/0/7/0";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(saveLnOff), strlen(saveLnOff));
  wsPump(srv, cfd, rx, snap, 1, 5);
  assert(srv.prefs().showLanes == 0);
  vmhud_ble::OsdPrefs lnReloaded;
  assert(vmhud_ble::loadOsdPrefs(prefsPath, lnReloaded));
  assert(lnReloaded.showLanes == 0);
  bool sawLnZero = false;
  while (wsPopServerFrame(rx, op, payload)) {
    if (payload.find("\"p\":{") != std::string::npos && payload.find("\"ln\":0") != std::string::npos) {
      sawLnZero = true;
    }
  }
  assert(sawLnZero);

  const char *saveLegacy10 = "save/2/90/128/85/1/0/0/2/0/8";
  wsSendMaskedFrame(cfd, 0x1u, reinterpret_cast<const uint8_t *>(saveLegacy10), strlen(saveLegacy10));
  wsPump(srv, cfd, rx, snap, 1, 5);
  assert(srv.prefs().showLanes == 0);

  close(cfd);
  srv.stop();
  unlink(prefsPath);
  printf("  [PASS] testOsdWsServerTpmsAndLegacyPrefs\n");
}

}  // namespace

int main() {
  printf("Running vmhud_bled host unit tests...\n");
  testAes128CbcNistAndH50();
  testGattDiscoveryAndH50EndToEnd();
  testFffaFffbDebugAndLogTransfer();
  testHciAclReassembly();
  testDeflateRawAndCompressedLogTransfer();
  testH50LaneGuidanceEndToEnd();
  testBootStrikeHelper();
  testShimStatusParsing();
  testForceLocalDisconnect();
  testHciFeedRxBytesBackToBack();
  testNextPollTimeoutAdaptive();
  testVmhudIpcPacketValidationAndRoundTrip();
  testLogPullTailCapWithDeflate();
  testOverTolAndCanOverspeed();
  testUpcomingAlertPersistsWhileStationaryUntilCleared();
  testLiveActivityToggle();
  testCameraAlertsAndPromotion();
  testCanSpeedPriorityAndGpsFallback();
  testOsdSnapshotUltraAndSeq();
  testLeSupportedStatesSummary();
  testSha1AndWsAcceptKey();
  testOsdWsServerLoopback();
  testOsdWsServerEdgeCases();
  testTpmsC33Codec();
  testEsp32SerialBridge();
  testOsdWsServerTpmsAndLegacyPrefs();
  printf("All vmhud_bled tests passed!\n");
  return 0;
}
