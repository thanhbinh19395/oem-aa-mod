// SPDX-License-Identifier: AGPL-3.0-or-later
// Userspace BLE ATT / GATT server (L2CAP CID 0x0004) for VietMap H50 (FFFF)
// and CarPlay Helper (FFF8 / FFF9 / FFFA / FFFB). Zero dynamic allocation.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace vmhud_ble {

static constexpr uint16_t kL2capCidAtt      = 0x0004;
static constexpr uint16_t kDefaultAttMtu   = 23;
static constexpr uint16_t kMaxAttMtu       = 247;

// ATT Opcodes
static constexpr uint8_t kAttErrorRsp         = 0x01;
static constexpr uint8_t kAttExchangeMtuReq   = 0x02;
static constexpr uint8_t kAttExchangeMtuRsp   = 0x03;
static constexpr uint8_t kAttFindInfoReq      = 0x04;
static constexpr uint8_t kAttFindInfoRsp      = 0x05;
static constexpr uint8_t kAttFindByTypeValReq = 0x06;
static constexpr uint8_t kAttFindByTypeValRsp = 0x07;
static constexpr uint8_t kAttReadByTypeReq    = 0x08;
static constexpr uint8_t kAttReadByTypeRsp    = 0x09;
static constexpr uint8_t kAttReadReq          = 0x0A;
static constexpr uint8_t kAttReadRsp          = 0x0B;
static constexpr uint8_t kAttReadBlobReq      = 0x0C;
static constexpr uint8_t kAttReadBlobRsp      = 0x0D;
static constexpr uint8_t kAttReadByGroupReq   = 0x10;
static constexpr uint8_t kAttReadByGroupRsp   = 0x11;
static constexpr uint8_t kAttWriteReq         = 0x12;
static constexpr uint8_t kAttWriteRsp         = 0x13;
static constexpr uint8_t kAttPrepareWriteReq  = 0x16;
static constexpr uint8_t kAttPrepareWriteRsp  = 0x17;
static constexpr uint8_t kAttExecuteWriteReq  = 0x18;
static constexpr uint8_t kAttExecuteWriteRsp  = 0x19;
static constexpr uint8_t kAttHandleValNotify  = 0x1B;
static constexpr uint8_t kAttWriteCmd         = 0x52;

// ATT Error Codes
static constexpr uint8_t kAttErrInvalidHandle     = 0x01;
static constexpr uint8_t kAttErrReadNotPermitted  = 0x02;
static constexpr uint8_t kAttErrWriteNotPermitted = 0x03;
static constexpr uint8_t kAttErrInvalidPdu        = 0x04;
static constexpr uint8_t kAttErrReqNotSupported   = 0x06;
static constexpr uint8_t kAttErrInvalidOffset     = 0x07;
static constexpr uint8_t kAttErrAttrNotFound      = 0x0A;
static constexpr uint8_t kAttErrInvalidAttrLen    = 0x0D;

// Attribute handles
static constexpr uint16_t kHdlGapSvc        = 0x0001;
static constexpr uint16_t kHdlGapNameDecl   = 0x0002;
static constexpr uint16_t kHdlGapNameVal    = 0x0003;
static constexpr uint16_t kHdlGapAppDecl    = 0x0004;
static constexpr uint16_t kHdlGapAppVal     = 0x0005;

static constexpr uint16_t kHdlGattSvc       = 0x0006;
static constexpr uint16_t kHdlGattScDecl    = 0x0007;
static constexpr uint16_t kHdlGattScVal     = 0x0008;
static constexpr uint16_t kHdlGattScCccd    = 0x0009;

static constexpr uint16_t kHdlH50Svc        = 0x0010;
static constexpr uint16_t kHdlH50WriteDecl  = 0x0011;
static constexpr uint16_t kHdlH50WriteVal   = 0x0012;  // 0x9ABC
static constexpr uint16_t kHdlH50NotifyDecl = 0x0013;
static constexpr uint16_t kHdlH50NotifyVal  = 0x0014;  // 0x1234
static constexpr uint16_t kHdlH50NotifyCccd = 0x0015;  // 0x2902

static constexpr uint16_t kHdlCphSvc        = 0x0020;
static constexpr uint16_t kHdlCphTelDecl    = 0x0021;
static constexpr uint16_t kHdlCphTelVal     = 0x0022;  // 0xFFF9
static constexpr uint16_t kHdlCphTelCccd    = 0x0023;  // 0x2902
static constexpr uint16_t kHdlCphCtrlDecl   = 0x0024;
static constexpr uint16_t kHdlCphCtrlVal    = 0x0025;  // 0xFFFA
static constexpr uint16_t kHdlCphLogDecl    = 0x0026;
static constexpr uint16_t kHdlCphLogVal     = 0x0027;  // 0xFFFB
static constexpr uint16_t kHdlCphLogCccd    = 0x0028;  // 0x2902

// Standard UUID16
static constexpr uint16_t kUuidPrimarySvc   = 0x2800;
static constexpr uint16_t kUuidCharDecl     = 0x2803;
static constexpr uint16_t kUuidCccd         = 0x2902;

static constexpr uint16_t kUuidGapSvc       = 0x1800;
static constexpr uint16_t kUuidGapName      = 0x2A00;
static constexpr uint16_t kUuidGapAppear    = 0x2A01;
static constexpr uint16_t kUuidGattSvc      = 0x1801;
static constexpr uint16_t kUuidSvcChanged   = 0x2A05;

static constexpr uint16_t kUuidH50Svc       = 0xFFFF;
static constexpr uint16_t kUuidH50Write     = 0x9ABC;
static constexpr uint16_t kUuidH50Notify    = 0x1234;

static constexpr uint16_t kUuidCphSvc       = 0xFFF8;
static constexpr uint16_t kUuidCphTelemetry = 0xFFF9;
static constexpr uint16_t kUuidCphControl   = 0xFFFA;
static constexpr uint16_t kUuidCphLog       = 0xFFFB;

struct GattCallbacks {
  void *ctx = nullptr;
  void (*sendAtt)(void *ctx, const uint8_t *pdu, size_t len) = nullptr;
  void (*onH50Write)(void *ctx, const uint8_t *data, size_t len) = nullptr;
  void (*onH50SubChange)(void *ctx, uint16_t cccd) = nullptr;
  void (*onCphCtrlWrite)(void *ctx, const uint8_t *data, size_t len) = nullptr;
  void (*onCphSubChange)(void *ctx, uint16_t cccd) = nullptr;
  void (*onCphLogSubChange)(void *ctx, uint16_t cccd) = nullptr;
};

class BleGattServer {
 public:
  explicit BleGattServer(const char *deviceName = "VIETMAP-HUD-H50") {
    setDeviceName(deviceName);
    resetConnectionState();
  }

  void setCallbacks(const GattCallbacks &cb) { cb_ = cb; }

  void setDeviceName(const char *name) {
    memset(deviceName_, 0, sizeof(deviceName_));
    if (name) {
      size_t n = strlen(name);
      if (n >= sizeof(deviceName_)) n = sizeof(deviceName_) - 1u;
      memcpy(deviceName_, name, n);
      deviceNameLen_ = n;
    } else {
      deviceNameLen_ = 0;
    }
  }

  void resetConnectionState() {
    attMtu_ = kDefaultAttMtu;
    cccdGattSc_ = 0;
    cccdH50_ = 0;
    cccdCphTel_ = 0;
    cccdCphLog_ = 0;
    prepHandle_ = 0;
    prepLen_ = 0;
  }

  void setCphValue(const uint8_t *data, size_t len) {
    if (!data || len > sizeof(cphVal_)) return;
    memcpy(cphVal_, data, len);
    cphValLen_ = len;
  }

  uint16_t mtu() const { return attMtu_; }
  uint16_t h50Cccd() const { return cccdH50_; }
  uint16_t cphTelCccd() const { return cccdCphTel_; }
  uint16_t cphLogCccd() const { return cccdCphLog_; }

  bool notifyH50(const uint8_t *data, size_t len, bool force = false) {
    if (!force && (cccdH50_ & 0x0001u) == 0) return false;
    return sendNotification(kHdlH50NotifyVal, data, len);
  }

  bool notifyCphTelemetry(const uint8_t *data, size_t len) {
    if ((cccdCphTel_ & 0x0001u) == 0) return false;
    return sendNotification(kHdlCphTelVal, data, len);
  }

  bool notifyCphLog(const uint8_t *data, size_t len) {
    if ((cccdCphLog_ & 0x0001u) == 0) return false;
    return sendNotification(kHdlCphLogVal, data, len);
  }

  void handleAttPdu(const uint8_t *pdu, size_t len) {
    if (!pdu || len == 0) return;
    const uint8_t op = pdu[0];
    switch (op) {
      case kAttExchangeMtuReq:
        handleExchangeMtu(pdu, len);
        break;
      case kAttFindInfoReq:
        handleFindInfo(pdu, len);
        break;
      case kAttFindByTypeValReq:
        handleFindByTypeValue(pdu, len);
        break;
      case kAttReadByTypeReq:
        handleReadByType(pdu, len);
        break;
      case kAttReadReq:
        handleRead(pdu, len, 0, false);
        break;
      case kAttReadBlobReq:
        handleReadBlob(pdu, len);
        break;
      case kAttReadByGroupReq:
        handleReadByGroupType(pdu, len);
        break;
      case kAttWriteReq:
        handleWrite(pdu, len, true);
        break;
      case kAttWriteCmd:
        handleWrite(pdu, len, false);
        break;
      case kAttPrepareWriteReq:
        handlePrepareWrite(pdu, len);
        break;
      case kAttExecuteWriteReq:
        handleExecuteWrite(pdu, len);
        break;
      default:
        sendError(op, 0x0000, kAttErrReqNotSupported);
        break;
    }
  }

 private:
  struct Attr {
    uint16_t handle;
    uint16_t uuid16;
    uint16_t groupEnd;
    uint8_t  kind;  // 0=svc, 1=charDecl, 2=val, 3=cccd
    uint8_t  props;
    uint16_t valHandle;
    uint16_t valUuid16;
  };

  static constexpr uint8_t kKindSvc      = 0;
  static constexpr uint8_t kKindCharDecl = 1;
  static constexpr uint8_t kKindVal      = 2;
  static constexpr uint8_t kKindCccd     = 3;

  static const Attr *table(size_t &count) {
    static const Attr kTable[] = {
        {kHdlGapSvc, kUuidPrimarySvc, kHdlGapAppVal, kKindSvc, 0, 0, kUuidGapSvc},
        {kHdlGapNameDecl, kUuidCharDecl, 0, kKindCharDecl, 0x02, kHdlGapNameVal, kUuidGapName},
        {kHdlGapNameVal, kUuidGapName, 0, kKindVal, 0x02, 0, 0},
        {kHdlGapAppDecl, kUuidCharDecl, 0, kKindCharDecl, 0x02, kHdlGapAppVal, kUuidGapAppear},
        {kHdlGapAppVal, kUuidGapAppear, 0, kKindVal, 0x02, 0, 0},

        {kHdlGattSvc, kUuidPrimarySvc, kHdlGattScCccd, kKindSvc, 0, 0, kUuidGattSvc},
        {kHdlGattScDecl, kUuidCharDecl, 0, kKindCharDecl, 0x20, kHdlGattScVal, kUuidSvcChanged},
        {kHdlGattScVal, kUuidSvcChanged, 0, kKindVal, 0x20, 0, 0},
        {kHdlGattScCccd, kUuidCccd, 0, kKindCccd, 0x0A, 0, 0},

        {kHdlH50Svc, kUuidPrimarySvc, kHdlH50NotifyCccd, kKindSvc, 0, 0, kUuidH50Svc},
        {kHdlH50WriteDecl, kUuidCharDecl, 0, kKindCharDecl, 0x0C, kHdlH50WriteVal, kUuidH50Write},
        {kHdlH50WriteVal, kUuidH50Write, 0, kKindVal, 0x0C, 0, 0},
        {kHdlH50NotifyDecl, kUuidCharDecl, 0, kKindCharDecl, 0x12, kHdlH50NotifyVal, kUuidH50Notify},
        {kHdlH50NotifyVal, kUuidH50Notify, 0, kKindVal, 0x12, 0, 0},
        {kHdlH50NotifyCccd, kUuidCccd, 0, kKindCccd, 0x0A, 0, 0},

        {kHdlCphSvc, kUuidPrimarySvc, kHdlCphLogCccd, kKindSvc, 0, 0, kUuidCphSvc},
        {kHdlCphTelDecl, kUuidCharDecl, 0, kKindCharDecl, 0x12, kHdlCphTelVal, kUuidCphTelemetry},
        {kHdlCphTelVal, kUuidCphTelemetry, 0, kKindVal, 0x12, 0, 0},
        {kHdlCphTelCccd, kUuidCccd, 0, kKindCccd, 0x0A, 0, 0},
        {kHdlCphCtrlDecl, kUuidCharDecl, 0, kKindCharDecl, 0x0C, kHdlCphCtrlVal, kUuidCphControl},
        {kHdlCphCtrlVal, kUuidCphControl, 0, kKindVal, 0x0C, 0, 0},
        {kHdlCphLogDecl, kUuidCharDecl, 0, kKindCharDecl, 0x10, kHdlCphLogVal, kUuidCphLog},
        {kHdlCphLogVal, kUuidCphLog, 0, kKindVal, 0x10, 0, 0},
        {kHdlCphLogCccd, kUuidCccd, 0, kKindCccd, 0x0A, 0, 0},
    };
    count = sizeof(kTable) / sizeof(kTable[0]);
    return kTable;
  }

  static uint16_t le16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
  }
  static void putLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  }

  static bool parseUuid16(const uint8_t *p, size_t n, uint16_t &outUuid) {
    if (n == 2u) {
      outUuid = le16(p);
      return true;
    }
    if (n == 16u) {
      static const uint8_t kBtBaseTail[12] = {
          0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00
      };
      if (memcmp(p, kBtBaseTail, 12u) == 0 && p[14] == 0x00 && p[15] == 0x00) {
        outUuid = le16(p + 12);
        return true;
      }
    }
    return false;
  }

  void sendPdu(const uint8_t *pdu, size_t len) {
    if (cb_.sendAtt && pdu && len > 0) {
      cb_.sendAtt(cb_.ctx, pdu, len);
    }
  }

  bool sendNotification(uint16_t handle, const uint8_t *data, size_t len) {
    if (!cb_.sendAtt || attMtu_ < 4u) return false;
    const size_t maxVal = static_cast<size_t>(attMtu_ - 3u);
    const size_t sendLen = (len > maxVal) ? maxVal : len;
    uint8_t pdu[kMaxAttMtu];
    pdu[0] = kAttHandleValNotify;
    putLe16(pdu + 1, handle);
    if (sendLen > 0 && data) {
      memcpy(pdu + 3, data, sendLen);
    }
    cb_.sendAtt(cb_.ctx, pdu, 3u + sendLen);
    return true;
  }

  void sendError(uint8_t reqOp, uint16_t handle, uint8_t errCode) {
    uint8_t pdu[5];
    pdu[0] = kAttErrorRsp;
    pdu[1] = reqOp;
    putLe16(pdu + 2, handle);
    pdu[4] = errCode;
    sendPdu(pdu, sizeof(pdu));
  }

  size_t readAttrValue(const Attr &a, uint8_t *out, size_t cap, bool &readable) const {
    readable = true;
    switch (a.kind) {
      case kKindSvc:
        if (cap < 2u) return 0;
        putLe16(out, a.valUuid16);
        return 2u;
      case kKindCharDecl:
        if (cap < 5u) return 0;
        out[0] = a.props;
        putLe16(out + 1, a.valHandle);
        putLe16(out + 3, a.valUuid16);
        return 5u;
      case kKindCccd: {
        if (cap < 2u) return 0;
        uint16_t v = 0;
        if (a.handle == kHdlGattScCccd) v = cccdGattSc_;
        else if (a.handle == kHdlH50NotifyCccd) v = cccdH50_;
        else if (a.handle == kHdlCphTelCccd) v = cccdCphTel_;
        else if (a.handle == kHdlCphLogCccd) v = cccdCphLog_;
        putLe16(out, v);
        return 2u;
      }
      case kKindVal:
      default:
        if (a.handle == kHdlGapNameVal) {
          size_t n = (deviceNameLen_ < cap) ? deviceNameLen_ : cap;
          memcpy(out, deviceName_, n);
          return n;
        }
        if (a.handle == kHdlGapAppVal) {
          if (cap < 2u) return 0;
          out[0] = 0;
          out[1] = 0;
          return 2u;
        }
        if (a.handle == kHdlGattScVal) {
          if (cap < 4u) return 0;
          out[0] = 0x01; out[1] = 0x00; out[2] = 0xFF; out[3] = 0xFF;
          return 4u;
        }
        if (a.handle == kHdlH50NotifyVal) {
          return 0u;
        }
        if (a.handle == kHdlCphTelVal) {
          size_t n = (cphValLen_ < cap) ? cphValLen_ : cap;
          if (n > 0) memcpy(out, cphVal_, n);
          return n;
        }
        readable = false;
        return 0;
    }
  }

  const Attr *findAttr(uint16_t handle) const {
    size_t n = 0;
    const Attr *t = table(n);
    for (size_t i = 0; i < n; ++i) {
      if (t[i].handle == handle) return &t[i];
    }
    return nullptr;
  }

  void handleExchangeMtu(const uint8_t *pdu, size_t len) {
    if (len < 3u) {
      sendError(kAttExchangeMtuReq, 0, kAttErrInvalidPdu);
      return;
    }
    uint16_t clientMtu = le16(pdu + 1);
    if (clientMtu < kDefaultAttMtu) clientMtu = kDefaultAttMtu;
    attMtu_ = (clientMtu < kMaxAttMtu) ? clientMtu : kMaxAttMtu;
    uint8_t rsp[3];
    rsp[0] = kAttExchangeMtuRsp;
    putLe16(rsp + 1, kMaxAttMtu);
    sendPdu(rsp, sizeof(rsp));
  }

  void handleFindInfo(const uint8_t *pdu, size_t len) {
    if (len < 5u) {
      sendError(kAttFindInfoReq, 0, kAttErrInvalidPdu);
      return;
    }
    const uint16_t start = le16(pdu + 1);
    const uint16_t end = le16(pdu + 3);
    if (start == 0 || start > end) {
      sendError(kAttFindInfoReq, start, kAttErrInvalidHandle);
      return;
    }
    uint8_t rsp[kMaxAttMtu];
    rsp[0] = kAttFindInfoRsp;
    rsp[1] = 0x01;  // 16-bit UUIDs
    size_t pos = 2u;
    size_t n = 0;
    const Attr *t = table(n);
    for (size_t i = 0; i < n; ++i) {
      if (t[i].handle < start || t[i].handle > end) continue;
      if (pos + 4u > attMtu_) break;
      putLe16(rsp + pos, t[i].handle);
      putLe16(rsp + pos + 2u, t[i].uuid16);
      pos += 4u;
    }
    if (pos == 2u) {
      sendError(kAttFindInfoReq, start, kAttErrAttrNotFound);
      return;
    }
    sendPdu(rsp, pos);
  }

  void handleFindByTypeValue(const uint8_t *pdu, size_t len) {
    if (len < 7u) {
      sendError(kAttFindByTypeValReq, 0, kAttErrInvalidPdu);
      return;
    }
    const uint16_t start = le16(pdu + 1);
    const uint16_t end = le16(pdu + 3);
    const uint16_t attrType = le16(pdu + 5);
    if (start == 0 || start > end) {
      sendError(kAttFindByTypeValReq, start, kAttErrInvalidHandle);
      return;
    }
    uint16_t wantUuid = 0;
    if (attrType != kUuidPrimarySvc || !parseUuid16(pdu + 7, len - 7u, wantUuid)) {
      sendError(kAttFindByTypeValReq, start, kAttErrAttrNotFound);
      return;
    }
    uint8_t rsp[kMaxAttMtu];
    rsp[0] = kAttFindByTypeValRsp;
    size_t pos = 1u;
    size_t n = 0;
    const Attr *t = table(n);
    for (size_t i = 0; i < n; ++i) {
      if (t[i].handle < start || t[i].handle > end) continue;
      if (t[i].kind != kKindSvc || t[i].valUuid16 != wantUuid) continue;
      if (pos + 4u > attMtu_) break;
      putLe16(rsp + pos, t[i].handle);
      putLe16(rsp + pos + 2u, t[i].groupEnd);
      pos += 4u;
    }
    if (pos == 1u) {
      sendError(kAttFindByTypeValReq, start, kAttErrAttrNotFound);
      return;
    }
    sendPdu(rsp, pos);
  }

  void handleReadByGroupType(const uint8_t *pdu, size_t len) {
    if (len < 7u) {
      sendError(kAttReadByGroupReq, 0, kAttErrInvalidPdu);
      return;
    }
    const uint16_t start = le16(pdu + 1);
    const uint16_t end = le16(pdu + 3);
    if (start == 0 || start > end) {
      sendError(kAttReadByGroupReq, start, kAttErrInvalidHandle);
      return;
    }
    uint16_t uuid = 0;
    if (!parseUuid16(pdu + 5, len - 5u, uuid) || uuid != kUuidPrimarySvc) {
      sendError(kAttReadByGroupReq, start, kAttErrAttrNotFound);
      return;
    }
    uint8_t rsp[kMaxAttMtu];
    rsp[0] = kAttReadByGroupRsp;
    rsp[1] = 6u;  // start(2) + end(2) + uuid16(2)
    size_t pos = 2u;
    size_t n = 0;
    const Attr *t = table(n);
    for (size_t i = 0; i < n; ++i) {
      if (t[i].handle < start || t[i].handle > end) continue;
      if (t[i].kind != kKindSvc) continue;
      if (pos + 6u > attMtu_) break;
      putLe16(rsp + pos, t[i].handle);
      putLe16(rsp + pos + 2u, t[i].groupEnd);
      putLe16(rsp + pos + 4u, t[i].valUuid16);
      pos += 6u;
    }
    if (pos == 2u) {
      sendError(kAttReadByGroupReq, start, kAttErrAttrNotFound);
      return;
    }
    sendPdu(rsp, pos);
  }

  void handleReadByType(const uint8_t *pdu, size_t len) {
    if (len < 7u) {
      sendError(kAttReadByTypeReq, 0, kAttErrInvalidPdu);
      return;
    }
    const uint16_t start = le16(pdu + 1);
    const uint16_t end = le16(pdu + 3);
    if (start == 0 || start > end) {
      sendError(kAttReadByTypeReq, start, kAttErrInvalidHandle);
      return;
    }
    uint16_t uuid = 0;
    if (!parseUuid16(pdu + 5, len - 5u, uuid)) {
      sendError(kAttReadByTypeReq, start, kAttErrAttrNotFound);
      return;
    }
    uint8_t rsp[kMaxAttMtu];
    rsp[0] = kAttReadByTypeRsp;
    rsp[1] = 0u;
    size_t pos = 2u;
    size_t itemLen = 0;
    size_t n = 0;
    const Attr *t = table(n);
    for (size_t i = 0; i < n; ++i) {
      if (t[i].handle < start || t[i].handle > end) continue;
      if (t[i].uuid16 != uuid) continue;

      uint8_t vbuf[64];
      bool readable = true;
      size_t vlen = readAttrValue(t[i], vbuf, sizeof(vbuf), readable);
      if (!readable) {
        if (pos == 2u) {
          sendError(kAttReadByTypeReq, t[i].handle, kAttErrReadNotPermitted);
          return;
        }
        break;
      }
      const size_t maxAllowed = (attMtu_ > 4u) ? static_cast<size_t>(attMtu_ - 4u) : 1u;
      if (vlen > maxAllowed) vlen = maxAllowed;
      const size_t entryLen = 2u + vlen;
      if (itemLen == 0) {
        itemLen = entryLen;
        rsp[1] = static_cast<uint8_t>(itemLen);
      } else if (entryLen != itemLen) {
        break;
      }
      if (pos + entryLen > attMtu_) break;
      putLe16(rsp + pos, t[i].handle);
      if (vlen > 0) memcpy(rsp + pos + 2u, vbuf, vlen);
      pos += entryLen;
    }
    if (pos == 2u) {
      sendError(kAttReadByTypeReq, start, kAttErrAttrNotFound);
      return;
    }
    sendPdu(rsp, pos);
  }

  void handleReadBlob(const uint8_t *pdu, size_t len) {
    if (len < 5u) {
      sendError(kAttReadBlobReq, 0, kAttErrInvalidPdu);
      return;
    }
    handleRead(pdu, len, le16(pdu + 3), true);
  }

  void handleRead(const uint8_t *pdu, size_t len, uint16_t offset, bool isBlob) {
    const uint8_t reqOp = isBlob ? kAttReadBlobReq : kAttReadReq;
    if (len < 3u) {
      sendError(reqOp, 0, kAttErrInvalidPdu);
      return;
    }
    const uint16_t handle = le16(pdu + 1);
    const Attr *a = findAttr(handle);
    if (!a) {
      sendError(reqOp, handle, kAttErrInvalidHandle);
      return;
    }
    uint8_t vbuf[128];
    bool readable = true;
    const size_t vlen = readAttrValue(*a, vbuf, sizeof(vbuf), readable);
    if (!readable) {
      sendError(reqOp, handle, kAttErrReadNotPermitted);
      return;
    }
    if (offset > vlen) {
      sendError(reqOp, handle, kAttErrInvalidOffset);
      return;
    }
    const size_t rem = vlen - offset;
    const size_t maxVal = static_cast<size_t>(attMtu_ - 1u);
    const size_t sendLen = (rem > maxVal) ? maxVal : rem;
    uint8_t rsp[kMaxAttMtu];
    rsp[0] = isBlob ? kAttReadBlobRsp : kAttReadRsp;
    if (sendLen > 0) memcpy(rsp + 1, vbuf + offset, sendLen);
    sendPdu(rsp, 1u + sendLen);
  }

  uint8_t applyWrite(uint16_t handle, const uint8_t *data, size_t len, uint8_t rspOp = 0) {
    auto sendOkRsp = [&]() {
      if (rspOp != 0) {
        uint8_t rsp = rspOp;
        sendPdu(&rsp, 1u);
      }
    };
    if (handle == kHdlH50WriteVal) {
      sendOkRsp();
      if (cb_.onH50Write) cb_.onH50Write(cb_.ctx, data, len);
      return 0;
    }
    if (handle == kHdlCphCtrlVal) {
      sendOkRsp();
      if (cb_.onCphCtrlWrite) cb_.onCphCtrlWrite(cb_.ctx, data, len);
      return 0;
    }
    if (handle == kHdlGattScCccd || handle == kHdlH50NotifyCccd ||
        handle == kHdlCphTelCccd || handle == kHdlCphLogCccd) {
      if (len != 2u) return kAttErrInvalidAttrLen;
      const uint16_t val = le16(data);
      if (handle == kHdlGattScCccd) {
        cccdGattSc_ = val;
        sendOkRsp();
      } else if (handle == kHdlH50NotifyCccd) {
        cccdH50_ = val;
        sendOkRsp();
        if (cb_.onH50SubChange) cb_.onH50SubChange(cb_.ctx, val);
      } else if (handle == kHdlCphTelCccd) {
        cccdCphTel_ = val;
        sendOkRsp();
        if (cb_.onCphSubChange) cb_.onCphSubChange(cb_.ctx, val);
      } else if (handle == kHdlCphLogCccd) {
        cccdCphLog_ = val;
        sendOkRsp();
        if (cb_.onCphLogSubChange) cb_.onCphLogSubChange(cb_.ctx, val);
      }
      return 0;
    }
    return kAttErrWriteNotPermitted;
  }

  void handleWrite(const uint8_t *pdu, size_t len, bool withRsp) {
    const uint8_t reqOp = withRsp ? kAttWriteReq : kAttWriteCmd;
    if (len < 3u) {
      if (withRsp) sendError(reqOp, 0, kAttErrInvalidPdu);
      return;
    }
    const uint16_t handle = le16(pdu + 1);
    const Attr *a = findAttr(handle);
    if (!a) {
      if (withRsp) sendError(reqOp, handle, kAttErrInvalidHandle);
      return;
    }
    const uint8_t err = applyWrite(handle, pdu + 3, len - 3u, withRsp ? kAttWriteRsp : 0u);
    if (withRsp && err != 0) {
      sendError(reqOp, handle, err);
    }
  }

  void handlePrepareWrite(const uint8_t *pdu, size_t len) {
    if (len < 5u) {
      sendError(kAttPrepareWriteReq, 0, kAttErrInvalidPdu);
      return;
    }
    const uint16_t handle = le16(pdu + 1);
    const uint16_t offset = le16(pdu + 3);
    const Attr *a = findAttr(handle);
    if (!a) {
      sendError(kAttPrepareWriteReq, handle, kAttErrInvalidHandle);
      return;
    }
    if (handle != kHdlH50WriteVal && handle != kHdlCphCtrlVal) {
      sendError(kAttPrepareWriteReq, handle, kAttErrWriteNotPermitted);
      return;
    }
    const size_t partLen = len - 5u;
    if (offset > prepLen_ || static_cast<size_t>(offset) + partLen > sizeof(prepBuf_)) {
      sendError(kAttPrepareWriteReq, handle, kAttErrInvalidOffset);
      return;
    }
    if (prepHandle_ != 0 && prepHandle_ != handle) {
      prepLen_ = 0;
    }
    prepHandle_ = handle;
    if (partLen > 0) {
      memcpy(prepBuf_ + offset, pdu + 5, partLen);
    }
    if (static_cast<size_t>(offset) + partLen > prepLen_) {
      prepLen_ = static_cast<size_t>(offset) + partLen;
    }
    uint8_t rsp[kMaxAttMtu];
    const size_t echoLen = (len < sizeof(rsp)) ? len : sizeof(rsp);
    memcpy(rsp, pdu, echoLen);
    rsp[0] = kAttPrepareWriteRsp;
    sendPdu(rsp, echoLen);
  }

  void handleExecuteWrite(const uint8_t *pdu, size_t len) {
    if (len < 2u) {
      sendError(kAttExecuteWriteReq, 0, kAttErrInvalidPdu);
      return;
    }
    const uint8_t flags = pdu[1];
    if (flags == 0x01u && prepHandle_ != 0 && prepLen_ > 0) {
      const uint8_t err = applyWrite(prepHandle_, prepBuf_, prepLen_);
      prepHandle_ = 0;
      prepLen_ = 0;
      if (err != 0) {
        sendError(kAttExecuteWriteReq, 0, err);
        return;
      }
    } else {
      prepHandle_ = 0;
      prepLen_ = 0;
    }
    uint8_t rsp = kAttExecuteWriteRsp;
    sendPdu(&rsp, 1u);
  }

  GattCallbacks cb_{};
  char     deviceName_[32]{};
  size_t   deviceNameLen_ = 0;
  uint16_t attMtu_ = kDefaultAttMtu;
  uint16_t cccdGattSc_ = 0;
  uint16_t cccdH50_ = 0;
  uint16_t cccdCphTel_ = 0;
  uint16_t cccdCphLog_ = 0;
  uint8_t  cphVal_[32]{};
  size_t   cphValLen_ = 0;
  uint16_t prepHandle_ = 0;
  uint8_t  prepBuf_[300]{};
  size_t   prepLen_ = 0;
};

}  // namespace vmhud_ble
