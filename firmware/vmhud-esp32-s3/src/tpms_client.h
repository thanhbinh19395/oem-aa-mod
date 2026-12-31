// SPDX-License-Identifier: AGPL-3.0-or-later
// iCar C33 / I3C / IP24 BLE TPMS Central client for ESP32-S3 (NimBLE-Arduino 2.3.7).
// Runs concurrently alongside the VietMap H50 GATT server (BLE 5.0 dual-role).
#pragma once

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <ctype.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <mutex>
#include <string>

#include "tpms_c33.h"

class TpmsClient {
 public:
  using EmitLineFn = void (*)(const char *line, size_t len);

  void begin(Preferences &store) {
    store_ = &store;
    if (store_->begin("vmhud", true)) {
      String mac = store_->getString("tpms_mac", "");
      uint8_t at = static_cast<uint8_t>(store_->getUChar("tpms_atype", 0));
      String nm  = store_->getString("tpms_name", "");
      store_->end();
      if (isValidMac(mac.c_str())) {
        std::lock_guard<std::mutex> g(mutex_);
        snprintf(savedMac_, sizeof(savedMac_), "%s", mac.c_str());
        savedAddrType_ = (at <= 1u) ? at : 0u;
        sanitizeToken(nm.c_str(), savedName_, sizeof(savedName_));
      }
    }

    scanCb_.owner = this;
    clientCb_.owner = this;
    NimBLEScan *scan = NimBLEDevice::getScan();
    scan->setScanCallbacks(&scanCb_, true);  // software dedup allows ADV_IND -> SCAN_RSP name upgrades
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(60);
    scan->setMaxResults(0);
#if CONFIG_BT_NIMBLE_EXT_ADV
    scan->setPhy(NimBLEScan::SCAN_1M);
#endif
    nextConnectTryMs_ = millis() + 1000u;
    dirtyEmit_ = true;
  }

  bool isConnected() const { return connected_; }
  bool isScanning() const { return scanning_; }

  bool hasAnyAlert(uint8_t minBar10 = 18, uint8_t maxBar10 = 32, uint8_t maxTempC = 70) const {
    for (int i = 0; i < 4; ++i) {
      if (wheels_[i].pressureBar100 < 0 && wheels_[i].alarm == 0) continue;
      if (vmhud::tpmsEvaluateHealth(wheels_[i].pressureBar100, wheels_[i].tempC,
                                    wheels_[i].alarm, minBar10, maxBar10, maxTempC) !=
          vmhud::kTpmsHealthNormal) {
        return true;
      }
    }
    return false;
  }

  void startScan(uint32_t durationMs = 12000u) {
    if (scanning_) return;
    cancelConnecting();
    {
      std::lock_guard<std::mutex> g(mutex_);
      devHead_ = 0;
      devTail_ = 0;
      seenCount_ = 0;
    }
    scanning_ = true;
    scanEndMs_ = millis() + durationMs;
    NimBLEScan *scan = NimBLEDevice::getScan();
    scan->clearResults();
    if (!scan->start(durationMs, false, true)) {
      scanning_ = false;
      scanEndEmitPending_ = true;
    }
    dirtyEmit_ = true;
  }

  void stopScan() {
    if (!scanning_) return;
    NimBLEDevice::getScan()->stop();
    scanning_ = false;
    scanEndEmitPending_ = true;
    dirtyEmit_ = true;
  }

  void pair(const char *mac, uint8_t addrType, const char *name) {
    if (!isValidMac(mac)) return;
    stopScan();
    cancelConnecting();
    char upperMac[18];
    for (size_t i = 0; i < 17u; ++i) {
      upperMac[i] = static_cast<char>(toupper(static_cast<unsigned char>(mac[i])));
    }
    upperMac[17] = '\0';
    {
      std::lock_guard<std::mutex> g(mutex_);
      snprintf(savedMac_, sizeof(savedMac_), "%s", upperMac);
      savedAddrType_ = (addrType <= 1u) ? addrType : 0u;
      sanitizeToken(name, savedName_, sizeof(savedName_));
      if (!savedName_[0]) snprintf(savedName_, sizeof(savedName_), "iCar-TPMS");
    }
    if (store_ && store_->begin("vmhud", false)) {
      store_->putString("tpms_mac", upperMac);
      store_->putUChar("tpms_atype", savedAddrType_);
      store_->putString("tpms_name", savedName_);
      store_->end();
    }
    resetReadings();
    const bool wasConn = connected_ || (client_ && client_->isConnected());
    disconnectNow();
    nextConnectTryMs_ = millis() + (wasConn ? 300u : 0u);
    dirtyEmit_ = true;
  }

  void forget() {
    stopScan();
    cancelConnecting();
    disconnectNow();
    {
      std::lock_guard<std::mutex> g(mutex_);
      savedMac_[0] = '\0';
      savedAddrType_ = 0;
      savedName_[0] = '\0';
    }
    if (store_ && store_->begin("vmhud", false)) {
      store_->remove("tpms_mac");
      store_->remove("tpms_atype");
      store_->remove("tpms_name");
      store_->end();
    }
    resetReadings();
    dirtyEmit_ = true;
  }

  void requestSwap(uint8_t w1, uint8_t w2) {
    uint8_t cmd[6];
    if (vmhud::tpmsBuildTireSwapCmd(w1, w2, cmd) != 6u) return;
    std::lock_guard<std::mutex> g(mutex_);
    pendingSwapW1_ = w1;
    pendingSwapW2_ = w2;
    swapPending_ = true;
  }

  void tick(uint32_t now, EmitLineFn emit) {
    // 1. Drain discovered scan candidates queued from NimBLE task.
    for (;;) {
      ScanEntry e{};
      bool have = false;
      {
        std::lock_guard<std::mutex> g(mutex_);
        if (devHead_ != devTail_) {
          e = devQueue_[devHead_];
          devHead_ = static_cast<uint8_t>((devHead_ + 1u) & 15u);
          have = true;
        }
      }
      if (!have) break;
      char line[128];
      int n = snprintf(line, sizeof(line), "TPMS_DEV %s %u %d %s\n",
                       e.mac, static_cast<unsigned>(e.addrType),
                       static_cast<int>(e.rssi), e.name[0] ? e.name : "TPMS");
      if (n > 0 && static_cast<size_t>(n) < sizeof(line) && emit) {
        emit(line, static_cast<size_t>(n));
      }
    }

    if (scanEndedFlag_) {
      scanEndedFlag_ = false;
      scanning_ = false;
      scanEndEmitPending_ = true;
      dirtyEmit_ = true;
    }
    if (scanning_ && static_cast<int32_t>(now - scanEndMs_) >= 0) {
      stopScan();
    }
    if (scanEndEmitPending_ && emit) {
      scanEndEmitPending_ = false;
      static const char kScanEnd[] = "TPMS_SCAN_END\n";
      emit(kScanEnd, sizeof(kScanEnd) - 1u);
    }

    // 2. Drain connection / disconnection flags from NimBLE task.
    if (disconnectedFlag_) {
      disconnectedFlag_ = false;
      connectReadyFlag_ = false;
      connectFailFlag_ = false;
      connecting_ = false;
      connected_ = false;
      notifyChar_ = nullptr;
      writeChar_ = nullptr;
      framer_.reset();
      nextConnectTryMs_ = now + 1500u;
      dirtyEmit_ = true;
    }
    if (connectFailFlag_) {
      connectFailFlag_ = false;
      connecting_ = false;
      nextConnectTryMs_ = now + 1500u;
    }
    if (connecting_ && static_cast<int32_t>(now - connectStartedMs_) >= 10000) {
      cancelConnecting();
      nextConnectTryMs_ = now + 1500u;
    }
    if (connectReadyFlag_) {
      connectReadyFlag_ = false;
      connecting_ = false;
      char savedCheck = '\0';
      {
        std::lock_guard<std::mutex> g(mutex_);
        savedCheck = savedMac_[0];
      }
      if (savedCheck == '\0') {
        disconnectNow();
      } else {
        finishSubscribe(now);
      }
    }

    // 3. Drain incoming TPMS notify bytes and decode 0xFC frames.
    uint8_t rxLocal[256];
    size_t rxN = 0;
    {
      std::lock_guard<std::mutex> g(mutex_);
      while (rxHead_ != rxTail_ && rxN < sizeof(rxLocal)) {
        rxLocal[rxN++] = rxBuf_[rxHead_];
        rxHead_ = (rxHead_ + 1u) % sizeof(rxBuf_);
      }
    }
    if (rxN > 0) {
      framer_.feed(rxLocal, rxN, [this, now, emit](const vmhud::TpmsEvent &ev) {
        handleEvent(ev, now, emit);
      });
    }

    // 4. Send queued hardware tire-swap command if connected.
    bool doSwap = false;
    uint8_t sw1 = 0, sw2 = 0;
    {
      std::lock_guard<std::mutex> g(mutex_);
      if (swapPending_ && connected_ && writeChar_) {
        sw1 = pendingSwapW1_;
        sw2 = pendingSwapW2_;
        swapPending_ = false;
        doSwap = true;
      }
    }
    if (doSwap) {
      uint8_t cmd[6];
      if (vmhud::tpmsBuildTireSwapCmd(sw1, sw2, cmd) == 6u) {
        const bool withResp = writeChar_->canWrite();
        (void)writeChar_->writeValue(cmd, sizeof(cmd), withResp);
      }
    }

    // 5. Auto-reconnect to saved iCar C33 asynchronously when idle (never while scanning).
    char macCopy[18] = {};
    uint8_t atCopy = 0;
    {
      std::lock_guard<std::mutex> g(mutex_);
      snprintf(macCopy, sizeof(macCopy), "%s", savedMac_);
      atCopy = savedAddrType_;
    }
    if (!connected_ && !connecting_ && !scanning_ && macCopy[0] != '\0' &&
        static_cast<int32_t>(now - nextConnectTryMs_) >= 0) {
      nextConnectTryMs_ = now + 1500u;
      startAsyncConnect(macCopy, atCopy, now);
    }

    // 6. Emit TPMS snapshot line on change or every 2 s keepalive.
    if (emit && (dirtyEmit_ || (now - lastEmitMs_) >= 2000u)) {
      dirtyEmit_ = false;
      lastEmitMs_ = now;
      emitSnapshot(now, emit);
    }
  }

 private:
  struct ScanEntry {
    char    mac[18]  = {};
    uint8_t addrType = 0;
    int8_t  rssi     = -127;
    char    name[32] = {};
  };

  struct SeenScan {
    char mac[18] = {};
    bool hasName = false;
    bool isTpms  = false;
  };

  struct ScanCB : NimBLEScanCallbacks {
    TpmsClient *owner = nullptr;
    void onDiscovered(const NimBLEAdvertisedDevice *dev) override {
      if (!owner || !dev) return;
      owner->onScanResult(dev);
    }
    void onResult(const NimBLEAdvertisedDevice *dev) override {
      if (!owner || !dev) return;
      owner->onScanResult(dev);
    }
    void onScanEnd(const NimBLEScanResults &, int) override {
      if (owner) owner->scanEndedFlag_ = true;
    }
  };

  struct ClientCB : NimBLEClientCallbacks {
    TpmsClient *owner = nullptr;
    void onConnect(NimBLEClient *) override {
      if (owner) owner->connectReadyFlag_ = true;
    }
    void onConnectFail(NimBLEClient *, int) override {
      if (owner) owner->connectFailFlag_ = true;
    }
    void onDisconnect(NimBLEClient *, int) override {
      if (owner) owner->disconnectedFlag_ = true;
    }
  };

  static bool isValidMac(const char *s) {
    if (!s || strlen(s) != 17u) return false;
    for (size_t i = 0; i < 17u; ++i) {
      if (i % 3u == 2u) {
        if (s[i] != ':') return false;
      } else {
        if (!isxdigit(static_cast<unsigned char>(s[i]))) return false;
      }
    }
    return true;
  }

  static void sanitizeToken(const char *in, char *out, size_t cap) {
    if (!out || cap == 0) return;
    size_t o = 0;
    if (in) {
      for (size_t i = 0; in[i] != '\0' && o + 1u < cap; ++i) {
        unsigned char c = static_cast<unsigned char>(in[i]);
        if (c < 0x20u || c == 0x7Fu || c == '|' || c == '\r' || c == '\n') continue;
        out[o++] = static_cast<char>(c);
      }
    }
    while (o > 0 && out[o - 1] == ' ') --o;
    out[o] = '\0';
  }

  static bool isTpmsUuid(const NimBLEUUID &u) {
    std::string s = u.toString();
    for (size_t i = 0; i < s.size(); ++i) s[i] = static_cast<char>(toupper(static_cast<unsigned char>(s[i])));
    return s.find("FFE0") != std::string::npos ||
           s.find("FFE5") != std::string::npos ||
           s == "1111FFE1-0000-1000-8000-00805F9B89F5";
  }

  static bool hasTpmsNameHint(const std::string &name) {
    std::string up = name;
    for (size_t i = 0; i < up.size(); ++i) up[i] = static_cast<char>(toupper(static_cast<unsigned char>(up[i])));
    return up.find("TPMS") != std::string::npos ||
           up.find("ICAR") != std::string::npos ||
           up.find("C33") != std::string::npos ||
           up.find("I3C") != std::string::npos ||
           up.find("IP24") != std::string::npos ||
           up.find("TAIYA") != std::string::npos ||
           up.find("JDY") != std::string::npos ||
           up.find("BT05") != std::string::npos ||
           up.find("MLT") != std::string::npos ||
           up.find("HM-10") != std::string::npos ||
           up.find("CC25") != std::string::npos ||
           up.find("TIRE") != std::string::npos ||
           up.find("BLE") != std::string::npos;
  }

  static bool hasBrandHint(const std::string &name) {
    std::string up = name;
    for (size_t i = 0; i < up.size(); ++i) up[i] = static_cast<char>(toupper(static_cast<unsigned char>(up[i])));
    return up.find("TPMS") != std::string::npos ||
           up.find("ICAR") != std::string::npos ||
           up.find("C33") != std::string::npos;
  }

  void onScanResult(const NimBLEAdvertisedDevice *dev) {
    if (!dev->isConnectable()) return;

    const std::string name = dev->haveName() ? dev->getName() : std::string();
    std::string upName = name;
    for (size_t i = 0; i < upName.size(); ++i) {
      upName[i] = static_cast<char>(toupper(static_cast<unsigned char>(upName[i])));
    }
    if (upName.find("VIETMAP-HUD") != std::string::npos) return;

    bool isTpms = false;
    if (dev->haveServiceUUID()) {
      const uint8_t cnt = dev->getServiceUUIDCount();
      for (uint8_t i = 0; i < cnt; ++i) {
        if (isTpmsUuid(dev->getServiceUUID(i))) {
          isTpms = true;
          break;
        }
      }
    }
    if (!isTpms && !name.empty() && hasTpmsNameHint(name)) {
      isTpms = true;
    }

    const int rssi = dev->getRSSI();
    const bool matchNamedClose = (!name.empty() && rssi >= -85);
    const bool matchUnnamedNear = (name.empty() && rssi >= -68);
    if (!isTpms && !matchNamedClose && !matchUnnamedNear) return;

    std::string macStr = dev->getAddress().toString();
    for (size_t i = 0; i < macStr.size(); ++i) {
      macStr[i] = static_cast<char>(toupper(static_cast<unsigned char>(macStr[i])));
    }

    char label[32] = {};
    if (isTpms) {
      if (name.empty()) {
        snprintf(label, sizeof(label), "iCar-TPMS");
      } else if (!hasBrandHint(name)) {
        char clean[26] = {};
        sanitizeToken(name.c_str(), clean, sizeof(clean));
        snprintf(label, sizeof(label), "TPMS %s", clean);
      } else {
        sanitizeToken(name.c_str(), label, sizeof(label));
      }
    } else if (!name.empty()) {
      sanitizeToken(name.c_str(), label, sizeof(label));
    } else if (macStr.size() >= 17u) {
      snprintf(label, sizeof(label), "BLE-%c%c%c%c",
               macStr[12], macStr[13], macStr[15], macStr[16]);
    } else {
      snprintf(label, sizeof(label), "BLE-DEV");
    }

    ScanEntry e{};
    snprintf(e.mac, sizeof(e.mac), "%s", macStr.c_str());
    e.addrType = dev->getAddressType();
    e.rssi = static_cast<int8_t>((rssi < -127) ? -127 : (rssi > 0 ? 0 : rssi));
    snprintf(e.name, sizeof(e.name), "%s", label);

    const bool hasRealName = !name.empty();
    std::lock_guard<std::mutex> g(mutex_);
    int idx = -1;
    for (uint8_t i = 0; i < seenCount_; ++i) {
      if (strcmp(seenScan_[i].mac, e.mac) == 0) {
        idx = static_cast<int>(i);
        break;
      }
    }
    if (idx >= 0) {
      SeenScan &s = seenScan_[idx];
      const bool upgraded = (hasRealName && !s.hasName) || (isTpms && !s.isTpms);
      if (!upgraded) return;
      s.hasName = s.hasName || hasRealName;
      s.isTpms = s.isTpms || isTpms;
    } else if (seenCount_ < 16u) {
      SeenScan &s = seenScan_[seenCount_++];
      snprintf(s.mac, sizeof(s.mac), "%s", e.mac);
      s.hasName = hasRealName;
      s.isTpms = isTpms;
    } else if (!isTpms) {
      return;
    }

    const uint8_t nextTail = static_cast<uint8_t>((devTail_ + 1u) & 15u);
    if (nextTail != devHead_) {
      devQueue_[devTail_] = e;
      devTail_ = nextTail;
    }
  }

  void pushRxBytes(const uint8_t *data, size_t len) {
    std::lock_guard<std::mutex> g(mutex_);
    for (size_t i = 0; i < len; ++i) {
      const size_t next = (rxTail_ + 1u) % sizeof(rxBuf_);
      if (next == rxHead_) break;
      rxBuf_[rxTail_] = data[i];
      rxTail_ = next;
    }
  }

  void resetReadings() {
    for (int i = 0; i < 4; ++i) {
      wheels_[i] = vmhud::TpmsWheelReading{};
      wheelUpdatedMs_[i] = 0;
    }
  }

  void disconnectNow() {
    if (client_) {
      if (client_->isConnected()) {
        client_->disconnect();
      }
    }
    connecting_ = false;
    connectReadyFlag_ = false;
    connectFailFlag_ = false;
    connected_ = false;
    notifyChar_ = nullptr;
    writeChar_ = nullptr;
    framer_.reset();
  }

  void cancelConnecting() {
    if (connecting_) {
      if (client_) {
        client_->cancelConnect();
      }
      connecting_ = false;
      connectReadyFlag_ = false;
      connectFailFlag_ = false;
    }
  }

  void startAsyncConnect(const char *mac, uint8_t addrType, uint32_t now) {
    if (!client_) {
      client_ = NimBLEDevice::createClient();
      if (!client_) return;
      client_->setClientCallbacks(&clientCb_, false);
#if CONFIG_BT_NIMBLE_EXT_ADV
      client_->setConnectPhy(BLE_GAP_LE_PHY_1M_MASK);
#endif
      client_->setConnectionParams(12, 24, 0, 400, 100, 60);
      client_->setConnectTimeout(8000);
    }
    NimBLEAddress addr(std::string(mac), addrType);
    if (client_->isConnected()) {
      if (client_->getPeerAddress() == addr) {
        if (!notifyChar_) {
          finishSubscribe(now);
        } else {
          connected_ = true;
        }
      } else {
        client_->disconnect();
        nextConnectTryMs_ = now + 300u;
      }
      return;
    }

    connectReadyFlag_ = false;
    connectFailFlag_ = false;
    disconnectedFlag_ = false;

    // Async connect so loop() never blocks; skip MTU exchange (C33 frames are <= 19 B).
    if (client_->connect(addr, true, true, false)) {
      connecting_ = true;
      connectStartedMs_ = now;
    } else {
      connecting_ = false;
      nextConnectTryMs_ = now + 1500u;
    }
  }

  void finishSubscribe(uint32_t now) {
    if (!client_ || !client_->isConnected()) {
      connected_ = false;
      nextConnectTryMs_ = now + 1500u;
      return;
    }

    NimBLERemoteService *svc = client_->getService("FFE0");
    if (!svc) svc = client_->getService("FFE5");
    if (!svc) svc = client_->getService("0000FFE0-0000-1000-8000-00805F9B89F5");
    if (!svc) svc = client_->getService("1111FFE1-0000-1000-8000-00805F9B89F5");
    if (!svc) {
      client_->disconnect();
      connected_ = false;
      nextConnectTryMs_ = now + 1500u;
      return;
    }

    NimBLERemoteCharacteristic *prefNotify = nullptr;
    NimBLERemoteCharacteristic *fallbackNotify = nullptr;
    NimBLERemoteCharacteristic *wChar = nullptr;
    const auto &chars = svc->getCharacteristics(true);
    for (auto *ch : chars) {
      if (!ch) continue;
      std::string us = ch->getUUID().toString();
      for (size_t i = 0; i < us.size(); ++i) us[i] = static_cast<char>(toupper(static_cast<unsigned char>(us[i])));
      if (ch->canWrite() || ch->canWriteNoResponse()) {
        if (!wChar || us.find("FFE1") != std::string::npos || us.find("FFE9") != std::string::npos) {
          wChar = ch;
        }
      }
      if (ch->canNotify() || ch->canIndicate()) {
        if (us.find("FFE1") != std::string::npos || us.find("FFE4") != std::string::npos) {
          prefNotify = ch;
        } else if (!fallbackNotify) {
          fallbackNotify = ch;
        }
      }
    }

    if (!wChar) {
      NimBLERemoteService *wSvc = client_->getService("FFE5");
      if (wSvc) {
        const auto &wChars = wSvc->getCharacteristics(true);
        for (auto *ch : wChars) {
          if (!ch) continue;
          if (ch->canWrite() || ch->canWriteNoResponse()) {
            std::string us = ch->getUUID().toString();
            for (size_t i = 0; i < us.size(); ++i) us[i] = static_cast<char>(toupper(static_cast<unsigned char>(us[i])));
            if (!wChar || us.find("FFE9") != std::string::npos || us.find("FFE1") != std::string::npos) {
              wChar = ch;
            }
          }
        }
      }
    }

    NimBLERemoteCharacteristic *nChar = prefNotify ? prefNotify : fallbackNotify;
    if (!nChar) {
      client_->disconnect();
      connected_ = false;
      nextConnectTryMs_ = now + 1500u;
      return;
    }

    auto cb = [this](NimBLERemoteCharacteristic *, uint8_t *pData, size_t len, bool) {
      if (pData && len > 0) this->pushRxBytes(pData, len);
    };
    const bool useNotify = nChar->canNotify();
    if (!nChar->subscribe(useNotify, cb)) {
      client_->disconnect();
      connected_ = false;
      nextConnectTryMs_ = now + 1500u;
      return;
    }

    // Do NOT send bogus init bytes — per APK 4.05.01, iCar C33 streams passively.
    notifyChar_ = nChar;
    writeChar_ = wChar;
    connected_ = true;
    framer_.reset();
    lastEmitMs_ = now - 2000u;
    dirtyEmit_ = true;
  }

  void handleEvent(const vmhud::TpmsEvent &ev, uint32_t now, EmitLineFn emit) {
    if (ev.kind == vmhud::kTpmsEvtTire) {
      if (ev.reading.wheel >= 1u && ev.reading.wheel <= 4u) {
        const size_t idx = ev.reading.wheel - 1u;
        wheels_[idx] = ev.reading;
        wheelUpdatedMs_[idx] = now ? now : 1u;
        dirtyEmit_ = true;
      }
    } else if (ev.kind == vmhud::kTpmsEvtAckSwap) {
      const size_t i1 = ev.swapW1 - 1u;
      const size_t i2 = ev.swapW2 - 1u;
      if (i1 < 4u && i2 < 4u && i1 != i2) {
        vmhud::TpmsWheelReading tmp = wheels_[i1];
        wheels_[i1] = wheels_[i2];
        wheels_[i2] = tmp;
        wheels_[i1].wheel = ev.swapW1;
        wheels_[i2].wheel = ev.swapW2;
        uint32_t t = wheelUpdatedMs_[i1];
        wheelUpdatedMs_[i1] = wheelUpdatedMs_[i2];
        wheelUpdatedMs_[i2] = t;
        dirtyEmit_ = true;
        if (emit) {
          char ack[32];
          int n = snprintf(ack, sizeof(ack), "TPMS_SWAP_OK %u %u\n",
                           static_cast<unsigned>(ev.swapW1),
                           static_cast<unsigned>(ev.swapW2));
          if (n > 0 && static_cast<size_t>(n) < sizeof(ack)) {
            emit(ack, static_cast<size_t>(n));
          }
        }
      }
    }
  }

  void emitSnapshot(uint32_t now, EmitLineFn emit) {
    char nameCopy[32] = {};
    char macCopy[18] = {};
    {
      std::lock_guard<std::mutex> g(mutex_);
      snprintf(nameCopy, sizeof(nameCopy), "%s", savedName_);
      snprintf(macCopy, sizeof(macCopy), "%s", savedMac_);
    }

    uint32_t age[4] = {0, 0, 0, 0};
    for (int i = 0; i < 4; ++i) {
      if (wheelUpdatedMs_[i] != 0u) {
        uint32_t diffMs = now - wheelUpdatedMs_[i];
        if (diffMs < 0x80000000u) {
          uint32_t s = diffMs / 1000u;
          age[i] = (s > 9999u) ? 9999u : s;
        }
      }
    }

    char line[256];
    int n = snprintf(
        line, sizeof(line),
        "TPMS %u %d %d %u %lu %d %d %u %lu %d %d %u %lu %d %d %u %lu|%s|%s\n",
        connected_ ? 1u : 0u,
        static_cast<int>(wheels_[0].pressureBar100), static_cast<int>(wheels_[0].tempC),
        static_cast<unsigned>(wheels_[0].alarm), static_cast<unsigned long>(age[0]),
        static_cast<int>(wheels_[1].pressureBar100), static_cast<int>(wheels_[1].tempC),
        static_cast<unsigned>(wheels_[1].alarm), static_cast<unsigned long>(age[1]),
        static_cast<int>(wheels_[2].pressureBar100), static_cast<int>(wheels_[2].tempC),
        static_cast<unsigned>(wheels_[2].alarm), static_cast<unsigned long>(age[2]),
        static_cast<int>(wheels_[3].pressureBar100), static_cast<int>(wheels_[3].tempC),
        static_cast<unsigned>(wheels_[3].alarm), static_cast<unsigned long>(age[3]),
        nameCopy, macCopy);
    if (n > 0 && static_cast<size_t>(n) < sizeof(line)) {
      emit(line, static_cast<size_t>(n));
    }
  }

  Preferences                 *store_ = nullptr;
  NimBLEClient                *client_ = nullptr;
  NimBLERemoteCharacteristic  *notifyChar_ = nullptr;
  NimBLERemoteCharacteristic  *writeChar_ = nullptr;
  ScanCB                       scanCb_{};
  ClientCB                     clientCb_{};
  vmhud::TpmsStreamFramer      framer_{};

  mutable std::mutex mutex_;
  char     savedMac_[18]  = {};
  uint8_t  savedAddrType_ = 0;
  char     savedName_[32] = {};
  uint8_t  rxBuf_[512]{};
  size_t   rxHead_ = 0;
  size_t   rxTail_ = 0;
  ScanEntry devQueue_[16]{};
  uint8_t   devHead_ = 0;
  uint8_t   devTail_ = 0;
  SeenScan  seenScan_[16]{};
  uint8_t   seenCount_ = 0;
  bool     swapPending_ = false;
  uint8_t  pendingSwapW1_ = 0;
  uint8_t  pendingSwapW2_ = 0;

  volatile bool connected_ = false;
  bool          connecting_ = false;
  volatile bool connectReadyFlag_ = false;
  volatile bool connectFailFlag_ = false;
  volatile bool scanning_ = false;
  volatile bool scanEndedFlag_ = false;
  bool          scanEndEmitPending_ = false;
  volatile bool disconnectedFlag_ = false;
  bool          dirtyEmit_ = false;
  uint32_t      scanEndMs_ = 0;
  uint32_t      connectStartedMs_ = 0;
  uint32_t      nextConnectTryMs_ = 0;
  uint32_t      lastEmitMs_ = 0;

  vmhud::TpmsWheelReading wheels_[4]{};
  uint32_t                wheelUpdatedMs_[4]{};
};
