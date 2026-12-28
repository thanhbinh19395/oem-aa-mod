# Mazda Connect CMU150 CAN Vehicle Speed & Overspeed Pipeline

This document describes how `blmjcicarplay` reads live vehicle speed from the Mazda Connect CMU150 (FW `74.00.324A`) CAN bus over the OEM D-Bus service bus, evaluates overspeed alerts on the CMU, and delivers low-latency alerts to both the Mazda windshield HUD and `carplay-helper-ios` Live Activity.

---

## 1. End-to-End Architecture

```text
Mazda CAN Bus
  -> com.jci.vbs.bcm (CarSpeedResp, uint32, 10 Hz)
     [fallback: com.jci.vbs.vdt (Veh_V_ActlEng, uint16)]
  -> blmjcicarplay / hud_send.cpp (hud_bcm_speed_cb / hud_vdt_speed_cb)
     -> wake_sender() pipe (< 1 ms)
     -> sender_main() overspeed evaluation (hysteresis + tolerance)
        ├── Mazda HUD: SetHUDDisplayMsgReq + SetHUD_Display_Msg2 ("QUÁ TỐC", sync_bit bump)
        └── @vmhud_can (1-byte AF_UNIX SOCK_DGRAM: 'O' / 'o' / 'C', transitions only)
            -> vmhud_bled (pollOnce wakeup -> engine.onCanOverspeed)
            -> BLE GATT Notify FFF9 (0xA8 frame, immediate flushTxQueue)
            -> carplay-helper-ios Live Activity (Split-Alert red backdrop, bypasses debounce)
```

- **HUD latency**: event-driven via wake pipe; `over_changed` forces immediate `SetHUDDisplayMsgReq` + `SetHUD_Display_Msg2` with bumped `sync_bit`.
- **Live Activity latency**: event-driven via `@vmhud_can` + immediate `flushTxQueue()`; `isOverspeeding` transitions bypass `LiveActivityManager` debounce.
- **Lifecycle**: `hud_send_start()` runs inside `blmjcicarplay` only while a CarPlay session is active, so CAN speed subscriptions are active only during CarPlay sessions.

---

## 2. Primary Signal: `com.jci.vbs.bcm` / `CarSpeedResp`

Verified live on-car (FW `74.00.324A`) via `dbus-monitor` and disassembly of `/jci/lib/libjcivbsbcmclient.so`.

| Property | Value |
| --- | --- |
| D-Bus socket | `unix:path=/tmp/dbus_service_socket` |
| Service / Object | `com.jci.vbs.bcm` / `/com/jci/vbs/bcm` |
| Signal | `CarSpeedResp` |
| Wire type | `uint32` (`u`) |
| OEM library | `/jci/lib/libjcivbsbcmclient.so` |
| Subscribe symbol | `VBS_BCM_CarSpeedResp_enable(void *conn, int enable, VbsBcmUint32Cb cb, void *user)` |
| Internal dispatcher | `signal_vbs_bcm_uint32` (`JCIDBUS_elem_get_ui32`) |
| Broadcast rate | **10 Hz continuous** |
| Encoding | `0.01 km/h` per LSB with **`+10000` offset** (`10000` = `0 km/h`, `16000` = `60 km/h`, `17500` = `75 km/h`) |
| Valid range | `10000 .. 40000` (`0 .. 300 km/h`) |

### Callback Signature & Decoding

```cpp
typedef void (*VbsBcmUint32Cb)(void *conn, uint32_t value, void *user);

int VBS_BCM_CarSpeedResp_enable(void *conn, int enable,
                                VbsBcmUint32Cb cb, void *user);
```

Decoding in `hud_bcm_speed_cb()`:

```cpp
if (raw < 10000u || raw > 40000u) return;

uint16_t kmh = static_cast<uint16_t>((raw - 10000u + 50u) / 100u);
if (kmh > 300u) kmh = 300u;
```

- Values outside `10000..40000` are rejected.
- `g_can_speed_ms` is updated with `mono_ms()` and `g_can_speed_kmh` stores the rounded integer km/h value.
- `wake_sender()` is called immediately whenever `kmh != prev` while a valid posted speed limit is active (`g_splim_active == true`).

> [!NOTE]
> The thunk resolves `VBS_BCM_CarSpeedResp_enable` lazily via `dlopen("libjcivbsbcmclient.so", RTLD_NOW | RTLD_GLOBAL)` and returns `-1` gracefully if unavailable. `libjcivbsbcmclient.so` is already mapped by the stock Mazda CarPlay binary.

---

## 3. Fallback Signal: `com.jci.vbs.vdt` / `Veh_V_ActlEng`

Kept subscribed alongside `CarSpeedResp` as a harmless fallback for Mazda trims/firmware that broadcast VDT engine speed instead of BCM speed.

| Property | Value |
| --- | --- |
| D-Bus socket | `unix:path=/tmp/dbus_service_socket` |
| Service / Object | `com.jci.vbs.vdt` / `/com/jci/vbs/vdt` |
| Signal | `Veh_V_ActlEng` |
| Wire type | `uint16` (`q`) |
| OEM library | `/jci/lib/libjcivbsvdtclient.so` |
| Subscribe symbol | `VBS_VDT_Veh_V_ActlEng_enable(void *conn, int enable, VbsVdtUint16Cb cb, void *user)` |
| Internal dispatcher | `signal_vbs_vdt_uint16` |
| Encoding | `0.01 km/h` per LSB; `0xFFFF` indicates invalid/unavailable |

### Field Finding

During live on-car diagnostics (`dbus-monitor --address unix:path=/tmp/dbus_service_socket`), `com.jci.vbs.vdt.Veh_V_ActlEng` emitted **0 signals**, whereas `com.jci.vbs.bcm.CarSpeedResp` broadcast continuously at **10 Hz** (`uint32 10000` while parked). This is why subscribing only to `Veh_V_ActlEng` caused real-world overspeed detection to stay inactive even though synthetic `Veh_V_ActlEng` injections worked.

---

## 4. Overspeed Evaluation, Hysteresis & Tolerance

In `sender_main()` (`mazda/patches/blmjcicarplay/hud/hud_send.cpp`):

- **Freshness window**: `can_fresh = (can_ms > 0) && ((now_ms - can_ms) <= 3000LL)`. If CAN speed goes stale (`> 3000 ms`), detection falls back seamlessly to GPS overspeed (`cached_over`).
- **Hysteresis logic** (prevents alert flicker around the limit boundary):

  ```cpp
  can_over = can_over
      ? (can_kmh > splim)
      : (can_kmh > static_cast<uint16_t>(splim + cached_over_tol));
  ```

  - **Enter overspeed**: `can_kmh > splim + over_tol` (e.g., with `splim = 60` and `over_tol = 1`, triggers at `>= 62 km/h`).
  - **Exit overspeed**: `can_kmh <= splim` (clears at `<= 60 km/h`).
  - When `over_tol = 0` (default), enter is `> splim` and exit is `<= splim`.

- **Tolerance configuration**:
  - Range: `0 .. 20 km/h` (default `0`).
  - Sent from `carplay-helper-ios` over BLE GATT control characteristic `FFFA` with `op = 0x06`, payload `[0x06, clamped_tol]`.
  - Persisted on CMU at `/data_persist/vmhud-ble/over_tol` and restored on `vmhud_bled` startup.
  - Forwarded from `vmhud_bled` to `blmjcicarplay` via `VmhudIpcPacket.over_tol` (inside the 228-byte `@vmhud_hud` datagram).

---

## 5. CMU-to-BLE Forwarding (`@vmhud_can`)

`hud_send.cpp` notifies `vmhud_bled` over a non-blocking abstract Unix datagram socket `\0vmhud_can` **only on state transitions**:

| Byte | Meaning | Action in `vmhud_bled` (`engine.onCanOverspeed`) |
| --- | --- | --- |
| `'O'` | CAN overspeed active | `canOverActive_ = true`, `canOverspeed_ = true`; emits `0xA8` notify on change |
| `'o'` | CAN speed within limit | `canOverActive_ = true`, `canOverspeed_ = false`; emits `0xA8` notify on change |
| `'C'` | CAN inactive / stale / cleared | `canOverActive_ = false`; falls back to GPS overspeed state |

`vmhud_bled` polls the `@vmhud_can` fd directly inside `HciLeTransport::pollOnce(...)`, drains pending bytes into `engine.onCanOverspeed(...)`, and calls `queueAttPdu()` which flushes the TX queue immediately to `FFF9`.

---

## 6. Live Verification & On-Car Debugging

### Inspect D-Bus Service Interfaces

```sh
dbus-send --address=unix:path=/tmp/dbus_service_socket --print-reply \
  --dest=com.jci.vbs.bcm /com/jci/vbs/bcm \
  org.freedesktop.DBus.Introspectable.Introspect | grep -C 2 CarSpeedResp
```

### Monitor Live Speed Signals (10 Hz)

```sh
dbus-monitor --address unix:path=/tmp/dbus_service_socket \
  "interface=com.jci.vbs.bcm,member=CarSpeedResp"
```

### Check Persisted Tolerance & Library Mapping

```sh
cat /data_persist/vmhud-ble/over_tol
PID=$(pidof L_jciCARPLAY)
grep -E "bcm|vdt" /proc/$PID/maps
```

### RAM-Only Overspeed Test (While CarPlay Is Connected)

Write a temporary low speed limit to `/tmp/splim` (ephemeral tmpfs — cleared automatically on reboot/power-off). Keep VietMap Live closed during the test so binary IPC does not override `/tmp/splim`:

```sh
TS=$(cut -d. -f1 /proc/uptime)
echo "5 $TS" > /tmp/splim.t && mv /tmp/splim.t /tmp/splim
```

To test without moving the car, inject a synthetic `CarSpeedResp` frame (`17500` = `75 km/h`):

```sh
dbus-send --address=unix:path=/tmp/dbus_service_socket --type=signal \
  /com/jci/vbs/bcm com.jci.vbs.bcm.CarSpeedResp uint32:17500
```

> [!TIP]
> While parked, the real BCM also broadcasts `10000` (`0 km/h`) at 10 Hz, so a synthetic `17500` injection may alternate with `0 km/h` unless sent rapidly or tested by rolling the car past `5 + over_tol`.

---

## 7. Source File Reference

| File | Role |
| --- | --- |
| `mazda/patches/blmjcicarplay/oem/libjcivbsbcmclient.h` / `.cpp` | Lazy `dlopen` thunk for `VBS_BCM_CarSpeedResp_enable` (primary 10 Hz CAN speed) |
| `mazda/patches/blmjcicarplay/oem/libjcivbsvdtclient.h` / `.cpp` | Lazy `dlopen` thunk for `VBS_VDT_Veh_V_ActlEng_enable` (fallback) |
| `mazda/patches/blmjcicarplay/hud/hud_send.cpp` | Speed callbacks, freshness & hysteresis check, HUD `"QUÁ TỐC"`, `@vmhud_can` emitter |
| `mazda/patches/common/vmhud_ipc.h` | `VmhudIpcPacket` contract carrying `over_tol` (`0..20 km/h`) |
| `mazda/tools/vmhud_bled/vmhud_engine.h` | `FFFA op=0x06` handler, `onCanOverspeed()`, `0xA8` telemetry build |
| `mazda/tools/vmhud_bled/vmhud_bled.cpp` | `\0vmhud_can` listener, `/data_persist/vmhud-ble/over_tol` persistence |
