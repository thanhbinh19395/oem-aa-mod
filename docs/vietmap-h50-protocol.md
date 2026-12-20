# VietMap Live H50 BLE Protocol Reference

Technical reference for everything **VietMap Live (iOS)** transmits over the **H50 BLE protocol**, derived from static reverse-engineering of the shipped IPA and cross-checked against this repository's parser/bridge implementation and live CMU logs.

---

## 1. Overview & Evidence Scope

| Source | Identity | Evidence Type |
| --- | --- | --- |
| VietMap Live iOS IPA | `3.3.2 (177927343)`, `App.framework/App` (Dart `3.2.0` ARM64 AOT, snapshot hash `f71c76320d35b65f1164dbaa6d95fe09`) | Static disassembly (`buildH50Frame` @ `0x6bb3fc`, all 24 call sites, `H50Protocol` timers, `shouldSend` deduplicator) |
| `vietmap_hud_sdk.framework` | Bundled in same IPA (also referenced in [`vietmap-hud-lane-guidance-findings.md`](vietmap-hud-lane-guidance-findings.md)) | Static inspection (native BLE byte pipe) |
| Repository codec & daemon | [`firmware/vmhud-esp32-s3/lib/vmhud/h50_codec.h`](../firmware/vmhud-esp32-s3/lib/vmhud/h50_codec.h), [`mazda/tools/vmhud_bled/vmhud_engine.h`](../mazda/tools/vmhud_bled/vmhud_engine.h) | Source cross-check |
| Live CMU capture | `cmu-log-20261220-222408.log` (`vmhud_bled.log`, `carplay_bridge.log`) | Live runtime observation (`cmd=0x02`, `cmd=0x04 plen=6`, `cmd=0x06`, `ATT op=0x12/0x52`) |

**Key notes on scope:**
- All addresses in `0x...` refer to file/virtual offsets inside `App.framework/App` (`__TEXT.__text`, base `0x4000`, `_kDartIsolateSnapshotInstructions` at `0xe340`) for VietMap Live iOS `3.3.2`.
- Dart AOT obfuscation strips most local variable and enum member names, so individual enum string labels for `H50StickyAlertType`, `H50UpcomingAlertType`, `H50LaneInfoType`, and `H50ManeuverType` are cross-referenced with `h50_codec.h`.
- Unresolved details from static analysis alone (e.g., exact payloads for unused settings/TPMS commands and the individual bitmask-to-enum pairings at `0x1145054`) are marked explicitly.

---

## 2. BLE GATT Transport

When `SwiftVietmapHudSdkPlugin` connects in H50 mode (`connectDeviceNativeApi`, `isH50Type = true`), the native SDK acts purely as a raw byte pipe (`sendBytesData` / `receiveBytesData`). All framing, encryption, deduplication, and protocol state live in Dart (`H50Protocol`).

| Role | UUID | Direction | Notes |
| --- | --- | --- | --- |
| Primary Service | `0000ffff-0000-1000-8000-00805f9b34fb` | — | Discovered in `didConnect` |
| Write Characteristic | `00009abc-0000-1000-8000-00805f9b34fb` | App → HUD | Written via ATT Write Request (`op=0x12`) with response |
| Notify Characteristic | `00001234-0000-1000-8000-00805f9b34fb` | HUD → App | Subscribed for encrypted replies (and keepalive/info responses) |

If a frame exceeds `MTU - 3`, Dart splits it into MTU-sized chunks (`_splitPacketForMtuByte`); on standard negotiated MTUs (observed ATT write lengths `35` and `51` → `32`- and `48`-byte ciphertexts), each H50 frame arrives in a single BLE write.

---

## 3. Wire Framing & Encryption (`buildH50Frame` @ `0x6bb3fc`)

Every H50 message in both directions is **AES-128-CBC** encrypted with **no PKCS#7 padding** (zero-padded to a 16-byte multiple).

| Parameter | Value |
| --- | --- |
| Cipher | AES-128-CBC (zero padding, no PKCS#7) |
| Key (16 bytes ASCII) | `Walkiz52832iLock` |
| IV (16 bytes ASCII) | `1234567890ABCDEF` |

### Plaintext Frame Layout

| Byte Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0..1` | 2 | `magic` | Fixed header `0xA6 0x6A` |
| `2..5` | 4 | `timestamp` | `uint32 BE` Unix timestamp (seconds) |
| `6..7` | 2 | `length` | `uint16 BE` — **App → HUD:** total padded frame length (multiple of 16). **HUD → App reply:** `9 + payloadLen` so Dart `sublist(9, endIdx)` extracts the exact ASCII payload |
| `8` | 1 | `cmd` | `uint8` command ID (`H50ProtocolCmd`) |
| `9 .. 9+N-1` | `N` | `payload` | Command-specific payload bytes |
| `9+N .. 9+N+1` | 2 | `trailer` | Fixed CRLF `0x0D 0x0A` |
| `9+N+2 .. P-1` | `0..15` | `padding` | `0x00` bytes up to the next 16-byte boundary (`P = ceil((N + 11) / 16) * 16`) |

Minimum plaintext size is 16 bytes (16-byte AES block); typical telemetry frames are 32 bytes (`payloadLen <= 21`) or 48 bytes (`payloadLen <= 37`).

---

## 4. Scheduling & Deduplication

### Periodic Send Loop (`0x6c4cc4`–`0x6c4e5c`)

`Timer.periodic` unconditionally queues all **5** core telemetry tasks on every tick. There is **no hidden version flag or hardware capability gate** suppressing `cmd=0x05` (lane info):

1. `_sendSpeedLimitAndStick` (`cmd=0x02`, `0x6c65e0`)
2. `_sendUpcomingAlert` (`cmd=0x03`, `0x6c5d44`)
3. `_sendDirectionInfo` (`cmd=0x06`, `0x6c5864`)
4. `_sendRemainInfo` (`cmd=0x04`, `0x6c5460`)
5. `_sendLaneInfo` (`cmd=0x05`, `0x6c50b4`)

### Payload Deduplication (`shouldSend` @ `0x6bb188`)

Before transmitting over BLE (`0x6c46bc`), each sender passes `(this, key, frame)` to `shouldSend(key, frame)`:
- It copies the built frame, **zeroes bytes `[0..6]`** (header magic, timestamp, and length high byte), and compares the remaining bytes against the last frame stored under `key` (e.g., `'laneInfo'`, `'remainInfo'`, `'directionInfo'`, `'upcomingAlert'`, `'speedLimitAndStick'`, `'gpsSpeed'`).
- **Identical frames are suppressed.** Only changes in payload content (or length low byte / command byte) trigger a BLE write.
- **Practical consequence for lane guidance (`cmd=0x05`):** On initial connection when no lane bar is active, VietMap Live sends a single `cmd=0x05` frame with `active=0` (`[0, 9, 0..0]`). It then sends **zero** `cmd=0x05` frames for the rest of the trip until `_laneInfoList` becomes non-empty at a road segment with lane guidance data.

---

## 5. Complete Command Inventory (All 24 `buildH50Frame` Call Sites)

Every call to `buildH50Frame` (`0x6bb3fc`) found in `App.framework/App`:

| Cmd | Name / Key | Call Site(s) | Category | Payload / Notes |
| --- | --- | --- | --- | --- |
| `0x02` | `speedLimitAndStick` | `0x6c65e0` | Navigation / Telemetry | Current speed limit, 2 sticky alerts, road name UTF-8 |
| `0x03` | `upcomingAlert` | `0x6c5d44` | Navigation / Telemetry | Up to 2 upcoming alert slots (signs / upcoming speed limit) |
| `0x04` | `remainInfo` | `0x6c5460` | Navigation / Telemetry | 6-byte remaining distance, ETA (h/m), route progress % |
| `0x05` | `laneInfo` | `0x6c50b4` | Navigation / Telemetry | 11-byte centered 9-slot lane array (`H50LaneInfoType`) |
| `0x06` | `directionInfo` | `0x6c5864` | Navigation / Telemetry | Next turn maneuver, distance, road name UTF-8 |
| `0x07` | `sendImage` | `0x6bc0a8`, `0x144ab54` | Display / Image | RGB image chunk transfer (used for HUD display image mode) |
| `0x08` | `leftType` | `0x6c4694` | Display / Control | Left-section display mode / cancel image (`can not request send data in mode ...`) |
| `0x0A` | `setLightAdjust` | `0x1148268`, `0x114fcb8` | Settings | Auto-brightness mode flag + brightness level |
| `0x0D` | `set cmd` | `0x114fe34` | Settings | Hardware setting write (`set cmd `) |
| `0x0F` | *(settings)* | `0x114f170` | Settings | Unresolved exact setting name |
| `0x20` | *(TPMS/OBD)* | `0x1146eac` | Accessory | Unresolved exact payload |
| `0x21` | *(TPMS/OBD)* | `0x1146e10` | Accessory | Unresolved exact payload |
| `0x22` | *(TPMS/OBD)* | `0x11389e4` | Accessory | Unresolved exact payload |
| `0x23` | `changeTirePressurePosition` | `0x1150c70` | Accessory (TPMS) | Swap/change TPMS tire sensor positions |
| `0x24` | `queryOBDVersion` | `0x6bb0c0` | Handshake | Empty query; expects ASCII reply on `1234` |
| `0x25` | *(TPMS/OBD)* | `0x114ec30` | Accessory | Unresolved exact payload |
| `0x50` | `updateGPSSpeed` (`gpsSpeed`) | `0x114526c` | Navigation / Telemetry | 1-byte GPS speed in km/h |
| `0xA1` | `set cmd` | `0x114fda0` | Settings | Hardware setting write (`set cmd `) |
| `0xFB` | `querySeri` | `0x6bbab0` | Handshake | Empty query; expects ASCII serial reply on `1234` |
| `0xFC` | `queryVersion` | `0x6bb9a8` | Handshake | Empty query; expects ASCII version reply on `1234` |
| *dyn* | `get setting` | `0x114f678` | Settings | Dynamic command byte passed in for reading H50 settings |
| *dyn* | `set cmd` | `0x114ff04` | Settings | Dynamic command byte passed in for writing H50 settings |

*(22 rows above cover all 24 call sites because `0x07` and `0x0A` each have 2 call sites.)*

---

## 6. Handshake & Device Info Queries

VietMap Live sends empty-payload queries on `9ABC` and expects encrypted ASCII replies on `1234` (with `wireLen = 9 + payloadLen`):

| Cmd | Name | Direction | Expected Reply Example (in `vmhud_engine.h`) |
| --- | --- | --- | --- |
| `0xFB` | `querySeri` | App → HUD | `VMS3SM000001` |
| `0xFC` | `queryVersion` | App → HUD | `V1.0.2,H50,1.0.0,2.2.2` |
| `0x24` | `queryOBDVersion` | App → HUD | `OBD1.0,1.0` |

Note: `0x01` (`kH50CmdSyncTime`) exists in `h50_codec.h` as a reserved enum entry, but no `buildH50Frame` call site in `3.3.2` sends `0x01`.

---

## 7. Core Navigation & Telemetry Payload Layouts

### 7.1 `0x02` — `speedLimitAndStick` (`0x6c65e0`)

| Payload Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 | `currentSpeedLimit` | Posted speed limit in km/h (`0` = none; valid range `5..200`) |
| `1` | 1 | `stickyAlert1` | `H50StickyAlertType` (`0..5`) |
| `2` | 1 | `stickyAlert2` | `H50StickyAlertType` (`0..5`) |
| `3` | 1 | `reserved` | Flags/reserved (ignored by `h50ParseSpeedLimitAndStick`) |
| `4` | 1 | `roadNameLen` | Optional; length of UTF-8 road name |
| `5..` | `roadNameLen` | `roadName` | Optional UTF-8 current road name |

**`H50StickyAlertType` (`h50_codec.h`):**

| Value | Enum | Meaning |
| --- | --- | --- |
| `0` | `kH50StickyNone` | None |
| `1` | `kH50StickyNoPassingIn` | No passing zone |
| `2` | `kH50StickyNoParkNoStop` | No parking / no stopping |
| `3` | `kH50StickyNoParking` | No parking |
| `4` | `kH50StickyNoParkingOdd` | No parking (odd days) |
| `5` | `kH50StickyNoParkingEven` | No parking (even days) |

---

### 7.2 `0x03` — `upcomingAlert` (`0x6c5d44`)

Contains 1 or 2 consecutive **5-byte slots** (slot 1 at offset `0..4`, optional slot 2 at offset `5..9`).

| Slot Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 | `type` | `H50UpcomingAlertType` |
| `1..3` | 3 | `distanceM` | `uint24 BE` distance ahead in meters |
| `4` | 1 | `speedLimit` | Posted speed value when `type == 0xF0` (otherwise `0`) |

**`H50UpcomingAlertType` (`h50_codec.h`):**

| Value | Enum | Meaning |
| --- | --- | --- |
| `0x00` | `kH50AlertNone` | None |
| `0x01` | `kH50AlertTollFee` | Toll station |
| `0x02` | `kH50AlertTunnel` | Tunnel |
| `0x03` | `kH50AlertTollFeeEtc` | ETC toll station |
| `0x04` | `kH50AlertRailway` | Railway crossing |
| `0x05` | `kH50AlertResidentialIn` | Enter residential area |
| `0x06` | `kH50AlertResidentialOut` | Exit residential area |
| `0x07` | `kH50AlertNationalRestArea` | Rest area |
| `0x08` | `kH50AlertPenaltyCamera` | Penalty / violation camera |
| `0x09` | `kH50AlertTrafficCamera` | Traffic camera |
| `0x0A` | `kH50AlertSpeedLimitCamera` | Speed limit camera |
| `0x0B` | `kH50AlertNoPassingIn` | Enter no-passing zone |
| `0x0C` | `kH50AlertNoPassingOut` | Exit no-passing zone |
| `0x0D` | `kH50AlertSpeedLimitCheckpoint` | Speed limit checkpoint |
| `0x0E` | `kH50AlertStopLane` | Stop lane / weigh station |
| `0xF0` | `kH50AlertSpeedLimit` | Upcoming speed limit (`slot[4]` = km/h) |

---

### 7.3 `0x04` — `remainInfo` (`0x6c5460`)

Observed live in `vmhud_bled.log` as `H50 FRAME cmd=0x04 plen=6`.

| Payload Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0..2` | 3 | `remainDistanceM` | `uint24 BE` remaining trip distance in meters |
| `3` | 1 | `hours` | ETA hours remaining |
| `4` | 1 | `minutes` | ETA minutes remaining |
| `5` | 1 | `percent` | Route completion percentage |

Currently **not parsed** by `vmhud_bled` (logged as raw `H50 FRAME cmd=0x04 plen=6`).

---

### 7.4 `0x05` — `laneInfo` (`0x6c4ef4`–`0x6c5124`)

Fixed **11-byte payload** (always encrypted into a 32-byte AES block frame):

| Payload Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 | `active` | `1` if `_laneInfoList` is non-empty, `0` otherwise |
| `1` | 1 | `slotCount` | Always `9` (`List.filled(9, 0)`) |
| `2..10` | 9 | `slot[0..8]` | `H50LaneInfoType` (`0..14`), centered in the 9-slot array |

**Centering algorithm verified in `0x6c4f90`–`0x6c504c`:**

```dart
final slots = List.filled(9, 0);
final startIdx = ((9 - lanes.length) / 2.0).floor();
for (int i = 0; i < lanes.length; i++) {
  slots[startIdx + i] = lanes[i]; // H50LaneInfoType value (1..14)
}
final payload = [lanes.isNotEmpty ? 1 : 0, 9, ...slots];
```

- When `lanes` is empty, `payload` is `[0, 9, 0, 0, 0, 0, 0, 0, 0, 0, 0]`.
- Because `shouldSend('laneInfo', frame)` suppresses duplicates, this frame is sent **once** when no lane bar is active and stays silent until `_laneInfoList` changes.
- Clearing is triggered via `0x1144fbc` (called from `0x1137e30`).

**`H50LaneInfoType` (`h50_codec.h`):**

| Value | Enum | Arrows |
| --- | --- | --- |
| `0` | `kH50LaneNone` | Empty / padding |
| `1` | `kH50LaneLeft` | Left |
| `2` | `kH50LaneLeftRight` | Left + Right |
| `3` | `kH50LaneLeftUleft` | Left + U-turn left |
| `4` | `kH50LaneRight` | Right |
| `5` | `kH50LaneStraight` | Straight |
| `6` | `kH50LaneStraightLeft` | Straight + Left |
| `7` | `kH50LaneStraightLeftRight` | Straight + Left + Right |
| `8` | `kH50LaneStraightLeftRightUleft` | Straight + Left + Right + U-turn left |
| `9` | `kH50LaneStraightLeftUleft` | Straight + Left + U-turn left |
| `10` | `kH50LaneStraightRight` | Straight + Right |
| `11` | `kH50LaneStraightRightUleft` | Straight + Right + U-turn left |
| `12` | `kH50LaneStraightUleft` | Straight + U-turn left |
| `13` | `kH50LaneStraightUright` | Straight + U-turn right |
| `14` | `kH50LaneUleft` | U-turn left |

**Observed arrow bitmask lookup keys (`0x1145054`–`0x11451e4`):**  
The Dart helper at `0x1144ffc` → `0x1145054` converts a navigation lane arrow bitmask into an `H50LaneInfoType` enum value (reading its integer `.value` field at offset `+0x17`). The 14 Smi-decoded integer keys in the lookup map are:

`1`, `4`, `5`, `16`, `17`, `21`, `64`, `65`, `68`, `69`, `80`, `81`, `85`, `257`

*(The exact 1-to-1 pairing of each bitmask key to a specific `H50LaneInfoType` value is stored in ObjectPool references and has not yet been dumped to named enum strings.)*

---

### 7.5 `0x06` — `directionInfo` (`0x6c5864`)

| Payload Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 | `maneuver` | `H50ManeuverType` (`0..41`) |
| `1..3` | 3 | `distanceM` | `uint24 BE` distance to next maneuver in meters |
| `4` | 1 | `reserved` | Reserved (ignored by `h50ParseDirectionInfo`) |
| `5` | 1 | `roadNameLen` | Optional; UTF-8 road name length |
| `6..` | `roadNameLen` | `roadName` | Optional UTF-8 target road name |

**`H50ManeuverType` → Mazda HUD Icon mapping (`h50_codec.h`):**

| Value | Enum | Mazda Icon ID | Mazda Constant |
| --- | --- | --- | --- |
| `0` | `kH50ManeuverNone` | `0` | `kMazdaIconNone` |
| `1` | `kH50ManeuverArrive` | `8` | `HUD_DESTINATION` |
| `2` | `kH50ManeuverDepartLeft` | `2` | `HUD_LEFT` |
| `3` | `kH50ManeuverDepartRight` | `3` | `HUD_RIGHT` |
| `4` | `kH50ManeuverDepartStraight` | `1` | `HUD_STRAIGHT` |
| `5` | `kH50ManeuverEndOfRoadLeft` | `2` | `HUD_LEFT` |
| `6` | `kH50ManeuverEndOfRoadRight` | `3` | `HUD_RIGHT` |
| `8` | `kH50ManeuverForkLeft` | `15` | `HUD_FORK_LEFT` |
| `9` | `kH50ManeuverForkRight` | `14` | `HUD_FORK_RIGHT` |
| `10` | `kH50ManeuverForkSlightLeft` | `4` | `HUD_SLIGHT_LEFT` |
| `11` | `kH50ManeuverForkSlightRight` | `5` | `HUD_SLIGHT_RIGHT` |
| `12` | `kH50ManeuverForkStraight` | `1` | `HUD_STRAIGHT` |
| `13` | `kH50ManeuverMergeLeft` | `16` | `HUD_MERGE_LEFT` |
| `14` | `kH50ManeuverMergeRight` | `17` | `HUD_MERGE_RIGHT` |
| `15` | `kH50ManeuverMergeSlightLeft` | `16` | `HUD_MERGE_LEFT` |
| `16` | `kH50ManeuverMergeSlightRight` | `17` | `HUD_MERGE_RIGHT` |
| `17` | `kH50ManeuverMergeStraight` | `1` | `HUD_STRAIGHT` |
| `23` | `kH50ManeuverRoundaboutLeft` | `46` | Roundabout left (9h) |
| `24` | `kH50ManeuverRoundaboutRight` | `40` | Roundabout right (3h) |
| `25` | `kH50ManeuverRoundaboutSharpLeft` | `48` | Roundabout sharp left |
| `26` | `kH50ManeuverRoundaboutSharpRight` | `39` | Roundabout sharp right |
| `27` | `kH50ManeuverRoundaboutSlightLeft` | `45` | Roundabout slight left |
| `28` | `kH50ManeuverRoundaboutSlightRight` | `42` | Roundabout slight right |
| `29` | `kH50ManeuverRoundaboutStraight` | `43` | Roundabout straight (12h) |
| `30` | `kH50ManeuverRoundaboutUturn` | `37` | Roundabout U-turn (6h) |
| `31` | `kH50ManeuverTurnLeft` | `2` | `HUD_LEFT` |
| `32` | `kH50ManeuverTurnRight` | `3` | `HUD_RIGHT` |
| `33` | `kH50ManeuverTurnSharpLeft` | `11` | `HUD_SHARP_LEFT` |
| `34` | `kH50ManeuverTurnSharpRight` | `9` | `HUD_SHARP_RIGHT` |
| `35` | `kH50ManeuverTurnSlightLeft` | `4` | `HUD_SLIGHT_LEFT` |
| `36` | `kH50ManeuverTurnSlightRight` | `5` | `HUD_SLIGHT_RIGHT` |
| `37` | `kH50ManeuverTurnStraight` | `1` | `HUD_STRAIGHT` |
| `39` | `kH50ManeuverUturn` | `13` | `HUD_U_TURN_LEFT` |
| `40` | `kH50ManeuverRoadIconLeft` | `2` | `HUD_LEFT` |
| `41` | `kH50ManeuverRoadIconRight` | `3` | `HUD_RIGHT` |

---

### 7.6 `0x50` — `updateGPSSpeed` (`0x114526c`)

| Payload Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 | `gpsSpeedKmh` | Current GPS speed in km/h |

Deduplicated under key `'gpsSpeed'`.

---

## 8. Display, Settings, & Accessory Commands (Not Required for Mazda HUD)

Documented for completeness; none are required for basic Mazda Active Driving Display navigation/signs/lanes:

- **`0x07` (`sendImage`, `0x6bc0a8`, `0x144ab54`):** Transfers RGB bitmap chunks for external H50 display screens (not used by Mazda cluster HUD).
- **`0x08` (`leftType`, `0x6c4694`):** Updates left-section display mode / cancels image transfer.
- **`0x0A` (`setLightAdjust`, `0x1148268`, `0x114fcb8`):** Configures auto-brightness mode and brightness value.
- **`0x0D` (`0x114fe34`), `0x0F` (`0x114f170`), `0xA1` (`0x114fda0`), dynamic `get setting` (`0x114f678`), dynamic `set cmd` (`0x114ff04`):** H50 hardware settings sync.
- **`0x20` (`0x1146eac`), `0x21` (`0x1146e10`), `0x22` (`0x11389e4`), `0x23` (`changeTirePressurePosition`, `0x1150c70`), `0x25` (`0x114ec30`):** TPMS / OBD accessory commands.

---

## 9. Current `vmhud_bled` / `blmjcicarplay` Support Matrix

| Cmd | Name | Parsed in `vmhud_engine.h` | Forwarded to Mazda HUD (`blmjcicarplay`) | Forwarded to CarPlay Helper (`0xA8`) | Notes |
| --- | --- | --- | --- | --- | --- |
| `0xFB` | `querySeri` | Yes | — | — | Replies `"VMS3SM000001"` on `1234` |
| `0xFC` | `queryVersion` | Yes | — | — | Replies `"V1.0.2,H50,1.0.0,2.2.2"` on `1234` |
| `0x24` | `queryOBDVersion` | Yes | — | — | Replies `"OBD1.0,1.0"` on `1234` |
| `0x02` | `speedLimitAndStick` | Yes | Speed limit (`SetHUDDisplayMsgReq`) | `postedSpeedLimit`, `stickySign1`, `stickySign2` | Road name not currently forwarded (turn road from `0x06` is used) |
| `0x03` | `upcomingAlert` | Yes | Upcoming speed limit alert (`10 s` hold) | `upcomingSpeedLimit/DistM`, `activeSignCode/DistM`, `upcomingSign2Code/DistM` | Supports up to 2 sign slots per frame |
| `0x04` | `remainInfo` | No | No | No | Logged as raw `H50 FRAME cmd=0x04 plen=6` |
| `0x05` | `laneInfo` | Yes | Yes (`VBS_NAVI_SetRecommLaneReq`, 8-lane array) | `laneCount`, `lanes[0..7]` | Trims centered 9-slot padding; recomputed against active `0x06` maneuver icon |
| `0x06` | `directionInfo` | Yes | Yes (icon, distance, UTF-8 road name) | `navActive` | Also triggers `h50RecomputeOemLanes()` when lane info is active |
| `0x50` | `updateGPSSpeed` | Yes | No | No (`currentSpeed` left `0` for `vmActive`) | Stored in `currentSpeed_` |
| `0x07`, `0x08`, `0x0A`, `0x0D`, `0x0F`, `0x20`–`0x23`, `0x25`, `0xA1` | Image / settings / TPMS | No | No | No | Logged as raw `H50 FRAME` when received |
