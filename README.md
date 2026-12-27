# MQB Telemetry Reader

Reads engine and gearbox data from a VW/Audi MQB car through the OBD port and
sends it, together with OpenHaldex-S3's chassis data, to RaceChrono, the
OpenHaldex iOS app and the Audi Virtual Cockpit.

Target car: Audi 8S TT, Simos18.10, DQ381 S tronic. Hardware: LilyGo T-2CAN (ESP32-S3).

## Current setup (v0.1.31, running in the car)

- **OBD port only** (`OBD_ON_B 1`, in the car since 2026-12-01): OBD pins 6/14
  on CANHB/CANLB. The ESP32's TWAI polls the engine ECU (0x7E0) and the
  gearbox (0x7E1) with UDS ReadDataByIdentifier (0x22), about **65 answers/s**
  (boost ~30 Hz, timing ~15 Hz, gear/torque ~5 Hz). See `src/uds_poll.cpp`.
- **Virtual Cockpit gauges:** streams the engine channels to the head unit at
  **25 Hz** over the MMI Wi-Fi hotspot (UDP, protocol in OpenHaldex
  `docs/MMI_LINK.md`). Head-unit side:
  [audi-tt-8s-altscreen, `telemetry` branch](https://github.com/Tristar10/audi-tt-8s-altscreen/tree/telemetry).
- **RaceChrono** (BLE device `TT-Engine`) carries the combined feed: this
  board's engine values plus OpenHaldex's, received over ESP-NOW.
- **Parked sleep:** stops polling and sleeps when the car is off, so the
  gateway can sleep too.

The sections below grew with the project. Where they describe the powertrain
tap or channel A, that is the older wiring (`OBD_ON_B 0`).

## Board roles

Role (agreed 2026-11-29): this board is the **single RaceChrono device**.
RaceChrono accepts only one DIY BLE device, and this board doesn't control the
Haldex, so it carries the combined feed. OpenHaldex keeps Haldex control, the
app and the MMI command link, and forwards its values here over ESP-NOW.

- **Powertrain CAN tap, listen-only** (`ENABLE_OBD_POLLING 0`, default): TWAI
  never transmits or ACKs; transmit features are compiled out.
- **RaceChrono DIY BLE** device `TT-Engine` (service 0x1FF8; name must not start
  with "OpenHaldex", the OpenHaldex app would grab it). Ported from
  OpenHaldex-S3 `racechrono_ble.cpp` (one-board-ble).
  - PIDs 0xFFFF0001-0004: OpenHaldex's packets as received over ESP-NOW, same
    layouts as OpenHaldex `docs/RACECHRONO_BLE.md`, with these bytes replaced by
    this board's powertrain values when fresh: 0001 RPM (2-3) and pedal (4);
    0002 gear (6, GE_Zielgang: 0 P/N, 1-7, 8 R); 0004 coolant/oil/IAT (0-2), boost (4),
    oil pressure (5). Everything else passes through. OBD mode: each stops while
    its OpenHaldex packet is more than 2 s old (0.1.33+), because zeros would be logged as real
    readings; that includes gear in 0002 and boost in 0004 (use 0005 for boost).
  - PID 0xFFFF0005 (this board only, big-endian): 0-1 engine actual torque Nm
    `bytesToInt(raw,0,2)`; 2-3 OBD mode: boost (gauge) vs measured ambient, signed,
    `bytesToInt(raw,2,2) / 1000.0` bar (tap mode: requested torque Nm); 4-5
    relative MAP mbar `bytesToUint(raw,4,2)`; 6 boost gauge `G * 0.02` bar;
    7 flags (bit0 OpenHaldex link, bit1 powertrain fresh, bits 4-7 selector 5 P/6 R/7 N/8 D/9 S).
  - Any raw powertrain CAN ID can be added as its own PID.
- **ESP-NOW receiver** for OpenHaldex "OHT1" (OpenHaldex `docs/ESPNOW_LINK.md`).
  Hops channels 1-13 until it hears OpenHaldex (with the test AP up, phones on
  it may drop while hopping). Link stats under `openhaldex` in `/api/status`.
- Boost: `MO_Ladedruck` is absolute; gauge = absolute - 1 bar, clamped at 0
  (matches OpenHaldex).
- **Parked sleep** (`src/power.cpp`, timings in `config.h`): deep sleep after
  60 s without ignition and 5 s of bus silence (or 15 min without ignition even
  if the bus stays busy). Ignition = `ZAS_Kl_15` (0x3C0) if it's on the
  powertrain bus, else the ECU's RPM frame. Wakes on any CAN activity (car
  unlock/ignition). Stays awake while a computer has USB mounted, a phone is on
  the test Wi-Fi, or BOOT was held at reset. State under `power` in
  `/api/status`. Sleep current not measured yet.
- Web page: **Start live**, **Listen 15 s**, **Status** (BLE, ESP-NOW link,
  free internal RAM). USB serial: 10 Hz CSV.

- **No access point / web page** in the powertrain build (`ENABLE_WEB_AP 0`):
  the radio stays free for ESP-NOW and the MMI hotspot. Same JSON API over:
  - **BLE** (app): engine service `4f480101`, write `4f480102`, notify
    `4f480103`, framing identical to OpenHaldex `ble_api.cpp`
    (`[flags: bit0 first, bit1 last][bytes]`, request `"<id> <METHOD> <path>\n<body>"`,
    response `"<id> <code> <type>\n<body>"`).
  - **USB serial**: type `API GET /api/status` (or `API POST /api/sniff?s=15`,
    `API POST /api/wifi {"ssid":"..","pass":"..","target":""}`); reply line
    `API-RESP <code> <json>`. `CSV OFF` / `CSV ON` pause the 10 Hz value lines.
  - Endpoints: `GET /api/status`, `GET /api/live`, `POST /api/sniff?s=N`,
    `GET|POST /api/wifi`, `GET /api/uds`,
    `POST /api/haldex/bluetooth {"seconds":20}` (below).
- **OpenHaldex relay** (v0.1.32, layouts in OpenHaldex-S3 `docs/HALDEX_RELAY.md`):
  the phone connects to this board only. OpenHaldex's live status arrives as a
  32-byte block over ESP-NOW and goes out in the app live characteristic.
  `POST /api/haldex/bluetooth` (0-255 s, 0 = off now) sends OHC1 to OpenHaldex
  every 250 ms until it accepts, 3 s at most; 503 if it wasn't heard for 3 s.
  Counters under `openhaldex` in `/api/status` (`relayAgeMs` is missing until the
  first block). `uds.rates` there compares answers/s by who is subscribed over
  Bluetooth. Byte layouts: `include/relay_proto.h`, host test in `test/host/`.
- **Virtual cockpit (MMI)** sender (`src/mmi_link.cpp`): joins the MMI hotspot
  (set SSID/password with `POST /api/wifi` from the app or USB serial), finds the head
  unit in UDP 49153-49162 and streams TTG1 at 20 Hz as **sender key 1**, same
  protocol as OpenHaldex `docs/MMI_LINK.md`. Channels, only while fresh
  (< 500 ms): 1 rpm, 3 pedal %, 5 coolant, 6 oil, 7 IAT degC, 8 boost kPa
  gauge (>= 0), 13 gear (GE_Zielgang: 0 P/N, 1-7, 8 R), **31 selector** (5 P, 6 R, 7 N, 8 D, 9 S), 18 oil pressure bar, **30 engine torque
  Nm** (new). Never sends TTP1/TTR1, ignores TTC1: Haldex commands stay on
  OpenHaldex. Needs the tt-zoom key-1 receiver on the head unit. `mmi` in
  `/api/status`.
- **OpenHaldex app engine service** `4f480101-0000-4c44-8000-4f70656e4844`
  (advertised), characteristic `4f480104-...` READ + NOTIFY at 10 Hz, 64 bytes
  little-endian; missing values u8 0xFF / u16 0xFFFF / s16 0x7FFF:

  | Bytes | Value |
  |---|---|
  | 0 | layout version (1) |
  | 1 | flags: 0 powertrain fresh, 1 OpenHaldex ESP-NOW link, 2 cockpit link, 3 ignition on, 4 ignition signal present |
  | 2-3 | rpm u16 |
  | 4-5 / 6-7 | engine actual / requested torque Nm s16 |
  | 8-9 | boost gauge mbar s16 (absolute - 1000, negative = vacuum) |
  | 10-11 | relative manifold pressure mbar u16 |
  | 12 | pedal 0.5 % (0-200) |
  | 13 | gear, GE_Zielgang: 0 P/N, 1-7, 8 R |
  | 14 / 15 / 16 | coolant / oil / intake air degC + 40 |
  | 17 | oil pressure 0.1 bar |
  | 18-19 | powertrain frames/s u16 |
  | 20-21 | rpm frame age ms u16 |
  | 22-23 | board uptime s u16 |
  | 24 | selector GE_Fahrstufe: 5 P, 6 R, 7 N, 8 D, 9 S (0.1.5+) |
  | 25-26 | ignition timing 0.01 deg s16 (0.1.6+) |
  | 27-30 | knock retard cylinders 1-4, 0.1 deg s8, 0x7F missing (0.1.6+) |
  | 31 | age of the OpenHaldex block in 20 ms steps, 254 = 5.08 s or more, 255 none since boot (0.1.32+) |
  | 32-63 | OpenHaldex block (0.1.32+) |

  The app side lives in OpenHaldex-S3 `ios/`.

## ECU polling over OBD

Originally (v0.1.6) on channel A next to the powertrain tap; since v0.1.8 the
OBD port is on channel B and this is the only data source (see Current setup).

Ignition timing and knock aren't broadcast, so they're read from the ECU with
UDS 0x22 through the **OBD port on channel A** (MCP2515), while the powertrain
tap on channel B stays listen-only. `src/uds_poll.cpp`: single-frame requests
to 0x7E0, one in flight, only with ignition on, MCP2515 in one-shot mode (an
unanswered frame is dropped, never retransmitted), backs off to ~1 request/s
when the ECU doesn't answer, MCP2515 put to sleep before parked sleep.

| OBD port | T-2CAN |
|---|---|
| Pin 6 (CAN-H) | CANHA |
| Pin 14 (CAN-L) | CANLA |
| Pin 4/5 (ground) | SGNDA |

Polled: 0x2004 timing average, 0x200A-0x200D knock retard cyl 1-4 (s16 / 100
deg). Outputs: RaceChrono PID 0xFFFF0006 (0-1 timing 0.01 deg s16, 2-5 knock
cyl 1-4 0.1 deg s8, 6 worst knock, 7 bit0 timing fresh; missing 0x7FFF/0x7F),
app live bytes 25-30 (same scaling, little-endian timing), cockpit ch 32 timing,
ch 33 worst knock. API: `GET|POST /api/uds` (status, `{"enabled":false}`),
`POST /api/uds/read?did=0x2004`, `POST /api/uds/scan?from=0x1000&to=0x10FF`
(finds DIDs that answer, e.g. to look for an oil pressure value).

## Wiring

The ESP32's own CAN controller (TWAI, GPIO6/7) is on the **B** terminals
(CANHB/CANLB/SGNDB) per LilyGo's T-2Can_V1.0 schematic. The A terminals are the
MCP2515, kept asleep. Versions up to 0.0.8 wrongly said A.

### Powertrain tap (default build)

| Car | T-2CAN |
|---|---|
| Powertrain CAN-H | CANHB |
| Powertrain CAN-L | CANLB |
| Ground near the tap | SGNDB and power GND |
| Switched or constant +12 V | 12-24V |

Confirm the pair with **Listen 15 s** before relying on it: the powertrain bus
shows hundreds of frames per second including IDs 0x0A7, 0x0A8, 0x107, 0x121.

### OBD port (`ENABLE_OBD_POLLING 1`)

| OBD port | T-2CAN |
|---|---|
| Pin 6 (CAN-H) | CANHB |
| Pin 14 (CAN-L) | CANLB |
| Pin 4 or 5 (GND) | GND |
| Pin 16 (+12 V) | 12-24V |

Pin 16 is powered even with the car off and this version has no sleep mode:
unplug it when parked.

## Values

| Key | DID | Scaling |
|---|---|---|
| rpm | F40C | u16 / 4 |
| timing | 2004 | s16 / 100 deg |
| map | 39C0 | u16 / 10 kPa |
| ambient | 13CA | u16 / 120.6 kPa |
| torque | 437C | s16 / 10 Nm |
| pedal | 1070 | u16 / 10.24 % |
| iat | 1001 | u8 * 0.75 - 48 C |
| knock1-4 | 200A-200D | s16 / 100 deg (probe only) |

Boost = MAP - ambient. Addresses come from the SimosTools mode-22 PID list.

## Build and flash

No buttons needed:

```bash
~/.platformio/penv/bin/python scripts/flash.py
```

It builds, picks the ESP32 port (refuses the car's Haldex board, USB serial
`E8:F6:0A:8D:C7:A0`), opens the port at 1200 baud so the firmware reboots into the ROM
bootloader (the ROM appears as a different port, e.g. `usbmodem2101`), flashes
it and resets back into the app. Options: `--skip-build`, `--port`.
Firmware 0.0.7+ also reboots to the bootloader when it receives the line
`MTR-BOOTLOADER` on USB serial (fallback). If everything fails: hold BOOT, tap
RESET, release BOOT, then `scripts/flash.py --skip-build`.

`pio run -t upload` does not work without buttons: the firmware uses the S3's
native USB (TinyUSB), which esptool's DTR/RTS reset can't reach.

## Testing

1. Ignition on (engine running for live values).
2. Join Wi-Fi `MQBTelemetry` (password `mqbtelemetry`).
3. Open `http://192.168.4.1/`, press **Listen 15 s**, then **Start live**.

API: `GET /api/status`, `GET /api/live`, `POST /api/sniff?s=15`; OBD build
only: `GET /api/read`, `POST /api/probe`, `POST /api/selftest`.

## Versioning

Patch digit bumps on every change; minor digit bumps when a change is
verified on the car. Version lives in `include/version.h`.
