# MQB Telemetry Reader (TT-Engine)

Reads engine and gearbox data from a VW/Audi MQB car through the OBD port and
sends it, together with OpenHaldex-S3's chassis data, to RaceChrono, the
OpenHaldex iOS app and the Audi Virtual Cockpit.

- Car: Audi 8S TT, Simos18.10 engine ECU, DQ381 S tronic.
- Board: LilyGo T-2CAN (ESP32-S3, 16 MB flash, 8 MB PSRAM).
- Version: `include/version.h` (0.1.39 at the time of writing).

## How it fits together

```
          chassis CAN                         OBD port (UDS requests)
              |                                       |
        OpenHaldex-S3  ---- ESP-NOW (OHT1) ---->  TT-Engine (this board)
     (Haldex control)                                 |
              |                                       +-- Bluetooth --> RaceChrono, OpenHaldex app
              +-- Wi-Fi --> Virtual Cockpit           +-- Wi-Fi ------> Virtual Cockpit
```

- **This board is the only RaceChrono device.** RaceChrono takes one DIY
  Bluetooth device, so TT-Engine sends a combined feed: its own engine values
  plus everything OpenHaldex forwards over ESP-NOW.
- **The phone talks to TT-Engine.** The app gets OpenHaldex's live status
  through this board as well. It only connects to OpenHaldex directly for Haldex
  pages and changes (see OpenHaldex-S3 `docs/HALDEX_RELAY.md`).
- **Haldex control stays on OpenHaldex.** This board never sends Haldex
  commands and ignores cockpit commands.

## Wiring (in the car since 2026-12-01)

The ESP32's own CAN controller (TWAI, GPIO6/7) drives the **B** terminals. The
OBD port is wired there:

| OBD port | T-2CAN |
|---|---|
| Pin 6 (CAN-H) | CANHB |
| Pin 14 (CAN-L) | CANLB |
| Pin 4 or 5 (ground) | SGNDB and power GND |
| Pin 16 (+12 V) | 12-24V |

The A terminals belong to the MCP2515, which is unused and kept asleep.
Build setting: `OBD_ON_B 1` in `include/config.h` (the default).

Pin 16 is powered with the car off; parked sleep (below) keeps the drain low.

## What it reads

`src/uds_poll.cpp` sends UDS ReadDataByIdentifier (0x22) requests to the engine
ECU (0x7E0 / 0x7E8) and the gearbox (0x7E1 / 0x7E9). One request at a time,
single-shot (an unanswered frame is dropped, never retried). The schedule was
designed for about 65 answers/s; the car gave 40-46 in December 2026, with
about 10 % of requests unanswered. Rates below are worked out for 43 answers/s:

| Value | ECU | DID | Scaling | About |
|---|---|---|---|---|
| Manifold pressure (absolute) | engine | 39C0 | u16 / 10 kPa | 20 Hz |
| Ignition timing (average) | engine | 2004 | s16 / 100 deg | 10 Hz |
| Engine torque | engine | 437C | s16 / 10 Nm | 3.3 Hz |
| Gear | gearbox | 3816 | engaged gear + 1, 0 in P/N | 3.3 Hz |
| Selector | gearbox | 3809 | 0 P, 1 R, 2 N, 3 D, 5 S, 6 Tip | 3.3 Hz |
| Knock retard cylinders 1-4 | engine | 200A-200D | s16 / 100 deg | 0.7 Hz each |
| Ambient pressure | engine | 13CA | u16 / 120.6 kPa | 0.4 Hz |

- Boost = manifold pressure minus measured ambient (falls back to 1 bar);
  negative = vacuum.
- Rpm, pedal, speed and temperatures are **not** polled: they come from
  OpenHaldex over ESP-NOW.
- A DID the ECU rejects three times is dropped from the schedule.
- If nothing answers (car asleep), polling backs off to about 1 request/s, then
  every 5 s.
- DIDs come from the SimosTools Simos18 mode-22 list; the gearbox ones were
  found on this car.

## Outputs

### RaceChrono (Bluetooth device `TT-Engine`)

RaceChrono DIY BLE, service 0x1FF8, 1M PHY only (v0.1.36; the 2M switch caused
resets). The name must not start with "OpenHaldex", or the app would grab it.

| PID | Contents |
|---|---|
| 0xFFFF0001-0004 | OpenHaldex's packets as received over ESP-NOW (layouts in OpenHaldex-S3 `docs/RACECHRONO_BLE.md`). Not sent while OpenHaldex is silent for more than 2 s, since zeros would log as real readings. |
| 0xFFFF0005 | This board, big-endian: 0-1 engine torque Nm s16; 2-3 boost mbar s16 (vs measured ambient, negative = vacuum); 4-5 relative manifold pressure mbar u16; 6 boost 0.02 bar u8; 7 bit0 OpenHaldex link, bit1 values fresh, bits 4-7 selector (5 P, 6 R, 7 N, 8 D, 9 S) |
| 0xFFFF0006 | Ignition, big-endian: 0-1 timing 0.01 deg s16 (0x7FFF none); 2-5 knock retard cylinders 1-4, 0.1 deg s8 (0x7F none); 6 worst knock; 7 bit0 timing fresh |

RaceChrono equations for 0005 and 0006 are in the OpenHaldex app (RaceChrono
setup page). RaceChrono sets the interval for each id, at most 50 Hz. The board
checks it only about every 20 ms, so the real interval is longer: the 24 Dec
2026 log shows 16.2 samples/s per id.

### Virtual Cockpit (`src/mmi_link.cpp`)

Joins the MMI Wi-Fi hotspot, finds the head unit on UDP 49153-49162 and streams
TTG1 at 25 Hz as **sender key 1** (OpenHaldex is key 0). Protocol: OpenHaldex-S3
`docs/MMI_LINK.md`. Head-unit side:
[audi-tt-8s-altscreen, `telemetry` branch](https://github.com/Tristar10/audi-tt-8s-altscreen/tree/telemetry).

It sends only what it reads itself, and only while fresh:

| Channel | Value | Rate |
|---|---|---|
| 8 | boost kPa (gauge, signed) | 25 Hz |
| 13 | gear (0 P/N, 1-7, 8 R) | 12.5 Hz |
| 30 | engine torque Nm | 12.5 Hz |
| 31 | selector (5 P, 6 R, 7 N, 8 D, 9 S) | 12.5 Hz |
| 32 | ignition timing deg | 12.5 Hz |
| 33 | worst knock retard deg | 12.5 Hz |
| 60 | board uptime (for delivery timing) | 25 Hz |

Rpm, pedal and temperatures go to the head unit straight from OpenHaldex. Oil
pressure can't be read on this car and isn't sent. Set the hotspot with
`POST /api/wifi` from the app or USB serial.

### OpenHaldex app

Engine service `4f480101-0000-4c44-8000-4f70656e4844` (advertised):

- **API**: write `4f480102`, notify `4f480103`. Same framing as OpenHaldex
  `ble_api.cpp`: `[flags: bit0 first, bit1 last][bytes]`, request
  `"<id> <METHOD> <path>\n<body>"`, response `"<id> <code> <type>\n<body>"`.
- **Live status**: `4f480104`, read + notify at 10 Hz, 64 bytes little-endian.
  Missing values: u8 0xFF, u16 0xFFFF, s16 0x7FFF.

| Bytes | Value |
|---|---|
| 0 | layout version (1) |
| 1 | flags: 0 values fresh, 1 OpenHaldex ESP-NOW link, 2 cockpit link, 3 ignition on, 4 ignition signal present |
| 2-3 | rpm u16 |
| 4-5 / 6-7 | engine actual / requested torque Nm s16 |
| 8-9 | boost mbar s16 (vs measured ambient, negative = vacuum) |
| 10-11 | relative manifold pressure mbar u16 |
| 12 | pedal 0.5 % (0-200) |
| 13 | gear: 0 P/N, 1-7, 8 R |
| 14 / 15 / 16 | coolant / oil / intake air degC + 40 |
| 17 | oil pressure 0.1 bar |
| 18-19 | CAN frames/s u16 |
| 20-21 | rpm age ms u16 |
| 22-23 | board uptime s u16 |
| 24 | selector: 5 P, 6 R, 7 N, 8 D, 9 S |
| 25-26 | ignition timing 0.01 deg s16 |
| 27-30 | knock retard cylinders 1-4, 0.1 deg s8 (0x7F none) |
| 31 | age of the OpenHaldex block in 20 ms steps (254 = 5.08 s or more, 255 = none since boot) |
| 32-63 | OpenHaldex block: its live status and Bluetooth state (OpenHaldex-S3 `docs/HALDEX_RELAY.md`) |

The app lives in OpenHaldex-S3 `ios/`.

### OpenHaldex relay

OpenHaldex sends "OHT1" packets over ESP-NOW (OpenHaldex-S3
`docs/ESPNOW_LINK.md`). This board hops channels 1-13 until it hears them.
`POST /api/haldex/bluetooth {"seconds":20}` (0-255 s, 0 = off now) asks
OpenHaldex to turn its own Bluetooth on (OHC1, resent every 250 ms for up to
3 s; 503 if OpenHaldex wasn't heard for 3 s). Byte layouts:
`include/relay_proto.h`, host test in `test/host/`.

### Osmo camera (`src/osmo_wake.cpp`)

The app can't wake a sleeping DJI Osmo Action by itself: the camera
listens for a broadcast from a fixed (public) Bluetooth address, which phones
don't have. This board sends it when the app asks.

- `POST /api/camera/find {"name":"OsmoAction6-XXXX"}`: scans up to 8 s for the
  camera (blank name: the strongest) and returns its address. The camera must be
  on and not connected. 409 while RaceChrono or a track session gets live data.
- `POST /api/camera/sleep {"address":"AA:BB:CC:DD:EE:FF"}`: connects to the
  camera as a remote (DJI's R SDK, service FFF0) and puts it to sleep. DJI: a
  camera wakes only for a remote that was connected to it recently. The camera
  must be on and not connected; it may ask once on its screen (30 s). The
  connection stays up, and nothing is sent on it while the camera sleeps.
- `POST /api/camera/wake {"address":"AA:BB:CC:DD:EE:FF","keep":true}`: for 3 s our
  advertising carries "WKP" and the camera's address instead of our own data,
  then up to 3 s of listening. `awake`: the camera said so. `linked`: still
  connected to it. `came`: the camera connected to us. Without `keep` our
  connection to the camera ends first. DJI: only within 30 minutes of falling
  asleep.

It touches neither CAN nor ESP-NOW nor OpenHaldex. Host test for the bytes:
`test/host/osmo_proto_test.cpp`. The same method woke an Action 5 Pro for
[osmo-action-remote](https://github.com/retweakeverything/osmo-action-remote)
(camera firmware 01.04.08.10 or later). On a real Action 6 six broadcasts of
0.1.38 did nothing; that version never connected to the camera. 0.1.39 does and
wakes it (app's test page, Jan 1, 2027).

## API

No access point in the car build (`ENABLE_WEB_AP 0`), so the radio stays free
for ESP-NOW and the hotspot. The same JSON API runs over:

- **Bluetooth** (app), as above.
- **USB serial** at 115200: type `API GET /api/status`, reply
  `API-RESP <code> <json>`. `CSV OFF` / `CSV ON` pause the 10 Hz value lines.

| Endpoint | Purpose |
|---|---|
| `GET /api/status` | versions, links, memory, sleep state, polling rates |
| `GET /api/live` | current values |
| `GET\|POST /api/wifi` | MMI hotspot SSID/password, target override |
| `GET\|POST /api/uds` | polling status, `{"enabled":false}` to stop |
| `POST /api/uds/read?did=0x2004` | read one DID |
| `POST /api/uds/many` | read several DIDs |
| `POST /api/uds/scan?from=0x1000&to=0x10FF` | find DIDs that answer |
| `POST /api/sniff?s=15` | count CAN ids on the bus |
| `GET /api/events`, `POST /api/events/clear` | gear/ignition changes (ring of 256) |
| `POST /api/haldex/bluetooth` | wake OpenHaldex's Bluetooth (above) |
| `POST /api/camera/find`, `/sleep`, `/wake` | wake an Osmo camera (above) |
| `GET /api/crash` | last crash trace, kept across resets |

## Parked sleep (`src/power.cpp`)

Deep sleep after 60 s without ignition and 5 s of bus silence, or after 15 min
without ignition even if the bus stays busy. With the OBD-port wiring the
ignition evidence is the ECU answering and a turning engine (rpm from
OpenHaldex above 0; OpenHaldex keeps sending 0 while it is awake with the
engine off). Polling stops before sleep. Wakes on any CAN activity.

Never sleeps while a computer has the USB port open (so flashing stays
button-free), or if BOOT was held during reset.

## Build and flash

No buttons needed:

```bash
~/.platformio/penv/bin/python scripts/flash.py
```

It builds, picks this board's port, opens it at 1200 baud so the firmware
reboots into the ROM bootloader, flashes and resets back into the app.
Options: `--skip-build`, `--port`. It refuses the car's OpenHaldex board (USB
serial `E8:F6:0A:8D:C7:A0`). As a fallback, the
line `MTR-BOOTLOADER` on USB serial also reboots into the bootloader. If all
else fails: hold BOOT, tap RESET, release BOOT, then
`scripts/flash.py --skip-build`.

Flash only with the car parked.

## Versioning

The patch digit goes up on every change; the minor digit when a change is
verified on the car. Version lives in `include/version.h`.

## Older wiring (`OBD_ON_B 0`)

Before 2026-12-01 the board tapped the powertrain CAN bus listen-only on
channel B (CANHB/CANLB), decoding rpm, pedal, temperatures, boost, gear and
torque from broadcast frames (0x0A8, 0x107, 0x121, 0x3C0 and others,
`src/pt_listen.cpp`). The OBD port was then on channel A (MCP2515,
CANHA/CANLA/SGNDA), polling only timing and knock. That build still compiles,
but it isn't what runs in the car.

A separate test build, `ENABLE_OBD_POLLING 1`, polls a fixed DID list over
the OBD port and serves a test page on Wi-Fi `MQBTelemetry` at
`http://192.168.4.1/`.
