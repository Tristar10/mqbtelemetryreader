# MQB Telemetry Reader

Reads engine data from a VW/Audi MQB car with a Simos18 ECU through the OBD
port and (eventually) feeds it to RaceChrono alongside OpenHaldex-S3.

Target car: Audi 8S TT, Simos18.10. Hardware: LilyGo T-2CAN (ESP32-S3).

## Status: v0.0.5 - powertrain tap, listen-only

The OBD route didn't work on the car (the board never saw any traffic on the
OBD port), so the default build now taps the **powertrain CAN** directly:

- `ENABLE_OBD_POLLING 0` in `include/config.h` (default): TWAI runs in
  listen-only mode. The board never transmits or ACKs, and every transmitting
  feature (UDS probe, bench self-test) is compiled out. Safe on the powertrain bus.
- Decodes known VW MQB engine messages (definitions from the OpenHaldex-S3 MQB
  DBC): RPM, actual/requested torque, boost (`MO_Ladedruck`), oil pressure,
  gear, pedal, relative MAP, intake air / oil / coolant temperature. The IDs
  still need confirming on the 8S TT with a capture.
- Web page: **Start live** (decoded values), **Listen 15 s** (every CAN ID seen
  with rate and last payload).
- USB serial: CSV line of decoded values at 10 Hz.

Ignition timing is not broadcast on CAN; it needs UDS requests (later).

`ENABLE_OBD_POLLING 1` restores the v0.0.4 OBD-port UDS polling build.

Not yet: forwarding to RaceChrono (BLE), sleep when the car is off.

## Wiring

### Powertrain tap (default build)

| Car | T-2CAN |
|---|---|
| Powertrain CAN-H | CANHA |
| Powertrain CAN-L | CANLA |
| Ground near the tap | SGNDA and power GND |
| Switched or constant +12 V | 12-24V |

Confirm the pair with **Listen 15 s** before relying on it: the powertrain bus
shows hundreds of frames per second including IDs 0x0A7, 0x0A8, 0x107, 0x121.

### OBD port (`ENABLE_OBD_POLLING 1`)

| OBD port | T-2CAN |
|---|---|
| Pin 6 (CAN-H) | CANHA |
| Pin 14 (CAN-L) | CANLA |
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

```bash
~/.platformio/penv/bin/pio run -t upload
```

## Testing

1. Ignition on (engine running for live values).
2. Join Wi-Fi `MQBTelemetry` (password `mqbtelemetry`).
3. Open `http://192.168.4.1/`, press **Listen 15 s**, then **Start live**.

API: `GET /api/status`, `GET /api/live`, `POST /api/sniff?s=15`; OBD build
only: `GET /api/read`, `POST /api/probe`, `POST /api/selftest`.

## Versioning

Patch digit bumps on every change; minor digit bumps when a change is
verified on the car. Version lives in `include/version.h`.
