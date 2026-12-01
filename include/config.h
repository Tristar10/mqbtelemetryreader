#pragma once

// LilyGo T-2CAN (checked against LilyGo's T-2Can_V1.0 schematic): the ESP32-S3
// internal TWAI controller (GPIO6/7) drives the **CANHB/CANLB** terminals
// (isolated ground SGNDB). CANHA/CANLA belong to the MCP2515, which this
// firmware keeps asleep. Wire the bus there:
//   CAN-H -> CANHB, CAN-L -> CANLB, ground -> SGNDB (and power GND)
// Tap mode.
//   0 = powertrain CAN tap: TWAI runs listen-only, so the board never transmits
//       or ACKs, and every transmitting feature (UDS probe, self-test) is
//       compiled out. Safe on the car's powertrain bus.
//   1 = OBD port UDS polling (transmits requests to the engine ECU).
#define ENABLE_OBD_POLLING 0

// Car wiring (powertrain build).
//   1 = OBD port on CANHB/CANLB/SGNDB, no powertrain tap (car since 2026-12-01).
//       TWAI transmits UDS requests; every engine value is polled from the ECU
//       (src/uds_poll.cpp) and fed into the same value store the tap used.
//   0 = powertrain tap on B (listen-only) + OBD port on A (MCP2515).
#ifndef OBD_ON_B
#define OBD_ON_B 1
#endif

// How old a value may be and still go out to RaceChrono / app / cockpit.
// Polled values rotate through a schedule, so they need a longer window.
#if OBD_ON_B
#define VALUE_FRESH_MS 2000
#else
#define VALUE_FRESH_MS 500
#endif

#define OBD_CAN_TX_PIN 7
#define OBD_CAN_RX_PIN 6

// On-board MCP2515 (CANHA/CANLA): OBD/UDS polling in the powertrain build.
#define MCP2515_CS_PIN 10
#define MCP2515_SCLK_PIN 12
#define MCP2515_MOSI_PIN 11
#define MCP2515_MISO_PIN 13
#define MCP2515_RST_PIN 9

// Engine ECU (Simos18) physical diagnostic addressing on the OBD port.
#define ECU_REQUEST_ID 0x7E0
#define ECU_RESPONSE_ID 0x7E8
// Gearbox (S tronic TCU) physical addressing.
#define TCU_REQUEST_ID 0x7E1
#define TCU_RESPONSE_ID 0x7E9

// ISO-TP padding byte for outgoing frames.
#define ISOTP_PAD 0xAA

// Access point used for testing.
#define AP_SSID "MQBTelemetry"
#define AP_PASSWORD "mqbtelemetry"

// Wi-Fi access point + web test page. Off in the powertrain build: the app
// (BLE API) and USB serial ("API GET /api/status") replace it, and without the
// AP the radio is free to sit on OpenHaldex's / the MMI hotspot's channel.
#ifndef ENABLE_WEB_AP
#define ENABLE_WEB_AP ENABLE_OBD_POLLING
#endif

// Engine ECU polling (ignition timing, knock) through the OBD port on channel A
// (MCP2515: OBD pin 6 -> CANHA, pin 14 -> CANLA, pin 4/5 -> SGNDA). Runtime
// on/off via POST /api/uds {"enabled":false}. See src/uds_poll.cpp.
#ifndef ENABLE_UDS_POLL
#define ENABLE_UDS_POLL (!ENABLE_OBD_POLLING)
#endif

// Parked sleep (powertrain build). See src/power.cpp.
#ifndef SLEEP_ENABLED
#define SLEEP_ENABLED (!ENABLE_OBD_POLLING)
#endif
#define SLEEP_IGN_OFF_MS 60000UL    // no ignition evidence this long...
#define SLEEP_BUS_QUIET_MS 5000UL   // ...and the bus silent this long -> sleep
#define SLEEP_FORCE_MS 900000UL     // sleep anyway after 15 min without ignition
