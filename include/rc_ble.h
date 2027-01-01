#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <driver/twai.h>

// RaceChrono DIY BLE CAN-Bus device ("TT-Engine", service 0x1FF8).
// Ported from OpenHaldex-S3 (branch one-board-ble, racechrono_ble.cpp).
//
// Sends the OpenHaldex decoded PIDs 0xFFFF0001-0004 (forwarded over ESP-NOW,
// with the engine bytes patched from this board's powertrain values), the
// PT-only PID 0xFFFF0005, and any raw powertrain CAN ID RaceChrono requests.

void rcBleInit();

// Raw powertrain frame, for RaceChrono channels that use the real CAN ID.
void rcBleOnCanFrame(const twai_message_t& frame);

// Who is receiving live data over Bluetooth right now.
bool rcBleAppSubscribed();
bool rcBleRaceChronoSubscribed();

bool rcBleRunning();
// Sets our own advertising data and starts advertising.
bool rcBleAdvertise();

void rcBleWriteStatusJson(JsonObject out);
