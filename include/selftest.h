#pragma once

#include <ArduinoJson.h>

// Bench loopback test between the T-2CAN's two CAN channels.
// Wire CANHA<->CANHB and CANLA<->CANLB (car disconnected), then run it.
// Channel B (CANHB/CANLB) = ESP32 TWAI, channel A (CANHA/CANLA) = MCP2515.
// The MCP2515 is put back to sleep afterwards so it never ACKs on the car bus.
void selftestRun(JsonObject out);

// Puts the MCP2515 (channel A, CANHA/CANLA) to sleep. Called at boot so it never ACKs on its own.
void selftestParkChannelB();
