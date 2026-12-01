#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Engine ECU polling (UDS 0x22) through the OBD port on channel A (MCP2515,
// CANHA/CANLA/SGNDA). See src/uds_poll.cpp. Keys: timing_deg, knock1_deg..knock4_deg.

void udsPollStart();
void udsPollPark();  // before deep sleep: stop and put the MCP2515 to sleep
bool udsGet(const char* key, float& value, uint32_t maxAgeMs);
void udsSetEnabled(bool on);
void udsWriteLiveJson(JsonObject out);
void udsWriteStatusJson(JsonObject out);
void udsReadDid(uint8_t ecu, uint16_t did, JsonObject out);  // ecu 0 engine, 1 gearbox
// Reads a comma-separated list of hex DIDs (no 0x) in one go: {v:{"1000":"6D 00"}}.
void udsReadMany(uint8_t ecu, const String& list, JsonObject out);
void udsScan(uint8_t ecu, uint16_t from, uint16_t to, JsonObject out);
