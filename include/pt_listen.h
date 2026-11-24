#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Powertrain CAN tap (listen-only). A background task drains every received
// frame, keeps per-ID statistics and decodes known VW MQB engine signals
// (definitions from the OpenHaldex-S3 MQB DBC table).

void ptListenStart();

// Latest decoded engine values with their age.
void ptWriteLiveJson(JsonObject out);

// Clears the ID table, waits durationMs, and lists every ID seen in that window
// with count, rate and last payload.
void ptSniff(uint32_t durationMs, JsonObject out);

// One CSV line of the decoded values, for USB serial logging.
void ptPrintSerialLine();
