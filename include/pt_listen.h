#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <driver/twai.h>

// Powertrain CAN tap (listen-only). A background task drains every received
// frame, keeps per-ID statistics and decodes known VW MQB engine signals
// (definitions from the OpenHaldex-S3 MQB DBC table).

void ptListenStart();

// Latest decoded engine values with their age.
void ptWriteLiveJson(JsonObject out);

// Clears the ID table, waits durationMs, and lists every ID seen in that window
// with count, rate and last payload.
void ptSniff(uint32_t durationMs, JsonObject out);

// Latest decoded value for key (see k_signals in pt_listen.cpp) if it arrived
// within maxAgeMs.
bool ptGet(const char* key, float& value, uint32_t maxAgeMs);

// Calls fn for every received frame (from the CAN task). Keep it short.
void ptSetFrameHook(void (*fn)(const twai_message_t& frame));

// One CSV line of the decoded values, for USB serial logging.
void ptPrintSerialLine();

// Milliseconds since any powertrain frame was received (UINT32_MAX = never).
uint32_t ptLastFrameAgeMs();

// Total frames received since boot.
uint32_t ptFramesTotal();

// Age of a decoded value in ms (UINT32_MAX = never seen).
uint32_t ptAgeMs(const char* key);

// Changes of the tracked signals (gear candidates, ignition) since boot or the
// last clear, newest last (ring of 256).
void ptWriteEventsJson(JsonObject out);

// OBD build: store a value obtained some other way (ECU polling) under a
// k_signals key, with the same min/max/event bookkeeping as a decoded frame.
void ptInject(const char* key, float value);
// OBD build: count one ECU answer as a received frame (frames/s, bus quiet).
void ptNoteFrame();

// Clears the event ring and resets min/max to the current values.
void ptClearStats();
