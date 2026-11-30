#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Receives OpenHaldex's "OHT1" ESP-NOW broadcast (OpenHaldex-S3
// docs/ESPNOW_LINK.md): RaceChrono payloads for PIDs 0xFFFF0001-0004 at 50 Hz.
// Hops Wi-Fi channels until it hears OpenHaldex, then stays on that channel.

void espnowRxStart();

// Call from loop(): handles channel hopping.
void espnowRxTick();

// Copies the latest payload for pid (0xFFFF0001-0004) if one arrived within
// maxAgeMs. Returns false otherwise.
bool espnowRxGet(uint32_t pid, uint8_t out[8], uint32_t maxAgeMs);

void espnowRxWriteStatusJson(JsonObject out);
