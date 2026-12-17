#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Receives OpenHaldex's "OHT1" ESP-NOW broadcast (OpenHaldex-S3
// docs/ESPNOW_LINK.md): RaceChrono payloads for PIDs 0xFFFF0001-0004 at 50 Hz.
// Hops Wi-Fi channels until it hears OpenHaldex, then stays on that channel.

void espnowRxStart();

// Call from loop(): handles channel hopping and sends pending OHC1 requests.
void espnowRxTick();

// Copies the latest payload for pid (0xFFFF0001-0004) if one arrived within
// maxAgeMs. Returns false otherwise.
bool espnowRxGet(uint32_t pid, uint8_t out[8], uint32_t maxAgeMs);

// OpenHaldex's app-status block (PIDs 0xFFFF0081-0084, docs/HALDEX_RELAY.md
// there) and its age. False if none arrived since boot. For the app, never RaceChrono.
bool espnowRelayBlock(uint8_t out[32], uint32_t& ageMs);

// Asks OpenHaldex to switch its Bluetooth on for `seconds` (0 = off now). Only
// queues the request; espnowRxTick() sends and repeats it. Returns the request
// id, or 0 if OpenHaldex hasn't been heard for 3 s.
uint8_t espnowRequestBluetooth(uint8_t seconds);

void espnowRxWriteStatusJson(JsonObject out);
