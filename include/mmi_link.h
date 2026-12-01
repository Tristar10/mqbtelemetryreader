#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Virtual cockpit (MMI) sender: TTG1 over the MMI hotspot, sender key 1.
// See src/mmi_link.cpp and OpenHaldex-S3 docs/MMI_LINK.md.

// Loads the hotspot credentials from NVS and starts joining. Wi-Fi must be in
// a mode with STA.
void mmiLinkInit();

// Stores hotspot SSID/password and an optional bench target IP ("" = the MMI),
// then rejoins. False if the target isn't an IP address.
bool mmiLinkConfigure(const String& ssid, const String& pass, const String& target);

// Call from loop(); never blocks, limits itself to 20 Hz.
void mmiLinkTick();

bool mmiLinkLinked();

void mmiLinkWriteStatusJson(JsonObject out);
