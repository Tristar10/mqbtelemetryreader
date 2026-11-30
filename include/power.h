#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Parked deep sleep driven by powertrain CAN (see power.cpp). Powertrain build only.

// Call first thing in setup(): records the wake cause and the BOOT-button override.
void powerInit();

// Starts the 1 Hz monitor that puts the board to sleep after ignition off.
void powerStart();

void powerWriteStatusJson(JsonObject out);
