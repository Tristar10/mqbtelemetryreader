#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Wakes a sleeping DJI Osmo Action for the OpenHaldex app, which can't do it
// itself: iPhones can't send the broadcast the camera listens for. Both calls
// block for a few seconds and run on the API task only.

// Looks for the camera while it is awake and not connected to anything.
// `name` picks one of several, blank takes the strongest. Returns an HTTP code.
int osmoFind(const String& name, JsonObject out);

// Sends the wake broadcast for 3 s in place of our own advertising.
int osmoWake(const String& address, JsonObject out);
