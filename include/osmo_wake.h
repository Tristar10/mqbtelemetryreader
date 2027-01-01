#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Wakes a sleeping DJI Osmo Action for the OpenHaldex app, which can't do it
// itself: iPhones can't send the broadcast the camera listens for. The calls
// block for seconds and run on the API task only.

// Looks for the camera while it is awake and not connected to anything.
// `name` picks one of several, blank takes the strongest. Returns an HTTP code.
int osmoFind(const String& name, JsonObject out);

// Connects to the camera as a remote and puts it to sleep. The camera wakes only for a
// remote that was connected to it recently (DJI), so this board has to do it, not the phone.
// The camera must be on and not connected. Keeps the connection, over which the camera
// reports that it is awake. Up to 50 s: the camera may ask the person the first time.
int osmoSleep(const String& address, JsonObject out);

// Sends the wake broadcast for 3 s in place of our own advertising, then listens for the
// camera's "awake" for 3 s if we are still connected. `keep` false ends that connection first.
// Once the camera is awake we disconnect, so that the phone can connect.
int osmoWake(const String& address, bool keep, JsonObject out);
