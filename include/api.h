#pragma once

#include <Arduino.h>

// Transport-independent JSON API, served over BLE (app), USB serial, and the
// optional web page. Endpoints (powertrain build):
//   GET  /api/status          version, CAN, RaceChrono, OpenHaldex link, sleep, MMI link, heap
//   GET  /api/live            decoded powertrain values with ages, min and max since boot/clear
//   GET  /api/events          changes of gear candidates / ignition (ring of 256)
//   POST /api/events/clear    clear events, reset min/max
//   POST /api/sniff?s=15      listen N s (1-60), list every CAN ID with rate and last bytes
//   GET  /api/wifi            MMI hotspot link status
//   POST /api/wifi            {"ssid":"..","pass":"..","target":""} store hotspot, rejoin

struct ApiResponse {
  int code = 200;
  String type = "application/json";
  String body;
};

void apiDispatch(const String& method, const String& path, const String& query, const String& body,
                 ApiResponse& out);
