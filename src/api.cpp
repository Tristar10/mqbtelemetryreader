#include "api.h"

#include <ArduinoJson.h>
#include <esp_heap_caps.h>

#include "config.h"
#include "espnow_rx.h"
#include "mmi_link.h"
#include "obd_can.h"
#include "power.h"
#include "pt_listen.h"
#include "rc_ble.h"
#include "version.h"

namespace {

int queryInt(const String& query, const char* key, int def) {
  const String k = String(key) + "=";
  int at = query.startsWith(k) ? 0 : query.indexOf("&" + k);
  if (at < 0) {
    return def;
  }
  if (at > 0 || query[0] == '&') {
    at += 1;
  }
  return query.substring(at + k.length()).toInt();
}

void finish(JsonDocument& doc, ApiResponse& out, int code = 200) {
  out.code = code;
  out.body = "";
  serializeJson(doc, out.body);
}

void status(ApiResponse& out) {
  JsonDocument doc;
  doc["version"] = MTR_VERSION;
  doc["uptimeMs"] = millis();
  doc["mode"] = ENABLE_OBD_POLLING ? "obd" : "pt";
  obdCanWriteStatusJson(doc["can"].to<JsonObject>());
#if !ENABLE_OBD_POLLING
  rcBleWriteStatusJson(doc["racechrono"].to<JsonObject>());
  espnowRxWriteStatusJson(doc["openhaldex"].to<JsonObject>());
  powerWriteStatusJson(doc["power"].to<JsonObject>());
  mmiLinkWriteStatusJson(doc["mmi"].to<JsonObject>());
#endif
  doc["heapInternalFree"] = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  doc["heapInternalMin"] = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  finish(doc, out);
}

}  // namespace

void apiDispatch(const String& method, const String& path, const String& query, const String& body,
                 ApiResponse& out) {
  JsonDocument doc;
  if (method == "GET" && path == "/api/status") {
    status(out);
    return;
  }
#if !ENABLE_OBD_POLLING
  if (method == "GET" && path == "/api/live") {
    ptWriteLiveJson(doc.to<JsonObject>());
    finish(doc, out);
    return;
  }
  if (method == "GET" && path == "/api/events") {
    ptWriteEventsJson(doc.to<JsonObject>());
    finish(doc, out);
    return;
  }
  if (method == "POST" && path == "/api/events/clear") {
    ptClearStats();
    doc["ok"] = true;
    finish(doc, out);
    return;
  }
  if (method == "POST" && path == "/api/sniff") {
    const int seconds = constrain(queryInt(query, "s", 15), 1, 60);
    JsonObject root = doc.to<JsonObject>();
    root["version"] = MTR_VERSION;
    ptSniff((uint32_t)seconds * 1000, root);
    finish(doc, out);
    return;
  }
  if (path == "/api/wifi") {
    if (method == "POST") {
      JsonDocument in;
      if (deserializeJson(in, body)) {
        doc["error"] = "body must be JSON {ssid, pass, target}";
        finish(doc, out, 400);
        return;
      }
      const bool ok = mmiLinkConfigure(in["ssid"] | "", in["pass"] | "", in["target"] | "");
      doc["ok"] = ok;
      if (!ok) {
        doc["error"] = "target must be an IP address or blank";
      }
    }
    mmiLinkWriteStatusJson(doc["mmi"].to<JsonObject>());
    finish(doc, out);
    return;
  }
#endif
  doc["error"] = "not found";
  finish(doc, out, 404);
}
