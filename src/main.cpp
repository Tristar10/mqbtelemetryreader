#include <Arduino.h>
#include <ArduinoJson.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <soc/rtc_cntl_reg.h>
#if !ARDUINO_USB_MODE
#include <esp32-hal-tinyusb.h>
#endif

#include "crash_trace.h"
#include "config.h"
#include "espnow_rx.h"
#include "obd_can.h"
#include "api.h"
#include "mmi_link.h"
#include "power.h"
#include "uds_poll.h"
#include "pt_listen.h"
#include "rc_ble.h"
#include "selftest.h"
#include "simos.h"
#include "version.h"

static WebServer server(80);

static const char k_index_html[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>MQB Telemetry Reader</title>
<style>
body{font-family:system-ui,sans-serif;margin:16px;background:#111;color:#eee}
button{font-size:16px;padding:10px 14px;margin:4px 4px 12px 0;border-radius:8px;border:0;background:#2d6cdf;color:#fff}
table{border-collapse:collapse;width:100%;max-width:480px}td{padding:6px;border-bottom:1px solid #333}
td:last-child{text-align:right;font-variant-numeric:tabular-nums}
pre{white-space:pre-wrap;word-break:break-all;background:#1c1c1c;padding:8px;border-radius:8px;font-size:12px}
.muted{color:#999}
input{font-size:16px;padding:8px;margin:4px 0;width:100%;max-width:320px;box-sizing:border-box;border-radius:6px;border:1px solid #444;background:#1c1c1c;color:#eee}
</style></head><body>
<h2>MQB Telemetry Reader <span class="muted" id="ver"></span></h2>
<button id="live">Start live</button><button id="probe">Run probe</button><button id="selftest">Bench self-test</button><button id="sniff">Listen 15 s</button><button id="stat">Status</button>
<div id="status" class="muted"></div>
<table id="values"></table>
<pre id="out"></pre>
<details id="wifibox"><summary>Cockpit (MMI hotspot)</summary>
<p class="muted">Same hotspot OpenHaldex joins. Leave target blank in the car.</p>
<input id="ssid" placeholder="Hotspot SSID"><br><input id="pass" type="password" placeholder="Password"><br>
<input id="target" placeholder="Bench target IP (optional)"><br><button id="savewifi">Save and join</button>
</details>
<script>
const $=id=>document.getElementById(id);
let timer=null;
let pt=false;
fetch('/api/status').then(r=>r.json()).then(j=>{
  $('ver').textContent='v'+j.version+(j.mode==='pt'?' - powertrain tap (listen-only)':' - OBD polling');
  pt=j.mode==='pt';
  if(pt){$('probe').style.display='none';$('selftest').style.display='none';}
});
const units={rpm:'rpm',timing:'deg',map:'kPa',ambient:'kPa',torque:'Nm',pedal:'%',iat:'C',boost_kpa:'kPa',boost_psi:'psi'};
async function tick(){
  try{
    if(pt){
      const j=await (await fetch('/api/live')).json();
      $('status').textContent='Frames received: '+j.frames;
      $('values').innerHTML=Object.entries(j.values).map(([k,v])=>
        `<tr><td>${k}</td><td>${v.toFixed(2)}</td><td class="muted">${j.ageMs[k]} ms ago</td></tr>`).join('');
    }else{
      const j=await (await fetch('/api/read')).json();
      $('status').textContent=(j.ok?'OK':'Error: '+(j.error||j.nrc))+' - '+j.ms+' ms';
      if(j.values){$('values').innerHTML=Object.entries(j.values).map(([k,v])=>
        `<tr><td>${k}</td><td>${v.toFixed(2)} ${units[k]||''}</td></tr>`).join('');}
    }
  }catch(e){$('status').textContent='Request failed';}
  if(timer)timer=setTimeout(tick,pt?200:100);
}
$('live').onclick=()=>{if(timer){clearTimeout(timer);timer=null;$('live').textContent='Start live';}
  else{timer=setTimeout(tick,0);$('live').textContent='Stop live';}};
$('probe').onclick=async()=>{
  if(timer){clearTimeout(timer);timer=null;$('live').textContent='Start live';}
  $('out').textContent='Running probe (up to ~10 s)...';
  const j=await (await fetch('/api/probe',{method:'POST'})).json();
  $('out').textContent=JSON.stringify(j,null,2);
};
$('selftest').onclick=async()=>{
  if(timer){clearTimeout(timer);timer=null;$('live').textContent='Start live';}
  $('out').textContent='Running self-test (needs CANHA-CANHB and CANLA-CANLB jumpers)...';
  const j=await (await fetch('/api/selftest',{method:'POST'})).json();
  $('out').textContent=JSON.stringify(j,null,2);
};
$('stat').onclick=async()=>{
  const j=await (await fetch('/api/status')).json();
  $('out').textContent=JSON.stringify(j,null,2);
};
$('savewifi').onclick=async()=>{
  const b=JSON.stringify({ssid:$('ssid').value,pass:$('pass').value,target:$('target').value});
  const j=await (await fetch('/api/wifi',{method:'POST',body:b})).json();
  $('out').textContent=JSON.stringify(j,null,2);
};
$('sniff').onclick=async()=>{
  if(timer){clearTimeout(timer);timer=null;$('live').textContent='Start live';}
  $('out').textContent='Listening silently for 15 s...';
  const j=await (await fetch('/api/sniff?s=15',{method:'POST'})).json();
  $('out').textContent=JSON.stringify(j,null,2);
};
</script></body></html>)HTML";

static void sendJson(JsonDocument& doc) {
  String body;
  serializeJson(doc, body);
  server.send(200, "application/json", body);
}

static void handleStatus() {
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
  sendJson(doc);
}

static void handleWifi() {
  ApiResponse r;
  apiDispatch("POST", "/api/wifi", "", server.arg("plain"), r);
  server.send(r.code, r.type, r.body);
}

static void handleLive() {
  JsonDocument doc;
  ptWriteLiveJson(doc.to<JsonObject>());
  sendJson(doc);
}

#if ENABLE_OBD_POLLING
static void handleRead() {
  JsonDocument doc;
  simosReadLive(doc.to<JsonObject>());
  sendJson(doc);
}

static void handleProbe() {
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  root["version"] = MTR_VERSION;
  obdCanRestart();  // start from clean error counters
  obdCanWriteStatusJson(root["can"].to<JsonObject>());
  simosProbe(root);
  obdCanWriteStatusJson(root["canAfter"].to<JsonObject>());

  String body;
  serializeJson(doc, body);
  Serial.println(body);
  server.send(200, "application/json", body);
}

static void handleSelftest() {
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  root["version"] = MTR_VERSION;
  obdCanRestart();
  selftestRun(root);
  obdCanWriteStatusJson(root["can"].to<JsonObject>());
  sendJson(doc);
}

#endif  // ENABLE_OBD_POLLING

static void handleSniff() {
  uint32_t seconds = 15;
  if (server.hasArg("s")) {
    seconds = constrain(server.arg("s").toInt(), 1, 60);
  }
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  root["version"] = MTR_VERSION;
#if ENABLE_OBD_POLLING
  obdCanSniff(seconds * 1000, root);
#else
  ptSniff(seconds * 1000, root);
#endif
  sendJson(doc);
}

void setup() {
  crashTraceInit();
  // Large allocations to PSRAM, keep internal RAM for Wi-Fi/BLE controllers.
  heap_caps_malloc_extmem_enable(256);
#if !ENABLE_OBD_POLLING
  powerInit();
#endif
  Serial.begin(115200);
  delay(300);
  Serial.printf("\nMQB Telemetry Reader v%s\n", MTR_VERSION);

  if (obdCanInit()) {
    Serial.println((ENABLE_OBD_POLLING || OBD_ON_B) ? "CAN started on B: OBD polling (500 kbit/s)"
                                                    : "CAN started on B: powertrain tap, LISTEN-ONLY (500 kbit/s)");
  } else {
    Serial.println("OBD CAN init FAILED");
  }

  selftestParkChannelB();
#if !ENABLE_OBD_POLLING
  // BLE before Wi-Fi (OpenHaldex lesson: BLE reserves its radio memory first).
  rcBleInit();
#if !OBD_ON_B
  ptSetFrameHook(rcBleOnCanFrame);
  ptListenStart();
#endif
  udsPollStart();  // OBD port: TWAI (B) or MCP2515 (A), after the boot-time park
#endif

  // Arduino's default is modem sleep, re-applied at every STA start. Set the
  // default before the radio starts so it never turns on (espnow_rx.cpp also
  // enforces it while joined).
  WiFi.setSleep(WIFI_PS_NONE);
#if ENABLE_WEB_AP
  // AP for the test page; STA side carries ESP-NOW and the MMI link.
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.printf("AP %s ready at %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
#else
  WiFi.mode(WIFI_STA);  // no AP: app over BLE, diagnostics over USB serial
#endif
#if !ENABLE_OBD_POLLING
  espnowRxStart();
  mmiLinkInit();
#endif

#if ENABLE_WEB_AP
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", k_index_html); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/live", HTTP_GET, handleLive);
#if ENABLE_OBD_POLLING
  server.on("/api/read", HTTP_GET, handleRead);
  server.on("/api/probe", HTTP_POST, handleProbe);
  server.on("/api/selftest", HTTP_POST, handleSelftest);
#endif
  server.on("/api/sniff", HTTP_POST, handleSniff);
#if !ENABLE_OBD_POLLING
  server.on("/api/wifi", HTTP_POST, handleWifi);
#endif
  server.begin();
#endif
#if !ENABLE_OBD_POLLING
  powerStart();
#endif
}

// Flasher support: scripts/flash.py writes this line on USB serial and the board
// reboots straight into the ROM download mode, so no BOOT/RESET buttons.
// Also: "API <METHOD> <path[?query]> [json body]" runs the JSON API and prints
// "API-RESP <code> <json>" (USB diagnostics now that there is no web page), and
// "CSV OFF" / "CSV ON" pauses the 10 Hz value lines.
static bool g_csv = true;

static void runSerialApi(const char* line) {
  String l(line + 4);
  const int sp1 = l.indexOf(' ');
  if (sp1 < 0) {
    Serial.println("API-RESP 400 {\"error\":\"usage: API GET /api/status\"}");
    return;
  }
  const String method = l.substring(0, sp1);
  String rest = l.substring(sp1 + 1);
  const int sp2 = rest.indexOf(' ');
  const String target = sp2 >= 0 ? rest.substring(0, sp2) : rest;
  const String body = sp2 >= 0 ? rest.substring(sp2 + 1) : String();
  const int q = target.indexOf('?');
  ApiResponse r;
  apiDispatch(method, q >= 0 ? target.substring(0, q) : target, q >= 0 ? target.substring(q + 1) : String(), body, r);
  Serial.printf("API-RESP %d ", r.code);
  Serial.println(r.body);
}

static void handleSerialCommands() {
  static char buf[2048];
  static size_t len = 0;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      buf[len] = 0;
      if (strcmp(buf, "MTR-BOOTLOADER") == 0) {
        Serial.println("rebooting to download mode");
        Serial.flush();
        delay(50);
#if !ARDUINO_USB_MODE
        usb_persist_restart(RESTART_BOOTLOADER);  // native USB (TinyUSB) build
#else
        REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
        esp_restart();
#endif
      } else if (strncmp(buf, "API ", 4) == 0) {
        runSerialApi(buf);
      } else if (strcmp(buf, "CSV OFF") == 0) {
        g_csv = false;
      } else if (strcmp(buf, "CSV ON") == 0) {
        g_csv = true;
      }
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else {
      len = 0;
    }
  }
}

#if OBD_ON_B
// Values OpenHaldex already decodes on the chassis bus (OHT1 over ESP-NOW,
// layouts in OpenHaldex-S3 docs/RACECHRONO_BLE.md) go into the value store
// instead of being polled over OBD. Temperatures: byte 0 = not read yet.
static void injectOpenHaldex() {
  static uint32_t last = 0;
  if (millis() - last < 50) {
    return;
  }
  last = millis();
  uint8_t p[8];
  if (espnowRxGet(0xFFFF0001, p, 200)) {
    ptInject("speed_kmh", ((p[0] << 8) | p[1]) / 100.0f);
    ptInject("rpm", (float)((p[2] << 8) | p[3]));
    ptInject("pedal_pct", p[4] * 100.0f / 255.0f);
  }
  if (espnowRxGet(0xFFFF0004, p, 200)) {
    const char* keys[3] = {"coolant_c", "oil_temp_c", "iat_c"};
    for (int i = 0; i < 3; i++) {
      if (p[i] != 0) {
        ptInject(keys[i], p[i] - 40.0f);
      }
    }
  }
}
#endif

void loop() {
#if ENABLE_WEB_AP
  server.handleClient();
#endif
  handleSerialCommands();
#if !ENABLE_OBD_POLLING
  espnowRxTick();
#if OBD_ON_B
  injectOpenHaldex();
#endif
  mmiLinkTick();
  // CSV of decoded values on USB serial at 10 Hz.
  static uint32_t last_print = 0;
  if (g_csv && millis() - last_print >= 100) {
    last_print = millis();
    ptPrintSerialLine();
  }
#endif
  delay(1);
}
