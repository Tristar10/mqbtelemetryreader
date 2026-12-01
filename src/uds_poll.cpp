#include "uds_poll.h"

#include <Preferences.h>
#include <SPI.h>
#include <math.h>
#include <mcp2515.h>

#include "config.h"
#include "pt_listen.h"

// UDS polling of the engine ECU through the OBD port, on the T-2CAN's second
// channel (MCP2515, CANHA/CANLA/SGNDA). The powertrain tap on channel B stays
// listen-only. Single-frame ReadDataByIdentifier (0x22) requests to 0x7E0,
// answers from 0x7E8, one request in flight, only while ignition is on.
//
// The MCP2515 runs in one-shot mode: a frame nobody ACKs (OBD not wired, car
// asleep) is dropped instead of being retransmitted forever, the bus-flooding
// mistake from the first OBD attempt.
//
// DIDs (SimosTools Simos18 mode-22 list): 0x2004 ignition timing average,
// 0x200A-0x200D knock retard cylinders 1-4, all s16 / 100 degrees.

namespace {

MCP2515 g_mcp(MCP2515_CS_PIN, 10000000, &SPI);
SemaphoreHandle_t g_bus_lock = nullptr;  // poll task vs API requests (read/scan)

struct PollDid {
  uint16_t did;
  const char* key;
};
// Timing every other request, each knock cylinder every 8th.
const PollDid k_sequence[] = {
  {0x2004, "timing_deg"}, {0x200A, "knock1_deg"}, {0x2004, "timing_deg"}, {0x200B, "knock2_deg"},
  {0x2004, "timing_deg"}, {0x200C, "knock3_deg"}, {0x2004, "timing_deg"}, {0x200D, "knock4_deg"},
};
const char* const k_keys[] = {"timing_deg", "knock1_deg", "knock2_deg", "knock3_deg", "knock4_deg"};
constexpr size_t k_key_count = sizeof(k_keys) / sizeof(k_keys[0]);

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
float g_values[k_key_count];
uint32_t g_value_ms[k_key_count];

bool g_mcp_ok = false;
bool g_enabled = true;
volatile bool g_parked = false;
uint32_t g_requests = 0;
uint32_t g_answers = 0;
uint32_t g_timeouts = 0;
uint32_t g_negative = 0;
uint32_t g_tx_fail = 0;
uint32_t g_last_rtt = 0;
uint32_t g_last_answer_ms = 0;
uint8_t g_last_nrc = 0;

int keyIndex(const char* key) {
  for (size_t i = 0; i < k_key_count; i++) {
    if (strcmp(k_keys[i], key) == 0) {
      return (int)i;
    }
  }
  return -1;
}

bool mcpStart() {
  pinMode(MCP2515_RST_PIN, OUTPUT);
  digitalWrite(MCP2515_RST_PIN, LOW);
  delay(5);
  digitalWrite(MCP2515_RST_PIN, HIGH);
  delay(5);
  SPI.begin(MCP2515_SCLK_PIN, MCP2515_MISO_PIN, MCP2515_MOSI_PIN, MCP2515_CS_PIN);
  if (g_mcp.reset() != MCP2515::ERROR_OK || g_mcp.setBitrate(CAN_500KBPS, MCP_16MHZ) != MCP2515::ERROR_OK) {
    return false;
  }
  // Only the ECU's answers get in.
  g_mcp.setFilterMask(MCP2515::MASK0, false, 0x7FF);
  g_mcp.setFilterMask(MCP2515::MASK1, false, 0x7FF);
  const MCP2515::RXF filters[] = {MCP2515::RXF0, MCP2515::RXF1, MCP2515::RXF2,
                                  MCP2515::RXF3, MCP2515::RXF4, MCP2515::RXF5};
  for (MCP2515::RXF f : filters) {
    g_mcp.setFilter(f, false, ECU_RESPONSE_ID);
  }
  // autowp-mcp2515 setNormalOneShotMode() always returns ERROR_FAIL: it compares
  // CANSTAT.OPMOD (0xE0) against the OSM bit (0x08). Enter normal mode with the
  // checked call, then add the one-shot bit (the mode stays normal).
  if (g_mcp.setNormalMode() != MCP2515::ERROR_OK) {
    return false;
  }
  g_mcp.setNormalOneShotMode();
  return true;
}

void drain() {
  struct can_frame f;
  while (g_mcp.readMessage(&f) == MCP2515::ERROR_OK) {
  }
}

bool sendFrame(const uint8_t* data, uint8_t len) {
  struct can_frame f = {};
  f.can_id = ECU_REQUEST_ID;
  f.can_dlc = 8;
  memset(f.data, ISOTP_PAD, 8);
  memcpy(f.data, data, len);
  if (g_mcp.sendMessage(&f) != MCP2515::ERROR_OK) {
    g_tx_fail++;
    return false;
  }
  return true;
}

bool recvFrame(struct can_frame& f, uint32_t deadline) {
  while ((int32_t)(deadline - millis()) > 0) {
    if (g_mcp.readMessage(&f) == MCP2515::ERROR_OK) {
      if (f.can_id == ECU_RESPONSE_ID && f.can_dlc >= 1) {
        return true;
      }
      continue;
    }
    delay(1);
  }
  return false;
}

// One UDS request (single frame, <= 7 bytes); the answer may be multi-frame.
// Handles 0x78 response-pending. Returns the answer length, 0 on timeout.
size_t udsRequest(const uint8_t* req, uint8_t req_len, uint8_t* resp, size_t resp_max, uint32_t timeout_ms) {
  drain();
  uint8_t sf[8];
  sf[0] = req_len;
  memcpy(sf + 1, req, req_len);
  g_requests++;
  const uint32_t started = millis();
  if (!sendFrame(sf, req_len + 1)) {
    return 0;
  }
  uint32_t deadline = started + timeout_ms;
  for (;;) {
    struct can_frame f;
    if (!recvFrame(f, deadline)) {
      g_timeouts++;
      return 0;
    }
    const uint8_t pci = f.data[0] >> 4;
    size_t len = 0;
    if (pci == 0) {  // single frame
      len = min((size_t)(f.data[0] & 0x0F), min(resp_max, (size_t)7));
      memcpy(resp, f.data + 1, len);
    } else if (pci == 1) {  // first frame: ask for the rest, no gaps
      const size_t total = ((size_t)(f.data[0] & 0x0F) << 8) | f.data[1];
      size_t got = min((size_t)6, min(total, resp_max));
      memcpy(resp, f.data + 2, got);
      const uint8_t fc[3] = {0x30, 0x00, 0x00};
      sendFrame(fc, 3);
      uint8_t expect = 1;
      while (got < min(total, resp_max)) {
        if (!recvFrame(f, deadline) || (f.data[0] >> 4) != 2 || (f.data[0] & 0x0F) != expect) {
          g_timeouts++;
          return 0;
        }
        const size_t n = min((size_t)7, min(total, resp_max) - got);
        memcpy(resp + got, f.data + 1, n);
        got += n;
        expect = (expect + 1) & 0x0F;
      }
      len = got;
    } else {
      continue;  // stray flow control / consecutive frame
    }
    if (len >= 3 && resp[0] == 0x7F && resp[2] == 0x78) {
      deadline = millis() + 1000;  // response pending
      continue;
    }
    g_last_rtt = millis() - started;
    if (len >= 3 && resp[0] == 0x7F) {
      g_negative++;
      g_last_nrc = resp[2];
    } else {
      g_answers++;
      g_last_answer_ms = millis();
    }
    return len;
  }
}

bool ignitionOn() {
  float v;
  if (ptGet("kl15", v, 2000)) {
    return v > 0.5f;
  }
  return ptGet("rpm", v, 2000);  // fallback: engine frames only exist with ignition on
}

void pollTask(void*) {
  size_t step = 0;
  uint32_t fails_in_row = 0;
  for (;;) {
    if (!g_enabled || g_parked || !g_mcp_ok || !ignitionOn()) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    const PollDid& p = k_sequence[step];
    step = (step + 1) % (sizeof(k_sequence) / sizeof(k_sequence[0]));
    const uint8_t req[3] = {0x22, (uint8_t)(p.did >> 8), (uint8_t)p.did};
    uint8_t resp[16];
    xSemaphoreTake(g_bus_lock, portMAX_DELAY);
    const size_t n = udsRequest(req, 3, resp, sizeof(resp), 100);
    xSemaphoreGive(g_bus_lock);
    if (n >= 5 && resp[0] == 0x62 && resp[1] == req[1] && resp[2] == req[2]) {
      const float deg = (int16_t)((resp[3] << 8) | resp[4]) / 100.0f;
      const int i = keyIndex(p.key);
      portENTER_CRITICAL(&g_mux);
      g_values[i] = deg;
      g_value_ms[i] = millis();
      portEXIT_CRITICAL(&g_mux);
      fails_in_row = 0;
      vTaskDelay(pdMS_TO_TICKS(5));
    } else {
      // Not wired / ECU silent: back off so the OBD bus sees at most ~1 request/s.
      fails_in_row++;
      vTaskDelay(pdMS_TO_TICKS(fails_in_row > 5 ? 1000 : 20));
    }
  }
}

}  // namespace

void udsPollStart() {
#if ENABLE_UDS_POLL
  Preferences prefs;
  if (prefs.begin("mtr", true)) {
    g_enabled = prefs.getBool("udsOn", true);
    prefs.end();
  }
  g_bus_lock = xSemaphoreCreateMutex();
  g_mcp_ok = mcpStart();
  Serial.printf("[uds] MCP2515 %s, polling %s\n", g_mcp_ok ? "ready" : "FAILED", g_enabled ? "on" : "off");
  xTaskCreatePinnedToCore(pollTask, "udsPoll", 4096, nullptr, 2, nullptr, 1);
#endif
}

void udsPollPark() {
  g_parked = true;
  if (g_bus_lock) {
    xSemaphoreTake(g_bus_lock, pdMS_TO_TICKS(300));
  }
  if (g_mcp_ok) {
    g_mcp.setSleepMode();
  }
}

bool udsGet(const char* key, float& value, uint32_t maxAgeMs) {
  const int i = keyIndex(key);
  if (i < 0) {
    return false;
  }
  portENTER_CRITICAL(&g_mux);
  const bool fresh = g_value_ms[i] != 0 && millis() - g_value_ms[i] <= maxAgeMs;
  value = g_values[i];
  portEXIT_CRITICAL(&g_mux);
  return fresh;
}

void udsSetEnabled(bool on) {
  g_enabled = on;
  Preferences prefs;
  if (prefs.begin("mtr", false)) {
    prefs.putBool("udsOn", on);
    prefs.end();
  }
}

void udsWriteLiveJson(JsonObject out) {
  const uint32_t now = millis();
  for (size_t i = 0; i < k_key_count; i++) {
    float v;
    uint32_t t;
    portENTER_CRITICAL(&g_mux);
    v = g_values[i];
    t = g_value_ms[i];
    portEXIT_CRITICAL(&g_mux);
    if (t) {
      out["values"][k_keys[i]] = v;
      out["ageMs"][k_keys[i]] = now - t;
    }
  }
}

void udsWriteStatusJson(JsonObject out) {
  out["compiled"] = (bool)ENABLE_UDS_POLL;
  out["enabled"] = g_enabled;
  out["mcp2515"] = g_mcp_ok;
  out["polling"] = g_enabled && g_mcp_ok && !g_parked && ignitionOn();
  out["requests"] = g_requests;
  out["answers"] = g_answers;
  out["timeouts"] = g_timeouts;
  out["negative"] = g_negative;
  out["lastNrc"] = g_last_nrc;
  out["txFail"] = g_tx_fail;
  out["rttMs"] = g_last_rtt;
  out["lastAnswerAgeMs"] = g_last_answer_ms ? millis() - g_last_answer_ms : 0;
}

static void hexInto(String& s, const uint8_t* d, size_t n) {
  char b[4];
  for (size_t i = 0; i < n; i++) {
    snprintf(b, sizeof(b), i ? " %02X" : "%02X", d[i]);
    s += b;
  }
}

void udsReadDid(uint16_t did, JsonObject out) {
  char buf[8];
  snprintf(buf, sizeof(buf), "0x%04X", did);
  out["did"] = buf;
  if (!g_mcp_ok) {
    out["error"] = "mcp2515_not_ready";
    return;
  }
  const uint8_t req[3] = {0x22, (uint8_t)(did >> 8), (uint8_t)did};
  uint8_t resp[64];
  xSemaphoreTake(g_bus_lock, portMAX_DELAY);
  const size_t n = udsRequest(req, 3, resp, sizeof(resp), 200);
  xSemaphoreGive(g_bus_lock);
  if (n == 0) {
    out["error"] = "timeout";
    return;
  }
  String hex;
  hexInto(hex, resp, n);
  out["response"] = hex;
  out["ok"] = resp[0] == 0x62;
}

void udsScan(uint16_t from, uint16_t to, JsonObject out) {
  if (!g_mcp_ok) {
    out["error"] = "mcp2515_not_ready";
    return;
  }
  if (to < from || to - from > 1023) {
    out["error"] = "range must be from <= to, at most 1024 DIDs";
    return;
  }
  JsonArray found = out["found"].to<JsonArray>();
  uint32_t timeouts = 0;
  for (uint32_t did = from; did <= to; did++) {
    const uint8_t req[3] = {0x22, (uint8_t)(did >> 8), (uint8_t)did};
    uint8_t resp[64];
    xSemaphoreTake(g_bus_lock, portMAX_DELAY);
    const size_t n = udsRequest(req, 3, resp, sizeof(resp), 100);
    xSemaphoreGive(g_bus_lock);
    if (n == 0) {
      if (++timeouts > 20) {
        out["error"] = "ECU not answering (OBD wired? ignition on?)";
        break;
      }
      continue;
    }
    if (resp[0] == 0x62) {
      JsonObject o = found.add<JsonObject>();
      char b[8];
      snprintf(b, sizeof(b), "0x%04X", (unsigned)did);
      o["did"] = b;
      String hex;
      hexInto(hex, resp + 3, n - 3);
      o["data"] = hex;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  out["from"] = from;
  out["to"] = to;
  out["timeouts"] = timeouts;
}
