#include "uds_poll.h"

#include <Preferences.h>
#include <SPI.h>
#include <math.h>

#include "config.h"
#if !OBD_ON_B
#include <mcp2515.h>
#endif

#include "config.h"
#include "pt_listen.h"
#include "rc_ble.h"

#if OBD_ON_B
#include <driver/twai.h>
#include <esp_sleep.h>
#endif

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
//
// OBD_ON_B (no powertrain tap): the OBD port is on channel B and the ESP32's
// TWAI controller sends the requests (single-shot, so an unanswered frame is
// not retried). Every engine value is polled and pushed into the pt_listen
// store (ptInject) so RaceChrono, the app and the cockpit see the same keys as
// with the tap. "ECU answers" counts as ignition on. DIDs the ECU rejects
// three times are dropped from the schedule.

namespace {

#if !OBD_ON_B
MCP2515 g_mcp(MCP2515_CS_PIN, 10000000, &SPI);
#endif
SemaphoreHandle_t g_bus_lock = nullptr;  // poll task vs API requests (read/scan)

struct PollDid {
  uint8_t ecu;      // 0 engine (0x7E0/0x7E8), 1 gearbox (0x7E1/0x7E9)
  uint16_t did;
  const char* key;  // uds store key (k_keys) or pt_listen key (ptInject)
  uint8_t len;      // data bytes
  bool sign;
  float scale;
  float offset;
};
// clang-format off
const PollDid k_dids[] = {
  // ecu did     key            len sign  scale                    offset
  {0, 0x2004, "timing_deg",     2, true,  0.01f,                   0.0f},   // 0
  {0, 0x200A, "knock1_deg",     2, true,  0.01f,                   0.0f},   // 1
  {0, 0x200B, "knock2_deg",     2, true,  0.01f,                   0.0f},   // 2
  {0, 0x200C, "knock3_deg",     2, true,  0.01f,                   0.0f},   // 3
  {0, 0x200D, "knock4_deg",     2, true,  0.01f,                   0.0f},   // 4
  {0, 0x39C0, "map_kpa",        2, false, 0.1f,                    0.0f},   // 5  absolute
  {0, 0x437C, "torque_nm",      2, true,  0.1f,                    0.0f},   // 6
  {0, 0x13CA, "ambient_kpa",    2, false, 1.0f / 120.60176665439f, 0.0f},   // 7
  // DQ381 TCU (0GC300013N), 0x3809 = selector lever (user, 2026-12-01):
  // 0 P, 1 R, 2 N, 3 D, 5 S, 6 Tiptronic, 9 between positions. Stored as
  // ge_selector in GE_Fahrstufe codes (5 P 6 R 7 N 8 D 9 S 14 Tip 0 between)
  // so the app shows it like the tap did. 0x3808 = 8 - this (mirror).
  {1, 0x3809, "ge_selector",    1, false, 1.0f,                    0.0f},   // 8
  // 0x3816 = engaged gear + 1 (drive 2026-12-01, rpm/speed per value:
  // 2 -> 124, 3 -> 76, 4 -> 48.5, 5 -> 34.4, 6 -> 26.4 rpm per km/h = gears 1-5).
  // 0 in P/N. Raw 1 assumed reverse (unconfirmed). Stored as GE_Zielgang codes:
  // 0 P/N, 1-7, 8 R.
  {1, 0x3816, "gear",           1, false, 1.0f,                    0.0f},   // 9
};
// clang-format on
constexpr size_t k_did_count = sizeof(k_dids) / sizeof(k_dids[0]);
constexpr int8_t k_map_index = 5;
constexpr int8_t ROT = -1;  // next entry of k_rotation
#if OBD_ON_B
// rpm, pedal, temperatures come from OpenHaldex (ESP-NOW), not polled.
// 13 slots at ~65 answers/s (~200 ms per pass): MAP 6 (~30 Hz, boost for the
// cockpit), timing 3 (~15 Hz), gear / selector / torque / rotation 1 each (~5 Hz).
// Rotation: each knock cylinder twice per 9 (~1.1 Hz), ambient once (~0.6 Hz).
const int8_t k_sequence[] = {5, 0, 5, 9, 5, 0, 5, 8, 5, 0, 5, 6, ROT};
const int8_t k_rotation[] = {1, 2, 3, 4, 1, 2, 3, 4, 7};
#else
// Tap supplies the rest: timing every other request, each knock cylinder every 8th.
const int8_t k_sequence[] = {0, 1, 0, 2, 0, 3, 0, 4};
const int8_t k_rotation[] = {1};
#endif
uint8_t g_rejects[k_did_count];  // negative answers per DID; 3 = dropped
// Keys kept in this module's store (the rest go to pt_listen).
const char* const k_keys[] = {"timing_deg", "knock1_deg", "knock2_deg", "knock3_deg", "knock4_deg",
                              "map_kpa", "ambient_kpa"};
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
uint32_t g_fails_in_row = 0;
uint32_t g_foreign = 0;  // answers to someone else's requests
// Polling speed by Bluetooth load (index: bit 0 app, bit 1 RaceChrono
// subscribed), to check that Bluetooth doesn't slow the polling. Only time
// spent polling an answering ECU counts.
struct RateBucket {
  uint32_t ms;
  uint32_t answers;
  uint32_t misses;
};
RateBucket g_rates[4] = {};
// Target of the request in flight (set under g_bus_lock): engine or gearbox.
uint32_t g_tx_id = ECU_REQUEST_ID;
uint32_t g_rx_id = ECU_RESPONSE_ID;

void target(uint8_t ecu) {
  g_tx_id = ecu ? TCU_REQUEST_ID : ECU_REQUEST_ID;
  g_rx_id = ecu ? TCU_RESPONSE_ID : ECU_RESPONSE_ID;
}

int keyIndex(const char* key) {
  for (size_t i = 0; i < k_key_count; i++) {
    if (strcmp(k_keys[i], key) == 0) {
      return (int)i;
    }
  }
  return -1;
}

#if OBD_ON_B
bool mcpStart() { return true; }  // TWAI is installed by obdCanInit()

// Every frame seen on the OBD bus (diagnostics: who talks while parked).
uint32_t g_rx_all = 0;
uint16_t g_rx_ids[8] = {};
uint8_t g_rx_id_n = 0;
uint32_t g_rx_last_ms = 0;
// Last frame that could mean someone else woke the car: not the gateway's 0x010
// keep-alive and not an ECU reply (0x7E8-0x7EF) -- late replies to our own last
// requests used to pull us straight back out of standby.
uint32_t g_others_ms = 0;
void noteRx(const twai_message_t& m) {
  g_rx_all++;
  g_rx_last_ms = millis();
  if (m.identifier != 0x010 && !(m.identifier >= 0x7E8 && m.identifier <= 0x7EF)) {
    g_others_ms = g_rx_last_ms ? g_rx_last_ms : 1;
  }
  for (uint8_t i = 0; i < g_rx_id_n; i++) {
    if (g_rx_ids[i] == (uint16_t)m.identifier) {
      return;
    }
  }
  if (g_rx_id_n < 8) {
    g_rx_ids[g_rx_id_n++] = (uint16_t)m.identifier;
  }
}

void drain() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    noteRx(m);
  }
}

void recoverBus() {
  twai_status_info_t st = {};
  if (twai_get_status_info(&st) != ESP_OK) {
    return;
  }
  if (st.state == TWAI_STATE_BUS_OFF) {
    twai_initiate_recovery();
  } else if (st.state == TWAI_STATE_STOPPED) {
    twai_start();
  }
}

bool sendFrame(const uint8_t* data, uint8_t len) {
  twai_message_t m = {};
  m.identifier = g_tx_id;
  m.data_length_code = 8;
  m.ss = 1;  // single shot: nobody ACKs (car asleep) -> dropped, not retried
  memset(m.data, ISOTP_PAD, 8);
  memcpy(m.data, data, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(20)) != ESP_OK) {
    g_tx_fail++;
    recoverBus();
    return false;
  }
  return true;
}

struct can_frame {
  uint32_t can_id;
  uint8_t can_dlc;
  uint8_t data[8];
};

bool recvFrame(struct can_frame& f, uint32_t deadline) {
  for (;;) {
    const int32_t left = (int32_t)(deadline - millis());
    if (left <= 0) {
      return false;
    }
    twai_message_t m;
    if (twai_receive(&m, pdMS_TO_TICKS(left)) != ESP_OK) {
      return false;
    }
    noteRx(m);
    if (!m.extd && !m.rtr && m.identifier == g_rx_id && m.data_length_code >= 1) {
      f.can_id = m.identifier;
      f.can_dlc = m.data_length_code;
      memcpy(f.data, m.data, 8);
      return true;
    }
  }
}

#else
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
    g_mcp.setFilter(f, false, f == MCP2515::RXF1 ? TCU_RESPONSE_ID : ECU_RESPONSE_ID);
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
  f.can_id = g_tx_id;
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
      if (f.can_id == g_rx_id && f.can_dlc >= 1) {
        return true;
      }
      continue;
    }
    delay(1);
  }
  return false;
}

#endif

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
    // Another tester on the OBD port (seen: mode 01 traffic answered on 0x7E9):
    // only an answer to our service counts.
    if (len == 0 || (resp[0] != (uint8_t)(req[0] + 0x40) && !(len >= 2 && resp[0] == 0x7F && resp[1] == req[0]))) {
      g_foreign++;
      continue;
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
#if OBD_ON_B
  return ptGet("kl15", v, 2000);  // set while the ECU answers
#else
  if (ptGet("kl15", v, 2000)) {
    return v > 0.5f;
  }
  return ptGet("rpm", v, 2000);  // fallback: engine frames only exist with ignition on
#endif
}

void store(const char* key, float v) {
  const int i = keyIndex(key);
  if (i < 0) {
    ptInject(key, v);
    return;
  }
  portENTER_CRITICAL(&g_mux);
  g_values[i] = v;
  g_value_ms[i] = millis();
  portEXIT_CRITICAL(&g_mux);
}

void derive() {
  float map_kpa;
  float amb_kpa;
  if (!udsGet("map_kpa", map_kpa, 500)) {
    return;
  }
  ptInject("boost_abs_bar", map_kpa / 100.0f);
  if (udsGet("ambient_kpa", amb_kpa, 30000)) {
    ptInject("map_rel_mbar", max(0.0f, (amb_kpa - map_kpa) * 10.0f));  // vacuum, like MO_rel_Saugrohrdruck
    ptInject("ambient_ratio", amb_kpa / 101.325f);
  }
}

float decodeDid(const PollDid& d, const uint8_t* p) {
  int32_t raw;
  if (d.len == 1) {
    raw = d.sign ? (int32_t)(int8_t)p[0] : (int32_t)p[0];
  } else {
    const uint16_t u = ((uint16_t)p[0] << 8) | p[1];
    raw = d.sign ? (int32_t)(int16_t)u : (int32_t)u;
  }
  return raw * d.scale + d.offset;
}

int nextIndex(size_t& step, size_t& rot) {
  constexpr size_t n = sizeof(k_sequence) / sizeof(k_sequence[0]);
  constexpr size_t r = sizeof(k_rotation) / sizeof(k_rotation[0]);
  for (size_t tries = 0; tries < n + r; tries++) {
    int idx = k_sequence[step];
    step = (step + 1) % n;
    if (idx == ROT) {
      idx = k_rotation[rot];
      rot = (rot + 1) % r;
    }
    if (g_rejects[idx] < 3) {
      return idx;
    }
  }
  return 0;
}

#if OBD_ON_B
// Parked standby. Our requests wake the car's gateway, which then sends 0x010 on
// the OBD port twice a second -- that kept the gateway awake and woke this board
// straight out of deep sleep. So once the ECU has been silent for a while, stop
// asking. Resume when the engine turns (OpenHaldex rpm) or someone else talks on
// the OBD port (anything but 0x010). After a CAN wake from deep sleep, start in
// standby for the same reason.
constexpr uint32_t k_standby_after_ms = 15000;
// Traffic only counts if it starts >1 s after entering standby (stragglers from
// our own last requests). After 3 resumes on traffic that never got an ECU answer,
// traffic is ignored until the engine turns or the ECU answers again.
constexpr uint32_t k_standby_settle_ms = 1000;
constexpr uint8_t k_max_false_wakes = 3;
bool g_standby = false;
uint32_t g_resume_ms = 0;
uint32_t g_standby_ms = 0;
uint8_t g_false_wakes = 0;

void updateStandby() {
  const uint32_t now = millis();
  float rpm;
  const bool engine = ptGet("rpm", rpm, 2000) && rpm > 50.0f;
  const bool answered = g_last_answer_ms && (int32_t)(g_last_answer_ms - g_resume_ms) > 0;
  if (engine || answered) {
    g_false_wakes = 0;
  }
  if (g_standby) {
    const bool others = g_false_wakes < k_max_false_wakes && g_others_ms &&
                        (int32_t)(g_others_ms - g_standby_ms) > (int32_t)k_standby_settle_ms &&
                        now - g_others_ms < 3000;
    if (engine || others) {
      g_standby = false;
      g_resume_ms = now;
      g_fails_in_row = 0;
      Serial.printf("[uds] standby off (%s)\n", engine ? "engine turning" : "OBD traffic");
    }
    return;
  }
  const uint32_t last = answered ? g_last_answer_ms : g_resume_ms;
  if (!engine && now - last > k_standby_after_ms) {
    g_standby = true;
    g_standby_ms = now;
    if (!answered && g_false_wakes < 255) {
      g_false_wakes++;
    }
    Serial.println("[uds] ECU silent, standby (no requests until the engine turns or the OBD port talks)");
  }
}
#endif

void pollTask(void*) {
  size_t step = 0;
  size_t rot = 0;
  for (;;) {
#if OBD_ON_B
    updateStandby();
    const bool gated = !g_enabled || g_parked || !g_mcp_ok || g_standby;  // ignition = ECU answering
#else
    const bool gated = !g_enabled || g_parked || !g_mcp_ok || !ignitionOn();
#endif
    if (gated) {
#if OBD_ON_B
      if (!g_parked && g_mcp_ok) {
        xSemaphoreTake(g_bus_lock, portMAX_DELAY);
        drain();  // keep counting bus traffic while not polling
        xSemaphoreGive(g_bus_lock);
      }
#endif
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    const uint32_t round_ms = millis();
    const uint8_t load = (rcBleAppSubscribed() ? 1 : 0) | (rcBleRaceChronoSubscribed() ? 2 : 0);
    bool answered = false;
    const int idx = nextIndex(step, rot);
    const PollDid& p = k_dids[idx];
    const uint8_t req[3] = {0x22, (uint8_t)(p.did >> 8), (uint8_t)p.did};
    uint8_t resp[16];
    xSemaphoreTake(g_bus_lock, portMAX_DELAY);
    target(p.ecu);
    const size_t n = udsRequest(req, 3, resp, sizeof(resp), 100);
    xSemaphoreGive(g_bus_lock);
    if (n >= (size_t)(3 + p.len) && resp[0] == 0x62 && resp[1] == req[1] && resp[2] == req[2]) {
      answered = true;
      float value = decodeDid(p, resp + 3);
      if (idx == 8) {
        static const float k_fahrstufe[10] = {5, 6, 7, 8, 0, 9, 14, 0, 0, 0};
        const int raw = (int)value;
        value = raw >= 0 && raw < 10 ? k_fahrstufe[raw] : 0.0f;
      } else if (idx == 9) {
        const int raw = (int)value;
        value = raw >= 2 && raw <= 8 ? raw - 1 : raw == 1 ? 8.0f : 0.0f;
      }
      store(p.key, value);
#if OBD_ON_B
      if (p.ecu == 0) {
        ptInject("kl15", 1.0f);
      }
      ptNoteFrame();
      if (idx == k_map_index) {
        derive();
      }
#endif
      g_fails_in_row = 0;
      vTaskDelay(pdMS_TO_TICKS(2));
    } else if (n >= 3 && resp[0] == 0x7F) {
      // ECU awake but doesn't support this DID.
      if (g_rejects[idx] < 3 && ++g_rejects[idx] == 3) {
        Serial.printf("[uds] DID 0x%04X rejected (NRC 0x%02X), dropped\n", p.did, resp[2]);
      }
      g_fails_in_row = 0;
      vTaskDelay(pdMS_TO_TICKS(2));
    } else {
      // Not wired / ECU asleep: back off to ~1 request/s, then every 5 s.
      g_fails_in_row++;
      vTaskDelay(pdMS_TO_TICKS(g_fails_in_row > 60 ? 5000 : g_fails_in_row > 5 ? 1000 : 20));
    }
    if (g_fails_in_row <= 5) {
      g_rates[load].ms += millis() - round_ms;
      (answered ? g_rates[load].answers : g_rates[load].misses)++;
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
#if OBD_ON_B
  g_resume_ms = millis();
  g_standby = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0;
  g_standby_ms = millis();
#endif
  Serial.printf("[uds] %s %s, polling %s\n", OBD_ON_B ? "TWAI (B)" : "MCP2515 (A)", g_mcp_ok ? "ready" : "FAILED",
                g_enabled ? "on" : "off");
  // Above rcBle (2), so Bluetooth notifications never delay a request.
  xTaskCreatePinnedToCore(pollTask, "udsPoll", 4096, nullptr, 3, nullptr, 1);
#endif
}

void udsPollPark() {
  g_parked = true;
  if (g_bus_lock) {
    xSemaphoreTake(g_bus_lock, pdMS_TO_TICKS(300));
  }
#if !OBD_ON_B
  if (g_mcp_ok) {
    g_mcp.setSleepMode();
  }
#endif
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
  out["port"] = OBD_ON_B ? "B (TWAI)" : "A (MCP2515)";
  out["mcp2515"] = g_mcp_ok;  // transport ready (name kept for the app)
#if OBD_ON_B
  out["polling"] = g_enabled && g_mcp_ok && !g_parked && !g_standby;
#else
  out["polling"] = g_enabled && g_mcp_ok && !g_parked && ignitionOn();
#endif
  out["ecuAnswering"] = ignitionOn();
  out["failsInRow"] = g_fails_in_row;
  out["foreignAnswers"] = g_foreign;
  JsonArray dropped = out["droppedDids"].to<JsonArray>();
  for (size_t i = 0; i < k_did_count; i++) {
    if (g_rejects[i] >= 3) {
      char b[8];
      snprintf(b, sizeof(b), "0x%04X", k_dids[i].did);
      dropped.add(b);
    }
  }
  out["requests"] = g_requests;
  out["answers"] = g_answers;
  out["timeouts"] = g_timeouts;
  out["negative"] = g_negative;
  out["lastNrc"] = g_last_nrc;
  out["txFail"] = g_tx_fail;
  out["rttMs"] = g_last_rtt;
  static const char* const k_rate_names[4] = {"noApp", "app", "raceChrono", "appAndRaceChrono"};
  for (int i = 0; i < 4; i++) {
    const RateBucket b = g_rates[i];
    JsonObject r = out["rates"][k_rate_names[i]].to<JsonObject>();
    r["seconds"] = b.ms / 1000;
    r["answersPerS"] = b.ms ? roundf(b.answers * 10000.0f / b.ms) / 10.0f : 0.0f;
    r["misses"] = b.misses;
  }
  out["lastAnswerAgeMs"] = g_last_answer_ms ? millis() - g_last_answer_ms : 0;
#if OBD_ON_B
  out["standby"] = g_standby;
  out["falseWakes"] = g_false_wakes;
  out["busFrames"] = g_rx_all;
  out["busLastAgeMs"] = g_rx_last_ms ? millis() - g_rx_last_ms : 0;
  JsonArray ids = out["busIds"].to<JsonArray>();
  for (uint8_t i = 0; i < g_rx_id_n; i++) {
    char b[8];
    snprintf(b, sizeof(b), "0x%03X", g_rx_ids[i]);
    ids.add(b);
  }
#endif
}

static void hexInto(String& s, const uint8_t* d, size_t n) {
  char b[4];
  for (size_t i = 0; i < n; i++) {
    snprintf(b, sizeof(b), i ? " %02X" : "%02X", d[i]);
    s += b;
  }
}

void udsReadDid(uint8_t ecu, uint16_t did, JsonObject out) {
  char buf[8];
  snprintf(buf, sizeof(buf), "0x%04X", did);
  out["did"] = buf;
  if (!g_mcp_ok) {
    out["error"] = "mcp2515_not_ready";
    return;
  }
  const uint8_t req[3] = {0x22, (uint8_t)(did >> 8), (uint8_t)did};
  uint8_t resp[64];
  out["ecu"] = ecu ? "gearbox" : "engine";
  xSemaphoreTake(g_bus_lock, portMAX_DELAY);
  target(ecu);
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

void udsReadMany(uint8_t ecu, const String& list, JsonObject out) {
  if (!g_mcp_ok) {
    out["error"] = "not_ready";
    return;
  }
  out["t"] = millis();
  JsonObject v = out["v"].to<JsonObject>();
  uint32_t timeouts = 0;
  uint32_t silent = 0;
  int at = 0;
  while (at < (int)list.length()) {
    int comma = list.indexOf(',', at);
    if (comma < 0) {
      comma = list.length();
    }
    const uint16_t did = (uint16_t)strtoul(list.substring(at, comma).c_str(), nullptr, 16);
    at = comma + 1;
    const uint8_t req[3] = {0x22, (uint8_t)(did >> 8), (uint8_t)did};
    uint8_t resp[64];
    xSemaphoreTake(g_bus_lock, portMAX_DELAY);
    target(ecu);
    const size_t n = udsRequest(req, 3, resp, sizeof(resp), 40);
    xSemaphoreGive(g_bus_lock);
    if (n >= 3 && resp[0] == 0x62 && resp[1] == req[1] && resp[2] == req[2]) {
      char k[5];
      snprintf(k, sizeof(k), "%04X", did);
      String hex;
      hexInto(hex, resp + 3, n - 3);
      v[k] = hex;
    } else if (n == 0) {
      timeouts++;
      if (++silent >= 5) {  // controller asleep: don't hold the bus and the caller
        out["aborted"] = "not answering";
        break;
      }
      continue;
    }
    silent = 0;
  }
  out["timeouts"] = timeouts;
  out["ms"] = millis() - (uint32_t)out["t"];
}

void udsScan(uint8_t ecu, uint16_t from, uint16_t to, JsonObject out) {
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
  uint32_t answered = 0;
  for (uint32_t did = from; did <= to; did++) {
    const uint8_t req[3] = {0x22, (uint8_t)(did >> 8), (uint8_t)did};
    uint8_t resp[64];
    xSemaphoreTake(g_bus_lock, portMAX_DELAY);
    target(ecu);
    const size_t n = udsRequest(req, 3, resp, sizeof(resp), 30);
    xSemaphoreGive(g_bus_lock);
    if (n == 0) {
      // Some controllers (DQ381 TCU) ignore unsupported DIDs instead of
      // answering 7F 22 31: only give up if nothing at all answers.
      if (++timeouts > 40 && answered == 0) {
        out["error"] = "ECU not answering (OBD wired? ignition on?)";
        break;
      }
      continue;
    }
    answered++;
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
