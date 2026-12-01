#include "pt_listen.h"

#include <driver/twai.h>
#include <math.h>
#include <string.h>

#include "dbc_common.h"

// Signal definitions copied from OpenHaldex-S3's VW MQB DBC table
// (src/functions/canview/vw_mqb_chassis_dbc.cpp). IDs still need confirming on
// the 8S TT powertrain bus with a capture.
struct pt_signal_t {
  const char* key;
  dbc_signal_t sig;
  // Raw values that mean "no reading": raw >= invalid_from (0 = none), and raw
  // == 0 when zero_invalid. Such frames don't update the value, so it goes stale.
  uint32_t invalid_from;
  bool zero_invalid;
  // Log every change of this value in the event ring (/api/events), so a test
  // in the car (shifting, ignition) is captured without anyone watching.
  bool track;
};

// clang-format off
static const pt_signal_t k_signals[] = {
  // key            id    name                      start len LE sign factor   offset  min   max      unit
  {"rpm",          {168,  "MO_Drehzahl_01",          48, 16, 1, 0, 0.25f,   0.0f,   0,    16383,   "rpm", -1}},
  {"torque_nm",    {167,  "MO_Mom_Ist_Summe",        22, 10, 1, 0, 1.0f,   -509.0f, -509, 509,     "Nm",  -1}},
  {"torque_req_nm",{167,  "MO_Mom_Soll_Roh",         12, 10, 1, 0, 1.0f,   -509.0f, -509, 509,     "Nm",  -1}},
  // Absolute charge pressure. OpenHaldex treats it the same way and shows
  // boost as (raw * 10 - 1000) mbar, clamped at 0.
  // Raw 0 with the engine off (an absolute pressure is never 0).
  {"boost_abs_bar",{263,  "MO_Ladedruck",            39,  9, 1, 0, 0.01f,   0.0f,   0,    5.1f,    "bar", -1}, 0, true},
  // 8S TT sends raw 248 (9.92 bar) constantly, engine off and idling: no
  // oil pressure sensor value on this car. Kept so a real value would show.
  {"oil_press_bar",{263,  "MO_Oeldruck",             16,  8, 1, 0, 0.04f,   0.0f,   0,    10,      "bar", -1}, 248, false},
  {"mo_actual_gear",{263, "MO_Istgang",               8,  4, 1, 0, 1.0f,    0.0f,   0,    15,      "",    -1}, 0, false, true},
  {"pedal_pct",    {289,  "MO_Fahrpedalrohwert_01",  12,  8, 1, 0, 0.4f,    0.0f,   0,    101.6f,  "%",   -1}},
  {"map_rel_mbar", {289,  "MO_rel_Saugrohrdruck",    30,  6, 1, 0, 18.0f,   0.0f,   0,    1116,    "mbar",-1}},
  {"iat_c",        {1600, "MO_Ansaugluft_Temp",       8,  8, 1, 0, 0.75f, -48.0f,  -48,   141.75f, "C",   -1}},
  {"oil_temp_c",   {1600, "MO_Oel_Temp",             16,  8, 1, 0, 1.0f,  -60.0f,  -60,   192,     "C",   -1}},
  {"coolant_c",    {1600, "MO_Kuehlmittel_Temp",     24,  8, 1, 0, 0.75f, -48.0f,  -48,   141.75f, "C",   -1}},
  // Gear (car test 2026-11-30, S tronic): MO_Istgang/MO_Sollgang stay 0 and
  // MO_Gangposition stays 14. The gearbox's Getriebe_11 carries it:
  //   GE_Fahrstufe (selector): 5 P, 6 R, 7 N, 8 D, 9 S, 0 briefly between positions
  //   GE_Zielgang (gear):      0 in P/N, 1-7 forward, 8 = reverse
  // Only gear 1 seen so far (standing); 2-7 assumed 2-7.
  {"ge_selector",  {173,  "GE_Fahrstufe",            42,  4, 1, 0, 1.0f,    0.0f,   0,    15,      "",    -1}, 0, false, true},  // 5 P 6 R 7 N 8 D 9 S
  {"gear",         {173,  "GE_Zielgang",             60,  4, 1, 0, 1.0f,    0.0f,   0,    15,      "",    -1}, 0, false, true},
  {"mo_target_gear",{263, "MO_Sollgang",             12,  4, 1, 0, 1.0f,    0.0f,   0,    15,      "",    -1}, 0, false, true},
  {"mo_gear_pos",  {958,  "MO_Gangposition",         20,  4, 1, 0, 1.0f,    0.0f,   0,    15,      "",    -1}, 0, false, true},
  // Boost investigation: ambient pressure ratio (1.0 ~ sea level). If it
  // tracks altitude, boost gauge = absolute - ratio * 1.013 bar instead of - 1 bar.
  {"ambient_ratio",{1600, "MO_Hoeheninfo",           32,  8, 1, 0, 0.00781f,0.0f,   0,    1.98f,   "",    -1}},
  // Display rpm from the same frame as boost, a cross-check for 0x107 decoding.
  {"rpm_display",  {263,  "MO_Anzeigedrehz",         24, 12, 1, 0, 3.0f,    0.0f,   0,    12282,   "rpm", -1}},
  // Klemmen_Status_01 (4 bytes), ignition for parked sleep. Same decode as
  // OpenHaldex power.cpp; whether the gateway routes it to the powertrain bus
  // is unconfirmed, the engine frames are the fallback.
  // OBD build: DQ381 TCU DID 0x3808 raw (selector candidate), see uds_poll.cpp.
  {"tcu_selector_raw",{0, "TCU_0x3808",              0,  8, 1, 0, 1.0f,    0.0f,   0,    255,     "",    -1}, 0, false, true},
  {"kl15",         {960,  "ZAS_Kl_15",               17,  1, 1, 0, 1.0f,    0.0f,   0,    1,       "",    -1}, 0, false, true},
};
// clang-format on
static const size_t k_signal_count = sizeof(k_signals) / sizeof(k_signals[0]);

struct id_stat_t {
  uint32_t id;
  bool extd;
  uint8_t dlc;
  uint8_t data[8];
  uint32_t count;
};

static const size_t k_max_ids = 128;

static portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;
static float g_values[k_signal_count];
static uint32_t g_value_ms[k_signal_count];
static id_stat_t g_ids[k_max_ids];
static size_t g_id_count = 0;
static uint32_t g_ids_dropped = 0;
static uint32_t g_frames_total = 0;
static volatile uint32_t g_last_frame_ms = 0;
static float g_min[k_signal_count];
static float g_max[k_signal_count];

struct pt_event_t {
  uint32_t ms;
  uint8_t sig;
  float from;
  float to;
};
static const size_t k_events = 256;
static pt_event_t g_events[k_events];
static uint32_t g_event_count = 0;  // total ever; ring index = count % k_events

static void recordFrame(const twai_message_t& m) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&g_lock);
  g_frames_total++;
  g_last_frame_ms = now ? now : 1;

  size_t i = 0;
  while (i < g_id_count && !(g_ids[i].id == m.identifier && g_ids[i].extd == (bool)m.extd)) {
    i++;
  }
  if (i == g_id_count) {
    if (g_id_count < k_max_ids) {
      g_ids[i] = {m.identifier, (bool)m.extd, 0, {0}, 0};
      g_id_count++;
    } else {
      g_ids_dropped++;
      i = k_max_ids;  // not tracked
    }
  }
  if (i < k_max_ids) {
    g_ids[i].dlc = m.data_length_code;
    memcpy(g_ids[i].data, m.data, 8);
    g_ids[i].count++;
  }

  if (!m.extd) {
    for (size_t s = 0; s < k_signal_count; s++) {
      const dbc_signal_t& sig = k_signals[s].sig;
      if (sig.id == m.identifier && (sig.start_bit + sig.length + 7) / 8 <= m.data_length_code) {
        const uint64_t raw = dbc_extract_raw(m.data, sig.start_bit, sig.length, sig.is_little_endian);
        if ((k_signals[s].invalid_from && raw >= k_signals[s].invalid_from) ||
            (k_signals[s].zero_invalid && raw == 0)) {
          continue;
        }
        const float v = dbc_decode_signal(&k_signals[s].sig, m.data);
        const bool seen = g_value_ms[s] != 0;
        if (k_signals[s].track && (!seen || v != g_values[s])) {
          g_events[g_event_count % k_events] = {now, (uint8_t)s, seen ? g_values[s] : NAN, v};
          g_event_count++;
        }
        if (!seen || v < g_min[s]) {
          g_min[s] = v;
        }
        if (!seen || v > g_max[s]) {
          g_max[s] = v;
        }
        g_values[s] = v;
        g_value_ms[s] = now;
      }
    }
  }
  portEXIT_CRITICAL(&g_lock);
}

void ptInject(const char* key, float v) {
  for (size_t s = 0; s < k_signal_count; s++) {
    if (strcmp(k_signals[s].key, key) != 0) {
      continue;
    }
    const uint32_t now = millis();
    portENTER_CRITICAL(&g_lock);
    const bool seen = g_value_ms[s] != 0;
    if (k_signals[s].track && (!seen || v != g_values[s])) {
      g_events[g_event_count % k_events] = {now, (uint8_t)s, seen ? g_values[s] : NAN, v};
      g_event_count++;
    }
    if (!seen || v < g_min[s]) {
      g_min[s] = v;
    }
    if (!seen || v > g_max[s]) {
      g_max[s] = v;
    }
    g_values[s] = v;
    g_value_ms[s] = now ? now : 1;
    portEXIT_CRITICAL(&g_lock);
    return;
  }
}

void ptNoteFrame() {
  portENTER_CRITICAL(&g_lock);
  g_frames_total++;
  const uint32_t now = millis();
  g_last_frame_ms = now ? now : 1;
  portEXIT_CRITICAL(&g_lock);
}

uint32_t ptFramesTotal() {
  portENTER_CRITICAL(&g_lock);
  const uint32_t f = g_frames_total;
  portEXIT_CRITICAL(&g_lock);
  return f;
}

uint32_t ptAgeMs(const char* key) {
  for (size_t s = 0; s < k_signal_count; s++) {
    if (strcmp(k_signals[s].key, key) == 0) {
      portENTER_CRITICAL(&g_lock);
      const uint32_t t = g_value_ms[s];
      portEXIT_CRITICAL(&g_lock);
      return t ? millis() - t : UINT32_MAX;
    }
  }
  return UINT32_MAX;
}

uint32_t ptLastFrameAgeMs() {
  const uint32_t last = g_last_frame_ms;
  return last ? millis() - last : UINT32_MAX;
}

static void (*g_frame_hook)(const twai_message_t&) = nullptr;

void ptSetFrameHook(void (*fn)(const twai_message_t& frame)) { g_frame_hook = fn; }

bool ptGet(const char* key, float& value, uint32_t maxAgeMs) {
  for (size_t s = 0; s < k_signal_count; s++) {
    if (strcmp(k_signals[s].key, key) != 0) {
      continue;
    }
    bool fresh;
    portENTER_CRITICAL(&g_lock);
    fresh = g_value_ms[s] != 0 && (millis() - g_value_ms[s]) <= maxAgeMs;
    value = g_values[s];
    portEXIT_CRITICAL(&g_lock);
    return fresh;
  }
  return false;
}

static void rxTask(void*) {
  for (;;) {
    twai_message_t m;
    if (twai_receive(&m, pdMS_TO_TICKS(100)) == ESP_OK) {
      recordFrame(m);
      if (g_frame_hook) {
        g_frame_hook(m);
      }
      continue;
    }
    // Listen-only can still go bus-off on a badly wired bus; bring it back.
    twai_status_info_t st = {};
    if (twai_get_status_info(&st) == ESP_OK) {
      if (st.state == TWAI_STATE_BUS_OFF) {
        twai_initiate_recovery();
      } else if (st.state == TWAI_STATE_STOPPED) {
        twai_start();
      }
    }
  }
}

void ptListenStart() {
  xTaskCreatePinnedToCore(rxTask, "pt_rx", 4096, nullptr, 5, nullptr, 0);
}

void ptWriteEventsJson(JsonObject out) {
  static pt_event_t ev[k_events];
  uint32_t total;
  portENTER_CRITICAL(&g_lock);
  total = g_event_count;
  memcpy(ev, g_events, sizeof(ev));
  portEXIT_CRITICAL(&g_lock);
  const uint32_t n = total < k_events ? total : k_events;
  out["total"] = total;
  out["uptimeMs"] = millis();
  JsonArray arr = out["events"].to<JsonArray>();
  for (uint32_t i = total - n; i < total; i++) {
    const pt_event_t& e = ev[i % k_events];
    JsonObject o = arr.add<JsonObject>();
    o["ms"] = e.ms;
    o["key"] = k_signals[e.sig].key;
    if (!isnan(e.from)) {
      o["from"] = e.from;
    }
    o["to"] = e.to;
  }
}

void ptClearStats() {
  portENTER_CRITICAL(&g_lock);
  g_event_count = 0;
  for (size_t s = 0; s < k_signal_count; s++) {
    g_min[s] = g_values[s];
    g_max[s] = g_values[s];
  }
  portEXIT_CRITICAL(&g_lock);
}

void ptWriteLiveJson(JsonObject out) {
  float values[k_signal_count];
  float mins[k_signal_count];
  float maxs[k_signal_count];
  uint32_t value_ms[k_signal_count];
  uint32_t frames;
  portENTER_CRITICAL(&g_lock);
  memcpy(values, g_values, sizeof(values));
  memcpy(mins, g_min, sizeof(mins));
  memcpy(maxs, g_max, sizeof(maxs));
  memcpy(value_ms, g_value_ms, sizeof(value_ms));
  frames = g_frames_total;
  portEXIT_CRITICAL(&g_lock);

  const uint32_t now = millis();
  out["frames"] = frames;
  JsonObject v = out["values"].to<JsonObject>();
  JsonObject age = out["ageMs"].to<JsonObject>();
  JsonObject mn = out["min"].to<JsonObject>();
  JsonObject mx = out["max"].to<JsonObject>();
  for (size_t s = 0; s < k_signal_count; s++) {
    if (value_ms[s] == 0) {
      continue;  // never seen
    }
    v[k_signals[s].key] = values[s];
    age[k_signals[s].key] = now - value_ms[s];
    mn[k_signals[s].key] = mins[s];
    mx[k_signals[s].key] = maxs[s];
  }
}

void ptSniff(uint32_t durationMs, JsonObject out) {
  portENTER_CRITICAL(&g_lock);
  g_id_count = 0;
  g_ids_dropped = 0;
  const uint32_t frames_before = g_frames_total;
  portEXIT_CRITICAL(&g_lock);

  delay(durationMs);

  static id_stat_t ids[k_max_ids];
  size_t count;
  uint32_t dropped;
  uint32_t frames;
  portENTER_CRITICAL(&g_lock);
  count = g_id_count;
  memcpy(ids, g_ids, sizeof(id_stat_t) * count);
  dropped = g_ids_dropped;
  frames = g_frames_total - frames_before;
  portEXIT_CRITICAL(&g_lock);

  twai_status_info_t st = {};
  twai_get_status_info(&st);

  const float seconds = durationMs / 1000.0f;
  out["listenOnly"] = true;
  out["seconds"] = seconds;
  out["frames"] = frames;
  out["framesPerSec"] = frames / seconds;
  out["busErrors"] = st.bus_error_count;
  out["rxErrors"] = st.rx_error_counter;
  out["rxMissed"] = st.rx_missed_count;
  out["idsNotListed"] = dropped;

  // Sort by ID for readability.
  for (size_t a = 1; a < count; a++) {
    id_stat_t key = ids[a];
    size_t b = a;
    while (b > 0 && ids[b - 1].id > key.id) {
      ids[b] = ids[b - 1];
      b--;
    }
    ids[b] = key;
  }

  JsonArray arr = out["ids"].to<JsonArray>();
  for (size_t i = 0; i < count; i++) {
    char idbuf[12];
    snprintf(idbuf, sizeof(idbuf), ids[i].extd ? "0x%08lX" : "0x%03lX", (unsigned long)ids[i].id);
    char databuf[3 * 8 + 1] = {0};
    for (uint8_t b = 0; b < ids[i].dlc && b < 8; b++) {
      snprintf(&databuf[b * 3], 4, b ? " %02X" : "%02X", ids[i].data[b]);
    }
    JsonObject row = arr.add<JsonObject>();
    row["id"] = idbuf;
    row["hz"] = ids[i].count / seconds;
    row["last"] = databuf;
  }
}

void ptPrintSerialLine() {
  float values[k_signal_count];
  uint32_t value_ms[k_signal_count];
  portENTER_CRITICAL(&g_lock);
  memcpy(values, g_values, sizeof(values));
  memcpy(value_ms, g_value_ms, sizeof(value_ms));
  portEXIT_CRITICAL(&g_lock);

  static uint32_t lines = 0;
  if (lines++ % 100 == 0) {
    Serial.print("ms");
    for (size_t s = 0; s < k_signal_count; s++) {
      Serial.print(',');
      Serial.print(k_signals[s].key);
    }
    Serial.println();
  }
  Serial.print(millis());
  for (size_t s = 0; s < k_signal_count; s++) {
    Serial.print(',');
    if (value_ms[s] != 0) {
      Serial.print(values[s], 2);
    }
  }
  Serial.println();
}
