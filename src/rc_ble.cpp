#include "rc_ble.h"

#include <NimBLEDevice.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <math.h>

#include "crash_trace.h"
#include "ble_api.h"
#include "espnow_rx.h"
#include "mmi_link.h"
#include "config.h"
#include "pt_listen.h"
#include "relay_proto.h"
#include "uds_poll.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

namespace {

// Must not start with "OpenHaldex": the OpenHaldex app treats such a 0x1FF8
// device as an (old) OpenHaldex board.
constexpr char kDeviceName[] = "TT-Engine";
constexpr uint16_t kRaceChronoServiceUuid = 0x1FF8;
constexpr uint16_t kCanDataCharacteristicUuid = 0x0001;
constexpr uint16_t kCanFilterCharacteristicUuid = 0x0002;

constexpr uint32_t kPidTelemetry = 0xFFFF0001UL;  // OpenHaldex layouts (RACECHRONO_BLE.md)
constexpr uint32_t kPidChassis = 0xFFFF0002UL;
constexpr uint32_t kPidWheels = 0xFFFF0003UL;
constexpr uint32_t kPidEngine = 0xFFFF0004UL;
constexpr uint32_t kPidPowertrain = 0xFFFF0005UL;  // this board only, see buildDecoded()
constexpr uint32_t kPidIgnition = 0xFFFF0006UL;    // ECU polled over OBD, see buildDecoded()

// OpenHaldex app engine service (same UUID family as the OpenHaldex API service
// 4f480001; the app finds this board by 4f480101, see docs in README).
constexpr char kEngineServiceUuid[] = "4f480101-0000-4c44-8000-4f70656e4844";
constexpr char kEngineLiveUuid[] = "4f480104-0000-4c44-8000-4f70656e4844";
constexpr uint32_t kEngineLiveIntervalMs = 100;  // 10 Hz, like the OpenHaldex live status

constexpr uint16_t kMinNotifyIntervalMs = 20;  // max 50 Hz per selected PID
constexpr uint16_t kDefaultTelemetryIntervalMs = 50;
constexpr uint8_t kFilterCapacity = 32;
constexpr uint8_t kQueueDepth = 64;
constexpr uint32_t kFreshMs = VALUE_FRESH_MS;
constexpr uint32_t kUdsFreshMs = 1500;  // polled values arrive at ~5-20 Hz  // older forwarded/own values count as missing
constexpr uint32_t kBleBootGuardMagic = 0x54454E47UL;  // "TENG"

enum class BootPhase : uint8_t { Unknown = 0, Starting = 1, Running = 2, Failed = 3 };
struct BootGuard {
  uint32_t magic;
  BootPhase phase;
};
// Survives a crash reset, cleared by power loss. Only a real crash during BLE
// startup skips BLE, for one boot (lesson from OpenHaldex: a brownout while the
// engine cranks must not disable BLE for the whole drive).
RTC_NOINIT_ATTR BootGuard g_boot_guard;

struct Packet {
  uint32_t pid;
  uint8_t length;
  uint8_t data[8];
};

struct PidFilter {
  uint32_t pid;
  uint32_t last_queued_ms;
  uint16_t interval_ms;
  bool used;
};

QueueHandle_t g_queue = nullptr;
NimBLECharacteristic* g_can_data = nullptr;
portMUX_TYPE g_filter_lock = portMUX_INITIALIZER_UNLOCKED;
PidFilter g_filters[kFilterCapacity] = {};
bool g_allow_all = false;
uint16_t g_allow_all_interval_ms = kDefaultTelemetryIntervalMs;
uint32_t g_allow_all_last_ms = 0;
volatile bool g_subscribed = false;
constexpr uint8_t kMaxSubscribers = 4;
uint16_t g_subscribers[kMaxSubscribers] = {BLE_HS_CONN_HANDLE_NONE, BLE_HS_CONN_HANDLE_NONE,
                                           BLE_HS_CONN_HANDLE_NONE, BLE_HS_CONN_HANDLE_NONE};
portMUX_TYPE g_sub_lock = portMUX_INITIALIZER_UNLOCKED;
bool g_running = false;
const char* g_status = "not started";
volatile uint32_t g_notified = 0;
volatile uint32_t g_dropped = 0;

uint16_t safeInterval(uint16_t ms) { return ms < kMinNotifyIntervalMs ? kMinNotifyIntervalMs : ms; }

void resetFilters() {
  portENTER_CRITICAL(&g_filter_lock);
  g_allow_all = false;
  g_allow_all_interval_ms = kDefaultTelemetryIntervalMs;
  g_allow_all_last_ms = 0;
  for (PidFilter& f : g_filters) {
    f = {};
  }
  portEXIT_CRITICAL(&g_filter_lock);
  if (g_queue) {
    xQueueReset(g_queue);
  }
}

void allowAll(uint16_t interval_ms) {
  portENTER_CRITICAL(&g_filter_lock);
  g_allow_all = true;
  g_allow_all_interval_ms = safeInterval(interval_ms);
  g_allow_all_last_ms = 0;
  portEXIT_CRITICAL(&g_filter_lock);
}

void allowPid(uint32_t pid, uint16_t interval_ms) {
  portENTER_CRITICAL(&g_filter_lock);
  PidFilter* free_slot = nullptr;
  for (PidFilter& f : g_filters) {
    if (f.used && f.pid == pid) {
      f.interval_ms = safeInterval(interval_ms);
      f.last_queued_ms = 0;
      portEXIT_CRITICAL(&g_filter_lock);
      return;
    }
    if (!f.used && !free_slot) {
      free_slot = &f;
    }
  }
  if (free_slot) {
    *free_slot = {pid, 0, safeInterval(interval_ms), true};
  }
  portEXIT_CRITICAL(&g_filter_lock);
}

bool filterAllowsNow(uint32_t pid, uint32_t now) {
  bool allowed = false;
  portENTER_CRITICAL(&g_filter_lock);
  if (g_allow_all) {
    if (g_allow_all_last_ms == 0 || (now - g_allow_all_last_ms) >= g_allow_all_interval_ms) {
      g_allow_all_last_ms = now;
      allowed = true;
    }
  } else {
    for (PidFilter& f : g_filters) {
      if (!f.used || f.pid != pid) {
        continue;
      }
      if (f.last_queued_ms == 0 || (now - f.last_queued_ms) >= f.interval_ms) {
        f.last_queued_ms = now;
        allowed = true;
      }
      break;
    }
  }
  portEXIT_CRITICAL(&g_filter_lock);
  return allowed;
}

void queuePacket(uint32_t pid, const uint8_t* data, uint8_t length) {
  if (!g_subscribed || !g_queue || length == 0 || length > 8) {
    return;
  }
  if (!filterAllowsNow(pid, millis())) {
    return;
  }
  Packet p = {};
  p.pid = pid;
  p.length = length;
  memcpy(p.data, data, length);
  if (xQueueSend(g_queue, &p, 0) != pdTRUE) {
    g_dropped++;
  }
}

uint8_t temp40(float c) { return (uint8_t)constrain((int)lroundf(c) + 40, 0, 255); }

void put16be(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v >> 8);
  p[1] = (uint8_t)v;
}

// 0xFFFF0001-0004: OpenHaldex's packets as forwarded over ESP-NOW (OBD mode: not
// sent while OpenHaldex is silent, since zeros would log as real readings), with the bytes this board decodes itself overwritten whenever its own
// powertrain value is fresh. Layouts: OpenHaldex-S3 docs/RACECHRONO_BLE.md.
//
// 0xFFFF0005 (this board only, big-endian):
//  0-1 engine actual torque, Nm, int16 (OBD: ECU DID 0x437C; tap: MO_Mom_Ist_Summe)
//  2-3 OBD mode: boost (gauge) mbar int16 vs measured ambient, negative = vacuum;
//      powertrain-tap mode: engine requested torque, Nm, int16 (MO_Mom_Soll_Roh)
//  4-5 relative manifold pressure, mbar, uint16 (MO_rel_Saugrohrdruck)
//  6   boost (gauge), 0.02 bar, uint8 (same scaling as 0004 byte 4)
//  7   bit0 OpenHaldex link up, bit1 powertrain CAN fresh,
//      bits 4-7 selector GE_Fahrstufe (5 P, 6 R, 7 N, 8 D, 9 S, 0 unknown)
// 0xFFFF0006 (ECU over OBD, big-endian): 0-1 ignition timing 0.01 deg int16
//  (0x7FFF = none); 2-5 knock retard cyl 1-4, 0.1 deg int8 (0x7F = none);
//  6 worst knock 0.1 deg int8; 7 bit0 timing fresh.
// Boost relative to the measured ambient (ECU 0x13CA), falling back to 1 bar;
// negative = vacuum. Same reference as the cockpit's ch 8.
float boostGaugeBar(float abs_bar) {
  float amb_kpa;
  const float ref = udsGet("ambient_kpa", amb_kpa, 60000) ? amb_kpa / 100.0f : 1.0f;
  return abs_bar - ref;
}

// Returns a bit per packet (bit i = out[i]) that should be sent.
uint8_t buildDecoded(uint8_t out[6][8]) {
  uint8_t send = 0x3F;
  const uint32_t pids[4] = {kPidTelemetry, kPidChassis, kPidWheels, kPidEngine};
  bool linked = false;
  for (int i = 0; i < 4; i++) {
    if (espnowRxGet(pids[i], out[i], kFreshMs)) {
      linked = true;
    } else {
      memset(out[i], 0, 8);
#if OBD_ON_B
      send &= (uint8_t)~(1u << i);  // rpm, speed, pedal and temperatures only come from OpenHaldex
#endif
    }
  }
  memset(out[4], 0, 8);

  float v;
  bool pt_fresh = false;
  if (ptGet("rpm", v, kFreshMs)) {
    put16be(&out[0][2], (uint16_t)constrain(lroundf(v), 0L, 65535L));
    pt_fresh = true;
  }
  if (ptGet("pedal_pct", v, kFreshMs)) {
    out[0][4] = (uint8_t)constrain(lroundf(v * 2.55f), 0L, 255L);
  }
  if (ptGet("gear", v, kFreshMs)) {
    out[1][6] = (uint8_t)lroundf(v);  // GE_Zielgang: 0 P/N, 1-7, 8 R
  }
  if (ptGet("coolant_c", v, kFreshMs)) {
    out[3][0] = temp40(v);
  }
  if (ptGet("oil_temp_c", v, kFreshMs)) {
    out[3][1] = temp40(v);
  }
  if (ptGet("iat_c", v, kFreshMs)) {
    out[3][2] = temp40(v);
  }
  if (ptGet("boost_abs_bar", v, kFreshMs)) {
    const float gauge_bar = boostGaugeBar(v);
    const uint8_t b = (uint8_t)constrain(lroundf(gauge_bar / 0.02f), 0L, 255L);  // >= 0 (OpenHaldex layout)
    out[3][4] = b;
    out[4][6] = b;
#if OBD_ON_B
    put16be(&out[4][2], (uint16_t)(int16_t)lroundf(gauge_bar * 1000.0f));  // signed mbar, vacuum < 0
#endif
  }
  if (ptGet("oil_press_bar", v, kFreshMs)) {
    out[3][5] = (uint8_t)constrain(lroundf(v * 10.0f), 0L, 255L);
  }
  if (ptGet("torque_nm", v, kFreshMs)) {
    put16be(&out[4][0], (uint16_t)(int16_t)lroundf(v));
  }
#if !OBD_ON_B
  if (ptGet("torque_req_nm", v, kFreshMs)) {
    put16be(&out[4][2], (uint16_t)(int16_t)lroundf(v));
  }
#endif
  if (ptGet("map_rel_mbar", v, kFreshMs)) {
    put16be(&out[4][4], (uint16_t)constrain(lroundf(v), 0L, 65535L));
  }
  uint8_t selector = 0;
  if (ptGet("ge_selector", v, kFreshMs)) {
    selector = (uint8_t)lroundf(v) & 0x0F;
  }
  out[4][7] = (linked ? 0x01 : 0) | (pt_fresh ? 0x02 : 0) | (uint8_t)(selector << 4);

  memset(out[5], 0, 8);
  const bool timing = udsGet("timing_deg", v, kUdsFreshMs);
  put16be(&out[5][0], timing ? (uint16_t)(int16_t)lroundf(v * 100.0f) : 0x7FFF);
  float worst = 0.0f;
  bool any = false;
  const char* knock[4] = {"knock1_deg", "knock2_deg", "knock3_deg", "knock4_deg"};
  for (int c = 0; c < 4; c++) {
    if (udsGet(knock[c], v, kUdsFreshMs)) {
      out[5][2 + c] = (uint8_t)(int8_t)constrain(lroundf(v * 10.0f), -127L, 126L);
      worst = any ? fminf(worst, v) : v;
      any = true;
    } else {
      out[5][2 + c] = 0x7F;
    }
  }
  out[5][6] = any ? (uint8_t)(int8_t)constrain(lroundf(worst * 10.0f), -127L, 126L) : 0x7F;
  out[5][7] = timing ? 0x01 : 0;
  return send;
}

NimBLECharacteristic* g_engine_live = nullptr;
volatile int g_engine_subscribers = 0;
uint16_t g_engine_conns[kMaxSubscribers] = {BLE_HS_CONN_HANDLE_NONE, BLE_HS_CONN_HANDLE_NONE,
                                            BLE_HS_CONN_HANDLE_NONE, BLE_HS_CONN_HANDLE_NONE};
uint32_t g_engine_notified = 0;

void putLe16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}

// App engine live status, 4f480104, 64 bytes, little-endian (like OpenHaldex's
// 4f480004). Missing/stale values: u8 0xFF, u16 0xFFFF, s16 0x7FFF.
//  0  layout version (1)
//  1  flags: 0 powertrain fresh, 1 OpenHaldex ESP-NOW link, 2 cockpit (MMI) link,
//            3 ignition on (ZAS_Kl_15), 4 ignition signal present on this bus
//  2-3   rpm, u16
//  4-5   engine actual torque Nm, s16      6-7 requested torque Nm, s16
//  8-9   boost gauge mbar, s16 (absolute - measured ambient; negative = vacuum)
//  10-11 relative manifold pressure mbar, u16
//  12    pedal 0.5 %, u8 (0-200)            13 gear GE_Zielgang: 0 P/N, 1-7, 8 R
//  14    coolant degC + 40                  15 oil degC + 40
//  16    intake air degC + 40               17 oil pressure 0.1 bar
//  18-19 powertrain frames/s, u16           20-21 rpm frame age ms, u16 (cap 65534)
//  22-23 board uptime s, u16
//  24    selector GE_Fahrstufe: 5 P, 6 R, 7 N, 8 D, 9 S (added in 0.1.5, still layout 1)
//  25-26 ignition timing 0.01 deg s16 (0x7FFF none)   27-30 knock cyl 1-4, 0.1 deg s8 (0x7F none) (0.1.6)
//  31    age of the OpenHaldex block, 20 ms steps (254 = 5.08 s or more, 255 = none since boot) (0.1.32)
//  32-63 OpenHaldex block: its live status v1 + Bluetooth state (OpenHaldex-S3 docs/HALDEX_RELAY.md)
void buildEngineLive(uint8_t p[relay::kLiveSize]) {
  static uint32_t last_ms = 0;
  static uint32_t last_frames = 0;
  static uint16_t fps = 0;
  memset(p, 0, relay::kLiveSize);
  p[0] = 1;
  float v;
  uint8_t flags = 0;
  const auto u8v = [](float x, float scale, float offset) -> uint8_t {
    return (uint8_t)constrain(lroundf(x * scale + offset), 0L, 254L);
  };
  if (ptGet("rpm", v, kFreshMs)) {
    flags |= 0x01;
    putLe16(p + 2, (uint16_t)constrain(lroundf(v), 0L, 65534L));
  } else {
    putLe16(p + 2, 0xFFFF);
  }
  putLe16(p + 4, ptGet("torque_nm", v, kFreshMs) ? (uint16_t)(int16_t)lroundf(v) : 0x7FFF);
  putLe16(p + 6, ptGet("torque_req_nm", v, kFreshMs) ? (uint16_t)(int16_t)lroundf(v) : 0x7FFF);
  putLe16(p + 8, ptGet("boost_abs_bar", v, kFreshMs) ? (uint16_t)(int16_t)lroundf(boostGaugeBar(v) * 1000.0f) : 0x7FFF);
  putLe16(p + 10, ptGet("map_rel_mbar", v, kFreshMs) ? (uint16_t)constrain(lroundf(v), 0L, 65534L) : 0xFFFF);
  p[12] = ptGet("pedal_pct", v, kFreshMs) ? u8v(v, 2.0f, 0.0f) : 0xFF;
  p[13] = ptGet("gear", v, kFreshMs) ? (uint8_t)lroundf(v) : 0xFF;
  p[24] = ptGet("ge_selector", v, kFreshMs) ? (uint8_t)lroundf(v) : 0xFF;
  putLe16(p + 25, udsGet("timing_deg", v, kUdsFreshMs) ? (uint16_t)(int16_t)lroundf(v * 100.0f) : 0x7FFF);
  const char* knock[4] = {"knock1_deg", "knock2_deg", "knock3_deg", "knock4_deg"};
  for (int c = 0; c < 4; c++) {
    p[27 + c] = udsGet(knock[c], v, kUdsFreshMs) ? (uint8_t)(int8_t)constrain(lroundf(v * 10.0f), -127L, 126L) : 0x7F;
  }
  p[14] = ptGet("coolant_c", v, kFreshMs) ? u8v(v, 1.0f, 40.0f) : 0xFF;
  p[15] = ptGet("oil_temp_c", v, kFreshMs) ? u8v(v, 1.0f, 40.0f) : 0xFF;
  p[16] = ptGet("iat_c", v, kFreshMs) ? u8v(v, 1.0f, 40.0f) : 0xFF;
  p[17] = ptGet("oil_press_bar", v, kFreshMs) ? u8v(v, 10.0f, 0.0f) : 0xFF;
  uint8_t tmp[8];
  if (espnowRxGet(kPidTelemetry, tmp, kFreshMs)) {
    flags |= 0x02;
  }
  if (mmiLinkLinked()) {
    flags |= 0x04;
  }
  if (ptGet("kl15", v, 2000)) {
    flags |= 0x10 | (v > 0.5f ? 0x08 : 0);
  }
  p[1] = flags;
  const uint32_t now = millis();
  const uint32_t frames = ptFramesTotal();
  if (now - last_ms >= 1000) {
    fps = (uint16_t)min((uint32_t)65534, (uint32_t)((frames - last_frames) * 1000ULL / (now - last_ms)));
    last_ms = now;
    last_frames = frames;
  }
  putLe16(p + 18, fps);
  const uint32_t age = ptAgeMs("rpm");
  putLe16(p + 20, (uint16_t)min(age, (uint32_t)65534));
  putLe16(p + 22, (uint16_t)min(now / 1000, (uint32_t)65535));
  uint8_t block[relay::kBlockSize];
  uint32_t block_age = 0;
  const bool have_block = espnowRelayBlock(block, block_age);
  relay::putLiveRelay(p, have_block, block_age, block);
}

// Adds or removes a connection in a subscriber list; returns how many are left.
uint8_t setSubscriber(uint16_t (&list)[kMaxSubscribers], uint16_t conn, bool subscribed) {
  uint8_t count = 0;
  portENTER_CRITICAL(&g_sub_lock);
  int slot = -1;
  for (uint8_t i = 0; i < kMaxSubscribers; i++) {
    if (list[i] == conn) {
      slot = i;
    }
  }
  if (subscribed && slot < 0) {
    for (uint8_t i = 0; i < kMaxSubscribers; i++) {
      if (list[i] == BLE_HS_CONN_HANDLE_NONE) {
        list[i] = conn;
        break;
      }
    }
  } else if (!subscribed && slot >= 0) {
    list[slot] = BLE_HS_CONN_HANDLE_NONE;
  }
  for (uint8_t i = 0; i < kMaxSubscribers; i++) {
    if (list[i] != BLE_HS_CONN_HANDLE_NONE) {
      count++;
    }
  }
  portEXIT_CRITICAL(&g_sub_lock);
  return count;
}

class EngineLiveCallbacks final : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic* c, NimBLEConnInfo& info, uint16_t sub_value) override {
    (void)c;
    crashTraceStep(Step::SubscribeEngine, sub_value);
    g_engine_subscribers = setSubscriber(g_engine_conns, info.getConnHandle(), sub_value != 0);
  }
  void onRead(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    (void)info;
    crashTraceStep(Step::ReadStart);
    uint8_t p[relay::kLiveSize];
    buildEngineLive(p);
    c->setValue(p, sizeof(p));
    crashTraceStep(Step::ReadDone);
  }
};
EngineLiveCallbacks g_engine_cb;

void subscriberChanged(uint16_t conn, bool subscribed) {
  const bool was = g_subscribed;
  g_subscribed = setSubscriber(g_subscribers, conn, subscribed) > 0;
  if (g_subscribed != was) {
    resetFilters();
    Serial.printf("[racechrono] client %s\n", g_subscribed ? "subscribed" : "gone");
  }
}

class ServerCallbacks final : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& info) override {
    const uint16_t h = info.getConnHandle();
    crashTraceStep(Step::Connect, h);
    server->setDataLen(h, 251);
    crashTraceStep(Step::DataLenDone, h);
    server->updateConnParams(h, 12, 12, 0, 400);  // 15 ms
    crashTraceStep(Step::ConnParamsDone, h);
    NimBLEDevice::startAdvertising();  // allow a second central (the app)
    crashTraceStep(Step::AdvRestarted, h);
  }
  void onMTUChange(uint16_t mtu, NimBLEConnInfo& info) override { crashTraceStep(Step::Mtu, mtu); }
  void onConnParamsUpdate(NimBLEConnInfo& info) override {
    crashTraceStep(Step::ConnParamsUpdated, info.getConnInterval());
  }
  void onPhyUpdate(NimBLEConnInfo& info, uint8_t tx, uint8_t rx) override {
    crashTraceStep(Step::PhyUpdated, (uint16_t)(tx << 8 | rx));
  }
  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& info, int reason) override {
    (void)server;
    crashTraceStep(Step::Disconnect, (uint16_t)reason);
    subscriberChanged(info.getConnHandle(), false);
    bleApiOnDisconnect(info.getConnHandle());
    // NimBLE may not report the unsubscribe when a link drops.
    g_engine_subscribers = setSubscriber(g_engine_conns, info.getConnHandle(), false);
    NimBLEDevice::startAdvertising();
  }
};

class CanDataCallbacks final : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic* c, NimBLEConnInfo& info, uint16_t sub_value) override {
    (void)c;
    crashTraceStep(Step::SubscribeCan, sub_value);
    subscriberChanged(info.getConnHandle(), sub_value != 0);
  }
};

class FilterCallbacks final : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    (void)info;
    const NimBLEAttValue& value = c->getValue();
    const uint8_t* b = value.data();
    const size_t len = value.size();
    if (!b || len == 0) {
      return;
    }
    if (b[0] == 0 && len == 1) {
      resetFilters();
    } else if (b[0] == 1 && len == 3) {
      allowAll(((uint16_t)b[1] << 8) | b[2]);
    } else if (b[0] == 2 && len == 7) {
      const uint16_t interval = ((uint16_t)b[1] << 8) | b[2];
      const uint32_t pid = ((uint32_t)b[3] << 24) | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 8) | b[6];
      allowPid(pid, interval);
    }
  }
};

ServerCallbacks g_server_cb;
CanDataCallbacks g_data_cb;
FilterCallbacks g_filter_cb;

void telemetryTask(void*) {
  Packet p = {};
  uint32_t last_decoded = 0;
  uint32_t last_engine = 0;
  constexpr uint32_t kDecodedPids[6] = {kPidTelemetry, kPidChassis, kPidWheels, kPidEngine, kPidPowertrain,
                                        kPidIgnition};
  for (;;) {
    const uint32_t now = millis();
    if (g_engine_live && g_engine_subscribers > 0 && (now - last_engine) >= kEngineLiveIntervalMs) {
      last_engine = now;
      uint8_t live[relay::kLiveSize];
      buildEngineLive(live);
      crashTraceStep(Step::EngineNotify);
      if (g_engine_live->notify(live, sizeof(live))) {
        g_engine_notified++;
      }
      crashTraceStep(Step::EngineNotifyDone);
    }
    if (g_subscribed && (now - last_decoded) >= kMinNotifyIntervalMs) {
      last_decoded = now;
      uint8_t out[6][8];
      const uint8_t send = buildDecoded(out);
      for (int i = 0; i < 6; i++) {
        if (send & (1u << i)) {
          queuePacket(kDecodedPids[i], out[i], 8);
        }
      }
    }

    if (xQueueReceive(g_queue, &p, pdMS_TO_TICKS(5)) != pdTRUE || !g_subscribed || !g_can_data) {
      continue;
    }
    uint8_t value[12] = {};
    // The PID is the one little-endian field in the RaceChrono BLE protocol.
    value[0] = (uint8_t)p.pid;
    value[1] = (uint8_t)(p.pid >> 8);
    value[2] = (uint8_t)(p.pid >> 16);
    value[3] = (uint8_t)(p.pid >> 24);
    memcpy(&value[4], p.data, p.length);
    // Notify these exact bytes: setValue()+notify() lets back-to-back frames
    // overwrite each other (bug found in OpenHaldex).
    uint16_t targets[kMaxSubscribers];
    portENTER_CRITICAL(&g_sub_lock);
    memcpy(targets, g_subscribers, sizeof(targets));
    portEXIT_CRITICAL(&g_sub_lock);
    for (uint16_t conn : targets) {
      if (conn == BLE_HS_CONN_HANDLE_NONE) {
        continue;
      }
      for (int attempt = 0; attempt < 4; attempt++) {
        crashTraceStep(Step::RcNotify);
        const bool sent = g_can_data->notify(value, p.length + 4, conn);
        crashTraceStep(Step::RcNotifyDone);
        if (sent) {
          g_notified++;
          break;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
      }
    }
  }
}

bool startBle() {
  if (!NimBLEDevice::init(kDeviceName)) {
    g_status = "NimBLE init failed";
    return false;
  }
  NimBLEDevice::setMTU(517);
  // 1M PHY only (v0.1.36). With 2M allowed, the iPhone switched each link to 2M
  // and the BLE controller task froze CPU0 (interrupt watchdog) about 0.6 s later,
  // a few app opens in a row (2026-12-17). 1M is ample for this traffic.
  NimBLEDevice::setDefaultPhy(BLE_GAP_LE_PHY_1M_MASK, BLE_GAP_LE_PHY_1M_MASK);

  NimBLEServer* server = NimBLEDevice::createServer();
  if (!server) {
    g_status = "server create failed";
    return false;
  }
  server->setCallbacks(&g_server_cb, false);

  NimBLEService* service = server->createService(NimBLEUUID(kRaceChronoServiceUuid));
  if (!service) {
    g_status = "service create failed";
    return false;
  }
  g_can_data = service->createCharacteristic(NimBLEUUID(kCanDataCharacteristicUuid),
                                             NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic* filter =
    service->createCharacteristic(NimBLEUUID(kCanFilterCharacteristicUuid), NIMBLE_PROPERTY::WRITE);
  if (!g_can_data || !filter) {
    g_status = "characteristic create failed";
    return false;
  }
  filter->setCallbacks(&g_filter_cb);
  g_can_data->setCallbacks(&g_data_cb);

  NimBLEService* engine = server->createService(NimBLEUUID(kEngineServiceUuid));
  g_engine_live = engine ? engine->createCharacteristic(NimBLEUUID(kEngineLiveUuid),
                                                        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY)
                         : nullptr;
  if (!g_engine_live) {
    g_status = "engine service create failed";
    return false;
  }
  g_engine_live->setCallbacks(&g_engine_cb);
  if (!bleApiAttach(server, engine)) {
    g_status = "BLE API create failed";
    return false;
  }

  if (!rcBleAdvertise()) {
    g_status = "advertising failed";
    return false;
  }
  if (xTaskCreatePinnedToCore(telemetryTask, "rcBle", 4096, nullptr, 2, nullptr, 1) != pdPASS) {
    g_status = "task create failed";
    return false;
  }
  return true;
}

}  // namespace

// Also after osmo_wake.cpp borrowed the advertising.
bool rcBleAdvertise() {
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData data;
  data.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  data.addServiceUUID(NimBLEUUID(kRaceChronoServiceUuid));
  data.addServiceUUID(NimBLEUUID(kEngineServiceUuid));  // 25 of 31 bytes; name is in the scan response
  NimBLEAdvertisementData scan;
  scan.setName(kDeviceName);
  adv->enableScanResponse(true);
  return adv->setAdvertisementData(data) && adv->setScanResponseData(scan) && adv->start();
}

bool rcBleRunning() { return g_running; }

void rcBleInit() {
  if (g_queue) {
    return;
  }
  if (g_boot_guard.magic == kBleBootGuardMagic && g_boot_guard.phase == BootPhase::Starting) {
    const esp_reset_reason_t r = esp_reset_reason();
    const bool crashed =
      r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT;
    g_boot_guard.phase = BootPhase::Unknown;
    if (crashed) {
      g_status = "skipped this boot after a crash during BLE startup";
      Serial.printf("[racechrono] %s (reset reason %d)\n", g_status, (int)r);
      return;
    }
  }
  g_queue = xQueueCreate(kQueueDepth, sizeof(Packet));
  if (!g_queue) {
    g_status = "queue alloc failed";
    return;
  }
  g_boot_guard.magic = kBleBootGuardMagic;
  g_boot_guard.phase = BootPhase::Starting;
  g_running = startBle();
  g_boot_guard.phase = g_running ? BootPhase::Running : BootPhase::Failed;
  if (g_running) {
    g_status = "advertising";
  }
  Serial.printf("[racechrono] BLE %s as %s\n", g_status, kDeviceName);
}

void rcBleOnCanFrame(const twai_message_t& frame) {
  if (!g_subscribed || frame.extd || frame.rtr) {
    return;
  }
  queuePacket(frame.identifier, frame.data, frame.data_length_code);
}

bool rcBleAppSubscribed() { return g_engine_subscribers > 0; }
bool rcBleRaceChronoSubscribed() { return g_subscribed; }

void rcBleWriteStatusJson(JsonObject out) {
  out["name"] = kDeviceName;
  out["running"] = g_running;
  out["status"] = g_status;
  out["subscribed"] = (bool)g_subscribed;
  out["notified"] = g_notified;
  out["dropped"] = g_dropped;
  out["appSubscribers"] = (int)g_engine_subscribers;
  out["appNotified"] = g_engine_notified;
  out["apiRequests"] = bleApiRequests();
}
