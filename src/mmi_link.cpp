#include "mmi_link.h"

#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>

#include "config.h"
#include "pt_listen.h"
#include "uds_poll.h"

// Virtual cockpit sender, ported from OpenHaldex-S3 mmi_link.cpp (docs/MMI_LINK.md).
// Same transport: join the MMI hotspot as STA, find the head unit's receiver
// in UDP 49153-49162 by probing, then stream TTG1 at 25 Hz.
//
// Differences from OpenHaldex (agreed with the tt-zoom side):
// - sender key 1 (OpenHaldex is 0). Channel ownership (2026-12-04): this board
//   sends only what it reads over OBD itself -- boost, torque, gear, selector,
//   timing, knock. rpm, pedal and temperatures go to the head unit straight
//   from OpenHaldex; oil pressure can't be read on this car and is not sent.
// - only fresh values; a stale channel is left out. One datagram every 40 ms:
//     uptime (ch 60), boost (< 500 ms old)       every datagram (25 Hz)
//     gear, selector, torque, timing, knock      every 2nd (12.5 Hz)
//   Boost is polled at ~30 Hz, gear / selector / torque at ~5 Hz.
// - never sends TTP1/TTR1 and ignores TTC1: Haldex commands stay with OpenHaldex.

namespace {

constexpr uint16_t kPortFirst = 49153;
constexpr uint16_t kPortLast = 49162;
constexpr uint16_t kPortDefault = 49160;
constexpr uint32_t kKey = 1;
constexpr uint32_t kStreamIntervalMs = 40;
constexpr uint32_t kProbeIntervalMs = 250;
constexpr uint32_t kLinkTimeoutMs = 3000;
constexpr uint32_t kSocketRecycleMs = 10000;
constexpr uint32_t kIdleIntervalMs = 500;
constexpr uint32_t kFreshMs = VALUE_FRESH_MS;  // polled channels
constexpr uint32_t kFastFreshMs = 500;          // boost
constexpr uint32_t kMidEvery = 2;

enum : uint16_t {
  CH_BOOST = 8,          // kPa gauge, signed (vacuum < 0), vs measured ambient (else 100 kPa)
  CH_GEAR = 13,          // GE_Zielgang: 0 P/N, 1-7, 8 R (MO_Istgang is always 0 on the S tronic)
  CH_ENGINE_TORQUE = 30, // Nm, engine torque (ECU over OBD; ch 4 stays DSG input torque)
  CH_SELECTOR = 31,      // GE_Fahrstufe: 5 P, 6 R, 7 N, 8 D, 9 S (new)
  CH_TIMING = 32,        // deg, ignition timing average (ECU over OBD, 0x2004)
  CH_KNOCK = 33,         // deg, worst knock retard of cylinders 1-4 (0x200A-D)
  CH_UPTIME = 60,        // s, board uptime in every datagram (head unit times delivery on it)
};

WiFiUDP g_udp;
bool g_udp_open = false;
uint32_t g_udp_open_ms = 0;
uint16_t g_port = kPortDefault;
uint16_t g_good_port = kPortDefault;

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t g_last_ack_ms = 0;
uint32_t g_sent = 0;
uint32_t g_acks = 0;
uint32_t g_rtt_last = 0;
uint32_t g_rtt_max = 0;
uint32_t g_hu_rx = 0;
uint32_t g_hu_lost = 0;
uint32_t g_gateway = 0;
bool g_linked = false;
uint8_t g_last_count = 0;

String g_ssid;
String g_pass;
uint32_t g_target_override = 0;

constexpr size_t kRing = 64;
uint32_t g_sent_ms[kRing];
uint16_t g_sent_seq[kRing];

void put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v >> 8);
  p[1] = (uint8_t)v;
}
void put32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)(v >> 24);
  p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);
  p[3] = (uint8_t)v;
}
uint32_t get32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

size_t addValue(uint8_t* buf, size_t len, uint8_t& count, uint16_t id, float value) {
  put16(buf + len, id);
  put32(buf + len + 2, (uint32_t)(int32_t)lroundf(value * 1000.0f));
  count++;
  return len + 6;
}

size_t addIfFresh(uint8_t* buf, size_t len, uint8_t& count, uint16_t id, const char* key,
                  float (*conv)(float) = nullptr, uint32_t fresh_ms = kFreshMs) {
  float v;
  if (!ptGet(key, v, fresh_ms)) {
    return len;
  }
  return addValue(buf, len, count, id, conv ? conv(v) : v);
}

// Gauge pressure in kPa, signed: vacuum shows negative (about -60 at idle), so a
// live link is visible off boost. Relative to the measured ambient when known.
float boostKpa(float abs_bar) {
  float amb_kpa;
  const float ref = udsGet("ambient_kpa", amb_kpa, 60000) ? amb_kpa / 100.0f : 1.0f;
  return (abs_bar - ref) * 100.0f;
}

size_t buildDatagram(uint8_t* buf, uint16_t seq, uint32_t tick) {
  memcpy(buf, "TTG1", 4);
  put32(buf + 4, kKey);
  put16(buf + 8, seq);
  buf[10] = 0;
  uint8_t count = 0;
  size_t len = 12;
  // Uptime straight from millis() (value x1000 = ms), no float rounding.
  put16(buf + len, CH_UPTIME);
  put32(buf + len + 2, millis());
  len += 6;
  count++;
  len = addIfFresh(buf, len, count, CH_BOOST, "boost_abs_bar", boostKpa, kFastFreshMs);
  if (tick % kMidEvery == 0) {
    len = addIfFresh(buf, len, count, CH_GEAR, "gear");
    len = addIfFresh(buf, len, count, CH_SELECTOR, "ge_selector");
    len = addIfFresh(buf, len, count, CH_ENGINE_TORQUE, "torque_nm");
    float v;
    if (udsGet("timing_deg", v, 1500)) {
      len = addValue(buf, len, count, CH_TIMING, v);
    }
    const char* knock[4] = {"knock1_deg", "knock2_deg", "knock3_deg", "knock4_deg"};
    bool any = false;
    float worst = 0;
    for (const char* k : knock) {
      if (udsGet(k, v, 1500)) {
        worst = any ? fminf(worst, v) : v;
        any = true;
      }
    }
    if (any) {
      len = addValue(buf, len, count, CH_KNOCK, worst);
    }
  }
  buf[11] = count;
  g_last_count = count;
  return len;
}

void closeSocket() {
  if (g_udp_open) {
    g_udp.stop();
    g_udp_open = false;
  }
}

uint16_t nextPort(uint16_t p) { return p >= kPortLast ? kPortFirst : (uint16_t)(p + 1); }

// TTA1 acks only (TTC1 commands are for OpenHaldex and ignored here).
void readIncoming(IPAddress gateway) {
  uint8_t in[32];
  for (;;) {
    const int size = g_udp.parsePacket();
    if (size <= 0) {
      return;
    }
    const int n = g_udp.read(in, sizeof(in));
    if (n < 20 || g_udp.remoteIP() != gateway || memcmp(in, "TTA1", 4) != 0) {
      continue;
    }
    const uint16_t from_port = g_udp.remotePort();
    if (from_port >= kPortFirst && from_port <= kPortLast) {
      g_port = from_port;
      g_good_port = from_port;
    }
    const uint16_t seq = (uint16_t)((in[4] << 8) | in[5]);
    const uint32_t now = millis();
    portENTER_CRITICAL(&g_mux);
    if (g_sent_seq[seq % kRing] == seq) {
      g_rtt_last = now - g_sent_ms[seq % kRing];
      if (g_rtt_last > g_rtt_max) {
        g_rtt_max = g_rtt_last;
      }
    }
    g_acks++;
    g_hu_rx = get32(in + 8);
    g_hu_lost = get32(in + 12);
    g_last_ack_ms = now;
    portEXIT_CRITICAL(&g_mux);
  }
}

void startSta() {
  if (g_ssid.length() == 0) {
    WiFi.disconnect(false, false);
    return;
  }
  WiFi.setAutoReconnect(true);
  WiFi.begin(g_ssid.c_str(), g_pass.c_str());
  Serial.printf("[mmi] joining %s\n", g_ssid.c_str());
}

}  // namespace

void mmiLinkInit() {
  for (size_t i = 0; i < kRing; i++) {
    g_sent_seq[i] = 0xFFFF;
  }
  Preferences p;
  if (p.begin("mtr", true)) {
    g_ssid = p.getString("staSsid", "");
    g_pass = p.getString("staPass", "");
    IPAddress t;
    if (t.fromString(p.getString("mmiTarget", ""))) {
      g_target_override = (uint32_t)t;
    }
    p.end();
  }
  startSta();
}

bool mmiLinkConfigure(const String& ssid, const String& pass, const String& target) {
  IPAddress t;
  if (target.length() && !t.fromString(target)) {
    return false;
  }
  Preferences p;
  if (!p.begin("mtr", false)) {
    return false;
  }
  p.putString("staSsid", ssid);
  p.putString("staPass", pass);
  p.putString("mmiTarget", target);
  p.end();
  g_ssid = ssid;
  g_pass = pass;
  g_target_override = target.length() ? (uint32_t)t : 0;
  closeSocket();
  startSta();
  return true;
}

void mmiLinkTick() {
  static uint16_t seq = 0;
  static uint32_t last_gateway = 0;
  static uint32_t next_due_ms = 0;
  static bool was_linked = false;

  const uint32_t now = millis();
  if ((int32_t)(now - next_due_ms) < 0) {
    return;
  }

  const bool sta = WiFi.status() == WL_CONNECTED;
  IPAddress gateway = sta ? WiFi.gatewayIP() : IPAddress(0, 0, 0, 0);
  if (sta && gateway == IPAddress(0, 0, 0, 0)) {
    // MMI hotspot without internet: no DHCP router, the MMI is the subnet's .1.
    const IPAddress ip = WiFi.localIP();
    const IPAddress mask = WiFi.subnetMask();
    gateway = IPAddress(ip[0] & mask[0], ip[1] & mask[1], ip[2] & mask[2], (ip[3] & mask[3]) | 1);
  }
  if (sta && g_target_override != 0) {
    gateway = IPAddress(g_target_override);
  }

  if (!sta || gateway == IPAddress(0, 0, 0, 0)) {
    portENTER_CRITICAL(&g_mux);
    g_linked = false;
    g_gateway = 0;
    portEXIT_CRITICAL(&g_mux);
    if (was_linked) {
      Serial.println("[mmi] link down (STA disconnected)");
      was_linked = false;
    }
    closeSocket();
    last_gateway = 0;
    next_due_ms = now + kIdleIntervalMs;
    return;
  }

  if ((uint32_t)gateway != last_gateway) {
    last_gateway = (uint32_t)gateway;
    closeSocket();
    Serial.printf("[mmi] gateway %s, probing udp %u-%u\n", gateway.toString().c_str(), kPortFirst, kPortLast);
  }
  if (!g_udp_open) {
    g_udp_open = g_udp.begin(0) == 1;
    g_udp_open_ms = now;
    if (!g_udp_open) {
      next_due_ms = now + kProbeIntervalMs;
      return;
    }
  }

  readIncoming(gateway);

  uint8_t buf[12 + 6 * 16];  // 7 channels today
  static uint32_t tick = 0;
  const size_t len = buildDatagram(buf, seq, tick++);
  if (g_udp.beginPacket(gateway, g_port) == 1) {
    g_udp.write(buf, len);
    if (g_udp.endPacket() == 1) {
      g_sent++;
    }
  }

  portENTER_CRITICAL(&g_mux);
  g_sent_seq[seq % kRing] = seq;
  g_sent_ms[seq % kRing] = now;
  g_gateway = (uint32_t)gateway;
  const bool linked = g_last_ack_ms != 0 && (int32_t)(now - g_last_ack_ms) < (int32_t)kLinkTimeoutMs;
  g_linked = linked;
  portEXIT_CRITICAL(&g_mux);
  if (linked) {
    seq++;  // probes repeat one seq so unanswered ports don't count as loss
  }

  if (!linked && (int32_t)(now - g_udp_open_ms) >= (int32_t)kSocketRecycleMs &&
      (g_last_ack_ms == 0 || (int32_t)(now - g_last_ack_ms) >= (int32_t)kSocketRecycleMs)) {
    closeSocket();
  }

  const bool just_lost = was_linked && !linked;
  if (linked != was_linked) {
    Serial.printf(linked ? "[mmi] link up, head unit udp %u\n" : "[mmi] link lost, probing again\n",
                  (unsigned)g_port);
    was_linked = linked;
  }
  if (!linked) {
    // Every other probe goes to the port that last answered (v0.1.37): after an
    // MMI hotspot blip (engine stop/start) the head unit answers there again at
    // once, so this resumes within ~0.5 s instead of up to 2.5 s. The rest walk
    // the range in case its app moved to another port.
    static uint16_t sweep = kPortFirst;
    static bool to_good = false;
    if (just_lost) {
      to_good = true;
    }
    if (to_good) {
      g_port = g_good_port;
    } else {
      sweep = nextPort(sweep);
      if (sweep == g_good_port) {
        sweep = nextPort(sweep);
      }
      g_port = sweep;
    }
    to_good = !to_good;
  }
  const uint32_t interval = linked ? kStreamIntervalMs : kProbeIntervalMs;
  next_due_ms += interval;
  if ((int32_t)(now - next_due_ms) >= 0) {
    next_due_ms = now + interval;
  }
}

bool mmiLinkLinked() {
  portENTER_CRITICAL(&g_mux);
  const bool l = g_linked;
  portEXIT_CRITICAL(&g_mux);
  return l;
}

void mmiLinkWriteStatusJson(JsonObject out) {
  portENTER_CRITICAL(&g_mux);
  const bool linked = g_linked;
  const uint32_t gw = g_gateway, sent = g_sent, acks = g_acks, rtt = g_rtt_last, rtt_max = g_rtt_max;
  const uint32_t hu_rx = g_hu_rx, hu_lost = g_hu_lost, last_ack = g_last_ack_ms;
  portEXIT_CRITICAL(&g_mux);
  out["ssid"] = g_ssid;
  out["staConnected"] = WiFi.status() == WL_CONNECTED;
  if (WiFi.status() == WL_CONNECTED) {
    out["staIp"] = WiFi.localIP().toString();
    out["rssi"] = WiFi.RSSI();
  }
  out["target"] = g_target_override ? IPAddress(g_target_override).toString() : String("");
  out["key"] = kKey;
  out["linked"] = linked;
  out["gateway"] = gw ? IPAddress(gw).toString() : String("");
  out["port"] = g_port;
  out["sent"] = sent;
  out["acks"] = acks;
  out["rttMs"] = rtt;
  out["rttMaxMs"] = rtt_max;
  out["huRx"] = hu_rx;
  out["huLost"] = hu_lost;
  out["lastAckAgeMs"] = last_ack ? millis() - last_ack : 0;
  out["channelsInLast"] = g_last_count;
}
