#include "espnow_rx.h"

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

static const uint32_t k_first_pid = 0xFFFF0001UL;
static const uint8_t k_pid_count = 4;
static const uint32_t k_lost_after_ms = 3000;   // no OHT1 for this long: hop again
static const uint32_t k_hop_interval_ms = 250;  // OpenHaldex sends every 20 ms

static portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t g_payload[k_pid_count][8];
static uint32_t g_payload_ms[k_pid_count];
static uint32_t g_packets = 0;
static uint32_t g_lost = 0;
static uint32_t g_bad = 0;
static uint16_t g_last_seq = 0;
static bool g_have_seq = false;
static uint32_t g_last_rx_ms = 0;
static uint32_t g_sender_uptime_ms = 0;
static uint32_t g_max_gap_ms = 0;
static uint8_t g_sender_mac[6];
static bool g_started = false;
static uint8_t g_channel = 1;
static uint32_t g_hop_failures = 0;
static esp_err_t g_ps_result = ESP_FAIL;
static uint32_t g_ps_reapplied = 0;  // times power save was found back on

static uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void onReceive(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len < 12 || memcmp(data, "OHT1", 4) != 0 || data[4] != 1) {
    return;  // not ours
  }
  const uint8_t n = data[5];
  if (n > 8 || len < 12 + 13 * n) {
    portENTER_CRITICAL_ISR(&g_lock);
    g_bad++;
    portEXIT_CRITICAL_ISR(&g_lock);
    return;
  }
  const uint32_t now = millis();
  const uint16_t seq = get16(&data[6]);

  portENTER_CRITICAL_ISR(&g_lock);
  if (g_have_seq) {
    const uint16_t expected = (uint16_t)(g_last_seq + 1);
    if (seq != expected) {
      g_lost += (uint16_t)(seq - expected);
    }
    const uint32_t gap = now - g_last_rx_ms;
    if (gap > g_max_gap_ms) {
      g_max_gap_ms = gap;
    }
  }
  g_last_seq = seq;
  g_have_seq = true;
  g_last_rx_ms = now;
  g_sender_uptime_ms = get32(&data[8]);
  g_packets++;
  if (info) {
    memcpy(g_sender_mac, info->src_addr, 6);
  }
  for (uint8_t i = 0; i < n; i++) {
    const uint8_t* e = &data[12 + 13 * i];
    const uint32_t pid = get32(e);
    if (pid >= k_first_pid && pid < k_first_pid + k_pid_count && e[4] == 8) {
      memcpy(g_payload[pid - k_first_pid], &e[5], 8);
      g_payload_ms[pid - k_first_pid] = now;
    }
  }
  portEXIT_CRITICAL_ISR(&g_lock);
}

void espnowRxStart() {
  // Wi-Fi must already be started (any mode with STA).
  if (esp_now_init() != ESP_OK) {
    Serial.println("[espnow] init failed");
    return;
  }
  esp_now_register_recv_cb(onReceive);
  uint8_t primary = 1;
  wifi_second_chan_t second;
  if (esp_wifi_get_channel(&primary, &second) == ESP_OK) {
    g_channel = primary;
  }
  g_started = true;
  Serial.printf("[espnow] listening for OHT1, channel %u\n", g_channel);
}

void espnowRxTick() {
  if (!g_started) {
    return;
  }
  static uint32_t last_hop = 0;
  const uint32_t now = millis();

  // Modem sleep makes the STA wake only at beacons (~100 ms), batching ESP-NOW
  // RX and MMI acks. Turn it off on join and check every 5 s that it stays off
  // (Arduino re-applies its default whenever the STA restarts).
  static bool ps_done = false;
  static uint32_t ps_check_ms = 0;
  if (WiFi.status() == WL_CONNECTED) {
    if (!ps_done) {
      g_ps_result = esp_wifi_set_ps(WIFI_PS_NONE);
      Serial.printf("[espnow] STA joined: power save off -> %s\n", esp_err_to_name(g_ps_result));
      ps_done = true;
      ps_check_ms = now;
    } else if (now - ps_check_ms >= 5000) {
      ps_check_ms = now;
      wifi_ps_type_t ps;
      if (esp_wifi_get_ps(&ps) == ESP_OK && ps != WIFI_PS_NONE) {
        g_ps_result = esp_wifi_set_ps(WIFI_PS_NONE);
        g_ps_reapplied++;
        Serial.printf("[espnow] power save was %d, off again -> %s\n", (int)ps, esp_err_to_name(g_ps_result));
      }
    }
  } else {
    ps_done = false;
  }

  bool linked;
  portENTER_CRITICAL(&g_lock);
  linked = g_last_rx_ms != 0 && (now - g_last_rx_ms) < k_lost_after_ms;
  portEXIT_CRITICAL(&g_lock);
  if (linked || (now - last_hop) < k_hop_interval_ms) {
    return;
  }
  // Joined to a hotspot (e.g. the MMI): the channel is fixed by it, and
  // OpenHaldex is on the same hotspot, so never hop.
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }
  last_hop = now;
  const uint8_t next = g_channel >= 13 ? 1 : g_channel + 1;
  // Note: with the test access point running, the AP moves with the channel
  // and phones on it may drop until OpenHaldex is found.
  if (esp_wifi_set_channel(next, WIFI_SECOND_CHAN_NONE) == ESP_OK) {
    g_channel = next;
  } else {
    g_hop_failures++;
  }
}

bool espnowRxGet(uint32_t pid, uint8_t out[8], uint32_t maxAgeMs) {
  if (pid < k_first_pid || pid >= k_first_pid + k_pid_count) {
    return false;
  }
  const uint8_t i = pid - k_first_pid;
  bool fresh;
  portENTER_CRITICAL(&g_lock);
  fresh = g_payload_ms[i] != 0 && (millis() - g_payload_ms[i]) <= maxAgeMs;
  if (fresh) {
    memcpy(out, g_payload[i], 8);
  }
  portEXIT_CRITICAL(&g_lock);
  return fresh;
}

void espnowRxWriteStatusJson(JsonObject out) {
  uint32_t packets, lost, bad, last_rx, sender_up, max_gap;
  uint8_t mac[6];
  portENTER_CRITICAL(&g_lock);
  packets = g_packets;
  lost = g_lost;
  bad = g_bad;
  last_rx = g_last_rx_ms;
  sender_up = g_sender_uptime_ms;
  max_gap = g_max_gap_ms;
  memcpy(mac, g_sender_mac, 6);
  portEXIT_CRITICAL(&g_lock);

  const uint32_t now = millis();
  out["started"] = g_started;
  out["channel"] = g_channel;
  uint8_t primary = 0;
  wifi_second_chan_t second;
  if (esp_wifi_get_channel(&primary, &second) == ESP_OK) {
    out["radioChannel"] = primary;
  }
  wifi_ps_type_t ps;
  if (esp_wifi_get_ps(&ps) == ESP_OK) {
    out["powerSave"] = ps == WIFI_PS_NONE ? "none" : ps == WIFI_PS_MIN_MODEM ? "min_modem" : "max_modem";
  }
  out["psSet"] = esp_err_to_name(g_ps_result);
  out["psReapplied"] = g_ps_reapplied;
  out["linked"] = last_rx != 0 && (now - last_rx) < k_lost_after_ms;
  out["packets"] = packets;
  out["lost"] = lost;
  out["bad"] = bad;
  out["maxGapMs"] = max_gap;
  out["hopFailures"] = g_hop_failures;
  if (last_rx != 0) {
    out["lastAgeMs"] = now - last_rx;
    out["senderUptimeMs"] = sender_up;
    char macbuf[18];
    snprintf(macbuf, sizeof(macbuf), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
             mac[5]);
    out["sender"] = macbuf;
  }
}
