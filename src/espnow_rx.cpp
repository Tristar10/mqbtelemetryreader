#include "espnow_rx.h"

#include <WiFi.h>
#include <esp_now.h>
#include <esp_random.h>
#include <esp_wifi.h>
#include <string.h>

#include "relay_proto.h"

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

// OpenHaldex app-status block (OHT1 PIDs 0xFFFF0081-0084), for the app only.
static uint8_t g_block[relay::kBlockSize];
static uint32_t g_block_ms = 0;
static bool g_have_block = false;

// OHC1 request in flight: set by the API task, sent and finished in loop().
static const uint32_t k_wake_repeat_ms = 250;
static const uint32_t k_wake_give_up_ms = 3000;
static bool g_wake_active = false;
static bool g_wake_sent = false;
static uint8_t g_wake_id = 0;
static uint8_t g_wake_seconds = 0;
static uint32_t g_wake_start_ms = 0;
static uint32_t g_wake_sent_ms = 0;
static uint32_t g_wake_requests = 0;
static uint32_t g_wake_acked = 0;
static uint32_t g_wake_last_ms = 0;
static uint32_t g_wake_send_errors = 0;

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
  uint8_t block[relay::kBlockSize];
  const bool has_block = relay::extractBlock(data, len, block);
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
  if (has_block) {
    memcpy(g_block, block, sizeof(g_block));
    g_block_ms = now;
    g_have_block = true;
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

// Unicast: the radio acknowledges and repeats it, unlike a broadcast.
static esp_err_t sendToOpenHaldex(const uint8_t mac[6], const uint8_t* data, size_t len) {
  static uint8_t peer_mac[6];
  static bool have_peer = false;
  if (!have_peer || memcmp(peer_mac, mac, 6) != 0) {
    if (have_peer) {
      esp_now_del_peer(peer_mac);
      have_peer = false;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;  // whatever channel the radio is on
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    const esp_err_t err = esp_now_add_peer(&peer);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
      return err;
    }
    memcpy(peer_mac, mac, 6);
    have_peer = true;
  }
  return esp_now_send(mac, data, len);
}

static void wakeTick() {
  const uint32_t now = millis();
  bool send = false, acked = false, gave_up = false;
  uint8_t id, seconds, mac[6];
  uint32_t took = 0;
  portENTER_CRITICAL(&g_lock);
  id = g_wake_id;
  seconds = g_wake_seconds;
  if (g_wake_active) {
    if (g_have_block && g_block[relay::kBlockAckId] == id) {
      g_wake_active = false;
      g_wake_acked++;
      took = g_wake_last_ms = g_block_ms - g_wake_start_ms;
      acked = true;
    } else if ((int32_t)(now - g_wake_start_ms) >= (int32_t)k_wake_give_up_ms) {
      g_wake_active = false;
      gave_up = true;
    } else if (!g_wake_sent || now - g_wake_sent_ms >= k_wake_repeat_ms) {
      g_wake_sent = true;
      g_wake_sent_ms = now;
      memcpy(mac, g_sender_mac, 6);
      send = true;
    }
  }
  portEXIT_CRITICAL(&g_lock);
  if (send) {
    uint8_t pkt[relay::kOhc1Size];
    relay::buildOhc1(pkt, id, seconds);
    const esp_err_t err = sendToOpenHaldex(mac, pkt, sizeof(pkt));
    if (err != ESP_OK) {
      g_wake_send_errors++;
      Serial.printf("[espnow] OHC1 %u send: %s\n", id, esp_err_to_name(err));
    }
  } else if (acked) {
    Serial.printf("[espnow] OHC1 %u (%u s) accepted after %lu ms\n", id, seconds, (unsigned long)took);
  } else if (gave_up) {
    Serial.printf("[espnow] OHC1 %u (%u s) not accepted, gave up\n", id, seconds);
  }
}

uint8_t espnowRequestBluetooth(uint8_t seconds) {
  if (!g_started) {
    return 0;
  }
  uint8_t id = 0;
  const uint8_t random_start = (uint8_t)esp_random();
  portENTER_CRITICAL(&g_lock);
  const uint32_t now = millis();
  if (g_last_rx_ms != 0 && now - g_last_rx_ms < k_lost_after_ms) {
    const uint8_t last = g_wake_requests == 0 ? random_start : g_wake_id;
    id = relay::nextRequestId(last, g_have_block ? g_block[relay::kBlockAckId] : 0);
    g_wake_id = id;
    g_wake_seconds = seconds;
    g_wake_start_ms = now;
    g_wake_sent = false;
    g_wake_active = true;  // replaces an unfinished request: the newest one counts
    g_wake_requests++;
  }
  portEXIT_CRITICAL(&g_lock);
  return id;
}

bool espnowRelayBlock(uint8_t out[32], uint32_t& ageMs) {
  portENTER_CRITICAL(&g_lock);
  const bool have = g_have_block;
  if (have) {
    memcpy(out, g_block, sizeof(g_block));
    ageMs = millis() - g_block_ms;
  }
  portEXIT_CRITICAL(&g_lock);
  return have;
}

void espnowRxTick() {
  if (!g_started) {
    return;
  }
  wakeTick();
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
  uint8_t block[relay::kBlockSize];
  uint32_t block_age;
  if (espnowRelayBlock(block, block_age)) {
    out["relayAgeMs"] = block_age;
  }
  out["wakeRequests"] = g_wake_requests;
  out["wakeAcked"] = g_wake_acked;
  out["wakeLastMs"] = g_wake_last_ms;
  out["wakeSendErrors"] = g_wake_send_errors;
  if (last_rx != 0) {
    out["lastAgeMs"] = now - last_rx;
    out["senderUptimeMs"] = sender_up;
    char macbuf[18];
    snprintf(macbuf, sizeof(macbuf), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
             mac[5]);
    out["sender"] = macbuf;
  }
}
