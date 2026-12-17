#include "power.h"

#include <Preferences.h>
#include <USB.h>
#include <WiFi.h>
#include <driver/rtc_io.h>
#include <driver/twai.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include "tusb.h"

#include "config.h"
#include "pt_listen.h"
#include "uds_poll.h"

// Parked sleep, modelled on OpenHaldex-S3 power.cpp (same board, same wake pin).
//
// Ignition evidence, best first:
//   1. Klemmen_Status_01 (0x3C0) ZAS_Kl_15 if it shows up on the powertrain bus.
//   2. Otherwise the engine ECU's RPM frame (0x0A8): Simos only broadcasts with
//      terminal 15 on.
// Sleep when there has been no ignition evidence for SLEEP_IGN_OFF_MS and the bus
// has been quiet for SLEEP_BUS_QUIET_MS (sleeping on a busy bus would wake
// straight back up), or unconditionally after SLEEP_FORCE_MS without ignition.
// Wake: any dominant bit on the CAN RX pin (the car waking its bus).
//
// Never sleeps while: a computer has the USB port mounted (keeps flashing
// button-free), a phone is on the test Wi-Fi, or BOOT was held during reset.

static const gpio_num_t k_can_rx_pin = (gpio_num_t)OBD_CAN_RX_PIN;
static const gpio_num_t k_boot_pin = GPIO_NUM_0;

static bool g_override = false;
static uint32_t g_last_evidence_ms = 0;
static const char* g_hold = "";
static const char* g_source = "";
static esp_sleep_wakeup_cause_t g_wake = ESP_SLEEP_WAKEUP_UNDEFINED;
RTC_DATA_ATTR static uint32_t g_sleep_count = 0;
RTC_DATA_ATTR static uint32_t g_pin_low_at_sleep = 0;  // RX already dominant -> instant wake

static const char* wakeName() {
  switch (g_wake) {
  case ESP_SLEEP_WAKEUP_EXT0:
    return "can_rx";
  case ESP_SLEEP_WAKEUP_UNDEFINED:
    return "power_on_or_reset";
  default:
    return "other";
  }
}

static esp_reset_reason_t g_reset = ESP_RST_UNKNOWN;
static uint32_t g_fault_resets = 0;  // brownouts, crashes and watchdogs since v0.1.33, kept in flash
static uint8_t g_last_fault = 0;

static const char* resetName(esp_reset_reason_t r) {
  switch (r) {
  case ESP_RST_POWERON: return "power_on";
  case ESP_RST_EXT: return "reset_pin";
  case ESP_RST_SW: return "software";
  case ESP_RST_PANIC: return "crash";
  case ESP_RST_INT_WDT: return "interrupt_watchdog";
  case ESP_RST_TASK_WDT: return "task_watchdog";
  case ESP_RST_WDT: return "other_watchdog";
  case ESP_RST_DEEPSLEEP: return "deep_sleep";
  case ESP_RST_BROWNOUT: return "brownout";
  case ESP_RST_USB: return "usb";
  case ESP_RST_PWR_GLITCH: return "power_glitch";
  case ESP_RST_CPU_LOCKUP: return "cpu_lockup";
  default: return "unknown";
  }
}

// Writes flash only after a fault, so normal starts and wakes cost nothing.
static void recordReset() {
  g_reset = esp_reset_reason();
  const bool fault = g_reset == ESP_RST_PANIC || g_reset == ESP_RST_INT_WDT || g_reset == ESP_RST_TASK_WDT ||
                     g_reset == ESP_RST_WDT || g_reset == ESP_RST_BROWNOUT || g_reset == ESP_RST_PWR_GLITCH ||
                     g_reset == ESP_RST_CPU_LOCKUP;
  Preferences p;
  if (!p.begin("mtrboot", !fault)) {
    if (fault) {
      g_fault_resets = 1;
      g_last_fault = (uint8_t)g_reset;
    }
    return;
  }
  g_fault_resets = p.getUInt("faults", 0);
  g_last_fault = p.getUChar("last", 0);
  if (fault) {
    g_fault_resets++;
    g_last_fault = (uint8_t)g_reset;
    p.putUInt("faults", g_fault_resets);
    p.putUChar("last", g_last_fault);
  }
  p.end();
}

void powerInit() {
  g_wake = esp_sleep_get_wakeup_cause();
  recordReset();
  if (g_wake == ESP_SLEEP_WAKEUP_EXT0) {
    rtc_gpio_deinit(k_can_rx_pin);  // hand the pin back to TWAI
  }
  pinMode(k_boot_pin, INPUT_PULLUP);
  delay(2);
  g_override = digitalRead(k_boot_pin) == LOW;
  g_last_evidence_ms = millis();  // boot counts as evidence: stay up a full delay
}

// Updates evidence; returns the reason sleep is held off, or nullptr.
static const char* holdReason(uint32_t now) {
  float v;
  if (ptGet("kl15", v, 2000)) {
    g_source = "ZAS_Kl_15";
    if (v > 0.5f) {
      g_last_evidence_ms = now;
    }
  } else if (ptGet("rpm", v, 2000)) {
    // OBD-only: rpm comes from OpenHaldex over ESP-NOW, which keeps sending 0
    // while its own board is awake with the ignition off. Only a turning engine
    // counts (stop-start stops are covered by the ECU answering -> kl15).
    g_source = "engine_frames";
    if (v > 50.0f) {
      g_last_evidence_ms = now;
    }
  } else {
    g_source = "none";
  }

  if (g_override) {
    return "boot_button";
  }
  // The S3 has no VBUS sensing here: after the cable is pulled TinyUSB still
  // reports "mounted", but the idle bus puts the device into suspend. A sleeping
  // laptop suspends it too, which is fine to sleep on.
  if ((bool)USB && !tud_suspended()) {
    return "usb_host";
  }
  if (WiFi.softAPgetStationNum() > 0) {
    return "wifi_client";
  }
  return nullptr;
}

static void enterSleep(const char* reason) {
  Serial.printf("Parked sleep (%s), wake on CAN activity\n", reason);
  Serial.flush();
  WiFi.mode(WIFI_OFF);
  udsPollPark();  // MCP2515 to sleep so it doesn't ACK on the OBD bus while parked
  twai_stop();
  twai_driver_uninstall();

  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  rtc_gpio_init(k_can_rx_pin);
  rtc_gpio_set_direction(k_can_rx_pin, RTC_GPIO_MODE_INPUT_ONLY);
  rtc_gpio_pullup_dis(k_can_rx_pin);
  rtc_gpio_pulldown_dis(k_can_rx_pin);
  esp_sleep_enable_ext0_wakeup(k_can_rx_pin, 0);  // RX low = dominant bit

  g_sleep_count++;
  delay(20);
  if (rtc_gpio_get_level(k_can_rx_pin) == 0) {
    g_pin_low_at_sleep++;
  }
  esp_deep_sleep_start();
}

static void powerTask(void*) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    const uint32_t now = millis();
    const char* hold = holdReason(now);
    g_hold = hold ? hold : "";
    if (hold) {
      continue;
    }
    const uint32_t off_ms = now - g_last_evidence_ms;
    if (off_ms >= SLEEP_FORCE_MS) {
      enterSleep("ignition_off_bus_busy");
    }
    if (off_ms >= SLEEP_IGN_OFF_MS && ptLastFrameAgeMs() >= SLEEP_BUS_QUIET_MS) {
      enterSleep("ignition_off");
    }
  }
}

void powerStart() {
#if SLEEP_ENABLED
  xTaskCreatePinnedToCore(powerTask, "power", 3072, nullptr, 1, nullptr, 1);
#endif
}

void powerWriteStatusJson(JsonObject out) {
  const uint32_t now = millis();
  out["enabled"] = (bool)SLEEP_ENABLED;
  out["wakeCause"] = wakeName();
  out["resetReason"] = resetName(g_reset);
  out["faultResets"] = g_fault_resets;
  if (g_fault_resets) {
    out["lastFault"] = resetName((esp_reset_reason_t)g_last_fault);
  }
  out["sleepCount"] = g_sleep_count;
  out["pinLowAtSleep"] = g_pin_low_at_sleep;
  out["ignitionSource"] = g_source;
  out["noIgnitionMs"] = now - g_last_evidence_ms;
  const uint32_t quiet = ptLastFrameAgeMs();
  if (quiet != UINT32_MAX) {
    out["busQuietMs"] = quiet;
  }
  out["heldBy"] = g_hold;
  out["usbMounted"] = (bool)USB;
  out["usbSuspended"] = tud_suspended();
  out["sleepAfterMs"] = SLEEP_IGN_OFF_MS;
}
