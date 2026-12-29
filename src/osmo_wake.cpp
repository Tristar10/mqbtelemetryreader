#include "osmo_wake.h"

#include <NimBLEDevice.h>

#include "osmo_proto.h"
#include "rc_ble.h"

namespace {

constexpr uint32_t kFindMs = 8000;
constexpr uint32_t kWakeMs = 3000;           // DJI's demo sends 2 s
constexpr uint16_t kWakeIntervalMin = 0x20;  // 20-40 ms, as in the demo
constexpr uint16_t kWakeIntervalMax = 0x40;

// Filled on the NimBLE host task while the API task waits for the scan to end.
class Finder final : public NimBLEScanCallbacks {
 public:
  String wanted;
  char address[18] = {};
  char name[32] = {};
  volatile int cameras = 0;
  int rssi = -999;

  void onResult(const NimBLEAdvertisedDevice* d) override {
    const std::string maker = d->getManufacturerData();
    const std::string n = d->getName();
    if (!osmo::isCamera((const uint8_t*)maker.data(), maker.size()) && n.rfind("OsmoAction", 0) != 0) {
      return;
    }
    cameras = cameras + 1;
    if (wanted.length() ? wanted != n.c_str() : d->getRSSI() <= rssi) {
      return;
    }
    rssi = d->getRSSI();
    strlcpy(address, d->getAddress().toString().c_str(), sizeof(address));
    strlcpy(name, n.c_str(), sizeof(name));
  }
};
Finder g_finder;

int fail(JsonObject out, int code, const char* why) {
  out["error"] = why;
  return code;
}

}  // namespace

int osmoFind(const String& name, JsonObject out) {
  if (!rcBleRunning()) {
    return fail(out, 503, "Bluetooth isn't running");
  }
  if (rcBleRaceChronoSubscribed()) {
    // Scanning takes radio time from the live data.
    return fail(out, 409, "not while car data is being logged");
  }
  g_finder.wanted = name;
  g_finder.address[0] = 0;
  g_finder.name[0] = 0;
  g_finder.cameras = 0;
  g_finder.rssi = -999;
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&g_finder, false);
  scan->setMaxResults(0);  // callbacks only
  scan->setActiveScan(true);
  scan->setInterval(100);  // listens 40 % of the time: our connections and ESP-NOW go on
  scan->setWindow(40);
  if (!scan->start(kFindMs)) {
    return fail(out, 503, "scan didn't start");
  }
  const uint32_t began = millis();
  while (scan->isScanning() && millis() - began < kFindMs + 1000) {
    delay(50);
    if (name.length() && g_finder.address[0]) {
      break;
    }
  }
  scan->stop();
  delay(50);  // a last callback may still be running
  if (!g_finder.address[0]) {
    return fail(out, 404, g_finder.cameras ? "found another camera, not this one" : "no camera found");
  }
  out["address"] = g_finder.address;
  out["name"] = g_finder.name;
  out["rssi"] = g_finder.rssi;
  return 200;
}

int osmoWake(const String& address, JsonObject out) {
  uint8_t mac[6];
  if (!osmo::parseAddress(address.c_str(), mac)) {
    return fail(out, 400, "body must be JSON {address: \"AA:BB:CC:DD:EE:FF\"}");
  }
  if (!rcBleRunning()) {
    return fail(out, 503, "Bluetooth isn't running");
  }
  uint8_t bytes[osmo::kWakeSize];
  osmo::wakeData(mac, bytes);

  // Connections stay up; only our own advertising pauses. If a phone connects or
  // drops meanwhile, rc_ble restarts advertising, with whichever data is set.
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData data;
  data.setManufacturerData(bytes, sizeof(bytes));
  adv->stop();
  adv->setMinInterval(kWakeIntervalMin);
  adv->setMaxInterval(kWakeIntervalMax);
  const bool sent = adv->setScanResponseData(NimBLEAdvertisementData()) && adv->setAdvertisementData(data) && adv->start();
  if (sent) {
    delay(kWakeMs);
  }
  adv->stop();
  adv->setMinInterval(0);  // back to the defaults
  adv->setMaxInterval(0);
  const bool restored = rcBleAdvertise();
  out["ok"] = sent;
  out["advertising"] = restored;
  // The camera ignores anything else (osmo-action-remote docs/PROTOCOL.md).
  out["from"] = NimBLEDevice::getAddress().toString();
  out["public"] = NimBLEDevice::getAddress().isPublic();
  return sent ? 200 : fail(out, 503, "couldn't send the wake broadcast");
}
