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

// Our connection to the camera. Notifications arrive on the NimBLE host task and are
// read on the API task.
constexpr uint32_t kConnectMs = 6000;
constexpr uint32_t kAcceptMs = 30000;  // the person may have to accept on the camera's screen
constexpr uint32_t kListenMs = 3000;
NimBLEClient* g_client = nullptr;
NimBLERemoteCharacteristic* g_write = nullptr;
QueueHandle_t g_inbox = nullptr;
uint8_t g_camera[6] = {};
uint16_t g_seq = 0;

void onNotify(NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
  osmo::Message m;
  if (osmo::decode(d, n, m)) {
    xQueueSend(g_inbox, &m, 0);
  }
}

bool linked() { return g_client && g_client->isConnected(); }

void hangUp() {
  g_write = nullptr;
  if (!linked()) {
    return;
  }
  g_client->disconnect();
  for (const uint32_t began = millis(); linked() && millis() - began < 1000;) {
    delay(20);
  }
}

bool send(const osmo::Message& m) {
  uint8_t bytes[osmo::kMaxPayload + osmo::kOverhead];
  const size_t n = osmo::encode(m, bytes);
  if (!n || !g_write || !linked()) {
    return false;
  }
  const size_t chunk = g_client->getMTU() > 23 ? g_client->getMTU() - 3 : 20;
  for (size_t at = 0; at < n; at += chunk) {
    if (!g_write->writeValue(bytes + at, min(chunk, n - at), false)) {
      return false;
    }
  }
  return true;
}

// Waits for one message. False when time is up or the connection is gone.
bool receive(osmo::Message& m, uint32_t until) {
  while ((int32_t)(until - millis()) > 0) {
    if (xQueueReceive(g_inbox, &m, pdMS_TO_TICKS(100)) == pdTRUE) {
      return true;
    }
    if (!linked()) {
      return false;
    }
  }
  return false;
}

// nullptr when the camera accepted us, otherwise what went wrong.
const char* connectCamera(const char* address, const uint8_t mac[6]) {
  hangUp();
  if (!g_inbox) {
    g_inbox = xQueueCreate(16, sizeof(osmo::Message));
  }
  if (!g_client) {
    g_client = NimBLEDevice::createClient();
  }
  if (!g_inbox || !g_client) {
    return "no memory for a connection";
  }
  g_client->setConnectTimeout(kConnectMs);
  // 30 ms interval, listening half of the time: the phone's connection and ESP-NOW go on.
  g_client->setConnectionParams(24, 24, 0, 400, 96, 48);
  // The app knows only the address, not its kind.
  if (!g_client->connect(NimBLEAddress(std::string(address), BLE_ADDR_PUBLIC)) &&
      !g_client->connect(NimBLEAddress(std::string(address), BLE_ADDR_RANDOM))) {
    return "no connection to the camera";
  }
  xQueueReset(g_inbox);
  memcpy(g_camera, mac, sizeof(g_camera));
  NimBLERemoteService* service = g_client->getService(NimBLEUUID((uint16_t)0xFFF0));
  NimBLERemoteCharacteristic* notify = service ? service->getCharacteristic(NimBLEUUID((uint16_t)0xFFF4)) : nullptr;
  g_write = service ? service->getCharacteristic(NimBLEUUID((uint16_t)0xFFF5)) : nullptr;
  if (!notify || !g_write || !notify->subscribe(true, onNotify)) {
    return "the camera has no remote service";
  }
  uint8_t own[6];
  if (!osmo::parseAddress(NimBLEDevice::getAddress().toString().c_str(), own) ||
      !send(osmo::connectRequest(own, (uint16_t)(esp_random() % 10000), ++g_seq))) {
    return "couldn't ask the camera";
  }
  const uint32_t until = millis() + kAcceptMs;
  osmo::Message m;
  while (receive(m, until)) {
    switch (osmo::verdict(m)) {
      case osmo::Verdict::None:
        break;
      case osmo::Verdict::Rejected:
        return "the camera refused this board";
      case osmo::Verdict::Approved:
        return send(osmo::acceptVerdict(own, m.seq)) ? nullptr : "couldn't answer the camera";
    }
  }
  return "the camera didn't accept this board";
}

// A camera may connect to whoever wakes it (seen by others). It would then not be free for the phone.
bool dropIncoming() {
  NimBLEServer* server = NimBLEDevice::getServer();
  bool any = false;
  for (const uint16_t handle : server->getPeerDevices()) {
    uint8_t peer[6];
    if (osmo::parseAddress(server->getPeerInfoByHandle(handle).getIdAddress().toString().c_str(), peer) &&
        memcmp(peer, g_camera, sizeof(peer)) == 0) {
      any = true;
      server->disconnect(handle);
    }
  }
  return any;
}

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

int osmoSleep(const String& address, JsonObject out) {
  uint8_t mac[6];
  if (!osmo::parseAddress(address.c_str(), mac)) {
    return fail(out, 400, "body must be JSON {address: \"AA:BB:CC:DD:EE:FF\"}");
  }
  if (!rcBleRunning()) {
    return fail(out, 503, "Bluetooth isn't running");
  }
  const uint32_t began = millis();
  const char* why = connectCamera(address.c_str(), mac);
  out["ms"] = millis() - began;
  if (why) {
    hangUp();
    return fail(out, 503, why);
  }
  send(osmo::subscribeStatus(++g_seq));  // or it won't report that it is awake
  delay(300);
  const uint16_t seq = ++g_seq;
  send(osmo::sleep(seq));
  const uint32_t until = millis() + 4000;
  osmo::Message m;
  while (receive(m, until)) {
    if (osmo::sleepAgreed(m, seq)) {
      // Nothing may be sent to it from here on (DJI).
      out["ok"] = true;
      return 200;
    }
  }
  hangUp();
  return fail(out, 503, "the camera didn't agree to sleep");
}

int osmoWake(const String& address, bool keep, JsonObject out) {
  uint8_t mac[6];
  if (!osmo::parseAddress(address.c_str(), mac)) {
    return fail(out, 400, "body must be JSON {address: \"AA:BB:CC:DD:EE:FF\"}");
  }
  if (!rcBleRunning()) {
    return fail(out, 503, "Bluetooth isn't running");
  }
  uint8_t bytes[osmo::kWakeSize];
  osmo::wakeData(mac, bytes);
  memcpy(g_camera, mac, sizeof(g_camera));
  if (!keep) {
    hangUp();
  }
  // What it said last: someone may have touched it since it fell asleep.
  bool awake = false;
  osmo::Message m;
  while (g_inbox && xQueueReceive(g_inbox, &m, 0) == pdTRUE) {
    const int now = osmo::awake(m);
    awake = now < 0 ? awake : now == 1;
  }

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
  out["linked"] = linked();
  for (const uint32_t until = millis() + kListenMs; sent && !awake && linked() && receive(m, until);) {
    awake = osmo::awake(m) == 1;
  }
  out["came"] = dropIncoming();  // the camera connected to us
  if (awake) {
    hangUp();
  }
  out["awake"] = awake;
  out["ok"] = sent;
  out["advertising"] = restored;
  // The camera ignores anything else (osmo-action-remote docs/PROTOCOL.md).
  out["from"] = NimBLEDevice::getAddress().toString();
  out["public"] = NimBLEDevice::getAddress().isPublic();
  return sent ? 200 : fail(out, 503, "couldn't send the wake broadcast");
}
