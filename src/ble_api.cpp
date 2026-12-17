#include "ble_api.h"

#include "api.h"
#include "crash_trace.h"
#include "nimble/porting/nimble/include/os/os_mbuf.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// JSON API over BLE on the engine service, same framing as OpenHaldex-S3
// ble_api.cpp so the app can reuse its BLEApi code:
//   write 4f480102: [flags][bytes...], flags bit0 = first fragment, bit1 = last
//   message: "<id> <METHOD> <path[?query]>\n<body>"
//   notify 4f480103: same framing, "<id> <code> <type>\n<body>"

namespace {

constexpr char kRxUuid[] = "4f480102-0000-4c44-8000-4f70656e4844";
constexpr char kTxUuid[] = "4f480103-0000-4c44-8000-4f70656e4844";
constexpr uint8_t kFlagFirst = 0x01;
constexpr uint8_t kFlagLast = 0x02;
constexpr size_t kMaxRequestBytes = 4096;
constexpr int kMbufReserve = 6;  // leave host buffers for RaceChrono frames
constexpr int kNotifyRetries = 100;

struct PendingRequest {
  uint16_t conn;
  String* message;
};

QueueHandle_t g_queue = nullptr;
NimBLEServer* g_server = nullptr;
NimBLECharacteristic* g_tx = nullptr;
uint16_t g_rx_conn = BLE_HS_CONN_HANDLE_NONE;
String* g_rx = nullptr;
uint32_t g_requests = 0;

void dropRx() {
  delete g_rx;
  g_rx = nullptr;
  g_rx_conn = BLE_HS_CONN_HANDLE_NONE;
}

class RxCallbacks final : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    const NimBLEAttValue& v = c->getValue();
    crashTraceStep(Step::ApiWrite, (uint16_t)v.size());
    if (v.size() == 0) {
      return;
    }
    const uint8_t flags = v.data()[0];
    const uint16_t conn = info.getConnHandle();
    if (flags & kFlagFirst) {
      dropRx();
      g_rx = new String();
      g_rx_conn = conn;
    }
    if (!g_rx || g_rx_conn != conn) {
      return;
    }
    if (g_rx->length() + v.size() - 1 > kMaxRequestBytes) {
      dropRx();
      return;
    }
    g_rx->concat((const char*)v.data() + 1, v.size() - 1);
    if (flags & kFlagLast) {
      PendingRequest req = {conn, g_rx};
      g_rx = nullptr;
      g_rx_conn = BLE_HS_CONN_HANDLE_NONE;
      if (xQueueSend(g_queue, &req, 0) != pdTRUE) {
        delete req.message;
      }
    }
  }
};
RxCallbacks g_rx_cb;

bool alive(uint16_t conn) { return g_server && g_server->getPeerInfoByHandle(conn).getConnHandle() == conn; }

void sendResponse(uint16_t conn, const String& header, const String& body) {
  uint16_t mtu = g_server->getPeerMTU(conn);
  if (mtu < 23) {
    mtu = 23;
  }
  const size_t chunk = (size_t)min<uint16_t>(mtu - 3, 512) - 1;
  const size_t total = header.length() + 1 + body.length();
  static uint8_t packet[513];
  size_t offset = 0;
  bool first = true;
  while (offset < total || first) {
    const size_t n = min(chunk, total - offset);
    for (size_t i = 0; i < n; i++) {
      const size_t pos = offset + i;
      packet[1 + i] = (uint8_t)(pos < header.length() ? header[pos]
                                : pos == header.length() ? '\n'
                                                         : body[pos - header.length() - 1]);
    }
    offset += n;
    packet[0] = (first ? kFlagFirst : 0) | (offset >= total ? kFlagLast : 0);
    first = false;
    int tries = 0;
    while (os_msys_num_free() < kMbufReserve || !g_tx->notify(packet, n + 1, conn)) {
      if (++tries >= kNotifyRetries || !alive(conn)) {
        return;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

void handle(uint16_t conn, const String& msg) {
  const int nl = msg.indexOf('\n');
  const String header = nl >= 0 ? msg.substring(0, nl) : msg;
  const String body = nl >= 0 ? msg.substring(nl + 1) : String();
  const int sp1 = header.indexOf(' ');
  const int sp2 = sp1 >= 0 ? header.indexOf(' ', sp1 + 1) : -1;
  if (sp1 < 0 || sp2 < 0) {
    sendResponse(conn, "0 400 application/json", "{\"error\":\"bad request\"}");
    return;
  }
  const String id = header.substring(0, sp1);
  const String method = header.substring(sp1 + 1, sp2);
  const String target = header.substring(sp2 + 1);
  const int q = target.indexOf('?');
  ApiResponse r;
  apiDispatch(method, q >= 0 ? target.substring(0, q) : target, q >= 0 ? target.substring(q + 1) : String(), body,
              r);
  sendResponse(conn, id + " " + String(r.code) + " " + r.type, r.body);
}

void requestTask(void*) {
  for (;;) {
    PendingRequest req;
    if (xQueueReceive(g_queue, &req, portMAX_DELAY) != pdTRUE) {
      continue;
    }
    g_requests++;
    handle(req.conn, *req.message);
    delete req.message;
  }
}

}  // namespace

bool bleApiAttach(NimBLEServer* server, NimBLEService* service) {
  g_server = server;
  NimBLECharacteristic* rx =
    service->createCharacteristic(kRxUuid, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  g_tx = service->createCharacteristic(kTxUuid, NIMBLE_PROPERTY::NOTIFY);
  if (!rx || !g_tx) {
    return false;
  }
  rx->setCallbacks(&g_rx_cb);
  g_queue = xQueueCreate(4, sizeof(PendingRequest));
  // 8 KB: /api/status builds a JsonDocument and Strings on this stack (OpenHaldex lesson).
  return g_queue && xTaskCreatePinnedToCore(requestTask, "bleApi", 8192, nullptr, 1, nullptr, 1) == pdPASS;
}

void bleApiOnDisconnect(uint16_t conn) {
  if (conn == g_rx_conn) {
    dropRx();
  }
}

uint32_t bleApiRequests() { return g_requests; }
