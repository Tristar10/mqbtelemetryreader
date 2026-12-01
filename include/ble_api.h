#pragma once

#include <NimBLEDevice.h>

// JSON API (see api.h) over BLE on the engine service 4f480101, characteristics
// 4f480102 (write) / 4f480103 (notify). Called from rc_ble.cpp while it builds
// the GATT server.
bool bleApiAttach(NimBLEServer* server, NimBLEService* service);
void bleApiOnDisconnect(uint16_t conn);
uint32_t bleApiRequests();
