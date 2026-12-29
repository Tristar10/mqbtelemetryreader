#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// The bytes that wake a sleeping DJI Osmo Action camera, and how to recognise one.
// No Arduino dependencies: test/host/osmo_proto_test.cpp runs it on a computer.
// Sources: DJI's R SDK demo (github.com/dji-sdk/Osmo-GPS-Controller-Demo,
// ble_start_advertising) and github.com/retweakeverything/osmo-action-remote
// docs/PROTOCOL.md, which found that the sender needs a public Bluetooth address.

namespace osmo {

constexpr size_t kWakeSize = 9;  // manufacturer data: "WKP" + the camera's address, reversed

// "AA:BB:CC:DD:EE:FF" as written, most significant byte first.
inline bool parseAddress(const char* text, uint8_t out[6]) {
  if (!text || strlen(text) != 17) {
    return false;
  }
  uint8_t any = 0;
  for (int i = 0; i < 6; i++) {
    uint8_t v = 0;
    for (int k = 0; k < 2; k++) {
      const char c = text[i * 3 + k];
      const int d = c >= '0' && c <= '9' ? c - '0'
                    : c >= 'a' && c <= 'f' ? c - 'a' + 10
                    : c >= 'A' && c <= 'F' ? c - 'A' + 10
                                           : -1;
      if (d < 0) {
        return false;
      }
      v = (uint8_t)(v << 4 | d);
    }
    if (i < 5 && text[i * 3 + 2] != ':') {
      return false;
    }
    out[i] = v;
    any |= v;
  }
  return any != 0;
}

inline void wakeData(const uint8_t address[6], uint8_t out[kWakeSize]) {
  out[0] = 'W';
  out[1] = 'K';
  out[2] = 'P';
  for (int i = 0; i < 6; i++) {
    out[3 + i] = address[5 - i];
  }
}

// DJI's own check of a camera's advertised manufacturer data.
inline bool isCamera(const uint8_t* d, size_t n) { return n >= 5 && d[0] == 0xAA && d[1] == 0x08 && d[4] == 0xFA; }

}  // namespace osmo
