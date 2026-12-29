// Host test for include/osmo_proto.h:
//   clang++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined -Iinclude \
//     test/host/osmo_proto_test.cpp -o /tmp/osmo_test && /tmp/osmo_test
#include "osmo_proto.h"

static int g_failed = 0;
#define CHECK(x) \
  do { \
    if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); g_failed++; } \
  } while (0)

int main() {
  // The example in osmo-action-remote docs/PROTOCOL.md, without the length and type bytes 0A FF.
  uint8_t mac[6], data[osmo::kWakeSize];
  CHECK(osmo::parseAddress("AA:BB:CC:DD:EE:FF", mac));
  osmo::wakeData(mac, data);
  const uint8_t want[osmo::kWakeSize] = {0x57, 0x4B, 0x50, 0xFF, 0xEE, 0xDD, 0xCC, 0xBB, 0xAA};
  CHECK(memcmp(data, want, sizeof(want)) == 0);
  CHECK(osmo::parseAddress("0a:1b:2c:3d:4e:5f", mac) && mac[0] == 0x0A && mac[5] == 0x5F);

  CHECK(!osmo::parseAddress(nullptr, mac));
  CHECK(!osmo::parseAddress("", mac));
  CHECK(!osmo::parseAddress("AA:BB:CC:DD:EE", mac));
  CHECK(!osmo::parseAddress("AA:BB:CC:DD:EE:FG", mac));
  CHECK(!osmo::parseAddress("AA-BB-CC-DD-EE-FF", mac));
  CHECK(!osmo::parseAddress("AA:BB:CC:DD:EE:FF0", mac));
  CHECK(!osmo::parseAddress("00:00:00:00:00:00", mac));

  const uint8_t camera[6] = {0xAA, 0x08, 0x14, 0x00, 0xFA, 0x00}, other[5] = {0x4C, 0x00, 0x02, 0x15, 0xFA};
  CHECK(osmo::isCamera(camera, 6));
  CHECK(!osmo::isCamera(camera, 4));
  CHECK(!osmo::isCamera(other, 5));
  printf(g_failed ? "%d failed\n" : "all passed\n", g_failed);
  return g_failed != 0;
}
