// Host test for include/osmo_proto.h:
//   clang++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined -Iinclude \
//     test/host/osmo_proto_test.cpp -o /tmp/osmo_test && /tmp/osmo_test
#include "osmo_proto.h"

static int g_failed = 0;
#define CHECK(x) \
  do { \
    if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); g_failed++; } \
  } while (0)

// DJI's own example message (video mode), from their protocol document.
static void testMessages() {
  const uint8_t dji[27] = {0xAA, 0x1B, 0x00, 0x01, 0, 0, 0, 0, 0x05, 0x00, 0x57, 0xEE, 0x1D, 0x04,
                           0x00, 0x00, 0x33, 0xFF, 0x0A, 0x01, 0x47, 0x39, 0x36, 0xF4, 0xFA, 0xE1, 0xD0};
  osmo::Message m = {};
  CHECK(osmo::decode(dji, sizeof(dji), m));
  CHECK(m.set == 0x1D && m.id == 0x04 && m.type == 1 && m.seq == 5 && m.size == 9 && m.payload[4] == 0x0A);
  uint8_t out[osmo::kMaxPayload + osmo::kOverhead];
  CHECK(osmo::encode(m, out) == sizeof(dji) && memcmp(out, dji, sizeof(dji)) == 0);
  for (size_t i = 0; i < sizeof(dji); i++) {
    uint8_t bad[27];
    memcpy(bad, dji, sizeof(bad));
    bad[i] ^= 0x10;
    CHECK(!osmo::decode(bad, sizeof(bad), m) || i == 2);  // only 10 bits of the length count
    CHECK(!osmo::decode(dji, i, m));
  }

  const uint8_t own[6] = {0xE8, 0xF6, 0x01, 0x02, 0x03, 0x04};
  size_t n = osmo::encode(osmo::connectRequest(own, 0x1234, 7), out);
  CHECK(n == 51 && osmo::decode(out, n, m) && m.seq == 7 && m.type == 2);
  CHECK(m.payload[0] == 1 && m.payload[3] == 4 && m.payload[4] == 6 && memcmp(m.payload + 5, own, 6) == 0);
  CHECK(m.payload[26] == 0 && m.payload[27] == 0x34 && m.payload[28] == 0x12);

  // The next ones have the shape of what a real Action 6 answered the iPhone.
  osmo::Message yes = {0x00, 0x19, 0x20, 7, 9, {0x55, 0xFF}};
  CHECK(osmo::verdict(yes) == osmo::Verdict::None);
  yes.payload[4] = 1;
  CHECK(osmo::verdict(yes) == osmo::Verdict::Rejected);
  osmo::Message asks = {0x00, 0x19, 0x02, 9, 33, {0x55, 0xFF}};
  CHECK(osmo::verdict(asks) == osmo::Verdict::None);
  asks.payload[26] = 2;
  CHECK(osmo::verdict(asks) == osmo::Verdict::Approved);
  asks.payload[27] = 1;
  CHECK(osmo::verdict(asks) == osmo::Verdict::Rejected);

  osmo::Message slept = {0x00, 0x1A, 0x20, 11, 1, {0}};
  CHECK(osmo::sleepAgreed(slept, 11) && !osmo::sleepAgreed(slept, 12));
  slept.payload[0] = 1;
  CHECK(!osmo::sleepAgreed(slept, 11));
  osmo::Message status = {0x1D, 0x02, 0x00, 1, 37, {1, 1, 0x0A, 7}};
  CHECK(osmo::awake(status) == 1);
  status.payload[28] = 3;
  CHECK(osmo::awake(status) == 0);
  CHECK(osmo::awake(slept) == -1);
}

int main() {
  testMessages();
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
