// Host test for include/relay_proto.h:
//   clang++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined -Iinclude \
//     test/host/relay_proto_test.cpp -o /tmp/relay_test && /tmp/relay_test
#include "relay_proto.h"

#include <stdio.h>

static int g_failed = 0;
#define CHECK(x) \
  do { \
    if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); g_failed++; } \
  } while (0)

static int makePacket(uint8_t* p, const uint32_t* pids, uint8_t n) {
  memset(p, 0, 12 + 13 * n);
  memcpy(p, "OHT1", 4);
  p[4] = 1;
  p[5] = n;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t* e = p + 12 + 13 * i;
    for (int b = 0; b < 4; b++) e[b] = (uint8_t)(pids[i] >> (8 * b));
    e[4] = 8;
    for (int b = 0; b < 8; b++) e[5 + b] = (uint8_t)((pids[i] & 0xFF) + b * 16);
  }
  return 12 + 13 * n;
}

int main() {
  const uint32_t all[8] = {0xFFFF0001, 0xFFFF0002, 0xFFFF0003, 0xFFFF0004,
                           0xFFFF0081, 0xFFFF0082, 0xFFFF0083, 0xFFFF0084};
  const uint32_t mixed[4] = {0xFFFF0084, 0xFFFF0082, 0xFFFF0081, 0xFFFF0083};
  const uint32_t partial[5] = {0xFFFF0001, 0xFFFF0081, 0xFFFF0082, 0xFFFF0083, 0xFFFF0085};
  uint8_t pkt[128], block[32], want[32];
  for (int i = 0; i < 32; i++) want[i] = (uint8_t)(0x81 + i / 8 + (i % 8) * 16);

  int len = makePacket(pkt, all, 8);
  CHECK(len == 116);
  memset(block, 0xAA, 32);
  CHECK(relay::extractBlock(pkt, len, block) && memcmp(block, want, 32) == 0);
  memset(block, 0xAA, 32);
  CHECK(!relay::extractBlock(pkt, len - 1, block) && block[0] == 0xAA);  // truncated
  len = makePacket(pkt, mixed, 4);
  CHECK(relay::extractBlock(pkt, len, block) && memcmp(block, want, 32) == 0);
  memset(block, 0xAA, 32);
  len = makePacket(pkt, all, 4);
  CHECK(!relay::extractBlock(pkt, len, block));  // ordinary 4-entry packet
  len = makePacket(pkt, partial, 5);
  CHECK(!relay::extractBlock(pkt, len, block) && block[0] == 0xAA);
  len = makePacket(pkt, all, 8);
  pkt[12 + 13 * 4 + 4] = 7;  // wrong entry length
  CHECK(!relay::extractBlock(pkt, len, block));

  uint8_t c[12];
  relay::buildOhc1(c, 7, 20);
  const uint8_t ohc1[12] = {'O', 'H', 'C', '1', 1, 1, 7, 20, 0, 0, 0, 0};
  CHECK(memcmp(c, ohc1, 12) == 0);

  CHECK(relay::nextRequestId(0, 0) == 1);
  CHECK(relay::nextRequestId(7, 7) == 8);
  CHECK(relay::nextRequestId(6, 7) == 8);
  CHECK(relay::nextRequestId(255, 255) == 1);
  CHECK(relay::nextRequestId(254, 255) == 1);
  CHECK(relay::nextRequestId(255, 1) == 2);

  uint8_t live[64];
  memset(live, 0x55, 64);
  relay::putLiveRelay(live, true, 45, want);
  CHECK(live[30] == 0x55 && live[31] == 2 && memcmp(live + 32, want, 32) == 0);
  CHECK(live[32 + relay::kBlockAckId] == want[29]);
  relay::putLiveRelay(live, true, 5079, want);
  CHECK(live[31] == 253);
  relay::putLiveRelay(live, true, 5080, want);
  CHECK(live[31] == 254);
  relay::putLiveRelay(live, true, 4000000000u, want);
  CHECK(live[31] == 254);
  relay::putLiveRelay(live, false, 0, want);
  CHECK(live[30] == 0x55 && live[31] == 255 && live[32] == 0 && live[63] == 0);

  printf(g_failed ? "%d FAILED\n" : "all passed\n", g_failed);
  return g_failed != 0;
}
