#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Byte layouts of the OpenHaldex relay (OpenHaldex-S3 docs/HALDEX_RELAY.md).
// Pure functions, no Arduino: test/host/relay_proto_test.cpp checks them on the Mac.

namespace relay {

// OHT1 carries one 32-byte block as PIDs 0xFFFF0081-0084, all in one packet.
constexpr uint32_t kFirstPid = 0xFFFF0081UL;
constexpr uint8_t kPidCount = 4;
constexpr size_t kBlockSize = 32;
constexpr size_t kBlockAckId = 29;  // id of the last OHC1 OpenHaldex accepted, 0 = none

constexpr size_t kOhc1Size = 12;
constexpr uint8_t kCmdBluetoothLease = 1;

// App live characteristic 4f480104: engine values, block age, block.
constexpr size_t kLiveEngineSize = 31;
constexpr size_t kLiveSize = 64;

// Copies the block out of an OHT1 packet. False (out untouched) unless all four
// parts are in this packet, so a block never mixes two moments.
inline bool extractBlock(const uint8_t* pkt, int len, uint8_t out[kBlockSize]) {
  if (len < 12 || pkt[5] > 8 || len < 12 + 13 * pkt[5]) {
    return false;
  }
  uint8_t block[kBlockSize];
  uint8_t have = 0;
  for (uint8_t i = 0; i < pkt[5]; i++) {
    const uint8_t* e = pkt + 12 + 13 * i;
    const uint32_t pid =
      (uint32_t)e[0] | ((uint32_t)e[1] << 8) | ((uint32_t)e[2] << 16) | ((uint32_t)e[3] << 24);
    if (pid < kFirstPid || pid >= kFirstPid + kPidCount || e[4] != 8) {
      continue;
    }
    const uint8_t part = (uint8_t)(pid - kFirstPid);
    memcpy(block + 8 * part, e + 5, 8);
    have |= (uint8_t)(1u << part);
  }
  if (have != 0x0F) {
    return false;
  }
  memcpy(out, block, kBlockSize);
  return true;
}

inline void buildOhc1(uint8_t out[kOhc1Size], uint8_t id, uint8_t seconds) {
  memset(out, 0, kOhc1Size);
  memcpy(out, "OHC1", 4);
  out[4] = 1;
  out[5] = kCmdBluetoothLease;
  out[6] = id;
  out[7] = seconds;
}

// 1-255, never 0. Also skips the id OpenHaldex reports as accepted: after a
// restart of this board the same id would count as acknowledged at once,
// without OpenHaldex having acted on it.
inline uint8_t nextRequestId(uint8_t last, uint8_t accepted) {
  uint8_t id = last;
  do {
    id++;
  } while (id == 0 || id == accepted);
  return id;
}

// Live bytes 31-63. Byte 31: age in 20 ms steps, 254 = 5.08 s or more, 255 = none.
inline void putLiveRelay(uint8_t live[kLiveSize], bool have, uint32_t age_ms, const uint8_t block[kBlockSize]) {
  if (!have) {
    live[kLiveEngineSize] = 255;
    memset(live + kLiveEngineSize + 1, 0, kBlockSize);
    return;
  }
  const uint32_t steps = age_ms / 20;
  live[kLiveEngineSize] = (uint8_t)(steps > 254 ? 254 : steps);
  memcpy(live + kLiveEngineSize + 1, block, kBlockSize);
}

}  // namespace relay
