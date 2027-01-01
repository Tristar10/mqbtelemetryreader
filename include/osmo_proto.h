#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// The bytes that wake a sleeping DJI Osmo Action camera, how to recognise one, and
// the few messages of DJI's remote protocol (R SDK) needed to connect and put it to sleep.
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

// One message: AA, length, type, 4 reserved, number, CRC16, set, id, payload, CRC32.
constexpr size_t kMaxPayload = 64;
constexpr size_t kOverhead = 18;
constexpr uint8_t kNoAnswer = 0x00, kMustAnswer = 0x02, kAnswer = 0x20;

struct Message {
  uint8_t set, id, type;
  uint16_t seq;
  size_t size;  // of the payload
  uint8_t payload[kMaxPayload];
};

inline uint32_t crc(const uint8_t* d, size_t n, uint32_t poly) {
  uint32_t c = 0x3AA3;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) {
      c = c & 1 ? c >> 1 ^ poly : c >> 1;
    }
  }
  return c;
}
inline uint32_t crc16(const uint8_t* d, size_t n) { return crc(d, n, 0xA001); }
inline uint32_t crc32(const uint8_t* d, size_t n) { return crc(d, n, 0xEDB88320); }

// Returns the length, 0 if the payload is too long. `out` needs kMaxPayload + kOverhead.
inline size_t encode(const Message& m, uint8_t* out) {
  if (m.size > kMaxPayload) {
    return 0;
  }
  const size_t n = m.size + kOverhead;
  memset(out, 0, 14);
  out[0] = 0xAA;
  out[1] = (uint8_t)n;
  out[2] = (uint8_t)(n >> 8);
  out[3] = m.type;
  out[8] = (uint8_t)m.seq;
  out[9] = (uint8_t)(m.seq >> 8);
  const uint32_t head = crc16(out, 10);
  out[10] = (uint8_t)head;
  out[11] = (uint8_t)(head >> 8);
  out[12] = m.set;
  out[13] = m.id;
  memcpy(out + 14, m.payload, m.size);
  const uint32_t all = crc32(out, n - 4);
  for (int i = 0; i < 4; i++) {
    out[n - 4 + i] = (uint8_t)(all >> (8 * i));
  }
  return n;
}

// One notification holds one message. Longer payloads than we use are cut, not refused.
inline bool decode(const uint8_t* d, size_t n, Message& m) {
  if (n < kOverhead || d[0] != 0xAA || ((d[1] | d[2] << 8) & 0x3FF) != (int)n) {
    return false;
  }
  const uint32_t head = crc16(d, 10), all = crc32(d, n - 4);
  if (d[10] != (uint8_t)head || d[11] != (uint8_t)(head >> 8)) {
    return false;
  }
  for (int i = 0; i < 4; i++) {
    if (d[n - 4 + i] != (uint8_t)(all >> (8 * i))) {
      return false;
    }
  }
  m.type = d[3];
  m.seq = (uint16_t)(d[8] | d[9] << 8);
  m.set = d[12];
  m.id = d[13];
  m.size = n - kOverhead < kMaxPayload ? n - kOverhead : kMaxPayload;
  memcpy(m.payload, d + 14, m.size);
  return true;
}

// "This is remote <own address>, may I connect?" The camera may ask on its screen the first time.
inline Message connectRequest(const uint8_t own[6], uint16_t code, uint16_t seq) {
  Message m = {0x00, 0x19, kMustAnswer, seq, 33, {}};
  memcpy(m.payload, own + 2, 4);  // device id: must stay the same, so taken from the address
  m.payload[4] = 6;
  memcpy(m.payload + 5, own, 6);
  m.payload[27] = (uint8_t)code;
  m.payload[28] = (uint8_t)(code >> 8);
  return m;
}
enum class Verdict { None, Approved, Rejected };
// The camera's answer, or its own request coming back with the person's decision.
inline Verdict verdict(const Message& m) {
  if (m.set != 0x00 || m.id != 0x19) {
    return Verdict::None;
  }
  if (m.type & kAnswer) {
    return m.size > 4 && m.payload[4] != 0 ? Verdict::Rejected : Verdict::None;
  }
  if (m.size < 29 || m.payload[26] != 2) {
    return Verdict::None;
  }
  return m.payload[27] == 0 && m.payload[28] == 0 ? Verdict::Approved : Verdict::Rejected;
}
inline Message acceptVerdict(const uint8_t own[6], uint16_t seq) {
  Message m = {0x00, 0x19, kAnswer, seq, 9, {}};
  memcpy(m.payload, own + 2, 4);
  return m;
}
// Status now and on every change.
inline Message subscribeStatus(uint16_t seq) { return {0x1D, 0x05, kNoAnswer, seq, 6, {3, 20}}; }
inline Message sleep(uint16_t seq) { return {0x00, 0x1A, kMustAnswer, seq, 1, {3}}; }
inline bool sleepAgreed(const Message& m, uint16_t seq) {
  return m.set == 0x00 && m.id == 0x1A && (m.type & kAnswer) && m.seq == seq && m.size > 0 && m.payload[0] == 0;
}
// 1 awake, 0 asleep, -1 not a status message.
inline int awake(const Message& m) {
  return m.set == 0x1D && m.id == 0x02 && m.size >= 37 ? m.payload[28] != 3 : -1;
}

}  // namespace osmo
