#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Keeps what both CPU cores were doing when the firmware crashed or froze
// (call addresses, decode with addr2line and the matching firmware.elf). The
// framework's own core dump doesn't reliably end up in flash on this board.

void crashTraceInit();  // early in setup(): saves a trace left by the last run, arms the next
void crashTraceWriteJson(JsonObject out);  // GET /api/crash

// Steps kept across any reset, even one where no crash handler runs: the last
// ones before a freeze show where it happened. Repeats of the same step only
// update its count and time.
enum class Step : uint8_t {
  Connect = 1, DataLenDone, ConnParamsDone, AdvRestarted, Mtu, ConnParamsUpdated, PhyUpdated, Disconnect,
  SubscribeEngine, SubscribeCan, ReadStart, ReadDone, EngineNotify, EngineNotifyDone, ApiWrite, RcNotify, RcNotifyDone,
};
void crashTraceStep(Step s, uint16_t arg = 0);
