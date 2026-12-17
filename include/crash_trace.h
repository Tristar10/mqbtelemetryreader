#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

// Keeps what both CPU cores were doing when the firmware crashed or froze
// (call addresses, decode with addr2line and the matching firmware.elf). The
// framework's own core dump doesn't reliably end up in flash on this board.

void crashTraceInit();  // early in setup(): saves a trace left by the last run, arms the next
void crashTraceWriteJson(JsonObject out);  // GET /api/crash
