#include "crash_trace.h"

#include <Preferences.h>
#include <esp_cpu_utils.h>
#include <esp_debug_helpers.h>
#include <xtensa_context.h>

#include "version.h"

extern "C" void* g_exc_frames[];  // IDF panic handler: register frame per core

namespace {

constexpr uint32_t kMagic = 0x54524331;  // "TRC1"
constexpr uint8_t kDepth = 24;

struct Trace {
  uint32_t magic;
  uint32_t uptime_ms;
  int32_t core;
  char version[12];
  char reason[48];
  char task[2][16];
  uint32_t pc[2][kDepth];
};

RTC_NOINIT_ATTR Trace g_rtc;
Trace g_last = {};

constexpr uint32_t kStepMagic = 0x53545031;  // "STP1"
constexpr uint8_t kSteps = 24;
struct StepEntry {
  uint32_t ms;
  uint16_t arg;
  uint8_t step;
  uint8_t count;
};
struct Steps {
  uint32_t magic;
  uint32_t next;
  StepEntry e[kSteps];
};
RTC_NOINIT_ATTR Steps g_steps;
Steps g_prev_steps = {};
portMUX_TYPE g_step_lock = portMUX_INITIALIZER_UNLOCKED;

const char* stepName(uint8_t s) {
  static const char* const names[] = {"?", "connect", "dataLenDone", "connParamsDone", "advRestarted", "mtu",
                                      "connParamsUpdated", "phyUpdated", "disconnect", "subscribeEngine",
                                      "subscribeCan", "readStart", "readDone", "engineNotify", "engineNotifyDone",
                                      "apiWrite", "rcNotify", "rcNotifyDone"};
  return s < sizeof(names) / sizeof(names[0]) ? names[s] : "?";
}

void IRAM_ATTR copyText(char* out, size_t size, const char* in) {
  size_t i = 0;
  for (; in && in[i] && i + 1 < size; i++) {
    out[i] = in[i];
  }
  out[i] = 0;
}

void IRAM_ATTR walk(const void* frame, uint32_t* out) {
  if (!frame) {
    return;
  }
  const XtExcFrame* f = (const XtExcFrame*)frame;
  esp_backtrace_frame_t s = {};
  s.pc = f->pc;
  s.sp = f->a1;
  s.next_pc = f->a0;
  s.exc_frame = f;
  out[0] = esp_cpu_process_stack_pc(s.pc);
  for (uint8_t i = 1; i < kDepth && s.next_pc != 0; i++) {
    if (!esp_backtrace_get_next_frame(&s)) {
      return;
    }
    out[i] = esp_cpu_process_stack_pc(s.pc);
  }
}

void IRAM_ATTR onPanic(arduino_panic_info_t* info, void*) {
  static bool s_entered = false;  // the core dump can freeze and re-enter: keep the first fault
  if (s_entered) {
    return;
  }
  s_entered = true;
  g_rtc.magic = 0;
  for (uint8_t c = 0; c < 2; c++) {
    for (uint8_t i = 0; i < kDepth; i++) {
      g_rtc.pc[c][i] = 0;
    }
    g_rtc.task[c][0] = 0;
  }
  g_rtc.uptime_ms = (uint32_t)(esp_timer_get_time() / 1000);
  g_rtc.core = info->core;
  copyText(g_rtc.version, sizeof(g_rtc.version), MTR_VERSION);
  copyText(g_rtc.reason, sizeof(g_rtc.reason), info->reason);
  g_rtc.magic = kMagic;  // set first: a second fault below still leaves this much
  for (uint8_t c = 0; c < 2; c++) {
    const TaskHandle_t t = xTaskGetCurrentTaskHandleForCore(c);
    copyText(g_rtc.task[c], sizeof(g_rtc.task[c]), t ? pcTaskGetName(t) : nullptr);
  }
  walk(g_exc_frames[info->core & 1], g_rtc.pc[info->core & 1]);
  walk(g_exc_frames[(info->core & 1) ^ 1], g_rtc.pc[(info->core & 1) ^ 1]);
}

void terminate(Trace& t) {
  t.version[sizeof(t.version) - 1] = 0;
  t.reason[sizeof(t.reason) - 1] = 0;
  t.task[0][sizeof(t.task[0]) - 1] = 0;
  t.task[1][sizeof(t.task[1]) - 1] = 0;
}

}  // namespace

void crashTraceInit() {
  Preferences p;
  if (g_rtc.magic == kMagic) {
    g_last = g_rtc;
    if (p.begin("mtrcrash", false)) {
      p.putBytes("trace", &g_last, sizeof(g_last));
      p.end();
    }
  } else if (p.begin("mtrcrash", true)) {
    if (p.getBytesLength("trace") != sizeof(g_last) || p.getBytes("trace", &g_last, sizeof(g_last)) != sizeof(g_last)) {
      g_last = {};
    }
    p.end();
  }
  terminate(g_last);
  g_rtc.magic = 0;
  if (g_steps.magic == kStepMagic) {
    g_prev_steps = g_steps;
  }
  memset(&g_steps, 0, sizeof(g_steps));
  g_steps.magic = kStepMagic;
  set_arduino_panic_handler(onPanic, nullptr);
}

void crashTraceStep(Step s, uint16_t arg) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&g_step_lock);
  const uint32_t last = (g_steps.next + kSteps - 1) % kSteps;
  StepEntry& l = g_steps.e[last];
  if (g_steps.next != 0 && l.step == (uint8_t)s && l.arg == arg) {
    l.ms = now;
    if (l.count < 255) {
      l.count++;
    }
  } else {
    g_steps.e[g_steps.next % kSteps] = {now, arg, (uint8_t)s, 1};
    g_steps.next++;
  }
  portEXIT_CRITICAL(&g_step_lock);
}

void crashTraceWriteJson(JsonObject out) {
  // Previous run's last steps (oldest first): ms since its boot, step, arg, repeats.
  JsonArray steps = out["stepsBeforeReset"].to<JsonArray>();
  if (g_prev_steps.magic == kStepMagic) {
    const uint32_t n = g_prev_steps.next < kSteps ? g_prev_steps.next : kSteps;
    for (uint32_t i = g_prev_steps.next - n; i < g_prev_steps.next; i++) {
      const StepEntry& e = g_prev_steps.e[i % kSteps];
      char line[64];
      snprintf(line, sizeof(line), "%lu %s %u x%u", (unsigned long)e.ms, stepName(e.step), e.arg, e.count);
      steps.add(line);
    }
  }
  out["have"] = g_last.magic == kMagic;
  if (g_last.magic != kMagic) {
    return;
  }
  out["version"] = g_last.version;
  out["uptimeMs"] = g_last.uptime_ms;
  out["reason"] = g_last.reason;
  out["core"] = g_last.core;
  for (uint8_t c = 0; c < 2; c++) {
    JsonObject o = out[c ? "core1" : "core0"].to<JsonObject>();
    o["task"] = g_last.task[c];
    String s;
    for (uint8_t i = 0; i < kDepth && g_last.pc[c][i]; i++) {
      char h[12];
      snprintf(h, sizeof(h), "%s0x%08lx", i ? " " : "", (unsigned long)g_last.pc[c][i]);
      s += h;
    }
    o["trace"] = s;
  }
}
