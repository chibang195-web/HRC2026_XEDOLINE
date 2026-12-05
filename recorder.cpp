#include "recorder.h"
#include <Arduino.h>
#include "logger.h"

namespace recorder {

struct Rec {
  uint16_t tick;
  uint8_t  raw, state;
  int8_t   pwmL, pwmR, err10;
  uint8_t  flags;
};
static_assert(sizeof(Rec) == 8, "Rec phai 8 byte");

static const uint32_t PRE_START = 125;     // 0.5 s truoc khi xuat phat
static Rec*     buf = nullptr;
static uint32_t cap = 0;
static uint32_t written = 0;               // tong so ban ghi tu luc bat nguon
static uint32_t runStart = 0;

static int8_t sat8(int v) { return (int8_t)(v > 127 ? 127 : (v < -127 ? -127 : v)); }

bool begin() {
  if (psramFound()) {
    cap = 90u * 250u;                        // 90 s -> 180 KB
    buf = (Rec*)ps_malloc(cap * sizeof(Rec));
  }
  if (!buf) {
    cap = 3000;                              // khong co PSRAM: 12 s trong RAM thuong
    buf = (Rec*)malloc(cap * sizeof(Rec));
  }
  if (!buf) cap = 0;
  return cap > 0;
}

void log(uint16_t tick, const RobotContext& ctx, const MotorCommand& cmd, bool button) {
  if (!cap) return;
  Rec& r = buf[written % cap];
  r.tick = tick;
  r.raw = ctx.raw;
  r.state = (uint8_t)ctx.state;
  r.pwmL = sat8(cmd.pwmL / 2);
  r.pwmR = sat8(cmd.pwmR / 2);
  r.err10 = sat8((int)lroundf(ctx.run.ctl.lastErr * 10.0f));
  r.flags = (uint8_t)((ctx.run.inverted ? 1 : 0) | (ctx.run.armed ? 2 : 0) | (button ? 4 : 0) |
                      (cmd.brake ? 8 : 0) | (cmd.coast ? 16 : 0));
  written++;
}

void markRunStart() { runStart = written > PRE_START ? written - PRE_START : 0; }

uint32_t count() { return written < cap ? written : cap; }

void dump(const Params& p) {
  uint32_t first = written > cap ? written - cap : 0;
  if (runStart > first) first = runStart;
  logger::logfWait("# HRC2026 recorder v1, %lu ban ghi, 4 ms/ban ghi\n", (unsigned long)(written - first));
  logger::logfWait("# params mmPerPwm=%.4f pwmDead=%.2f tauMs=%.1f\n", p.mmPerPwm, p.pwmDead, p.tauMs);
  logger::logfWait("tick,raw,state,pwmL,pwmR,err10,flags\n");
  for (uint32_t i = first; i < written; i++) {
    const Rec& r = buf[i % cap];
    logger::logfWait("%u,%u,%u,%d,%d,%d,%u\n", r.tick, r.raw, r.state, r.pwmL, r.pwmR, r.err10, r.flags);
  }
  logger::logfWait("# END\n");
}

}  // namespace recorder
