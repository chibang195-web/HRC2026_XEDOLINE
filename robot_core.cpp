#include "robot_core.h"
#include "fsm.h"
#include <math.h>
#include <stddef.h>

using namespace sensors;

const char* stateName(State s) {
  static const char* const N[] = {"WAIT", "COUNT", "FOLLOW", "ACUTE", "PROBE", "ALIGN", "TURN",
                                  "GAP", "SEARCH", "UTURN", "AVOID", "FINISH", "STOP"};
  static_assert(sizeof(N) / sizeof(N[0]) == (size_t)State::COUNT, "stateName thieu/thua ten");
  uint8_t i = (uint8_t)s;
  return i < (uint8_t)State::COUNT ? N[i] : "?";
}

const char* evName(Ev e) {
  static const char* const N[] = {
    "TU XUAT PHAT (thay vach)", "XUAT PHAT BANG NUT", "BAT DAU LUOT", "DUNG KHAN CAP (nut)",
    "TOAN DEN QUA LAU (nhac xe?)",
    "VAO VUNG DAO MAU", "RA VUNG DAO MAU",
    "NUT GIAO", "GOC", "GOC NHON: theo nhanh chinh", "GOC NHON: quay ve nhanh phu",
    "GOC NHON: bao nham", "VACH NGANG -> di thang",
    "VE NUT GIAO (backtrack)", "DUONG CUT -> quay dau", "HET LINE PHIA TRUOC -> di thang",
    "BAT LAI LINE", "VANG KHOI LINE -> tim", "TIM THAY LINE", "TIM QUA LAU -> dung",
    "QUAY KHONG THAY LINE -> tim", "MAT NGOAI BAT LINE -> quay cham ve S4", "QUAY DAU XONG", "QUAY DAU THAT BAI -> dung",
    "ARM VE DICH", "DICH: du quang sau arm -> phanh", "DICH: het line -> phanh",
    "DICH: vach vien o", "DA DUNG TRONG O DICH",
    "VAT CAN -> dung (chua co vong qua)", "STACK DAY -> bo nut cu nhat"};
  static_assert(sizeof(N) / sizeof(N[0]) == (size_t)Ev::COUNT, "evName thieu/thua ten");
  uint8_t i = (uint8_t)e;
  return i < (uint8_t)Ev::COUNT ? N[i] : "?";
}

void EventRing::push(const RobotEvent& e) {
  uint8_t next = (uint8_t)((head + 1) % N);
  if (next == tail) { dropped++; return; }
  buf[head] = e;
  head = next;
}

bool EventRing::pop(RobotEvent& e) {
  if (tail == head) return false;
  e = buf[tail];
  tail = (uint8_t)((tail + 1) % N);
  return true;
}

bool isRunning(State s) {
  return s != State::WAIT_START && s != State::COUNTDOWN && s != State::STOPPED;
}

void setState(RobotContext& ctx, State s) {
  ctx.state = s;
  ctx.stateStartMs = ctx.nowMs;
  ctx.stateStartMm = ctx.odo.pathMm;
  ctx.stateStartDeg = ctx.odo.headingDeg;
}

void emit(RobotContext& ctx, Ev code, char a, int16_t v) {
  RobotEvent e;
  e.t_ms = ctx.nowMs - ctx.run.runStartMs;
  e.code = code;
  e.raw = ctx.raw;
  e.a = a;
  e.v = v;
  ctx.events.push(e);
}

float stateMm(const RobotContext& ctx)  { return ctx.odo.pathMm - ctx.stateStartMm; }
float stateDeg(const RobotContext& ctx) { return fabsf(ctx.odo.headingDeg - ctx.stateStartDeg); }
uint32_t stateMs(const RobotContext& ctx) { return ctx.nowMs - ctx.stateStartMs; }

void robotInit(RobotContext& ctx, const Params& p) {
  ctx = RobotContext{};
  ctx.p = p;
}

// Phat hien vao/ra vung dao mau: chi xet khi dang bam line (FOLLOW / ACUTE_PREP).
// Khong xet trong ALIGN/TURN/UTURN/GAP/SEARCH (quet xien qua 2 nhanh nga 3/4 de bat nham dao mau);
// PROBE tu dem probeInvTicks va xu ly trong decideJunction.
static void updateInversion(RobotContext& ctx) {
  RunState& r = ctx.run;
  State s = ctx.state;
  if ((s != State::FOLLOW && s != State::ACUTE_PREP) ||
      (r.armed && ctx.p.finMode == FinishMode::RUN)) {
    r.invTicks = 0;
    return;
  }
  float c;
  bool ok = r.inverted ? singleLine(ctx.raw, c) : singleLine(invert(ctx.raw), c);
  if (ok && fabsf(c - r.ctl.lastErr) > ctx.p.invContMax) ok = false;   // phai lien tuc
  r.invTicks = ok ? (uint8_t)(r.invTicks + 1) : 0;
  if (r.invTicks >= ctx.p.invConfirm) {
    fsm::setInverted(ctx, !r.inverted);
    fsm::resumeFollow(ctx, true);
  }
}

MotorCommand robotStep(RobotContext& ctx, const SensorInput& in) {
  const Params& p = ctx.p;
  ctx.nowMs = in.now_us / 1000u;
  float dt = (float)in.dt_us * 1e-6f;
  if (dt < 0.0005f) dt = 0.0005f;
  if (dt > 0.05f) dt = 0.05f;

  float path0 = ctx.odo.pathMm;
  ctx.odo.update(ctx.lastCmd, dt, p);      // lenh cua chu ky truoc da tac dung trong dt
  float ds = ctx.odo.pathMm - path0;

  ctx.raw = maskFromIr(in.ir);
  RunState& r = ctx.run;

  // ---- Nut bam ----
  if (in.button) {
    if (ctx.state == State::WAIT_START)   { emit(ctx, Ev::BUTTON_START); setState(ctx, State::COUNTDOWN); }
    else if (ctx.state == State::STOPPED) { setState(ctx, State::WAIT_START); ctx.lineStable = false; }
    else if (isRunning(ctx.state))        { emit(ctx, Ev::ESTOP); setState(ctx, State::STOPPED); }
  }
  bool running = isRunning(ctx.state);

  if (running) updateInversion(ctx);
  r.lineMask = r.inverted ? invert(ctx.raw) : ctx.raw;
  ctx.feat = extract(r.lineMask, r.ctl.lastErr, p.acuteMinSep);

  // ---- An toan: toan den lau (bi nhac len) ----
  if (running && !r.inverted && ctx.raw == ALL) {
    if (!r.allBlack) { r.allBlack = true; r.allBlackSinceMs = ctx.nowMs; }
    else if (ctx.nowMs - r.allBlackSinceMs >= p.liftMs) { emit(ctx, Ev::LIFTED); setState(ctx, State::STOPPED); }
  } else {
    r.allBlack = false;
  }

  MotorCommand cmd;
  switch (ctx.state) {
    case State::WAIT_START: {
      cmd = coastCmd();
      float c;
      bool line = singleLine(ctx.raw, c) || singleLine(invert(ctx.raw), c);
      if (p.autoStart && !ctx.autoStartUsed && !in.inhibitAutoStart && line) {
        if (!ctx.lineStable) { ctx.lineStable = true; ctx.lineStableSinceMs = ctx.nowMs; }
        else if (ctx.nowMs - ctx.lineStableSinceMs >= p.autoStartStableMs) {
          emit(ctx, Ev::AUTO_START);
          fsm::startRun(ctx);
        }
      } else {
        ctx.lineStable = false;
      }
      break;
    }
    case State::COUNTDOWN:
      cmd = coastCmd();
      if (stateMs(ctx) >= p.countdownMs) fsm::startRun(ctx);
      break;
    case State::STOPPED:
      cmd = (stateMs(ctx) < p.stopBrakeMs) ? brakeCmd() : coastCmd();
      break;
    default:
      cmd = fsm::step(ctx, in, dt, ds);
      break;
  }
  ctx.lastCmd = cmd;
  return cmd;
}
