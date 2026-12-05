// ============================================================================
//  FILE XUAT TU DONG tu XEDOLINE/ (2026-12-05 11:17) boi tools/export_arduino.ps1
//  KHONG sua o day: sua trong XEDOLINE/ roi xuat lai.
//
//  Arduino IDE (core esp32 >= 3.x), Tools:
//    Board: ESP32S3 Dev Module        Flash Size: 16MB (128Mb)
//    PSRAM: OPI PSRAM                 Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
//    USB CDC On Boot: Enabled         USB Mode: Hardware CDC and JTAG
//    Upload Speed: 921600             Serial Monitor: 115200, "Newline"
// ============================================================================
/*
 * HRC 2026 - ROBOT DO LINE | ESP32-S3-N16R8 + DRV8833 + 7x TCRT5000 (digital, S4 o giua)
 * Phan Arduino: doc phan cung -> robotStep() (lib/robot_core, C++ thuan) -> ghi driver.
 * Vong dieu khien co dinh 250 Hz. Log khong bao gio chan vong lap.
 *
 * Xuat phat: bat nguon trong o START, cam bien thay vach on dinh 300 ms -> tu chay.
 *            Hoac bam BOOT (sau 300 ms). Dang chay bam BOOT = dung khan. Da dung bam = cho luot moi.
 * Console: go "h" + Enter (xem console.h).
 */
#include <Arduino.h>
#include <esp_system.h>
#include "robot_core.h"
#include "board_pins.h"
#include "motors_drv8833.h"
#include "line_sensors.h"
#include "srf05.h"
#include "logger.h"
#include "recorder.h"
#include "console.h"

static const uint32_t LOOP_US = 4000;   // 250 Hz

static Params       params;
static RobotContext ctx;

static const char* resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_SW:       return "SOFTWARE";
    case ESP_RST_PANIC:    return "PANIC (loi chuong trinh)";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "WATCHDOG";
    case ESP_RST_BROWNOUT: return "BROWNOUT (sut ap: kiem tra pin, them tu 100-470uF gan DRV8833)";
    case ESP_RST_USB:      return "USB";
    case ESP_RST_EXT:      return "EXTERNAL";
    default:               return "KHAC";
  }
}

// Chong doi nut BOOT: tra ve true dung 1 lan khi vua bam
static bool buttonPressed(uint32_t nowMs) {
  static int last = HIGH;
  static uint32_t changedAt = 0;
  int r = digitalRead(pins::BUTTON);
  if (r != last && nowMs - changedAt > 30) {
    changedAt = nowMs;
    last = r;
    return r == LOW;
  }
  return false;
}

static void printEvents() {
  RobotEvent e;
  while (ctx.events.pop(e)) {
    char bits[9];
    sensors::toBits(e.raw, bits);
    char arg[16] = "";
    if (e.code == Ev::JUNCTION)
      snprintf(arg, sizeof(arg), "%c%c%c -> %c", (e.v & 1) ? 'L' : '-', (e.v & 2) ? 'S' : '-', (e.v & 4) ? 'R' : '-', e.a);
    else if (e.code == Ev::BACKTRACK)
      snprintf(arg, sizeof(arg), "%c (re %c)", e.a, (char)e.v);
    else if (e.code == Ev::CORNER || e.code == Ev::ACUTE_TURN)
      snprintf(arg, sizeof(arg), "%c #%d", e.a, e.v);
    else if (e.a)
      snprintf(arg, sizeof(arg), "%c", e.a);
    // K = so nut trong stack DFS, BT = dang quay ve nut giao (backtrack)
    logger::logf("[%6lu ms] %-34s %-10s raw:%s path:%5.0f J:%d C:%d K:%d%s\n", (unsigned long)e.t_ms,
                 evName(e.code), arg, bits, ctx.odo.pathMm, ctx.run.nav.junctionCount, ctx.run.nav.cornersAfterJ,
                 ctx.run.nav.top, ctx.run.nav.backtracking ? " BT" : "");
  }
}

static void printTelemetry(uint32_t nowMs, const MotorCommand& c) {
  static uint32_t last = 0;
  if (!console::telemetry() || !isRunning(ctx.state) || nowMs - last < 100) return;
  last = nowMs;
  char bits[9];
  sensors::toBits(ctx.raw, bits);
  logger::logf("%-6s %s %s e:%+5.2f base:%3d L:%4d R:%4d v:%4.0f path:%5.0f%s\n", stateName(ctx.state),
               ctx.run.inverted ? "DAO" : "THG", bits, ctx.run.ctl.lastErr, ctx.run.ctl.curBase, c.pwmL, c.pwmR,
               0.5f * (ctx.odo.vL + ctx.odo.vR), ctx.odo.pathMm, ctx.run.armed ? " ARM" : "");
}

static void printRunSummary() {
  logger::logf(">>> KET THUC LUOT: %.2f s, %.0f mm, nut giao %d, goc sau nut cuoi %d, arm %d\n"
               "    (go d + Enter de dump recorder)\n",
               (ctx.nowMs - ctx.run.runStartMs) / 1000.0f, ctx.odo.pathMm, ctx.run.nav.junctionCount,
               ctx.run.nav.cornersAfterJ, ctx.run.armed);
}

void setup() {
  logger::begin(115200);
  motors::begin();
  line_sensors::begin();
  pinMode(pins::BUTTON, INPUT_PULLUP);
  if (params.useObstacle) srf05::begin();
  bool recOk = recorder::begin();
  console::begin(params);
  robotInit(ctx, params);

  delay(50);
  logger::logfWait("\n=== HRC 2026 LINE FOLLOWER (XEDOLINE) ===\n");
  logger::logfWait("Reset: %s | PSRAM %s | recorder %s\n", resetReason(), psramFound() ? "co" : "KHONG",
                   recOk ? "san sang" : "LOI");
  logger::logfWait("Bat nguon tren vach -> tu chay sau %lu ms. Go h + Enter de xem lenh.\n",
                   (unsigned long)params.autoStartStableMs);
}

void loop() {
  static uint32_t lastTick = 0;
  static uint16_t tick = 0;
  static State prevState = State::WAIT_START;
  static float ir[NUM_SENSORS];

  uint32_t us = micros();
  if (us - lastTick < LOOP_US) return;
  uint32_t dtUs = (lastTick == 0) ? LOOP_US : us - lastTick;
  lastTick += LOOP_US;                                   // nhip 250 Hz khong troi
  if (us - lastTick >= 2 * LOOP_US) lastTick = us;       // tre qua 2 chu ky -> dong bo lai
  uint32_t nowMs = millis();

  line_sensors::read(ir);
  console::poll(ctx, nowMs, ir);

  SensorInput in;
  in.now_us = us;
  in.dt_us = dtUs;
  for (int i = 0; i < NUM_SENSORS; i++) in.ir[i] = ir[i];
  in.button = buttonPressed(nowMs);
  in.inhibitAutoStart = console::inhibitAutoStart();
  if (params.useObstacle) in.obsFresh = srf05::update(nowMs, in.obsFront_mm);

  MotorCommand cmd;
  if (!console::motorOverride(nowMs, cmd)) cmd = robotStep(ctx, in);
  motors::apply(cmd);

  if (isRunning(ctx.state) && !isRunning(prevState)) recorder::markRunStart();
  recorder::log(tick++, ctx, cmd, in.button);

  printEvents();
  printTelemetry(nowMs, cmd);
  if (ctx.state == State::STOPPED && prevState != State::STOPPED) printRunSummary();
  prevState = ctx.state;
}
