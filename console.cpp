#include "console.h"
#include <Arduino.h>
#include <Preferences.h>
#include <stdlib.h>
#include "logger.h"
#include "recorder.h"

namespace console {

static const uint32_t CAL_COUNTDOWN_MS = 2000, CAL_RUN_MS = 1000, CAL_BRAKE_MS = 300;

static char     line[32];
static uint8_t  len = 0;
static bool     used = false;          // da go lenh -> tat auto-start
static bool     sensorStream = false;
static uint32_t lastStreamMs = 0;
static bool     telem = true;

static uint8_t  calPhase = 0;          // 0 khong chay, 1 dem nguoc, 2 chay, 3 phanh
static uint32_t calStartMs = 0;
static int      calPwm = 0;

// 2 diem do (pwm, mm/s). pwm = 0: trong.
static float ptPwm[2] = {0, 0}, ptV[2] = {0, 0};
static Params* params = nullptr;
static Params  defaults;

static void applyModel() {
  if (!params) return;
  params->mmPerPwm = defaults.mmPerPwm;
  params->pwmDead = defaults.pwmDead;
  int n = (ptPwm[0] > 0) + (ptPwm[1] > 0);
  if (n == 2) {
    float k, dead;
    if (fitSpeedModel(ptPwm[0], ptV[0], ptPwm[1], ptV[1], k, dead)) { params->mmPerPwm = k; params->pwmDead = dead; }
  } else if (n == 1) {
    int i = ptPwm[0] > 0 ? 0 : 1;
    float a = ptPwm[i] - params->pwmDead;
    if (a > 10) params->mmPerPwm = ptV[i] / a;
  }
}

static void savePoints() {
  Preferences pr;
  if (!pr.begin("hrc26", false)) return;
  pr.putFloat("p0", ptPwm[0]); pr.putFloat("v0", ptV[0]);
  pr.putFloat("p1", ptPwm[1]); pr.putFloat("v1", ptV[1]);
  pr.end();
}

void begin(Params& p) {
  params = &p;
  defaults = p;
  Preferences pr;
  if (pr.begin("hrc26", true)) {
    ptPwm[0] = pr.getFloat("p0", 0); ptV[0] = pr.getFloat("v0", 0);
    ptPwm[1] = pr.getFloat("p1", 0); ptV[1] = pr.getFloat("v1", 0);
    pr.end();
  }
  applyModel();
}

bool inhibitAutoStart() { return used || calPhase != 0 || sensorStream; }
bool telemetry() { return telem; }

static void printHelp() {
  logger::logfWait(
    "Lenh (go roi Enter, chi khi xe dung):\n"
    "  s           bat/tat in cam bien (chinh trimpot)\n"
    "  v<pwm>      do toc do: dem 2 s, chay thang 1 s, phanh. Vd v150 roi v220\n"
    "  k<pwm>,<mm> nhap quang do duoc. Vd k150,320\n"
    "  x           xoa hieu chinh toc do\n"
    "  d           dump flight recorder (CSV)\n"
    "  p           in tham so\n"
    "  t           bat/tat telemetry khi chay\n"
    "Da go lenh -> tu xuat phat bi tat (bam BOOT de chay, hoac tat/bat nguon).\n");
}

static void printParams(const Params& p) {
  logger::logfWait("Mo hinh toc do: v = %.3f * (pwm - %.1f) mm/s, tau %.0f ms\n", p.mmPerPwm, p.pwmDead, p.tauMs);
  for (int i = 0; i < 2; i++)
    if (ptPwm[i] > 0) logger::logfWait("  diem do %d: PWM %.0f -> %.0f mm/s\n", i + 1, ptPwm[i], ptV[i]);
  logger::logfWait("  PWM 150 = %.0f mm/s, PWM 230 = %.0f mm/s\n", pwmToSpeed(150, p), pwmToSpeed(230, p));
  logger::logfWait("Kp %.1f Kd %.3f | thang %d boost %d gat %d | dich %d\n",
                   p.Kp, p.Kd, p.speedStraight, p.speedBoost, p.speedSharp, p.speedFinish);
  logger::logfWait("ROUTE \"%s\" | arm: J>=%d C>=%d t>=%lu ms | finMode %d finRun %.0f mm\n",
                   p.route, p.finAfterJunctions, p.finAfterCorners, (unsigned long)p.finMinRunMs,
                   (int)p.finMode, p.finRunMm);
  logger::logfWait("Hinh hoc: L %.0f W %.0f track %.0f cam bien truoc truc %.0f mm\n",
                   p.robotLengthMm, p.robotWidthMm, p.wheelTrackMm, p.sensorAheadMm);
}

static void addPoint(int pwm, float mm) {
  if (!params || pwm < 60 || pwm > 255 || mm <= 0) { logger::logfWait("Sai cu phap. Vd: k150,320\n"); return; }
  // tru thoi gian tang/giam toc (mo hinh bac 1): quang ~ v * (1 - tau/2)
  float v = mm / (1.0f - 0.5f * params->tauMs * 0.001f);
  int slot;
  if (ptPwm[0] <= 0) slot = 0;
  else if (ptPwm[1] <= 0) slot = 1;
  else slot = fabsf(ptPwm[0] - pwm) <= fabsf(ptPwm[1] - pwm) ? 0 : 1;   // thay diem gan nhat
  ptPwm[slot] = (float)pwm;
  ptV[slot] = v;
  applyModel();
  savePoints();
  logger::logfWait("Luu: PWM %d -> %.0f mm/s\n", pwm, v);
  printParams(*params);
}

static void execute(RobotContext& ctx) {
  line[len] = 0;
  len = 0;
  if (!line[0]) return;
  used = true;
  if (isRunning(ctx.state)) return;
  switch (line[0]) {
    case 'h': case '?': printHelp(); break;
    case 's': sensorStream = !sensorStream; logger::logfWait("In cam bien: %s\n", sensorStream ? "BAT" : "TAT"); break;
    case 'v': {
      int pwm = line[1] ? atoi(line + 1) : 180;
      if (pwm < 60 || pwm > 255) { logger::logfWait("PWM 60..255\n"); break; }
      calPwm = pwm;
      calPhase = 1;
      calStartMs = millis();
      sensorStream = false;
      logger::logfWait("Dat xe tren san phang, danh dau vi tri banh. Chay sau 2 s o PWM %d...\n", pwm);
      break;
    }
    case 'k': {
      char* comma = strchr(line, ',');
      if (!comma) { logger::logfWait("Vd: k150,320\n"); break; }
      addPoint(atoi(line + 1), (float)atof(comma + 1));
      ctx.p.mmPerPwm = params->mmPerPwm;
      ctx.p.pwmDead = params->pwmDead;
      break;
    }
    case 'x':
      ptPwm[0] = ptPwm[1] = ptV[0] = ptV[1] = 0;
      applyModel();
      savePoints();
      ctx.p.mmPerPwm = params->mmPerPwm;
      ctx.p.pwmDead = params->pwmDead;
      logger::logfWait("Da xoa hieu chinh toc do.\n");
      break;
    case 'd': recorder::dump(ctx.p); break;
    case 'p': printParams(ctx.p); break;
    case 't': telem = !telem; logger::logfWait("Telemetry: %s\n", telem ? "BAT" : "TAT"); break;
    default:  logger::logfWait("Lenh khong ro '%s' - go h\n", line); break;
  }
}

void poll(RobotContext& ctx, uint32_t nowMs, const float ir[NUM_SENSORS]) {
  int c;
  while ((c = logger::readChar()) >= 0) {
    if (c == '\r' || c == '\n') execute(ctx);
    else if (len < sizeof(line) - 1) line[len++] = (char)c;
  }
  if (sensorStream && !isRunning(ctx.state) && nowMs - lastStreamMs >= 100) {
    lastStreamMs = nowMs;
    uint8_t m = sensors::maskFromIr(ir);
    float e;
    bool black = sensors::singleLine(m, e), white = false;
    if (!black) white = sensors::singleLine(sensors::invert(m), e);
    char bits[9];
    sensors::toBits(m, bits);
    logger::logf("S1..S%d %s  %s e=%+.1f\n", NUM_SENSORS, bits, black ? "line den" : white ? "line trang" : "--", (black || white) ? e : 0.0f);
  }
}

bool motorOverride(uint32_t nowMs, MotorCommand& cmd) {
  if (!calPhase) return false;
  uint32_t t = nowMs - calStartMs;
  if (calPhase == 1) {
    cmd = coastCmd();
    if (t >= CAL_COUNTDOWN_MS) { calPhase = 2; calStartMs = nowMs; }
  } else if (calPhase == 2) {
    cmd = straight(calPwm);
    if (t >= CAL_RUN_MS) { calPhase = 3; calStartMs = nowMs; }
  } else {
    cmd = brakeCmd();
    if (t >= CAL_BRAKE_MS) {
      calPhase = 0;
      logger::logfWait("Xong. Do quang duong banh da di (mm) roi go: k%d,<mm>\n"
                       "Xe lui hoac xoay = banh quay nguoc -> doi INVERT_LEFT/RIGHT trong board_pins.h\n", calPwm);
    }
  }
  return true;
}

}  // namespace console
