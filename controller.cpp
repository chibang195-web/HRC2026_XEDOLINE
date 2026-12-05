#include "controller.h"
#include <math.h>

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

MotorCommand mixDrive(int base, float u, int revLimit, const Params& p) {
  int l = base + (int)lroundf(u);
  int r = base - (int)lroundf(u);
  if (l > p.pwmMax) { r -= l - p.pwmMax; l = p.pwmMax; }
  if (r > p.pwmMax) { l -= r - p.pwmMax; r = p.pwmMax; }
  MotorCommand c;
  c.pwmL = (int16_t)clampi(l, revLimit, p.pwmMax);
  c.pwmR = (int16_t)clampi(r, revLimit, p.pwmMax);
  c.brake = false;
  c.coast = false;
  return c;
}

MotorCommand straight(int pwm) {
  MotorCommand c;
  c.pwmL = c.pwmR = (int16_t)pwm;
  c.coast = false;
  return c;
}

MotorCommand pivotCmd(char dir, int pwm) {
  MotorCommand c;
  c.pwmL = (int16_t)(dir == 'L' ? -pwm : pwm);
  c.pwmR = (int16_t)(dir == 'L' ? pwm : -pwm);
  c.coast = false;
  return c;
}

MotorCommand brakeCmd() { MotorCommand c; c.brake = true; c.coast = false; return c; }
MotorCommand coastCmd() { MotorCommand c; c.coast = true; return c; }

void LineController::reset(float e, int capBase) {
  lastErr = e;
  dFilt = 0;
  straightMm = 0;
  if (capBase >= 0 && curBase > capBase) curBase = capBase;
}

int LineController::targetSpeed(float e, float dt, float ds, const Params& p) {
  float ae = fabsf(e);
  float activity = ae + p.curveDWeight * fabsf(dFilt * dt);
  curveEnergy = 0.90f * curveEnergy + 0.10f * activity;
  float severity = ae > curveEnergy ? ae : curveEnergy;
  if (severity <= 0.5f) {
    straightMm += ds > 0 ? ds : 0;
    return straightMm >= p.boostAfterMm ? p.speedBoost : p.speedStraight;
  }
  straightMm = 0;
  float k = (severity - 0.5f) / 2.5f;
  if (k > 1) k = 1;
  return p.speedStraight - (int)((float)(p.speedStraight - p.speedSharp) * k);
}

MotorCommand LineController::step(float e, float dt, float ds, int speedCap, const Params& p) {
  if (dt < 1e-4f) dt = 1e-4f;
  float dRaw = (e - lastErr) / dt;
  dFilt = p.dAlpha * dRaw + (1.0f - p.dAlpha) * dFilt;
  float u = p.Kp * e + p.Kd * dFilt;
  lastErr = e;

  int target = targetSpeed(e, dt, ds, p);
  if (speedCap >= 0 && target > speedCap) target = speedCap;
  // tang toc tu tu, giam toc ngay (vao cua phai giam nhanh)
  curBase = (target > curBase) ? (curBase + p.rampStep < target ? curBase + p.rampStep : target) : target;
  return mixDrive(curBase, u, p.reverseLimit, p);
}
