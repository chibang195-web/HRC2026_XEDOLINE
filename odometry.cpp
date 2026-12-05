#include "odometry.h"
#include <math.h>

float pwmToSpeed(int pwm, const Params& p) {
  float a = fabsf((float)pwm) - p.pwmDead;
  if (a <= 0) return 0;
  float v = p.mmPerPwm * a;
  return pwm < 0 ? -v : v;
}

bool fitSpeedModel(float pwm1, float v1, float pwm2, float v2, float& mmPerPwm, float& pwmDead) {
  if (fabsf(pwm2 - pwm1) < 20 || v1 <= 0 || v2 <= 0) return false;
  float k = (v2 - v1) / (pwm2 - pwm1);
  if (k <= 0) return false;
  float dead = pwm1 - v1 / k;
  if (dead < 0) dead = 0;
  if (dead > 200) return false;
  mmPerPwm = k;
  pwmDead = dead;
  return true;
}

void Odometry::update(const MotorCommand& cmd, float dt, const Params& p) {
  float tL, tR, tau = p.tauMs * 0.001f;
  if (cmd.brake)      { tL = tR = 0; tau *= 0.5f; }   // phanh chu dong dung nhanh hon
  else if (cmd.coast) { tL = tR = 0; tau *= 3.0f; }   // tha troi dung cham
  else { tL = pwmToSpeed(cmd.pwmL, p); tR = pwmToSpeed(cmd.pwmR, p); }

  float a = (tau > 1e-4f) ? dt / tau : 1.0f;
  if (a > 1) a = 1;
  vL += (tL - vL) * a;
  vR += (tR - vR) * a;

  float v = 0.5f * (vL + vR);
  distMm += v * dt;
  pathMm += fabsf(v) * dt;

  float w = (vR - vL) / p.wheelTrackMm;               // rad/s
  bool pivoting = (vL * vR) < 0;
  if (pivoting) w *= p.pivotSlip;
  headingDeg += w * dt * 57.29578f;
}
