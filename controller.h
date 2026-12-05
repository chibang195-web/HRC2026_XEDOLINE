// PD bam line (dao ham chuan hoa theo dt + loc thong thap) va lap lich toc do theo do cong.
#pragma once
#include "config.h"
#include "hal_types.h"

struct LineController {
  float lastErr = 0;
  float dFilt = 0;
  float curveEnergy = 0;
  float straightMm = 0;    // quang duong thang lien tuc (de tang toc)
  int   curBase = 0;       // toc do nen hien tai (da qua ramp)

  // Goi khi vao FOLLOW tu state khac: tranh "giat" dao ham. capBase < 0: giu nguyen curBase.
  void reset(float e, int capBase);

  // e: sai so (7 mat: -3..+3, am = line ben trai), dt (s), ds: quang vua di (mm),
  // speedCap: gioi han toc do nen (finish, goc nhon...). Tra ve lenh 2 banh.
  MotorCommand step(float e, float dt, float ds, int speedCap, const Params& p);

  // Toc do muc tieu theo do cong (chua ramp) - tach rieng de test
  int targetSpeed(float e, float dt, float ds, const Params& p);
};

// Tron toc do nen + lai. Banh nao vuot pwmMax thi tru phan du sang banh kia (giu hieu so).
MotorCommand mixDrive(int base, float u, int revLimit, const Params& p);
MotorCommand straight(int pwm);
MotorCommand pivotCmd(char dir, int pwm);   // dir 'L' quay trai tai cho
MotorCommand brakeCmd();
MotorCommand coastCmd();
