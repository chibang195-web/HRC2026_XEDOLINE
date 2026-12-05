// Uoc luong quang duong va goc quay tu lenh PWM (chua co encoder).
// Thay module nay bang doc encoder khi lap encoder; phan con lai khong doi.
#pragma once
#include "config.h"
#include "hal_types.h"

struct Odometry {
  float vL = 0, vR = 0;      // toc do uoc luong tung banh (mm/s)
  float distMm = 0;          // quang duong tam truc banh, co dau (lui = giam)
  float pathMm = 0;          // tong quang duong tuyet doi (khong giam khi lui)
  float headingDeg = 0;      // + = quay TRAI (nguoc chieu kim dong ho)

  void reset() { *this = Odometry{}; }
  void update(const MotorCommand& cmd, float dt_s, const Params& p);
};

// Toc do on dinh (mm/s) o muc PWM cho truoc theo mo hinh tuyen tinh
float pwmToSpeed(int pwm, const Params& p);

// Tinh mo hinh tu 2 diem do (pwm, mm/s). Tra ve false neu khong hop le.
bool fitSpeedModel(float pwm1, float v1, float pwm2, float v2, float& mmPerPwm, float& pwmDead);
