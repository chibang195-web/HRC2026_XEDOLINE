// Menu lenh qua Serial (go lenh roi Enter). Chi nhan lenh khi xe KHONG chay (WAIT/STOP).
//   h        tro giup
//   s        bat/tat in 8 cam bien (10 lan/s) - chinh trimpot
//   v<pwm>   do toc do: dem 2 s, chay thang 1 s o PWM do, phanh. Vd: v150
//   k<pwm>,<mm>  nhap quang duong do duoc sau lenh v -> luu mo hinh toc do vao NVS. Vd: k150,320
//   x        xoa hieu chinh toc do (ve mac dinh)
//   d        dump flight recorder (CSV) cua luot gan nhat
//   p        in tham so chinh
//   t        bat/tat telemetry khi dang chay
// Go bat ky lenh nao -> tat tu xuat phat cho den khi tat/bat nguon (an toan khi ban o ban).
#pragma once
#include <stdint.h>
#include "robot_core.h"

namespace console {
void begin(Params& p);                                       // nap hieu chinh tu NVS vao p
void poll(RobotContext& ctx, uint32_t nowMs, const float ir[NUM_SENSORS]);
bool motorOverride(uint32_t nowMs, MotorCommand& cmd);       // true khi dang chay lenh v
bool inhibitAutoStart();
bool telemetry();
}
