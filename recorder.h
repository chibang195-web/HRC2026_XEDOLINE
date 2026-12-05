// Flight recorder: moi chu ky (4 ms) ghi 8 byte vao PSRAM (vong, ~90 s).
// Dump CSV khi xe dung (lenh 'd' o console), phat lai tren PC bang tools/replay.
// Cot CSV: tick,raw,state,pwmL,pwmR,err10,flags
//   tick: dem chu ky 4 ms (uint16, quay vong)   raw: 8 bit cam bien (bit0 = S1, 1 = den)
//   pwmL/pwmR: lenh banh (da chia 2, -127..127) err10: sai so x10
//   flags: bit0 dao mau, bit1 da arm, bit2 bam nut, bit3 phanh, bit4 tha troi
#pragma once
#include <stdint.h>
#include "robot_core.h"

namespace recorder {
bool begin();
void log(uint16_t tick, const RobotContext& ctx, const MotorCommand& cmd, bool button);
void markRunStart();             // giu them ~0.5 s truoc luc xuat phat (de replay thay auto-start)
void dump(const Params& p);      // CHAN: chi goi khi xe dang dung
uint32_t count();
}
