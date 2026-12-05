// HY-SRF05 khong chan: phat xung TRIG moi 40 ms, do do rong ECHO bang ngat CHANGE (khong pulseIn).
// Chua lap -> Params::useObstacle = false, main.cpp khong goi begin().
#pragma once
#include <stdint.h>

namespace srf05 {
void begin();
// Goi moi chu ky. Tra ve true khi co ket qua moi; mm = -1 neu khong co vat trong 25..600 mm.
bool update(uint32_t nowMs, int16_t& mm);
}
