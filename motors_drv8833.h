// DRV8833: LEDC 20 kHz 8 bit, che do slow decay (IN1 = 1, IN2 = PWM dao) -> toc do ~ tuyen tinh PWM.
#pragma once
#include "hal_types.h"

namespace motors {
void begin();
void apply(const MotorCommand& c);
}
