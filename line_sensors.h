// Doc NUM_SENSORS cam bien TCRT5000 (digital) -> ir[] 0/1. Sau nay doi sang analog: chi sua file nay.
#pragma once
#include "hal_types.h"

namespace line_sensors {
void begin();
void read(float ir[NUM_SENSORS]);
}
