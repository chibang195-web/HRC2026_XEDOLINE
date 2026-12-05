#include "line_sensors.h"
#include <Arduino.h>
#include "board_pins.h"

namespace line_sensors {

void begin() {
  for (int i = 0; i < NUM_SENSORS; i++) pinMode(pins::SENSOR[i], INPUT_PULLUP);
}

void read(float ir[NUM_SENSORS]) {
  for (int i = 0; i < NUM_SENSORS; i++)
    ir[i] = (digitalRead(pins::SENSOR[i]) == pins::LINE_BLACK) ? 1.0f : 0.0f;
}

}  // namespace line_sensors
