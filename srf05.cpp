#include "srf05.h"
#include <Arduino.h>
#include "board_pins.h"

namespace srf05 {

static const uint32_t PERIOD_MS = 40;     // datasheet khuyen 50 ms; 40 = thoa hiep toc do
static const int      MIN_MM = 25, MAX_MM = 600;
static const uint32_t TIMEOUT_US = (uint32_t)(MAX_MM / 0.1715f) + 1000;

static volatile uint32_t riseUs = 0, widthUs = 0;
static volatile bool     done = false;
static bool     busy = false;
static uint32_t trigUs = 0, trigMs = 0;

static void ARDUINO_ISR_ATTR echoIsr() {
  uint32_t t = micros();
  if (digitalRead(pins::SONAR_ECHO)) riseUs = t;
  else { widthUs = t - riseUs; done = true; }
}

void begin() {
  pinMode(pins::SONAR_TRIG, OUTPUT);
  digitalWrite(pins::SONAR_TRIG, LOW);
  pinMode(pins::SONAR_ECHO, INPUT_PULLDOWN);   // chua cam -> doc "khong co vat", khong troi noi
  attachInterrupt(digitalPinToInterrupt(pins::SONAR_ECHO), echoIsr, CHANGE);
}

bool update(uint32_t nowMs, int16_t& mm) {
  if (busy) {
    bool d = done;
    if (!d && micros() - trigUs <= TIMEOUT_US) return false;
    mm = -1;
    if (d) {
      int v = (int)(widthUs * 0.1715f);         // 343 m/s, khu hoi / 2
      if (v >= MIN_MM && v <= MAX_MM) mm = (int16_t)v;
    }
    done = false;
    busy = false;
    return true;
  }
  if (nowMs - trigMs < PERIOD_MS) return false;
  if (digitalRead(pins::SONAR_ECHO) == HIGH) return false;   // xung cu chua ket thuc
  done = false;
  digitalWrite(pins::SONAR_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(pins::SONAR_TRIG, LOW);
  trigUs = micros();
  trigMs = nowMs;
  busy = true;
  return false;
}

}  // namespace srf05
