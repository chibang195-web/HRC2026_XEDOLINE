#include "motors_drv8833.h"
#include <Arduino.h>
#include <esp_arduino_version.h>
#include "board_pins.h"

namespace motors {

static const uint32_t PWM_FREQ = 20000;
static const uint8_t  PWM_BITS = 8;
static const int      PWM_MAX  = 255;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmInit(uint8_t pin, uint8_t)        { ledcAttach(pin, PWM_FREQ, PWM_BITS); }
static void pwmOut(uint8_t pin, uint8_t, int d)  { ledcWrite(pin, (uint32_t)d); }
#else
static void pwmInit(uint8_t pin, uint8_t ch)     { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); }
static void pwmOut(uint8_t, uint8_t ch, int d)   { ledcWrite(ch, (uint32_t)d); }
#endif

struct Bridge { uint8_t in1, in2, ch1, ch2; bool inv; };
static const Bridge LEFT  = {pins::AIN1, pins::AIN2, 0, 1, pins::INVERT_LEFT};
static const Bridge RIGHT = {pins::BIN1, pins::BIN2, 2, 3, pins::INVERT_RIGHT};

static void setBridge(const Bridge& b, int s) {
  if (s > PWM_MAX) s = PWM_MAX;
  if (s < -PWM_MAX) s = -PWM_MAX;
  if (b.inv) s = -s;
  if (s >= 0) { pwmOut(b.in1, b.ch1, PWM_MAX);     pwmOut(b.in2, b.ch2, PWM_MAX - s); }
  else        { pwmOut(b.in1, b.ch1, PWM_MAX + s); pwmOut(b.in2, b.ch2, PWM_MAX); }
}

static void setBoth(const Bridge& b, int level) {
  pwmOut(b.in1, b.ch1, level);
  pwmOut(b.in2, b.ch2, level);
}

void begin() {
  pinMode(pins::NSLEEP, OUTPUT);
  digitalWrite(pins::NSLEEP, HIGH);
  pwmInit(LEFT.in1, LEFT.ch1);   pwmInit(LEFT.in2, LEFT.ch2);
  pwmInit(RIGHT.in1, RIGHT.ch1); pwmInit(RIGHT.in2, RIGHT.ch2);
  MotorCommand c;   // mac dinh: coast
  apply(c);
}

void apply(const MotorCommand& c) {
  if (c.brake)      { setBoth(LEFT, PWM_MAX); setBoth(RIGHT, PWM_MAX); }   // IN1 = IN2 = 1: phanh
  else if (c.coast) { setBoth(LEFT, 0);       setBoth(RIGHT, 0); }         // IN1 = IN2 = 0: tha troi
  else              { setBridge(LEFT, c.pwmL); setBridge(RIGHT, c.pwmR); }
}

}  // namespace motors
