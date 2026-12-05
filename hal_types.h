// Kieu du lieu giao tiep giua phan cung (src/) va loi thuat toan (lib/robot_core).
// C++ thuan: khong include Arduino.h, chay duoc tren ESP32 va tren PC (unit test).
#pragma once
#include <stdint.h>

// So mat cam bien (S1 = trai ngoai cung). SO LE: mat giua nam dung tam xe -> di thang line
// nam ngay duoi mat giua. Toi da 8 (mat na bit uint8_t). Doi so nay -> sua board_pins.h.
constexpr int NUM_SENSORS = 7;
static_assert(NUM_SENSORS >= 5 && NUM_SENSORS <= 8, "NUM_SENSORS 5..8");

// Dau vao moi chu ky dieu khien (4 ms)
struct SensorInput {
  uint32_t now_us = 0;        // thoi gian don dieu (us)
  uint32_t dt_us = 4000;      // thoi gian thuc giua 2 chu ky
  float    ir[NUM_SENSORS] = {0};  // S1.. trai -> phai: 0.0 = trang, 1.0 = den (digital: 0/1)
  bool     button = false;    // true dung 1 chu ky khi vua BAM nut BOOT
  bool     inhibitAutoStart = false;  // console dang dung -> khong tu xuat phat
  int16_t  obsFront_mm = -1;  // HY-SRF05: -1 = khong co vat / chua co ket qua moi
  bool     obsFresh = false;  // co ket qua sonar moi trong chu ky nay
};

// Lenh ra driver. pwm -255..255, duong = tien.
struct MotorCommand {
  int16_t pwmL = 0;
  int16_t pwmR = 0;
  bool    brake = false;      // phanh chu dong (IN1 = IN2 = 1)
  bool    coast = true;       // tha troi (IN1 = IN2 = 0)
};

enum class State : uint8_t {
  WAIT_START, COUNTDOWN, FOLLOW, ACUTE_PREP, PROBE, ALIGN, TURN,
  GAP, SEARCH, UTURN, AVOID, FINISH, STOPPED, COUNT
};
const char* stateName(State s);

// Su kien de log (loi day vao ring buffer, main.cpp in ra)
enum class Ev : uint8_t {
  AUTO_START, BUTTON_START, RUN_START, ESTOP, LIFTED,
  INV_ENTER, INV_EXIT,
  JUNCTION,          // a = huong chon, v = bit nhanh co (1=L 2=S 4=R)
  CORNER,            // a = huong re
  ACUTE_PREP,        // a = phia nhanh phu
  ACUTE_TURN, ACUTE_CANCEL,
  CROSSBAR_IGNORED,
  BACKTRACK,         // a = nhanh dich (L/S/R/B), v = lenh re tuong doi (ky tu)
  DEAD_END, GAP_ENTER, GAP_FOUND,
  SEARCH_ENTER, SEARCH_FOUND, SEARCH_TIMEOUT,
  TURN_TIMEOUT, TURN_CATCH, UTURN_DONE, UTURN_FAIL,
  ARMED, FINISH_RUN, FINISH_LINE_END, FINISH_CROSSBAR, FINISH_DONE,
  OBSTACLE, STACK_FULL,
  COUNT
};
const char* evName(Ev e);

struct RobotEvent {
  uint32_t t_ms = 0;          // tinh tu luc xuat phat
  Ev       code = Ev::RUN_START;
  uint8_t  raw = 0;
  char     a = 0;
  int16_t  v = 0;
};
