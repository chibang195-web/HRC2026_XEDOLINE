// So do chan ESP32-S3-N16R8 (khop COMPONENTS.md). Doi chan o day va cap nhat tai lieu.
#pragma once
#include <stdint.h>
#include "hal_types.h"

namespace pins {

// 7 cam bien TCRT5000 (LM393, chan DO) tu TRAI (S1) -> PHAI (S7), S4 o GIUA xe. Cap nguon 3.3 V.
// GPIO 7 bo trong. So phan tu phai bang NUM_SENSORS (hal_types.h).
const uint8_t SENSOR[NUM_SENSORS] = {8, 9, 10, 11, 4, 5, 6};
const int     LINE_BLACK = 1;          // module LM393: den (khong phan xa) = HIGH

// DRV8833 (VM <= 10.8 V -> pin 2S: 2 x 18650 noi tiep, cap thang VM)
const uint8_t AIN1 = 15, AIN2 = 16;    // dong co TRAI
const uint8_t BIN1 = 17, BIN2 = 18;    // dong co PHAI
const uint8_t NSLEEP = 14;             // HIGH = chay (chan nay co pull-down noi)
const bool    INVERT_LEFT  = false;    // banh quay nguoc khi chay lenh v -> doi
const bool    INVERT_RIGHT = false;

const uint8_t BUTTON = 0;              // BOOT. KHONG giu khi bat nguon (vao che do nap)

// HY-SRF05 (chua lap). ECHO 5 V -> cau chia 1k noi tiep / 2k xuong GND.
const uint8_t SONAR_TRIG = 12, SONAR_ECHO = 13;

}  // namespace pins
