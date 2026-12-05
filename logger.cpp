#include "logger.h"
#include <Arduino.h>
#include <stdarg.h>

namespace logger {

// Khi ARDUINO_USB_CDC_ON_BOOT=1: Serial = USB CDC, Serial0 = UART0 (chan 43/44, cong USB-UART).
#if ARDUINO_USB_CDC_ON_BOOT
#define LOG_UART Serial0
#define LOG_HAS_TWO 1
#else
#define LOG_HAS_TWO 0
#endif

void begin(unsigned long baud) {
#if LOG_HAS_TWO
  LOG_UART.setTxBufferSize(1024);
  LOG_UART.begin(baud);
#if ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0);     // khong cam USB: ghi CDC khong duoc chan vong dieu khien
#endif
  Serial.begin(baud);
#else
  Serial.setTxBufferSize(1024);
  Serial.begin(baud);
#endif
}

static void writeOut(const char* s, size_t n, bool wait) {
  if (wait || Serial.availableForWrite() >= (int)n) Serial.write((const uint8_t*)s, n);
#if LOG_HAS_TWO
  if (wait || LOG_UART.availableForWrite() >= (int)n) LOG_UART.write((const uint8_t*)s, n);
#endif
}

static void vout(bool wait, const char* fmt, va_list ap) {
  char buf[192];
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  if (n <= 0) return;
  if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
  writeOut(buf, (size_t)n, wait);
}

void logf(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vout(false, fmt, ap);
  va_end(ap);
}

void logfWait(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vout(true, fmt, ap);
  va_end(ap);
}

int readChar() {
  if (Serial.available()) return Serial.read();
#if LOG_HAS_TWO
  if (LOG_UART.available()) return LOG_UART.read();
#endif
  return -1;
}

}  // namespace logger
