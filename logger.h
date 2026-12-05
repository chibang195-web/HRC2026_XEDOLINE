// Log ra CA HAI cong: USB CDC (Serial) va UART0 (Serial0) -> cam cong USB nao cung xem duoc.
// logf(): KHONG chan - cong nao het cho trong bo dem thi bo dong do (an toan khi dang chay).
// logfWait(): cho het (chi dung khi xe dung yen: dump, help).
#pragma once
#include <stddef.h>

namespace logger {
void begin(unsigned long baud);
void logf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void logfWait(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
// Doc 1 ky tu tu bat ky cong nao; -1 neu khong co
int  readChar();
}
