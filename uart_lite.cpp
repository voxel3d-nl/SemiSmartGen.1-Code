#include "uart_lite.h"

#if defined(__AVR__)

UartLite uartLite;

void UartLite::begin(unsigned long baud) {
  // Same calculation as HardwareSerial::begin(): double-speed mode (U2X0),
  // e.g. 115200 baud -> UBRR 16 (117647 baud, +2.1 %, as with HardwareSerial)
  uint16_t setting = (F_CPU / 4 / baud - 1) / 2;
  UCSR0A = _BV(U2X0);
  UBRR0H = setting >> 8;
  UBRR0L = (uint8_t)setting;
  UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);   // 8 data bits, no parity, 1 stop bit
  UCSR0B = _BV(TXEN0);                   // transmitter only
}

size_t UartLite::write(uint8_t b) {
  while (!(UCSR0A & _BV(UDRE0))) {}      // wait until the data register is free
  UDR0 = b;
  return 1;
}

size_t UartLite::write(const uint8_t *buf, size_t len) {
  for (size_t i = 0; i < len; i++) write(buf[i]);
  return len;
}

void UartLite::print(const char *s) {
  while (*s) write((uint8_t)*s++);
}

void UartLite::print(const __FlashStringHelper *s) {
  const char *p = reinterpret_cast<const char *>(s);
  char c;
  while ((c = pgm_read_byte(p++)) != 0) write((uint8_t)c);
}

void UartLite::print(unsigned long v, uint8_t base) {
  char buf[33];                          // up to 32 binary digits + '\0'
  char *p = buf + sizeof(buf) - 1;
  *p = '\0';
  if (base < 2) base = 10;
  do {
    uint8_t d = v % base;
    *--p = (char)(d < 10 ? '0' + d : 'A' + d - 10);
    v /= base;
  } while (v);
  print(p);
}

void UartLite::print(long v, uint8_t base) {
  if (v < 0 && base == DEC) { print('-'); v = -v; }
  print((unsigned long)v, base);
}

// Like Print::printFloat(): rounded to `digits` decimals
void UartLite::print(double v, uint8_t digits) {
  if (isnan(v)) { print(F("nan")); return; }
  if (v < 0) { print('-'); v = -v; }
  double rounding = 0.5;
  for (uint8_t i = 0; i < digits; i++) rounding /= 10.0;
  v += rounding;
  unsigned long whole = (unsigned long)v;
  print(whole);
  if (digits) print('.');
  v -= whole;
  while (digits--) {
    v *= 10.0;
    uint8_t d = (uint8_t)v;
    print((char)('0' + d));
    v -= d;
  }
}

#endif
