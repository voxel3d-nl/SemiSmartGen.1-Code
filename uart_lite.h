#ifndef UART_LITE_H
#define UART_LITE_H

// ============================================================================
// UartLite: transmit-only serial port for the classic Nano (AVR)
//
// The firmware only ever writes to the serial port (logs), it never reads.
// Arduino's HardwareSerial also brings receive/transmit interrupts, two 64-byte
// buffers and the generic Print class: ~1.3 KB of flash and ~160 bytes of RAM
// on the Nano. UartLite sends each byte directly (polling), with the same baud
// rate settings as HardwareSerial, and offers the print / println forms this
// firmware uses (text, F("...") strings, integers in any base, floats).
//
// config.h maps `Serial` to this object on AVR boards, so the code keeps
// writing Serial.print(...) everywhere. Other boards use their normal Serial.
// ============================================================================

#include <Arduino.h>

#if defined(__AVR__)

class UartLite {
public:
  void begin(unsigned long baud);
  size_t write(uint8_t b);
  size_t write(const uint8_t *buf, size_t len);

  void print(char c) { write((uint8_t)c); }
  void print(const char *s);
  void print(const __FlashStringHelper *s);
  void print(unsigned long v, uint8_t base = DEC);
  void print(long v, uint8_t base = DEC);
  void print(unsigned int v, uint8_t base = DEC)  { print((unsigned long)v, base); }
  void print(int v, uint8_t base = DEC)           { print((long)v, base); }
  void print(unsigned char v, uint8_t base = DEC) { print((unsigned long)v, base); }
  void print(double v, uint8_t digits = 2);

  void println() { print('\r'); print('\n'); }
  template <class T> void println(T v) { print(v); println(); }
  template <class T> void println(T v, uint8_t arg) { print(v, arg); println(); }

  void flush() {}
  operator bool() { return true; }
};

extern UartLite uartLite;

#endif
#endif
