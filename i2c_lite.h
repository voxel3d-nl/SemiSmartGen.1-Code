#ifndef I2C_LITE_H
#define I2C_LITE_H

// ============================================================================
// Minimal I2C master, shared by the SHT40 driver and the SSD1306 display.
//
// Classic Nano (AVR): talks to the TWI hardware directly, polling, no buffers.
//   The Arduino Wire library (interrupt driven, 5 x 32-byte buffers) costs
//   ~2.7 KB of flash and ~170 bytes of RAM, which the Nano cannot spare.
//   Every wait has a ~25 ms timeout, so a stuck bus can never freeze the
//   control loop (and with it the heater safety checks).
// Other boards: a thin layer over Wire (they have plenty of memory).
//
// The functions are prefixed "liteI2c" because the ESP32 board package already
// has its own i2cInit(), i2cRead(), ... (esp32-hal-i2c.h), and on the Nano ESP32
// io_pin_remap.h even turns i2cInit into a 4-argument macro: the same names
// here would not compile there.
//
// Addresses are 7-bit (e.g. 0x44 for the SHT40, 0x3C for the OLED).
// ============================================================================

#include <Arduino.h>
#include "user_config.h"   // I2C_CLOCK_HZ

// Clock handed to the Wire library (and U8g2). The Nano R4 (Renesas) Wire only
// supports 100 kHz, 400 kHz and 1 MHz; any other value gives no valid setting,
// so round to one it supports. Classic Nano (i2c_lite) and ESP32 use I2C_CLOCK_HZ as is.
#if defined(ARDUINO_ARCH_RENESAS)
  #define I2C_WIRE_CLOCK_HZ ((I2C_CLOCK_HZ) >= 1000000UL ? 1000000UL : (I2C_CLOCK_HZ) >= 400000UL ? 400000UL : 100000UL)
#else
  #define I2C_WIRE_CLOCK_HZ (I2C_CLOCK_HZ)
#endif

void liteI2cInit(uint32_t clockHz = I2C_CLOCK_HZ);   // safe to call more than once

// Streamed write: liteI2cBeginWrite(addr), any number of liteI2cSend(), then liteI2cStop().
// After a failed step the following calls do nothing and liteI2cStop() returns false.
bool liteI2cBeginWrite(uint8_t addr);
bool liteI2cSend(uint8_t data);
bool liteI2cStop();                               // true = the whole transfer was acknowledged

// Read len bytes in one transfer. false = no answer / bus error.
bool liteI2cRead(uint8_t addr, uint8_t *data, uint8_t len);

// true if a device acknowledges its address (for bus scans).
bool liteI2cProbe(uint8_t addr);

// ---- Error tracking and bus recovery ----------------------------------------
// Every failed transfer (no ACK, timeout, driver error) sets an error flag;
// code that talks to the bus directly with Wire can report its own failures
// with liteI2cNoteError(). loop() checks the flag with liteI2cTakeError()
// (returns it and clears it) and then recovers with liteI2cBusRecover().
void liteI2cNoteError();
bool liteI2cTakeError();
bool liteI2cErrorPending();   // same flag, without clearing it
// Free a stuck bus and restart the I2C hardware:
//  - stop the I2C peripheral,
//  - up to 9 clock pulses on SCL until a device that holds SDA low lets go,
//  - a STOP condition,
//  - start the I2C peripheral again (same clock, same timeouts).
// SDA/SCL are only ever pulled low or released (open drain), never driven
// high: the bus is pulled up to 3.3V and the SHT40 is a 3.3V part.
void liteI2cBusRecover();

#endif
