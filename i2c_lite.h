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

void liteI2cInit(uint32_t clockHz = 400000UL);   // safe to call more than once

// Streamed write: liteI2cBeginWrite(addr), any number of liteI2cSend(), then liteI2cStop().
// After a failed step the following calls do nothing and liteI2cStop() returns false.
bool liteI2cBeginWrite(uint8_t addr);
bool liteI2cSend(uint8_t data);
bool liteI2cStop();                               // true = the whole transfer was acknowledged

// Read len bytes in one transfer. false = no answer / bus error.
bool liteI2cRead(uint8_t addr, uint8_t *data, uint8_t len);

// true if a device acknowledges its address (for bus scans).
bool liteI2cProbe(uint8_t addr);

#endif
