#include "i2c_lite.h"

#if defined(__AVR__)
// ============================================================================
// AVR: direct TWI register access (ATmega328P datasheet, chapter "2-wire Serial Interface")
// ============================================================================
#include <util/twi.h>

static bool s_i2cInitDone = false;
static bool s_i2cOk = false;       // state of the current streamed write

// Wait for the TWI unit to finish the current step. false = timeout (~25 ms).
static bool twiWait() {
  uint16_t n = 0;
  while (!(TWCR & _BV(TWINT))) {
    if (++n == 0) {                // 65536 polls: bus is stuck, reset the TWI unit
      TWCR = 0;
      TWCR = _BV(TWEN);
      return false;
    }
  }
  return true;
}

// START + address. rw = TW_WRITE or TW_READ. true = device acknowledged.
static bool twiStart(uint8_t addr, uint8_t rw) {
  TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
  if (!twiWait()) return false;
  if (TW_STATUS != TW_START && TW_STATUS != TW_REP_START) return false;
  TWDR = (uint8_t)((addr << 1) | rw);
  TWCR = _BV(TWINT) | _BV(TWEN);
  if (!twiWait()) return false;
  return TW_STATUS == (rw == TW_READ ? TW_MR_SLA_ACK : TW_MT_SLA_ACK);
}

static void twiStop() {
  TWCR = _BV(TWINT) | _BV(TWEN) | _BV(TWSTO);
  uint16_t n = 0;
  while ((TWCR & _BV(TWSTO)) && ++n) {}   // STOP clears itself; bounded wait
}

void liteI2cInit(uint32_t clockHz) {
  if (s_i2cInitDone) return;
  s_i2cInitDone = true;
  // Internal pull-ups on SDA/SCL, as the Wire library does (the board has external ones too)
  PORTC |= _BV(PORTC4) | _BV(PORTC5);              // SDA = A4 = PC4, SCL = A5 = PC5
  TWSR = 0;                                        // prescaler 1
  TWBR = (uint8_t)(((F_CPU / clockHz) - 16) / 2);  // 400 kHz -> 12, 100 kHz -> 72
  TWCR = _BV(TWEN);
}

bool liteI2cBeginWrite(uint8_t addr) {
  s_i2cOk = twiStart(addr, TW_WRITE);
  return s_i2cOk;
}

bool liteI2cSend(uint8_t data) {
  if (!s_i2cOk) return false;
  TWDR = data;
  TWCR = _BV(TWINT) | _BV(TWEN);
  s_i2cOk = twiWait() && TW_STATUS == TW_MT_DATA_ACK;
  return s_i2cOk;
}

bool liteI2cStop() {
  twiStop();
  return s_i2cOk;
}

bool liteI2cRead(uint8_t addr, uint8_t *data, uint8_t len) {
  bool ok = twiStart(addr, TW_READ);
  for (uint8_t i = 0; ok && i < len; i++) {
    bool last = (i == len - 1);
    TWCR = _BV(TWINT) | _BV(TWEN) | (last ? 0 : _BV(TWEA));   // ACK all but the last byte
    ok = twiWait() && TW_STATUS == (last ? TW_MR_DATA_NACK : TW_MR_DATA_ACK);
    data[i] = TWDR;
  }
  twiStop();
  return ok;
}

bool liteI2cProbe(uint8_t addr) {
  liteI2cBeginWrite(addr);
  return liteI2cStop();
}

#else
// ============================================================================
// Other boards: same API on top of the Wire library
// ============================================================================
#include <Wire.h>

static bool s_i2cOk = false;

void liteI2cInit(uint32_t clockHz) {
  // Wire.begin() is done in setup() (with the board's SDA/SCL pins on the ESP32)
  Wire.setClock(clockHz);
}

bool liteI2cBeginWrite(uint8_t addr) {
  Wire.beginTransmission(addr);
  s_i2cOk = true;
  return true;
}

bool liteI2cSend(uint8_t data) {
  s_i2cOk = s_i2cOk && Wire.write(data) == 1;
  return s_i2cOk;
}

bool liteI2cStop() {
  return (Wire.endTransmission() == 0) && s_i2cOk;
}

bool liteI2cRead(uint8_t addr, uint8_t *data, uint8_t len) {
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) data[i] = Wire.read();
  return true;
}

bool liteI2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}
#endif
