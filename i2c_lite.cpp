#include "i2c_lite.h"

#if defined(__AVR__)
// ============================================================================
// AVR: direct TWI register access (ATmega328P datasheet, chapter "2-wire Serial Interface")
// ============================================================================
#include <util/twi.h>

static bool s_i2cInitDone = false;
static bool s_i2cOk = false;       // state of the current streamed write
static bool s_i2cErr = false;      // a transfer failed since the last liteI2cTakeError()
static uint32_t s_i2cClock = I2C_CLOCK_HZ;

// Wait for the TWI unit to finish the current step. false = timeout (~25 ms).
static bool twiWait() {
  uint16_t n = 0;
  while (!(TWCR & _BV(TWINT))) {
    if (++n == 0) {                // 65536 polls: bus is stuck, reset the TWI unit
      TWCR = 0;
      TWCR = _BV(TWEN);
      s_i2cErr = true;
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
  s_i2cClock = clockHz;
  // Internal pull-ups on SDA/SCL, as the Wire library does (the board has external ones too)
  PORTC |= _BV(PORTC4) | _BV(PORTC5);              // SDA = A4 = PC4, SCL = A5 = PC5
  TWSR = 0;                                        // prescaler 1
  TWBR = (uint8_t)(((F_CPU / clockHz) - 16) / 2);  // 400 kHz -> 12, 100 kHz -> 72, 80 kHz -> 92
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
  if (!s_i2cOk) s_i2cErr = true;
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
  if (!ok) s_i2cErr = true;
  return ok;
}

bool liteI2cProbe(uint8_t addr) {
  liteI2cBeginWrite(addr);
  return liteI2cStop();
}

// Open-drain line control on PORTC: "low" = output 0, "release" = input (the
// pull-ups take it high). SDA = PC4, SCL = PC5.
static void lineLow(uint8_t bit)     { PORTC &= (uint8_t)~_BV(bit); DDRC |= _BV(bit); }
static void lineRelease(uint8_t bit) { DDRC &= (uint8_t)~_BV(bit); }

void liteI2cBusRecover() {
  TWCR = 0;                                        // TWI off: the pins become normal I/O
  lineRelease(PORTC4);
  lineRelease(PORTC5);
  delayMicroseconds(5);
  for (uint8_t i = 0; i < 9 && !(PINC & _BV(PINC4)); i++) {   // SDA held low by a device
    lineLow(PORTC5);     delayMicroseconds(5);
    lineRelease(PORTC5); delayMicroseconds(5);
  }
  lineLow(PORTC4);       delayMicroseconds(5);     // STOP: SDA low -> high while SCL is high
  lineRelease(PORTC5);   delayMicroseconds(5);
  lineRelease(PORTC4);   delayMicroseconds(5);
  s_i2cInitDone = false;
  liteI2cInit(s_i2cClock);                         // TWI on again (also restores the internal pull-ups)
}

#else
// ============================================================================
// Other boards: same API on top of the Wire library
// ============================================================================
#include <Wire.h>
#include "config.h"        // I2C_SDA / I2C_SCL

static bool s_i2cOk = false;
static bool s_i2cErr = false;
static uint32_t s_i2cClock = I2C_CLOCK_HZ;

// Start Wire on the board's I2C pins with our clock and a short timeout, so a
// disturbed transfer costs ~25 ms instead of 100 ms.
static void wireStart() {
#if defined(ESP32)
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setTimeOut(25);                     // ms
#else
  Wire.begin();
  #if defined(ARDUINO_ARCH_RENESAS)
  Wire.setWireTimeout(25000);              // us (Nano R4)
  #endif
#endif
  #if defined(ARDUINO_ARCH_RENESAS)
  Wire.setClock(I2C_WIRE_CLOCK_HZ);        // R4: only 100 k / 400 k / 1 MHz are valid (i2c_lite.h)
#else
  Wire.setClock(s_i2cClock);
#endif
}

void liteI2cInit(uint32_t clockHz) {
  s_i2cClock = clockHz;
  wireStart();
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
  bool ok = (Wire.endTransmission() == 0) && s_i2cOk;
  if (!ok) s_i2cErr = true;
  return ok;
}

bool liteI2cRead(uint8_t addr, uint8_t *data, uint8_t len) {
  if (Wire.requestFrom(addr, len) != len) { s_i2cErr = true; return false; }
  for (uint8_t i = 0; i < len; i++) data[i] = Wire.read();
  return true;
}

bool liteI2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  bool ok = Wire.endTransmission() == 0;
  if (!ok) s_i2cErr = true;
  return ok;
}

// Open-drain line control: "low" = output 0, "release" = input (pull-ups).
// The level is set to 0 before the pin becomes an output, so it never drives high.
static void lineLow(uint8_t pin)     { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
static void lineRelease(uint8_t pin) { pinMode(pin, INPUT); }

void liteI2cBusRecover() {
  Wire.end();                                      // I2C peripheral off: the pins become normal I/O
  lineRelease(I2C_SDA);
  lineRelease(I2C_SCL);
  delayMicroseconds(5);
  for (uint8_t i = 0; i < 9 && digitalRead(I2C_SDA) == LOW; i++) {   // SDA held low by a device
    lineLow(I2C_SCL);     delayMicroseconds(5);
    lineRelease(I2C_SCL); delayMicroseconds(5);
  }
  lineLow(I2C_SDA);       delayMicroseconds(5);    // STOP: SDA low -> high while SCL is high
  lineRelease(I2C_SCL);   delayMicroseconds(5);
  lineRelease(I2C_SDA);   delayMicroseconds(5);
  wireStart();                                     // I2C peripheral on again (fresh driver state)
}
#endif

void liteI2cNoteError() { s_i2cErr = true; }

bool liteI2cErrorPending() { return s_i2cErr; }

bool liteI2cTakeError() {
  bool e = s_i2cErr;
  s_i2cErr = false;
  return e;
}
