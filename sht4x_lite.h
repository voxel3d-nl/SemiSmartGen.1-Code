#ifndef SHT4X_LITE_H
#define SHT4X_LITE_H

// ============================================================================
// Minimal SHT40/SHT41/SHT45 driver (I2C address 0x44)
//
// Drop-in replacement for the parts of Adafruit_SHT4x this firmware uses:
//   begin(), setPrecision(...), getEvent(&humidity, &temp)
//
// Why: Adafruit_SHT4x pulls in Adafruit_BusIO, heap allocation (new/malloc)
// and the Unified Sensor framework, about 3 KB of flash on a classic Nano.
// This driver does the same measurement (same commands, same CRC check, same
// conversion formulas from the Sensirion datasheet) in a few hundred bytes.
//
// sensors_event_t is Adafruit's type (from Adafruit_Sensor.h, or a copy of it on
// the Nano), so the rest of the code did not need to change. The bus is i2c_lite
// (direct TWI on the Nano, Wire on the other boards).
// ============================================================================

#include <Arduino.h>
#include "i2c_lite.h"

#if defined(__AVR__)
  // Classic Nano: local copy of Adafruit's sensors_event_t (same layout, only the
  // fields this firmware uses). Including Adafruit_Sensor.h would make the IDE link
  // that library, whose .cpp pulls in the full HardwareSerial (~1 KB) - see uart_lite.h.
  typedef struct {
    int32_t version;
    int32_t sensor_id;
    int32_t type;
    int32_t reserved0;
    int32_t timestamp;
    union {
      float data[4];
      float temperature;          // C
      float relative_humidity;    // %
    };
  } sensors_event_t;
  #define SENSOR_TYPE_RELATIVE_HUMIDITY     (12)
  #define SENSOR_TYPE_AMBIENT_TEMPERATURE   (13)
#else
  #include <Adafruit_Sensor.h>
#endif

// Same names/values as Adafruit_SHT4x, so existing calls keep working.
typedef enum {
  SHT4X_HIGH_PRECISION,
  SHT4X_MED_PRECISION,
  SHT4X_LOW_PRECISION,
} sht4x_precision_t;

class Sht4xLite {
public:
  // Soft-reset the sensor and read its serial number. false = no (valid) answer.
  bool begin();
  void setPrecision(sht4x_precision_t prec) { _precision = prec; }
  sht4x_precision_t getPrecision() const { return _precision; }
  uint32_t readSerial() const { return _serial; }

  // One blocking measurement (1.7 - 8.3 ms depending on precision).
  // false = I2C error or CRC mismatch (values unchanged then).
  bool read(float &tempC, float &humidityPct);
  // Same, Adafruit style. Either pointer may be null.
  bool getEvent(sensors_event_t *humidity, sensors_event_t *temp);

private:
  bool command(uint8_t cmd, uint8_t waitMs, uint8_t *rx6);
  static uint8_t crc8(const uint8_t *data);   // CRC over 2 bytes (Sensirion, poly 0x31)

  // No initialisers: the object lives in zeroed RAM, which is SHT4X_HIGH_PRECISION / 0,
  // and a constructor would cost flash on the Nano.
  sht4x_precision_t _precision;
  uint32_t _serial;
};

#endif
