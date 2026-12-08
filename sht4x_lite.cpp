#include "sht4x_lite.h"

#define SHT4X_ADDR            0x44
#define SHT4X_CMD_SOFT_RESET  0x94
#define SHT4X_CMD_READ_SERIAL 0x89
#define SHT4X_CMD_MEAS_HIGH   0xFD   // high precision, ~8.3 ms
#define SHT4X_CMD_MEAS_MED    0xF6   // medium precision, ~4.5 ms
#define SHT4X_CMD_MEAS_LOW    0xE0   // low precision, ~1.7 ms

// Sensirion CRC-8: polynomial 0x31, init 0xFF, over one 16-bit word.
uint8_t Sht4xLite::crc8(const uint8_t *data) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < 2; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// Send a command, wait, then read 6 bytes (word, crc, word, crc) if rx6 is given.
bool Sht4xLite::command(uint8_t cmd, uint8_t waitMs, uint8_t *rx6) {
  liteI2cBeginWrite(SHT4X_ADDR);
  liteI2cSend(cmd);
  if (!liteI2cStop()) return false;
  delay(waitMs);
  if (!rx6) return true;

  if (!liteI2cRead(SHT4X_ADDR, rx6, 6)) return false;
  // Both words must pass their CRC
  return crc8(rx6) == rx6[2] && crc8(rx6 + 3) == rx6[5];
}

bool Sht4xLite::begin() {
  liteI2cInit();
  if (!command(SHT4X_CMD_SOFT_RESET, 1, nullptr)) return false;
  uint8_t rx[6];
  if (!command(SHT4X_CMD_READ_SERIAL, 10, rx)) return false;
  _serial = ((uint32_t)rx[0] << 24) | ((uint32_t)rx[1] << 16) | ((uint32_t)rx[3] << 8) | rx[4];
  return true;
}

bool Sht4xLite::read(float &tempC, float &humidityPct) {
  uint8_t cmd = SHT4X_CMD_MEAS_HIGH, waitMs = 10;    // same timing as Adafruit_SHT4x
  if (_precision == SHT4X_MED_PRECISION)      { cmd = SHT4X_CMD_MEAS_MED; waitMs = 5; }
  else if (_precision == SHT4X_LOW_PRECISION) { cmd = SHT4X_CMD_MEAS_LOW; waitMs = 2; }

  uint8_t rx[6];
  if (!command(cmd, waitMs, rx)) return false;

  // Conversion formulas from the SHT4x datasheet
  uint16_t tTicks  = ((uint16_t)rx[0] << 8) | rx[1];
  uint16_t rhTicks = ((uint16_t)rx[3] << 8) | rx[4];
  tempC = -45.0f + 175.0f * tTicks / 65535.0f;
  float rh = -6.0f + 125.0f * rhTicks / 65535.0f;
  if (rh < 0.0f)   rh = 0.0f;
  if (rh > 100.0f) rh = 100.0f;
  humidityPct = rh;
  return true;
}

bool Sht4xLite::getEvent(sensors_event_t *humidity, sensors_event_t *temp) {
  float t, rh;
  if (!read(t, rh)) return false;
  uint32_t now = millis();
  if (temp) {
    memset(temp, 0, sizeof(sensors_event_t));
    temp->type = SENSOR_TYPE_AMBIENT_TEMPERATURE;
    temp->timestamp = now;
    temp->temperature = t;
  }
  if (humidity) {
    memset(humidity, 0, sizeof(sensors_event_t));
    humidity->type = SENSOR_TYPE_RELATIVE_HUMIDITY;
    humidity->timestamp = now;
    humidity->relative_humidity = rh;
  }
  return true;
}
