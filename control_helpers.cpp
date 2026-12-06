#include "control_helpers.h"
#include "user_config.h"
#include <math.h>

#define NTC_MIN_VALID_TEMP    (-5.0f)
#define NTC_MAX_VALID_TEMP    (130.0f)   // above MAX_SAFE_NTC_TEMP, so the over-temp trip is what fires
#define NTC_SERIES_RESISTOR   10000.0f   // 10k from A7 to GND
#define NTC_NOMINAL_RES       100000.0f  // 100k NTC (B3950) from 5V to A7
#define NTC_NOMINAL_TEMP_K    298.15f
#define NTC_BETA_COEFFICIENT  3950.0f

int readNTC_ADC() {
#if USE_BOARD_NANO
  constexpr uint8_t NUM_SAMPLES = 8;
  constexpr uint8_t TRIM_COUNT = 2;
#else
  constexpr uint8_t NUM_SAMPLES = 32;
  constexpr uint8_t TRIM_COUNT = 8;
#endif
  int samples[NUM_SAMPLES];
  for (uint8_t i = 0; i < NUM_SAMPLES; ++i) {
    int raw = analogRead(NTC_PIN);
#if defined(ESP32)
    // Retry briefly if ADC2 (A7/GPIO14) returns 0
    for (uint8_t r = 0; r < 3 && raw == 0; ++r) {
      delayMicroseconds(10);
      raw = analogRead(NTC_PIN);
    }
#else
    raw = raw << 2; // Scale 10-bit ADC (Nano / Nano R4) to 12-bit range
#endif
    samples[i] = raw;
#if !USE_BOARD_NANO
    delayMicroseconds(20);
#endif
  }
  for (uint8_t i = 0; i < NUM_SAMPLES - 1; ++i) {
    for (uint8_t j = i + 1; j < NUM_SAMPLES; ++j) {
      if (samples[j] < samples[i]) {
        int tmp = samples[i];
        samples[i] = samples[j];
        samples[j] = tmp;
      }
    }
  }
  uint32_t sum = 0;
  for (uint8_t i = TRIM_COUNT; i < NUM_SAMPLES - TRIM_COUNT; ++i) {
    sum += (uint32_t)samples[i];
  }
  return (int)(sum / (NUM_SAMPLES - (2 * TRIM_COUNT)));
}

float readNTC() {
  static float lastValidTemp = 22.0f;
  static bool hasValidReading = false;
  static uint8_t consecutiveFaults = 0;
  static unsigned long lastNtcReadMs = 0;
  unsigned long now = millis();
  if (hasValidReading && (now - lastNtcReadMs < 100UL)) {
    return lastValidTemp;
  }
  lastNtcReadMs = now;
  int adc = readNTC_ADC();
  // NTC on the 5V side, 10k to GND: open NTC reads ~0, shorted NTC reads full scale.
  if (adc < 15) {
    if (++consecutiveFaults >= 3) {
      sensorErrorFlags |= ERR_NTC_DISCONNECT;
      sensorErrorFlags &= ~ERR_NTC_SHORT;
      return -999.0f;
    }
    return hasValidReading ? lastValidTemp : -999.0f;
  }
  if (adc > 4075) {
    if (++consecutiveFaults >= 3) {
      sensorErrorFlags |= ERR_NTC_SHORT;
      sensorErrorFlags &= ~ERR_NTC_DISCONNECT;
      return -999.0f;
    }
    return hasValidReading ? lastValidTemp : -999.0f;
  }
  consecutiveFaults = 0;
  sensorErrorFlags &= ~(ERR_NTC_SHORT | ERR_NTC_DISCONNECT);

  float rNtc = NTC_SERIES_RESISTOR * ((4095.0f - (float)adc) / (float)adc);
  float steinhart = logf(rNtc / NTC_NOMINAL_RES) / NTC_BETA_COEFFICIENT + (1.0f / NTC_NOMINAL_TEMP_K);
  float degC = (1.0f / steinhart) - 273.15f;

  if (degC < NTC_MIN_VALID_TEMP || degC > NTC_MAX_VALID_TEMP) {
    sensorErrorFlags |= ERR_NTC_DISCONNECT;
    return -999.0f;
  }
  if (hasValidReading) {
    // Exponential moving average low-pass filter to reject transient ADC spikes
    degC = 0.25f * degC + 0.75f * lastValidTemp;
  }
  lastValidTemp = degC;
  hasValidReading = true;
  return degC;
}

const char* getSensorErrorString() {
  if (sensorErrorFlags == SENSOR_OK) return "ALL_HEALTHY";
  if (sensorErrorFlags & ERR_SHT4X_COMM) return "ERR_SHT4X_COMM";
  if (sensorErrorFlags & ERR_NTC_DISCONNECT) return "ERR_NTC_DISCONNECTED";
  if (sensorErrorFlags & ERR_NTC_SHORT) return "ERR_NTC_SHORT";
  if (sensorErrorFlags & ERR_TEMP_RATE_LIMIT) return "ERR_TEMP_RATE_SPIKE";
  if (sensorErrorFlags & ERR_THERMAL_RUNAWAY) return "ERR_THERMAL_RUNAWAY";
  return "ERR_UNKNOWN";
}
