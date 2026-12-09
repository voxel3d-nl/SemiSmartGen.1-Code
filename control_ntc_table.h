#ifndef CONTROL_NTC_TABLE_H
#define CONTROL_NTC_TABLE_H
#include <Arduino.h>
const PROGMEM int16_t NTC_ADC_TABLE[] = { 4050, 3800, 3500, 3100, 2600, 2000, 1400, 900, 500, 200 };
const PROGMEM int8_t NTC_TEMP_TABLE[] = { 0, 10, 20, 30, 40, 50, 60, 70, 80, 90 };
static float interpolateNTC(int adc) {
  for (uint8_t i = 0; i < 9; i++) {
    int val0 = (int)pgm_read_word(&NTC_ADC_TABLE[i]);
    int val1 = (int)pgm_read_word(&NTC_ADC_TABLE[i + 1]);
    if (adc <= val0 && adc >= val1) {
      float t0 = (float)pgm_read_byte(&NTC_TEMP_TABLE[i]);
      float t1 = (float)pgm_read_byte(&NTC_TEMP_TABLE[i + 1]);
      return t0 + (t1 - t0) * (float)(val0 - adc) / (float)(val0 - val1);
    }
  }
  return 25.0f;
}
#endif
