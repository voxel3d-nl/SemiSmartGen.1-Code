#include "dryer_settings.h"
#include "config.h"
#include "control.h"
#include "heater_control.h"

#define SETTINGS_MAGIC   0x5D3Au
// Version 2: the byte "maxTemp" is the Max. air temperature (outlet, NTC). In
// version 1 it was a box temperature limit, so it is not taken over (default).
#define SETTINGS_VERSION 2

struct __attribute__((packed)) StoredSettings {
  uint16_t magic;
  uint8_t  version;
  uint8_t  mode;        // DryMode
  uint8_t  targetHum;   // %RH
  uint8_t  targetTemp;  // C
  uint8_t  maxAir;      // C (version 1: box max. temperature, not used)
  uint8_t  reserved;
  uint16_t timerMin;    // minutes, 0 = indefinite
};

// Flash-based EEPROM emulation (ESP32, Nano R4, ...) rewrites a whole page on every
// commit, so unchanged settings are not saved again. On AVR, EEPROM.put() already
// skips bytes that did not change, so no copy is kept there (saves flash and RAM).
#if !defined(__AVR__)
  #define SETTINGS_KEEP_LAST_SAVED 1
  static StoredSettings s_lastSaved;
#else
  #define SETTINGS_KEEP_LAST_SAVED 0
#endif

static inline uint8_t clampU8(int v, int lo, int hi) {
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  return (uint8_t)v;
}

uint8_t settingsAirTempMax() {
  int hi = SET_AIR_MAX;
  if (heaterAirLimitCalibrated() && heaterAirLimitC() < hi) {
    hi = heaterAirLimitC();
  }
  if (hi < SET_AIR_MIN) hi = SET_AIR_MIN;
  return (uint8_t)hi;
}

uint8_t settingsBoxTempLimit() {
  int lim = (int)maxSafeChamberTemp - SET_MAXTEMP_MARGIN;
  // the Max. air temp must still fit SET_AIR_ABOVE_TARGET above the target
  int airMax = settingsAirTempMax();
  if (lim > airMax - SET_AIR_ABOVE_TARGET) lim = airMax - SET_AIR_ABOVE_TARGET;
  if (lim < SET_TEMP_MIN) lim = SET_TEMP_MIN;
  return (uint8_t)lim;
}

uint8_t settingsAirTempMin() {
  int lo = SET_AIR_MIN;
  if (currentDryMode == DRY_MODE_TARGET_TEMP) {
    int t = (int)targetTemp + SET_AIR_ABOVE_TARGET;   // targetTemp is whole degrees (clamped above)
    if (t > lo) lo = t;
  }
  uint8_t hi = settingsAirTempMax();
  if (lo > hi) lo = hi;
  return (uint8_t)lo;
}

// (noinline: one shared copy of the 32-bit divide / multiply, smaller on the Nano)
__attribute__((noinline)) uint16_t settingsTimerMinutes() {
  return (uint16_t)(targetTimeSeconds / 60UL);
}

__attribute__((noinline)) void settingsSetTimerMinutes(uint16_t minutes) {
  targetTimeSeconds = (unsigned long)minutes * 60UL;
}

void settingsClampAll() {
  targetTemp     = clampU8((int)lroundf(targetTemp), SET_TEMP_MIN, settingsBoxTempLimit());
  maxAirTemp     = clampU8((int)lroundf(maxAirTemp), settingsAirTempMin(), settingsAirTempMax());   // after the target
  targetHumidity = clampU8((int)lroundf(targetHumidity), SET_HUM_MIN, SET_HUM_MAX);

  uint16_t t = settingsTimerMinutes();
  t = (t / SET_TIMER_STEP_MIN) * SET_TIMER_STEP_MIN;            // snap to 30 min grid
  if (currentDryMode == DRY_MODE_TARGET_TEMP) {
    if (t < SET_TIMER_STEP_MIN) t = SET_TIMER_TEMP_MAX_MIN;       // indefinite not allowed -> max
    if (t > SET_TIMER_TEMP_MAX_MIN) t = SET_TIMER_TEMP_MAX_MIN;
  } else {
    if (t > SET_TIMER_HUM_MAX_MIN) t = SET_TIMER_HUM_MAX_MIN;
  }
  settingsSetTimerMinutes(t);
}

static StoredSettings snapshot() {
  StoredSettings s;
  s.magic      = SETTINGS_MAGIC;
  s.version    = SETTINGS_VERSION;
  s.mode       = (uint8_t)currentDryMode;
  s.targetHum  = (uint8_t)targetHumidity;   // whole numbers: settingsSave() clamps first
  s.targetTemp = (uint8_t)targetTemp;
  s.maxAir     = (uint8_t)maxAirTemp;
  s.reserved   = 0;
  s.timerMin   = settingsTimerMinutes();
  return s;
}

void settingsLoad() {
  StoredSettings s;
  EEPROM.get(EEPROM_DRYER_SETTINGS_ADDR, s);
  if (s.magic == SETTINGS_MAGIC && (s.version == 1 || s.version == SETTINGS_VERSION)) {
    currentDryMode = (s.mode == (uint8_t)DRY_MODE_TARGET_TEMP) ? DRY_MODE_TARGET_TEMP : DRY_MODE_TARGET_HUM;
    targetHumidity = s.targetHum;
    targetTemp     = s.targetTemp;
    if (s.version == SETTINGS_VERSION) maxAirTemp = s.maxAir;   // version 1: keep the default
    settingsSetTimerMinutes(s.timerMin);
    LOG_INFO(Serial.println(F("[SETTINGS] Loaded dryer settings from EEPROM.")));
  } else {
    LOG_INFO(Serial.println(F("[SETTINGS] No stored dryer settings, using defaults.")));
  }
  settingsClampAll();
  heaterPID.setpoint = targetTemp;
#if SETTINGS_KEEP_LAST_SAVED
  s_lastSaved = snapshot();
#endif
}

void settingsSave() {
  settingsClampAll();
  StoredSettings s = snapshot();
#if SETTINGS_KEEP_LAST_SAVED
  if (memcmp(&s, &s_lastSaved, sizeof(s)) == 0) return;  // nothing changed: spare the flash
#endif
  EEPROM.put(EEPROM_DRYER_SETTINGS_ADDR, s);
#if defined(ESP32) || defined(ESP8266)
  EEPROM.commit();
#endif
#if SETTINGS_KEEP_LAST_SAVED
  s_lastSaved = s;
#endif
  LOG_INFO(Serial.println(F("[SETTINGS] Dryer settings saved.")));
}
