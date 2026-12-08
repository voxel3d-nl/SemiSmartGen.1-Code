#include "dryer_settings.h"
#include "config.h"
#include "control.h"

#define SETTINGS_MAGIC   0x5D3Au
#define SETTINGS_VERSION 1

struct __attribute__((packed)) StoredSettings {
  uint16_t magic;
  uint8_t  version;
  uint8_t  mode;        // DryMode
  uint8_t  targetHum;   // %RH
  uint8_t  targetTemp;  // C
  uint8_t  maxTemp;     // C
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

uint8_t settingsMaxTempLimit() {
  int lim = (int)maxSafeChamberTemp - SET_MAXTEMP_MARGIN;
  // The box can't get hotter than the air the heater blows in (held at outlet max - margin).
  int outletLim = (int)(HEATER_OUTLET_MAX_C - HEATER_OUTLET_MARGIN_C) - 2;
  if (outletLim < lim) lim = outletLim;
  if (lim < SET_TEMP_MIN) lim = SET_TEMP_MIN;
  return (uint8_t)lim;
}

// (noinline: one shared copy of the 32-bit divide / multiply, smaller on the Nano)
__attribute__((noinline)) uint16_t settingsTimerMinutes() {
  return (uint16_t)(targetTimeSeconds / 60UL);
}

__attribute__((noinline)) void settingsSetTimerMinutes(uint16_t minutes) {
  targetTimeSeconds = (unsigned long)minutes * 60UL;
}

void settingsClampAll() {
  maxDryTemp     = clampU8((int)lroundf(maxDryTemp), SET_TEMP_MIN, settingsMaxTempLimit());
  targetTemp     = clampU8((int)lroundf(targetTemp), SET_TEMP_MIN, (int)maxDryTemp);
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
  s.targetHum  = (uint8_t)lroundf(targetHumidity);
  s.targetTemp = (uint8_t)lroundf(targetTemp);
  s.maxTemp    = (uint8_t)lroundf(maxDryTemp);
  s.reserved   = 0;
  s.timerMin   = settingsTimerMinutes();
  return s;
}

void settingsLoad() {
  StoredSettings s;
  EEPROM.get(EEPROM_DRYER_SETTINGS_ADDR, s);
  if (s.magic == SETTINGS_MAGIC && s.version == SETTINGS_VERSION) {
    currentDryMode = (s.mode == (uint8_t)DRY_MODE_TARGET_TEMP) ? DRY_MODE_TARGET_TEMP : DRY_MODE_TARGET_HUM;
    targetHumidity = s.targetHum;
    targetTemp     = s.targetTemp;
    maxDryTemp     = s.maxTemp;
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
