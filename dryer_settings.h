#ifndef DRYER_SETTINGS_H
#define DRYER_SETTINGS_H

// ============================================================================
// Dryer settings: limits, defaults and EEPROM persistence for the values the
// user edits from the OLED settings menu.
//
// The live values are the existing control globals (currentDryMode,
// targetHumidity, targetTemp, maxDryTemp, targetTimeSeconds). This module
// only clamps them, and loads/saves them.
// ============================================================================

#include <Arduino.h>

// ---- Target humidity (Target Humidity mode) --------------------------------
#define SET_HUM_MIN        15
#define SET_HUM_MAX        60
#define SET_HUM_STEP       1

// ---- Temperatures ----------------------------------------------------------
#define SET_TEMP_MIN       30     // lowest target / max temperature (C)
#define SET_TEMP_STEP      1
// Max. Temperature may be set up to (safety trip limit - margin), so normal
// PID overshoot never trips the E-stop (maxSafeChamberTemp, default 60 C).
#define SET_MAXTEMP_MARGIN 3

// ---- Timer -----------------------------------------------------------------
#define SET_TIMER_STEP_MIN     30
#define SET_TIMER_HUM_MAX_MIN  (24 * 60)  // Target Humidity mode: 0:30..24:00, or indefinite
#define SET_TIMER_TEMP_MAX_MIN (8 * 60)   // Target Temperature mode: 0:30..8:00
#define SET_TIMER_INDEFINITE   0          // 0 minutes = run until stopped (hum mode only)

// ---- Defaults --------------------------------------------------------------
#define SET_DEFAULT_MAX_TEMP   55
#define SET_DEFAULT_TIMER_MIN  (4 * 60)

// Highest value the Max. Temperature setting may take right now.
uint8_t settingsMaxTempLimit();

// Clamp all live settings into their valid ranges (and the timer to the
// active mode's limits). Call after changing the mode or the max temperature.
void settingsClampAll();

// Timer helpers in minutes (0 = indefinite).
uint16_t settingsTimerMinutes();
void settingsSetTimerMinutes(uint16_t minutes);

void settingsLoad();   // call once in setup(), after EEPROM is ready
void settingsSave();   // writes only if something changed

#endif
