#ifndef DRYER_SETTINGS_H
#define DRYER_SETTINGS_H

// ============================================================================
// Dryer settings: limits, defaults and EEPROM persistence for the values the
// user edits from the OLED settings menu.
//
// The live values are the existing control globals (currentDryMode,
// targetHumidity, targetTemp, maxAirTemp, targetTimeSeconds). This module
// only clamps them, and loads/saves them.
// ============================================================================

#include <Arduino.h>

// ---- Target humidity (Target Humidity mode) --------------------------------
#define SET_HUM_MIN        15
#define SET_HUM_MAX        60
#define SET_HUM_STEP       1

// ---- Target temperature (Target Temperature mode: box air, SHT40) ----------
#define SET_TEMP_MIN       30     // lowest Target Temperature (C)
#define SET_TEMP_STEP      1
// Target Temperature may be set up to (box safety trip limit - margin), so
// normal PID overshoot never trips the E-stop (maxSafeChamberTemp, default 60 C).
// Target Humidity mode heats the box up to this limit too.
#define SET_MAXTEMP_MARGIN 3

// ---- Max. air temperature (both modes: heater outlet air, NTC) -------------
// The hottest air the heater may blow into the box. The outlet loop holds the
// air HEATER_OUTLET_MARGIN_C below it; the heater switches off at it.
#define SET_AIR_MIN        40                        // C, never lower
#define SET_AIR_MAX        ((int)HEATER_OUTLET_MAX_C) // hardware limit (user_config.h)
#define SET_AIR_STEP       1
// Target Temperature mode: the air must be at least this much hotter than the
// box target, so the box can actually reach it. Raising the target (or switching
// to Target Temperature mode) raises the Max. air temp with it if needed.
#define SET_AIR_ABOVE_TARGET 8

// ---- Timer -----------------------------------------------------------------
#define SET_TIMER_STEP_MIN     30
#define SET_TIMER_HUM_MAX_MIN  (24 * 60)  // Target Humidity mode: 0:30..24:00, or indefinite
#define SET_TIMER_TEMP_MAX_MIN (8 * 60)   // Target Temperature mode: 0:30..8:00
#define SET_TIMER_INDEFINITE   0          // 0 minutes = run until stopped (hum mode only)

// ---- Defaults --------------------------------------------------------------
#define SET_DEFAULT_MAX_AIR    SET_AIR_MAX
#define SET_DEFAULT_TIMER_MIN  (4 * 60)

// Highest box temperature: the top of the Target Temperature range, and what
// Target Humidity mode heats the box to.
uint8_t settingsBoxTempLimit();

// Lowest Max. air temp right now: SET_AIR_MIN, and in Target Temperature mode
// at least targetTemp + SET_AIR_ABOVE_TARGET.
uint8_t settingsAirTempMin();

// Clamp all live settings into their valid ranges (and the timer to the
// active mode's limits). Call after changing the mode.
void settingsClampAll();

// Timer helpers in minutes (0 = indefinite).
uint16_t settingsTimerMinutes();
void settingsSetTimerMinutes(uint16_t minutes);

void settingsLoad();   // call once in setup(), after EEPROM is ready
void settingsSave();   // writes only if something changed

#endif
