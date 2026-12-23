#ifndef USER_CONFIG_H
#define USER_CONFIG_H

#define FIRMWARE_VERSION "2.360"
#define FIRMWARE_BUILD   "B0.25"  // build tag, shown on the splash screen and in the serial boot line

#define DISCORD_INVITE_URL "https://discord.gg/Am5hsrCZjn"

// Licensing & legal notices (see LICENSE)
#define LEGAL_DISCLAIMER_NOTICE "SemiSmart Gen.1 firmware is licensed under the PolyForm Noncommercial License 1.0.0. PROVIDED AS-IS WITHOUT WARRANTY OF ANY KIND."
#define LEGAL_COPYRIGHT_NOTICE   "Copyright (c) 2024-2026 Voxel3D and the SemiSmart Gen.1 firmware contributors."

// ============================================================================
// MCU Selection
// true  = automatic: the board chosen in Tools > Board is detected at compile time
//         (see board_detect.h). Nothing to change when you switch boards.
// false = manual: set the desired MCU below to true and all others to false.
// ============================================================================
#define BOARD_AUTO_DETECT true

#if BOARD_AUTO_DETECT
  #include "board_detect.h"
#else
  #define USE_BOARD_NANO_ESP32  true
  #define USE_BOARD_NANO_R4     false
  #define USE_BOARD_NANO        false
  #define USE_BOARD_NANO_MATTER false
  #if USE_BOARD_NANO_ESP32
    #define BOARD_NAME "Arduino Nano ESP32"
  #elif USE_BOARD_NANO_R4
    #define BOARD_NAME "Arduino Nano R4"
  #elif USE_BOARD_NANO
    #define BOARD_NAME "Arduino Nano"
  #else
    #define BOARD_NAME "Arduino Nano Matter"
  #endif
#endif

// ============================================================================
// Display selection: set exactly ONE to true
//   SSD1306  128 x 64,  list menu            -> UI-ssd1306.h   (all boards)
//   SH1107   128 x 128, icon-grid menu       -> UI-ssh1107.h   (Nano R4 / Nano ESP32 only)
// The classic Nano only supports the SSD1306 (not enough RAM for the SH1107):
// when the board is detected as a classic Nano, the SSD1306 is used automatically.
// ============================================================================
#if BOARD_AUTO_DETECT && USE_BOARD_NANO
  #define USE_DISPLAY_SSD1306  true
  #define USE_DISPLAY_SH1107   false
#else
  #define USE_DISPLAY_SSD1306  false
  #define USE_DISPLAY_SH1107   true
#endif

// Set true if the UI shows upside down on your board (rotates 180 degrees).
#define DISPLAY_ROTATE_180 false

// SH1107 only: set true if the picture is wrapped sideways (about 1/4 of the width
// shifted to the other edge). false = column offset 0, right for the common blue
// 1.5" 128x128 modules; true = U8g2's generic SH1107 driver (column offset 96).
#define SH1107_GENERIC_OFFSET false

// Board Selection Validation
#define _BOARD_COUNT ((USE_BOARD_NANO_ESP32 ? 1 : 0) + (USE_BOARD_NANO_R4 ? 1 : 0) + (USE_BOARD_NANO ? 1 : 0) + (USE_BOARD_NANO_MATTER ? 1 : 0))
#if _BOARD_COUNT != 1
  #error "Configuration error: Exactly ONE board option (USE_BOARD_NANO_ESP32, USE_BOARD_NANO_R4, USE_BOARD_NANO, or USE_BOARD_NANO_MATTER) must be set to true in user_config.h!"
#endif

// Hardware Feature Capability Guards based on selected board type
#if USE_BOARD_NANO_ESP32
  #define BOARD_HAS_EMULATED_EEPROM 1
  #define BOARD_HAS_LED_MANAGER   1
  #define BOARD_HAS_SERVO         1
#elif USE_BOARD_NANO_R4
  #define BOARD_HAS_EMULATED_EEPROM 0
  #define BOARD_HAS_LED_MANAGER   1
  #define BOARD_HAS_SERVO         1
#elif USE_BOARD_NANO
  #define BOARD_HAS_EMULATED_EEPROM 0
  #define BOARD_HAS_LED_MANAGER   0
  #define BOARD_HAS_SERVO         0
#elif USE_BOARD_NANO_MATTER
  #define BOARD_HAS_EMULATED_EEPROM 1
  #define BOARD_HAS_LED_MANAGER   1
  #define BOARD_HAS_SERVO         1
#else
  #error "Unknown board selection! Check user_config.h"
#endif

// ============================================================================
// Serial log detail
//   1 = full log: boot steps, settings, PID gains, autocalibration progress, ...
//   0 = only warnings, faults, safety events and the 5 s [STATUS] line.
// The classic Nano defaults to 0: the full log text alone is ~4 KB of its 30 KB.
// ============================================================================
#ifndef SERIAL_LOG_VERBOSE
  #if USE_BOARD_NANO
    #define SERIAL_LOG_VERBOSE 0
  #else
    #define SERIAL_LOG_VERBOSE 1
  #endif
#endif

#define DEFAULT_TARGET_HUMIDITY 20.0
#define DEFAULT_TARGET_TEMP 55.0
// Fan duty while the dryer is ON (0-255, 255 = 100 %). The fan stays at this
// speed the whole time; only the heater is regulated. Maximum airflow keeps the
// outlet air (NTC) cool and spreads the heat through the box.
#define FAN_SPEED_PWM 255

// Adaptive fan (ON mode). The fan normally runs at FAN_SPEED_PWM. Only when the
// heater is at full power (its duty cap) and the outlet air (NTC) still stays
// more than FAN_ADAPT_BAND_C below its target (HEATER_OUTLET_MAX_C - margin)
// for FAN_ADAPT_DELAY_MS, the fan slows down step by step - not below
// FAN_ADAPT_MIN_PWM - so the air passes the heater more slowly and gets warmer.
// As soon as the heater backs off, or the outlet gets within 1 C of its target,
// the fan speeds up again. (Slowing down only while the heater is at full power
// means it can never run away like the old fan-follows-heater logic.)
#define FAN_ADAPT            true
#define FAN_ADAPT_MIN_PWM    128      // lowest adaptive fan duty (128 = 50 %)
#define FAN_ADAPT_BAND_C     3.0f     // "can't reach": outlet this far below its target
#define FAN_ADAPT_DELAY_MS   60000UL  // ...for this long, max. 65000 (a normal warm-up is not a reason)

// ============================================================================
// Fan start-up
// Many fans don't start turning at a low PWM duty, but keep turning once they
// run. So when the fan is started from standstill it first gets a short kick
// at FAN_KICK_PWM, and while it runs the duty never goes below FAN_MIN_SPEED.
// ============================================================================
#define FAN_MIN_SPEED 100     // lowest running duty (0-255), 100 = 39 %
#define FAN_KICK_PWM  255     // kick-start duty (0-255), 255 = 100 %
#define FAN_KICK_MS   1000    // kick-start time in ms (0 = no kick)

// ============================================================================
// Heater power
// ============================================================================
// Max. heater PWM duty in %. Was 60% (fuse margin for the 8.3 A fuse).
// If the fuse blows / the supply drops out at full power, lower this again.
#define HEATER_MAX_DUTY_PCT   80
// Full heater power until the chamber is this close to its setpoint (C),
// then the PID takes over. Bigger = less overshoot, slower final approach.
#define HEATER_BOOST_BAND_C   3.0f
// Box (SHT40) PI loop: default gains, until "Autocalibrate heater" has been run.
// Output in PWM counts (0-255) per C; Ki per second.
#define HEATER_PID_KP         15.0f
#define HEATER_PID_KI         0.3f
#define HEATER_PID_KD         0.0f

// ============================================================================
// Heater outlet air limit (NTC in the air stream behind the PTC heater)
// ============================================================================
// The user sets "Max. air temp" in the UI (40 C .. HEATER_OUTLET_MAX_C, default
// SET_DEFAULT_MAX_AIR = 61 C in dryer_settings.h; in Target Temperature mode at
// least target + 8 C).
// The outlet air never goes above it:
//  - a PI limiter holds the outlet at (Max. air temp - MARGIN) whenever the box loop asks for more heat
//  - at Max. air temp the heater is switched off hard, and stays off until the air is 5 C cooler
// Hardware generation of the SemiSmart board set:
//   1 = Gen 1: all Gen 1 boards, including main board revision 1.5 (Rev1.5 is a
//       board revision, not a generation). Max. air temp up to 70 C.
//   2 = Gen 2: the second hardware generation. Max. air temp up to 80 C.
// Always call the second generation "Gen 2" (never "Gen 1.5").
#ifndef HARDWARE_GEN
  #define HARDWARE_GEN 1
#endif

// HEATER_OUTLET_MAX_C is the hardware limit: the highest Max. air temp the UI allows.
// At HEATER_OUTLET_MAX_C + 15 C a safety fault (E-stop) is raised, whatever the setting.
#if HARDWARE_GEN == 2
  #define HEATER_OUTLET_MAX_C     80.0f
#else
  #define HEATER_OUTLET_MAX_C     70.0f
#endif

// Supply voltage of the NTC divider (main board 5V rail), in mV. Only used on
// the Nano ESP32: its ADC measures against ~3.1 V instead of this 5 V, so the
// reading is converted via calibrated millivolts. (The classic Nano and the
// Nano R4 run at 5V themselves: their reading is ratiometric and needs no value.)
#define NTC_SUPPLY_MV           5000
#define HEATER_OUTLET_MARGIN_C  3.0f
// Outlet PI loop: default gains, until "Autocalibrate heater" has been run.
#define HEATER_OUTLET_KP        8.0f
#define HEATER_OUTLET_KI        0.5f


#define _DISPLAY_COUNT ((USE_DISPLAY_SSD1306 ? 1 : 0) + (USE_DISPLAY_SH1107 ? 1 : 0))
#if _DISPLAY_COUNT != 1
  #error "Configuration error: set exactly ONE of USE_DISPLAY_SSD1306 / USE_DISPLAY_SH1107 to true in user_config.h."
#endif
#if USE_DISPLAY_SH1107 && USE_BOARD_NANO
  #error "The SH1107 128x128 display needs a Nano R4 or Nano ESP32 (not enough RAM on the classic Nano)."
#endif

// ============================================================================
// I2C bus robustness (display + SHT40 + LED expander share one bus that runs
// over the 65 cm HMI cable, next to fans, heater and printers)
// ============================================================================
// 80 kHz: a little slower than standard 100 kHz, for extra margin over the long
// cable. The UI only sends the parts of the screen that changed, so it stays
// responsive. Nano R4: its Wire library only knows 100 kHz / 400 kHz / 1 MHz,
// so there any value below 400 kHz runs at 100 kHz (see I2C_WIRE_CLOCK_HZ).
#define I2C_CLOCK_HZ        80000UL
// After a failed I2C transfer: free the bus (9 clock pulses + STOP), restart
// the I2C hardware and re-initialise display, SHT40 and LED expander. Without
// this, the Nano R4 Wire library stays stuck after a disturbed transfer, the
// screen freezes and the SHT40 cannot be read any more until a reset.
#define I2C_RECOVERY        true
// (The screen re-sends one unchanged 8-pixel row with every frame, in rotation:
// invisible, and it repairs pixels that a disturbed transfer may have garbled.)
// The display's own settings (orientation, multiplex, offset, contrast, ...)
// are re-sent this often, WITHOUT switching it off or clearing it, so nothing
// is visible. This repairs a setting that a disturbance changed without an
// I2C error being noticed (e.g. a shifted or mirrored picture). 0 = off.
#define DISPLAY_SETTINGS_REFRESH_MS  30000
// Hardware watchdog: resets the board (heater off) if loop() stops running.
#define WATCHDOG_ENABLE     true     // Nano R4 / Nano ESP32
#define WATCHDOG_MS         4000
// Classic Nano: off by default. Nanos with the OLD bootloader (many clones)
// end up in an endless reset loop after a watchdog reset. Only enable this
// if your Nano has the new (Optiboot) bootloader.
#define WATCHDOG_AVR        false

#define USE_GPIO_INTERFACE true
#if BOARD_HAS_LED_MANAGER
  #define LED_MANAGER_ENABLED true
#else
  #define LED_MANAGER_ENABLED false
#endif
#endif