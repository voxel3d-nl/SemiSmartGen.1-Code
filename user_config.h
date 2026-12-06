#ifndef USER_CONFIG_H
#define USER_CONFIG_H

#define FIRMWARE_VERSION "2.352"

#define DISCORD_INVITE_URL "https://discord.gg/Am5hsrCZjn"

// Open-Source Licensing & Legal Notices
#define LEGAL_DISCLAIMER_NOTICE "SemiSMART VOXEL3D Carrier Firmware is licensed under the Apache License, Version 2.0. PROVIDED AS-IS WITHOUT WARRANTY OF ANY KIND."
#define LEGAL_COPYRIGHT_NOTICE   "Copyright (c) 2024-2025 SemiSMART Open Source Contributors."

// ============================================================================
// MCU Selection (Set the desired MCU to true and all others to false)
// Only ONE MCU option may be set to true at a time.
// ============================================================================
#define USE_BOARD_NANO_ESP32  true
#define USE_BOARD_NANO_R4     false
#define USE_BOARD_NANO        false
#define USE_BOARD_NANO_MATTER false

// ============================================================================
// Display selection: set exactly ONE to true
//   SSD1306  128 x 64,  list menu            -> UI-ssd1306.h   (all boards)
//   SH1107   128 x 128, icon-grid menu       -> UI-ssh1107.h   (Nano R4 / Nano ESP32 only)
// ============================================================================
#define USE_DISPLAY_SSD1306  false
#define USE_DISPLAY_SH1107   true 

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

#define DEFAULT_TARGET_HUMIDITY 20.0
#define DEFAULT_TARGET_TEMP 55.0
#define FAN_SPEED_PWM 255
#define FAN_MIN_SPEED 100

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
// The outlet air never goes above HEATER_OUTLET_MAX_C:
//  - a PI limiter holds the outlet at (MAX - MARGIN) whenever the box loop asks for more heat
//  - at MAX the heater is switched off hard, and stays off until the air is 5 C cooler
//  - at MAX + 15 C a safety fault (E-stop) is raised
#define HEATER_OUTLET_MAX_C     75.0f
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

#define USE_GPIO_INTERFACE true
#if BOARD_HAS_LED_MANAGER
  #define LED_MANAGER_ENABLED true
#else
  #define LED_MANAGER_ENABLED false
#endif
#endif