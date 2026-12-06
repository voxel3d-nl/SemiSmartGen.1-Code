#ifndef LED_MANAGER_H
#define LED_MANAGER_H

#include <Arduino.h>
#include "user_config.h"

#if BOARD_HAS_LED_MANAGER

// ============================================================================
// LED Manager Architecture Note:
// On the VOXEL3D Carrier Board, RGB lighting drives the external
// 24V RGB LED Strip via the carrier board's onboard TCA6408A I2C GPIO expander
// (Address 0x20) and buffer stage (IC1/IC2). Because communication is performed
// over standard standard I2C (Wire library) through carrier pins A4 (SDA) and A5 (SCL),
// non-ESP32 boards (such as Arduino Nano R4 and classic Arduino Nano)
// fully support the LED strip feature without requiring ESP32-specific hardware.
// ============================================================================

enum LEDMode {
  LED_MODE_OFF,
  LED_MODE_SOLID,
  LED_MODE_AUTO_STATUS,  // Dynamic state indicator (Red=Error, Orange/Yellow=Drying, Cyan=Standby, Blue=Cooling/Off)
  LED_MODE_BREATHE,      // Smooth breathing/pulsing animation
  LED_MODE_BLINK,        // Visual alert flashing
  LED_MODE_RAINBOW       // Cycle through color spectrum
};

struct LEDState {
  LEDMode mode;
  uint8_t r;
  uint8_t g;
  uint8_t b;
  uint8_t brightness;
  uint16_t speedMs;
  bool enabled;
};

extern LEDState ledState;

void initLEDs();
void updateLEDs();
void setStripColor(uint8_t r, uint8_t g, uint8_t b);
void setLEDMode(LEDMode mode);
void setLEDManualColor(uint8_t r, uint8_t g, uint8_t b);
void setLEDBrightness(uint8_t brightness);
void setLEDSpeed(uint16_t speedMs);
void setLEDEnabled(bool enable);
const char* getLEDModeString();

#endif // BOARD_HAS_LED_MANAGER

#endif
