#include "led_manager.h"
#include "config.h"
#include "control.h"
#include "user_config.h"
#include <Arduino.h>
#if BOARD_HAS_LED_MANAGER && LED_MANAGER_ENABLED
#include <Wire.h>
#include "i2c_lite.h"   // liteI2cNoteError()
#endif

#if BOARD_HAS_LED_MANAGER

// TCA6408A I2C 8-bit I/O expander address on VOXEL3D carrier
#define TCA6408A_ADDR 0x20

LEDState ledState = {
  .mode = LED_MODE_AUTO_STATUS,
  .r = 255,
  .g = 255,
  .b = 255,
  .brightness = 255,
  .speedMs = 1500,
  .enabled = true
};

static uint8_t lastPhysicalOut = 0xFF;   // 0xFF = unknown: send on the next update
// Gen.1 main board: the TCA6408A hangs on the printer's I2C (J1), not on the
// Nano's bus, so it never answers here. Probe once at start-up; if it is not
// there, leave it alone, so its missing ACKs don't trigger a bus recovery
// every second (which also kept restarting the SHT40).
static int8_t s_expander = -1;           // -1 = not probed yet, 0 = absent, 1 = present

static void writeExpanderRGB(uint8_t r, uint8_t g, uint8_t b) {
#if LED_MANAGER_ENABLED
  uint8_t outVal = 0;
  // Apply thresholding for digital TCA6408A MOSFET outputs
  if (r > 30) outVal |= (1 << 0);
  if (g > 30) outVal |= (1 << 1);
  if (b > 30) outVal |= (1 << 2);

  if (s_expander == 1 && outVal != lastPhysicalOut) {
    Wire.beginTransmission(TCA6408A_ADDR);
    Wire.write(0x01); // Output Port Register
    Wire.write(outVal);
    if (Wire.endTransmission() == 0) lastPhysicalOut = outVal;
    else liteI2cNoteError();          // -> I2C bus recovery in loop(), then sent again
  }
#endif

  if (LED_PIN >= 0) {
    digitalWrite(LED_PIN, (r > 30 || g > 30 || b > 30) ? HIGH : LOW);
  }
}

// Also called after an I2C bus recovery: configure the expander again and
// re-send the current colour on the next update.
void initLEDs() {
#if LED_MANAGER_ENABLED
  if (s_expander == 0) return;            // not on this bus (probed at start-up)
  // Configure TCA6408A expander outputs for 24V RGB strip driver channels
  Wire.beginTransmission(TCA6408A_ADDR);
  Wire.write(0x03); // Configuration Register
  Wire.write(0x00); // Set all pins as OUTPUT
  bool ok = Wire.endTransmission() == 0;
  if (s_expander < 0) {                   // first call (setup): decide once
    s_expander = ok ? 1 : 0;
    if (!ok) Serial.println(F("[LED] No TCA6408A on the I2C bus: strip control off"));
  }
  lastPhysicalOut = 0xFF;
#endif

  if (LED_PIN >= 0) {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
  }

  writeExpanderRGB(0, 0, 0);
}

void setStripColor(uint8_t r, uint8_t g, uint8_t b) {
  static uint8_t curAppliedR = 0;
  static uint8_t curAppliedG = 0;
  static uint8_t curAppliedB = 0;
  curAppliedR = r;
  curAppliedG = g;
  curAppliedB = b;
  writeExpanderRGB(curAppliedR, curAppliedG, curAppliedB);
}

static uint16_t& getAnimStep() {
  static uint16_t animStep = 0;
  return animStep;
}

void setLEDMode(LEDMode mode) {
  ledState.mode = mode;
  getAnimStep() = 0;
}

void setLEDManualColor(uint8_t r, uint8_t g, uint8_t b) {
  ledState.r = r;
  ledState.g = g;
  ledState.b = b;
}

void setLEDBrightness(uint8_t brightness) {
  ledState.brightness = brightness;
}

void setLEDSpeed(uint16_t speedMs) {
  if (speedMs < 100) speedMs = 100;
  if (speedMs > 10000) speedMs = 10000;
  ledState.speedMs = speedMs;
}

void setLEDEnabled(bool enable) {
  ledState.enabled = enable;
  if (!enable) {
    setStripColor(0, 0, 0);
  }
}

const char* getLEDModeString() {
  switch (ledState.mode) {
    case LED_MODE_OFF: return "OFF";
    case LED_MODE_SOLID: return "SOLID";
    case LED_MODE_AUTO_STATUS: return "AUTO_STATUS";
    case LED_MODE_BREATHE: return "BREATHE";
    case LED_MODE_BLINK: return "BLINK";
    case LED_MODE_RAINBOW: return "RAINBOW";
    default: return "UNKNOWN";
  }
}

static void hsvToRgb(uint16_t h, uint8_t s, uint8_t v, uint8_t &r, uint8_t &g, uint8_t &b) {
  uint8_t region = h / 60;
  uint16_t remainder = (h - (region * 60)) * 6;
  uint8_t p = (v * (255 - s)) >> 8;
  uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
  uint8_t t = (v * (255 - ((s * (1530 - remainder)) >> 8))) >> 8;

  switch (region) {
    case 0: r = v; g = t; b = p; break;
    case 1: r = q; g = v; b = p; break;
    case 2: r = p; g = v; b = t; break;
    case 3: r = p; g = q; b = v; break;
    case 4: r = t; g = p; b = v; break;
    default: r = v; g = p; b = q; break;
  }
}

void updateLEDs() {
  static unsigned long lastLEDTick = 0;
  if (!ledState.enabled || ledState.mode == LED_MODE_OFF) {
    setStripColor(0, 0, 0);
    return;
  }

  unsigned long now = millis();
  if (now - lastLEDTick < 30) return;
  lastLEDTick = now;

  uint8_t targetR = 0, targetG = 0, targetB = 0;

  switch (ledState.mode) {
    case LED_MODE_AUTO_STATUS: {
      // Context-aware automatic LED status indication:
      // 1. Critical safety trigger / sensor error => High priority Flashing RED
      if (safetyTriggered || (sensorErrorFlags != SENSOR_OK)) {
        bool flash = ((now / 350) % 2) == 0;
        targetR = flash ? 255 : 0;
        targetG = 0;
        targetB = 0;
      } else if (currentSystemState == SYSTEM_ON) {
        // Actively drying / heating element running => Warm Orange / Yellow
        targetR = 255;
        targetG = 120;
        targetB = 0;
      } else if (currentSystemState == SYSTEM_STANDBY) {
        // Ready / standby monitoring => Calm Cyan
        targetR = 0;
        targetG = 180;
        targetB = 255;
      } else if (currentSystemState == SYSTEM_STEALTH) {
        // Quiet / night mode => Dim Green
        targetR = 0;
        targetG = 120;
        targetB = 20;
      } else {
        // SYSTEM_OFF => LEDs dark
        targetR = 0;
        targetG = 0;
        targetB = 0;
      }
      break;
    }

    case LED_MODE_SOLID: {
      targetR = (uint16_t(ledState.r) * ledState.brightness) / 255;
      targetG = (uint16_t(ledState.g) * ledState.brightness) / 255;
      targetB = (uint16_t(ledState.b) * ledState.brightness) / 255;
      break;
    }

    case LED_MODE_BLINK: {
      uint32_t cycle = now % ledState.speedMs;
      bool onState = (cycle < (ledState.speedMs / 2));
      if (onState) {
        targetR = (uint16_t(ledState.r) * ledState.brightness) / 255;
        targetG = (uint16_t(ledState.g) * ledState.brightness) / 255;
        targetB = (uint16_t(ledState.b) * ledState.brightness) / 255;
      } else {
        targetR = targetG = targetB = 0;
      }
      break;
    }

    case LED_MODE_BREATHE: {
      uint32_t cycle = now % ledState.speedMs;
      float progress = (float)cycle / (float)ledState.speedMs;
      // Sine wave breathing intensity factor [0.1 .. 1.0]
      float factor = 0.5f * (1.0f + sinf(progress * 2.0f * 3.14159f));
      uint8_t dynamicBr = (uint8_t)(ledState.brightness * (0.15f + 0.85f * factor));
      targetR = (uint16_t(ledState.r) * dynamicBr) / 255;
      targetG = (uint16_t(ledState.g) * dynamicBr) / 255;
      targetB = (uint16_t(ledState.b) * dynamicBr) / 255;
      break;
    }

    case LED_MODE_RAINBOW: {
      uint16_t& animStep = getAnimStep();
      animStep = (animStep + 1) % 360;
      hsvToRgb(animStep, 255, ledState.brightness, targetR, targetG, targetB);
      break;
    }

    default:
      targetR = targetG = targetB = 0;
      break;
  }

  setStripColor(targetR, targetG, targetB);
}

#endif // BOARD_HAS_LED_MANAGER
