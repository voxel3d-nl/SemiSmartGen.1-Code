#ifndef CONFIG_H
#define CONFIG_H

/**
 * Copyright (c) 2024-2025 SemiSMART Open Source Contributors.
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at:
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include "user_config.h"

#if BOARD_HAS_SERVO
  #if defined(ESP32)
    class Servo {
    public:
        void attach(int pin) {
            this->pin = pin;
    #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
            ledcAttach(pin, 50, 14);
    #else
            ledcSetup(2, 50, 14);
            ledcAttachPin(pin, 2);
    #endif
        }
        void write(int angle) {
            if (angle < 0) angle = 0;
            if (angle > 180) angle = 180;
            int duty = map(angle, 0, 180, 410, 2048);
    #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
            ledcWrite(pin, duty);
    #else
            ledcWrite(2, duty);
    #endif
        }
    private:
        int pin;
    };
  #elif defined(ARDUINO_ARCH_SILABS)
    class Servo {
    public:
        void attach(int pin) {}
        void write(int angle) {}
    };
  #else
    #include <Servo.h>
  #endif
#endif

// ============================================================================
// SemiSMART V1 carrier board pinout (Arduino Nano socket)
// Matches SemiSmart_Troubleshooting_V6 (Config.h), the hardware test sketch.
// ============================================================================
//   D3   FAN        fan MOSFET, PWM
//   D6   BTN_ACTION SELECT button  (external 10k pull-down, pressed = HIGH)
//   D7   BTN_UP     [+] button     (external 10k pull-down, pressed = HIGH)
//   D8   BTN_DOWN   [-] button     (external 10k pull-down, pressed = HIGH)
//   D10  HEATER     PTC heater MOSFET, PWM
//   D12  SERVO      damper servo (not in the test sketch: unverified)
//   D13  on-board LED (unused)
//   A4   SDA        I2C: SSD1306 OLED (0x3C/0x3D), SHT40 (0x44)
//   A5   SCL
//   A7   NTC        100k NTC (B3950) from 5V to A7, 10k from A7 to GND
// ============================================================================
#define FAN_PIN          3
#define BTN_ACTION       6
#define BTN_UP           7
#define BTN_DOWN         8
#define HEATER_PIN       10
#define SERVO_PIN        12
#define NTC_PIN          A7
#define I2C_SDA          A4
#define I2C_SCL          A5

#define PRINTER_SYNC_PIN -1
#define LED_PIN -1

#define MAX_SAFE_TEMP 60.0f
#define MAX_SAFE_NTC_TEMP (HEATER_OUTLET_MAX_C + 15.0f)   // outlet air: safety fault (E-stop)
#define MAX_TEMP_CHANGE 15.0f
// Heater duty cap (HEATER_MAX_DUTY_PCT in user_config.h). The old cap was 60% (153)
// to stay clear of the 8.3 A fuse.
#define MAX_HEATER_PWM ((HEATER_MAX_DUTY_PCT * 255 + 50) / 100)

// Power Rail Monitoring Thresholds (90% Undervoltage & Regulator Current Limits)
#define VCC_NOMINAL_VOLTAGE        5.00f
#define VCC_MIN_VOLTAGE_THRESHOLD  4.50f
#define VCC_MAX_CURRENT_LIMIT_A    2.20f
#define V33_NOMINAL_VOLTAGE        3.30f
#define V33_MIN_VOLTAGE_THRESHOLD  2.97f
#define V33_MAX_CURRENT_LIMIT_MA   480

// ============================================================================
// EEPROM Memory Layout (Total allocated: 2048 bytes via EEPROM.begin(2048))
// ============================================================================

#define EEPROM_PID_KP_ADDR       700
#define EEPROM_PID_KI_ADDR       704
#define EEPROM_PID_KD_ADDR       708

#define EEPROM_DISP_TIMEOUT_ADDR 735
#define EEPROM_MMU_MODE_ADDR     736
#define EEPROM_MAX_TEMP_ADDR     737
#define EEPROM_SH1107_RES_ADDR   738
#define EEPROM_DISPLAY_TYPE_ADDR 739
#define EEPROM_DRYER_SETTINGS_ADDR 760   // 10 bytes: mode, targets, max temp, timer (dryer_settings.cpp)
#define EEPROM_HEATER_TUNE_ADDR    780   // 20 bytes: autocalibrated PI gains (heater_control.cpp)

void readCharsFromEEPROM(int addr, char* outBuf, size_t maxLen);
void writeStringToEEPROM(int addr, const String& str, int maxLen = 64);
void writeCharsToEEPROM(int addr, const char* str, size_t maxLen = 64);

void scanI2CBus();
#endif
