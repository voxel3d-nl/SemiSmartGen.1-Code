// SemiSmart Gen.1 firmware, version v2.360
// Credits: Voxel3D (https://voxel3d.nl) and @RA2Storm, with contributions from the community.
// Licensed under the PolyForm Noncommercial License 1.0.0, see LICENSE.
// Sharing your own version? Keep these credits (see CONTRIBUTING.md and TRADEMARKS.md).
#include "functions.h"
#include "config.h"
#include "control.h"
#include "serial_log.h"
// OLED UI: everything for the selected display lives in one header (choose in user_config.h)
#include "user_config.h"
#if USE_DISPLAY_SH1107
  #include "UI-ssh1107.h"
#else
  #include "UI-ssd1306.h"
#endif
#include "dryer_settings.h"
#include "i2c_lite.h"
#include "heater_control.h"
#include "watchdog.h"
#if BOARD_HAS_LED_MANAGER
#include "led_manager.h"
#endif

#if WATCHDOG_AVR && defined(__AVR__)
// Classic Nano: after a watchdog reset the watchdog stays switched on (with
// the shortest timeout), so switch it off first thing, before setup().
void wdtOffAtBoot() __attribute__((naked, used, section(".init3")));
void wdtOffAtBoot() { MCUSR = 0; wdt_disable(); }
#endif

static unsigned long s_cooldownStartTimeRef = 0;
static unsigned long s_bootTestStartTime = 0;
static bool s_mmuUartModeEnabled = true;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
#if SERIAL_LOG_VERBOSE
  // Banner text lives in flash (FLASH_STR), not in the Nano's 2 KB RAM
  static const char BOOT_BANNER_LINE[] FLASH_STR = "====================================================";
  Serial.println(FSTR(BOOT_BANNER_LINE));
#endif
  Serial.println(F("   SemiSMART VOXEL3D Carrier v" FIRMWARE_VERSION " " FIRMWARE_BUILD " (" BOARD_NAME ")"));
#if SERIAL_LOG_VERBOSE
  Serial.println(F("   License: PolyForm Noncommercial 1.0.0            "));
  Serial.println(F("   (c) 2024-2026 Voxel3D and contributors           "));
  Serial.println(F("   Credits: Voxel3D and @RA2Storm                   "));
  Serial.println(F("   Community Discord: https://discord.gg/Am5hsrCZjn "));
  Serial.println(FSTR(BOOT_BANNER_LINE));
#endif

  LOG_INFO(Serial.println(F("[BOOT] Initializing I2C bus...")));
  // I2C at I2C_CLOCK_HZ (user_config.h). Classic Nano: lean polling driver
  // (i2c_lite), no Wire library. Other boards: Wire with a 25 ms timeout.
  liteI2cInit();
#if defined(ESP32)
  EEPROM.begin(2048);
#elif !defined(__AVR__)
  #if BOARD_HAS_EMULATED_EEPROM
    #if defined(ESP8266)
      EEPROM.begin(2048);
    #else
      EEPROM.begin();   // emulated EEPROM (Nano Matter)
    #endif
  #endif
#endif

  LOG_INFO(Serial.println(F("[BOOT] Initializing GPIO and control pins...")));
  initControlPins();

  LOG_INFO(Serial.println(F("[BOOT] Loading system settings from EEPROM...")));
  uint8_t savedDisp = EEPROM.read(EEPROM_DISP_TIMEOUT_ADDR);
  if (savedDisp != 0xFF) displayTimeoutMinutes = savedDisp;
  uint8_t savedMmu = EEPROM.read(EEPROM_MMU_MODE_ADDR);
  if (savedMmu != 0xFF) s_mmuUartModeEnabled = (savedMmu == 1);
  uint8_t savedTemp = EEPROM.read(EEPROM_MAX_TEMP_ADDR);
  if (savedTemp >= 40 && savedTemp <= 80) maxSafeChamberTemp = (float)savedTemp;
  heaterCtlInit();  // autocalibrated heater gains
  settingsLoad();   // drying mode, targets, max temp, timer (after maxSafeChamberTemp: it limits max temp)

  LOG_INFO(Serial.println(F("[BOOT] Initializing sensors...")));
  initSensors();

  LOG_INFO(Serial.println(F("[BOOT] Initializing OLED UI...")));
  uiInit();

#if BOARD_HAS_LED_MANAGER
  LOG_INFO(Serial.println(F("[BOOT] Initializing 24V RGB Strip LEDs...")));
  initLEDs();
#endif

  serialLogPrintln("[BOOT] Setup complete. System ready.");
  watchdogBegin();   // from here on, loop() must run at least every WATCHDOG_MS
}

// ----------------------------------------------------------------------------
// I2C bus recovery (I2C_RECOVERY in user_config.h)
// A failed transfer anywhere (display, SHT40, LED expander) sets an error flag.
// Here the bus is freed and restarted and the devices on it are set up again,
// so a disturbance costs one garbled frame instead of a frozen screen.
// At most once per second, so a missing device cannot keep the loop busy.
// ----------------------------------------------------------------------------
static void i2cRecoverIfNeeded(unsigned long now) {
#if I2C_RECOVERY
  static uint16_t lastRecovery = 0;                    // ms, low 16 bits are enough here
  static uint8_t logSkip = 0;
  if ((uint16_t)((uint16_t)now - lastRecovery) < 1000) return;   // flag stays set: handled next time
  if (!liteI2cTakeError()) return;
  lastRecovery = (uint16_t)now;
  if (logSkip == 0) Serial.println(F("[I2C] Bus recovery"));
  if (++logSkip >= 10) logSkip = 0;                    // log every 10th recovery
  liteI2cBusRecover();      // invisible: ~1 ms
  uiAfterBusRecovery();     // re-initialises the display only if it had the error
  sensorsI2cRestart();
  #if BOARD_HAS_LED_MANAGER
  initLEDs();
  #endif
  liteI2cTakeError();   // errors during the re-initialisation itself: try again next time
#else
  (void)now;
#endif
}

void loop() {
  watchdogKick();
  unsigned long now = millis();

  // OLED UI: polls the 3 buttons every 10 ms and redraws when needed
  uiTick(now, s_bootTestStartTime);

#if PRINTER_SYNC_PIN >= 0
  // Throttle physical sync check to non-blocking 50ms (only with a printer sync input)
  static unsigned long lastSyncCheck = 0;
  if (now - lastSyncCheck >= 50) {
    lastSyncCheck = now;
    checkPrinterSync(s_cooldownStartTimeRef);
  }
#endif

  // Throttle closed-loop PID thermal regulation & thermal security monitoring to 100ms (10 Hz) via regulationTimer
  static unsigned long regulationTimer = 0;
  if (now - regulationTimer >= 100) {
    regulationTimer = now;
    updateSensors();                 // one SHT40 + NTC reading for everything below
    updateThermalSecurityMonitor();
    runDehumidificationLogic(s_cooldownStartTimeRef, s_bootTestStartTime);
  }

  i2cRecoverIfNeeded(now);

#if BOARD_HAS_LED_MANAGER
  // LEDs only need refresh every 30ms
  static unsigned long lastLedTime = 0;
  if (now - lastLedTime >= 30) {
    lastLedTime = now;
    updateLEDs();
  }
#endif

  static unsigned long lastStatusPrint = 0;
  if (millis() - lastStatusPrint > 5000) {
    bool shtOk = climate.shtOk;
    Serial.print(F("[STATUS] SHT: ")); serialPrintFixed1(shtOk ? climate.boxTemp : -99.0f);
    Serial.print(F("C / ")); serialPrintFixed1(shtOk ? climate.boxHum : -99.0f);
    Serial.print(F("% (")); Serial.print(shtOk ? F("OK") : F("FAIL"));
    Serial.print(F(") | NTC: ")); serialPrintFixed1(climate.ntc);
    Serial.print(F("C | Diag: ")); Serial.println(getSensorErrorString());
    lastStatusPrint = millis();
  }
}
