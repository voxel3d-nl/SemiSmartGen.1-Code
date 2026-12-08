#ifndef WATCHDOG_H
#define WATCHDOG_H

// ============================================================================
// Hardware watchdog
//
// watchdogBegin() at the end of setup(), watchdogKick() at the start of every
// loop(). If loop() stops running for longer than WATCHDOG_MS (default 4 s),
// the board resets: all outputs go back to their power-up state (heater off)
// and the firmware starts again. Everything runs in loop() (no tasks), so one
// kick there covers the display, the sensors and the control loop together.
//
//   Nano R4      WDT library of the Renesas core (max. ~5.5 s)
//   Nano ESP32   ESP-IDF task watchdog on the loop() task
//   classic Nano avr/wdt.h, 4 s - only with WATCHDOG_AVR (see user_config.h)
// Settings: WATCHDOG_ENABLE, WATCHDOG_MS, WATCHDOG_AVR in user_config.h.
// ============================================================================

#include <Arduino.h>
#include "user_config.h"

#if WATCHDOG_ENABLE && defined(ARDUINO_ARCH_RENESAS)
  #include <WDT.h>
  inline void watchdogBegin() { WDT.begin(WATCHDOG_MS); }
  inline void watchdogKick()  { WDT.refresh(); }

#elif WATCHDOG_ENABLE && defined(ESP32)
  #include <esp_task_wdt.h>
  inline void watchdogBegin() {
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    // ESP-IDF 5: change the running task watchdog, or start it if it is off
    esp_task_wdt_config_t cfg = {};
    cfg.timeout_ms = WATCHDOG_MS;
    cfg.idle_core_mask = 0;          // only watch the tasks added below
    cfg.trigger_panic = true;        // panic = reset
    if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
  #else
    // ESP-IDF 4 (core 2.x): init also updates an already running task watchdog
    esp_task_wdt_init((WATCHDOG_MS + 999) / 1000, true);
  #endif
    esp_task_wdt_add(NULL);          // watch the loop() task
  }
  inline void watchdogKick() { esp_task_wdt_reset(); }

#elif WATCHDOG_AVR && defined(__AVR__)
  #include <avr/wdt.h>
  inline void watchdogBegin() { wdt_enable(WDTO_4S); }
  inline void watchdogKick()  { wdt_reset(); }

#else
  inline void watchdogBegin() {}
  inline void watchdogKick()  {}
#endif

#endif
