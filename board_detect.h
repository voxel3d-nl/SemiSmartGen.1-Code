#ifndef BOARD_DETECT_H
#define BOARD_DETECT_H

// ============================================================================
// Automatic board detection (compile time)
//
// The Arduino core of every board defines macros that say which board the sketch
// is being compiled for (from Tools > Board). This file turns them into the
// USE_BOARD_* switches the rest of the firmware uses, so you only pick the board
// in the IDE. Used when BOARD_AUTO_DETECT is true in user_config.h.
//
//   Board (Tools > Board)            Macro set by its core               Result
//   Arduino Nano ESP32               ARDUINO_NANO_ESP32                  USE_BOARD_NANO_ESP32
//   Arduino Nano R4                  ARDUINO_NANO_R4                     USE_BOARD_NANO_R4
//   Arduino Nano (ATmega328P)        ARDUINO_AVR_NANO                    USE_BOARD_NANO
//   Arduino Nano Matter              ARDUINO_NANO_MATTER / _ARCH_SILABS  USE_BOARD_NANO_MATTER
//
// Close relatives (other ESP32 / Renesas RA4M1 / ATmega328P boards such as the
// UNO R4 or UNO R3) are accepted with a note, as they run the same code; the
// SemiSMART carrier board pinout (config.h) is assumed.
// Anything else stops the build with a clear message.
//
// At run time boardName() returns the detected board, e.g. for the boot log.
// ============================================================================

#if defined(ARDUINO_NANO_ESP32)
  #define DETECTED_BOARD_NANO_ESP32 1
  #define DETECTED_BOARD_NAME "Arduino Nano ESP32"
#elif defined(ESP32)
  #define DETECTED_BOARD_NANO_ESP32 1
  #define DETECTED_BOARD_NAME "ESP32 (as Nano ESP32)"
  #pragma message("board_detect.h: generic ESP32 board, building as Nano ESP32 (check the pins in config.h)")

#elif defined(ARDUINO_NANO_R4)
  #define DETECTED_BOARD_NANO_R4 1
  #define DETECTED_BOARD_NAME "Arduino Nano R4"
#elif defined(ARDUINO_ARCH_RENESAS) || defined(ARDUINO_ARCH_RENESAS_UNO)
  #define DETECTED_BOARD_NANO_R4 1
  #define DETECTED_BOARD_NAME "Renesas RA4M1 (as Nano R4)"
  #pragma message("board_detect.h: Renesas RA4M1 board (e.g. UNO R4), building as Nano R4")

#elif defined(ARDUINO_AVR_NANO)
  #define DETECTED_BOARD_NANO 1
  #define DETECTED_BOARD_NAME "Arduino Nano"
#elif defined(__AVR_ATmega328P__)
  #define DETECTED_BOARD_NANO 1
  #define DETECTED_BOARD_NAME "ATmega328P (as Nano)"
  #pragma message("board_detect.h: ATmega328P board (e.g. UNO R3), building as classic Nano")

#elif defined(ARDUINO_NANO_MATTER) || defined(ARDUINO_ARCH_SILABS)
  #define DETECTED_BOARD_NANO_MATTER 1
  #define DETECTED_BOARD_NAME "Arduino Nano Matter"

#else
  #error "board_detect.h: unsupported board. Select Arduino Nano, Nano ESP32, Nano R4 or Nano Matter in Tools > Board, or set BOARD_AUTO_DETECT false in user_config.h and choose the board there."
#endif

// The USE_BOARD_* switches used throughout the firmware (exactly one is true)
#if defined(DETECTED_BOARD_NANO_ESP32)
  #define USE_BOARD_NANO_ESP32  true
#else
  #define USE_BOARD_NANO_ESP32  false
#endif
#if defined(DETECTED_BOARD_NANO_R4)
  #define USE_BOARD_NANO_R4     true
#else
  #define USE_BOARD_NANO_R4     false
#endif
#if defined(DETECTED_BOARD_NANO)
  #define USE_BOARD_NANO        true
#else
  #define USE_BOARD_NANO        false
#endif
#if defined(DETECTED_BOARD_NANO_MATTER)
  #define USE_BOARD_NANO_MATTER true
#else
  #define USE_BOARD_NANO_MATTER false
#endif

// Name of the board this firmware was built for (in flash), e.g. for the boot log
#define BOARD_NAME DETECTED_BOARD_NAME

#endif
