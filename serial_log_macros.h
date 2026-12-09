#ifndef SERIAL_LOG_MACROS_H
#define SERIAL_LOG_MACROS_H

#if defined(USE_BOARD_NANO) && USE_BOARD_NANO
#define LOG_PRINT(x) ((void)0)
#define LOG_PRINTLN(x) ((void)0)
#define LOG_PRINTF(fmt, ...) ((void)0)
#else
#define LOG_PRINT(x) Serial.print(x)
#define LOG_PRINTLN(x) Serial.println(x)
#define LOG_PRINTF(fmt, ...) serialLogPrintf(fmt, ##__VA_ARGS__)
#endif

#endif