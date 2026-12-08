#ifndef SERIAL_LOG_H
#define SERIAL_LOG_H

#include <Arduino.h>

void serialLogWrite(const char* data, size_t len);
void serialLogPrintln(const char* str);
void serialLogPrintln(const __FlashStringHelper* str);   // same, for F("...") text kept in flash
void serialLogPrintf(const char* fmt, ...);
void copySerialLogBuffer(char* outBuf, size_t maxLen);

// Serial.print(value, 1) without the generic float printer (~0.4 KB smaller on the Nano)
void serialPrintFixed1(float value);

#endif
