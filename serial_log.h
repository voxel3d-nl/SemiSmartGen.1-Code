#ifndef SERIAL_LOG_H
#define SERIAL_LOG_H

#include <Arduino.h>

void serialLogWrite(const char* data, size_t len);
void serialLogPrintln(const char* str);
void serialLogPrintf(const char* fmt, ...);
void copySerialLogBuffer(char* outBuf, size_t maxLen);

#endif
