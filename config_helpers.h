#ifndef CONFIG_HELPERS_H
#define CONFIG_HELPERS_H

#include <Arduino.h>
#include <EEPROM.h>
#include "user_config.h"

void readCharsFromEEPROM(int addr, char* outBuf, size_t maxLen);
void writeCharsToEEPROM(int addr, const char* str, size_t maxLen);
void writeStringToEEPROM(int addr, const String& str, int maxLen);
void scanI2CBus();

#endif
