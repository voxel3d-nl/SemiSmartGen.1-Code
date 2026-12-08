#include "config_helpers.h"
#include "config.h"   // Serial (UartLite on the Nano), i2c_lite
#include "user_config.h"
#include "i2c_lite.h"

void readCharsFromEEPROM(int addr, char* outBuf, size_t maxLen) {
  if (!outBuf || maxLen == 0) return;
  size_t i = 0;
  for (; i < maxLen - 1; ++i) {
    char c = char(EEPROM.read(addr + i));
    if (c == '\0' || (uint8_t)c == 0xFF) break;
    outBuf[i] = c;
  }
  outBuf[i] = '\0';
}

void writeCharsToEEPROM(int addr, const char* str, size_t maxLen) {
  size_t len = str ? strlen(str) : 0;
  for (size_t i = 0; i < maxLen; ++i) {
    if (i < len) EEPROM.write(addr + i, str[i]);
    else EEPROM.write(addr + i, 0);
  }
#if defined(ESP32) || defined(ESP8266)
  EEPROM.commit();
#endif
}

void writeStringToEEPROM(int addr, const String& str, int maxLen) {
  writeCharsToEEPROM(addr, str.c_str(), maxLen);
}

void scanI2CBus() {
  Serial.print(F("[I2C] Scanning I2C bus..."));
  byte count = 0;
  for (byte i = 8; i < 120; i++) {
    if (liteI2cProbe(i)) {
      Serial.print(F("[I2C] Found device at address 0x")); Serial.print(i, HEX);
      if (i == 0x3C || i == 0x3D) Serial.print(F(" (OLED Display)"));
      else if (i == 0x44) Serial.print(F(" (SHT4x Temp/Hum Sensor)"));
      else if (i == 0x20 || i == 0x38) Serial.print(F(" (TCA6408A I/O Expander)"));
      Serial.println();
      count++;
    }
  }
  if (count == 0) {
    Serial.println(F("[I2C] WARNING: No I2C devices responded! Check pullups (4.7k to 3.3V) and wiring."));
  } else {
    Serial.print(F("[I2C] Total devices detected: ")); Serial.println(count);
  }
}
