#include "serial_log.h"
#include "user_config.h"
#include <stdarg.h>

#define SERIAL_LOG_RING_SIZE 64

static char s_logRing[SERIAL_LOG_RING_SIZE];
static size_t s_logHead = 0;
static size_t s_logCount = 0;

void serialLogWrite(const char* data, size_t len) {
  if (!data || len == 0) return;
  for (size_t i = 0; i < len; ++i) {
    s_logRing[s_logHead] = data[i];
    s_logHead = (s_logHead + 1) % SERIAL_LOG_RING_SIZE;
    if (s_logCount < SERIAL_LOG_RING_SIZE) {
      s_logCount++;
    }
  }
}

void serialLogPrintln(const char* str) {
  if (!str) return;
  Serial.println(str);
  serialLogWrite(str, strlen(str));
  serialLogWrite("\n", 1);
}

void serialLogPrintf(const char* fmt, ...) {
#if USE_BOARD_NANO
  char tmp[48];
#else
  char tmp[80];
#endif
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(tmp, sizeof(tmp), fmt, args);
  va_end(args);
  if (n > 0) {
    size_t len = (n < (int)sizeof(tmp)) ? (size_t)n : (sizeof(tmp) - 1);
    Serial.write((const uint8_t*)tmp, len);
    serialLogWrite(tmp, len);
  }
}

void copySerialLogBuffer(char* outBuf, size_t maxLen) {
  if (!outBuf || maxLen == 0) return;
  if (s_logCount == 0) {
    outBuf[0] = '\0';
    return;
  }
  size_t toCopy = (s_logCount < maxLen - 1) ? s_logCount : (maxLen - 1);
  size_t start = (s_logHead + SERIAL_LOG_RING_SIZE - s_logCount) % SERIAL_LOG_RING_SIZE;
  if (s_logCount > toCopy) {
    start = (start + (s_logCount - toCopy)) % SERIAL_LOG_RING_SIZE;
  }
  for (size_t i = 0; i < toCopy; ++i) {
    outBuf[i] = s_logRing[(start + i) % SERIAL_LOG_RING_SIZE];
  }
  outBuf[toCopy] = '\0';
}
