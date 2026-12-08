#ifndef UI_REFRESH_H
#define UI_REFRESH_H

// ============================================================================
// Send only what changed (U8g2 full-buffer displays: Nano R4 / Nano ESP32)
//
// The frame buffer is cut into rows of 8 pixels ("tile rows", the unit the
// SSD1306 / SH1107 are written in). A row is only sent when its checksum
// differs from the one sent last time, or when full = true. At 100 kHz a full
// SH1107 frame takes ~200 ms, a changing number only a few ms, so the UI stays
// responsive on the slower, more robust bus clock.
// (The classic Nano's OledLite driver does the same per page itself.)
// ============================================================================

#include <Arduino.h>
#include "user_config.h"
#include "i2c_lite.h"

template <class Display>
void uiSendChangedRows(Display &d, bool full) {
  static uint16_t sums[16];                       // up to 16 tile rows = 128 px
  uint8_t *buf = d.getBufferPtr();
  uint8_t tw = d.getBufferTileWidth();
  uint8_t th = d.getBufferTileHeight();
  if (th > 16) th = 16;
  uint16_t rowBytes = (uint16_t)tw * 8;
  for (uint8_t r = 0; r < th; r++) {
    const uint8_t *p = buf + (uint16_t)r * rowBytes;
    uint16_t sum = 0;                             // rotate + add
    for (uint16_t i = 0; i < rowBytes; i++) sum = (uint16_t)((sum << 1) | (sum >> 15)) + p[i];
    if (full || sum != sums[r]) {
      sums[r] = sum;
      d.updateDisplayArea(0, r, tw, 1);
    }
  }
}

#endif
