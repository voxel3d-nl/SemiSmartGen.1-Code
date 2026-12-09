#ifndef UI_REFRESH_H
#define UI_REFRESH_H

// ============================================================================
// Send only what changed (U8g2 full-buffer displays: Nano R4 / Nano ESP32)
//
// The frame buffer is cut into rows of 8 pixels ("tile rows", the unit the
// SSD1306 / SH1107 are written in). A row is sent when its checksum differs
// from the one sent last time, when full = true, or when it is this frame's
// turn in the rotation: one unchanged row per frame is re-sent anyway, which
// invisibly repairs pixels a disturbance garbled (the whole screen every 8 or
// 16 frames) without one long blocking transfer. At 100 kHz a full SH1107
// frame takes ~200 ms, a changing number only a few ms. Between the rows the
// buttons are sampled (uiInputService), so a tap during a long transfer
// (e.g. a screen change) is not missed.
// (The classic Nano's OledLite driver does the same per page itself.)
// ============================================================================

#include <Arduino.h>
#include "user_config.h"
#include "i2c_lite.h"

void uiInputService();   // defined in the UI header: samples the buttons every 10 ms

template <class Display>
void uiSendChangedRows(Display &d, bool full) {
  static uint16_t sums[16];                       // up to 16 tile rows = 128 px
  static uint8_t turn = 0;                        // row re-sent this frame anyway
  uint8_t *buf = d.getBufferPtr();
  uint8_t tw = d.getBufferTileWidth();
  uint8_t th = d.getBufferTileHeight();
  if (th > 16) th = 16;
  uint16_t rowBytes = (uint16_t)tw * 8;
  for (uint8_t r = 0; r < th; r++) {
    const uint8_t *p = buf + (uint16_t)r * rowBytes;
    uint16_t sum = 0;                             // rotate + add
    for (uint16_t i = 0; i < rowBytes; i++) sum = (uint16_t)((sum << 1) | (sum >> 15)) + p[i];
    if (full || sum != sums[r] || r == turn) {
      sums[r] = sum;
      d.updateDisplayArea(0, r, tw, 1);
      uiInputService();
    }
  }
  if (++turn >= th) turn = 0;
}

#endif
