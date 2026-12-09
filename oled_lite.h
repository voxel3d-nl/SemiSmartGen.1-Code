#ifndef OLED_LITE_H
#define OLED_LITE_H

// ============================================================================
// OledLite: small SSD1306 128x64 (I2C) driver for the classic Nano
//
// Implements exactly the part of the U8g2 API that UI-ssd1306.h uses, with the
// same method names, so the UI code is identical for every board:
//   begin, firstPage/nextPage (page buffer), setFont, setFontMode, setDrawColor,
//   drawStr, getStrWidth, drawPixel, drawHLine, drawVLine, drawBox, drawFrame
//
// Why: the full U8g2 library costs ~4.8 KB of flash on the Nano; this is ~1 KB.
// It reads the normal U8g2 font format (the fonts in ui_fonts.h and U8g2's own
// fonts), decodes glyphs with the same algorithm and uses U8g2's string-width
// rule, so the screen looks pixel-for-pixel the same as with U8g2.
// The Nano R4 / ESP32 builds keep using the real U8g2 library.
//
// Only transparent text (setFontMode(1)) and draw colours 0 / 1 are supported:
// that is all the UI needs.
// ============================================================================

#include <Arduino.h>

// Used on AVR (classic Nano). OLED_LITE_FORCE lets the PC test build use it too.
#if defined(__AVR__) || defined(OLED_LITE_FORCE)
  #define OLED_LITE 1
#else
  #define OLED_LITE 0
#endif

#if OLED_LITE

#define OLED_W 128
#define OLED_H 64
#define OLED_I2C_ADDR 0x3C

class OledLite {
public:
  // Initialise the controller and clear the screen. rotate180 = mount upside down.
  void begin(bool rotate180 = false);
  void setBusClock(uint32_t) {}            // the I2C clock is set by i2c_lite (I2C_CLOCK_HZ)

  // Page loop, as in U8g2:  firstPage(); do { draw... } while (nextPage());
  // The whole picture is drawn 8 times, once for each 8-pixel-high band.
  // A band is only sent to the display if it changed since the last frame
  // (checksum per band), plus one unchanged band per frame in rotation (repairs
  // garbled pixels, the whole screen every 8 frames). At 100 kHz a full frame
  // takes ~95 ms, a changing number only a few ms. After each band sent the
  // buttons are sampled (uiInputService()), so a tap during a long transfer
  // is not missed.
  void firstPage();
  bool nextPage();
  // Send every band of the next frame, changed or not (repairs pixels that a
  // disturbed transfer garbled; same content, so nothing visible happens).
  void forceFullRefresh() { _full = true; }
  // Re-send the controller settings of begin() WITHOUT "display off" and
  // without clearing it: invisible, repairs settings a disturbance changed.
  void refreshSettings(bool rotate180 = false);

  void setFont(const uint8_t *font);
  void setFontMode(uint8_t) {}             // text is always transparent
  void setDrawColor(uint8_t color) { _color = color; }

  int16_t drawStr(int16_t x, int16_t y, const char *s) { return text(x, y, s, true); }   // y = baseline; returns the advance
  int16_t getStrWidth(const char *s) { return text(0, 0, s, false); }

  void drawBox(int16_t x, int16_t y, int16_t w, int16_t h);
  void drawPixel(int16_t x, int16_t y)            { drawBox(x, y, 1, 1); }
  void drawHLine(int16_t x, int16_t y, int16_t w) { drawBox(x, y, w, 1); }
  void drawVLine(int16_t x, int16_t y, int16_t h) { drawBox(x, y, 1, h); }
  void drawFrame(int16_t x, int16_t y, int16_t w, int16_t h);

  uint8_t *buffer() { return _buf; }       // current page (128 bytes, bit 0 = top row)
  uint8_t page() const { return _page; }

private:
  // Font header values (see U8g2 font format)
  struct FontInfo {
    uint8_t bits0, bits1;                  // run-length field sizes
    uint8_t bitsW, bitsH, bitsX, bitsY, bitsD;
    uint16_t startA, startLowA;            // offsets of the 'A' and 'a' glyph runs
  };
  // Glyph bit-stream reader
  struct Decoder {
    const uint8_t *ptr;
    uint8_t bit;
    uint8_t get(uint8_t cnt);
    int8_t getSigned(uint8_t cnt) { return (int8_t)get(cnt) - (int8_t)(1 << (cnt - 1)); }
  };

  const uint8_t *glyph(uint8_t c);         // glyph data (after the 2-byte record header) or nullptr
  // Reads the glyph header; returns delta x. w/xOff are filled in.
  int8_t glyphMetrics(Decoder &d, const uint8_t *g, uint8_t &w, uint8_t &h, int8_t &xOff, int8_t &yOff);
  // Draw (draw = true, returns the advance) or measure (returns the U8g2 string width)
  int16_t text(int16_t x, int16_t y, const char *s, bool draw);
  void decodeGlyph(Decoder &d, int16_t x, int16_t y, uint8_t w, uint8_t h);
  void sendCommands(const uint8_t *cmds, uint8_t n);   // cmds in flash
  void sendBand();                                     // current page -> display

  // No initialisers (zeroed RAM; begin()/firstPage() set what matters) - a
  // constructor would cost flash on the Nano.
  uint8_t _buf[OLED_W];
  uint8_t _page;
  uint8_t _color;             // 0 at start-up; the UI sets the colour before drawing
  const uint8_t *_font;
  FontInfo _fi;
  uint16_t _sum[OLED_H / 8];  // checksum of each band as last sent
  bool _full;                 // send all bands of the current frame
  uint8_t _turn;              // band re-sent this frame anyway (rotation)
};

#endif  // OLED_LITE
#endif  // OLED_LITE_H
