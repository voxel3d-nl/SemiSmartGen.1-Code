#include "oled_lite.h"

#if OLED_LITE
#include "i2c_lite.h"

#if defined(__AVR__)
  #include <avr/pgmspace.h>
  #define FLASH_ATTR_OLED PROGMEM
  #define OLED_READ(p) pgm_read_byte(p)
#else
  #define FLASH_ATTR_OLED
  #define OLED_READ(p) (*(const uint8_t *)(p))
#endif

// ----------------------------------------------------------------------------
// SSD1306 128x64 set-up: the same sequence as U8g2's ssd1306_128x64_noname driver
// ----------------------------------------------------------------------------
static const uint8_t OLED_INIT[] FLASH_ATTR_OLED = {
  0xAE,             // display off
  0xD5, 0x80,       // clock divide ratio / oscillator frequency
  0xA8, 0x3F,       // multiplex ratio 64
  0xD3, 0x00,       // display offset 0
  0x40,             // start line 0
  0x8D, 0x14,       // charge pump on
  0x20, 0x00,       // horizontal addressing mode
  0xA1, 0xC8,       // segment remap + COM scan direction (normal orientation)
  0xDA, 0x12,       // COM pins configuration
  0x81, 0xCF,       // contrast
  0xD9, 0xF1,       // pre-charge period
  0xDB, 0x40,       // VCOMH deselect level
  0x2E,             // scroll off
  0xA4,             // display RAM content
  0xA6,             // normal (not inverted)
};
static const uint8_t OLED_ROTATE_180[] FLASH_ATTR_OLED = { 0xA0, 0xC0 };   // mirror both axes
static const uint8_t OLED_ON[] FLASH_ATTR_OLED = { 0xAF };

// Each command is sent as its own I2C transfer: 0x00 (command follows) + byte,
// arguments in the same transfer - as U8g2 does it.
void OledLite::sendCommands(const uint8_t *cmds, uint8_t n) {
  liteI2cBeginWrite(OLED_I2C_ADDR);
  liteI2cSend(0x00);
  while (n--) liteI2cSend(OLED_READ(cmds++));
  liteI2cStop();
}

void OledLite::begin(bool rotate180) {
  liteI2cInit();                   // I2C_CLOCK_HZ (user_config.h); no-op if already running
  sendCommands(OLED_INIT, sizeof(OLED_INIT));
  if (rotate180) sendCommands(OLED_ROTATE_180, sizeof(OLED_ROTATE_180));
  _full = true;                    // clear the whole display RAM
  firstPage();
  while (nextPage()) {}
  sendCommands(OLED_ON, sizeof(OLED_ON));
}

void OledLite::refreshSettings(bool rotate180) {
  sendCommands(OLED_INIT + 1, sizeof(OLED_INIT) - 1);   // all of it except the leading 0xAE (display off)
  if (rotate180) sendCommands(OLED_ROTATE_180, sizeof(OLED_ROTATE_180));
  sendCommands(OLED_ON, sizeof(OLED_ON));                // already on: no change
}

// ----------------------------------------------------------------------------
// Page buffer
// ----------------------------------------------------------------------------
void OledLite::firstPage() {
  _page = 0;
  memset(_buf, 0, sizeof(_buf));
}

void uiInputService();   // UI header: samples the buttons every 10 ms

bool OledLite::nextPage() {
  // Checksum of this band (rotate + add): skip the transfer if it is unchanged
  uint16_t sum = 0;
  for (uint8_t i = 0; i < OLED_W; i++) sum = (uint16_t)((sum << 1) | (sum >> 15)) + _buf[i];
  if (_full || sum != _sum[_page] || _page == _turn) {
    _sum[_page] = sum;
    sendBand();
    uiInputService();
  }
  if (++_page >= OLED_H / 8) { _full = false; _turn = (_turn + 1) & (OLED_H / 8 - 1); return false; }
  memset(_buf, 0, sizeof(_buf));
  return true;
}

void OledLite::sendBand() {
  // Set start line / column 0 / page, then the 128 data bytes
  liteI2cBeginWrite(OLED_I2C_ADDR);
  liteI2cSend(0x00);                   // commands follow
  liteI2cSend(0x40);                   // start line 0
  liteI2cSend(0x10);                   // column 0 (high nibble)
  liteI2cSend(0x00);                   // column 0 (low nibble)
  liteI2cSend(0xB0 | _page);           // page (band) number
  liteI2cStop();
  liteI2cBeginWrite(OLED_I2C_ADDR);
  liteI2cSend(0x40);                   // data follows
  for (uint8_t i = 0; i < OLED_W; i++) liteI2cSend(_buf[i]);
  liteI2cStop();
}

// ----------------------------------------------------------------------------
// Drawing: everything is a (clipped) box in the current 8-pixel band
// ----------------------------------------------------------------------------
void OledLite::drawBox(int16_t x, int16_t y, int16_t w, int16_t h) {
  // Rows of the current page that the box covers -> bit mask
  int16_t top = (int16_t)_page * 8;
  int16_t y0 = y < top ? top : y;
  int16_t y1 = (y + h > top + 8) ? top + 8 : y + h;     // exclusive
  if (y0 >= y1) return;
  uint8_t mask = (uint8_t)((0xFF << (y0 - top)) & (0xFF >> (top + 8 - y1)));
  // Columns, clipped to the screen
  if (x < 0) { w += x; x = 0; }
  if (x + w > OLED_W) w = OLED_W - x;
  if (w <= 0) return;
  uint8_t *p = _buf + x;
  while (w--) {
    if (_color) *p |= mask; else *p &= (uint8_t)~mask;
    p++;
  }
}

void OledLite::drawFrame(int16_t x, int16_t y, int16_t w, int16_t h) {
  drawHLine(x, y, w);
  drawHLine(x, y + h - 1, w);
  drawVLine(x, y + 1, h - 2);
  drawVLine(x + w - 1, y + 1, h - 2);
}

// ----------------------------------------------------------------------------
// Fonts (U8g2 format)
// ----------------------------------------------------------------------------
void OledLite::setFont(const uint8_t *font) {
  if (font == _font) return;
  _font = font;
  _fi.bits0 = OLED_READ(font + 2);
  _fi.bits1 = OLED_READ(font + 3);
  _fi.bitsW = OLED_READ(font + 4);
  _fi.bitsH = OLED_READ(font + 5);
  _fi.bitsX = OLED_READ(font + 6);
  _fi.bitsY = OLED_READ(font + 7);
  _fi.bitsD = OLED_READ(font + 8);
  _fi.startA    = ((uint16_t)OLED_READ(font + 17) << 8) | OLED_READ(font + 18);
  _fi.startLowA = ((uint16_t)OLED_READ(font + 19) << 8) | OLED_READ(font + 20);
}

// Read cnt bits (LSB first) from the glyph bit stream
uint8_t OledLite::Decoder::get(uint8_t cnt) {
  uint8_t val = OLED_READ(ptr) >> bit;
  uint8_t end = bit + cnt;
  if (end >= 8) {
    ptr++;
    val |= OLED_READ(ptr) << (8 - bit);
    end -= 8;
  }
  bit = end;
  return val & (uint8_t)((1U << cnt) - 1);
}

// Glyph records: [encoding, record size, data...], sorted, ended by size 0.
// Lookup starts at the 'A' or 'a' run, as in U8g2.
const uint8_t *OledLite::glyph(uint8_t c) {
  const uint8_t *p = _font + 23;
  if (c >= 'a') p += _fi.startLowA;
  else if (c >= 'A') p += _fi.startA;
  for (;;) {
    uint8_t size = OLED_READ(p + 1);
    if (size == 0) return nullptr;
    if (OLED_READ(p) == c) return p + 2;
    p += size;
  }
}

int8_t OledLite::glyphMetrics(Decoder &d, const uint8_t *g, uint8_t &w, uint8_t &h, int8_t &xOff, int8_t &yOff) {
  d.ptr = g;
  d.bit = 0;
  w = d.get(_fi.bitsW);
  h = d.get(_fi.bitsH);
  xOff = d.getSigned(_fi.bitsX);
  yOff = d.getSigned(_fi.bitsY);
  return d.getSigned(_fi.bitsD);
}

// Draw the glyph bitmap whose top-left corner is x, y (d is positioned after the header).
// Run-length decoding: pairs of (background run, foreground run), each pair may repeat.
// Foreground runs are drawn as horizontal lines; background is transparent.
void OledLite::decodeGlyph(Decoder &d, int16_t x, int16_t y, uint8_t w, uint8_t h) {
  int16_t top = (int16_t)_page * 8;
  if (y >= top + 8 || y + h <= top) return;      // not in this band: skip decoding
  uint8_t lx = 0, ly = 0;
  for (;;) {
    uint8_t a = d.get(_fi.bits0);
    uint8_t b = d.get(_fi.bits1);
    do {
      for (uint8_t fg = 0; fg < 2; fg++) {
        uint8_t cnt = fg ? b : a;
        for (;;) {
          uint8_t rem = w - lx;                    // pixels to the right edge of the glyph
          uint8_t cur = cnt < rem ? cnt : rem;
          if (fg) drawHLine(x + lx, y + ly, cur);
          if (cnt < rem) { lx += cnt; break; }
          cnt -= rem;
          lx = 0;
          ly++;
        }
      }
    } while (d.get(1));
    if (ly >= h) break;
  }
}

// Drawing: each glyph at x + its x offset, bitmap top at baseline - (height + y offset);
// returns the summed advance.
// Measuring (U8g2's "balanced" string width, the U8g2 default): sum of the advances,
// but for the last glyph its real pixel width (plus its x offset) instead of its
// advance, plus the first glyph's x offset if that is positive.
int16_t OledLite::text(int16_t x, int16_t y, const char *s, bool draw) {
  int16_t x0 = x;
  int8_t dx = 0, xOff = 0, firstXOff = -64;
  uint8_t w = 0;
  while (*s) {
    const uint8_t *g = glyph((uint8_t)*s++);
    if (!g) continue;
    Decoder d;
    uint8_t h;
    int8_t yOff;
    dx = glyphMetrics(d, g, w, h, xOff, yOff);
    if (firstXOff == -64) firstXOff = xOff;
    if (draw && w) decodeGlyph(d, x + xOff, y - h - yOff, w, h);
    x += dx;
  }
  int16_t width = x - x0;
  if (!draw && w != 0) {
    width += w + xOff - dx;
    if (firstXOff > 0) width += firstXOff;
  }
  return width;
}

#endif  // OLED_LITE
