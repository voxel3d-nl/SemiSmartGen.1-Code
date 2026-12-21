#ifndef UI_SSD1306_H
#define UI_SSD1306_H

// ============================================================================
// SemiSMART OLED user interface - SSD1306 128 x 64 (landscape)
//
// Everything for this display is in this one file: button input, menus,
// screens and the U8g2 driver. Include it in exactly ONE .cpp/.ino file
// (semismart.ino does this when USE_DISPLAY_SSD1306 is true).
//
//   Main screens   IDLE / ON (follows the system state)
//                  hold SELECT 3 s        -> start / stop drying
//                  hold - 2 s             -> settings menu
//   Settings       list menu: + / - move, SELECT opens / confirms, "Back" exits
//   Value editor   + / - change, SELECT saves; 3 s without input -> back to the
//                  menu WITHOUT saving (same on the calibration confirm screen)
//   Any menu       5 s without input      -> back to the main screen
// ============================================================================

#include <Arduino.h>
#include "oled_lite.h"
#if !OLED_LITE
  #include <U8g2lib.h>    // not on the classic Nano: there OledLite draws (and U8g2 / Wire are not linked)
#endif
#include "config.h"
#include "user_config.h"
#include "control.h"
#include "dryer_settings.h"
#include "heater_control.h"
#include "i2c_lite.h"
#if !OLED_LITE
  #include "ui_refresh.h"
#endif

// ---- UI behaviour ------------------------------------------------------------
#define UI_MENU_TIMEOUT_MS        20000  // back to main screen after this long without input
#define UI_EDIT_TIMEOUT_MS        10000   // editor / confirm screen: back to the menu after this long
                                         // without input, WITHOUT saving (only SEL saves)
#define UI_SENSOR_INFO_TIMEOUT    1      // 1 = Sensor Info page also times out after 5 s
#define UI_HIDE_UNUSED_TARGET     1      // 1 = only show the target that belongs to the active mode
#define UI_SPLASH_MS              1500
#define UI_TOAST_MS               1200
#define UI_REFRESH_MS             250    // periodic redraw for live values
#define UI_FAST_REFRESH_MS        60     // redraw rate while a hold-progress bar is shown

// ============================================================================
// DISPLAY DRIVER (U8g2)
// ============================================================================
#if DISPLAY_ROTATE_180
  #define UI_ROTATION U8G2_R2
#else
  #define UI_ROTATION U8G2_R0
#endif

#if OLED_LITE
  // Classic Nano (2 KB RAM, 32 KB flash): OledLite (oled_lite.h), a small SSD1306
  // driver with the same drawing API as U8g2 and a 128-byte page buffer.
  static OledLite u8g2;
#else
  // Nano R4 / ESP32: full 1 KB frame buffer
  static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(UI_ROTATION, U8X8_PIN_NONE);
#endif

#define W 128
#define H 64

// Fonts: reduced copies of U8g2's 5x7, 6x10, helvB08 and helvB12 that only
// contain the characters this UI uses (see ui_fonts.h / tools/make_ui_fonts.py).
// Same look as the full fonts, ~6.4 KB less flash. When you add text with a new
// character to a title, toast or the splash, add it there and regenerate.
#include "ui_fonts.h"
// Readability: all normal text uses the 6x10 font (the 5x7 font was too small to read
// from a distance), the main values use the 24 px high logisoso24 digits.
#define F_TEXT    ui_font_text              // 6x10: all normal text, values, units, hints
#define F_HEAD    ui_font_head              // helvB08 bold: title bars
#define F_SPLASH  ui_font_splash            // helvB12: "SemiSMART" on the splash screen
#define F_UNIT    ui_font_splash            // helvB12 "%": big unit next to the climate values
#define F_BIG     ui_font_big               // logisoso24: digits . : - only
#define BIG_H     24                        // height of the F_BIG digits (px)

#if !OLED_LITE
// Settings refresh for the U8g2 path: U8g2's own ssd1306_128x64_noname set-up
// sequence (u8x8_d_ssd1306_128x64_noname.c) WITHOUT the leading "display off",
// ending with "display on" (it is on already). Nothing is cleared or redrawn.
static const uint8_t SSD1306_SETTINGS_SEQ[] = {
  U8X8_START_TRANSFER(),
  U8X8_CA(0xD5, 0x80),   // clock divide ratio / oscillator frequency
  U8X8_CA(0xA8, 0x3F),   // multiplex ratio 64
  U8X8_CA(0xD3, 0x00),   // display offset 0
  U8X8_C(0x40),          // start line 0
  U8X8_CA(0x8D, 0x14),   // charge pump on
  U8X8_CA(0x20, 0x00),   // horizontal addressing mode
  U8X8_C(0xA1),          // segment remap
  U8X8_C(0xC8),          // COM scan direction (UI_ROTATION is done in software)
  U8X8_CA(0xDA, 0x12),   // COM pins configuration
  U8X8_CA(0x81, 0xCF),   // contrast
  U8X8_CA(0xD9, 0xF1),   // pre-charge period
  U8X8_CA(0xDB, 0x40),   // VCOMH deselect level
  U8X8_C(0x2E),          // scroll off
  U8X8_C(0xA4),          // display RAM content
  U8X8_C(0xA6),          // normal (not inverted)
  U8X8_C(0xAF),          // display on
  U8X8_END_TRANSFER(),
  U8X8_END()
};
#endif

// Re-send the display settings without switching it off (DISPLAY_SETTINGS_REFRESH_MS).
static void displayRefreshSettings() {
#if OLED_LITE
  u8g2.refreshSettings(DISPLAY_ROTATE_180);
#else
  u8x8_cad_SendSequence(u8g2.getU8x8(), SSD1306_SETTINGS_SEQ);
#endif
}

static void displayBegin() {
#if OLED_LITE
  u8g2.begin(DISPLAY_ROTATE_180);
#else
  u8g2.setBusClock(I2C_WIRE_CLOCK_HZ);   // user_config.h I2C_CLOCK_HZ (R4: rounded, i2c_lite.h)
  u8g2.begin();
#endif
  LOG_INFO(Serial.println(F("[DISPLAY] SSD1306 128x64 UI initialized.")));
}

// ============================================================================
// BUTTON INPUT: debouncing and gestures for [+], [-] and [SELECT]
//   EV_PLUS / EV_MINUS   short press; EV_*_REPEAT while held (auto-repeat)
//   EV_SELECT            [SELECT] released before the long-press time
//   EV_SELECT_LONG       [SELECT] held UI_SELECT_LONG_MS (fires while held)
//   EV_MINUS_LONG        [-] held UI_MINUS_LONG_MS (fires while held; opens the menu)
// [+] and [-] pressed together do nothing: both are ignored until released.
// [+]/[-] wait UI_COMBO_WINDOW_MS before firing, so pressing both "at once"
// gives no stray +1/-1 first.
// Buttons are active-HIGH (10k pull-downs on the carrier board).
// ============================================================================
#define UI_DEBOUNCE_MS       25
#define UI_COMBO_WINDOW_MS   90     // max gap between [+] and [-] counted as "together"
#define UI_REPEAT_DELAY_MS   450    // hold time before auto-repeat starts
#define UI_REPEAT_RATE_MS    120    // auto-repeat interval
#define UI_REPEAT_FAST_MS    50     // interval after holding UI_REPEAT_FAST_AFTER_MS
#define UI_REPEAT_FAST_AFTER_MS 2000
#define UI_SELECT_LONG_MS    3000   // hold time to switch IDLE <-> ON
#define UI_MINUS_LONG_MS     2000   // hold time on [-] to open the settings menu

enum UiEvent : uint8_t {
  EV_NONE = 0,
  EV_PLUS,
  EV_MINUS,
  EV_PLUS_REPEAT,    // auto-repeat while held
  EV_MINUS_REPEAT,
  EV_SELECT,
  EV_SELECT_LONG,
  EV_MINUS_LONG
};

#define BTN_ACTIVE_LEVEL HIGH

// Button timing uses 16-bit milliseconds (wraps every 65 s): every interval measured
// here is a few seconds at most, and 16-bit maths is much smaller code on the Nano.
typedef uint16_t ms16_t;

namespace {

struct Debounced {
  uint8_t pin;
  bool raw;
  bool stable;
  ms16_t rawChangedAt;
  bool pressEdge;
  bool releaseEdge;
};

enum PmState : uint8_t { PM_IDLE, PM_PENDING, PM_FIRED, PM_CONSUMED };

struct PlusMinus {
  Debounced in;
  PmState state;
  ms16_t pressedAt;
  ms16_t nextRepeatAt;
  UiEvent evPress;
  UiEvent evRepeat;
};

PlusMinus s_plus  = { { BTN_UP,   false, false, 0, false, false }, PM_IDLE, 0, 0, EV_PLUS,  EV_PLUS_REPEAT };
PlusMinus s_minus = { { BTN_DOWN, false, false, 0, false, false }, PM_IDLE, 0, 0, EV_MINUS, EV_MINUS_REPEAT };
Debounced s_sel   = { BTN_ACTION, false, false, 0, false, false };

ms16_t s_selPressedAt = 0;
bool s_selLongFired = false;
bool s_minusLongFired = false;
bool s_suppress = false;
unsigned long s_lastActivity = 0;    // 32-bit: also used for the display sleep timeout (minutes)

// Tiny event queue so simultaneous gestures are never dropped.
UiEvent s_queue[4];
uint8_t s_qHead = 0, s_qCount = 0;

void push(UiEvent e) {
  if (s_qCount >= sizeof(s_queue)) return;
  s_queue[(s_qHead + s_qCount) % sizeof(s_queue)] = e;
  s_qCount++;
}

UiEvent pop() {
  if (s_qCount == 0) return EV_NONE;
  UiEvent e = s_queue[s_qHead];
  s_qHead = (s_qHead + 1) % sizeof(s_queue);
  s_qCount--;
  return e;
}

// true if the button pin reads HIGH
#if defined(__AVR__)
  // digitalRead() without its PWM check (button pins never run PWM): smaller on the Nano
  bool pinHigh(uint8_t pin) { return *portInputRegister(digitalPinToPort(pin)) & digitalPinToBitMask(pin); }
#else
  bool pinHigh(uint8_t pin) { return digitalRead(pin) == HIGH; }
#endif

void sample(Debounced &b, ms16_t now) {
  b.pressEdge = b.releaseEdge = false;
  bool r = (pinHigh(b.pin) == (BTN_ACTIVE_LEVEL == HIGH));
  if (r != b.raw) {
    b.raw = r;
    b.rawChangedAt = now;
  }
  if (b.stable != b.raw && (ms16_t)(now - b.rawChangedAt) >= UI_DEBOUNCE_MS) {
    b.stable = b.raw;
    if (b.stable) b.pressEdge = true;
    else b.releaseEdge = true;
  }
}

void handlePlusMinus(PlusMinus &p, ms16_t now) {
  if (p.in.pressEdge) {
    p.state = PM_PENDING;
    p.pressedAt = now;
  }
  if (p.in.releaseEdge) {
    // A tap shorter than the combo window still counts as a press.
    if (p.state == PM_PENDING) push(p.evPress);
    p.state = PM_IDLE;
    return;
  }
  if (!p.in.stable) return;

  ms16_t held = now - p.pressedAt;
  if (p.state == PM_PENDING && held >= UI_COMBO_WINDOW_MS) {
    p.state = PM_FIRED;
    p.nextRepeatAt = p.pressedAt + UI_REPEAT_DELAY_MS;
    push(p.evPress);
  } else if (p.state == PM_FIRED && (int16_t)(now - p.nextRepeatAt) >= 0) {
    p.nextRepeatAt = now + (held >= UI_REPEAT_FAST_AFTER_MS ? UI_REPEAT_FAST_MS : UI_REPEAT_RATE_MS);
    push(p.evRepeat);
  }
}

}  // namespace

// Sample the buttons and queue their events (popped in uiTick). Also called
// while a frame is being sent (uiInputService), so a short tap during a long
// display transfer is not missed.
static void uiInputStep(unsigned long nowMs) {
  ms16_t now = (ms16_t)nowMs;
  sample(s_plus.in, now);
  sample(s_minus.in, now);
  sample(s_sel, now);

  bool anyHeld = s_plus.in.stable || s_minus.in.stable || s_sel.stable;
  bool anyEdge = s_plus.in.pressEdge || s_plus.in.releaseEdge ||
                 s_minus.in.pressEdge || s_minus.in.releaseEdge ||
                 s_sel.pressEdge || s_sel.releaseEdge;
  if (anyHeld || anyEdge) s_lastActivity = nowMs;

  if (s_suppress) {
    // Keep internal state consistent but emit nothing until all released.
    s_plus.state = s_minus.state = PM_CONSUMED;
    s_selLongFired = true;
    s_minusLongFired = true;
    if (!anyHeld) {
      s_suppress = false;
      s_plus.state = s_minus.state = PM_IDLE;
      s_selLongFired = false;
      s_qCount = 0;
    }
    return;
  }

  // ---- [+] and [-] together: ignore both until released -------------------
  if (s_plus.in.stable && s_minus.in.stable &&
      s_plus.state != PM_CONSUMED && s_minus.state != PM_CONSUMED) {
    s_plus.state = s_minus.state = PM_CONSUMED;   // ignore both until released
  } else {
    handlePlusMinus(s_plus, now);
    handlePlusMinus(s_minus, now);
  }
  // A consumed button returns to idle once it is released.
  if (s_plus.state == PM_CONSUMED && !s_plus.in.stable) s_plus.state = PM_IDLE;
  if (s_minus.state == PM_CONSUMED && !s_minus.in.stable) s_minus.state = PM_IDLE;

  // ---- [-] held: long press (main screen: open the menu) -----------------
  if (s_minus.in.pressEdge) s_minusLongFired = false;
  if (s_minus.in.stable && s_minus.state != PM_CONSUMED && !s_minusLongFired &&
      (ms16_t)(now - s_minus.pressedAt) >= UI_MINUS_LONG_MS) {
    s_minusLongFired = true;
    push(EV_MINUS_LONG);
  }

  // ---- [SELECT]: click on release, long-press while held -----------------
  if (s_sel.pressEdge) {
    s_selPressedAt = now;
    s_selLongFired = false;
  }
  if (s_sel.stable && !s_selLongFired && (ms16_t)(now - s_selPressedAt) >= UI_SELECT_LONG_MS) {
    s_selLongFired = true;
    push(EV_SELECT_LONG);
  }
  if (s_sel.releaseEdge) {
    if (!s_selLongFired) push(EV_SELECT);
    s_selLongFired = false;
  }
}

static bool uiInputAnyHeld() {
  return s_plus.in.stable || s_minus.in.stable || s_sel.stable;
}

// How long SELECT has been held (0 if not held or already fired).
static __attribute__((noinline)) ms16_t uiInputSelectHeldMs(unsigned long now) {
  if (s_suppress || !s_sel.stable || s_selLongFired) return 0;
  return (ms16_t)now - s_selPressedAt;
}

// How long [-] has been held (0 if not held, pressed together with [+], or already fired).
static ms16_t uiInputMinusHeldMs(unsigned long now) {
  if (s_suppress || !s_minus.in.stable || s_minus.state == PM_CONSUMED || s_minusLongFired) return 0;
  return (ms16_t)now - s_minus.pressedAt;
}

static unsigned long uiInputLastActivity() {
  return s_lastActivity;
}

static void uiInputSuppressUntilRelease() {
  s_suppress = true;
  s_qCount = 0;
}

// ============================================================================
// SHARED UI STATE AND SETTINGS HELPERS
// ============================================================================
// Called from many places: keep one copy (the compiler would otherwise paste the
// body into every caller, which is bigger on the Nano).
#define UI_NOINLINE __attribute__((noinline))

#define DEG '\xb0'                        // degree sign inside UI strings
static const char DEG_C[] = "\xb0" "C";
static const char DEG_SIGN[] = "\xb0";         // just the degree sign: two big values side by side leave no room for "C"

// Longest fixed text drawn in one piece (flash strings are copied into a
// stack buffer of this size before U8g2 draws them).
#define UI_TXT 32

// Core-independent min/max (min/max are macros on some Arduino cores).
static inline int imin(int a, int b) { return a < b ? a : b; }
static inline int imax(int a, int b) { return a > b ? a : b; }

// Every setting / action the menus can reach.
enum MenuItem : uint8_t {
  MI_MODE = 0,
  MI_TARGET_HUM,
  MI_TARGET_TEMP,
  MI_MAX_TEMP,
  MI_TIMER,
  MI_CAL_HEATER,
  MI_CAL_BOX,
  MI_CAL_AIR_LIMIT,
  MI_SENSORS,
  MI_BACK,
  MI_COUNT
};

static ms16_t s_splashStart = 0;         // 16-bit: these timers only measure up to a few seconds
static bool s_splashDone = false;
static MenuItem s_editItem = MI_TARGET_HUM;
static int s_editValue = 0;
static uint8_t s_calMode = TUNE_OUTLET; // confirm screen: TUNE_OUTLET, TUNE_BOX, TUNE_AIR_LIMIT

static const __FlashStringHelper* s_toastText = nullptr;   // toast texts are always F("...")
static ms16_t s_toastUntil = 0;

static bool s_blanked = false;
static bool s_dirty = true;
static ms16_t s_lastDraw = 0;
static ms16_t s_lastPoll = 0;

// Button sampling every 10 ms: from uiTick, and between the rows / bands of a
// frame that is being sent to the display (ui_refresh.h, OledLite). At 100 kHz
// a full frame takes ~100 ms; a tap that started and ended inside it was lost.
void uiInputService() {
  unsigned long now = millis();
  if ((ms16_t)((ms16_t)now - s_lastPoll) >= 10) {
    s_lastPoll = (ms16_t)now;
    uiInputStep(now);
  }
}
static unsigned long s_bootTestStart = 0;
static bool s_wasFault = false;

static bool faultActive() {
  return safetyTriggered || (sensorErrorFlags != SENSOR_OK);
}

static bool systemOn() {
  return currentSystemState == SYSTEM_ON;
}

static UI_NOINLINE void toast(const __FlashStringHelper* text, unsigned long now) {
  s_toastText = text;
  s_toastUntil = (ms16_t)now + UI_TOAST_MS;
  s_dirty = true;
}

// ============================================================================
// Small text builders
// snprintf() costs ~1.5 KB of flash on the Nano and its %f prints "?" there,
// so values are assembled with these helpers instead. Each one appends to the
// buffer at p, keeps it 0-terminated and returns the new end, so calls chain:
//   p = putUInt(buf, minutes / 60); p = putChar(p, ':'); p = putUInt(p, minutes % 60, 2);
// ============================================================================
static UI_NOINLINE char* putChar(char* p, char c) {
  *p++ = c;
  *p = '\0';
  return p;
}

static char* putStr(char* p, const char* s) {
  while (*s) *p++ = *s++;
  *p = '\0';
  return p;
}

static char* putStr(char* p, const __FlashStringHelper* s) {
  // strcpy, not strncpy: strncpy pads the whole length with zeros (buffer overrun)
#if defined(__AVR__)
  strcpy_P(p, reinterpret_cast<const char*>(s));
#else
  strcpy(p, reinterpret_cast<const char*>(s));
#endif
  return p + strlen(p);
}

// Unsigned number, at least minDigits long, padded on the left with `pad`
// ('0' for "05", ' ' for a right-aligned "  5"). 16-bit: every number on this
// screen is below 65536, and 16-bit division is much smaller code on the Nano.
static char* putUInt(char* p, uint16_t v, uint8_t minDigits = 1, char pad = '0') {
  char tmp[6];
  uint8_t n = 0;
  do { tmp[n++] = (char)('0' + v % 10); v /= 10; } while (v);
  while (n < minDigits) tmp[n++] = pad;
  while (n) *p++ = tmp[--n];
  *p = '\0';
  return p;
}

static char* putInt(char* p, int v) {
  if (v < 0) { *p++ = '-'; v = -v; }
  return putUInt(p, (uint16_t)v);
}

// "a:bb", e.g. hours:minutes or minutes:seconds
static UI_NOINLINE char* putTime(char* p, uint16_t a, uint8_t b) {
  p = putUInt(p, a);
  p = putChar(p, ':');
  return putUInt(p, b, 2);
}

// Fixed point with one decimal, rounded: 23.46 -> "23.5"
static char* putFixed1(char* p, float v) {
  int t = (int)lroundf(v * 10.0f);                 // tenths (|v| < 3000 here)
  if (t < 0) { *p++ = '-'; t = -t; }
  p = putUInt(p, (uint16_t)t / 10);
  p = putChar(p, '.');
  return putUInt(p, (uint16_t)t % 10);
}

// Temperature with one decimal, or "--.-" when there is no valid reading
static UI_NOINLINE char* putTemp(char* p, float v, bool ok) {
  return ok ? putFixed1(p, v) : putStr(p, F("--.-"));
}

// Only the target that belongs to the active mode is shown (UI_HIDE_UNUSED_TARGET).
static bool itemVisible(MenuItem it) {
#if UI_HIDE_UNUSED_TARGET
  if (it == MI_TARGET_HUM  && currentDryMode != DRY_MODE_TARGET_HUM)  return false;
  if (it == MI_TARGET_TEMP && currentDryMode != DRY_MODE_TARGET_TEMP) return false;
#else
  (void)it;
#endif
  return true;
}

static __attribute__((noinline)) const __FlashStringHelper* itemLabel(MenuItem it) {
  switch (it) {
    case MI_MODE:        return F("Mode");
    case MI_TARGET_HUM:  return F("Target hum.");
    case MI_TARGET_TEMP: return F("Target temp.");
    case MI_MAX_TEMP:    return F("Max air temp");
    case MI_TIMER:       return F("Timer");
    case MI_CAL_HEATER:    return F("Autocal. heater");
    case MI_CAL_BOX:       return F("Autocal. box");
    case MI_CAL_AIR_LIMIT: return F("Air limit");   // short: its value ("none-50C") must fit beside it
    case MI_SENSORS:     return F("Info");
    case MI_BACK:        return F("Back");
    default:             return F("");
  }
}

static __attribute__((noinline)) const __FlashStringHelper* modeName() {
  return currentDryMode == DRY_MODE_TARGET_HUM ? F("Hum-mode") : F("Temp-mode");
}

// "Indefinite" or "h:mm h"
static void formatTimer(char* buf, uint16_t minutes) {
  if (minutes == SET_TIMER_INDEFINITE) { putStr(buf, F("Indefinite")); return; }
  putStr(putTime(buf, minutes / 60, minutes % 60), F(" h"));
}

static int currentItemValue(MenuItem it) {
  switch (it) {
    case MI_TARGET_HUM:  return (int)targetHumidity;   // settings are whole numbers
    case MI_TARGET_TEMP: return (int)targetTemp;
    case MI_MAX_TEMP:    return (int)maxAirTemp;
    case MI_TIMER:       return (int)settingsTimerMinutes();
    default:             return 0;
  }
}

// Value text for a menu row (buf: at least 16 chars).
static void itemValueText(MenuItem it, char* buf) {
  int value = currentItemValue(it);
  char* p;
  buf[0] = '\0';
  switch (it) {
    case MI_MODE:        putStr(buf, modeName()); break;
    case MI_TARGET_HUM:  p = putInt(buf, value); putStr(p, F(" %")); break;
    case MI_TARGET_TEMP:
    case MI_MAX_TEMP:    p = putInt(buf, value); p = putChar(p, ' '); putStr(p, DEG_C); break;
    case MI_TIMER:       formatTimer(buf, (uint16_t)value); break;
    case MI_SENSORS:     putChar(buf, '>'); break;
    case MI_CAL_HEATER:    putStr(buf, heaterOutletCalibrated() ? F("done") : F("no")); break;
    case MI_CAL_BOX:       putStr(buf, heaterBoxCalibrated() ? F("done") : F("no")); break;
    case MI_CAL_AIR_LIMIT: if (heaterAirLimitCalibrated()) { p = putUInt(buf, heaterAirLimitC()); p = putChar(p, ' '); putStr(p, DEG_C); } else putStr(buf, F("none-50C")); break;
    default:             break;
  }
}

static void editRange(MenuItem it, int &lo, int &hi, int &step) {
  switch (it) {
    case MI_TARGET_HUM:  lo = SET_HUM_MIN;  hi = SET_HUM_MAX;              step = SET_HUM_STEP;  break;
    case MI_TARGET_TEMP: lo = SET_TEMP_MIN; hi = settingsBoxTempLimit();   step = SET_TEMP_STEP; break;
    case MI_MAX_TEMP:    lo = settingsAirTempMin(); hi = settingsAirTempMax(); step = SET_AIR_STEP; break;
    case MI_TIMER:
      step = SET_TIMER_STEP_MIN;
      if (currentDryMode == DRY_MODE_TARGET_HUM) { lo = SET_TIMER_INDEFINITE; hi = SET_TIMER_HUM_MAX_MIN; }
      else                                      { lo = SET_TIMER_STEP_MIN;   hi = SET_TIMER_TEMP_MAX_MIN; }
      break;
    default: lo = 0; hi = 0; step = 1; break;
  }
}

static void toggleDryMode() {
  currentDryMode = (currentDryMode == DRY_MODE_TARGET_HUM) ? DRY_MODE_TARGET_TEMP : DRY_MODE_TARGET_HUM;
  settingsClampAll();
  settingsSave();
}

static void editBegin(MenuItem it) {
  s_editItem = it;
  s_editValue = currentItemValue(it);
}

// +/- in an editor. up = true for [+].
static void editStep(bool up) {
  int lo, hi, step;
  editRange(s_editItem, lo, hi, step);
  if (up) {
    if (s_editItem == MI_TIMER && s_editValue == SET_TIMER_INDEFINITE) s_editValue = SET_TIMER_STEP_MIN;
    else s_editValue = imin(hi, s_editValue + step);
  } else {
    if (s_editItem == MI_TIMER && s_editValue <= SET_TIMER_STEP_MIN) s_editValue = lo;   // 0:30 -> indefinite (hum mode)
    else s_editValue = imax(lo, s_editValue - step);
  }
}

// SELECT in an editor: apply and save.
static void editCommit(unsigned long now) {
  if (s_editItem == MI_TIMER) {
    settingsSetTimerMinutes((uint16_t)s_editValue);
    if (systemOn()) restartDryTimer();     // new timer counts from now
  } else {
    // the edited setting: target humidity, target temperature or max. air temperature
    float* setting = (s_editItem == MI_TARGET_HUM)  ? &targetHumidity :
                     (s_editItem == MI_TARGET_TEMP) ? &targetTemp : &maxAirTemp;
    *setting = (float)s_editValue;
  }
  settingsSave();
  toast(F("Saved"), now);
}

// Hold [-] 2 s on the main screen: open the settings menu. The press is swallowed
// until release, so the held [-] does not also scroll the menu.
#define MENU_HOLD_SHOW_MS 300   // show the progress bar after this much holding (short taps don't flash it)

// Hold SELECT 3 s on the main screen: start / stop (also stops a calibration run).
static void mainLongPress(unsigned long now) {
  if (systemOn()) {
    stopDrying();
  } else if (isBootTestActive()) {
    toast(F("Self-test"), now);
  } else if (!startDrying()) {
    toast(F("Fault!"), now);
  }
  s_dirty = true;
}


static UI_NOINLINE uint8_t pct(uint8_t duty) {
  return (uint8_t)(((uint16_t)duty * 100U + 127U) / 255U);
}

static const __FlashStringHelper* faultText() {
  // '\n' = line break (21 characters fit on a line of the 6x10 font)
  if (sensorErrorFlags & ERR_SHT4X_COMM)      return F("SHT40 sensor not\nresponding");
  if (sensorErrorFlags & ERR_SHT4X_RANGE)     return F("SHT40 reading out\nof range");
  if (sensorErrorFlags & ERR_NTC_DISCONNECT)  return F("NTC open circuit");
  if (sensorErrorFlags & ERR_NTC_SHORT)       return F("NTC shorted");
  if (sensorErrorFlags & ERR_TEMP_RATE_LIMIT) return F("Sudden temperature\njump");
  if (sensorErrorFlags & ERR_THERMAL_RUNAWAY) return F("Heater not heating up");
  return F("Over temperature");
}

// ============================================================================
// SCREENS AND MENU STATE (SSD1306: list menu)
// ============================================================================
enum Screen : uint8_t { SCR_SPLASH, SCR_MAIN, SCR_MENU, SCR_EDIT, SCR_SENSORS, SCR_CONFIRM_CAL };

static Screen s_screen = SCR_SPLASH;
static uint8_t s_menuCursor = 0;     // index into the visible item list
static uint8_t s_menuScroll = 0;     // first visible row

// Visible items in display order; returns count.
static uint8_t visibleItems(MenuItem* out) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < MI_COUNT; i++) {
    if (itemVisible((MenuItem)i)) out[n++] = (MenuItem)i;
  }
  return n;
}

// ============================================================================
// Layout constants (landscape 128 x 64)
// ============================================================================
#define HEADER_H    11
#define MENU_TOP    12
#define MENU_ROW_H  13                              // 6x10 text with some air around it
#define MENU_ROWS   ((H - MENU_TOP) / MENU_ROW_H)   // 4 rows
#define BOTTOM_Y    61                              // baseline of the bottom text line
#define BOTTOM_TOP  51                              // divider above the bottom line

// ============================================================================
// Drawing primitives
// ============================================================================

// Thin wrappers so flash (F("...")) and RAM strings can be drawn the same way.
static int  textWidth(const char* s)               { return u8g2.getStrWidth(s); }
static void drawText(int x, int y, const char* s)  { u8g2.drawStr(x, y, s); }
static void drawText(int x, int y, const __FlashStringHelper* s) {
  char b[UI_TXT];
  drawText(x, y, copyFlashStr(b, s, sizeof(b)));
}

static void drawCentered(const char* s, int y) {
  drawText((W - textWidth(s)) / 2, y, s);
}
static void drawCentered(const __FlashStringHelper* s, int y) {
  char b[UI_TXT];
  drawCentered(copyFlashStr(b, s, sizeof(b)), y);
}

static void drawCenteredIn(const char* s, int x0, int w, int y) {
  drawText(x0 + (w - textWidth(s)) / 2, y, s);
}
static void drawCenteredIn(const __FlashStringHelper* s, int x0, int w, int y) {
  char b[UI_TXT];
  drawCenteredIn(copyFlashStr(b, s, sizeof(b)), x0, w, y);
}

static void drawRight(const char* s, int xRight, int y) {
  drawText(xRight - textWidth(s), y, s);
}
static void drawRight(const __FlashStringHelper* s, int xRight, int y) {
  char b[UI_TXT];
  drawRight(copyFlashStr(b, s, sizeof(b)), xRight, y);
}

// Filled box with rounded corners, pixel-identical to U8g2 drawRBox for the two
// radii used here (r = 2: corner pixel cut off; r = 3: 2 + 1 pixels cut off).
// Drawn with lines so the U8g2 circle code is not needed (~1 KB of flash).
static void drawRoundBox(int x, int y, int w, int h, uint8_t r) {
  uint8_t cut = r - 1;                         // rows with a rounded corner, top and bottom
  u8g2.drawBox(x, y + cut, w, h - 2 * cut);
  for (uint8_t i = 0; i < cut; i++) {
    uint8_t in = cut - i;                      // inset of this row
    u8g2.drawHLine(x + in, y + i, w - 2 * in);
    u8g2.drawHLine(x + in, y + h - 1 - i, w - 2 * in);
  }
}

// Inverted title bar: title on the left, optional small text on the right.
static void drawHeader(const __FlashStringHelper* title, const char* right = nullptr) {
  u8g2.setDrawColor(1);
  u8g2.drawBox(0, 0, W, HEADER_H);
  u8g2.setDrawColor(0);
  u8g2.setFont(F_HEAD);
  drawText(3, 9, title);
  if (right) {
    u8g2.setFont(F_TEXT);
    drawRight(right, W - 3, 9);
  }
  u8g2.setDrawColor(1);
}
static void drawHeader(const __FlashStringHelper* title, const __FlashStringHelper* right) {
  char b[UI_TXT];
  drawHeader(title, copyFlashStr(b, right, sizeof(b)));
}

static void drawBar(int x, int y, int w, int h, uint8_t percent) {
  u8g2.drawFrame(x, y, w, h);
  int fill = ((w - 2) * (int)imin(percent, 100)) / 100;
  if (fill > 0) u8g2.drawBox(x + 1, y + 1, fill, h - 2);
}

// Big number with its unit top-right of it, centred as a group in [x0, x0+w).
// y = baseline of the number. Leaves F_TEXT selected.
static void drawBigValue(const char* num, const char* unit, int x0, int w, int y) {
  u8g2.setFont(F_BIG);
  int wn = u8g2.getStrWidth(num);
  u8g2.setFont(F_TEXT);
  int wu = textWidth(unit);
  int x = x0 + (w - (wn + 2 + wu)) / 2;
  u8g2.setFont(F_BIG);
  u8g2.drawStr(x, y, num);
  u8g2.setFont(F_TEXT);
  drawText(x + wn + 2, y - BIG_H + 7, unit);     // unit top aligned with the digits
}

// "8" lying down (11 x 5 px), for the indefinite timer: two rings of radius 2,
// pixel-identical to two U8g2 drawCircle(r = 2). Column patterns, top row = bit 0:
// ring edge 01110, ring top/bottom 10001 (3 columns), ring edge 01110, gap.
static void drawInfinity(int cx, int cy, uint8_t color) {
  u8g2.setDrawColor(color);
  for (int8_t i = -5; i <= 5; i++) {
    uint8_t a = (i < 0) ? -i : i;                        // distance from the centre column
    uint8_t bits = (a == 0) ? 0 : (a == 1 || a == 5) ? 0x0E : 0x11;
    for (uint8_t r = 0; r < 5; r++) {
      if (bits & (1 << r)) u8g2.drawPixel(cx + i, cy - 2 + r);
    }
  }
  u8g2.setDrawColor(1);
}

// Filled arrows drawn line by line, pixel-identical to the U8g2 triangles they
// replace (U8g2 drawTriangle costs ~1 KB of flash).
// Up: rows 2/4/6/8 px wide below the tip row y. Down: rows 10/8/6/4/2 px wide from y.
static void drawUpArrow(int cx, int y) {
  for (uint8_t i = 1; i <= 4; i++) u8g2.drawHLine(cx - i, y + i, 2 * i);
}
static void drawDownArrow(int cx, int y) {
  for (uint8_t i = 0; i <= 4; i++) u8g2.drawHLine(cx - 5 + i, y + i, 10 - 2 * i);
}
// Small right-pointing pointer for the selected menu row: rows 2/3/4/3/2 px wide.
static void drawPointer(int x, int y) {
  for (uint8_t i = 0; i <= 4; i++) u8g2.drawHLine(x, y + 1 + i, 2 + (i < 2 ? i : 4 - i));
}

// Multi-line text: lines separated by '\n', baselines lineH apart starting at y.
// x < 0: each line centred on the screen, else left-aligned at x.
// Returns the baseline after the last line.
static int drawLines(const __FlashStringHelper* text, int x, int y, int lineH) {
  char buf[64];
  copyFlashStr(buf, text, sizeof(buf));
  char* line = buf;
  for (;;) {
    char* nl = strchr(line, '\n');
    if (nl) *nl = '\0';
    if (x < 0) drawCentered(line, y); else drawText(x, y, line);
    y += lineH;
    if (!nl) return y;
    line = nl + 1;
  }
}

// Hold-to-start/stop progress (replaces the bottom area from yTop down).
static void drawHoldProgress(const __FlashStringHelper* label, ms16_t heldMs, int yTop, ms16_t fullMs = UI_SELECT_LONG_MS) {
  u8g2.setDrawColor(0);
  u8g2.drawBox(0, yTop, W, H - yTop);
  u8g2.setDrawColor(1);
  u8g2.drawHLine(0, yTop, W);
  u8g2.setFont(F_TEXT);
  drawText(2, H - 2, label);
  uint8_t p = (uint8_t)imin(100, (int)((uint32_t)heldMs * 100UL / fullMs));
  drawBar(36, H - 9, W - 38, 7, p);
}

// Shared bottom area of IDLE / ON / CALIBRATING: shows the "hold [-]" (menu) or
// "hold SELECT" progress bar while a button is held. Returns true if it drew one.
static bool drawHoldBars(unsigned long now, const __FlashStringHelper* selLabel, int yTop) {
  ms16_t menuHeld = uiInputMinusHeldMs(now);
  if (menuHeld > MENU_HOLD_SHOW_MS) { drawHoldProgress(F("MENU"), menuHeld, yTop, UI_MINUS_LONG_MS); return true; }
  ms16_t held = uiInputSelectHeldMs(now);
  if (held > 150) { drawHoldProgress(selLabel, held, yTop); return true; }
  return false;
}

// ============================================================================
// Screens
// Layout for readability: few items per screen, 6x10 text, 24 px main values.
// ============================================================================
static void drawSplash() {
  u8g2.drawFrame(0, 0, W, H);
  u8g2.setFont(F_TEXT);
  drawCentered(F("VOXEL3D"), 14);
  u8g2.setFont(F_SPLASH);
  drawCentered(F("SemiSMART"), 34);
  u8g2.drawHLine(20, 39, W - 40);
  u8g2.setFont(F_TEXT);
  drawCentered(F("Filament dryer"), 50);
  drawCentered(F("v" FIRMWARE_VERSION " " FIRMWARE_BUILD), 60);
}

// Bottom line with a divider above it (hints, status)
static void drawBottomLine(const __FlashStringHelper* text) {
  u8g2.drawHLine(0, BOTTOM_TOP, W);
  u8g2.setFont(F_TEXT);
  drawCentered(text, BOTTOM_Y);
}

static void drawSelfTest() {
  drawHeader(F("SELF-TEST"));
  u8g2.setFont(F_TEXT);
  drawCentered(F("Fan + heater check"), 22);
  char buf[8];
  putUInt(buf, getBootTestRemainingSeconds(s_bootTestStart));
  drawBigValue(buf, "s", 0, W, 48);
  drawBottomLine(F("Please wait"));
}

static void drawFault() {
  drawHeader(F("FAULT"), getThermalSecurityStateString());
  u8g2.setFont(F_TEXT);
  int y = drawLines(faultText(), -1, 23, 10);      // 1 or 2 lines
  drawCentered(F("Heater off, fan 100%"), y + 1);
  drawBottomLine(F("Auto-reset when safe"));
}

// The two main values side by side (box temperature | humidity), big, with a
// divider; y = baseline of the numbers.
// Big number with a big unit, centred as a group in [x0, x0+w); y = baseline.
// deg = true: a degree ring (7 x 7 px, 2 px thick, drawn with boxes),
// else a "%" in the 12 px bold font. Easier to read from a distance than 6x10.
static void drawClimateValue(const char* num, bool deg, int x0, int w, int y) {
  u8g2.setFont(F_BIG);
  int wn = u8g2.getStrWidth(num);
  u8g2.setFont(F_UNIT);
  int wu = deg ? 7 : u8g2.getStrWidth("%");
  int x = x0 + (w - (wn + 2 + wu)) / 2;
  u8g2.setFont(F_BIG);
  u8g2.drawStr(x, y, num);
  x += wn + 2;
  int top = y - BIG_H;                             // unit top aligned with the digits
  if (deg) {
    u8g2.drawFrame(x + 1, top, 5, 7);              // three frames = a round-ish ring
    u8g2.drawFrame(x, top + 1, 7, 5);
    u8g2.drawFrame(x + 1, top + 1, 5, 5);
  } else {
    u8g2.setFont(F_UNIT);
    u8g2.drawStr(x, top + 12, "%");
  }
}

static void drawClimate(int y) {
  char buf[8];
  bool ok = climate.shtOk;
  u8g2.drawVLine(W / 2, y - BIG_H, BIG_H + 2);
  putTemp(buf, climate.boxTemp, ok);
  drawClimateValue(buf, true, 0, W / 2 - 3, y);                // 3 px clear of the divider
  if (ok) putInt(buf, lroundf(climate.boxHum)); else putStr(buf, F("--"));
  drawClimateValue(buf, false, W / 2 + 3, W / 2 - 3, y);
}

static void drawIdle(unsigned long now) {
  drawHeader(F("IDLE"));
  drawClimate(41);
  if (drawHoldBars(now, F("START"), BOTTOM_TOP)) return;
  // Bottom line: the result of the last run ("Cycle done", "Heater cal. done", ...)
  // if there is one, else the button hint. (Too long for the title bar in 6x10.)
  const char* note = tuneResultText();
  if (note[0]) {
    u8g2.drawHLine(0, BOTTOM_TOP, W);
    u8g2.setFont(F_TEXT);
    drawCentered(note, BOTTOM_Y);
  } else {
    drawBottomLine(dryCycleFinished ? F("Cycle done") : F("SEL=start  -=menu"));
  }
}

static void drawOn(unsigned long now) {
  // Header: ON + remaining time (h:mm:ss, or infinity when indefinite)
  char buf[22];
  long rem = getDryRemainingSeconds();
  if (rem >= 0) putUInt(putChar(putTime(buf, rem / 3600L, (rem / 60L) % 60L), ':'), (uint16_t)(rem % 60L), 2);
  drawHeader(F("ON"), rem >= 0 ? buf : nullptr);
  if (rem < 0) drawInfinity(W - 10, 5, 0);

  drawClimate(37);

  // What it is drying to, and the air limit: "Target 50°C, air 60°C" or "Dry to 20%, air 60°C"
  char* p;
  if (currentDryMode == DRY_MODE_TARGET_TEMP) {
    p = putStr(buf, F("Target "));
    p = putInt(p, (int)targetTemp);
    p = putStr(p, DEG_C);
  } else {
    p = putStr(buf, F("Dry to "));
    p = putInt(p, (int)targetHumidity);
    p = putChar(p, '%');
  }
  p = putStr(p, F(", air "));
  p = putInt(p, (int)maxAirTemp);
  putStr(p, DEG_C);
  u8g2.setFont(F_TEXT);
  drawCentered(buf, 48);

  if (drawHoldBars(now, F("STOP"), BOTTOM_TOP)) return;

  // "Heat 47%  Fan 71%" ("LIM" instead of "Heat" while the outlet air limit holds the heater back)
  bool lim = heaterOutletLimiting() || heaterOutletCutActive();
  p = putStr(buf, lim ? F("LIM ") : F("Heat "));
  p = putChar(putUInt(p, pct(heaterPwmOut)), '%');
  p = putStr(p, F("  Fan "));
  putChar(putUInt(p, pct(fanPwmOut)), '%');
  u8g2.drawHLine(0, BOTTOM_TOP, W);
  drawCentered(buf, BOTTOM_Y);
}

static void drawMenu() {
  drawHeader(F("SETTINGS"));
  MenuItem items[MI_COUNT];
  uint8_t n = visibleItems(items);
  char val[16];
  const bool scroll = n > MENU_ROWS;
  const int xr = scroll ? W - 5 : W - 3;

  u8g2.setFont(F_TEXT);
  for (uint8_t r = 0; r < MENU_ROWS && (s_menuScroll + r) < n; r++) {
    uint8_t idx = s_menuScroll + r;
    MenuItem it = items[idx];
    int y = MENU_TOP + r * MENU_ROW_H;
    if (idx == s_menuCursor) {
      // Selected row: inverted bar with a pointer
      drawRoundBox(0, y, scroll ? W - 3 : W, MENU_ROW_H, 2);
      u8g2.setDrawColor(0);
      drawPointer(2, y + 3);
    }
    drawText(9, y + 10, itemLabel(it));
    itemValueText(it, val);
    drawRight(val, xr, y + 10);
    u8g2.setDrawColor(1);
  }

  if (scroll) {
    int trackH = H - MENU_TOP;
    int thumbH = imax(6, trackH * MENU_ROWS / n);
    int thumbY = MENU_TOP + (trackH - thumbH) * s_menuScroll / (n - MENU_ROWS);
    u8g2.drawVLine(W - 1, MENU_TOP, trackH);
    u8g2.drawBox(W - 2, thumbY, 2, thumbH);
  }
}

static void drawEdit() {
  drawHeader(itemLabel(s_editItem));
  int lo, hi, step;
  editRange(s_editItem, lo, hi, step);
  char buf[16];

  // Value in the middle. On the right: up / down arrows (matching the stacked [+] / [-]
  // buttons; an arrow disappears at the end of the range) with the range between them.
  const int cx = 112, valY = 41;
  if (s_editValue < hi) drawUpArrow(cx, 13);
  if (s_editValue > lo) drawDownArrow(cx, 40);

  const char* unit = (s_editItem == MI_TARGET_HUM) ? "%" : DEG_C;
  if (s_editItem != MI_TIMER) {
    putInt(buf, s_editValue);
  } else if (s_editValue != SET_TIMER_INDEFINITE) {
    putTime(buf, s_editValue / 60, s_editValue % 60);           // "h:mm"
    unit = "h";
  } else {
    unit = nullptr;                                             // indefinite timer: text only
    u8g2.setFont(F_TEXT);
    drawCenteredIn(F("Indefinite"), 0, 96, valY - 8);
  }
  if (unit) drawBigValue(buf, unit, 0, 96, valY);

  // Range on the right
  u8g2.setFont(F_TEXT);
  if (s_editItem == MI_TIMER) {
    drawCenteredIn(currentDryMode == DRY_MODE_TARGET_TEMP ? F("8h") : F("24h"), 96, W - 96, 34);
  } else {
    char* p = putInt(buf, lo);                                  // "lo-hi"
    p = putChar(p, '-');
    putInt(p, hi);
    drawCenteredIn(buf, 96, W - 96, 34);
  }

  drawBottomLine(F("SEL=save  3s=cancel"));
}

static void drawSensors() {
  drawHeader(F("INFO"), F("SEL=back"));
  bool shtOk = climate.shtOk;
  char buf[16];

  u8g2.setFont(F_TEXT);
  drawLines(F("NTC air\nBox temp\nBox hum\nFan\nHeater"), 2, 21, 10);
  for (uint8_t i = 0; i < 5; i++) {
    char* p = buf;
    bool err = false;
    switch (i) {
      case 0: err = sensorErrorFlags & (ERR_NTC_DISCONNECT | ERR_NTC_SHORT);
              p = putFixed1(p, climate.ntc); putStr(p, DEG_C);
              break;
      case 1: err = !shtOk;
              p = putFixed1(p, climate.boxTemp); putStr(p, DEG_C);
              break;
      case 2: err = !shtOk;
              p = putFixed1(p, climate.boxHum); putChar(p, '%');
              break;
      default: {                                                 // "35% (89)": Fan / Heater PWM
              uint8_t duty = (i == 3) ? fanPwmOut : heaterPwmOut;
              p = putUInt(p, pct(duty)); p = putStr(p, F("% (")); p = putUInt(p, duty); putChar(p, ')');
              break;
      }
    }
    if (err) putStr(buf, F("ERR"));
    drawRight(buf, W - 2, 21 + i * 10);
  }
}

static void drawConfirmCal() {
  drawHeader(s_calMode == TUNE_BOX ? F("AUTOCAL. BOX") : (s_calMode == TUNE_AIR_LIMIT ? F("AUTOCAL. AIR") : F("AUTOCAL. HEATER")));
  u8g2.setFont(F_TEXT);
  if (s_calMode == TUNE_BOX && !heaterOutletCalibrated()) drawCentered(F("Run heater cal first!"), 22);
  else if (s_calMode == TUNE_AIR_LIMIT) drawCentered(F("Finds max air limit"), 22);
  else drawCentered(s_calMode == TUNE_BOX ? F("Tunes the box loop") : F("Tunes the heater loop"), 22);
  drawCentered(F("Empty, closed box."), 33);
  drawCentered(s_calMode == TUNE_BOX ? F("Takes ~30-120 min.") : (s_calMode == TUNE_AIR_LIMIT ? F("Takes ~60-120 min.") : F("Takes ~5-20 min.")), 44);
  drawBottomLine(F("SEL=start 3s=cancel"));
}

static void drawCalibrating(unsigned long now) {
  TuneState ts = tuneState();
  drawHeader(F("CALIBRATING"), ts == TUNE_OUTLET ? F("heater") : (ts == TUNE_AIR_LIMIT ? F("air") : F("box")));
  char buf[24];

  // Outlet air | box temperature, big, with their names below
  float ntc = climate.ntc;
  u8g2.drawVLine(W / 2, 14, 36);
  putTemp(buf, ntc, ntc > -100);
  drawBigValue(buf, DEG_SIGN, 0, W / 2, 39);
  putTemp(buf, climate.boxTemp, climate.shtOk);
  drawBigValue(buf, DEG_SIGN, W / 2, W / 2, 39);
  drawCenteredIn(F("Air out"), 0, W / 2, 49);
  drawCenteredIn(F("Box"), W / 2, W / 2, 49);

  if (drawHoldBars(now, F("STOP"), BOTTOM_TOP)) return;
  // "66° 1/3 12:34": relay set point, measured cycles, time in this run
  char* p = buf;
  float sp = tuneRelaySetpoint();
  if (ts == TUNE_AIR_LIMIT && sp <= 0.0f) {
    p = putStr(p, F("Cut "));
    p = putUInt(p, tuneCycle());
    p = putChar(p, '/');
    p = putUInt(p, tuneCyclesNeeded());
  } else {
    p = putInt(p, lroundf(sp));
    p = putChar(p, DEG);
    p = putChar(p, ' ');
    if (ts == TUNE_AIR_LIMIT) {
      p = putStr(p, F("Hold"));
    } else {
      p = putUInt(p, tuneCycle());
      p = putChar(p, '/');
      p = putUInt(p, tuneCyclesNeeded());
    }
  }
  p = putChar(p, ' ');
  unsigned long s = tunePhaseElapsedS();
  putTime(p, s / 60UL, s % 60UL);
  u8g2.drawHLine(0, BOTTOM_TOP, W);
  u8g2.setFont(F_TEXT);
  drawCentered(buf, BOTTOM_Y);
}

static void drawToast() {
  char text[UI_TXT];
  copyFlashStr(text, s_toastText, sizeof(text));
  u8g2.setFont(F_TEXT);
  int w = textWidth(text) + 12;
  if (w > W) w = W;
  int x = (W - w) / 2, y = 24;
  u8g2.setDrawColor(0);
  u8g2.drawBox(x - 2, y - 2, w + 4, 18);
  u8g2.setDrawColor(1);
  drawRoundBox(x, y, w, 14, 3);
  u8g2.setDrawColor(0);
  drawCentered(text, y + 11);
  u8g2.setDrawColor(1);
}

static void drawFrame(unsigned long now) {
  u8g2.setFontMode(1);
  u8g2.setDrawColor(1);
  switch (s_screen) {
    case SCR_SPLASH:  drawSplash(); break;
    case SCR_MENU:    drawMenu(); break;
    case SCR_EDIT:    drawEdit(); break;
    case SCR_SENSORS: drawSensors(); break;
    case SCR_CONFIRM_CAL: drawConfirmCal(); break;
    case SCR_MAIN:
    default:
      if (faultActive())          drawFault();
      else if (isBootTestActive()) drawSelfTest();
      else if (tuneActive())       drawCalibrating(now);
      else if (systemOn())         drawOn(now);
      else                         drawIdle(now);
      break;
  }
  if (s_toastText && (int16_t)(s_toastUntil - (ms16_t)now) > 0) drawToast();
}

// ============================================================================
// NAVIGATION (SSD1306)
// ============================================================================
static void goMain() {
  s_screen = SCR_MAIN;
  s_dirty = true;
}

// Switch to another screen and redraw.
static void goScreen(Screen scr) {
  s_screen = scr;
  s_dirty = true;
}

static bool screenTimesOut() {
  return s_screen == SCR_MENU || s_screen == SCR_EDIT || s_screen == SCR_CONFIRM_CAL ||
         (UI_SENSOR_INFO_TIMEOUT && s_screen == SCR_SENSORS);
}

static void openMenu() {
  s_screen = SCR_MENU;
  s_menuCursor = 0;
  s_menuScroll = 0;
  s_dirty = true;
}

static void menuKeepCursorVisible(uint8_t n) {
  const uint8_t rows = MENU_ROWS;
  if (s_menuCursor >= n) s_menuCursor = n ? n - 1 : 0;
  if (s_menuCursor < s_menuScroll) s_menuScroll = s_menuCursor;
  if (s_menuCursor >= s_menuScroll + rows) s_menuScroll = s_menuCursor - rows + 1;
  if (n <= rows) s_menuScroll = 0;
}

static void handleMenu(UiEvent ev, unsigned long now) {
  MenuItem items[MI_COUNT];
  uint8_t n = visibleItems(items);

  switch (ev) {
    case EV_PLUS:          s_menuCursor = (s_menuCursor == 0) ? n - 1 : s_menuCursor - 1; break;   // up (wraps)
    case EV_MINUS:         s_menuCursor = (s_menuCursor + 1 >= n) ? 0 : s_menuCursor + 1; break;   // down (wraps)
    case EV_PLUS_REPEAT:   if (s_menuCursor > 0) s_menuCursor--; break;
    case EV_MINUS_REPEAT:  if (s_menuCursor + 1 < n) s_menuCursor++; break;
    case EV_SELECT: {
      MenuItem it = items[s_menuCursor];
      switch (it) {
        case MI_MODE: toggleDryMode(); break;
        case MI_TARGET_HUM:
        case MI_TARGET_TEMP:
        case MI_MAX_TEMP:
        case MI_TIMER:
          editBegin(it);
          s_screen = SCR_EDIT;
          break;
        case MI_SENSORS: s_screen = SCR_SENSORS; break;
        case MI_CAL_HEATER:
        case MI_CAL_BOX:
        case MI_CAL_AIR_LIMIT:
          if (systemOn()) toast(F("Stop first"), now);
          else { s_calMode = (it == MI_CAL_BOX) ? TUNE_BOX : (it == MI_CAL_AIR_LIMIT ? TUNE_AIR_LIMIT : TUNE_OUTLET); s_screen = SCR_CONFIRM_CAL; }
          break;
        case MI_BACK: goMain(); return;
        default: break;
      }
      break;
    }
    default: return;
  }
  // The visible list can change length after a mode switch.
  n = visibleItems(items);
  menuKeepCursorVisible(n);
  s_dirty = true;
}

static void handleEdit(UiEvent ev, unsigned long now) {
  switch (ev) {
    case EV_PLUS:
    case EV_PLUS_REPEAT:   editStep(true); break;
    case EV_MINUS:
    case EV_MINUS_REPEAT:  editStep(false); break;
    case EV_SELECT:        editCommit(now); s_screen = SCR_MENU; break;
    default: return;
  }
  s_dirty = true;
}

static void handleEvent(UiEvent ev, unsigned long now) {
  switch (s_screen) {
    case SCR_MAIN:
      if (ev == EV_MINUS_LONG) { openMenu(); uiInputSuppressUntilRelease(); }
      else if (ev == EV_SELECT_LONG) mainLongPress(now);
      else if (ev == EV_SELECT) toast(F("Hold 3 s"), now);
      break;
    case SCR_MENU: handleMenu(ev, now); break;
    case SCR_EDIT: handleEdit(ev, now); break;
    case SCR_SENSORS:
      if (ev == EV_SELECT) goScreen(SCR_MENU);
      break;
    case SCR_CONFIRM_CAL:
      if (ev == EV_SELECT) {
        if (startCalibration(s_calMode)) goMain();
        else { toast(F("Not possible"), now); goScreen(SCR_MENU); }
      }
      break;
    default: break;
  }
}

// ============================================================================
// PUBLIC API (called from semismart.ino / control.cpp)
// ============================================================================
static bool s_fullRefresh = true;          // send the whole next frame
static bool s_displayError = false;        // the display failed: re-initialise it (bus recovery)

// Draw and send one frame. Only the changed 8-pixel rows are sent, plus one
// unchanged row in rotation (invisible; repairs pixels a disturbance garbled,
// the whole screen every 8 or 16 frames, without one long blocking transfer).
static void render(unsigned long now) {
  bool errBefore = liteI2cErrorPending();
#if DISPLAY_SETTINGS_REFRESH_MS
  static unsigned long lastSettings = 0;
  if (now - lastSettings >= DISPLAY_SETTINGS_REFRESH_MS) { lastSettings = now; displayRefreshSettings(); }
#endif
#if OLED_LITE
  if (s_fullRefresh) u8g2.forceFullRefresh();
  u8g2.firstPage();
  do {
    if (!s_blanked) drawFrame(now);
  } while (u8g2.nextPage());
#else
  u8g2.clearBuffer();
  if (!s_blanked) drawFrame(now);
  uiSendChangedRows(u8g2, s_fullRefresh);
#endif
  s_fullRefresh = false;
  // U8g2 does not report I2C errors, so check that the display still answers.
  // A failed transfer during this frame or a failed probe = display error: the
  // bus recovery in loop() then also initialises the display again.
  bool probeOk = liteI2cProbe(0x3C);
  if (!probeOk || (!errBefore && liteI2cErrorPending())) s_displayError = true;
}

// After an I2C bus recovery (semismart.ino). Only if the display itself had an
// error: initialise it again (its settings may have been garbled; this blanks
// it for a moment). In any case the whole next frame is sent.
void uiAfterBusRecovery() {
  if (s_displayError) {
    s_displayError = false;
    displayBegin();
  }
  s_fullRefresh = true;
  s_dirty = true;
}

bool uiInit() {
  displayBegin();
  s_splashStart = millis();
  s_screen = SCR_SPLASH;
  render(millis());
  return true;
}

bool uiSplashActive() {
  return !s_splashDone;
}

void uiTick(unsigned long now, unsigned long bootTestStartTime) {
  s_bootTestStart = bootTestStartTime;

  // ---- splash --------------------------------------------------------------
  if (!s_splashDone) {
    if ((ms16_t)((ms16_t)now - s_splashStart) >= UI_SPLASH_MS) {
      s_splashDone = true;
      s_screen = SCR_MAIN;
      uiInputSuppressUntilRelease();   // ignore buttons held during boot
      s_dirty = true;
    } else {
      return;
    }
  }

  // ---- input (every 10 ms) -------------------------------------------------
  uiInputService();                     // sample the buttons (every 10 ms)
  {
    UiEvent ev;
    while ((ev = pop()) != EV_NONE) {
      if (s_blanked) {                      // first press only wakes the screen
        s_blanked = false;
        uiInputSuppressUntilRelease();
        s_dirty = true;
        break;
      }
      handleEvent(ev, now);
    }
  }

  // ---- 3 s editor / confirm timeout: back to the menu, nothing saved --------
  if ((s_screen == SCR_EDIT || s_screen == SCR_CONFIRM_CAL) && !uiInputAnyHeld() &&
      (now - uiInputLastActivity()) >= UI_EDIT_TIMEOUT_MS) {
    goScreen(SCR_MENU);
  }

  // ---- 5 s menu timeout ----------------------------------------------------
  if (screenTimesOut() && !uiInputAnyHeld() && (now - uiInputLastActivity()) >= UI_MENU_TIMEOUT_MS) {
    goMain();   // an unconfirmed edit is discarded
  }

  // ---- a new fault always wakes the screen and shows on the main page -----
  bool fault = faultActive();
  if (fault && !s_wasFault) {
    s_blanked = false;
    s_dirty = true;
  }
  s_wasFault = fault;

  // ---- thermal cut-out alert (info only) -----------------------------------
  static bool s_wasCutout = false;
  bool cutout = heaterCutoutAlertActive();
  if (cutout && !s_wasCutout) toast(F("Thermal cut-out?"), now);
  s_wasCutout = cutout;

  // ---- screen blanking (displayTimeoutMinutes, 0 = always on) --------------
  if (!s_blanked && displayTimeoutMinutes > 0 && !fault && s_screen == SCR_MAIN &&
      (now - uiInputLastActivity()) >= (unsigned long)displayTimeoutMinutes * 60000UL) {
    s_blanked = true;
    s_dirty = true;
  }

  // ---- toast expiry ----------------------------------------------------------
  if (s_toastText && (int16_t)(s_toastUntil - (ms16_t)now) <= 0) {
    s_toastText = nullptr;
    s_dirty = true;
  }

  // ---- redraw ------------------------------------------------------------------
  bool holdBar = (s_screen == SCR_MAIN) && (uiInputSelectHeldMs(now) > 0 || uiInputMinusHeldMs(now) > 0);
  ms16_t interval = holdBar ? UI_FAST_REFRESH_MS : UI_REFRESH_MS;
  if (s_dirty || (ms16_t)((ms16_t)now - s_lastDraw) >= interval) {
    if (s_blanked && !s_dirty) return;    // nothing to refresh while blank
    s_dirty = false;
    s_lastDraw = now;
    render(now);
  }
}

#endif  // UI_SSD1306_H
