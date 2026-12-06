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
//                  press + and - together -> settings menu
//   Settings       list menu: + / - move, SELECT opens / confirms,
//                  + and - together exits
//   Any menu       5 s without input      -> back to the main screen
// ============================================================================

#include <Arduino.h>
#include <U8g2lib.h>
#include "config.h"
#include "user_config.h"
#include "control.h"
#include "dryer_settings.h"
#include "heater_control.h"

// ---- UI behaviour ------------------------------------------------------------
#define UI_MENU_TIMEOUT_MS        5000   // back to main screen after this long without input
#define UI_SENSOR_INFO_TIMEOUT    0      // 1 = Sensor Info page also times out after 5 s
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

#if USE_BOARD_NANO
  // Classic Nano (2 KB RAM): 128-byte page buffer
  static U8G2_SSD1306_128X64_NONAME_1_HW_I2C u8g2(UI_ROTATION, U8X8_PIN_NONE);
#else
  // Nano R4 / ESP32: full 1 KB frame buffer
  static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(UI_ROTATION, U8X8_PIN_NONE);
#endif

#define W 128
#define H 64

// Fonts (all ship with U8g2). _tf variants include the degree sign (0xB0).
#define F_SMALL   u8g2_font_5x7_tf
#define F_MED     u8g2_font_6x10_tf
#define F_HEAD    u8g2_font_helvB08_tf
#define F_BIG     u8g2_font_logisoso18_tn   // digits . : only

static void displayBegin() {
  u8g2.setBusClock(400000);   // full frame in ~25 ms instead of ~100 ms at 100 kHz
  u8g2.begin();
  Serial.println(F("[DISPLAY] SSD1306 128x64 UI initialized."));
}

// ============================================================================
// BUTTON INPUT: debouncing and gestures for [+], [-] and [SELECT]
//   EV_PLUS / EV_MINUS   short press; EV_*_REPEAT while held (auto-repeat)
//   EV_COMBO             [+] and [-] together
//   EV_SELECT            [SELECT] released before the long-press time
//   EV_SELECT_LONG       [SELECT] held UI_SELECT_LONG_MS (fires while held)
//   EV_MINUS_LONG        [-] held UI_MINUS_LONG_MS (fires while held; opens the menu)
// [+]/[-] wait UI_COMBO_WINDOW_MS before firing, so pressing both "at once"
// gives a clean EV_COMBO without a stray +1/-1 first.
// Buttons are active-HIGH (10k pull-downs on the carrier board).
// ============================================================================
#define UI_DEBOUNCE_MS       25
#define UI_COMBO_WINDOW_MS   90     // max gap between [+] and [-] for a combo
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
  EV_COMBO,
  EV_SELECT,
  EV_SELECT_LONG,
  EV_MINUS_LONG
};

#define BTN_ACTIVE_LEVEL HIGH

namespace {

struct Debounced {
  uint8_t pin;
  bool raw;
  bool stable;
  unsigned long rawChangedAt;
  bool pressEdge;
  bool releaseEdge;
};

enum PmState : uint8_t { PM_IDLE, PM_PENDING, PM_FIRED, PM_CONSUMED };

struct PlusMinus {
  Debounced in;
  PmState state;
  unsigned long pressedAt;
  unsigned long nextRepeatAt;
  UiEvent evPress;
  UiEvent evRepeat;
};

PlusMinus s_plus  = { { BTN_UP,   false, false, 0, false, false }, PM_IDLE, 0, 0, EV_PLUS,  EV_PLUS_REPEAT };
PlusMinus s_minus = { { BTN_DOWN, false, false, 0, false, false }, PM_IDLE, 0, 0, EV_MINUS, EV_MINUS_REPEAT };
Debounced s_sel   = { BTN_ACTION, false, false, 0, false, false };

unsigned long s_selPressedAt = 0;
bool s_selLongFired = false;
bool s_minusLongFired = false;
bool s_suppress = false;
unsigned long s_lastActivity = 0;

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

void sample(Debounced &b, unsigned long now) {
  b.pressEdge = b.releaseEdge = false;
  bool r = (digitalRead(b.pin) == BTN_ACTIVE_LEVEL);
  if (r != b.raw) {
    b.raw = r;
    b.rawChangedAt = now;
  }
  if (b.stable != b.raw && (now - b.rawChangedAt) >= UI_DEBOUNCE_MS) {
    b.stable = b.raw;
    if (b.stable) b.pressEdge = true;
    else b.releaseEdge = true;
  }
}

void handlePlusMinus(PlusMinus &p, unsigned long now) {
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

  if (p.state == PM_PENDING && (now - p.pressedAt) >= UI_COMBO_WINDOW_MS) {
    p.state = PM_FIRED;
    p.nextRepeatAt = p.pressedAt + UI_REPEAT_DELAY_MS;
    push(p.evPress);
  } else if (p.state == PM_FIRED && (long)(now - p.nextRepeatAt) >= 0) {
    bool fast = (now - p.pressedAt) >= UI_REPEAT_FAST_AFTER_MS;
    p.nextRepeatAt = now + (fast ? UI_REPEAT_FAST_MS : UI_REPEAT_RATE_MS);
    push(p.evRepeat);
  }
}

}  // namespace

static UiEvent uiInputPoll(unsigned long now) {
  sample(s_plus.in, now);
  sample(s_minus.in, now);
  sample(s_sel, now);

  bool anyHeld = s_plus.in.stable || s_minus.in.stable || s_sel.stable;
  bool anyEdge = s_plus.in.pressEdge || s_plus.in.releaseEdge ||
                 s_minus.in.pressEdge || s_minus.in.releaseEdge ||
                 s_sel.pressEdge || s_sel.releaseEdge;
  if (anyHeld || anyEdge) s_lastActivity = now;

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
    return EV_NONE;
  }

  // ---- [+] and [-] together -> combo -------------------------------------
  if (s_plus.in.stable && s_minus.in.stable &&
      s_plus.state != PM_CONSUMED && s_minus.state != PM_CONSUMED) {
    s_plus.state = s_minus.state = PM_CONSUMED;   // ignore both until released
    push(EV_COMBO);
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
      (now - s_minus.pressedAt) >= UI_MINUS_LONG_MS) {
    s_minusLongFired = true;
    push(EV_MINUS_LONG);
  }

  // ---- [SELECT]: click on release, long-press while held -----------------
  if (s_sel.pressEdge) {
    s_selPressedAt = now;
    s_selLongFired = false;
  }
  if (s_sel.stable && !s_selLongFired && (now - s_selPressedAt) >= UI_SELECT_LONG_MS) {
    s_selLongFired = true;
    push(EV_SELECT_LONG);
  }
  if (s_sel.releaseEdge) {
    if (!s_selLongFired) push(EV_SELECT);
    s_selLongFired = false;
  }

  return pop();
}

static bool uiInputAnyHeld() {
  return s_plus.in.stable || s_minus.in.stable || s_sel.stable;
}

static unsigned long uiInputSelectHeldMs(unsigned long now) {
  if (s_suppress || !s_sel.stable || s_selLongFired) return 0;
  return now - s_selPressedAt;
}

// How long [-] has been held (0 if not held, part of a combo, or already fired).
static unsigned long uiInputMinusHeldMs(unsigned long now) {
  if (s_suppress || !s_minus.in.stable || s_minus.state == PM_CONSUMED || s_minusLongFired) return 0;
  return now - s_minus.pressedAt;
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
static const char DEG_C[] = "\xb0" "C";

// Core-independent min/max (min/max are macros on some Arduino cores).
static inline long imin(long a, long b) { return a < b ? a : b; }
static inline long imax(long a, long b) { return a > b ? a : b; }

// Every setting / action the menus can reach.
enum MenuItem : uint8_t {
  MI_MODE = 0,
  MI_TARGET_HUM,
  MI_TARGET_TEMP,
  MI_MAX_TEMP,
  MI_TIMER,
  MI_CAL_HEATER,
  MI_CAL_BOX,
  MI_SENSORS,
  MI_BACK,
  MI_COUNT
};

static unsigned long s_splashStart = 0;
static bool s_splashDone = false;
static MenuItem s_editItem = MI_TARGET_HUM;
static int s_editValue = 0;
static bool s_calBox = false;        // confirm screen: false = heater loop, true = box loop

static const char* s_toastText = nullptr;
static unsigned long s_toastUntil = 0;

static bool s_blanked = false;
static bool s_dirty = true;
static unsigned long s_lastDraw = 0;
static unsigned long s_lastPoll = 0;
static unsigned long s_bootTestStart = 0;
static bool s_wasFault = false;

static bool faultActive() {
  return safetyTriggered || (sensorErrorFlags != SENSOR_OK);
}

static bool systemOn() {
  return currentSystemState == SYSTEM_ON;
}

static void toast(const char* text, unsigned long now) {
  s_toastText = text;
  s_toastUntil = now + UI_TOAST_MS;
  s_dirty = true;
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

static const char* itemLabel(MenuItem it) {
  switch (it) {
    case MI_MODE:        return "Drying mode";
    case MI_TARGET_HUM:  return "Target hum.";
    case MI_TARGET_TEMP: return "Target temp.";
    case MI_MAX_TEMP:    return "Max. temp.";
    case MI_TIMER:       return "Timer";
    case MI_CAL_HEATER:  return "Autocal. heater";
    case MI_CAL_BOX:     return "Autocal. box";
    case MI_SENSORS:     return "Sensor info";
    case MI_BACK:        return "Back";
    default:             return "";
  }
}

static void formatTimer(char* buf, size_t len, uint16_t minutes) {
  if (minutes == SET_TIMER_INDEFINITE) snprintf(buf, len, "Indefinite");
  else snprintf(buf, len, "%u:%02u h", minutes / 60, minutes % 60);
}

static int currentItemValue(MenuItem it) {
  switch (it) {
    case MI_TARGET_HUM:  return (int)lroundf(targetHumidity);
    case MI_TARGET_TEMP: return (int)lroundf(targetTemp);
    case MI_MAX_TEMP:    return (int)lroundf(maxDryTemp);
    case MI_TIMER:       return (int)settingsTimerMinutes();
    default:             return 0;
  }
}

// Value text for a menu row.
static void itemValueText(MenuItem it, char* buf, size_t len) {
  int value = currentItemValue(it);
  switch (it) {
    case MI_MODE:        snprintf(buf, len, "%s", currentDryMode == DRY_MODE_TARGET_HUM ? "Hum-mode" : "Temp-mode"); break;
    case MI_TARGET_HUM:  snprintf(buf, len, "%d %%", value); break;
    case MI_TARGET_TEMP:
    case MI_MAX_TEMP:    snprintf(buf, len, "%d %s", value, DEG_C); break;
    case MI_TIMER:       formatTimer(buf, len, (uint16_t)value); break;
    case MI_SENSORS:     snprintf(buf, len, ">"); break;
    case MI_CAL_HEATER:  snprintf(buf, len, "%s", heaterOutletCalibrated() ? "done" : "default"); break;
    case MI_CAL_BOX:     snprintf(buf, len, "%s", heaterBoxCalibrated() ? "done" : "default"); break;
    default:             buf[0] = '\0'; break;
  }
}

static void editRange(MenuItem it, int &lo, int &hi, int &step) {
  switch (it) {
    case MI_TARGET_HUM:  lo = SET_HUM_MIN;  hi = SET_HUM_MAX;              step = SET_HUM_STEP;  break;
    case MI_TARGET_TEMP: lo = SET_TEMP_MIN; hi = (int)lroundf(maxDryTemp); step = SET_TEMP_STEP; break;
    case MI_MAX_TEMP:    lo = SET_TEMP_MIN; hi = settingsMaxTempLimit();   step = SET_TEMP_STEP; break;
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
    else s_editValue = (int)imin(hi, s_editValue + step);
  } else {
    if (s_editItem == MI_TIMER && s_editValue <= SET_TIMER_STEP_MIN) s_editValue = lo;   // 0:30 -> indefinite (hum mode)
    else s_editValue = (int)imax(lo, s_editValue - step);
  }
}

// SELECT in an editor: apply and save.
static void editCommit(unsigned long now) {
  switch (s_editItem) {
    case MI_TARGET_HUM:  targetHumidity = (float)s_editValue; break;
    case MI_TARGET_TEMP: targetTemp = (float)s_editValue; break;
    case MI_MAX_TEMP:    maxDryTemp = (float)s_editValue; break;
    case MI_TIMER:
      settingsSetTimerMinutes((uint16_t)s_editValue);
      if (systemOn()) restartDryTimer();   // new timer counts from now
      break;
    default: break;
  }
  settingsSave();
  toast("Saved", now);
}

// Hold [-] 2 s on the main screen: open the settings menu. The press is swallowed
// until release, so the held [-] does not also scroll the menu.
#define MENU_HOLD_SHOW_MS 300   // show the progress bar after this much holding (short taps don't flash it)

// Hold SELECT 3 s on the main screen: start / stop (also stops a calibration run).
static void mainLongPress(unsigned long now) {
  if (systemOn()) {
    stopDrying();
  } else if (isBootTestActive()) {
    toast("Self-test", now);
  } else if (!startDrying()) {
    toast("Fault!", now);
  }
  s_dirty = true;
}

static void readClimate(float &t, float &h, bool &ok) {
  sensors_event_t hum, temp;
  ok = sht4ReadValid(&hum, &temp) && !isnan(temp.temperature) && !isnan(hum.relative_humidity);
  t = ok ? temp.temperature : 0.0f;
  h = ok ? hum.relative_humidity : 0.0f;
}

static uint8_t pct(uint8_t duty) {
  return (uint8_t)(((uint16_t)duty * 100U + 127U) / 255U);
}

static const char* faultText() {
  if (sensorErrorFlags & ERR_SHT4X_COMM)      return "SHT40 sensor not responding";
  if (sensorErrorFlags & ERR_SHT4X_RANGE)     return "SHT40 reading out of range";
  if (sensorErrorFlags & ERR_NTC_DISCONNECT)  return "NTC open circuit";
  if (sensorErrorFlags & ERR_NTC_SHORT)       return "NTC shorted";
  if (sensorErrorFlags & ERR_TEMP_RATE_LIMIT) return "Sudden temperature jump";
  if (sensorErrorFlags & ERR_THERMAL_RUNAWAY) return "Heater not heating up";
  return "Over temperature";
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
#define MENU_ROW_H  10
#define MENU_ROWS   ((H - MENU_TOP) / MENU_ROW_H)   // 5 rows

// ============================================================================
// Drawing primitives
// ============================================================================
static void drawCentered(const char* s, int y) {
  u8g2.drawStr((W - u8g2.getStrWidth(s)) / 2, y, s);
}

static void drawCenteredIn(const char* s, int x0, int w, int y) {
  u8g2.drawStr(x0 + (w - u8g2.getStrWidth(s)) / 2, y, s);
}

static void drawRight(const char* s, int xRight, int y) {
  u8g2.drawStr(xRight - u8g2.getStrWidth(s), y, s);
}

// Inverted title bar: title on the left, optional small text on the right.
static void drawHeader(const char* title, const char* right = nullptr) {
  u8g2.setDrawColor(1);
  u8g2.drawBox(0, 0, W, HEADER_H);
  u8g2.setDrawColor(0);
  u8g2.setFont(F_HEAD);
  u8g2.drawStr(3, 9, title);
  if (right) {
    u8g2.setFont(F_SMALL);
    drawRight(right, W - 3, 8);
  }
  u8g2.setDrawColor(1);
}

static void drawBar(int x, int y, int w, int h, uint8_t percent) {
  u8g2.drawFrame(x, y, w, h);
  int fill = ((w - 2) * (int)imin(percent, 100)) / 100;
  if (fill > 0) u8g2.drawBox(x + 1, y + 1, fill, h - 2);
}

// Big number with a small unit to its right, centred as a group in [x0, x0+w).
static void drawBigValue(const char* num, const char* unit, int x0, int w, int y) {
  u8g2.setFont(F_BIG);
  int wn = u8g2.getStrWidth(num);
  u8g2.setFont(F_SMALL);
  int wu = u8g2.getStrWidth(unit);
  int x = x0 + (w - (wn + 2 + wu)) / 2;
  u8g2.setFont(F_BIG);
  u8g2.drawStr(x, y, num);
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(x + wn + 2, y - 11, unit);
}

// "8" lying down, for the indefinite timer.
static void drawInfinity(int cx, int cy, uint8_t color) {
  u8g2.setDrawColor(color);
  u8g2.drawCircle(cx - 3, cy, 2);
  u8g2.drawCircle(cx + 3, cy, 2);
  u8g2.setDrawColor(1);
}

static void drawUpArrow(int cx, int y)   { u8g2.drawTriangle(cx - 5, y + 5, cx + 5, y + 5, cx, y); }
static void drawDownArrow(int cx, int y) { u8g2.drawTriangle(cx - 5, y, cx + 5, y, cx, y + 5); }

// Word-wrap text into the screen width (centred lines), starting at baseline y.
// Returns the baseline after the last line.
static int drawWrapped(const char* text, int y, int lineH) {
  char line[32] = "";
  char cand[32];
  const char* p = text;
  while (*p) {
    while (*p == ' ') p++;
    if (!*p) break;
    const char* w = p;
    while (*p && *p != ' ') p++;
    int wl = (int)imin((long)(p - w), 24);
    if (line[0]) snprintf(cand, sizeof(cand), "%s %.*s", line, wl, w);
    else         snprintf(cand, sizeof(cand), "%.*s", wl, w);
    if (line[0] && u8g2.getStrWidth(cand) > W) {
      drawCentered(line, y);
      y += lineH;
      snprintf(line, sizeof(line), "%.*s", wl, w);
    } else {
      strcpy(line, cand);
    }
  }
  if (line[0]) { drawCentered(line, y); y += lineH; }
  return y;
}


// Hold-to-start/stop progress (replaces the bottom area from yTop down).
static void drawHoldProgress(const char* label, unsigned long heldMs, int yTop, unsigned long fullMs = UI_SELECT_LONG_MS) {
  u8g2.setDrawColor(0);
  u8g2.drawBox(0, yTop, W, H - yTop);
  u8g2.setDrawColor(1);
  u8g2.drawHLine(0, yTop, W);
  u8g2.setFont(F_MED);
  u8g2.drawStr(2, H - 2, label);
  uint8_t p = (uint8_t)imin(100L, (long)(heldMs * 100UL / fullMs));
  drawBar(36, H - 9, W - 38, 7, p);
}

// ============================================================================
// Screens
// ============================================================================
static void drawSplash() {
  u8g2.drawFrame(0, 0, W, H);
  u8g2.setFont(F_SMALL);
  drawCentered("VOXEL3D", 13);
  u8g2.setFont(u8g2_font_helvB12_tf);
  drawCentered("SemiSMART", 33);
  u8g2.drawHLine(20, 38, W - 40);
  u8g2.setFont(F_SMALL);
  drawCentered("Filament dryer", 49);
  drawCentered("v" FIRMWARE_VERSION, 59);
}

static void drawSelfTest() {
  drawHeader("SELF-TEST");
  u8g2.setFont(F_SMALL);
  drawCentered("Fan + heater check", 21);
  char buf[8];
  snprintf(buf, sizeof(buf), "%lu", getBootTestRemainingSeconds(s_bootTestStart));
  drawBigValue(buf, "s", 0, W, 49);
  u8g2.setFont(F_SMALL);
  drawCentered("Please wait", 61);
}

static void drawFault() {
  drawHeader("FAULT", getThermalSecurityStateString());
  u8g2.setFont(F_SMALL);
  int y = drawWrapped(faultText(), 21, 9);
  u8g2.drawHLine(0, y - 6, W);
  drawCentered("Heater OFF  -  Fan 100%", y + 4);
  drawCentered("Auto-resets when safe", 61);
}

// Two-column climate readout used by IDLE and ON.
static void drawClimateColumns(const char* tempTarget, const char* humTarget, int yLabel, int yValue) {
  float t, h; bool ok;
  readClimate(t, h, ok);
  char buf[12];
  const int half = W / 2;

  u8g2.setFont(F_SMALL);
  u8g2.drawStr(2, yLabel, "TEMP");
  if (tempTarget) drawRight(tempTarget, half - 3, yLabel);
  u8g2.drawStr(half + 3, yLabel, "HUM");
  if (humTarget) drawRight(humTarget, W - 2, yLabel);
  u8g2.drawVLine(half, yLabel - 7, yValue - yLabel + 9);

  if (ok) snprintf(buf, sizeof(buf), "%.1f", t); else snprintf(buf, sizeof(buf), "--.-");
  drawBigValue(buf, DEG_C, 0, half, yValue);
  if (ok) snprintf(buf, sizeof(buf), "%.0f", h); else snprintf(buf, sizeof(buf), "--");
  drawBigValue(buf, "%", half, half, yValue);
}

static void drawIdle(unsigned long now) {
  const char* note = tuneResultText();
  if (!note[0]) note = dryCycleFinished ? "Cycle done" : nullptr;
  drawHeader("IDLE", note);
  drawClimateColumns(nullptr, nullptr, 21, 44);

  unsigned long held = uiInputSelectHeldMs(now);
  unsigned long menuHeld = uiInputMinusHeldMs(now);
  if (menuHeld > MENU_HOLD_SHOW_MS) {
    drawHoldProgress("MENU", menuHeld, 51, UI_MINUS_LONG_MS);
  } else if (held > 150) {
    drawHoldProgress("START", held, 51);
  } else {
    u8g2.drawHLine(0, 51, W);
    u8g2.setFont(F_SMALL);
    drawCentered("SEL 3s: start  - 2s: menu", 61);
  }
}

static void drawOn(unsigned long now) {
  // Header: state, mode, remaining time
  u8g2.drawBox(0, 0, W, HEADER_H);
  u8g2.setDrawColor(0);
  u8g2.setFont(F_HEAD);
  u8g2.drawStr(3, 9, "ON");
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(22, 8, currentDryMode == DRY_MODE_TARGET_HUM ? "Hum-mode" : "Temp-mode");
  char buf[16];
  long rem = getDryRemainingSeconds();
  if (rem < 0) {
    drawInfinity(W - 10, 5, 0);
  } else {
    snprintf(buf, sizeof(buf), "%ld:%02ld:%02ld", rem / 3600L, (rem / 60L) % 60L, rem % 60L);
    drawRight(buf, W - 3, 8);
  }
  u8g2.setDrawColor(1);

  // Current vs target
  char tT[12], hT[8];
  if (currentDryMode == DRY_MODE_TARGET_TEMP) {
    snprintf(tT, sizeof(tT), ">%d\xb0", (int)lroundf(fminf(targetTemp, maxDryTemp)));
    drawClimateColumns(tT, nullptr, 19, 40);
  } else {
    snprintf(tT, sizeof(tT), "max%d\xb0", (int)lroundf(maxDryTemp));
    snprintf(hT, sizeof(hT), "<%d%%", (int)lroundf(targetHumidity));
    drawClimateColumns(tT, hT, 19, 40);
  }

  unsigned long held = uiInputSelectHeldMs(now);
  unsigned long menuHeld = uiInputMinusHeldMs(now);
  if (menuHeld > MENU_HOLD_SHOW_MS) {
    drawHoldProgress("MENU", menuHeld, 42, UI_MINUS_LONG_MS);
    return;
  }
  if (held > 150) {
    drawHoldProgress("STOP", held, 42);
    return;
  }

  // Fan / heater PWM + outlet air temperature
  u8g2.drawHLine(0, 42, W);
  uint8_t fp = pct(fanPwmOut), hp = pct(heaterPwmOut);
  const int barX = 25, barW = 52, pctR = 99;
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(2, 52, "FAN");
  drawBar(barX, 46, barW, 6, fp);
  snprintf(buf, sizeof(buf), "%u%%", fp);
  drawRight(buf, pctR, 52);
  if (heaterOutletLimiting() || heaterOutletCutActive()) {
    // Outlet air at its limit: heater held back
    u8g2.drawBox(0, 55, 22, 9);
    u8g2.setDrawColor(0);
    u8g2.drawStr(3, 62, "LIM");
    u8g2.setDrawColor(1);
  } else {
    u8g2.drawStr(2, 62, "HEAT");
  }
  drawBar(barX, 56, barW, 6, hp);
  snprintf(buf, sizeof(buf), "%u%%", hp);
  drawRight(buf, pctR, 62);

  // Outlet air (NTC)
  u8g2.drawVLine(102, 44, 20);
  drawCenteredIn("AIR", 103, W - 103, 52);
  float ntc = readNTC();
  if (ntc > -100) snprintf(buf, sizeof(buf), "%d\xb0", (int)lroundf(ntc)); else snprintf(buf, sizeof(buf), "--");
  drawCenteredIn(buf, 103, W - 103, 62);
}

static void drawMenu() {
  drawHeader("SETTINGS");
  MenuItem items[MI_COUNT];
  uint8_t n = visibleItems(items);
  char val[16];
  const bool scroll = n > MENU_ROWS;
  const int xr = scroll ? W - 5 : W - 3;

  u8g2.setFont(F_SMALL);
  for (uint8_t r = 0; r < MENU_ROWS && (s_menuScroll + r) < n; r++) {
    uint8_t idx = s_menuScroll + r;
    MenuItem it = items[idx];
    int y = MENU_TOP + r * MENU_ROW_H;
    bool sel = (idx == s_menuCursor);
    if (sel) {
      // Selected row: inverted bar with a pointer
      u8g2.drawRBox(0, y, scroll ? W - 3 : W, MENU_ROW_H, 2);
      u8g2.setDrawColor(0);
      u8g2.drawTriangle(2, y + 2, 2, y + 8, 6, y + 5);
    }
    u8g2.drawStr(9, y + 8, itemLabel(it));
    itemValueText(it, val, sizeof(val));
    drawRight(val, xr, y + 8);
    u8g2.setDrawColor(1);
  }

  if (scroll) {
    int trackH = H - MENU_TOP;
    int thumbH = (int)imax(6, trackH * MENU_ROWS / n);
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

  // Value in the middle; arrows above/below match the stacked [+] / [-] buttons.
  const int cx = 52, valY = 41;
  bool canUp = s_editValue < hi, canDown = s_editValue > lo;
  u8g2.setFont(F_SMALL);
  if (canUp) drawUpArrow(cx, 14); else drawCenteredIn("max", 0, 104, 19);

  switch (s_editItem) {
    case MI_TARGET_HUM:
      snprintf(buf, sizeof(buf), "%d", s_editValue);
      drawBigValue(buf, "%", 0, 104, valY);
      break;
    case MI_TARGET_TEMP:
    case MI_MAX_TEMP:
      snprintf(buf, sizeof(buf), "%d", s_editValue);
      drawBigValue(buf, DEG_C, 0, 104, valY);
      break;
    case MI_TIMER:
      if (s_editValue == SET_TIMER_INDEFINITE) {
        u8g2.setFont(F_MED);
        drawCenteredIn("Indefinite", 0, 104, valY - 5);
      } else {
        snprintf(buf, sizeof(buf), "%d:%02d", s_editValue / 60, s_editValue % 60);
        drawBigValue(buf, "h", 0, 104, valY);
      }
      break;
    default: break;
  }

  u8g2.setFont(F_SMALL);
  if (canDown) drawDownArrow(cx, 45); else drawCenteredIn("min", 0, 104, 50);

  // Range on the right
  if (s_editItem == MI_TIMER) {
    drawRight(currentDryMode == DRY_MODE_TARGET_TEMP ? "max 8h" : "max 24h", W - 2, 30);
  } else {
    snprintf(buf, sizeof(buf), "%d-%d", lo, hi);
    drawRight(buf, W - 2, 30);
  }

  u8g2.drawHLine(0, 52, W);
  drawCentered("SEL: save   +&-: cancel", 61);
}

static void drawSensors() {
  drawHeader("SENSORS", "SEL: back");
  sensors_event_t hum, temp;
  bool shtOk = sht4ReadValid(&hum, &temp) && !isnan(temp.temperature);
  float ntc = readNTC();
  char buf[16];

  u8g2.setFont(F_SMALL);
  for (uint8_t i = 0; i < 5; i++) {
    int y = 18 + i * 8;
    switch (i) {
      case 0: u8g2.drawStr(2, y, "NTC (air out)");
              if (sensorErrorFlags & (ERR_NTC_DISCONNECT | ERR_NTC_SHORT)) snprintf(buf, sizeof(buf), "ERR");
              else snprintf(buf, sizeof(buf), "%.1f %s", ntc, DEG_C);
              break;
      case 1: u8g2.drawStr(2, y, "SHT40 temp");
              if (shtOk) snprintf(buf, sizeof(buf), "%.1f %s", temp.temperature, DEG_C); else snprintf(buf, sizeof(buf), "ERR");
              break;
      case 2: u8g2.drawStr(2, y, "SHT40 hum");
              if (shtOk) snprintf(buf, sizeof(buf), "%.1f %%", hum.relative_humidity); else snprintf(buf, sizeof(buf), "ERR");
              break;
      case 3: u8g2.drawStr(2, y, "Fan PWM");
              snprintf(buf, sizeof(buf), "%3u%% (%u)", pct(fanPwmOut), fanPwmOut);
              break;
      default: u8g2.drawStr(2, y, "Heater PWM");
              snprintf(buf, sizeof(buf), "%3u%% (%u)", pct(heaterPwmOut), heaterPwmOut);
              break;
    }
    drawRight(buf, W - 2, y);
    if (i < 4) {
      for (int x = 0; x < W; x += 2) u8g2.drawPixel(x, y + 1);   // dotted divider
    }
  }
}

static void drawConfirmCal() {
  u8g2.setFont(F_SMALL);
  if (!s_calBox) {
    drawHeader("AUTOCAL. HEATER");
    u8g2.setFont(F_SMALL);
    drawCentered("Tunes the outlet air", 21);
    char lim[28];
    snprintf(lim, sizeof(lim), "loop (NTC, max %d\xb0" "C).", (int)HEATER_OUTLET_MAX_C);
    drawCentered(lim, 30);
    drawCentered("Empty, closed box.", 39);
    drawCentered("Takes ~5-20 min.", 48);
  } else {
    drawHeader("AUTOCAL. BOX");
    u8g2.setFont(F_SMALL);
    drawCentered("Tunes the box temp.", 21);
    drawCentered(heaterOutletCalibrated() ? "loop (SHT40)." : "loop. Run heater first!", 30);
    drawCentered("Empty, closed box.", 39);
    drawCentered("Takes ~30-120 min.", 48);
  }
  u8g2.drawHLine(0, 52, W);
  drawCentered("SEL: start   +&-: cancel", 61);
}

static void drawCalibrating(unsigned long now) {
  bool outlet = tuneState() == TUNE_OUTLET;
  drawHeader("CALIBRATING", outlet ? "heater" : "box");
  char buf[28];
  u8g2.setFont(F_SMALL);
  snprintf(buf, sizeof(buf), "%s %.1f%s  cycle %u/%u", outlet ? "Air" : "Box", tuneRelaySetpoint(), "\xb0", tuneCycle(), tuneCyclesNeeded());
  drawCentered(buf, 20);

  float t, h; bool ok;
  readClimate(t, h, ok);
  float ntc = readNTC();
  const int half = W / 2;
  u8g2.drawStr(2, 29, "AIR OUT");
  u8g2.drawStr(half + 3, 29, "BOX");
  u8g2.drawVLine(half, 22, 29);
  if (ntc > -100) snprintf(buf, sizeof(buf), "%.1f", ntc); else snprintf(buf, sizeof(buf), "--.-");
  drawBigValue(buf, DEG_C, 0, half, 50);
  if (ok) snprintf(buf, sizeof(buf), "%.1f", t); else snprintf(buf, sizeof(buf), "--.-");
  drawBigValue(buf, DEG_C, half, half, 50);

  unsigned long held = uiInputSelectHeldMs(now);
  unsigned long menuHeld = uiInputMinusHeldMs(now);
  if (menuHeld > MENU_HOLD_SHOW_MS) { drawHoldProgress("MENU", menuHeld, 52, UI_MINUS_LONG_MS); return; }
  if (held > 150) { drawHoldProgress("STOP", held, 52); return; }
  u8g2.drawHLine(0, 52, W);
  u8g2.setFont(F_SMALL);
  unsigned long s = tunePhaseElapsedS();
  snprintf(buf, sizeof(buf), "%lu:%02lu Htr%u%%", s / 60UL, s % 60UL, pct(heaterPwmOut));
  u8g2.drawStr(2, 61, buf);
  drawRight("SEL 3s: stop", W - 2, 61);
}

static void drawToast() {
  u8g2.setFont(F_MED);
  int w = u8g2.getStrWidth(s_toastText) + 12;
  if (w > W) w = W;
  int x = (W - w) / 2, y = 24;
  u8g2.setDrawColor(0);
  u8g2.drawBox(x - 2, y - 2, w + 4, 18);
  u8g2.setDrawColor(1);
  u8g2.drawRBox(x, y, w, 14, 3);
  u8g2.setDrawColor(0);
  drawCentered(s_toastText, y + 11);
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
  if (s_toastText && (long)(s_toastUntil - now) > 0) drawToast();
}

// ============================================================================
// NAVIGATION (SSD1306)
// ============================================================================
static void goMain() {
  s_screen = SCR_MAIN;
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
    case EV_COMBO:         goMain(); return;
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
          if (systemOn()) toast("Stop first", now);
          else { s_calBox = (it == MI_CAL_BOX); s_screen = SCR_CONFIRM_CAL; }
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
    case EV_COMBO:         s_screen = SCR_MENU; break;   // cancel, keep old value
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
      else if (ev == EV_SELECT) toast("Hold 3 s", now);
      break;
    case SCR_MENU: handleMenu(ev, now); break;
    case SCR_EDIT: handleEdit(ev, now); break;
    case SCR_SENSORS:
      if (ev == EV_SELECT) { s_screen = SCR_MENU; s_dirty = true; }
      else if (ev == EV_COMBO) goMain();
      break;
    case SCR_CONFIRM_CAL:
      if (ev == EV_SELECT) {
        if (startCalibration(s_calBox)) goMain();
        else { toast("Not possible", now); s_screen = SCR_MENU; s_dirty = true; }
      } else if (ev == EV_COMBO) { s_screen = SCR_MENU; s_dirty = true; }
      break;
    default: break;
  }
}

// ============================================================================
// PUBLIC API (called from semismart.ino / control.cpp)
// ============================================================================
static void render(unsigned long now) {
  u8g2.firstPage();
  do {
    if (!s_blanked) drawFrame(now);
  } while (u8g2.nextPage());
}

bool uiInit() {
  displayBegin();
  s_splashStart = millis();
  s_screen = SCR_SPLASH;
  render(s_splashStart);
  return true;
}

bool uiSplashActive() {
  return !s_splashDone;
}

void uiTick(unsigned long now, unsigned long bootTestStartTime) {
  s_bootTestStart = bootTestStartTime;

  // ---- splash --------------------------------------------------------------
  if (!s_splashDone) {
    if (now - s_splashStart >= UI_SPLASH_MS) {
      s_splashDone = true;
      s_screen = SCR_MAIN;
      uiInputSuppressUntilRelease();   // ignore buttons held during boot
      s_dirty = true;
    } else {
      return;
    }
  }

  // ---- input (every 10 ms) -------------------------------------------------
  if (now - s_lastPoll >= 10) {
    s_lastPoll = now;
    UiEvent ev;
    while ((ev = uiInputPoll(now)) != EV_NONE) {
      if (s_blanked) {                      // first press only wakes the screen
        s_blanked = false;
        uiInputSuppressUntilRelease();
        s_dirty = true;
        break;
      }
      handleEvent(ev, now);
    }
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

  // ---- screen blanking (displayTimeoutMinutes, 0 = always on) --------------
  if (!s_blanked && displayTimeoutMinutes > 0 && !fault && s_screen == SCR_MAIN &&
      (now - uiInputLastActivity()) >= (unsigned long)displayTimeoutMinutes * 60000UL) {
    s_blanked = true;
    s_dirty = true;
  }

  // ---- toast expiry ----------------------------------------------------------
  if (s_toastText && (long)(s_toastUntil - now) <= 0) {
    s_toastText = nullptr;
    s_dirty = true;
  }

  // ---- redraw ------------------------------------------------------------------
  bool holdBar = (s_screen == SCR_MAIN) && (uiInputSelectHeldMs(now) > 0 || uiInputMinusHeldMs(now) > 0);
  unsigned long interval = holdBar ? UI_FAST_REFRESH_MS : UI_REFRESH_MS;
  if (s_dirty || (now - s_lastDraw) >= interval) {
    if (s_blanked && !s_dirty) return;    // nothing to refresh while blank
    s_dirty = false;
    s_lastDraw = now;
    render(now);
  }
}

#endif  // UI_SSD1306_H
