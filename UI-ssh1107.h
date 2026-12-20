#ifndef UI_SH1107_H
#define UI_SH1107_H

// ============================================================================
// SemiSMART OLED user interface - SH1107 128 x 128
//
// Everything for this display is in this one file: button input, menus,
// screens and the U8g2 driver. Include it in exactly ONE .cpp/.ino file
// (semismart.ino does this when USE_DISPLAY_SH1107 is true).
// Nano R4 and Nano ESP32 only (needs a 2 KB frame buffer).
//
//   Main screens   IDLE / ON (follows the system state)
//                  hold SELECT 3 s        -> start / stop drying
//                  hold - 2 s             -> settings
//   Settings       icon grid of 6 modules: + / - move, SELECT opens,
//                  EXIT tile / "Back" rows go back one level
//   Value editor   + / - change, SELECT saves; 3 s without input -> back
//                  WITHOUT saving (same on the calibration confirm screen)
//   Any menu       5 s without input      -> back to the main screen
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include "config.h"
#include "user_config.h"
#include "control.h"
#include "dryer_settings.h"
#include "heater_control.h"
#include "i2c_lite.h"
#include "ui_refresh.h"

#if USE_BOARD_NANO
  #error "The SH1107 128x128 UI needs a Nano R4 or Nano ESP32 (2 KB frame buffer). Use the SSD1306 on a classic Nano."
#endif

// ---- UI behaviour ------------------------------------------------------------
#define UI_MENU_TIMEOUT_MS        20000  // back to main screen after this long without input
#define UI_EDIT_TIMEOUT_MS        10000   // editor / confirm screen: back after this long without
                                         // input, WITHOUT saving (only SEL saves)
#define UI_SENSOR_INFO_TIMEOUT    1      // 1 = Info page also times out (UI_MENU_TIMEOUT_MS)
#define UI_HIDE_UNUSED_TARGET     1      // 1 = only show the target that belongs to the active mode
#define UI_SPLASH_MS              1500
#define UI_TOAST_MS               1200
#define UI_REFRESH_MS             250    // periodic redraw for live values
#define UI_FAST_REFRESH_MS        80     // redraw rate while a hold-progress bar is shown

// ============================================================================
// DISPLAY DRIVER (U8g2)
// ============================================================================
#if DISPLAY_ROTATE_180
  #define UI_ROTATION U8G2_R2
#else
  #define UI_ROTATION U8G2_R0
#endif

// Column offset of the module (see SH1107_GENERIC_OFFSET in user_config.h):
//   false: offset 0  (U8g2 "PIMORONI" driver) - common 1.5" 128x128 blue modules
//   true:  offset 96 (U8g2 generic SH1107 driver) - use if the picture wraps sideways
#if SH1107_GENERIC_OFFSET
  static U8G2_SH1107_128X128_F_HW_I2C u8g2(UI_ROTATION, U8X8_PIN_NONE);
#else
  static U8G2_SH1107_PIMORONI_128X128_F_HW_I2C u8g2(UI_ROTATION, U8X8_PIN_NONE);
#endif

#define W 128
#define H 128

// Fonts (all ship with U8g2). _tf variants include the degree sign (0xB0).
#define F_SMALL   u8g2_font_5x7_tf
#define F_MED     u8g2_font_6x10_tf
#define F_HEAD    u8g2_font_7x13B_tf         // bold mono, header titles
#define F_FOOT    u8g2_font_5x8_tf
#define F_SPLASH  u8g2_font_helvB14_tf
#define F_BIG     u8g2_font_logisoso24_tn    // digits . : only
#define F_MIDBIG  u8g2_font_logisoso16_tn
#define F_HUGE    u8g2_font_logisoso32_tn
#define F_UNIT_L  u8g2_font_helvB14_tf       // big "\xb0C" / "%" next to the IDLE values
#define F_UNIT_M  u8g2_font_helvB10_tf       // same next to the ON values

// Layout (header line, footer line)
#define HEAD_LINE_Y   15
#define FOOT_LINE_Y   115
#define FOOT_TEXT_Y   125

static uint8_t s_dispAddr = 0x3C;

// Settings refresh: U8g2's own SH1107 128x128 set-up sequence (u8x8_d_sh1107.c,
// the same for the generic and the PIMORONI driver; they only differ in the
// column offset used when data is written) WITHOUT the leading "display off",
// ending with "display on" (it is on already). Nothing is cleared or redrawn.
static const uint8_t SH1107_SETTINGS_SEQ[] = {
  U8X8_START_TRANSFER(),
  U8X8_CA(0xDC, 0x00),   // start line 0
  U8X8_CA(0x81, 0x2F),   // contrast
  U8X8_C(0x20),          // page addressing mode
  U8X8_C(0xA0),          // segment remap
  U8X8_C(0xC0),          // COM scan direction (UI_ROTATION is done in software)
  U8X8_CA(0xA8, 0x7F),   // multiplex ratio 128
  U8X8_CA(0xD5, 0x50),   // clock divide ratio / oscillator frequency
  U8X8_CA(0xD9, 0x22),   // pre-charge period
  U8X8_CA(0xDB, 0x35),   // VCOMH deselect level
  U8X8_C(0xB0),          // page address 0
  U8X8_CA(0xDA, 0x12),   // COM pins
  U8X8_C(0xA4),          // display RAM content
  U8X8_C(0xA6),          // normal (not inverted)
  U8X8_C(0xAF),          // display on
  U8X8_END_TRANSFER(),
  U8X8_END()
};

// Re-send the display settings without switching it off (DISPLAY_SETTINGS_REFRESH_MS).
static void displayRefreshSettings() {
  u8x8_cad_SendSequence(u8g2.getU8x8(), SH1107_SETTINGS_SEQ);
}

static void displayBegin() {
  // SH1107 modules ship at 0x3C or 0x3D: use whichever answers.
  // (Wire was started in setup() / by the bus recovery, with I2C_CLOCK_HZ.)
  uint8_t addr = 0x3C;
  Wire.beginTransmission(0x3C);
  if (Wire.endTransmission() != 0) {
    Wire.beginTransmission(0x3D);
    if (Wire.endTransmission() == 0) addr = 0x3D;
  }
  s_dispAddr = addr;
  u8g2.setI2CAddress(addr * 2);   // U8g2 uses the 8-bit address
  u8g2.setBusClock(I2C_WIRE_CLOCK_HZ); // user_config.h I2C_CLOCK_HZ (R4: rounded, i2c_lite.h)
  u8g2.begin();
  Serial.print(F("[DISPLAY] SH1107 128x128 UI initialized at 0x"));
  Serial.println(addr, HEX);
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

// Sample the buttons and queue their events (popped in uiTick). Also called
// while a frame is being sent (uiInputService), so a short tap during a long
// display transfer is not missed.
static void uiInputStep(unsigned long now) {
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
}

static bool uiInputAnyHeld() {
  return s_plus.in.stable || s_minus.in.stable || s_sel.stable;
}

static unsigned long uiInputSelectHeldMs(unsigned long now) {
  if (s_suppress || !s_sel.stable || s_selLongFired) return 0;
  return now - s_selPressedAt;
}

// How long [-] has been held (0 if not held, pressed together with [+], or already fired).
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
  MI_CAL_AIR_LIMIT,
  MI_SENSORS,
  MI_BACK,
  MI_COUNT
};

static unsigned long s_splashStart = 0;
static bool s_splashDone = false;
static MenuItem s_editItem = MI_TARGET_HUM;
static int s_editValue = 0;
static uint8_t s_calMode = TUNE_OUTLET; // confirm screen: TUNE_OUTLET, TUNE_BOX, TUNE_AIR_LIMIT

static const char* s_toastText = nullptr;
static unsigned long s_toastUntil = 0;

static bool s_blanked = false;
static bool s_dirty = true;
static unsigned long s_lastDraw = 0;
static unsigned long s_lastPoll = 0;

// Button sampling every 10 ms: from uiTick, and between the rows of a frame
// that is being sent to the display (ui_refresh.h). At 100 kHz a full SH1107
// frame takes ~200 ms; a tap that started and ended inside it was lost.
void uiInputService() {
  unsigned long now = millis();
  if (now - s_lastPoll >= 10) {
    s_lastPoll = now;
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
    case MI_MAX_TEMP:    return "Max air temp";
    case MI_TIMER:       return "Timer";
    case MI_CAL_HEATER:    return "Autocal. heater";
    case MI_CAL_BOX:       return "Autocal. box";
    case MI_CAL_AIR_LIMIT: return "Autocal. air limit";
    case MI_SENSORS:     return "Info";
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
    case MI_MAX_TEMP:    return (int)lroundf(maxAirTemp);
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
    case MI_CAL_HEATER:    snprintf(buf, len, "%s", heaterOutletCalibrated() ? "done" : "default"); break;
    case MI_CAL_BOX:       snprintf(buf, len, "%s", heaterBoxCalibrated() ? "done" : "default"); break;
    case MI_CAL_AIR_LIMIT: if (heaterAirLimitCalibrated()) snprintf(buf, len, "%u %s", heaterAirLimitC(), DEG_C); else snprintf(buf, len, "none-50C"); break;
    default:             buf[0] = '\0'; break;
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
    case MI_MAX_TEMP:    maxAirTemp = (float)s_editValue; break;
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
// SCREENS AND MENU STATE (SH1107: icon grid + sub-menus)
// ============================================================================
enum Screen : uint8_t { SCR_SPLASH, SCR_MAIN, SCR_GRID, SCR_SUB, SCR_EDIT, SCR_SENSORS, SCR_CONFIRM_CAL };

// Settings modules on the icon grid (3 x 2)
enum Module : uint8_t { MOD_MODE = 0, MOD_TARGETS, MOD_TIMER, MOD_CALIB, MOD_DIAG, MOD_EXIT, MOD_COUNT };

// Sub-menus opened from a module
enum SubMenu : uint8_t { SUB_TARGETS, SUB_CALIB };

static Screen s_screen = SCR_SPLASH;
static uint8_t s_gridCursor = 0;
static SubMenu s_sub = SUB_TARGETS;
static uint8_t s_subCursor = 0;
static Screen s_editReturn = SCR_GRID;     // where an editor goes back to

static const char* moduleLabel(uint8_t m) {
  switch (m) {
    case MOD_MODE:    return "MODE";
    case MOD_TARGETS: return "TARGET";
    case MOD_TIMER:   return "TIMER";
    case MOD_CALIB:   return "CALIB";
    case MOD_DIAG:    return "INFO";
    default:          return "EXIT";
  }
}

// Items of the open sub-menu; returns count.
static uint8_t subItems(MenuItem* out) {
  uint8_t n = 0;
  if (s_sub == SUB_TARGETS) {
    if (itemVisible(MI_TARGET_HUM))  out[n++] = MI_TARGET_HUM;
    if (itemVisible(MI_TARGET_TEMP)) out[n++] = MI_TARGET_TEMP;
    out[n++] = MI_MAX_TEMP;
  } else {
    out[n++] = MI_CAL_HEATER;
    out[n++] = MI_CAL_BOX;
    out[n++] = MI_CAL_AIR_LIMIT;
  }
  out[n++] = MI_BACK;
  return n;
}

// ============================================================================
// DRAWING PRIMITIVES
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

// Title left, small info right, line underneath.
static void drawHeader(const char* title, const char* right = nullptr) {
  u8g2.setFont(F_HEAD);
  u8g2.drawStr(3, 11, title);
  if (right) {
    u8g2.setFont(F_FOOT);
    drawRight(right, W - 3, 11);
  }
  u8g2.drawHLine(0, HEAD_LINE_Y, W);
}

// Footer line with a hint left and a (bold) action right.
static void drawFooter(const char* left, const char* right) {
  u8g2.drawHLine(0, FOOT_LINE_Y, W);
  u8g2.setFont(F_FOOT);
  if (left) u8g2.drawStr(3, FOOT_TEXT_Y, left);
  if (right) {
    int x = W - 3 - u8g2.getStrWidth(right);
    u8g2.drawStr(x, FOOT_TEXT_Y, right);
    u8g2.drawStr(x + 1, FOOT_TEXT_Y, right);   // fake bold
  }
}

static void drawBar(int x, int y, int w, int h, uint8_t percent) {
  u8g2.drawRFrame(x, y, w, h, 1);
  int fill = ((w - 2) * (int)imin(percent, 100)) / 100;
  if (fill > 0) u8g2.drawBox(x + 1, y + 1, fill, h - 2);
}

// Big number with its unit to the right (top aligned), centred as a group in
// [x0, x0+w). unitFont: F_MED by default; IDLE / ON use bigger unit fonts.
static void drawBigValue(const char* num, const char* unit, int x0, int w, int y, const uint8_t* font,
                         const uint8_t* unitFont = F_MED) {
  u8g2.setFont(font);
  int wn = u8g2.getStrWidth(num);
  int hn = u8g2.getAscent();
  u8g2.setFont(unitFont);
  int wu = u8g2.getStrWidth(unit);
  int hu = u8g2.getAscent();
  int x = x0 + (w - (wn + 3 + wu)) / 2;
  u8g2.setFont(font);
  u8g2.drawStr(x, y, num);
  u8g2.setFont(unitFont);
  u8g2.drawStr(x + wn + 3, y - hn + hu, unit);
}

static void drawInfinity(int cx, int cy) {
  u8g2.drawCircle(cx - 4, cy, 3);
  u8g2.drawCircle(cx + 4, cy, 3);
}

static void drawUpArrow(int cx, int y)   { u8g2.drawTriangle(cx - 7, y + 7, cx + 7, y + 7, cx, y); }
static void drawDownArrow(int cx, int y) { u8g2.drawTriangle(cx - 7, y, cx + 7, y, cx, y + 7); }

static void drawClockIcon(int cx, int cy, int r) {
  u8g2.drawCircle(cx, cy, r);
  u8g2.drawLine(cx, cy, cx, cy - r + 3);
  u8g2.drawLine(cx, cy, cx + r - 4, cy);
}

// Word-wrap text (centred lines), starting at baseline y. Returns the next baseline.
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
    if (line[0] && u8g2.getStrWidth(cand) > W - 8) {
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

// Footer replaced by a hold-to-start/stop progress bar.
static void drawHoldProgress(const char* label, unsigned long heldMs, unsigned long fullMs = UI_SELECT_LONG_MS) {
  u8g2.drawHLine(0, FOOT_LINE_Y, W);
  u8g2.setFont(F_FOOT);
  u8g2.drawStr(3, FOOT_TEXT_Y, label);
  uint8_t p = (uint8_t)imin(100L, (long)(heldMs * 100UL / fullMs));
  drawBar(34, FOOT_LINE_Y + 4, W - 37, 8, p);
}

// ---- Module icons (about 22 x 22, centred on cx, cy) -------------------------
// MODE tile: icon follows the active drying mode.
static void iconThermometer(int cx, int cy) {     // Temp-mode
  u8g2.drawRFrame(cx - 3, cy - 10, 7, 15, 3);     // stem
  u8g2.drawDisc(cx, cy + 5, 5);                   // bulb
  u8g2.drawBox(cx - 1, cy - 4, 3, 6);             // mercury
  u8g2.drawHLine(cx + 5, cy - 8, 3);              // scale ticks
  u8g2.drawHLine(cx + 5, cy - 5, 2);
  u8g2.drawHLine(cx + 5, cy - 2, 3);
}
static void iconDroplet(int cx, int cy) {         // Hum-mode
  u8g2.drawDisc(cx, cy + 3, 6);
  u8g2.drawTriangle(cx - 6, cy + 3, cx + 6, cy + 3, cx, cy - 10);
  u8g2.drawTriangle(cx - 5, cy + 1, cx + 5, cy + 1, cx, cy - 10);
}
static void iconMode(int cx, int cy) {
  if (currentDryMode == DRY_MODE_TARGET_TEMP) iconThermometer(cx, cy);
  else iconDroplet(cx, cy);
}
static void iconTarget(int cx, int cy) {          // bullseye
  u8g2.drawCircle(cx, cy, 8);
  u8g2.drawDisc(cx, cy, 3);
}
static void iconTimer(int cx, int cy) {           // clock
  u8g2.drawCircle(cx, cy, 8);
  u8g2.drawCircle(cx, cy, 7);
  u8g2.drawLine(cx, cy, cx, cy - 5);
  u8g2.drawLine(cx, cy, cx + 4, cy + 2);
}
static void iconCalib(int cx, int cy) {           // three sliders
  const int xs[3] = { cx - 7, cx, cx + 7 };
  const int ks[3] = { cy + 3, cy - 4, cy + 5 };
  for (uint8_t i = 0; i < 3; i++) {
    u8g2.drawVLine(xs[i], cy - 8, 17);
    u8g2.drawBox(xs[i] - 2, ks[i] - 2, 5, 4);
  }
}
static void iconDiag(int cx, int cy) {            // "i" in a circle (Info)
  u8g2.drawCircle(cx, cy, 9);
  u8g2.drawCircle(cx, cy, 8);
  u8g2.drawBox(cx - 1, cy - 6, 3, 3);              // dot
  u8g2.drawBox(cx - 1, cy - 1, 3, 7);              // stem
}
static void iconExit(int cx, int cy) {            // return arrow
  u8g2.drawTriangle(cx - 9, cy + 4, cx - 3, cy - 2, cx - 3, cy + 10);
  u8g2.drawBox(cx - 3, cy + 2, 10, 3);
  u8g2.drawBox(cx + 5, cy - 7, 3, 12);
  u8g2.drawBox(cx - 1, cy - 7, 8, 3);
}

// ============================================================================
// SCREENS
// ============================================================================
static void drawSplash() {
  u8g2.drawRFrame(0, 0, W, H, 6);
  u8g2.setFont(F_MED);
  drawCentered("VOXEL3D", 34);
  u8g2.setFont(F_SPLASH);
  drawCentered("SemiSMART", 62);
  u8g2.drawHLine(24, 70, W - 48);
  u8g2.setFont(F_MED);
  drawCentered("Filament dryer", 88);
  u8g2.setFont(F_SMALL);
  drawCentered("v" FIRMWARE_VERSION " " FIRMWARE_BUILD, 112);
}

static void drawSelfTest() {
  drawHeader("SELF-TEST");
  u8g2.setFont(F_MED);
  drawCentered("Fan + heater check", 34);
  char buf[8];
  snprintf(buf, sizeof(buf), "%lu", getBootTestRemainingSeconds(s_bootTestStart));
  drawBigValue(buf, "s", 0, W, 82, F_HUGE);
  drawFooter("Please wait", nullptr);
}

static void drawFault() {
  drawHeader("FAULT", getThermalSecurityStateString());
  u8g2.setFont(F_MED);
  int y = drawWrapped(faultText(), 34, 12);
  u8g2.drawHLine(16, y - 6, W - 32);
  drawCentered("Heater OFF", y + 8);
  drawCentered("Fan 100%", y + 20);
  drawFooter("Auto-resets when safe", nullptr);
}

static void drawIdle(unsigned long now) {
  const char* note = tuneResultText();
  if (!note[0]) note = dryCycleFinished ? "CYCLE DONE" : (currentDryMode == DRY_MODE_TARGET_HUM ? "HUM-MODE" : "TEMP-MODE");
  drawHeader("IDLE", note);

  float t, h; bool ok;
  readClimate(t, h, ok);
  char buf[24];

  u8g2.setFont(F_SMALL);
  u8g2.drawStr(4, 26, "BOX TEMP");
  if (ok) snprintf(buf, sizeof(buf), "%.1f", t); else snprintf(buf, sizeof(buf), "--.-");
  drawBigValue(buf, DEG_C, 0, W, 54, F_BIG, F_UNIT_L);

  u8g2.drawHLine(8, 61, W - 16);
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(4, 72, "HUMIDITY");
  if (ok) snprintf(buf, sizeof(buf), "%.0f", h); else snprintf(buf, sizeof(buf), "--");
  drawBigValue(buf, "%", 0, W, 100, F_BIG, F_UNIT_L);

  // Outlet air + what a start would aim for
  u8g2.setFont(F_SMALL);
  float ntc = readNTC();
  if (ntc > -100) snprintf(buf, sizeof(buf), "Air %d%s", (int)lroundf(ntc), DEG_C); else snprintf(buf, sizeof(buf), "Air --");
  u8g2.drawStr(4, 110, buf);
  if (currentDryMode == DRY_MODE_TARGET_HUM) snprintf(buf, sizeof(buf), "Target <%d%%", (int)lroundf(targetHumidity));
  else snprintf(buf, sizeof(buf), "Target %d%s", (int)lroundf(targetTemp), DEG_C);
  drawRight(buf, W - 4, 110);

  unsigned long held = uiInputSelectHeldMs(now);
  unsigned long menuHeld = uiInputMinusHeldMs(now);
  if (menuHeld > MENU_HOLD_SHOW_MS) drawHoldProgress("MENU", menuHeld, UI_MINUS_LONG_MS);
  else if (held > 150) drawHoldProgress("START", held);
  else drawFooter("- 2s: MENU", "SEL 3s: START");
}

static void drawOn(unsigned long now) {
  drawHeader("ON", currentDryMode == DRY_MODE_TARGET_HUM ? "HUM-MODE" : "TEMP-MODE");
  char buf[24];

  // Remaining time + outlet air
  drawClockIcon(9, 25, 6);
  long rem = getDryRemainingSeconds();
  u8g2.setFont(F_MED);
  if (rem < 0) {
    drawInfinity(28, 25);
  } else {
    snprintf(buf, sizeof(buf), "%ld:%02ld:%02ld", rem / 3600L, (rem / 60L) % 60L, rem % 60L);
    u8g2.drawStr(19, 29, buf);
  }
  float ntc = readNTC();
  if (ntc > -100) snprintf(buf, sizeof(buf), "AIR %d%s", (int)lroundf(ntc), DEG_C); else snprintf(buf, sizeof(buf), "AIR --");
  drawRight(buf, W - 3, 29);
  u8g2.drawHLine(0, 34, W);

  // Box temperature | humidity, current vs target
  float t, h; bool ok;
  readClimate(t, h, ok);
  const int half = W / 2;
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(4, 44, "TEMP");
  u8g2.drawStr(half + 4, 44, "HUM");
  u8g2.drawVLine(half, 37, 44);
  if (ok) snprintf(buf, sizeof(buf), "%.1f", t); else snprintf(buf, sizeof(buf), "--.-");
  drawBigValue(buf, DEG_C, 0, half, 68, F_MIDBIG, F_UNIT_M);
  if (ok) snprintf(buf, sizeof(buf), "%.0f", h); else snprintf(buf, sizeof(buf), "--");
  drawBigValue(buf, "%", half, half, 68, F_MIDBIG, F_UNIT_M);
  u8g2.setFont(F_SMALL);
  if (currentDryMode == DRY_MODE_TARGET_TEMP) snprintf(buf, sizeof(buf), "set %d%s", (int)lroundf(targetTemp), DEG_C);
  else                                         snprintf(buf, sizeof(buf), "air <%d%s", (int)lroundf(maxAirTemp), DEG_C);
  drawCenteredIn(buf, 0, half, 78);
  if (currentDryMode == DRY_MODE_TARGET_HUM) snprintf(buf, sizeof(buf), "target <%d%%", (int)lroundf(targetHumidity));
  else snprintf(buf, sizeof(buf), "--");
  drawCenteredIn(buf, half, half, 78);
  u8g2.drawHLine(0, 82, W);

  // Fan / heater PWM
  uint8_t fp = pct(fanPwmOut), hp = pct(heaterPwmOut);
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(4, 95, "FAN");
  drawBar(30, 88, 70, 8, fp);
  snprintf(buf, sizeof(buf), "%u%%", fp);
  drawRight(buf, W - 3, 95);
  if (heaterOutletLimiting() || heaterOutletCutActive()) {
    u8g2.drawRBox(1, 101, 25, 10, 2);       // outlet air at its limit: heater held back
    u8g2.setDrawColor(0);
    u8g2.drawStr(6, 109, "LIM");
    u8g2.setDrawColor(1);
  } else {
    u8g2.drawStr(4, 109, "HEAT");
  }
  drawBar(30, 102, 70, 8, hp);
  snprintf(buf, sizeof(buf), "%u%%", hp);
  drawRight(buf, W - 3, 109);

  unsigned long held = uiInputSelectHeldMs(now);
  unsigned long menuHeld = uiInputMinusHeldMs(now);
  if (menuHeld > MENU_HOLD_SHOW_MS) drawHoldProgress("MENU", menuHeld, UI_MINUS_LONG_MS);
  else if (held > 150) drawHoldProgress("STOP", held);
  else drawFooter("- 2s: MENU", "SEL 3s: STOP");
}

// ---- Settings: icon grid -------------------------------------------------------
static void drawTile(uint8_t m, int x, int y, int w, int h, bool sel) {
  char val[12] = "";
  switch (m) {
    case MOD_MODE:    snprintf(val, sizeof(val), "%s", currentDryMode == DRY_MODE_TARGET_HUM ? "HUM" : "TEMP"); break;
    case MOD_TARGETS:
      if (currentDryMode == DRY_MODE_TARGET_HUM) snprintf(val, sizeof(val), "<%d%%", (int)lroundf(targetHumidity));
      else snprintf(val, sizeof(val), "%d%s", (int)lroundf(targetTemp), DEG_C);
      break;
    case MOD_TIMER: {
      uint16_t t = settingsTimerMinutes();
      if (t == SET_TIMER_INDEFINITE) snprintf(val, sizeof(val), "no limit");
      else snprintf(val, sizeof(val), "%u:%02uh", t / 60, t % 60);
      break;
    }
    case MOD_CALIB: {
      uint8_t n = (heaterOutletCalibrated() ? 1 : 0) + (heaterBoxCalibrated() ? 1 : 0) + (heaterAirLimitCalibrated() ? 1 : 0);
      snprintf(val, sizeof(val), "%u/3", n);
      break;
    }
    default: break;
  }

  if (sel) {
    // Selected tile: solid white with black content
    u8g2.drawRBox(x, y, w, h, 4);
    u8g2.setDrawColor(0);
  } else {
    u8g2.drawRFrame(x, y, w, h, 4);
  }
  u8g2.setFont(F_SMALL);
  drawCenteredIn(moduleLabel(m), x, w, y + 11);
  if (!sel) u8g2.drawHLine(x + 6, y + 14, w - 12);

  int cx = x + w / 2, cy = y + 26;
  switch (m) {
    case MOD_MODE:    iconMode(cx, cy); break;
    case MOD_TARGETS: iconTarget(cx, cy); break;
    case MOD_TIMER:   iconTimer(cx, cy); break;
    case MOD_CALIB:   iconCalib(cx, cy); break;
    case MOD_DIAG:    iconDiag(cx, cy); break;
    default:          iconExit(cx, cy); break;
  }
  if (val[0]) {
    u8g2.setFont(F_SMALL);
    drawCenteredIn(val, x, w, y + h - 3);
  }
  u8g2.setDrawColor(1);
}

static void drawGrid() {
  drawHeader("SETTINGS", "6 MODULES");
  const int tw = 40, th = 47, gx = 2, gy = 2, x0 = 2, y0 = 18;
  for (uint8_t m = 0; m < MOD_COUNT; m++) {
    int c = m % 3, r = m / 3;
    drawTile(m, x0 + c * (tw + gx), y0 + r * (th + gy), tw, th, m == s_gridCursor);
  }
  drawFooter("[+/-] NAV", "[SEL] OPEN");
}

// ---- Settings: sub-menu list ---------------------------------------------------
static void drawSub() {
  drawHeader(s_sub == SUB_TARGETS ? "TARGETS" : "CALIBRATE", s_sub == SUB_TARGETS
             ? (currentDryMode == DRY_MODE_TARGET_HUM ? "HUM-MODE" : "TEMP-MODE") : nullptr);
  MenuItem items[4];
  uint8_t n = subItems(items);
  char val[16];
  const int top = 20, rowH = 18;
  for (uint8_t i = 0; i < n; i++) {
    int y = top + i * rowH;
    bool sel = (i == s_subCursor);
    if (sel) {
      // Selected row: solid bar with a pointer
      u8g2.drawRBox(1, y, W - 2, rowH - 2, 3);
      u8g2.setDrawColor(0);
      u8g2.drawTriangle(4, y + 3, 4, y + 12, 9, y + 7);
    } else {
      for (int x = 4; x < W - 4; x += 2) u8g2.drawPixel(x, y + rowH - 2);
    }
    u8g2.setFont(F_MED);
    const char* label = itemLabel(items[i]);
    if (items[i] == MI_CAL_HEATER) label = "Heater";
    else if (items[i] == MI_CAL_BOX) label = "Box";
    else if (items[i] == MI_CAL_AIR_LIMIT) label = "Air limit";
    u8g2.drawStr(13, y + 12, label);
    itemValueText(items[i], val, sizeof(val));
    drawRight(val, W - 7, y + 12);
    u8g2.setDrawColor(1);
  }
  if (s_sub == SUB_CALIB) {
    u8g2.setFont(F_SMALL);
    drawCentered("Run heater first,", 96);
    drawCentered("then box. Empty box.", 106);
  }
  drawFooter("[+/-] MOVE", "[SEL] OPEN");
}

// ---- Value editor -------------------------------------------------------------------
static void drawEdit() {
  int lo, hi, step;
  editRange(s_editItem, lo, hi, step);
  char buf[20], range[20];
  if (s_editItem == MI_TIMER) {
    snprintf(range, sizeof(range), "%s", currentDryMode == DRY_MODE_TARGET_TEMP ? "0:30-8:00" : "0:30-24h, inf.");
  } else {
    snprintf(range, sizeof(range), "%d-%d", lo, hi);
  }
  drawHeader(itemLabel(s_editItem), range);

  // Arrows line up with the vertically stacked [+] / [-] buttons.
  bool canUp = s_editValue < hi, canDown = s_editValue > lo;
  u8g2.setFont(F_SMALL);
  if (canUp) drawUpArrow(W / 2, 24); else drawCentered("MAX", 31);

  const int valY = 76;
  switch (s_editItem) {
    case MI_TARGET_HUM:
      snprintf(buf, sizeof(buf), "%d", s_editValue);
      drawBigValue(buf, "%", 0, W, valY, F_HUGE);
      break;
    case MI_TARGET_TEMP:
    case MI_MAX_TEMP:
      snprintf(buf, sizeof(buf), "%d", s_editValue);
      drawBigValue(buf, DEG_C, 0, W, valY, F_HUGE);
      break;
    case MI_TIMER:
      if (s_editValue == SET_TIMER_INDEFINITE) {
        u8g2.setFont(F_SPLASH);
        drawCentered("Indefinite", valY - 8);
      } else {
        snprintf(buf, sizeof(buf), "%d:%02d", s_editValue / 60, s_editValue % 60);
        drawBigValue(buf, "h", 0, W, valY, F_HUGE);
      }
      break;
    default: break;
  }

  u8g2.setFont(F_SMALL);
  if (canDown) drawDownArrow(W / 2, 86); else drawCentered("MIN", 93);
  u8g2.setFont(F_SMALL);
  if (s_editItem == MI_TIMER) drawCentered("steps of 30 min", 107);
  drawFooter("3s: CANCEL", "SEL: SAVE");
}

// ---- Info (sensor readings, outputs, calibration) ---------------------------
static void drawSensors() {
  drawHeader("INFO");
  sensors_event_t hum, temp;
  bool shtOk = sht4ReadValid(&hum, &temp) && !isnan(temp.temperature);
  float ntc = readNTC();
  char buf[24];

  for (uint8_t i = 0; i < 6; i++) {
    int y = 27 + i * 12;
    u8g2.setFont(F_MED);
    switch (i) {
      case 0: u8g2.drawStr(3, y, "NTC air out");
              if (sensorErrorFlags & (ERR_NTC_DISCONNECT | ERR_NTC_SHORT)) snprintf(buf, sizeof(buf), "ERR");
              else snprintf(buf, sizeof(buf), "%.1f %s", ntc, DEG_C);
              break;
      case 1: u8g2.drawStr(3, y, "SHT40 temp");
              if (shtOk) snprintf(buf, sizeof(buf), "%.1f %s", temp.temperature, DEG_C); else snprintf(buf, sizeof(buf), "ERR");
              break;
      case 2: u8g2.drawStr(3, y, "SHT40 hum");
              if (shtOk) snprintf(buf, sizeof(buf), "%.1f %%", hum.relative_humidity); else snprintf(buf, sizeof(buf), "ERR");
              break;
      case 3: u8g2.drawStr(3, y, "Fan PWM");
              snprintf(buf, sizeof(buf), "%u%% (%u)", pct(fanPwmOut), fanPwmOut);
              break;
      case 4: u8g2.drawStr(3, y, "Heater PWM");
              snprintf(buf, sizeof(buf), "%u%% (%u)", pct(heaterPwmOut), heaterPwmOut);
              break;
      default: u8g2.drawStr(3, y, "Calib.");
              snprintf(buf, sizeof(buf), "H:%s B:%s", heaterOutletCalibrated() ? "yes" : "no", heaterBoxCalibrated() ? "yes" : "no");
              break;
    }
    drawRight(buf, W - 3, y);
    if (i < 5) {
      for (int x = 0; x < W; x += 2) u8g2.drawPixel(x, y + 3);   // dotted divider
    }
  }
  drawFooter(nullptr, "[SEL] BACK");
}

// ---- Calibration ---------------------------------------------------------------------
static void drawConfirmCal() {
  drawHeader(s_calMode == TUNE_BOX ? "AUTOCAL. BOX" : (s_calMode == TUNE_AIR_LIMIT ? "AUTOCAL. AIR" : "AUTOCAL. HEATER"));
  char buf[32];
  u8g2.setFont(F_MED);
  if (s_calMode == TUNE_OUTLET) {
    drawCentered("Tunes outlet air", 34);
    snprintf(buf, sizeof(buf), "loop: NTC, max %d%s", (int)lroundf(maxAirTemp), DEG_C);
    drawCentered(buf, 47);
  } else if (s_calMode == TUNE_BOX) {
    drawCentered("Tunes box temp.", 34);
    drawCentered(heaterOutletCalibrated() ? "loop (SHT40)." : "Do heater cal first!", 47);
  } else {
    drawCentered("Finds max air limit", 34);
    drawCentered("before thermal cut.", 47);
  }
  drawCentered("Use an empty,", 66);
  drawCentered("closed box.", 79);
  u8g2.setFont(F_HEAD);
  drawCentered(s_calMode == TUNE_BOX ? "~30-120 min" : (s_calMode == TUNE_AIR_LIMIT ? "~60-120 min" : "~5-20 min"), 102);
  drawFooter("3s: CANCEL", "SEL: START");
}

static void drawCalibrating(unsigned long now) {
  TuneState ts = tuneState();
  drawHeader("CALIBRATING", ts == TUNE_OUTLET ? "HEATER" : (ts == TUNE_AIR_LIMIT ? "AIR" : "BOX"));
  char buf[28];
  u8g2.setFont(F_SMALL);
  float sp = tuneRelaySetpoint();
  if (ts == TUNE_AIR_LIMIT && sp <= 0.0f) snprintf(buf, sizeof(buf), "Finding cut-out...");
  else if (ts == TUNE_AIR_LIMIT) snprintf(buf, sizeof(buf), "Hold at %.1f%s", sp, DEG_C);
  else snprintf(buf, sizeof(buf), "Test at %.1f%s", sp, DEG_C);
  u8g2.drawStr(3, 28, buf);
  if (ts == TUNE_AIR_LIMIT && sp > 0.0f) snprintf(buf, sizeof(buf), "15 min check");
  else snprintf(buf, sizeof(buf), "%s %u/%u", ts == TUNE_AIR_LIMIT ? "cut" : "cycle", tuneCycle(), tuneCyclesNeeded());
  drawRight(buf, W - 3, 28);

  float t, h; bool ok;
  readClimate(t, h, ok);
  float ntc = readNTC();
  const int half = W / 2;
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(4, 44, "AIR OUT");
  u8g2.drawStr(half + 4, 44, "BOX");
  u8g2.drawVLine(half, 36, 36);
  if (ntc > -100) snprintf(buf, sizeof(buf), "%.1f", ntc); else snprintf(buf, sizeof(buf), "--.-");
  drawBigValue(buf, DEG_C, 0, half, 68, F_MIDBIG);
  if (ok) snprintf(buf, sizeof(buf), "%.1f", t); else snprintf(buf, sizeof(buf), "--.-");
  drawBigValue(buf, DEG_C, half, half, 68, F_MIDBIG);
  u8g2.drawHLine(0, 76, W);

  uint8_t hp = pct(heaterPwmOut);
  u8g2.setFont(F_SMALL);
  u8g2.drawStr(4, 91, "HEAT");
  drawBar(30, 84, 70, 8, hp);
  snprintf(buf, sizeof(buf), "%u%%", hp);
  drawRight(buf, W - 3, 91);
  unsigned long s = tunePhaseElapsedS();
  snprintf(buf, sizeof(buf), "Elapsed %lu:%02lu", s / 60UL, s % 60UL);
  u8g2.drawStr(4, 106, buf);

  unsigned long held = uiInputSelectHeldMs(now);
  unsigned long menuHeld = uiInputMinusHeldMs(now);
  if (menuHeld > MENU_HOLD_SHOW_MS) drawHoldProgress("MENU", menuHeld, UI_MINUS_LONG_MS);
  else if (held > 150) drawHoldProgress("STOP", held);
  else drawFooter("- 2s: MENU", "SEL 3s: STOP");
}

static void drawToast() {
  u8g2.setFont(F_HEAD);
  int w = u8g2.getStrWidth(s_toastText) + 16;
  if (w > W - 4) w = W - 4;
  int x = (W - w) / 2, y = 52;
  u8g2.setDrawColor(0);
  u8g2.drawBox(x - 3, y - 3, w + 6, 24);
  u8g2.setDrawColor(1);
  u8g2.drawRBox(x, y, w, 18, 4);
  u8g2.setDrawColor(0);
  drawCentered(s_toastText, y + 13);
  u8g2.setDrawColor(1);
}

static void drawFrame(unsigned long now) {
  u8g2.setFontMode(1);
  u8g2.setDrawColor(1);
  switch (s_screen) {
    case SCR_SPLASH:      drawSplash(); break;
    case SCR_GRID:        drawGrid(); break;
    case SCR_SUB:         drawSub(); break;
    case SCR_EDIT:        drawEdit(); break;
    case SCR_SENSORS:     drawSensors(); break;
    case SCR_CONFIRM_CAL: drawConfirmCal(); break;
    case SCR_MAIN:
    default:
      if (faultActive())           drawFault();
      else if (isBootTestActive()) drawSelfTest();
      else if (tuneActive())       drawCalibrating(now);
      else if (systemOn())         drawOn(now);
      else                         drawIdle(now);
      break;
  }
  if (s_toastText && (long)(s_toastUntil - now) > 0) drawToast();
}

// ============================================================================
// NAVIGATION (SH1107)
//   + / -          previous / next tile or row
//   SELECT         open / confirm
//   EXIT / Back    back one level (grid -> main screen)
// ============================================================================
static void goMain() {
  s_screen = SCR_MAIN;
  s_dirty = true;
}

static bool screenTimesOut() {
  return s_screen == SCR_GRID || s_screen == SCR_SUB || s_screen == SCR_EDIT || s_screen == SCR_CONFIRM_CAL ||
         (UI_SENSOR_INFO_TIMEOUT && s_screen == SCR_SENSORS);
}

static void openGrid() {
  s_screen = SCR_GRID;
  s_dirty = true;
}

static void openSub(SubMenu sub) {
  s_sub = sub;
  s_subCursor = 0;
  s_screen = SCR_SUB;
}

static void handleGrid(UiEvent ev, unsigned long now) {
  switch (ev) {
    case EV_PLUS:         s_gridCursor = (s_gridCursor == 0) ? MOD_COUNT - 1 : s_gridCursor - 1; break;
    case EV_MINUS:        s_gridCursor = (s_gridCursor + 1 >= MOD_COUNT) ? 0 : s_gridCursor + 1; break;
    case EV_PLUS_REPEAT:  if (s_gridCursor > 0) s_gridCursor--; break;
    case EV_MINUS_REPEAT: if (s_gridCursor + 1 < MOD_COUNT) s_gridCursor++; break;
    case EV_SELECT:
      switch (s_gridCursor) {
        case MOD_MODE:    toggleDryMode(); break;
        case MOD_TARGETS: openSub(SUB_TARGETS); break;
        case MOD_TIMER:   editBegin(MI_TIMER); s_editReturn = SCR_GRID; s_screen = SCR_EDIT; break;
        case MOD_CALIB:   openSub(SUB_CALIB); break;
        case MOD_DIAG:    s_screen = SCR_SENSORS; break;
        default:          goMain(); return;
      }
      break;
    default: return;
  }
  (void)now;
  s_dirty = true;
}

static void handleSub(UiEvent ev, unsigned long now) {
  MenuItem items[4];
  uint8_t n = subItems(items);
  switch (ev) {
    case EV_PLUS:         s_subCursor = (s_subCursor == 0) ? n - 1 : s_subCursor - 1; break;
    case EV_MINUS:        s_subCursor = (s_subCursor + 1 >= n) ? 0 : s_subCursor + 1; break;
    case EV_PLUS_REPEAT:  if (s_subCursor > 0) s_subCursor--; break;
    case EV_MINUS_REPEAT: if (s_subCursor + 1 < n) s_subCursor++; break;
    case EV_SELECT: {
      MenuItem it = items[s_subCursor];
      switch (it) {
        case MI_TARGET_HUM:
        case MI_TARGET_TEMP:
        case MI_MAX_TEMP:
          editBegin(it);
          s_editReturn = SCR_SUB;
          s_screen = SCR_EDIT;
          break;
        case MI_CAL_HEATER:
        case MI_CAL_BOX:
        case MI_CAL_AIR_LIMIT:
          if (systemOn()) toast("Stop first", now);
          else { s_calMode = (it == MI_CAL_BOX) ? TUNE_BOX : (it == MI_CAL_AIR_LIMIT ? TUNE_AIR_LIMIT : TUNE_OUTLET); s_screen = SCR_CONFIRM_CAL; }
          break;
        default: s_screen = SCR_GRID; break;   // Back
      }
      break;
    }
    default: return;
  }
  s_dirty = true;
}

static void handleEdit(UiEvent ev, unsigned long now) {
  switch (ev) {
    case EV_PLUS:
    case EV_PLUS_REPEAT:   editStep(true); break;
    case EV_MINUS:
    case EV_MINUS_REPEAT:  editStep(false); break;
    case EV_SELECT:        editCommit(now); s_screen = s_editReturn; break;
    default: return;
  }
  s_dirty = true;
}

static void handleEvent(UiEvent ev, unsigned long now) {
  switch (s_screen) {
    case SCR_MAIN:
      if (ev == EV_MINUS_LONG) { openGrid(); uiInputSuppressUntilRelease(); }
      else if (ev == EV_SELECT_LONG) mainLongPress(now);
      else if (ev == EV_SELECT) toast("Hold 3 s", now);
      break;
    case SCR_GRID: handleGrid(ev, now); break;
    case SCR_SUB:  handleSub(ev, now); break;
    case SCR_EDIT: handleEdit(ev, now); break;
    case SCR_SENSORS:
      if (ev == EV_SELECT) { s_screen = SCR_GRID; s_dirty = true; }
      break;
    case SCR_CONFIRM_CAL:
      if (ev == EV_SELECT) {
        if (startCalibration(s_calMode)) goMain();
        else { toast("Not possible", now); s_screen = SCR_SUB; s_dirty = true; }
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
  u8g2.clearBuffer();
  if (!s_blanked) drawFrame(now);
  uiSendChangedRows(u8g2, s_fullRefresh);
  s_fullRefresh = false;
  // U8g2 does not report I2C errors, so check that the display still answers.
  // A failed transfer during this frame or a failed probe = display error: the
  // bus recovery in loop() then also initialises the display again.
  bool probeOk = liteI2cProbe(s_dispAddr);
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

  // ---- 3 s editor / confirm timeout: back one level, nothing saved ---------
  if (!uiInputAnyHeld() && (now - uiInputLastActivity()) >= UI_EDIT_TIMEOUT_MS) {
    if (s_screen == SCR_EDIT)        { s_screen = s_editReturn; s_dirty = true; }
    else if (s_screen == SCR_CONFIRM_CAL) { s_screen = SCR_SUB; s_dirty = true; }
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
  if (cutout && !s_wasCutout) toast("Thermal cut-out?", now);
  s_wasCutout = cutout;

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

#endif  // UI_SH1107_H
