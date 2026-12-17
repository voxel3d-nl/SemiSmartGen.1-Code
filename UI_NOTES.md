# SemiSMART OLED UI (landscape 128x64, 3 buttons)

## Controls
| Where | Input | Action |
|---|---|---|
| IDLE / ON | hold SELECT 3 s | start / stop drying (progress bar while holding) |
| IDLE / ON | hold - 2 s | open Settings |
| IDLE / ON | short SELECT | "Hold 3 s" hint |
| Settings | + / - | move up / down (hold to scroll) |
| Settings | SELECT | toggle mode, open an editor, Info, Back |
| Editor | + / - | change value (hold = auto-repeat, faster after 2 s) |
| Editor | SELECT | save (EEPROM) |
| Value editor / calibration confirm | 10 s no input | back to the menu, nothing saved (only SEL saves) |
| Any menu | 20 s no input | back to the active main screen (unsaved edit is discarded) |

Info stays open until SELECT (set `UI_SENSOR_INFO_TIMEOUT 1` in ui.h to time it out too).

## Settings
- Mode: Hum-mode / Temp-mode
- Target hum.: 15-60 %RH (only listed in Hum-mode)
- Target temp.: box (SHT40) temperature, 30 C - (safety trip `maxSafeChamberTemp` - 3 C) = 57 C
  (only listed in Temp-mode; `UI_HIDE_UNUSED_TARGET 0` shows both)
- Max air temp: hottest outlet air (NTC) the heater may blow in, both modes, 40 C - HEATER_OUTLET_MAX_C
  (Gen 1: 70 C, Gen 2: 80 C, see HARDWARE_GEN), default 61 C. In Temp-mode never less than
  Target temp + 8 C: raising the target (or switching to Temp-mode) raises it with it. The outlet is held 3 C below it; the heater switches off at it.
  (Before settings version 2 this was "Max. temp.", a box limit; an old stored value is not taken over.)
- Timer: 30 min steps. Hum-mode 0:30-24:00 or Indefinite; Temp-mode 0:30-8:00.
  Changing the timer while ON restarts the countdown from now.

## Control behaviour
- Temp-mode: PID on the box (SHT40) to Target temp until the timer ends; outlet air <= Max air temp.
- Hum-mode: heats as much as Max air temp allows (box capped at 57 C) while RH > target; heater rests once RH <= target and resumes at
  target + 3 %RH. Runs until the timer ends (or forever on Indefinite).
  `HUM_MODE_STOP_AT_TARGET 1` (control.h) ends the cycle at the target instead.
- Cycle end or user stop: 45 s cool-down fan, then idle. IDLE shows "Cycle done" after a finished cycle.
- Start is refused while a safety fault is active; the FAULT page replaces the main screen.

## Files
- New: `ui.cpp/.h` (screens + navigation), `ui_input.cpp/.h` (debounce, hold, repeat),
  `dryer_settings.cpp/.h` (limits + EEPROM at address 760).
- Removed: `display.cpp/.h`, `display_helpers.cpp/.h` (SH1107 support dropped; SSD1306 only).
- Changed: `control.cpp/.h` (button code removed; start/stop API; mode logic; PWM tracking),
  `semismart.ino`, `functions.h`, `config.h`, `user_config.h` (`DISPLAY_ROTATE_180`).

## Heater warm-up and pinout (update 2)
- Warm-up: the old PID gains (Kp 0.1, Ki 0.01) only reached full power after ~8 min of integrating.
  Now: full power until the chamber is within `HEATER_BOOST_BAND_C` (3 C) of the setpoint, then
  PID (Kp 15, Ki 0.3). Boost re-arms after a drop of 9 C (lid opened). All in user_config.h.
- Heater cap raised from 60 % to `HEATER_MAX_DUTY_PCT` 80 % (user_config.h). The 60 % was a
  fuse margin for the 8.3 A fuse: lower it again if the fuse or supply gives up.
- On boards without the web dashboard (Nano R4) the PID gains are no longer read from EEPROM.
- Pinout aligned with SemiSmart_Troubleshooting_V6: heater A7 -> D10, NTC A0 -> A7,
  NTC is 100k B3950 from 5V to A7 with 10k to GND (was treated as 10k to GND).
  Removed GATE1 (D14/A0) / GATE2 (D13) / HEATER_SIG (D9) definitions that the board doesn't use.

## Outlet air limit + Autocalibrate heater (update 3)
NTC = air coming out of the heater, SHT40 = box. Heater control is now two loops:
- Box loop (SHT40): PI on the box temperature -> heat demand (with full-power boost far below setpoint).
- Outlet loop (NTC): PI limiter that holds the outlet air at 57 C (HEATER_OUTLET_MAX_C - MARGIN).
  Heater = min(box demand, outlet limit). The box integrator freezes while the outlet loop limits.
- Hard limit at 60 C outlet air: heater forced off in setHeaterPWM (every code path, also the boot
  self-test and manual mode), released at 55 C. 75 C outlet raises a safety fault.
- "Heater not heating" check now uses the NTC: >= 80 % heater for 60 s while the outlet air is not
  5 C warmer than the box -> fault.
- (Outlet limits now follow the Max air temp setting, see Settings.)
- ON screen shows the outlet air temperature (AIR) and "LIM" when the outlet loop holds the heater back.

Settings > Autocal. heater (from IDLE, empty closed box):
1. Outlet loop: relay test on the NTC around 48 C (heater full / off), until 3 consistent cycles.
2. Box loop: relay test on the SHT40 around box+8 C (max 45 C), heat limited by the outlet loop.
PI gains via Tyreus-Luyben, saved to EEPROM (address 780) and loaded at boot. Hold SELECT 3 s to stop.
Timeouts: 20 min (phase 1), 180 min (phase 2). Progress and results are also printed on Serial.

## Split calibration (update 4)
Two separate menu items, each saves only its own loop (the 128x64 menu shows "done" / "no"):
- Autocal. heater: outlet-air (NTC) loop only, ~5-20 min.
- Autocal. box: box (SHT40) loop only, ~30-120 min, uses the current heater loop. Run heater first.
EEPROM keeps a flag per loop; data from the combined version loads as both calibrated.

## Outlet air limit 75 C (update 5)
HEATER_OUTLET_MAX_C = 75: outlet held at 72 C, hard cut at 75 C (release 70 C), safety fault at 90 C.
Autocal. heater relay point moves up with it (63 C). Box max temperature is still capped by the
box safety limit (maxSafeChamberTemp 60 C - 3 = 57 C).

## Two displays, one header each (update 6)
All UI code (button input, menus, screens, U8g2 driver) now lives in one header per display:
- UI-ssd1306.h : SSD1306 128x64, list menu (all boards)
- UI-ssh1107.h : SH1107 128x128, icon-grid menu (Nano R4 / Nano ESP32 only; 0x3C or 0x3D auto-detected)
Select in user_config.h: USE_DISPLAY_SSD1306 / USE_DISPLAY_SH1107 (exactly one true).
semismart.ino includes the selected header; ui.cpp/ui.h/ui_input.cpp/ui_input.h are gone.

SH1107 settings grid (+/- move, SEL open, EXIT tile / Back rows = back one level):
- MODE: toggles Hum-mode / Temp-mode
- TARGET: target hum. (or target temp.) and max air temp
- TIMER: timer editor
- CALIB: Heater loop / Box loop autocalibration
- DIAG: all sensor values, PWM and calibration status (no timeout)
- EXIT: back to the main screen
SH1107 column offset: default 0 (U8g2 PIMORONI driver, fits the blue 1.5\" 128x128 modules). If the picture
wraps sideways, set SH1107_GENERIC_OFFSET true in user_config.h (U8g2 generic driver, offset 96).

## Menu opens with [-] held 2 s (update 7)
- Main screen: hold [-] for 2 s to open the settings menu (progress bar "MENU" in the footer).
  + and - together no longer does anything: menus are left with Back / EXIT or the timeouts.
  The held [-] is ignored after the menu opens, so it doesn't scroll on.
- Selected item is clearer: SH1107 grid tile is solid white with black icon/text; list rows (both
  displays) get a solid bar with a pointer, other rows are plain.

## MODE tile icon (update 8)
SH1107 grid: the MODE tile shows a water drop in Hum-mode and a thermometer in Temp-mode.

## 128x64 (SSD1306) layout, readability
- Main screens: temperature and humidity in 24 px digits, readable from a distance.
  IDLE: values + "SEL=start -=menu". ON: values, the target ("Target 50°C" or
  "Dry to 20% at 55°C") and "Heat xx% Fan yy%" ("LIM" while the outlet air limit
  holds the heater back). The outlet air temperature is on the Info page.
- All other text uses the 6x10 font; the menu shows 4 rows at a time.

## Max air temp per hardware generation (update 9)
`HARDWARE_GEN` in user_config.h sets the outlet air limit (HEATER_OUTLET_MAX_C):
- Gen 1 (default, `HARDWARE_GEN 1`): Max air temp 40-70 C, safety fault at 85 C outlet air.
  This covers every Gen 1 board revision, including main board Rev1.5.
- Gen 2 (`HARDWARE_GEN 2`, the second hardware generation): Max air temp 40-80 C, safety fault at 95 C.
Default Max air temp is now 61 C (was 75 C) on both. Units that already have settings stored keep
their value, clamped to the new limit at start-up (a stored 75 C becomes 70 C on Gen 1); only new or
erased settings get 61 C. Temp-mode still raises Max air temp to Target temp + 8 C when needed
(default target 55 C -> 63 C).
