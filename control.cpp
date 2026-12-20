#include "control.h"
#include "control_helpers.h"
#include "serial_log.h"
// Implemented in UI-ssd1306.h / UI-ssh1107.h (included once, from semismart.ino)
bool uiSplashActive();
#include "dryer_settings.h"
#include "heater_control.h"
#include "user_config.h"
#include <math.h>

// ============================================================================
// HARDWARE & CONTROL INSTANCES
// ============================================================================
// SHT40 High-precision I2C Temperature & Humidity Sensor instance (sht4x_lite.h)
Sht4xLite sht4;

#if BOARD_HAS_SERVO
// Standard RC Servo instance for controlling exhaust baffle damper angle
Servo mainServo;
#endif

// GyverPID controller for the box (SHT40) loop, 100 ms step (the library default).
// Gains from user_config.h are set in initControlPins(): the GyverPID(kp, ki, kd, dt)
// constructor would do float maths at start-up, which costs flash on the Nano.
GyverPID heaterPID;

// ============================================================================
// GLOBAL STATE VARIABLES
// ============================================================================
SystemState currentSystemState = SYSTEM_OFF;
DryMode currentDryMode = DRY_MODE_BY_HUM;
bool safetyTriggered = false;
bool safetyBypassActive = false;
bool manualControlActive = false;
int manualHeaterPWM = 0;
int manualFanPWM = 0;
int currentServoAngle = 45;
float targetTemp = DEFAULT_TARGET_TEMP;
float targetHumidity = DEFAULT_TARGET_HUMIDITY;
unsigned long targetTimeSeconds = SET_DEFAULT_TIMER_MIN * 60UL;  // 0 = indefinite
float maxAirTemp = SET_DEFAULT_MAX_AIR;
uint8_t fanPwmOut = 0;
uint8_t heaterPwmOut = 0;
bool dryCycleFinished = false;
unsigned long dryingStartTime = 0;
uint16_t sensorErrorFlags = SENSOR_OK;
uint8_t displayTimeoutMinutes = 0; // 0 = Always On, 5 = 5 min, 15 = 15 min
float maxSafeChamberTemp = MAX_SAFE_TEMP;
ThermalSecurityState thermalSecurityState = THERMAL_SEC_NORMAL;
ClimateReading climate = { 0.0f, 0.0f, -999.0f, false };

// SHT40 initialization tracking
static bool sht4Initialized = false;

// Boot-up 21-second test tracking
static bool bootTestActive = true;

// Fan cool-down run (45 s full speed after a cycle)
static bool isCooldown = false;

// Shared string constants (kept in flash on the Nano, see FLASH_STR in config.h)
static const char STR_MODE_STANDBY[] FLASH_STR = "STANDBY";
static const char STR_MODE_MANUAL[] FLASH_STR = "MANUAL";
static const char STR_SHT4X_OK[] FLASH_STR = "[SENSOR] SHT4x sensor successfully initialized.";
#define CTRL_FSTR(s) FSTR(s)

// Range boundaries for plausibility checks
#define SHT4X_MIN_VALID_TEMP  (-10.0f)
#define SHT4X_MAX_VALID_TEMP  (85.0f)

#define SHT4X_RETRY_MS        2000UL    // re-initialise a lost SHT40 this often
#define BOOT_TEST_MS          21000UL   // full-power fan + heater self-test after boot
#define COOLDOWN_FAN_MS       45000UL   // fan run after a drying cycle

// ============================================================================
// LOW-LEVEL PWM HARDWARE WRAPPERS
// ============================================================================
// Classic Nano: write the PWM compare registers directly instead of analogWrite()
// (smaller). Same timers and mode as analogWrite (phase-correct 8-bit PWM set up by
// the Arduino core), where 0 = always low and 255 = always high.
//   D3  (FAN_PIN)    = Timer2 output B (OC2B)
//   D10 (HEATER_PIN) = Timer1 output B (OC1B)
#if defined(__AVR_ATmega328P__) && (FAN_PIN == 3) && (HEATER_PIN == 10)
  #define PWM_DIRECT 1
#else
  #define PWM_DIRECT 0
#endif

// Pin hard low with the PWM output disconnected (what digitalWrite(pin, LOW) does)
#if PWM_DIRECT
  #define HEATER_PIN_LOW() do { TCCR1A &= ~_BV(COM1B1); PORTB &= ~_BV(PORTB2); } while (0)   // D10 = PB2
  #define FAN_PIN_LOW()    do { TCCR2A &= ~_BV(COM2B1); PORTD &= ~_BV(PORTD3); } while (0)   // D3  = PD3
#else
  #define HEATER_PIN_LOW() digitalWrite(HEATER_PIN, LOW)
  #define FAN_PIN_LOW()    digitalWrite(FAN_PIN, LOW)
#endif

// Writes the fan duty. Kick-start: when the fan goes from 0 to any duty, it
// first runs at FAN_KICK_PWM for FAN_KICK_MS so it really starts turning
// (applies to every caller: ramp, manual override, tuning, ...).
static void setFanPWM(uint16_t val) {
  static bool kicking = false;
  static unsigned long kickStart = 0;
  if (val > 255) val = 255;
  if (val == 0) {
    kicking = false;
  } else if (fanPwmOut == 0 && !kicking && FAN_KICK_MS > 0) {
    kicking = true;                // starting from standstill
    kickStart = millis();
  }
  if (kicking) {
    if (millis() - kickStart < FAN_KICK_MS) { if (val < FAN_KICK_PWM) val = FAN_KICK_PWM; }
    else kicking = false;
  }
#if PWM_DIRECT
  OCR2B = (uint8_t)val;
  TCCR2A |= _BV(COM2B1);           // connect the pin to the PWM output
#elif defined(ESP32)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(FAN_PIN, val);
  #else
    ledcWrite(0, val);
  #endif
#else
  analogWrite(FAN_PIN, val);
#endif
  fanPwmOut = (uint8_t)val;
}

static void setHeaterPWM(uint16_t val) {
  if (val > MAX_HEATER_PWM) val = MAX_HEATER_PWM;
  // Hard outlet air limit: applies to every heater write (except air-limit autocalibration)
  if (tuneState() != TUNE_AIR_LIMIT && heaterOutletCut(readNTC())) val = 0;
#if defined(ESP32)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(HEATER_PIN, val);
  #else
    ledcWrite(1, val);
  #endif
#elif PWM_DIRECT
  OCR1B = val;                     // already capped to MAX_HEATER_PWM above
  TCCR1A |= _BV(COM1B1);
#else
  analogWrite(HEATER_PIN, val);   // already capped to MAX_HEATER_PWM above
#endif
  heaterPwmOut = (uint8_t)val;
}

// Both outputs in one call
static void setOutputs(uint16_t heater, uint16_t fan) {
  setHeaterPWM(heater);
  setFanPWM(fan);
}

// Safety state: heater hard off, fan at full speed to purge the hot air.
// (Used by every safety path below.)
static void forceSafeOutputs() {
  HEATER_PIN_LOW();
  setOutputs(0, 255);
}

// ============================================================================
// DIRECT COMPONENT OVERRIDE FUNCTIONS (FOR TEST BENCH & API)
// ============================================================================
void setDirectHeater(int duty) {
  duty = constrain(duty, 0, MAX_HEATER_PWM);
  manualHeaterPWM = duty;
  setHeaterPWM(duty);
}

void setDirectFan(int duty) {
  duty = constrain(duty, 0, 255);
  manualFanPWM = duty;
  setFanPWM(duty);
}

void setDirectServo(int angle) {
#if BOARD_HAS_SERVO
  angle = constrain(angle, 0, 180);
  currentServoAngle = angle;
  mainServo.write(angle);
#else
  (void)angle;
#endif
}

// ============================================================================
// PIN INITIALIZATION
// ============================================================================
void initControlPins() {
  // Heater & Fan MOSFET control pins driven LOW initially for boot safety
#if PWM_DIRECT
  // Classic Nano: set the pins low, then make them outputs (pinMode() costs ~100 bytes).
  // The buttons and A7 need nothing: every pin is a plain input (no pull-up) after reset.
  HEATER_PIN_LOW();
  FAN_PIN_LOW();
  DDRB |= _BV(DDB2);               // D10 heater
  DDRD |= _BV(DDD3);               // D3  fan
#else
  pinMode(HEATER_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  HEATER_PIN_LOW();
  FAN_PIN_LOW();

  // Pushbuttons with pulldown resistors on carrier board (Active-HIGH)
#ifdef INPUT_PULLDOWN
  const uint8_t btnMode = INPUT_PULLDOWN;
#else
  const uint8_t btnMode = INPUT;
#endif
  pinMode(BTN_ACTION, btnMode);
  pinMode(BTN_UP, btnMode);
  pinMode(BTN_DOWN, btnMode);
  if (PRINTER_SYNC_PIN >= 0) {
    pinMode(PRINTER_SYNC_PIN, btnMode);
  }
#if defined(ESP32)
  analogReadResolution(12);
  analogSetPinAttenuation(NTC_PIN, ADC_11db);
#else
  pinMode(NTC_PIN, INPUT);
#endif
#endif  // PWM_DIRECT

#if BOARD_HAS_SERVO
  // Attach Damper Servo
  mainServo.attach(SERVO_PIN);
  mainServo.write(currentServoAngle);
#endif

  // Configure PWM peripheral channels depending on hardware capability
#if defined(ESP32)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(FAN_PIN, 5000, 8);
    ledcAttach(HEATER_PIN, 5000, 8);
    setOutputs(0, 0);
  #else
    ledcSetup(0, 5000, 8);
    ledcAttachPin(FAN_PIN, 0);
    ledcWrite(0, 0);
    ledcSetup(1, 5000, 8);
    ledcAttachPin(HEATER_PIN, 1);
    ledcWrite(1, 0);
  #endif
#else
  setOutputs(0, 0);
#endif

  // PID gains (defaults; autocalibrated gains are loaded later by heaterCtlInit()),
  // limits and initial setpoint (duty capped at MAX_HEATER_PWM)
  heaterPID.Kp = HEATER_PID_KP;
  heaterPID.Ki = HEATER_PID_KI;
  heaterPID.Kd = HEATER_PID_KD;
  heaterPID.setDirection(NORMAL);
  heaterPID.setLimits(0, MAX_HEATER_PWM);
  heaterPID.setpoint = targetTemp;
  loadPIDParameters();
}

void setPIDParameters(float kp, float ki, float kd, bool persist) {
  heaterPID.Kp = kp;
  heaterPID.Ki = ki;
  heaterPID.Kd = kd;
  if (persist) {
    EEPROM.put(EEPROM_PID_KP_ADDR, kp);
    EEPROM.put(EEPROM_PID_KI_ADDR, ki);
    EEPROM.put(EEPROM_PID_KD_ADDR, kd);
#if defined(ESP32) || defined(ESP8266)
    EEPROM.commit();
#endif
  }
  Serial.print(persist ? F("[PID] Updated & Saved parameters: Kp=") : F("[PID] Applied parameters in RAM: Kp="));
  Serial.print(kp, 3); Serial.print(F(", Ki=")); Serial.print(ki, 3); Serial.print(F(", Kd=")); Serial.println(kd, 3);
}

void loadPIDParameters() {
  // Always use the defaults from user_config.h (old EEPROM values would bring back the very
  // slow warm-up). Autocalibrated gains are loaded separately by heaterCtlInit().
#if SERIAL_LOG_VERBOSE
  Serial.print(F("[PID] Using defaults: Kp=")); Serial.print(heaterPID.Kp, 3);
  Serial.print(F(", Ki=")); Serial.print(heaterPID.Ki, 3);
  Serial.print(F(", Kd=")); Serial.println(heaterPID.Kd, 3);
#endif
}

// ============================================================================
// SENSOR INITIALIZATION & DIAGNOSTICS
// ============================================================================

// (Re)start the SHT40 in high-precision mode. true = sensor answered.
static bool sht4Start() {
  sht4Initialized = sht4.begin();
  if (sht4Initialized) {
    sht4.setPrecision(SHT4X_HIGH_PRECISION);
    sensorErrorFlags &= ~ERR_SHT4X_COMM;
  }
  return sht4Initialized;
}

// After an I2C bus recovery (semismart.ino): start the SHT40 again. If it does
// not answer yet, updateSensors() keeps retrying every SHT4X_RETRY_MS.
void sensorsI2cRestart() {
  bool errBefore = liteI2cErrorPending();
  if (!sht4Start() && !errBefore) liteI2cTakeError();   // not found: no reason for another bus recovery
}

void initSensors() {
  // Attempt initialization on the I2C bus (second try after a probe, as before)
  if (!sht4Start()) {
    sensorErrorFlags |= ERR_SHT4X_COMM;
    LOG_INFO(Serial.println(F("[SENSOR] SHT4x begin() returned false. Attempting sensor I2C probe at 0x44...")));
    if (liteI2cProbe(0x44)) {
      LOG_INFO(Serial.println(F("[SENSOR] SHT4x acknowledged at 0x44; re-verifying communication.")));
      if (sht4Start()) LOG_INFO(Serial.println(CTRL_FSTR(STR_SHT4X_OK)));
    } else {
      Serial.println(F("[SENSOR] SHT4x not responding"));
    }
  } else {
    LOG_INFO(Serial.println(CTRL_FSTR(STR_SHT4X_OK)));
  }

  // Check initial state of NTC thermistor
  // 100k NTC from 5V to A7, 10k A7->GND: open NTC reads ~0, shorted NTC reads full scale
  int adc = readNTC_ADC();   // 12-bit scale
  if (adc < 20) {
    sensorErrorFlags |= ERR_NTC_DISCONNECT;
    Serial.println(F("[SENSOR] ERROR: NTC open"));
  } else if (adc > 4070) {
    sensorErrorFlags |= ERR_NTC_SHORT;
    Serial.println(F("[SENSOR] ERROR: NTC shorted"));
  } else {
    LOG_INFO(Serial.print(F("[SENSOR] NTC Thermistor healthy (Raw ADC: ")); Serial.print(adc); Serial.println(F(").")));
  }
}

// ============================================================================
// SENSOR READING (once per 100 ms control step, from loop())
// One place reads the sensors; the safety checks, the control loop, the UI and
// the status log all use these values ("climate"). This replaces three separate
// read / retry / cache paths and halves the I2C traffic.
// ============================================================================
void updateSensors() {
  static unsigned long lastRetry = 0;
  static uint8_t consecutiveShtFaults = 0;

  // Lost or never found: retry every 2 s
  if (!sht4Initialized && (lastRetry == 0 || millis() - lastRetry > SHT4X_RETRY_MS)) {
    lastRetry = millis();
    bool errBefore = liteI2cErrorPending();
    if (sht4Start()) { LOG_INFO(Serial.println(F("[SENSOR] SHT4x recovered"))); }
    else if (!errBefore) liteI2cTakeError();   // sensor (still) not found: not a bus error
  }

  bool ok = false;
  if (sht4Initialized) {
    ok = sht4.read(climate.boxTemp, climate.boxHum);
    if (!ok) {
      sht4Initialized = false;          // failed read: re-initialise (above) on the next steps
      liteI2cNoteError();               // a working sensor stopped answering: bus recovery in loop()
    }
  }

  if (ok) {
    consecutiveShtFaults = 0;
    sensorErrorFlags &= ~ERR_SHT4X_COMM;
    // Verify temperature reading within physical bounds
    if (climate.boxTemp < SHT4X_MIN_VALID_TEMP || climate.boxTemp > SHT4X_MAX_VALID_TEMP) {
      sensorErrorFlags |= ERR_SHT4X_RANGE;
      ok = false;   // implausible: not used for control or display
    } else {
      sensorErrorFlags &= ~ERR_SHT4X_RANGE;
    }
  } else {
    // Debounce transient I2C glitches (require 5 consecutive failures = 500 ms)
    if (consecutiveShtFaults < 5) {
      consecutiveShtFaults++;
    } else {
      sensorErrorFlags |= ERR_SHT4X_COMM;
    }
  }
  climate.shtOk = ok;
  climate.ntc = readNTC();
}

// Kept for compatibility (SH1107 UI and external code): the latest reading.
bool sht4ReadValid(sensors_event_t* hum, sensors_event_t* temp) {
  if (hum) hum->relative_humidity = climate.boxHum;
  if (temp) temp->temperature = climate.boxTemp;
  return climate.shtOk;
}

// ============================================================================
// PRINTER RS485 / SYNC MONITORING
// ============================================================================
void checkPrinterSync(unsigned long &cooldownStartTimeRef) {
  static bool printerActive = false;
  if (PRINTER_SYNC_PIN < 0) return;
  bool currentState = digitalRead(PRINTER_SYNC_PIN);
  if (currentState != printerActive) {
    printerActive = currentState;
    if (printerActive) {
      currentSystemState = SYSTEM_ON;
      dryingStartTime = millis();
      LOG_INFO(Serial.println(F("[SYNC] Printer active. Starting drying cycle.")));
    } else {
      currentSystemState = SYSTEM_STANDBY;
      isCooldown = true;
      cooldownStartTimeRef = millis();
      LOG_INFO(Serial.println(F("[SYNC] Printer idle. Cooling down.")));
    }
  }
}

// ----------------------------------------------------------------------------
// Adaptive ON fan (FAN_ADAPT in user_config.h)
//   down: heater at its duty cap AND outlet more than FAN_ADAPT_BAND_C below its
//         target AND not getting warmer for FAN_ADAPT_DELAY_MS (max. 65 s)
//         -> -2 % every 3 s, not below FAN_ADAPT_MIN_PWM
//   up:   heater below 90 % of its cap OR outlet within 1 C of its target
//         -> +4 % every 3 s, up to FAN_SPEED_PWM
//   else: hold
// The fan only slows down while the heater is already at full power; the moment
// the outlet loop backs the heater off, the fan speeds up again. That is the
// opposite direction of the old runaway, so it settles instead.
// During autocalibration the fan stays at FAN_SPEED_PWM (constant conditions).
// ----------------------------------------------------------------------------
static uint8_t s_onFan = FAN_SPEED_PWM;

static uint8_t adaptiveOnFan(int heaterOutput) {
#if FAN_ADAPT
  // Whole degrees and 16-bit ms timers (all intervals < 65 s): small on the classic Nano.
  const int16_t OUT_SP = (int16_t)heaterOutletSetpoint();   // outlet target (Max. air temp - margin)
  const int16_t STEP = 5;                          // ~2 % of 255
  static uint16_t starvedSince = 0, lastStep = 0;
  static bool starvedRun = false;
  static int16_t refNtc = 0;
  uint16_t now = (uint16_t)millis();
  int16_t ntc = (int16_t)climate.ntc;   // (no valid reading = sensor fault = heater off, never at its cap)
  bool atCap = heaterOutput >= MAX_HEATER_PWM - 2;
  bool starved = atCap && ntc < OUT_SP - (int16_t)FAN_ADAPT_BAND_C;
  // "Can't reach" = starved and NOT getting warmer: the timer restarts whenever
  // the outlet has climbed another degree (a slow warm-up is not a reason).
  if (!starved) starvedRun = false;
  else if (!starvedRun || ntc > refNtc) { starvedRun = true; starvedSince = now; refNtc = ntc; }
  if (tuneActive()) { s_onFan = FAN_SPEED_PWM; starvedRun = false; return s_onFan; }
  if ((uint16_t)(now - lastStep) < 3000U) return s_onFan;
  lastStep = now;
  int16_t f = s_onFan;
  if (heaterOutput < (MAX_HEATER_PWM * 9) / 10 || ntc >= OUT_SP - 1) f += 2 * STEP;          // up
  else if (starvedRun && (uint16_t)(now - starvedSince) >= (uint16_t)FAN_ADAPT_DELAY_MS) f -= STEP;  // down
  if (f > FAN_SPEED_PWM) f = FAN_SPEED_PWM;
  if (f < FAN_ADAPT_MIN_PWM) f = FAN_ADAPT_MIN_PWM;
#if SERIAL_LOG_VERBOSE
  if (f != s_onFan && (f == FAN_SPEED_PWM || s_onFan == FAN_SPEED_PWM))
    Serial.println(f == FAN_SPEED_PWM ? F("[FAN] Outlet at target: fan back at full speed")
                                      : F("[FAN] Full heater can't reach the outlet target: slowing the fan"));
#endif
  s_onFan = (uint8_t)f;
  return s_onFan;
#else
  (void)heaterOutput;
  return FAN_SPEED_PWM;
#endif
}

__attribute__((noinline)) void updateFanSpeed(int heaterOutput, unsigned long cooldownStartTimeRef) {
  static uint16_t fan8 = 0;                 // current fan duty * 256
  static unsigned long lastFanUpdate = 0;
  const uint16_t STEP8 = (255UL * 256UL * 50UL) / 2000UL;   // 6.375 * 256
  if (manualControlActive) return;
  uint8_t targetFan = 0;
  if (isCooldown) {
    targetFan = 255;
    if (millis() - cooldownStartTimeRef > COOLDOWN_FAN_MS) isCooldown = false;
  } else if (currentSystemState == SYSTEM_ON) {
    // Fan at full speed; only the heater is regulated. (It used to follow the
    // heater duty: when the outlet loop reduced the heater, the fan slowed down
    // too, the outlet air got hotter with less airflow, the heater was cut
    // further... and the outlet ran into the NTC over-temperature fault.)
    // Exception: adaptiveOnFan() slows it down when even full heater power can't
    // bring the outlet air to its target.
    targetFan = adaptiveOnFan(heaterOutput);
  } else if (currentSystemState == SYSTEM_STEALTH) {
    targetFan = 60;
  } else if (currentSystemState == SYSTEM_STANDBY) {
    // 15 s of air circulation every 5 min 15 s
    targetFan = (millis() % 315000UL < 15000UL) ? 102 : 0;
  }
  if (currentSystemState != SYSTEM_ON || isCooldown) s_onFan = FAN_SPEED_PWM;   // next run starts at full speed
  // Below FAN_MIN_SPEED the fan may stall: any running target is at least that.
  if (targetFan > 0 && targetFan < FAN_MIN_SPEED) targetFan = FAN_MIN_SPEED;
  unsigned long now = millis();
  if (now - lastFanUpdate > 50) {
    uint16_t target8 = (uint16_t)targetFan << 8;
    // Starting up: begin the ramp at the lowest running speed, not at 0
    // (setFanPWM gives the kick-start first).
    if (targetFan > 0 && fan8 < ((uint16_t)FAN_MIN_SPEED << 8)) fan8 = (uint16_t)FAN_MIN_SPEED << 8;
    if (fan8 < target8)      fan8 = (target8 - fan8 > STEP8) ? fan8 + STEP8 : target8;
    else if (fan8 > target8) fan8 = (fan8 - target8 > STEP8) ? fan8 - STEP8 : target8;
    setFanPWM(fan8 >> 8);
    lastFanUpdate = now;
  }
}

void setSystemModeString(const String& modeStr) {
  if (modeStr.equalsIgnoreCase(F("AUTO")) || modeStr.equalsIgnoreCase(F("PID")) || modeStr.equalsIgnoreCase(F("PID_ACTIVE"))) {
    currentSystemState = SYSTEM_ON;
    manualControlActive = false;
  } else if (modeStr.equalsIgnoreCase(CTRL_FSTR(STR_MODE_MANUAL)) || modeStr.equalsIgnoreCase(F("MANUAL_OVERRIDE"))) {
    manualControlActive = true;
  } else if (modeStr.equalsIgnoreCase(CTRL_FSTR(STR_MODE_STANDBY))) {
    currentSystemState = SYSTEM_STANDBY;
    manualControlActive = false;
  } else if (modeStr.equalsIgnoreCase(F("OFF"))) {
    currentSystemState = SYSTEM_OFF;
    manualControlActive = false;
  }
}

// ============================================================================
// DRY CYCLE START / STOP (called from the OLED UI)
// ============================================================================
static bool s_pendingCooldown = false;   // consumed in runDehumidificationLogic()
static bool s_humHold = false;           // Target Humidity mode: target reached, holding it with least heat
static float s_holdSp = 0;               // ... box setpoint while holding (adjusted every HUM_HOLD_STEP_MS)
static uint16_t s_holdStep = 0;          // ms, low 16 bits (HUM_HOLD_STEP_MS < 65 s)

static bool faultActive() {
  return safetyTriggered || sensorErrorFlags != SENSOR_OK;
}

// Box temperature setpoint for the active mode: Target Temperature mode regulates the
// box (SHT40) to the target; Target Humidity mode heats as much as the Max. air temp
// allows, with the box capped at its safety limit (settingsBoxTempLimit()).
static __attribute__((noinline)) float boxSetpoint() {
  return (currentDryMode == DRY_MODE_TARGET_TEMP) ? targetTemp : (float)settingsBoxTempLimit();
}

// Common part of starting a drying cycle or a calibration run
static __attribute__((noinline)) void beginRun() {
  manualControlActive = false;
  isCooldown = false;
  s_pendingCooldown = false;
  dryCycleFinished = false;
  currentSystemState = SYSTEM_ON;
}

bool startDrying() {
  if (faultActive()) {
    LOG_INFO(Serial.println(F("[CONTROL] Start refused: fault")));   // the UI shows "Fault!"
    return false;
  }
  settingsClampAll();
  s_humHold = false;
  heaterCtlReset();
  tuneClearResult();
  heaterPID.setpoint = boxSetpoint();
  dryingStartTime = millis();
  beginRun();
  LOG_INFO(Serial.print(F("[CONTROL] Drying started: ")));
  LOG_INFO(Serial.println(currentDryMode == DRY_MODE_TARGET_TEMP ? F("Target Temperature mode") : F("Target Humidity mode")));
  return true;
}

bool startCalibration(uint8_t mode) {
  if (faultActive() || currentSystemState == SYSTEM_ON || isBootTestActive()) {
    LOG_INFO(Serial.println(F("[CONTROL] Calibration refused")));    // the UI shows "Not possible"
    return false;
  }
  if (!climate.shtOk || climate.ntc <= -100.0f) return false;
  if (!tuneStart(climate.boxTemp, (TuneState)mode)) return false;
  beginRun();
  return true;
}

void stopDrying() {
  if (tuneActive()) tuneAbort();
  if (currentSystemState == SYSTEM_ON) s_pendingCooldown = true;
  currentSystemState = SYSTEM_OFF;
  dryCycleFinished = false;
  setHeaterPWM(0);
  LOG_INFO(Serial.println(F("[CONTROL] Drying stopped by user.")));
}

void restartDryTimer() {
  dryingStartTime = millis();
}

long getDryRemainingSeconds() {
  if (currentSystemState != SYSTEM_ON || targetTimeSeconds == 0) return -1;
  unsigned long elapsed = (millis() - dryingStartTime) / 1000UL;
  return (elapsed >= targetTimeSeconds) ? 0 : (long)(targetTimeSeconds - elapsed);
}

void updateSystemState() {}

// ============================================================================
// CRITICAL SAFETY SHUTDOWN & SENSOR PLAUSIBILITY CHECK
// (uses the reading taken by updateSensors() in this 100 ms step)
// ============================================================================

// "[SAFETY] <text><value> C" + newline
static void logSafety(const __FlashStringHelper* text, float value) {
  Serial.print(F("[SAFETY] ")); Serial.print(text); serialPrintFixed1(value); Serial.println(F(" C"));
}

bool checkSafetyShutdown() {
  static float lastTemp = 0.0f;
  if (safetyBypassActive) {
    return false;
  }
  if (safetyTriggered) {
    // Ensure heater is fully disabled and vent fan remains on maximum speed
    forceSafeOutputs();
    return true;
  }

  if (sensorErrorFlags & ERR_SHT4X_RANGE) {
    logSafety(F("SHT40 range: "), climate.boxTemp);
  }
  if (climate.shtOk) {
    float t = climate.boxTemp;
    // Rate-of-change check: Sudden jump greater than threshold indicates bad wiring
    float jump = fabsf(t - lastTemp);
    if (lastTemp > 0.0f && jump > MAX_TEMP_CHANGE) {
      sensorErrorFlags |= ERR_TEMP_RATE_LIMIT;
      safetyTriggered = true;
      logSafety(F("Temp jump: "), jump);
    }
    // Absolute maximum over-temperature trip
    if (t > maxSafeChamberTemp) {
      safetyTriggered = true;
      logSafety(F("Box over-temp: "), t);
    }
    lastTemp = t;
  }

  // NTC (outlet air behind the heater) over-temperature
  if (climate.ntc > MAX_SAFE_NTC_TEMP) {
    safetyTriggered = true;
    logSafety(F("Outlet over-temp: "), climate.ntc);
  }

  // Trigger safety shutdown actions
  if (safetyTriggered) {
    forceSafeOutputs();
    Serial.println(F("[SAFETY] Heater off, fan 100%"));
    return true;
  }
  return false;
}

const char* getThermalSecurityStateString() {
  switch (thermalSecurityState) {
    case THERMAL_SEC_NORMAL:     return "NORMAL";
    case THERMAL_SEC_PROTECTION: return "PROTECTION";
    case THERMAL_SEC_COOLDOWN:   return "COOLDOWN";
    default:                     return "UNKNOWN";
  }
}

// ============================================================================
// THERMAL SECURITY MONITORING STATE MACHINE (100ms CADENCE)
//   NORMAL     -> PROTECTION  on over-temperature or any sensor fault
//   PROTECTION -> COOLDOWN    after 3 s
//   COOLDOWN   -> NORMAL      after 15 s without any critical condition
// Heater off and fan at 100 % in PROTECTION and COOLDOWN.
// ============================================================================
void updateThermalSecurityMonitor() {
  static unsigned long stateEnteredTime = 0;
  const unsigned long PROTECTION_CONFIRM_MS = 3000UL;
  const unsigned long THERMAL_COOLDOWN_MS   = 15000UL;

  if (safetyBypassActive) {
    thermalSecurityState = THERMAL_SEC_NORMAL;
    return;
  }

  bool chamberOverTemp = climate.shtOk && climate.boxTemp > maxSafeChamberTemp;
  bool ntcOverTemp = climate.ntc > MAX_SAFE_NTC_TEMP;
  bool criticalCondition = chamberOverTemp || ntcOverTemp || (sensorErrorFlags & ~ERR_THERMAL_RUNAWAY) != SENSOR_OK;
  unsigned long now = millis();

  if (thermalSecurityState == THERMAL_SEC_NORMAL) {
    if (!criticalCondition && !safetyTriggered) return;
    thermalSecurityState = THERMAL_SEC_PROTECTION;
    stateEnteredTime = now;
    Serial.println(F("[THERMAL-SEC] -> PROTECTION"));
  }

  // PROTECTION or COOLDOWN: keep everything safe
  safetyTriggered = true;
  forceSafeOutputs();

  if (thermalSecurityState == THERMAL_SEC_PROTECTION) {
    if (now - stateEnteredTime >= PROTECTION_CONFIRM_MS) {
      thermalSecurityState = THERMAL_SEC_COOLDOWN;
      stateEnteredTime = now;
      Serial.println(F("[THERMAL-SEC] -> COOLDOWN"));
    }
  } else if (criticalCondition) {
    stateEnteredTime = now;                          // COOLDOWN: restart the 15 s
  } else if (now - stateEnteredTime >= THERMAL_COOLDOWN_MS) {
    thermalSecurityState = THERMAL_SEC_NORMAL;
    safetyTriggered = false;
    sensorErrorFlags = SENSOR_OK;
    Serial.println(F("[THERMAL-SEC] -> NORMAL"));
  }
}

// ============================================================================
// HEATER RUNAWAY / NOT-HEATING CHECK
// Remember outlet air temp when heater goes to full power (>= 80 % of cap).
// After 90 s, outlet air must be at least 3 C warmer than that starting value.
// ============================================================================
static void checkHeaterRunaway(float ntc) {
  static unsigned long hardSince = 0;
  static float startNtc = 0.0f;
  static bool heatingConfirmed = false;
  bool hard = heaterPwmOut >= (MAX_HEATER_PWM * 8) / 10;
  if (!hard || ntc <= -100.0f) { hardSince = 0; heatingConfirmed = false; return; }
  if (heatingConfirmed) return;
  if (climate.shtOk && ntc >= climate.boxTemp + 5.0f) { heatingConfirmed = true; return; }
  if (hardSince == 0) { hardSince = millis(); startNtc = ntc; return; }
  if (ntc >= startNtc + 3.0f) { heatingConfirmed = true; return; }
  if (millis() - hardSince > 90000UL) {
    hardSince = 0;
    heatingConfirmed = false;
    safetyTriggered = true;
    sensorErrorFlags |= ERR_THERMAL_RUNAWAY;
    if (tuneActive()) { tuneAbort(); currentSystemState = SYSTEM_OFF; }
    Serial.println(F("[SAFETY] Heater not heating"));
    forceSafeOutputs();
  }
}

static unsigned long s_cutoutAlertUntil = 0;

bool heaterCutoutAlertActive() {
  return s_cutoutAlertUntil != 0 && (long)(s_cutoutAlertUntil - millis()) > 0;
}

static void checkThermalCutout(float ntc) {
  static float peakNtc = -999.0f;
  static bool cutoutNotified = false;
  bool hard = heaterPwmOut >= (MAX_HEATER_PWM * 8) / 10;
  if (!hard || ntc <= -100.0f) { peakNtc = -999.0f; cutoutNotified = false; return; }
  if (ntc > peakNtc) { peakNtc = ntc; cutoutNotified = false; }
  if (!cutoutNotified && peakNtc >= 35.0f && ntc <= peakNtc - 3.0f) {
    cutoutNotified = true;
    s_cutoutAlertUntil = millis() + 5000UL;
    Serial.println(F("[HEATER] Thermal cut-out? Outlet dropped while heating"));
  }
}

// ============================================================================
// MAIN DEHUMIDIFICATION & TEMPERATURE CONTROL LOOP (every 100 ms)
// ============================================================================
void runDehumidificationLogic(unsigned long &cooldownStartTimeRef, unsigned long &bootTestStartTimeRef) {
  if (manualControlActive) {
    setOutputs(manualHeaterPWM, manualFanPWM);
    return;
  }

  // Check safety trips first before enabling heating element
  if (checkSafetyShutdown()) return;

  // Initial 21-second boot-up full-power run for fans and heater, then switch off
  if (bootTestActive) {
    if (uiSplashActive()) {
      setOutputs(0, 0);
      return;
    }
    if (bootTestStartTimeRef == 0) {
      bootTestStartTimeRef = millis();
      LOG_INFO(Serial.println(F("[BOOT] Running fans and heater at full power for 21 seconds...")));
    }
    if (millis() - bootTestStartTimeRef < BOOT_TEST_MS) {
      setOutputs(MAX_HEATER_PWM, 255);
      return;
    }
    bootTestActive = false;
    setOutputs(0, 0);
    currentSystemState = SYSTEM_OFF;
    LOG_INFO(Serial.println(F("[BOOT] 21-second boot-up run complete. Fans and heater switched off.")));
  }

  // Cool-down fan run requested by stopDrying() or by a finished cycle
  if (s_pendingCooldown) {
    s_pendingCooldown = false;
    isCooldown = true;
    cooldownStartTimeRef = millis();
  }

  if (currentSystemState != SYSTEM_ON || isCooldown || !climate.shtOk) {
    setHeaterPWM(0);
    updateFanSpeed(0, cooldownStartTimeRef);
    // Sensor reading failure guard
    if (currentSystemState == SYSTEM_ON && !isCooldown) {
      Serial.println(F("[CONTROL] No sensor: heater off"));
    }
    return;
  }

  float boxT = climate.boxTemp;
  float ntc = climate.ntc;
  int output;

  if (tuneActive()) {
    // ---- Autocalibrate heater ------------------------------------------------
    output = tuneStep(boxT, ntc, heaterPwmOut);
    if (!tuneActive()) {                    // finished, failed or aborted this step
      currentSystemState = SYSTEM_OFF;
      s_pendingCooldown = true;
      output = 0;
    }
  } else {
    // Timer (both modes; 0 = indefinite, only selectable in Target Humidity mode)
    bool timeExpired = (getDryRemainingSeconds() == 0);   // -1 = indefinite timer
    float rh = climate.boxHum;
    bool humMode = (currentDryMode == DRY_MODE_TARGET_HUM);
    bool humReached = humMode && rh <= targetHumidity;

    if (timeExpired || (HUM_MODE_STOP_AT_TARGET && humReached)) {
      currentSystemState = SYSTEM_STANDBY;
      dryCycleFinished = true;
      s_pendingCooldown = true;
      setHeaterPWM(0);
      LOG_INFO(Serial.println(timeExpired ? F("[CONTROL] Dry timer finished. Moving to STANDBY.")
                                          : F("[CONTROL] Target humidity reached. Moving to STANDBY.")));
      return;
    }

    // Box setpoint per mode (boxSetpoint()); the Max. air temp limits the outlet air
    // in both modes (outlet loop in heaterCtlCompute()).
    // Target Humidity: heat as much as the air limit allows until the target RH is
    // reached, then hold the RH below the target with the least heating (HUM_HOLD_*).
    float boxSp = boxSetpoint();
    if (humMode) {
      uint16_t now = (uint16_t)millis();
      if (!s_humHold && humReached) {
        s_humHold = true;                    // start holding from the current box temperature
        s_holdSp = boxT;
        s_holdStep = now;
        LOG_INFO(Serial.println(F("[CONTROL] Target humidity reached: holding it with least heat")));
      } else if (s_humHold && rh >= targetHumidity + HUM_MODE_HYSTERESIS) {
        s_humHold = false;                   // well above the target again: dry at full heat
      }
      if (s_humHold) {
        if ((uint16_t)(now - s_holdStep) >= (uint16_t)HUM_HOLD_STEP_MS) {
          s_holdStep = now;
          float below = targetHumidity - rh;           // how far the RH is under the target
          if (below < HUM_HOLD_BAND_LO) { if (s_holdSp < boxSp) s_holdSp += 1.0f; }            // boxSp = box limit here
          else if (below > HUM_HOLD_BAND_HI) { if (s_holdSp > HUM_HOLD_SP_MIN) s_holdSp -= 0.5f; }
        }
        boxSp = s_holdSp;
      }
    }

    // Box loop (SHT40) asks for heat, outlet loop (NTC) limits it, hard cut in setHeaterPWM.
    output = heaterCtlCompute(boxT, boxSp, ntc);
  }

  setHeaterPWM(output);
  updateFanSpeed(heaterPwmOut, cooldownStartTimeRef);
  checkHeaterRunaway(ntc);
  if (tuneState() != TUNE_AIR_LIMIT) checkThermalCutout(ntc);
}

bool isBootTestActive() {
  return bootTestActive;
}

unsigned long getBootTestRemainingSeconds(unsigned long bootTestStartTimeRef) {
  if (!bootTestActive || bootTestStartTimeRef == 0) return 0;
  unsigned long elapsed = millis() - bootTestStartTimeRef;
  if (elapsed >= BOOT_TEST_MS) return 0;
  return (BOOT_TEST_MS - elapsed + 999UL) / 1000UL;
}
