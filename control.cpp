#include "control.h"
#include "control_helpers.h"
// Implemented in UI-ssd1306.h / UI-ssh1107.h (included once, from semismart.ino)
bool uiSplashActive();
#include "dryer_settings.h"
#include "heater_control.h"
#include "user_config.h"
#include <math.h>

// ============================================================================
// HARDWARE & CONTROL INSTANCES
// ============================================================================
// SHT40 High-precision I2C Temperature & Humidity Sensor instance
Adafruit_SHT4x sht4 = Adafruit_SHT4x();

#if BOARD_HAS_SERVO
// Standard RC Servo instance for controlling exhaust baffle damper angle
Servo mainServo;
#endif

// GyverPID controller for heater PWM closed-loop control (Kp=0.1, Ki=0.01, Kd=0.05, loop=100ms)
GyverPID heaterPID(HEATER_PID_KP, HEATER_PID_KI, HEATER_PID_KD, 100);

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
float maxDryTemp = SET_DEFAULT_MAX_TEMP;
uint8_t fanPwmOut = 0;
uint8_t heaterPwmOut = 0;
bool dryCycleFinished = false;
unsigned long dryingStartTime = 0;
uint16_t sensorErrorFlags = SENSOR_OK;
uint8_t displayTimeoutMinutes = 0; // 0 = Always On, 5 = 5 min, 15 = 15 min
float maxSafeChamberTemp = MAX_SAFE_TEMP;
ThermalSecurityState thermalSecurityState = THERMAL_SEC_NORMAL;

// SHT40 initialization tracking
static bool sht4Initialized = false;

// Boot-up 30-second test tracking
static bool bootTestActive = true;

// Fan smoothing & timing trackers
static bool isCooldown = false;
constexpr unsigned long standbyCycleStart = 0;

// Shared string constants (Flash-resident on Nano via PROGMEM, .rodata on 32-bit)
#if USE_BOARD_NANO
#include <avr/pgmspace.h>
static const char STR_MODE_STANDBY[] PROGMEM = "STANDBY";
static const char STR_MODE_MANUAL[] PROGMEM = "MANUAL";
static const char STR_SHT4X_OK[] PROGMEM = "[SENSOR] SHT4x sensor successfully initialized.";
static const char STR_HMI_WIZARD_STEP[] PROGMEM = "[HMI] SETUP WIZARD Step: ";
static const char STR_BTN_TARGET_TEMP[] PROGMEM = "[BTN] Target Temp: ";
static const char STR_BTN_TARGET_HUM[] PROGMEM = "[BTN] Target Hum: ";
#define CTRL_FSTR(s) reinterpret_cast<const __FlashStringHelper*>(s)
#else
static const char STR_MODE_STANDBY[] = "STANDBY";
static const char STR_MODE_MANUAL[] = "MANUAL";
static const char STR_SHT4X_OK[] = "[SENSOR] SHT4x sensor successfully initialized.";
static const char STR_HMI_WIZARD_STEP[] = "[HMI] SETUP WIZARD Step: ";
static const char STR_BTN_TARGET_TEMP[] = "[BTN] Target Temp: ";
static const char STR_BTN_TARGET_HUM[] = "[BTN] Target Hum: ";
#define CTRL_FSTR(s) (s)
#endif
static const char STR_UNKNOWN[] = "UNKNOWN";

// Range boundaries for plausibility checks
#define SHT4X_MIN_VALID_TEMP  (-10.0f)
#define SHT4X_MAX_VALID_TEMP  (85.0f)
#define SHT4X_MIN_VALID_HUM   (0.0f)
#define SHT4X_MAX_VALID_HUM   (100.0f)
#define NTC_MIN_VALID_TEMP    (-5.0f)
#define NTC_MAX_VALID_TEMP    (130.0f)

// ============================================================================
// LOW-LEVEL PWM HARDWARE WRAPPERS
// ============================================================================
static inline void setFanPWM(uint32_t val) {
#if defined(ESP32)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(FAN_PIN, val);
  #else
    ledcWrite(0, val);
  #endif
#else
  analogWrite(FAN_PIN, constrain(val, 0, 255));
#endif
  fanPwmOut = (uint8_t)constrain(val, 0, 255);
}

static inline void setHeaterPWM(uint32_t val) {
  if (val > MAX_HEATER_PWM) val = MAX_HEATER_PWM;
  // Hard outlet air limit: applies to every heater write (control, boot test, manual, tuning)
  if (heaterOutletCut(readNTC())) val = 0;   // evaluated on every write so the latch/hysteresis always runs
#if defined(ESP32)
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(HEATER_PIN, val);
  #else
    ledcWrite(1, val);
  #endif
#else
  analogWrite(HEATER_PIN, constrain(val, 0, MAX_HEATER_PWM));
#endif
  heaterPwmOut = (uint8_t)val;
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
  pinMode(HEATER_PIN, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);
  digitalWrite(HEATER_PIN, LOW);
  digitalWrite(FAN_PIN, LOW);

  // Pushbuttons with pulldown resistors on carrier board (Active-HIGH)
#ifdef INPUT_PULLDOWN
  pinMode(BTN_ACTION, INPUT_PULLDOWN);
  pinMode(BTN_UP, INPUT_PULLDOWN);
  pinMode(BTN_DOWN, INPUT_PULLDOWN);
  if (PRINTER_SYNC_PIN >= 0) {
    pinMode(PRINTER_SYNC_PIN, INPUT_PULLDOWN);
  }
#else
  pinMode(BTN_ACTION, INPUT);
  pinMode(BTN_UP, INPUT);
  pinMode(BTN_DOWN, INPUT);
  if (PRINTER_SYNC_PIN >= 0) {
    pinMode(PRINTER_SYNC_PIN, INPUT);
  }
#endif
#if defined(ESP32)
  analogReadResolution(12);
  analogSetPinAttenuation(NTC_PIN, ADC_11db);
#else
  pinMode(NTC_PIN, INPUT);
#endif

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
    setFanPWM(0);
    setHeaterPWM(0);
  #else
    ledcSetup(0, 5000, 8);
    ledcAttachPin(FAN_PIN, 0);
    ledcWrite(0, 0);
    ledcSetup(1, 5000, 8);
    ledcAttachPin(HEATER_PIN, 1);
    ledcWrite(1, 0);
  #endif
#else
  setFanPWM(0);
  setHeaterPWM(0);
#endif

  // Configure PID loop limits and initial setpoint (capped at 60% / 153 to protect 8.3A fuse)
  heaterPID.setDirection(NORMAL);
  heaterPID.setLimits(0, MAX_HEATER_PWM);
  heaterPID.setpoint = targetTemp;
  loadPIDParameters();
  static uint8_t sh1107Resolution = 0;
  sh1107Resolution = EEPROM.read(EEPROM_SH1107_RES_ADDR);
  if (sh1107Resolution == 0xFF) sh1107Resolution = 0;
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
    Serial.print("[PID] Updated & Saved parameters: Kp="); Serial.print(kp); Serial.print(", Ki="); Serial.print(ki); Serial.print(", Kd="); Serial.println(kd);
  } else {
    Serial.print("[PID] Applied parameters in RAM: Kp="); Serial.print(kp, 3); Serial.print(", Ki="); Serial.print(ki, 3); Serial.print(", Kd="); Serial.println(kd, 3);
  }
}

void loadPIDParameters() {
  // Always use the defaults from user_config.h (old EEPROM values would bring back the very slow warm-up).
  Serial.print(F("[PID] Using defaults: Kp=")); Serial.print(heaterPID.Kp, 3);
  Serial.print(F(", Ki=")); Serial.print(heaterPID.Ki, 3);
  Serial.print(F(", Kd=")); Serial.println(heaterPID.Kd, 3);
  return;
  float savedKp = 0.0f, savedKi = 0.0f, savedKd = 0.0f;
  EEPROM.get(EEPROM_PID_KP_ADDR, savedKp);
  EEPROM.get(EEPROM_PID_KI_ADDR, savedKi);
  EEPROM.get(EEPROM_PID_KD_ADDR, savedKd);
  if (!isnan(savedKp) && savedKp > 0.0001f && savedKp < 50.0f) {
    heaterPID.Kp = savedKp;
  }
  if (!isnan(savedKi) && savedKi >= 0.0f && savedKi < 10.0f) {
    heaterPID.Ki = savedKi;
  }
  if (!isnan(savedKd) && savedKd >= 0.0f && savedKd < 50.0f) {
    heaterPID.Kd = savedKd;
  }
  Serial.print("[PID] Active parameters loaded: Kp="); Serial.print(heaterPID.Kp, 3); Serial.print(", Ki="); Serial.print(heaterPID.Ki, 3); Serial.print(", Kd="); Serial.println(heaterPID.Kd, 3);
}

// ============================================================================
// SENSOR INITIALIZATION & DIAGNOSTICS
// ============================================================================
void initSensors() {
  // Attempt initialization on primary hardware Wire bus
  if (!sht4.begin(&Wire)) {
    sensorErrorFlags |= ERR_SHT4X_COMM;
    sht4Initialized = false;
    Serial.println(F("[SENSOR] SHT4x begin() returned false. Attempting sensor I2C probe at 0x44..."));
    Wire.beginTransmission(0x44);
    if (Wire.endTransmission() == 0) {
      Serial.println(F("[SENSOR] SHT4x acknowledged at 0x44; re-verifying communication."));
      if (sht4.begin(&Wire)) {
        sensorErrorFlags &= ~ERR_SHT4X_COMM;
        sht4Initialized = true;
        sht4.setPrecision(SHT4X_HIGH_PRECISION);
        Serial.println(CTRL_FSTR(STR_SHT4X_OK));
      }
    } else {
      Serial.println(F("[SENSOR] WARNING: SHT4x not responding at I2C address 0x44. Check pullups & 3V3 rail."));
    }
  } else {
    sensorErrorFlags &= ~ERR_SHT4X_COMM;
    sht4Initialized = true;
    sht4.setPrecision(SHT4X_HIGH_PRECISION);
    Serial.println(CTRL_FSTR(STR_SHT4X_OK));
  }

  // Check initial state of NTC thermistor
  // 100k NTC from 5V to A7, 10k A7->GND: open NTC reads ~0, shorted NTC reads full scale
  int adc = readNTC_ADC();   // 12-bit scale
  if (adc < 20) {
    sensorErrorFlags |= ERR_NTC_DISCONNECT;
    Serial.println(F("[SENSOR] ERROR: NTC ADC reads near 0 (NTC open / disconnected)."));
  } else if (adc > 4070) {
    sensorErrorFlags |= ERR_NTC_SHORT;
    Serial.println(F("[SENSOR] ERROR: NTC ADC reads near full scale (NTC shorted)."));
  } else {
    Serial.print("[SENSOR] NTC Thermistor healthy (Raw ADC: "); Serial.print(adc); Serial.println(").");
  }
}



// Helper to retrieve human-readable error summary
bool sht4ReadValid(sensors_event_t* hum, sensors_event_t* temp) {
  static sensors_event_t cachedHum, cachedTemp;
  static bool hasCached = false;
  static unsigned long lastPoll = 0;
  static uint8_t consecutiveFailures = 0;

  if (!sht4Initialized) {
    static unsigned long lastRetry = 0;
    if (lastRetry == 0 || (millis() - lastRetry > 2000)) {
      lastRetry = millis();
      if (sht4.begin(&Wire)) {
        sht4Initialized = true;
        sht4.setPrecision(SHT4X_HIGH_PRECISION);
        sensorErrorFlags &= ~ERR_SHT4X_COMM;
        consecutiveFailures = 0;
      }
    }
  }
  if (!sht4Initialized) return false;

  unsigned long now = millis();
  if (hasCached && (now - lastPoll < 500)) {
    if (hum) *hum = cachedHum;
    if (temp) *temp = cachedTemp;
    return true;
  }

  lastPoll = now;
  sensors_event_t h, t;
  bool ok = sht4.getEvent(&h, &t);
  if (ok && !isnan(t.temperature) && !isnan(h.relative_humidity) && t.temperature >= SHT4X_MIN_VALID_TEMP && t.temperature <= SHT4X_MAX_VALID_TEMP) {
    cachedHum = h;
    cachedTemp = t;
    hasCached = true;
    consecutiveFailures = 0;
    sensorErrorFlags &= ~ERR_SHT4X_COMM;
    if (hum) *hum = h;
    if (temp) *temp = t;
    return true;
  }

  consecutiveFailures++;
  if (consecutiveFailures >= 3) {
    sht4Initialized = false;
    hasCached = false;
    sensorErrorFlags |= ERR_SHT4X_COMM;
    return false;
  }
  if (hasCached) {
    if (hum) *hum = cachedHum;
    if (temp) *temp = cachedTemp;
    return true;
  }
  return false;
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
      Serial.println(F("[SYNC] Printer active. Starting drying cycle."));
    } else {
      currentSystemState = SYSTEM_STANDBY;
      isCooldown = true;
      cooldownStartTimeRef = millis();
      Serial.println(F("[SYNC] Printer idle. Cooling down."));
    }
  }
}

// ============================================================================
// ADAPTIVE FAN SPEED PROFILING
// ============================================================================
void updateFanSpeed(int heaterOutput, unsigned long cooldownStartTimeRef) {
  static float currentFanPWM = 0.0;
  static unsigned long lastFanUpdate = 0;
  if (manualControlActive) return;
  float targetFan = 0;
  if (isCooldown) {
    targetFan = 255;
    if (millis() - cooldownStartTimeRef > 45000) isCooldown = false;
  } else if (currentSystemState == SYSTEM_ON) {
    targetFan = max(89.0, (heaterOutput / 255.0) * 255.0);
  } else if (currentSystemState == SYSTEM_STEALTH) {
    targetFan = 60;
  } else if (currentSystemState == SYSTEM_STANDBY) {
    unsigned long elapsed = (millis() - standbyCycleStart) % 315000;
    targetFan = (elapsed < 15000) ? 102 : 0;
  }
  unsigned long now = millis();
  if (now - lastFanUpdate > 50) {
    float step = (255.0 / 2000.0) * 50.0;
    if (currentFanPWM < targetFan) currentFanPWM = min(currentFanPWM + step, targetFan);
    else if (currentFanPWM > targetFan) currentFanPWM = max(currentFanPWM - step, targetFan);
    setFanPWM((uint32_t)currentFanPWM);
    lastFanUpdate = now;
  }
}

void setSystemModeString(const String& modeStr) {
  if (modeStr.equalsIgnoreCase("AUTO")) {
    currentSystemState = SYSTEM_ON;
    manualControlActive = false;
  } else if (modeStr.equalsIgnoreCase("PID") || modeStr.equalsIgnoreCase("PID_ACTIVE")) {
    currentSystemState = SYSTEM_ON;
    manualControlActive = false;
  } else if (modeStr.equalsIgnoreCase(CTRL_FSTR(STR_MODE_MANUAL)) || modeStr.equalsIgnoreCase("MANUAL_OVERRIDE")) {
    manualControlActive = true;
  } else if (modeStr.equalsIgnoreCase(CTRL_FSTR(STR_MODE_STANDBY))) {
    currentSystemState = SYSTEM_STANDBY;
    manualControlActive = false;
  } else if (modeStr.equalsIgnoreCase("OFF")) {
    currentSystemState = SYSTEM_OFF;
    manualControlActive = false;
  }
}

// ============================================================================
// DRY CYCLE START / STOP (called from the OLED UI)
// ============================================================================
static bool s_pendingCooldown = false;   // consumed in runDehumidificationLogic()
static bool s_humHold = false;           // Target Humidity mode: target reached, heater resting
bool startDrying() {
  if (safetyTriggered || sensorErrorFlags != SENSOR_OK) {
    Serial.println(F("[CONTROL] Start refused: safety fault active."));
    return false;
  }
  settingsClampAll();
  manualControlActive = false;
  isCooldown = false;
  s_pendingCooldown = false;
  s_humHold = false;
  dryCycleFinished = false;
  heaterCtlReset();
  tuneClearResult();
  heaterPID.setpoint = (currentDryMode == DRY_MODE_TARGET_TEMP) ? fminf(targetTemp, maxDryTemp) : maxDryTemp;
  dryingStartTime = millis();
  currentSystemState = SYSTEM_ON;
  Serial.print(F("[CONTROL] Drying started: "));
  Serial.println(currentDryMode == DRY_MODE_TARGET_TEMP ? F("Target Temperature mode") : F("Target Humidity mode"));
  return true;
}

bool startCalibration(bool box) {
  if (safetyTriggered || sensorErrorFlags != SENSOR_OK || currentSystemState == SYSTEM_ON || isBootTestActive()) {
    Serial.println(F("[CONTROL] Calibration refused (fault, running or self-test)."));
    return false;
  }
  sensors_event_t hum, temp;
  if (!sht4ReadValid(&hum, &temp) || isnan(temp.temperature) || readNTC() <= -100.0f) return false;
  manualControlActive = false;
  isCooldown = false;
  s_pendingCooldown = false;
  dryCycleFinished = false;
  tuneStart(temp.temperature, box);
  currentSystemState = SYSTEM_ON;
  return true;
}

void stopDrying() {
  if (tuneActive()) tuneAbort();
  if (currentSystemState == SYSTEM_ON) s_pendingCooldown = true;
  currentSystemState = SYSTEM_OFF;
  dryCycleFinished = false;
  setHeaterPWM(0);
  Serial.println(F("[CONTROL] Drying stopped by user."));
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
// ============================================================================
bool checkSafetyShutdown() {
  static float lastTemp = 0.0;
  if (safetyBypassActive) {
    return false;
  }
  if (safetyTriggered) {
    // Ensure heater is fully disabled and vent fan remains on maximum speed
    digitalWrite(HEATER_PIN, LOW);
    setHeaterPWM(0);
    setFanPWM(255);
    return true;
  }

  sensors_event_t humidity, temp;
  bool shtValid = false;
  if (!sht4Initialized) {
    static unsigned long lastShtReinit = 0;
    if (millis() - lastShtReinit > 5000) {
      lastShtReinit = millis();
      if (sht4.begin(&Wire)) {
        sht4Initialized = true;
        sht4.setPrecision(SHT4X_HIGH_PRECISION);
        sensorErrorFlags &= ~ERR_SHT4X_COMM;
        Serial.println(F("[SENSOR] SHT4x sensor recovered and re-initialized."));
      }
    }
  }
  if (sht4Initialized) {
    shtValid = sht4.getEvent(&humidity, &temp);
    if (!shtValid) {
      // Sensor failed during getEvent; flag for re-initialization
      sht4Initialized = false;
    }
  }

  float ntcTemp = readNTC();

  // Error handling: SHT40 Communication / Range validation
  if (!shtValid || isnan(temp.temperature) || isnan(humidity.relative_humidity)) {
    sensorErrorFlags |= ERR_SHT4X_COMM;
  } else {
    sensorErrorFlags &= ~ERR_SHT4X_COMM;
    
    // Verify temperature reading within physical bounds
    if (temp.temperature < SHT4X_MIN_VALID_TEMP || temp.temperature > SHT4X_MAX_VALID_TEMP) {
      sensorErrorFlags |= ERR_SHT4X_RANGE;
      Serial.print("[SAFETY] Out-of-bounds SHT40 temp: "); Serial.print(temp.temperature, 1); Serial.println(" C");
    } else {
      sensorErrorFlags &= ~ERR_SHT4X_RANGE;
    }

    // Rate-of-change check: Sudden jump greater than threshold indicates bad wiring
    if (lastTemp > 0.0f && fabsf(temp.temperature - lastTemp) > MAX_TEMP_CHANGE) {
      sensorErrorFlags |= ERR_TEMP_RATE_LIMIT;
      safetyTriggered = true;
      Serial.print("[SAFETY] Erratic temperature delta detected! (Delta: "); Serial.print(fabsf(temp.temperature - lastTemp), 1); Serial.println(" C)");
    }

    // Absolute maximum over-temperature trip
    if (temp.temperature > maxSafeChamberTemp) {
      safetyTriggered = true;
      Serial.print("[SAFETY] SHT40 Chamber over-temperature threshold exceeded: "); Serial.print(temp.temperature, 1); Serial.println(" C!");
    }

    lastTemp = temp.temperature;
  }

  // Error handling: NTC heater element / bed over-temperature
  // NTC directly measures the heating element / heater bed which legitimately operates hotter than the ambient chamber.
  if (ntcTemp > 0.0f && ntcTemp > MAX_SAFE_NTC_TEMP) {
    safetyTriggered = true;
    Serial.print("[SAFETY] NTC element over-temperature threshold exceeded: "); Serial.print(ntcTemp, 1); Serial.print(" C (Trip limit: "); Serial.print((float)MAX_SAFE_NTC_TEMP, 1); Serial.println(" C)!");
  }

  // Trigger safety shutdown actions
  if (safetyTriggered) {
    digitalWrite(HEATER_PIN, LOW);
    setHeaterPWM(0);
    setFanPWM(255);
    Serial.println(F("[SAFETY] CRITICAL INTERLOCK ENGAGED: Heater disabled, Fan at 100%!"));
    return true;
  }

  return false;
}

const char* getThermalSecurityStateString() {
  switch (thermalSecurityState) {
    case THERMAL_SEC_NORMAL:     return "NORMAL";
    case THERMAL_SEC_PROTECTION: return "PROTECTION";
    case THERMAL_SEC_COOLDOWN:   return "COOLDOWN";
    default:                     return STR_UNKNOWN;
  }
}

// ============================================================================
// THERMAL SECURITY MONITORING STATE MACHINE (100ms CADENCE)
// ============================================================================
void updateThermalSecurityMonitor() {
  static unsigned long protectionEnteredTime = 0;
  static unsigned long cooldownEnteredTime = 0;
  static const unsigned long PROTECTION_CONFIRM_MS = 3000UL;
  static const unsigned long THERMAL_COOLDOWN_MS   = 15000UL;

  if (safetyBypassActive) {
    thermalSecurityState = THERMAL_SEC_NORMAL;
    return;
  }

  sensors_event_t humidity, temp;
  bool shtValid = sht4ReadValid(&humidity, &temp);
  float ntcTemp = readNTC();

  bool chamberOverTemp = (shtValid && !isnan(temp.temperature) && temp.temperature > maxSafeChamberTemp);
  bool ntcOverTemp = (ntcTemp > 0.0f && ntcTemp > MAX_SAFE_NTC_TEMP);
  bool sensorFault = (sensorErrorFlags != SENSOR_OK);
  bool criticalCondition = (chamberOverTemp || ntcOverTemp || sensorFault);

  unsigned long now = millis();

  switch (thermalSecurityState) {
    case THERMAL_SEC_NORMAL:
      if (criticalCondition || safetyTriggered) {
        thermalSecurityState = THERMAL_SEC_PROTECTION;
        protectionEnteredTime = now;
        safetyTriggered = true;
        digitalWrite(HEATER_PIN, LOW);
        setHeaterPWM(0);
        setFanPWM(255);
        Serial.println(F("[THERMAL-SEC] NORMAL -> PROTECTION: Safety limit or sensor fault detected!"));
      }
      break;

    case THERMAL_SEC_PROTECTION:
      safetyTriggered = true;
      digitalWrite(HEATER_PIN, LOW);
      setHeaterPWM(0);
      setFanPWM(255);
      if (now - protectionEnteredTime >= PROTECTION_CONFIRM_MS) {
        thermalSecurityState = THERMAL_SEC_COOLDOWN;
        cooldownEnteredTime = now;
        Serial.println(F("[THERMAL-SEC] PROTECTION -> COOLDOWN: Forcing active cooldown."));
      }
      break;

    case THERMAL_SEC_COOLDOWN:
      safetyTriggered = true;
      digitalWrite(HEATER_PIN, LOW);
      setHeaterPWM(0);
      setFanPWM(255);
      if (criticalCondition) {
        cooldownEnteredTime = now;
      } else if (now - cooldownEnteredTime >= THERMAL_COOLDOWN_MS) {
        thermalSecurityState = THERMAL_SEC_NORMAL;
        safetyTriggered = false;
        sensorErrorFlags = SENSOR_OK;
        Serial.println(F("[THERMAL-SEC] COOLDOWN -> NORMAL: Thermal conditions safe, recovery complete."));
      }
      break;
  }
}

// ============================================================================
// HEATER RUNAWAY / NOT-HEATING CHECK
// Heater driven hard (>= 80 % of the cap) for 60 s while the outlet air is not even
// 5 C warmer than the box: the heater (or its supply/fuse) is not working.
// ============================================================================
static void checkHeaterRunaway(float boxT, float ntc) {
  static unsigned long hardSince = 0;
  bool hard = heaterPwmOut >= (MAX_HEATER_PWM * 8) / 10;
  if (!hard || ntc > boxT + 5.0f) { hardSince = 0; return; }
  if (hardSince == 0) { hardSince = millis(); return; }
  if (millis() - hardSince > 60000UL) {
    hardSince = 0;
    safetyTriggered = true;
    sensorErrorFlags |= ERR_THERMAL_RUNAWAY;
    if (tuneActive()) { tuneAbort(); currentSystemState = SYSTEM_OFF; }
    Serial.println(F("[SAFETY] HEATER NOT HEATING: 60 s at high power, outlet air not warmer than the box!"));
    digitalWrite(HEATER_PIN, LOW);
    setHeaterPWM(0);
    setFanPWM(255);
  }
}

// ============================================================================
// MAIN DEHUMIDIFICATION & TEMPERATURE CONTROL LOOP
// ============================================================================
void runDehumidificationLogic(unsigned long &cooldownStartTimeRef, unsigned long &bootTestStartTimeRef) {
  if (manualControlActive) {
    setHeaterPWM(manualHeaterPWM);
    setFanPWM(manualFanPWM);
    return;
  }

  // Check safety trips first before enabling heating element
  if (checkSafetyShutdown()) return;

  // Initial 21-second boot-up full-power run (30% reduced from 30s) for fans and heater, then switch off
  if (bootTestActive) {
    if (uiSplashActive()) {
      setHeaterPWM(0);
      setFanPWM(0);
      return;
    }
    if (bootTestStartTimeRef == 0) {
      bootTestStartTimeRef = millis();
      Serial.println(F("[BOOT] Running fans and heater at full power for 21 seconds..."));
    }
    if (millis() - bootTestStartTimeRef < 21000UL) {
      setHeaterPWM(MAX_HEATER_PWM);
      setFanPWM(255);
      return;
    } else {
      bootTestActive = false;
      setHeaterPWM(0);
      setFanPWM(0);
      currentSystemState = SYSTEM_OFF;
      Serial.println(F("[BOOT] 21-second boot-up run complete. Fans and heater switched off."));
    }
  }

  // Cool-down fan run requested by stopDrying() or by a finished cycle
  if (s_pendingCooldown) {
    s_pendingCooldown = false;
    isCooldown = true;
    cooldownStartTimeRef = millis();
  }

  if (currentSystemState != SYSTEM_ON || isCooldown) {
    setHeaterPWM(0);
    updateFanSpeed(0, cooldownStartTimeRef);
    return;
  }

  // Sample SHT4x and NTC sensors
  sensors_event_t humidity, temp;
  bool gotEvent = sht4ReadValid(&humidity, &temp);

  // Sensor reading failure guard
  if (!gotEvent || isnan(temp.temperature)) {
    setHeaterPWM(0);
    updateFanSpeed(0, cooldownStartTimeRef);
    Serial.println(F("[CONTROL] WARNING: Sensor read failed during active heating cycle. Heater disabled."));
    return;
  }

  float ntc = readNTC();

  // ---- Autocalibrate heater ------------------------------------------------
  if (tuneActive()) {
    int out = tuneStep(temp.temperature, ntc, heaterPwmOut);
    if (!tuneActive()) {                    // finished, failed or aborted this step
      currentSystemState = SYSTEM_OFF;
      s_pendingCooldown = true;
      out = 0;
    }
    setHeaterPWM(out);
    updateFanSpeed(heaterPwmOut, cooldownStartTimeRef);
    checkHeaterRunaway(temp.temperature, ntc);
    return;
  }

  // Timer (both modes; 0 = indefinite, only selectable in Target Humidity mode)
  bool timeExpired = (targetTimeSeconds > 0) && ((millis() - dryingStartTime) >= targetTimeSeconds * 1000UL);
  float rh = humidity.relative_humidity;
  bool humReached = (currentDryMode == DRY_MODE_TARGET_HUM) && !isnan(rh) && rh <= targetHumidity;

  if (timeExpired || (HUM_MODE_STOP_AT_TARGET && humReached)) {
    currentSystemState = SYSTEM_STANDBY;
    dryCycleFinished = true;
    s_pendingCooldown = true;
    setHeaterPWM(0);
    Serial.println(timeExpired ? F("[CONTROL] Dry timer finished. Moving to STANDBY.")
                               : F("[CONTROL] Target humidity reached. Moving to STANDBY."));
    return;
  }

  // Box setpoint per mode. Max. Temperature caps both modes.
  float boxSp;
  if (currentDryMode == DRY_MODE_TARGET_TEMP) {
    boxSp = fminf(targetTemp, maxDryTemp);
  } else {
    // Target Humidity: heat at the max temperature while RH is above target,
    // rest the heater once reached, resume after HUM_MODE_HYSTERESIS %RH rise.
    if (humReached) s_humHold = true;
    else if (!isnan(rh) && rh >= targetHumidity + HUM_MODE_HYSTERESIS) s_humHold = false;
    boxSp = maxDryTemp;
  }
  bool rest = (currentDryMode == DRY_MODE_TARGET_HUM) && s_humHold;

  // Box loop (SHT40) asks for heat, outlet loop (NTC) limits it, hard cut in setHeaterPWM.
  int output = heaterCtlCompute(temp.temperature, boxSp, ntc, rest);
  setHeaterPWM(output);
  updateFanSpeed(heaterPwmOut, cooldownStartTimeRef);
  checkHeaterRunaway(temp.temperature, ntc);
}

bool isBootTestActive() {
  return bootTestActive;
}

unsigned long getBootTestRemainingSeconds(unsigned long bootTestStartTimeRef) {
  if (!bootTestActive || bootTestStartTimeRef == 0) return 0;
  unsigned long elapsed = millis() - bootTestStartTimeRef;
  if (elapsed >= 21000UL) return 0;
  return (21000UL - elapsed + 999UL) / 1000UL;
}
