#ifndef CONTROL_H
#define CONTROL_H

#include "config.h"
#include "sht4x_lite.h"   // small built-in SHT40 driver (replaces Adafruit_SHT4x, saves ~3 KB flash)
#include <GyverPID.h>
// Servo class is provided by config.h for ESP32, or <Servo.h> for others

// ============================================================================
// SYSTEM STATE & ENUMS
// ============================================================================
enum SystemState {
  SYSTEM_OFF,       // System powered down, heater and active venting off
  SYSTEM_STANDBY,   // Periodic air circulation, waiting for print/activation
  SYSTEM_ON,        // Actively controlling chamber temperature and humidity
  SYSTEM_STEALTH    // Low noise acoustic profile for quiet operation
};

enum DryMode {
  DRY_MODE_TARGET_HUM,   // Heat (up to maxDryTemp) until the chamber RH reaches targetHumidity, then hold it
  DRY_MODE_TARGET_TEMP   // Regulate the chamber to targetTemp (capped at maxDryTemp)
};
// Legacy names
#define DRY_MODE_BY_HUM  DRY_MODE_TARGET_HUM
#define DRY_MODE_BY_TIME DRY_MODE_TARGET_TEMP

// Target Humidity mode behaviour once the target RH is reached:
//   0 = hold: heater off until RH rises HUM_MODE_HYSTERESIS above target, then heat again
//       (runs until the timer ends, or forever with the timer on "indefinite")
//   1 = finish the cycle as soon as the target RH is reached
#ifndef HUM_MODE_STOP_AT_TARGET
#define HUM_MODE_STOP_AT_TARGET 0
#endif
#define HUM_MODE_HYSTERESIS 3.0f

enum ThermalSecurityState {
  THERMAL_SEC_NORMAL,
  THERMAL_SEC_PROTECTION,
  THERMAL_SEC_COOLDOWN
};

// Error flags for component health diagnostics
enum SensorErrorCode {
  SENSOR_OK           = 0,
  ERR_SHT4X_COMM      = (1 << 0),  // I2C communication failure or NaN returned
  ERR_SHT4X_RANGE     = (1 << 1),  // Temp/Hum out of realistic environmental bounds
  ERR_NTC_DISCONNECT  = (1 << 2),  // NTC open circuit (ADC saturated high)
  ERR_NTC_SHORT       = (1 << 3),  // NTC shorted to GND (ADC close to 0)
  ERR_TEMP_RATE_LIMIT = (1 << 4),  // Sudden erratic jump in sensor reading
  ERR_THERMAL_RUNAWAY = (1 << 5)   // Heater active without temperature response
};

// Latest sensor values, refreshed by updateSensors() every 100 ms.
struct ClimateReading {
  float boxTemp;   // SHT40 chamber temperature (C)
  float boxHum;    // SHT40 relative humidity (%)
  float ntc;       // NTC outlet air temperature (C), <= -100 = no valid reading
  bool shtOk;      // boxTemp / boxHum are a valid, plausible reading
};

// ============================================================================
// EXTERN VARIABLES
// ============================================================================
extern ClimateReading climate;
extern Sht4xLite sht4;
#if BOARD_HAS_SERVO
extern Servo mainServo;
#endif
extern SystemState currentSystemState;
extern DryMode currentDryMode;
extern float targetTemp;
extern float targetHumidity;
extern float maxDryTemp;                 // Max. Temperature setting (C), both modes
extern unsigned long targetTimeSeconds;  // drying timer, 0 = indefinite (Target Humidity mode only)
extern uint8_t fanPwmOut;                // last duty written to the fan (0-255)
extern uint8_t heaterPwmOut;             // last duty written to the heater (0-MAX_HEATER_PWM)
extern bool dryCycleFinished;            // set when a cycle ended on its own (timer / target reached)
extern unsigned long dryingStartTime;
extern bool safetyTriggered;
extern bool safetyBypassActive;
extern bool manualControlActive;
extern int manualHeaterPWM;
extern int manualFanPWM;
extern int currentServoAngle;
extern GyverPID heaterPID;
extern uint16_t sensorErrorFlags;
extern uint8_t displayTimeoutMinutes;
extern float maxSafeChamberTemp;
extern ThermalSecurityState thermalSecurityState;
extern bool sht4ReadValid(sensors_event_t* hum, sensors_event_t* temp);   // = climate (compatibility)

// ============================================================================
// FUNCTION PROTOTYPES
// ============================================================================
void initControlPins();
void initSensors();
void sensorsI2cRestart();   // after an I2C bus recovery: start the SHT40 again
void updateSensors();                    // read SHT40 + NTC into `climate` (call every 100 ms, before the logic below)
void runDehumidificationLogic(unsigned long &cooldownStartTimeRef, unsigned long &bootTestStartTimeRef);
bool checkSafetyShutdown();
void updateThermalSecurityMonitor();
const char* getThermalSecurityStateString();
float readNTC();
int readNTC_ADC();
bool startCalibration(bool box);         // IDLE -> autocalibration run: box=false heater loop, box=true box loop
bool startDrying();                      // IDLE -> ON; returns false (refused) while a safety fault is active
void stopDrying();                       // ON -> IDLE (runs the 45 s cool-down fan)
void restartDryTimer();                  // restart the countdown from now
long getDryRemainingSeconds();           // -1 = indefinite / not running
void updateSystemState();
void checkPrinterSync(unsigned long &cooldownStartTimeRef);
void updateFanSpeed(int heaterOutput, unsigned long cooldownStartTimeRef);
void setDirectHeater(int duty);
void setDirectFan(int duty);
void setDirectServo(int angle);
void setSystemModeString(const String& modeStr);
void setPIDParameters(float kp, float ki, float kd, bool persist = true);
void loadPIDParameters();
const char* getSensorErrorString();
bool isBootTestActive();
unsigned long getBootTestRemainingSeconds(unsigned long bootTestStartTimeRef);

#endif
