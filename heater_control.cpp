#include "heater_control.h"
#include "config.h"
#include "control.h"
#include "serial_log.h"

#define CTL_DT_S 0.1f   // control step (runDehumidificationLogic runs every 100 ms)

// ============================================================================
// Gains (box loop lives in heaterPID; outlet loop here)
// ============================================================================
static float s_outKp = HEATER_OUTLET_KP;
static float s_outKi = HEATER_OUTLET_KI;
static float s_outInt = 0.0f;
static bool s_limiting = false;
static bool s_boost = true;
static bool s_cut = false;
#define CAL_OUTLET 0x01
#define CAL_BOX    0x02
static uint8_t s_calFlags = 0;     // which loops have been autocalibrated

#define TUNE_MAGIC   0x7A3Cu
#define TUNE_VERSION 1
struct __attribute__((packed)) StoredTune {
  uint16_t magic;
  uint8_t version;
  uint8_t flags;      // CAL_OUTLET | CAL_BOX (0 in data from before the split = both)
  float boxKp, boxKi, outKp, outKi;
};

static bool gainsSane(float kp, float ki) {
  return !isnan(kp) && !isnan(ki) && kp > 0.01f && kp < 500.0f && ki >= 0.0f && ki < 100.0f;
}

void heaterCtlInit() {
  StoredTune t;
  EEPROM.get(EEPROM_HEATER_TUNE_ADDR, t);
  if (t.magic == TUNE_MAGIC && t.version == TUNE_VERSION) {
    uint8_t flags = t.flags ? t.flags : (CAL_OUTLET | CAL_BOX);
    if ((flags & CAL_OUTLET) && gainsSane(t.outKp, t.outKi)) {
      s_outKp = t.outKp;
      s_outKi = t.outKi;
      s_calFlags |= CAL_OUTLET;
    }
    if ((flags & CAL_BOX) && gainsSane(t.boxKp, t.boxKi)) {
      heaterPID.Kp = t.boxKp;
      heaterPID.Ki = t.boxKi;
      heaterPID.Kd = 0;
      s_calFlags |= CAL_BOX;
    }
  }
#if SERIAL_LOG_VERBOSE
  Serial.print(F("[HEATER] Heater (outlet) loop: "));
  Serial.println((s_calFlags & CAL_OUTLET) ? F("autocalibrated") : F("default gains"));
  Serial.print(F("[HEATER] Box loop: "));
  Serial.println((s_calFlags & CAL_BOX) ? F("autocalibrated") : F("default gains"));
  Serial.print(F("[HEATER] Box Kp/Ki=")); Serial.print(heaterPID.Kp, 3); Serial.print('/'); Serial.print(heaterPID.Ki, 4);
  Serial.print(F("  Outlet Kp/Ki=")); Serial.print(s_outKp, 3); Serial.print('/'); Serial.println(s_outKi, 4);
#endif
}

// Stores both loops' current gains; `newFlag` marks the loop that was just calibrated.
static void saveGains(uint8_t newFlag) {
  s_calFlags |= newFlag;
  StoredTune t;
  t.magic = TUNE_MAGIC;
  t.version = TUNE_VERSION;
  t.flags = s_calFlags;
  t.boxKp = heaterPID.Kp;
  t.boxKi = heaterPID.Ki;
  t.outKp = s_outKp;
  t.outKi = s_outKi;
  EEPROM.put(EEPROM_HEATER_TUNE_ADDR, t);
#if defined(ESP32) || defined(ESP8266)
  EEPROM.commit();
#endif
}

void heaterGains(float &boxKp, float &boxKi, float &outKp, float &outKi) {
  boxKp = heaterPID.Kp; boxKi = heaterPID.Ki; outKp = s_outKp; outKi = s_outKi;
}

bool heaterGainsCalibrated() { return s_calFlags != 0; }
bool heaterOutletCalibrated() { return s_calFlags & CAL_OUTLET; }
bool heaterBoxCalibrated() { return s_calFlags & CAL_BOX; }

void heaterCtlReset() {
  heaterPID.integral = 0;
  s_outInt = MAX_HEATER_PWM;   // limiter starts fully open
  s_boost = true;
  s_limiting = false;
}

bool heaterOutletCutActive() { return s_cut; }

// The outlet air is held HEATER_OUTLET_MARGIN_C below the user's Max. air temp.
float heaterOutletSetpoint() {
  return maxAirTemp - HEATER_OUTLET_MARGIN_C;
}

// ============================================================================
// Hard outlet limit (called from setHeaterPWM for every heater write)
// ============================================================================
bool heaterOutletCut(float ntc) {
  if (ntc <= -100.0f) return true;    // no valid outlet reading: no heat
  if (s_cut) {
    if (ntc <= maxAirTemp - 5.0f) {
      s_cut = false;
      LOG_INFO(Serial.println(F("[HEATER] Outlet air cooled, heater on")));
    }
  } else if (ntc >= maxAirTemp) {
    s_cut = true;
    // normal air-limit cut (the UI shows LIM): logged in verbose mode only
    LOG_INFO(Serial.print(F("[HEATER] Outlet air ")); serialPrintFixed1(ntc); Serial.println(F(" C: heater off")));
  }
  return s_cut;
}

// Clamp to lo..hi. One shared copy: each inline float constrain() costs ~100 bytes on the Nano.
static __attribute__((noinline)) float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
// Clamp to the heater duty range 0..MAX_HEATER_PWM
static float clampDuty(float v) { return clampf(v, 0.0f, MAX_HEATER_PWM); }

// ============================================================================
// Box loop: the same PI(D) step as GyverPID::getResult() (direction NORMAL, mode
// ON_ERROR, limits 0..MAX_HEATER_PWM, dt 100 ms), on heaterPID's gains and state.
// Written out here so it shares clampDuty() (~0.4 KB smaller on the Nano).
// ============================================================================
static float boxPidStep() {
  static float prevInput = 0;
  float error = heaterPID.setpoint - heaterPID.input;
  float deltaInput = prevInput - heaterPID.input;
  prevInput = heaterPID.input;
  float out = error * heaterPID.Kp + deltaInput * heaterPID.Kd / CTL_DT_S;
  heaterPID.integral = clampDuty(heaterPID.integral + error * heaterPID.Ki * CTL_DT_S);
  heaterPID.output = clampDuty(out + heaterPID.integral);
  return heaterPID.output;
}

// ============================================================================
// Outlet limiter: PI on the NTC with tracking anti-windup
// ============================================================================
static float outletLimit(float ntc, float demand) {
  float e = heaterOutletSetpoint() - ntc;
  float p = s_outKp * e;
  float iNext = clampDuty(s_outInt + s_outKi * e * CTL_DT_S);
  float lim = clampDuty(p + iNext);
  if (lim < demand) {
    s_outInt = iNext;                 // limiting: integrate normally
    s_limiting = true;
    return lim;
  }
  // Not limiting: track the applied output (anti-windup). The P term then trims the heater
  // progressively while the air approaches its setpoint, which keeps the PTC's heat soak
  // (air keeps warming for a few seconds after the heater backs off) below the hard limit.
  s_outInt = clampDuty(demand - p);
  s_limiting = false;
  return demand;
}

bool heaterOutletLimiting() { return s_limiting; }

// Boost latches off once the box is within the band, so it can't fight the PI around the
// band edge; it re-arms only after a big drop (lid opened, setpoint raised).
static bool boostActive(float error) {
  if (s_boost && error <= HEATER_BOOST_BAND_C) s_boost = false;
  else if (!s_boost && error > 3.0f * HEATER_BOOST_BAND_C) s_boost = true;
  return s_boost;
}

uint8_t heaterCtlCompute(float boxT, float boxSp, float ntc) {
  float demand;
  float iPrev = heaterPID.integral;
  bool pidRan = false;
  heaterPID.setpoint = boxSp;
  heaterPID.input = boxT;

  if (boostActive(boxSp - boxT)) {
    heaterPID.integral = 0;           // no wind-up during boost
    demand = MAX_HEATER_PWM;
  } else {
    demand = boxPidStep();
    pidRan = true;
  }

  float applied = outletLimit(ntc, demand);
  // Outlet loop holding back: freeze the box integrator (no wind-up, no overshoot later).
  if (s_limiting && pidRan) heaterPID.integral = iPrev;
  heaterPID.output = applied;
  return (uint8_t)lroundf(applied);
}

// ============================================================================
// Autocalibrate: relay feedback test
// ============================================================================
#define TUNE_CYCLES          3        // measured cycles (after 1 warm-up cycle)
#define TUNE_MAX_CYCLES      8
#define TUNE_OUTLET_HYST     0.5f
#define TUNE_BOX_HYST        0.3f
#define TUNE_OUTLET_TIMEOUT  (20UL * 60UL * 1000UL)
#define TUNE_BOX_TIMEOUT     (180UL * 60UL * 1000UL)

static TuneState s_tune = TUNE_IDLE;
static const char* s_tuneMsg = "";

// One measured oscillation cycle
struct RelayCycle {
  float amp;              // amplitude (C, half peak-to-peak)
  float per;              // period (s)
  float hiOut;            // mean heater duty during the high phase
};

struct Relay {
  float sp, hyst;
  bool high;
  unsigned long phaseStart;
  unsigned long lastHighStart;
  bool haveHighStart;
  float pvMax, pvMin;
  uint32_t outSum;        // sum of the applied duty during the high phase of this cycle (exact integer sum)
  uint32_t outN;          // number of samples in outSum (100 ms each)
  uint8_t cyclesSeen;     // completed cycles incl. the warm-up cycle
  uint8_t nMeas;
  RelayCycle cyc[TUNE_MAX_CYCLES];   // newest last
};
static Relay s_r;
static float s_prevOutKp, s_prevOutKi;   // restored if the run fails / is aborted
static unsigned long s_stallSince = 0;
static float s_stallRefNtc = -999.0f;

// Start a new cycle: reset the peak detector and the duty average
static void relayNewCycle() {
  s_r.pvMax = -1000; s_r.pvMin = 1000;
  s_r.outSum = 0; s_r.outN = 0;
}

static void relayBegin(float sp, float hyst) {
  memset(&s_r, 0, sizeof(s_r));
  s_r.sp = sp;
  s_r.hyst = hyst;
  s_r.high = true;
  s_r.phaseStart = millis();
  relayNewCycle();
}

// Returns true when enough consistent cycles are measured.
static bool relayUpdate(float pv, uint8_t lastApplied) {
  unsigned long now = millis();
  if (pv > s_r.pvMax) s_r.pvMax = pv;
  if (pv < s_r.pvMin) s_r.pvMin = pv;
  if (s_r.high) { s_r.outSum += lastApplied; s_r.outN++; }

  if (s_r.high && pv > s_r.sp + s_r.hyst) {
    s_r.high = false;
  } else if (!s_r.high && pv < s_r.sp - s_r.hyst) {
    // Start of a new high phase = end of a full cycle
    if (s_r.haveHighStart && ++s_r.cyclesSeen >= 2) {      // cycle 1 starts from ambient: discard
      if (s_r.nMeas >= TUNE_MAX_CYCLES) {                    // window full: drop the oldest
        memmove(s_r.cyc, s_r.cyc + 1, sizeof(RelayCycle) * (TUNE_MAX_CYCLES - 1));
      } else {
        s_r.nMeas++;
      }
      RelayCycle &c = s_r.cyc[s_r.nMeas - 1];
      c.amp = (s_r.pvMax - s_r.pvMin) / 2.0f;
      c.per = (now - s_r.lastHighStart) / 1000.0f;
      c.hiOut = s_r.outN ? (float)s_r.outSum / s_r.outN : 0;
#if SERIAL_LOG_VERBOSE
      Serial.print(F("[TUNE] cycle ")); Serial.print(s_r.nMeas);
      Serial.print(F(": amplitude ")); Serial.print(c.amp, 2);
      Serial.print(F(" C, period ")); Serial.print(c.per, 1);
      Serial.print(F(" s, heater ")); Serial.println(c.hiOut, 0);
#endif
    }
    s_r.haveHighStart = true;
    s_r.lastHighStart = now;
    s_r.high = true;
    relayNewCycle();

    if (s_r.nMeas >= TUNE_CYCLES) {
      // last TUNE_CYCLES amplitudes must agree within 40 %
      float mn = 1e9f, mx = 0;
      for (uint8_t k = s_r.nMeas - TUNE_CYCLES; k < s_r.nMeas; k++) {
        mn = fminf(mn, s_r.cyc[k].amp);
        mx = fmaxf(mx, s_r.cyc[k].amp);
      }
      if (mn > 0 && mx / mn < 1.4f) return true;
    }
  }
  return false;
}

// Tyreus-Luyben PI from the last TUNE_CYCLES cycles. false = measurement unusable.
static bool relayGains(float &kp, float &ki) {
  float amp = 0, per = 0, hi = 0;
  for (uint8_t k = s_r.nMeas - TUNE_CYCLES; k < s_r.nMeas; k++) {
    amp += s_r.cyc[k].amp; per += s_r.cyc[k].per; hi += s_r.cyc[k].hiOut;
  }
  amp /= TUNE_CYCLES; per /= TUNE_CYCLES; hi /= TUNE_CYCLES;
  float d = hi / 2.0f;                       // relay swings 0 .. hi
  if (amp < 0.1f || per < 1.0f || d < 5.0f) return false;
  float ku = 4.0f * d / (3.14159265f * amp);
  kp = ku / 3.2f;
  ki = kp / (2.2f * per);
#if SERIAL_LOG_VERBOSE
  Serial.print(F("[TUNE] Ku=")); Serial.print(ku, 2); Serial.print(F(" Pu=")); Serial.print(per, 1);
  Serial.print(F(" s -> Kp=")); Serial.print(kp, 3); Serial.print(F(" Ki=")); Serial.println(ki, 4);
#endif
  return gainsSane(kp, ki);
}

bool tuneStart(float boxT, bool box) {
  s_prevOutKp = s_outKp;
  s_prevOutKi = s_outKi;
  s_tuneMsg = "";
  heaterCtlReset();
  float sp;
  s_stallSince = 0;
  s_stallRefNtc = -999.0f;
  if (!box) {
    // Heater (outlet air) loop: relay around a reachable point (at most 50 C)
    sp = clampf(fmaxf(heaterOutletSetpoint() - 9.0f, boxT + 8.0f), 30.0f, fminf(50.0f, heaterOutletSetpoint() - 5.0f));
    relayBegin(sp, TUNE_OUTLET_HYST);
    s_tune = TUNE_OUTLET;
  } else {
    // Box loop: relay on the SHT40, heat limited by the current outlet loop
    // relay point: 30 C .. 45 C, and reachable with the air limit (Max. air temp - 10 >= 30 C)
    sp = clampf(boxT + 8.0f, 30.0f, fminf(45.0f, maxAirTemp - 10.0f));
    relayBegin(sp, TUNE_BOX_HYST);
    s_tune = TUNE_BOX;
  }
#if SERIAL_LOG_VERBOSE
  Serial.print(box ? F("[TUNE] Box calibration, relay at ") : F("[TUNE] Heater (outlet air) calibration, relay at "));
  Serial.print(sp, 1); Serial.println(F(" C"));
  if (box && !(s_calFlags & CAL_OUTLET)) Serial.println(F("[TUNE] Note: heater loop not calibrated yet (run Autocal. heater first for best results)."));
#endif
  return true;
}

// Run ended without new gains: put the previous outlet gains back
static void tuneEnd(TuneState state, const char* msg) {
  s_tune = state;
  s_tuneMsg = msg;
  s_outKp = s_prevOutKp;
  s_outKi = s_prevOutKi;
}

void tuneAbort() {
  if (tuneActive()) {
    tuneEnd(TUNE_ABORTED, "Cal. aborted");
    Serial.println(F("[TUNE] Aborted."));
  }
}

bool tuneActive() { return s_tune == TUNE_OUTLET || s_tune == TUNE_BOX; }
TuneState tuneState() { return s_tune; }
void tuneClearResult() { if (!tuneActive()) { s_tune = TUNE_IDLE; s_tuneMsg = ""; } }
uint8_t tuneCycle() { return s_r.nMeas; }
uint8_t tuneCyclesNeeded() { return TUNE_CYCLES; }
float tuneRelaySetpoint() { return s_r.sp; }
unsigned long tunePhaseElapsedS() { return (millis() - s_r.phaseStart) / 1000UL; }
const char* tuneResultText() { return s_tuneMsg; }

static void tuneFail(const char* msg) {
  tuneEnd(TUNE_FAILED, msg);
  Serial.print(F("[TUNE] Failed: ")); Serial.println(msg);
}

uint8_t tuneStep(float boxT, float ntc, uint8_t lastApplied) {
  if (!tuneActive()) return 0;
  bool box = (s_tune == TUNE_BOX);      // false: heater (outlet air) loop
  unsigned long elapsed = millis() - s_r.phaseStart;

  if (relayUpdate(box ? boxT : ntc, lastApplied)) {
    float kp, ki;
    if (!relayGains(kp, ki)) { tuneFail("Cal. failed"); return 0; }
    if (box) {
      heaterPID.Kp = kp;
      heaterPID.Ki = ki;
      heaterPID.Kd = 0;
    } else {
      s_outKp = kp;
      s_outKi = ki;
      s_outInt = MAX_HEATER_PWM;
    }
    saveGains(box ? CAL_BOX : CAL_OUTLET);
    s_tune = TUNE_DONE;
    s_tuneMsg = box ? "Box cal. done" : "Heater cal. done";
    LOG_INFO(Serial.println(box ? F("[TUNE] Box loop done, gains saved.") : F("[TUNE] Heater loop done, gains saved.")));
    return 0;
  }
  if (elapsed > (box ? TUNE_BOX_TIMEOUT : TUNE_OUTLET_TIMEOUT)) { tuneFail("Cal. timeout"); return 0; }
  if (!box && s_r.high) {
    unsigned long now = millis();
    if (s_stallSince == 0 || ntc > s_stallRefNtc + 0.5f) {
      s_stallSince = now;
      s_stallRefNtc = ntc;
    } else if (now - s_stallSince >= 180000UL) {
      // "Can't reach XX C" with the actual relay point (30..50 C, always 2 digits)
      static char reachMsg[] = "Can't reach 00 C";
      uint8_t t = (uint8_t)lroundf(s_r.sp);
      reachMsg[12] = '0' + t / 10;
      reachMsg[13] = '0' + t % 10;
      tuneFail(reachMsg);
      return 0;
    }
  } else {
    s_stallSince = 0;
  }
  if (!s_r.high) return 0;
  // High phase. Heater loop: full power. Box loop: as much heat as the outlet limit
  // allows (same as normal operation).
  return box ? (uint8_t)lroundf(outletLimit(ntc, MAX_HEATER_PWM)) : MAX_HEATER_PWM;
}
