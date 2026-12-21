#ifndef HEATER_CONTROL_H
#define HEATER_CONTROL_H

// ============================================================================
// Heater control: two loops plus a hard limit
//
//   box loop     SHT40 (box temperature) -> heater demand        (heaterPID, PI)
//   outlet loop  NTC (air behind the heater) -> heater limit     (PI, holds Max. air temp - MARGIN)
//   heater = min(box demand, outlet limit)
//
//   Hard limit: NTC >= maxAirTemp (Max. air temp setting) switches the heater off (any code path,
//   enforced in setHeaterPWM), until the air is 5 C below the limit again.
//
// Autocalibrate (two separate runs): relay (Astrom-Hagglund) test on either the heater
// (outlet air, NTC) loop or the box (SHT40) loop. PI gains via Tyreus-Luyben, saved to EEPROM.
// ============================================================================

#include <Arduino.h>

void heaterCtlInit();     // load calibrated gains (call after initControlPins)
void heaterCtlReset();    // new drying cycle: clear integrators, boost on

// Hard outlet limit. true = heater must be off. ntc <= -100 (no valid reading) also cuts.
bool heaterOutletCut(float ntc);
float heaterOutletSetpoint();   // maxAirTemp - HEATER_OUTLET_MARGIN_C
bool heaterOutletCutActive();   // read-only: hard cut currently latched

// Normal control step (every 100 ms): box loop towards boxSp, limited by the outlet loop.
uint8_t heaterCtlCompute(float boxT, float boxSp, float ntc);
bool heaterOutletLimiting();    // true while the outlet loop is holding the heater back

// ---- Autocalibrate ---------------------------------------------------------
enum TuneState : uint8_t { TUNE_IDLE, TUNE_OUTLET, TUNE_BOX, TUNE_AIR_LIMIT, TUNE_DONE, TUNE_FAILED, TUNE_ABORTED };
// TUNE_OUTLET = "Autocal. heater", TUNE_BOX = "Autocal. box", TUNE_AIR_LIMIT = "Autocal. air limit"

bool tuneStart(float boxT, TuneState mode);
void tuneAbort();
bool tuneActive();              // TUNE_OUTLET or TUNE_BOX
TuneState tuneState();
void tuneClearResult();         // forget DONE/FAILED/ABORTED (e.g. on a new drying cycle)
uint8_t tuneStep(float boxT, float ntc, uint8_t lastApplied);   // every 100 ms while active
// Progress for the UI
uint8_t tuneCycle();            // completed measurement cycles in this phase
uint8_t tuneCyclesNeeded();
float tuneRelaySetpoint();
unsigned long tunePhaseElapsedS();
const char* tuneResultText();   // short text for the IDLE header after a run

// Active gains (for the Info page / logging)
void heaterGains(float &boxKp, float &boxKi, float &outKp, float &outKi);
bool heaterGainsCalibrated();   // any loop
bool heaterOutletCalibrated();
bool heaterBoxCalibrated();
bool heaterAirLimitCalibrated();
uint8_t heaterAirLimitC();      // 0 if not calibrated, else calibrated limit in C

#endif
