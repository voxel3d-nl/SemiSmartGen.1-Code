#!/usr/bin/env python3
"""
Generates the NTC_TABLE in control_helpers.cpp: outlet-air temperature (0.1 C)
for 12-bit ADC values 0, 64, 128, ... 4096. readNTC() interpolates linearly
between the entries instead of evaluating the Beta formula with logf() at run
time (saves ~0.5 KB of flash on the classic Nano).

Circuit: 100k NTC (B3950) from 5 V to A7, 10k from A7 to GND.
Re-run (and paste the output) if the resistor values or the NTC change.
Accuracy vs. the exact formula: see the printed maximum error.
"""
import math

R_SERIES = 10000.0     # NTC_SERIES_RESISTOR
R_NOMINAL = 100000.0   # NTC_NOMINAL_RES
T_NOMINAL = 298.15     # NTC_NOMINAL_TEMP_K
BETA = 3950.0          # NTC_BETA_COEFFICIENT
STEP = 64

def temp_c(adc):
    adc = min(max(adc, 1), 4094)
    r = R_SERIES * ((4095.0 - adc) / adc)
    return 1.0 / (math.log(r / R_NOMINAL) / BETA + 1.0 / T_NOMINAL) - 273.15

table = [round(temp_c(a) * 10) for a in range(0, 4097, STEP)]

def interp(adc):
    i, f = divmod(adc, STEP)
    return (table[i] + (table[i + 1] - table[i]) * f // STEP) / 10.0

for lo, hi in ((10, 130), (-5, 10)):
    err = max(abs(interp(a) - temp_c(a)) for a in range(15, 4076) if lo <= temp_c(a) <= hi)
    print("// max. error %g..%g C: %.2f C" % (lo, hi, err))
print("static const int16_t NTC_TABLE[%d] FLASH_STR = {" % len(table))
for i in range(0, len(table), 11):
    print("  " + ", ".join("%d" % v for v in table[i:i + 11]) + ",")
print("};")
