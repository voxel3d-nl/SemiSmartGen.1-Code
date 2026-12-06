#ifndef CONTROL_HELPERS_H
#define CONTROL_HELPERS_H

#include <Arduino.h>
#include "user_config.h"
#include "control.h"

int readNTC_ADC();
float readNTC();
const char* getSensorErrorString();

#endif
