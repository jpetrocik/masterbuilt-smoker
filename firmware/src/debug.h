#ifndef DEBUG_H
#define DEBUG_H

#include "config.h"

#ifdef DEBUG_PROBE
#include <Arduino.h>

void debug_sendProbeDebug(int adsDeviceNumber, int input, float volts, float ohms, int state, double temperature);
void debug_sendPidSettings(double kp, double ki, double kd);

#endif
#endif
