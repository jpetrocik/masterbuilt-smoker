#ifndef STATUS_H
#define STATUS_H

#include <Arduino.h>
#include "config.h"

// An abort and why. Reasons: "overTemperature", "cabinetSensor", "reference", "adc".
struct AbortState
{
  bool active = false; // clears only by power-cycling
  const char *reason = "";
};

// current state
struct status_state
{
  // Cabinet. Filtered temperature; NO_TEMPERATURE while there is no reading.
  double temperature = NO_TEMPERATURE;
  double targetTemperature = 0;

  // Probes. NO_TEMPERATURE while unplugged (input not OK).
  double probe[PROBE_COUNT] = {NO_TEMPERATURE, NO_TEMPERATURE, NO_TEMPERATURE, NO_TEMPERATURE};
  double targetProbe[PROBE_COUNT] = {0};
  bool alarmProbe[PROBE_COUNT] = {false};
  char probeLabel[PROBE_COUNT][PROBE_LABEL_LENGTH + 1] = {""}; // saved in NVS (settings.h)

  // Cook: elapsed time since the target went from 0 to non-zero
  bool cookStarted = false;
  unsigned long cookStartTime = 0;

  // Cook timer: the cook ends timerDuration ms after timerStart
  bool timerSet = false;
  unsigned long timerStart = 0;
  unsigned long timerDuration = 0;

  double dutyCycle = 0;
  bool cannotReachTarget = false; // full power below the target for CANNOT_REACH_TARGET_MS; a warning

  AbortState abort;
  const char *bootReason = "";
  bool resumed = false; // this boot resumed a cook (review S1)
};

unsigned long status_timerRemainingSeconds(const status_state *state, unsigned long now);
unsigned long status_cookElapsedSeconds(const status_state *state, unsigned long now);
char *status_stateJson(status_state *state);

#endif
