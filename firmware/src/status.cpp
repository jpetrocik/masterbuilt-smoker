#include "status.h"
#include <ArduinoJson.h>
#include "units.h"

JsonDocument status_statusJson;
char status_jsonBuffer[768];

unsigned long status_timerRemainingSeconds(const status_state *state, unsigned long now)
{
  if (!state->timerSet)
  {
    return 0;
  }

  unsigned long elapsed = now - state->timerStart;
  if (elapsed >= state->timerDuration)
  {
    return 0;
  }
  return (state->timerDuration - elapsed) / 1000;
}

unsigned long status_cookElapsedSeconds(const status_state *state, unsigned long now)
{
  return state->cookStarted ? (now - state->cookStartTime) / 1000 : 0;
}

char *status_stateJson(status_state *state)
{
  unsigned long now = millis();
  char key[24];

  status_statusJson.clear();
  // null while the cabinet has no reading
  if (state->temperature > NO_TEMPERATURE)
  {
    status_statusJson["smokerTemperature"] = units_toLocalTemperature(state->temperature);
  }
  else
  {
    status_statusJson["smokerTemperature"] = nullptr;
  }
  // 0 means no target: sent as 0, not converted (0 °C would be sent as 32 °F)
  status_statusJson["smokerTarget"] = state->targetTemperature > 0 ? units_toLocalTemperature(state->targetTemperature) : 0;
  status_statusJson["cookTimer"] = status_timerRemainingSeconds(state, now);
  status_statusJson["cookTime"] = status_cookElapsedSeconds(state, now);
  status_statusJson["dutyCycle"] = state->dutyCycle;

  for (int i = 0; i < PROBE_COUNT; i++)
  {
    if (state->probe[i] > NO_TEMPERATURE)
    {
      snprintf(key, sizeof(key), "probe%dTemperature", i + 1);
      status_statusJson[key] = units_toLocalTemperature(state->probe[i]);
    }

    snprintf(key, sizeof(key), "probe%dTarget", i + 1);
    status_statusJson[key] = state->targetProbe[i] > 0 ? units_toLocalTemperature(state->targetProbe[i]) : 0;

    snprintf(key, sizeof(key), "probe%dAlarm", i + 1);
    status_statusJson[key] = state->alarmProbe[i];
  }

  // Review S1, S4 and S2a: abortReason only while aborted
  status_statusJson["abort"] = state->abort.active;
  if (state->abort.active)
  {
    status_statusJson["abortReason"] = state->abort.reason;
  }
  status_statusJson["bootReason"] = state->bootReason;
  status_statusJson["resumed"] = state->resumed;

  serializeJson(status_statusJson, status_jsonBuffer, sizeof(status_jsonBuffer));
  return status_jsonBuffer;
}
