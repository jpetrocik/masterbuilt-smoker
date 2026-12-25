#include "status.h"
#include <math.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include "settings.h"

JsonDocument status_statusJson;
char status_jsonBuffer[1024];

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

// °C rounded to one decimal, the unit of every temperature on the wire;
// + 0.0 turns -0.0 (readings just below 0 °C) into 0
static double status_roundToTenth(double celsius)
{
  return round(celsius * 10.0) / 10.0 + 0.0;
}

char *status_stateJson(status_state *state)
{
  unsigned long now = millis();
  char key[24];

  status_statusJson.clear();
  // null while the cabinet has no reading
  if (state->temperature > NO_TEMPERATURE)
  {
    status_statusJson["smokerTemperature"] = status_roundToTenth(state->temperature);
  }
  else
  {
    status_statusJson["smokerTemperature"] = nullptr;
  }
  // 0 means no target
  status_statusJson["smokerTarget"] = state->targetTemperature > 0 ? status_roundToTenth(state->targetTemperature) : 0;
  status_statusJson["cookTimer"] = status_timerRemainingSeconds(state, now);
  status_statusJson["cookTime"] = status_cookElapsedSeconds(state, now);
  status_statusJson["dutyCycle"] = state->dutyCycle;

  for (int i = 0; i < PROBE_COUNT; i++)
  {
    // null while unplugged
    snprintf(key, sizeof(key), "probe%dTemperature", i + 1);
    if (state->probe[i] > NO_TEMPERATURE)
    {
      status_statusJson[key] = status_roundToTenth(state->probe[i]);
    }
    else
    {
      status_statusJson[key] = nullptr;
    }

    snprintf(key, sizeof(key), "probe%dTarget", i + 1);
    status_statusJson[key] = state->targetProbe[i] > 0 ? status_roundToTenth(state->targetProbe[i]) : 0;

    snprintf(key, sizeof(key), "probe%dAlarm", i + 1);
    status_statusJson[key] = state->alarmProbe[i];

    snprintf(key, sizeof(key), "probe%dLabel", i + 1);
    status_statusJson[key] = (const char *)settings_get().probeLabel[i];
  }

  // Auto-Hold: 0 when off
  status_statusJson["holdProbe"] = state->hold.probe;
  status_statusJson["holdTemp"] = state->hold.temp > 0 ? status_roundToTenth(state->hold.temp) : 0;
  status_statusJson["holdActive"] = hold_isActive(state->hold);
  status_statusJson["holdTriggered"] = hold_isTriggered(state->hold);

  // Review S1, S4 and S2a: abortReason only while aborted
  status_statusJson["abort"] = state->abort.active;
  if (state->abort.active)
  {
    status_statusJson["abortReason"] = state->abort.reason;
  }
  status_statusJson["bootReason"] = state->bootReason;
  status_statusJson["resumed"] = state->resumed;

  // Diagnostics
  status_statusJson["rssi"] = WiFi.RSSI();
  status_statusJson["ip"] = WiFi.localIP().toString();
  status_statusJson["uptime"] = now / 1000;

  serializeJson(status_statusJson, status_jsonBuffer, sizeof(status_jsonBuffer));
  return status_jsonBuffer;
}
