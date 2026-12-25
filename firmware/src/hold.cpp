#include "hold.h"
#include "config.h"
#include "parse.h"
#include "status.h"

bool hold_setProbe(HoldState &hold, const char *text)
{
  long probe;
  if (!parse_wholeNumber(text, probe))
  {
    return false;
  }
  if (probe == 0)
  {
    hold_clear(hold);
    return false;
  }
  if (probe < 1 || probe > PROBE_COUNT)
  {
    return false;
  }
  hold.probe = (uint8_t)probe;
  return true;
}

bool hold_setTemp(HoldState &hold, const char *text)
{
  long tenths;
  if (!parse_tenths(text, tenths))
  {
    return false;
  }
  double temp = tenths / 10.0;
  if (tenths == 0)
  {
    hold_clear(hold);
    return false;
  }
  if (temp < HOLD_MIN_TEMP || temp > MAX_TEMP)
  {
    return false;
  }
  hold.temp = temp;
  return true;
}

void hold_clear(HoldState &hold)
{
  hold = HoldState();
}

bool hold_isActive(const HoldState &hold)
{
  return hold.probe >= 1 && hold.probe <= PROBE_COUNT && hold.temp >= HOLD_MIN_TEMP && hold.temp <= MAX_TEMP;
}

bool hold_isTriggered(const HoldState &hold)
{
  return hold.triggered;
}

bool hold_loop(status_state *state)
{
  HoldState &hold = state->hold;
  if (state->abort.active || state->targetTemperature <= 0 || !hold_isActive(hold) || hold.triggered)
  {
    return false;
  }
  int idx = hold.probe - 1;
  if (state->probe[idx] > NO_TEMPERATURE && state->targetProbe[idx] > 0 && state->probe[idx] > state->targetProbe[idx])
  {
    hold.triggered = true;
    state->targetTemperature = hold.temp;
    return true;
  }
  return false;
}
