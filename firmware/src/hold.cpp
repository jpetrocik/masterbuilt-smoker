#include "hold.h"
#include "config.h"
#include "parse.h"

void hold_setProbe(HoldState &hold, const char *text)
{
  long probe;
  if (!parse_wholeNumber(text, probe))
  {
    return;
  }
  if (probe == 0)
  {
    hold_clear(hold);
  }
  else if (probe >= 1 && probe <= PROBE_COUNT)
  {
    hold.probe = (uint8_t)probe;
  }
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

void hold_clearIfActive(HoldState &hold)
{
  if (hold.active)
  {
    hold_clear(hold);
  }
}

bool hold_isOn(const HoldState &hold)
{
  return hold.probe >= 1 && hold.probe <= PROBE_COUNT && hold.temp >= HOLD_MIN_TEMP && hold.temp <= MAX_TEMP;
}

bool hold_isArmed(const HoldState &hold)
{
  return hold_isOn(hold) && !hold.active;
}

bool hold_shouldTrigger(const HoldState &hold, bool probeAtTarget)
{
  return hold_isArmed(hold) && probeAtTarget;
}

// Unplugged (NO_TEMPERATURE) is not above it
static bool hold_probeAboveCoastExit(const HoldState &hold, double probeTemp)
{
  return probeTemp > NO_TEMPERATURE && probeTemp > hold.temp + HOLD_COAST_EXIT_MARGIN;
}

void hold_trigger(HoldState &hold, double probeTemp)
{
  hold.active = true;
  hold.coasting = hold_probeAboveCoastExit(hold, probeTemp);
}

void hold_updateCoast(HoldState &hold, double probeTemp)
{
  hold.coasting = hold.coasting && hold_probeAboveCoastExit(hold, probeTemp);
}

double hold_target(const HoldState &hold)
{
  return hold.coasting ? HOLD_COAST_FLOOR_TEMP : hold.temp;
}

double hold_targetAfterTurnOff(const HoldState &hold, double cabinetTarget)
{
  return hold.coasting ? hold.temp : cabinetTarget;
}
