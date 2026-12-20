#include <math.h>
#include "config.h"
#include "units.h"
#include "settings.h"

static bool units_isFahrenheit()
{
  return settings_get().displayUnit == DISPLAY_UNIT_F;
}

int units_toLocalTemperature(double celsius)
{
  if (units_isFahrenheit())
  {
    return lround(celsius * 1.8 + 32);
  }
  return lround(celsius);
}

double units_fromLocalTemperature(double localTemperature)
{
  if (units_isFahrenheit())
  {
    return (localTemperature - 32) / 1.8;
  }
  return localTemperature;
}

const char *units_symbol()
{
  if (units_isFahrenheit())
  {
    return "F";
  }
  return "C";
}
