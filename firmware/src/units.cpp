#include <math.h>
#include "config.h"
#include "units.h"

int units_toLocalTemperature(double celsius)
{
#ifdef FAHRENHEIT
  return lround(celsius * 1.8 + 32);
#else
  return lround(celsius);
#endif
}

double units_fromLocalTemperature(double localTemperature)
{
#ifdef FAHRENHEIT
  return (localTemperature - 32) / 1.8;
#else
  return localTemperature;
#endif
}

const char *units_symbol()
{
#ifdef FAHRENHEIT
  return "F";
#else
  return "C";
#endif
}
