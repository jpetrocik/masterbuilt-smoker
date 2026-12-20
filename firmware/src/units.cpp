#include <math.h>
#include "units.h"
#include "settings.h"

int units_toLocalTemperature(double celsius)
{
  if (settings_get().displayUnit == DISPLAY_UNIT_F)
  {
    return lround(celsius * 1.8 + 32);
  }
  return lround(celsius);
}
