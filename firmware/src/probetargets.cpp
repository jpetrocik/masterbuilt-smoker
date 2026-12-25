#include "probetargets.h"

bool probeTargets_allReached(const double targets[], const bool atTarget[], uint8_t count)
{
  bool anyTarget = false;
  for (uint8_t i = 0; i < count; i++)
  {
    if (targets[i] <= 0)
    {
      continue;
    }
    if (!atTarget[i])
    {
      return false;
    }
    anyTarget = true;
  }
  return anyTarget;
}
