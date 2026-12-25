#include "probetargets.h"

bool probeTargets_reached(const double targets[], const bool atTarget[], uint8_t count, bool all)
{
  bool anyReached = false;
  for (uint8_t i = 0; i < count; i++)
  {
    if (targets[i] <= 0)
    {
      continue;
    }
    if (!atTarget[i] && all)
    {
      return false;
    }
    anyReached |= atTarget[i];
  }
  return anyReached;
}
