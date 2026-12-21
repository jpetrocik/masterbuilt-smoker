#include "config.h"
#include "heatwatch.h"

bool heatwatch_update(HeatWatch &watch, double current, double target, unsigned long now)
{
  if (current <= NO_TEMPERATURE)
  {
    return false;
  }

  double stopBelow = target - WATCH_DOG_TEMP_MARGIN;
  if (watch.watching)
  {
    // In the margin, or a lowered target put the checkpoint there
    if (current >= stopBelow || watch.checkpoint >= stopBelow)
    {
      watch.watching = false;
      return false;
    }
    if (current < watch.checkpoint)
    {
      // Wrap-safe for millis(): true from the deadline on
      return (long)(now - watch.deadline) >= 0;
    }
    // Checkpoint reached: the next step starts from here, as a start does
  }

  watch.watching = current + WATCH_DOG_TEMP_INCREASE < stopBelow;
  if (watch.watching)
  {
    watch.checkpoint = current + WATCH_DOG_TEMP_INCREASE;
    watch.deadline = now + WATCH_DOG_TEMP_PERIOD_MS;
  }
  return false;
}

void heatwatch_stop(HeatWatch &watch)
{
  watch.watching = false;
}
