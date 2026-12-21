#ifndef HEATWATCH_H
#define HEATWATCH_H

// Heat-up watch, after Marlin's HeaterWatch ("Heating failed"): while the
// cabinet is more than WATCH_DOG_TEMP_MARGIN below the target, it must rise
// WATCH_DOG_TEMP_INCREASE every WATCH_DOG_TEMP_PERIOD_MS. C library and
// config.h only, so it builds and is tested on the host (pio test -e native).

// Zero-initialised: not watching.
struct HeatWatch
{
  bool watching;
  double checkpoint;      // the temperature to reach before the deadline (°C)
  unsigned long deadline; // ms, in the clock of the now passed to heatwatch_update()
};

// Takes one cabinet reading of a running cook (°C). Starts watching when the
// cabinet is more than WATCH_DOG_TEMP_INCREASE below target - WATCH_DOG_TEMP_MARGIN,
// moves the checkpoint up as soon as it is reached and stops once the next one
// would be past target - WATCH_DOG_TEMP_MARGIN. True when the deadline passed
// without reaching the checkpoint. A reading of NO_TEMPERATURE changes nothing.
bool heatwatch_update(HeatWatch &watch, double current, double target, unsigned long now);

// Stops watching; the next heatwatch_update() decides afresh.
void heatwatch_stop(HeatWatch &watch);

#endif // HEATWATCH_H
