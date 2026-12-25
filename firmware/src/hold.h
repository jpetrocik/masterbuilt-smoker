#ifndef HOLD_H
#define HOLD_H

#include <stdint.h>

// Auto-Hold: once the chosen probe reaches its target, the cabinet target drops
// to the hold temperature. Per-cook state (RAM and the RTC resume, never NVS).
// C library and config.h only, so it builds and is tested on the host
// (pio test -e native).

struct HoldState
{
  uint8_t probe = 0;   // 0 off, 1..PROBE_COUNT
  double temp = 0;     // °C; 0 off, HOLD_MIN_TEMP..MAX_TEMP
  bool active = false; // triggered: the cabinet target is the hold temperature
};

// holdProbe: a whole number; 0 turns Auto-Hold off (hold_clear()),
// 1..PROBE_COUNT is stored, anything else is ignored.
void hold_setProbe(HoldState &hold, const char *text);

// holdTemp: °C with at most one decimal; 0 turns Auto-Hold off (hold_clear()),
// HOLD_MIN_TEMP..MAX_TEMP is stored, anything else is ignored. True when a
// temperature was stored.
bool hold_setTemp(HoldState &hold, const char *text);

// Turns Auto-Hold off.
void hold_clear(HoldState &hold);

// A cabinet target set by hand takes back control from an active hold
// (hold_clear()); an armed hold that has not triggered is kept.
void hold_clearIfActive(HoldState &hold);

// Probe and temperature set: armed or active.
bool hold_isOn(const HoldState &hold);

// Probe and temperature set, not triggered yet.
bool hold_isArmed(const HoldState &hold);

// True when an armed hold's probe is at its target.
bool hold_shouldTrigger(const HoldState &hold, bool probeAtTarget);

#endif // HOLD_H
