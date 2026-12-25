#ifndef HOLD_H
#define HOLD_H

#include <stdint.h>

// Auto-Hold: once the chosen probe reaches its target, the cabinet target drops
// to the hold temperature. Per-cook state (RAM and the RTC resume, never NVS).
// C library, config.h and status.h only, so it builds and is tested on the host
// (pio test -e native).

struct HoldState
{
  uint8_t probe = 0;      // 0 off, 1..PROBE_COUNT
  double temp = 0;        // °C; 0 off, HOLD_MIN_TEMP..MAX_TEMP
  bool triggered = false; // the cabinet target is the hold temperature
};

struct status_state;

// holdProbe: a whole number; 0 turns Auto-Hold off (hold_clear()),
// 1..PROBE_COUNT is stored, anything else is ignored. True when a probe was
// stored.
bool hold_setProbe(HoldState &hold, const char *text);

// holdTemp: °C with at most one decimal; 0 turns Auto-Hold off (hold_clear()),
// HOLD_MIN_TEMP..MAX_TEMP is stored, anything else is ignored. True when a
// temperature was stored.
bool hold_setTemp(HoldState &hold, const char *text);

// Turns Auto-Hold off.
void hold_clear(HoldState &hold);

// Probe and temperature set: waiting for the probe or holding.
bool hold_isActive(const HoldState &hold);

// The hold probe reached its target and the cabinet target is the hold temperature.
bool hold_isTriggered(const HoldState &hold);

// Takes one sensor reading of a running cook: when Auto-Hold is active and not
// triggered and its probe is above its target, drops the cabinet target to the
// hold temperature. True when it triggered. Nothing while aborted or with no cook.
bool hold_loop(status_state *state);

#endif // HOLD_H
