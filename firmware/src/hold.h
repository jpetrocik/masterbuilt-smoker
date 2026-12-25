#ifndef HOLD_H
#define HOLD_H

#include <stdint.h>

// Auto-Hold: once the chosen probe reaches its target, the cabinet target drops.
// While the probe is more than HOLD_COAST_EXIT_MARGIN above the hold temperature
// the hold coasts (cabinet target HOLD_COAST_FLOOR_TEMP, so the meat cools
// faster), then it holds (cabinet target the hold temperature). Per-cook state
// (RAM and the RTC resume, never NVS).
// C library and config.h only, so it builds and is tested on the host
// (pio test -e native).

struct HoldState
{
  uint8_t probe = 0;   // 0 off, 1..PROBE_COUNT
  double temp = 0;     // °C; 0 off, HOLD_MIN_TEMP..MAX_TEMP
  bool active = false;   // triggered: coasting or holding
  bool coasting = false; // active, cabinet target HOLD_COAST_FLOOR_TEMP; false while holding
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

// Triggers the hold: it coasts while its probe (°C) is more than
// HOLD_COAST_EXIT_MARGIN above the hold temperature, otherwise it holds.
void hold_trigger(HoldState &hold, double probeTemp);

// Ends a coast once its probe (°C) is at or below the hold temperature +
// HOLD_COAST_EXIT_MARGIN, or unplugged (NO_TEMPERATURE: fail safe, the meat is
// never left cooling unwatched). A hold that holds never coasts again.
void hold_updateCoast(HoldState &hold, double probeTemp);

// The cabinet target of an active hold (°C).
double hold_target(const HoldState &hold);

// The cabinet target (°C) to keep once Auto-Hold is turned off (holdProbe or
// holdTemp 0), from the current one: a coasting hold leaves the hold
// temperature, never HOLD_COAST_FLOOR_TEMP with nothing watching the probe.
// Call it before turning the hold off.
double hold_targetAfterTurnOff(const HoldState &hold, double cabinetTarget);

#endif // HOLD_H
