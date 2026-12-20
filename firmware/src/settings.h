#ifndef SETTINGS_H
#define SETTINGS_H

#include <Arduino.h>
#include "config.h"

// Settings kept in NVS (Preferences, namespace "smoker"), which survive a power
// loss. The build-time values in config.h are only their defaults.

enum DisplayUnit : uint8_t
{
  DISPLAY_UNIT_F = 'F',
  DISPLAY_UNIT_C = 'C'
};

// One field per setting; the NVS key is the field name (at most 15 characters).
// Any temperature field is in °C.
struct Settings
{
  DisplayUnit displayUnit;
  char probeLabel[PROBE_COUNT][PROBE_LABEL_LENGTH + 1]; // "Probe N" by default
};

// Loads the defaults, then whatever NVS holds. Call once, early in setup().
void settings_load();

// The current settings, from RAM.
const Settings &settings_get();

// Validates and normalizes updated, then writes the fields that changed. Call
// from loop() only. Returns false if a value is invalid or a write fails; a field
// in RAM changes only once its write succeeded.
bool settings_save(const Settings &updated);

#endif // SETTINGS_H
