#ifndef SETTINGS_H
#define SETTINGS_H

#include <Arduino.h>

// Settings kept in NVS (Preferences), which survive a power loss.

// Reads probe N's label (index 0..PROBE_COUNT-1) into label, PROBE_LABEL_LENGTH + 1
// bytes; "Probe N" when none is stored.
void settings_loadProbeLabel(int probe, char *label);

void settings_saveProbeLabel(int probe, const char *label);

#endif // SETTINGS_H
