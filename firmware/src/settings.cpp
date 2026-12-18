#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "settings.h"

#define SETTINGS_NAMESPACE "smoker"

static void settings_probeLabelKey(int probe, char *key, size_t size)
{
  snprintf(key, size, "probe%dLabel", probe + 1);
}

void settings_loadProbeLabel(int probe, char *label)
{
  char key[16];
  settings_probeLabelKey(probe, key, sizeof(key));

  Preferences preferences;
  preferences.begin(SETTINGS_NAMESPACE, true);
  bool stored = preferences.isKey(key) && preferences.getString(key, label, PROBE_LABEL_LENGTH + 1) > 0;
  preferences.end();

  if (!stored)
  {
    snprintf(label, PROBE_LABEL_LENGTH + 1, "Probe %d", probe + 1);
  }
}

void settings_saveProbeLabel(int probe, const char *label)
{
  char key[16];
  settings_probeLabelKey(probe, key, sizeof(key));

  Preferences preferences;
  preferences.begin(SETTINGS_NAMESPACE, false);
  preferences.putString(key, label);
  preferences.end();
}
