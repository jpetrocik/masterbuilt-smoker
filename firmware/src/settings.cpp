#include <Arduino.h>
#include <Preferences.h>
#include <nvs.h>
#include "config.h"
#include "settings.h"

#define SETTINGS_NAMESPACE "smoker"
#define DISPLAY_UNIT_KEY "displayUnit"

static_assert(DEFAULT_DISPLAY_UNIT == 'F' || DEFAULT_DISPLAY_UNIT == 'C', "DEFAULT_DISPLAY_UNIT must be 'F' or 'C'");

static Settings settings_current;

static bool settings_isValidDisplayUnit(uint8_t unit)
{
  return unit == DISPLAY_UNIT_F || unit == DISPLAY_UNIT_C;
}

static void settings_probeLabelKey(int probe, char *key, size_t size)
{
  snprintf(key, size, "probe%dLabel", probe + 1);
}

static void settings_defaultProbeLabel(int probe, char *label)
{
  snprintf(label, PROBE_LABEL_LENGTH + 1, "Probe %d", probe + 1);
}

static bool settings_isBlank(const char *text)
{
  for (; *text != '\0'; text++)
  {
    if (!isspace((unsigned char)*text))
    {
      return false;
    }
  }
  return true;
}

// Terminates the label and replaces an empty or whitespace-only one with "Probe N".
static void settings_normalizeProbeLabel(int probe, char *label)
{
  label[PROBE_LABEL_LENGTH] = '\0';
  if (settings_isBlank(label))
  {
    settings_defaultProbeLabel(probe, label);
  }
}

void settings_load()
{
  settings_current.displayUnit = (DisplayUnit)DEFAULT_DISPLAY_UNIT;
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    settings_defaultProbeLabel(i, settings_current.probeLabel[i]);
  }

  // false until the first save creates the namespace: keep the defaults, write nothing
  Preferences preferences;
  if (!preferences.begin(SETTINGS_NAMESPACE, true))
  {
    return;
  }

  if (preferences.isKey(DISPLAY_UNIT_KEY))
  {
    uint8_t unit = preferences.getUChar(DISPLAY_UNIT_KEY, settings_current.displayUnit);
    if (settings_isValidDisplayUnit(unit))
    {
      settings_current.displayUnit = (DisplayUnit)unit;
    }
    else
    {
      Serial.printf("Settings: invalid %s %u, using default\n", DISPLAY_UNIT_KEY, unit);
    }
  }

  char key[NVS_KEY_NAME_MAX_SIZE];
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    settings_probeLabelKey(i, key, sizeof(key));
    char *label = settings_current.probeLabel[i];
    if (preferences.isKey(key) && preferences.getString(key, label, PROBE_LABEL_LENGTH + 1) == 0)
    {
      Serial.printf("Settings: cannot read %s, using default\n", key);
      label[0] = '\0'; // unreadable or too long: the default below
    }
    settings_normalizeProbeLabel(i, label);
  }

  preferences.end();
}

const Settings &settings_get()
{
  return settings_current;
}

bool settings_save(const Settings &updated)
{
  Settings normalized = updated;

  if (!settings_isValidDisplayUnit(normalized.displayUnit))
  {
    Serial.printf("Settings: invalid display unit %d\n", normalized.displayUnit);
    return false;
  }
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    settings_normalizeProbeLabel(i, normalized.probeLabel[i]);
  }

  bool displayUnitChanged = normalized.displayUnit != settings_current.displayUnit;
  bool probeLabelChanged[PROBE_COUNT];
  bool anyChanged = displayUnitChanged;
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    probeLabelChanged[i] = strcmp(normalized.probeLabel[i], settings_current.probeLabel[i]) != 0;
    anyChanged = anyChanged || probeLabelChanged[i];
  }
  if (!anyChanged)
  {
    return true; // no flash write
  }

  Preferences preferences;
  if (!preferences.begin(SETTINGS_NAMESPACE, false))
  {
    Serial.println("Settings: cannot open NVS");
    return false;
  }

  bool allSaved = true;

  if (displayUnitChanged)
  {
    if (preferences.putUChar(DISPLAY_UNIT_KEY, normalized.displayUnit) == 1)
    {
      settings_current.displayUnit = normalized.displayUnit;
    }
    else
    {
      Serial.println("Settings: cannot save displayUnit");
      allSaved = false;
    }
  }

  char key[NVS_KEY_NAME_MAX_SIZE];
  char defaultLabel[PROBE_LABEL_LENGTH + 1];
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    if (!probeLabelChanged[i])
    {
      continue;
    }
    settings_probeLabelKey(i, key, sizeof(key));
    settings_defaultProbeLabel(i, defaultLabel);

    bool saved;
    if (strcmp(normalized.probeLabel[i], defaultLabel) == 0)
    {
      // The default is not stored. remove() is false for a missing key, hence isKey().
      saved = !preferences.isKey(key) || preferences.remove(key);
    }
    else
    {
      // 0 means the write failed: a stored label is never empty (blank is the default)
      saved = preferences.putString(key, normalized.probeLabel[i]) > 0;
    }

    if (saved)
    {
      memcpy(settings_current.probeLabel[i], normalized.probeLabel[i], sizeof(settings_current.probeLabel[i]));
    }
    else
    {
      Serial.printf("Settings: cannot save %s\n", key);
      allSaved = false;
    }
  }

  preferences.end();
  return allSaved;
}
