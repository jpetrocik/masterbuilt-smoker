#include <Arduino.h>
#include <esp_system.h>
#include "resume.h"

#define RESUME_MARKER 0x534D4B33 // "SMK3"; change it whenever ResumeData changes

struct ResumeData
{
  uint32_t marker;
  double targetTemperature;
  double targetProbe[PROBE_COUNT];
  bool cookStarted;
  uint32_t cookElapsedSeconds;
  bool timerSet;
  uint32_t timerRemainingSeconds;
  uint8_t holdProbe;
  double holdTemp;
  bool holdActive;
  bool holdCoasting;
  uint8_t resumeCount;     // resumes in the current window
  uint32_t windowElapsedMs; // time since the first resume of the window
  uint32_t checksum;
};

RTC_NOINIT_ATTR static ResumeData resume_data;

// Time already in the resume window when this boot started.
static uint32_t resume_windowBaseMs = 0;

static uint32_t resume_checksum(const ResumeData &data)
{
  // FNV-1a over everything before the checksum
  const uint8_t *bytes = (const uint8_t *)&data;
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < offsetof(ResumeData, checksum); i++)
  {
    hash = (hash ^ bytes[i]) * 16777619u;
  }
  return hash;
}

static bool resume_resetAllowsResume(esp_reset_reason_t reason)
{
  switch (reason)
  {
  case ESP_RST_SW: // esp_restart(), including after an OTA upload
  case ESP_RST_PANIC:
  case ESP_RST_INT_WDT:
  case ESP_RST_TASK_WDT:
  case ESP_RST_WDT:
    return true;
  default: // power-on (also the EN pin), brownout and anything else
    return false;
  }
}

const char *resume_bootReasonName()
{
  switch (esp_reset_reason())
  {
  case ESP_RST_POWERON:
    return "powerOn";
  case ESP_RST_SW:
    return "software";
  case ESP_RST_PANIC:
    return "crash";
  case ESP_RST_INT_WDT:
  case ESP_RST_TASK_WDT:
  case ESP_RST_WDT:
    return "watchdog";
  case ESP_RST_BROWNOUT:
    return "brownout";
  default:
    return "other";
  }
}

bool resume_restore(status_state *state, unsigned long now)
{
  bool valid = resume_data.marker == RESUME_MARKER && resume_data.checksum == resume_checksum(resume_data);
  if (!valid || !resume_resetAllowsResume(esp_reset_reason()))
  {
    resume_clear();
    return false;
  }

  if (resume_data.resumeCount == 0 || resume_data.windowElapsedMs >= RESUME_WINDOW_MS)
  {
    resume_data.resumeCount = 0;
    resume_windowBaseMs = 0;
  }
  else
  {
    resume_windowBaseMs = resume_data.windowElapsedMs;
  }

  if (resume_data.resumeCount >= RESUME_MAX_COUNT)
  {
    Serial.println("Cook not resumed: too many resets in a row");
    resume_clear();
    return false;
  }
  resume_data.resumeCount++;

  state->targetTemperature = resume_data.targetTemperature;
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    state->targetProbe[i] = resume_data.targetProbe[i];
  }

  state->cookStarted = resume_data.cookStarted;
  state->cookStartTime = now - resume_data.cookElapsedSeconds * 1000UL;

  state->timerSet = resume_data.timerSet;
  state->timerStart = now;
  state->timerDuration = resume_data.timerRemainingSeconds * 1000UL;

  state->hold.probe = resume_data.holdProbe;
  state->hold.temp = resume_data.holdTemp;
  state->hold.active = resume_data.holdActive;
  state->hold.coasting = resume_data.holdCoasting;

  resume_save(state, now);
  Serial.println("Cook resumed after reset");
  return true;
}

void resume_save(const status_state *state, unsigned long now)
{
  resume_data.marker = RESUME_MARKER;
  resume_data.targetTemperature = state->targetTemperature;
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    resume_data.targetProbe[i] = state->targetProbe[i];
  }
  resume_data.cookStarted = state->cookStarted;
  resume_data.cookElapsedSeconds = status_cookElapsedSeconds(state, now);
  resume_data.timerSet = state->timerSet;
  resume_data.timerRemainingSeconds = status_timerRemainingSeconds(state, now);
  resume_data.holdProbe = state->hold.probe;
  resume_data.holdTemp = state->hold.temp;
  resume_data.holdActive = state->hold.active;
  resume_data.holdCoasting = state->hold.coasting;
  resume_data.windowElapsedMs = resume_windowBaseMs + now;
  resume_data.checksum = resume_checksum(resume_data);
}

void resume_clear()
{
  memset(&resume_data, 0, sizeof(resume_data));
  resume_windowBaseMs = 0;
}
