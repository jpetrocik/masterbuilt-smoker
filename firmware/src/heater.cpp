#include <Arduino.h>
#include "config.h"
#include "heater.h"

static volatile bool heater_held = false;

void heater_init()
{
  // Set the level before switching to output so the pin never goes high.
  digitalWrite(HEAT_PIN, LOW);
  pinMode(HEAT_PIN, OUTPUT);
}

void heater_off()
{
  digitalWrite(HEAT_PIN, LOW);
}

void heater_drive(bool on)
{
  digitalWrite(HEAT_PIN, on && !heater_held ? HIGH : LOW);
}

void heater_holdOff(bool held)
{
  heater_held = held;
  if (held)
  {
    heater_off();
  }
}

bool heater_isHeldOff()
{
  return heater_held;
}
