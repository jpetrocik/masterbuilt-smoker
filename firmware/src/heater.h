#ifndef HEATER_H
#define HEATER_H

// Drives the heater SSR (HEAT_PIN, through Q1). Every path that turns the
// heater off on purpose calls heater_off().

// Drives HEAT_PIN low. Call first thing in setup().
void heater_init();

void heater_off();

// Sets the heater on or off, unless it is held off.
void heater_drive(bool on);

// While held off (during an OTA upload), heater_drive() keeps the heater off.
void heater_holdOff(bool held);

bool heater_isHeldOff();

#endif // HEATER_H
