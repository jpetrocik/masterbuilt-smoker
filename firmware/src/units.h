#ifndef UNITS_H
#define UNITS_H

double units_fromLocalTemperature(double localTemperature);

// Rounded to the nearest degree.
int units_toLocalTemperature(double celsius);

// "F" or "C", the unit commands and the status use.
const char *units_symbol();

#endif // UNITS_H
