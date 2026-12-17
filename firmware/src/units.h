#ifndef UNITS_H
#define UNITS_H

double units_fromLocalTemperature(double localTemperature);

// Rounded to the nearest degree.
int units_toLocalTemperature(double celsius);

#endif // UNITS_H
