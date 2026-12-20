#ifndef UNITS_H
#define UNITS_H

// °C to the LCD's display unit (settings_get().displayUnit), rounded to the
// nearest degree. Only the LCD converts: commands and the status are in °C.
int units_toLocalTemperature(double celsius);

#endif // UNITS_H
