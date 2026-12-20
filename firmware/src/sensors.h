#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include "config.h"

enum SensorType : uint8_t
{
  SENSOR_REFERENCE,  // +3V3 sense, the divider reference
  SENSOR_CABINET, // cabinet NTC
  SENSOR_PROBE    // meat probe NTC
};

enum InputState : uint8_t
{
  INPUT_STARTING, // no OK sample yet and fewer than SENSOR_ERROR_LIMIT open or error samples since boot
  INPUT_OK,
  INPUT_OPEN,     // sensor unplugged or wire broken (V/Vcc >= SENSOR_OPEN_RATIO)
  INPUT_ERROR
};

struct SensorInput
{
  SensorType type;
  uint8_t adc; // ADS1 or ADS2
  uint8_t pin; // AIN0..AIN3
  float seriesOhms;
};

// Starts both ADS1115s, trying each up to ADC_INIT_ATTEMPTS times. Returns false
// when either did not answer.
bool sensors_init();

// Reads every input once (call every SENSOR_READ_INTERVAL_MS) after
// sensors_init(). Inputs on an ADC that did not start get error samples.
void sensors_read();

// Current state of an input (see sensors_update()).
InputState sensors_state(InputIndex input);

// True with the temperature of the input's last OK sample (unfiltered) when the
// input and the +3V3 reference are both OK.
bool sensors_temperature(InputIndex input, double &celsius);

#endif // SENSORS_H
