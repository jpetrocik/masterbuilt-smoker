#ifndef CONFIG_H
#define CONFIG_H

// Firmware version, and the controller board major it is built for
// (compatibility table in NOTES.md)
#define FW_VERSION "2.0.0"
#define BOARD_REV_MAJOR 3

#define LCD_SUPPORTED // Comment out to build without the display
#define OTA_ENABLED

#define HEAT_PIN 5
#define LED_PIN 2 // D1 (blue): connection and abort indicator

// ---------------------------------------------------------------------------
// Thermistor inputs (controller board rev 3.0.0, see NOTES.md)
// ---------------------------------------------------------------------------

#define ADS1_ADDRESS 0x48
#define ADS2_ADDRESS 0x49

#define TEMP_SERIES_RESISTOR 15000.0f  // R4, cabinet divider
#define PROBE_SERIES_RESISTOR 47000.0f // R1, R2, R3, R5, probe dividers

// Every input of the board, in read order: +3V3 sense first, because it is the
// divider reference (Vcc) for the others. Fields: sensor type, ADS1115, AIN pin,
// series resistor (ohms; unused for the reference). Indexes are the INPUT_* values.
enum InputIndex
{
  INPUT_REFERENCE,
  INPUT_CABINET,
  INPUT_PROBE1,
  INPUT_PROBE2,
  INPUT_PROBE3,
  INPUT_PROBE4,
  INPUT_COUNT
};

// The thermistor loop in sensors_read() starts after the reference.
static_assert(INPUT_REFERENCE == 0, "the +3V3 reference must be the first input");

#define PROBE_COUNT 4

#define SENSOR_INPUTS                                  \
  {                                                    \
    {SENSOR_REFERENCE, ADS2, 2, 0.0f},                    \
    {SENSOR_CABINET, ADS2, 1, TEMP_SERIES_RESISTOR},   \
    {SENSOR_PROBE, ADS1, 1, PROBE_SERIES_RESISTOR},    \
    {SENSOR_PROBE, ADS1, 2, PROBE_SERIES_RESISTOR},    \
    {SENSOR_PROBE, ADS1, 3, PROBE_SERIES_RESISTOR},    \
    {SENSOR_PROBE, ADS2, 0, PROBE_SERIES_RESISTOR},    \
  }

#define SENSOR_READ_INTERVAL_MS 500
#define ADC_INIT_ATTEMPTS 2          // tries per ADS1115 at boot before the smoker aborts
#define ADC_INIT_RETRY_DELAY_MS 100
#define ADC_CONVERSION_TIMEOUT_MS 20 // one conversion takes about 8 ms at 128 SPS
#define ADC_EMA_ALPHA 0.2f           // temperature EMA in readSensors(), per sample (500 ms): about 2 s delay
#define SENSOR_ERROR_LIMIT 3    // the max consecutive errors reads before a INPUT_ERROR state change

// Raw sample classification, as V / Vcc
#define SENSOR_OPEN_RATIO 0.98f  // open or unplugged: colder than about -10 F
#define SENSOR_SHORT_RATIO 0.01f // shorted: hotter than about 460 F (probe) / 700 F (cabinet)

// +3V3 plausibility (AP7361C is +-1.5%)
#define VCC_MIN_VOLTS 3.13f
#define VCC_MAX_VOLTS 3.47f

// https://www.thinksrs.com/downloads/programs/therm%20calc/ntccalibrator/ntccalculator.html
//  81(27.2)          48407
//  174(78.9)         8456
//  286(141)          2094
#define TEMP_A -0.2613164095e-3
#define TEMP_B 3.670228955e-4
#define TEMP_C -2.935194202e-7

// https://www.thinksrs.com/downloads/programs/therm%20calc/ntccalibrator/ntccalculator.html
//  81(27.2)           112222
//  174(78.9)          14000
//  286(141)           2619
#define PROBE_A 0.1772729832e-3
#define PROBE_B 2.952734660e-4
#define PROBE_C -1.789284692e-7

// ---------------------------------------------------------------------------
// Cooking limits (degrees C)
// ---------------------------------------------------------------------------

#define MIN_TEMP 23.9  // 75 F, lowest accepted cabinet target
#define MAX_TEMP 135.0 // 275 F, highest accepted cabinet target
#define ABORT_TEMP 175.0
#define HOLD_MIN_TEMP 60.0  // 140 F, lowest Auto-Hold temperature (food safety; 0 turns it off)
// Auto-Hold coast-down (hold.h): a brisket has about twice the thermal mass of the
// cabinet, so a cabinet held at the hold temperature lets the meat cool only a few
// degrees an hour. Coasting at a low target cools it about twice as fast.
#define HOLD_COAST_FLOOR_TEMP 38.0  // 100 F, cabinet target while coasting: heater off, yet the meat's shell stays at or above 65.6 C (150 F) even in 30 F winter air
#define HOLD_COAST_EXIT_MARGIN 8.3  // 15 F, coasting ends at the hold temperature + this; the meat's inertia carries the core onto 66-68 C (151-155 F)
#define MIN_PROBE_TARGET 23.9  // 75 F, lowest accepted probe target (0 clears it)
#define MAX_PROBE_TARGET 107.2 // 225 F, highest accepted probe target
#define NO_TEMPERATURE -1000.0 // no reading: cabinet before the first one, probe unplugged (below absolute zero)

#define PID_WINDOW_SIZE 2000

// Heat-up watch (heatwatch.h), on the filtered cabinet reading. Starting values,
// guessed: set them from the next cook's measurements (a loaded cold start,
// door-open recovery), with a clear margin below the slowest real rise.
#define WATCH_DOG_TEMP_PERIOD_MS (10UL * 60UL * 1000UL) // the time allowed for each rise of WATCH_DOG_TEMP_INCREASE
#define WATCH_DOG_TEMP_INCREASE 3.0                     // the rise required per period, °C
#define WATCH_DOG_TEMP_MARGIN 20.0                      // watching stops this far below the target, °C (fixed, so it suits a 60 °C hold too)

#define PROBE_LABEL_LENGTH 12 // longest probe label in bytes (the LCD fits about 10 characters)

#define DEFAULT_DISPLAY_UNIT 'F' // 'F' or 'C': the display unit until one is saved (settings.h)

// ---------------------------------------------------------------------------
// Watchdog and cook resume (review S1)
// ---------------------------------------------------------------------------

#define WATCHDOG_TIMEOUT_S 15
#define RESUME_MAX_COUNT 3
#define RESUME_WINDOW_MS (10UL * 60UL * 1000UL)

// ---------------------------------------------------------------------------
// MQTT
// ---------------------------------------------------------------------------

#define MQTT_ENABLED
#define MQTT_SERVER "mqtt.petrocik.net"
#define MQTT_PORT 1883
#define MQTT_CLIENT_ID_PREFIX "smoker"
#define MQTT_STATUS_TOPIC "smoker/%d/status"
#define MQTT_SET_TOPIC "smoker/%d/set/+" // one topic per command key, plain value
#define MQTT_COMMAND_TOPIC "smoker/%d/command" // legacy key=value, until the server uses set/
#define MQTT_DEBUG_TOPIC "smoker/%d/debug"
#define MQTT_PRESENCE_TOPIC "smoker/%d/presence"
#define MQTT_BUFFER_SIZE 1024
#define MQTT_TIMEOUT_S 2 // TCP connect and broker reply, each (review S1)

#define ADS1 1
#define ADS2 2

// #define DEBUG_PROBE

#endif // CONFIG_H
