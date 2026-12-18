#include <Arduino.h>
#include <Adafruit_ADS1X15.h>
#include "sensors.h"
#include "debug.h"

struct SensorChannel
{
  InputState state = INPUT_STARTING;
  uint8_t errorCount = 0;
  float volts = 0; // last OK sample
};

static const SensorInput sensors_inputs[INPUT_COUNT] = SENSOR_INPUTS;
static SensorChannel sensors_channels[INPUT_COUNT];

static Adafruit_ADS1115 sensors_ads1;
static Adafruit_ADS1115 sensors_ads2;
static bool sensors_ads1Ok = false; // set by sensors_init(); a failed ADC is not read
static bool sensors_ads2Ok = false;

// Starts one ADS1115 at GAIN_ONE (+/- 4.096 V), trying again after a pause when
// it does not answer.
static bool sensors_beginAds(Adafruit_ADS1115 &ads, uint8_t address, const char *name)
{
  for (int attempt = 1; attempt <= ADC_INIT_ATTEMPTS; attempt++)
  {
    if (ads.begin(address))
    {
      ads.setGain(GAIN_ONE);
      return true;
    }
    Serial.printf("Failed to initialize %s (attempt %d of %d)\n", name, attempt, ADC_INIT_ATTEMPTS);
    if (attempt < ADC_INIT_ATTEMPTS)
    {
      delay(ADC_INIT_RETRY_DELAY_MS);
    }
  }
  return false;
}

bool sensors_init()
{
  sensors_ads1Ok = sensors_beginAds(sensors_ads1, ADS1_ADDRESS, "ADS1");
  sensors_ads2Ok = sensors_beginAds(sensors_ads2, ADS2_ADDRESS, "ADS2");
  return sensors_ads1Ok && sensors_ads2Ok;
}

// Single-ended conversion with a timeout. The library's readADC_SingleEnded()
// waits forever when the ADS1115 stops answering.
static bool sensors_readVolts(Adafruit_ADS1115 &ads, uint8_t pin, float &volts)
{
  ads.startADCReading(MUX_BY_CHANNEL[pin], /*continuous=*/false);

  unsigned long start = millis();
  while (!ads.conversionComplete())
  {
    if (millis() - start > ADC_CONVERSION_TIMEOUT_MS)
    {
      return false;
    }
  }

  int16_t counts = ads.getLastConversionResults();
  if (counts < 0)
  {
    return false;
  }

  volts = ads.computeVolts(counts);
  return true;
}

// False (an error sample) without touching the bus when the input's ADC did not start.
static bool sensors_sample(const SensorInput &input, float &volts)
{
  bool adsOk = input.adc == ADS1 ? sensors_ads1Ok : sensors_ads2Ok;
  if (!adsOk)
  {
    return false;
  }
  Adafruit_ADS1115 &ads = input.adc == ADS1 ? sensors_ads1 : sensors_ads2;
  return sensors_readVolts(ads, input.pin, volts);
}

static InputState sensors_classifyReference(bool sampled, float volts)
{
  if (!sampled || volts < VCC_MIN_VOLTS || volts > VCC_MAX_VOLTS)
  {
    return INPUT_ERROR;
  }
  return INPUT_OK;
}

static InputState sensors_classifyThermistor(bool sampled, float volts, float referenceVolts)
{
  if (!sampled)
  {
    return INPUT_ERROR;
  }

  float ratio = volts / referenceVolts;
  if (ratio >= SENSOR_OPEN_RATIO)
  {
    return INPUT_OPEN;
  }
  if (ratio <= SENSOR_SHORT_RATIO)
  {
    return INPUT_ERROR;
  }
  return INPUT_OK;
}

// Updates the channel from one classified sample. An OK sample's volts are
// kept as they are (the temperature is filtered in readSensors()). Open takes
// effect at once; an open or error sample needs SENSOR_ERROR_LIMIT in a row, and the
// state then takes the kind of the last one.
static void sensors_update(SensorChannel &channel, InputState sampleState, float volts)
{
  switch (sampleState)
  {
  case INPUT_OK:
    // Reset the error count only when the previous state is OK, this helps prevent flip flopping.
    if (channel.state == INPUT_OK)
    {
      channel.errorCount = 0;
    }
    channel.volts = volts;
    channel.state = INPUT_OK;
    break;
  default:
    channel.errorCount++;
    if (channel.errorCount >= SENSOR_ERROR_LIMIT)
    {
      channel.state = sampleState;
    }
    break;
  }

}

// Resistance of the bottom (NTC) leg of a divider whose fixed resistor goes to
// the reference: Rt = Rs * V / (Vcc - V).
static float sensors_dividerBottomOhms(float sensedVolts, float referenceVolts, float seriesOhms)
{
  return seriesOhms * sensedVolts / (referenceVolts - sensedVolts);
}

#ifdef DEBUG_PROBE
// Sends one input's raw sample. ohms is 0 when it cannot be computed (the
// reference itself, or a sample that is not OK).
static void sensors_sendDebug(InputIndex index, float volts, InputState sampleState, float referenceVolts)
{
  const SensorInput &input = sensors_inputs[index];
  float ohms = 0;
  if (input.type != SENSOR_REFERENCE && sampleState == INPUT_OK)
  {
    ohms = sensors_dividerBottomOhms(volts, referenceVolts, input.seriesOhms);
  }
  double celsius = 0;
  sensors_temperature(index, celsius);
  debug_sendProbeDebug(input.adc, input.pin, volts, ohms, sampleState, celsius);
}
#endif

void sensors_read()
{

  // Validate the reference first, because the others are classified relative to it. 
  float referenceVolts = 0;
  bool referenceSampled = sensors_sample(sensors_inputs[INPUT_REFERENCE], referenceVolts);
  InputState referenceState = sensors_classifyReference(referenceSampled, referenceVolts);
  sensors_update(sensors_channels[INPUT_REFERENCE], referenceState, referenceVolts);
#ifdef DEBUG_PROBE
  sensors_sendDebug(INPUT_REFERENCE, referenceVolts, referenceState, referenceVolts);
#endif

  //If we have a bad reference, we cannot classify the other inputs, so we skip them.
  if (referenceState != INPUT_OK)
  {
    return;
  }

  for (int i = INPUT_REFERENCE + 1; i < INPUT_COUNT; i++)
  {
    float volts = 0;
    bool sampled = sensors_sample(sensors_inputs[i], volts);

    InputState sampleState = sensors_classifyThermistor(sampled, volts, referenceVolts);
    sensors_update(sensors_channels[i], sampleState, volts);
#ifdef DEBUG_PROBE
    sensors_sendDebug((InputIndex)i, volts, sampleState, referenceVolts);
#endif
  }
}

InputState sensors_state(InputIndex input)
{
  return sensors_channels[input].state;
}

static double sensors_steinhartHartCelsius(float ohms, SensorType type)
{
  double a = type == SENSOR_PROBE ? PROBE_A : TEMP_A;
  double b = type == SENSOR_PROBE ? PROBE_B : TEMP_B;
  double c = type == SENSOR_PROBE ? PROBE_C : TEMP_C;

  double logOhms = log(ohms);
  return 1.0 / (a + b * logOhms + c * logOhms * logOhms * logOhms) - 273.15;
}

bool sensors_temperature(InputIndex input, double &celsius)
{
  const SensorChannel &reference = sensors_channels[INPUT_REFERENCE];
  const SensorChannel &channel = sensors_channels[input];

  if (sensors_inputs[input].type == SENSOR_REFERENCE ||
      reference.state != INPUT_OK ||
      channel.state != INPUT_OK ||
      channel.volts >= reference.volts)
  {
    return false;
  }

  float ohms = sensors_dividerBottomOhms(channel.volts, reference.volts, sensors_inputs[input].seriesOhms);
  celsius = sensors_steinhartHartCelsius(ohms, sensors_inputs[input].type);
  return true;
}
