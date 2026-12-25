#include <Arduino.h>
#include <PID_v1.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "server.h"
#include "interface.h"
#include "status.h"
#include "debug.h"
#include "sensors.h"
#include "heater.h"
#include "commands.h"
#include "resume.h"
#include "settings.h"
#include "parse.h"
#include "heatwatch.h"
#include "hold.h"
#include "probetargets.h"

#ifdef MQTT_ENABLED
#include "mqtt.h"
#endif

// Maintain Temp PID settings
// double Kp = 150, Ki = 0.08, Kd = 20;

// Calibration values; kp/ki/kd commands change them until the next reboot.
double Kp = 200, Ki = 0.08, Kd = 10;

// main loop variables
unsigned long now;
status_state currentSmokerState;
unsigned long lastSensorRead;
AbortState pendingAbort; // set to trigger an abort
HeatWatch heatWatch;     // heat-up watch; only a cabinet reading and endCook() change it

// Records an abort for loop() to carry out (endCook(), then the status).
void requestAbort(const char *reason)
{
  pendingAbort.active = true;
  pendingAbort.reason = reason;
}

// PID variables
double timeOn;
unsigned long windowStartTime;
PID heatControlPid(&currentSmokerState.temperature, &timeOn, &currentSmokerState.targetTemperature, Kp, Ki, Kd, DIRECT);

void computePID()
{
  // Start the PID from the current (valid) reading; it is off while not heating
  if (heatControlPid.GetMode() == MANUAL)
  {
    heatControlPid.SetMode(AUTOMATIC);
  }

  heatControlPid.Compute();
  currentSmokerState.dutyCycle = timeOn / (double)PID_WINDOW_SIZE;

  // if (timeOn < 100)
  //   timeOn = 0;

  // recalcuate next PID window
  if (now - windowStartTime > PID_WINDOW_SIZE)
    windowStartTime += PID_WINDOW_SIZE;

  heater_drive(timeOn > now - windowStartTime);
}

void stopHeating()
{
  heatControlPid.SetMode(MANUAL);
  heater_off();
  timeOn = 0;
  currentSmokerState.dutyCycle = 0;
}

// Ends the cook. Used by targetTemp=0, the cook timer running out (including
// cookTime=0) and an abort. Probe targets are kept.
void endCook()
{
  currentSmokerState.targetTemperature = 0;
  stopHeating();
  currentSmokerState.cookStarted = false;
  currentSmokerState.timerSet = false;
  heatwatch_stop(heatWatch);
  hold_clear(currentSmokerState.hold);
  resume_clear();
}

void readSensors()
{
  sensors_read();

  // Cabinet: an open or failed cabinet sensor or reference is a fault.
  // INPUT_STARTING is not: it ends within SENSOR_ERROR_LIMIT samples, as OK, OPEN or ERROR.
  // OPEN and ERROR both need SENSOR_ERROR_LIMIT bad samples in a row, so a brief
  // connector dropout does not abort.
  InputState cabinet = sensors_state(INPUT_CABINET);
  InputState reference = sensors_state(INPUT_REFERENCE);
  if (!currentSmokerState.abort.active)
  {
    // The reference first: a bad +3V3 also leaves the cabinet unread
    if (reference == INPUT_ERROR)
    {
      Serial.println("+3V3 reference fault, aborting!");
      requestAbort("reference");
    }
    else if (cabinet == INPUT_OPEN || cabinet == INPUT_ERROR)
    {
      Serial.printf("Cabinet sensor fault (state %d), aborting!\n", cabinet);
      requestAbort("cabinetSensor");
    }
  }

  // Cabinet: NO_TEMPERATURE while there is no reading, like a probe
  double celsius = 0;
  if (!sensors_temperature(INPUT_CABINET, celsius))
  {
    currentSmokerState.temperature = NO_TEMPERATURE;
  }
  else
  {
    // EMA on the temperature, seeded from the first reading
    if (currentSmokerState.temperature == NO_TEMPERATURE)
    {
      currentSmokerState.temperature = celsius;
    }
    else
    {
      currentSmokerState.temperature += ADC_EMA_ALPHA * (celsius - currentSmokerState.temperature);
    }
    if (currentSmokerState.temperature > ABORT_TEMP && !currentSmokerState.abort.active)
    {
      Serial.println("Temperature too high, aborting!");
      requestAbort("overTemperature");
    }
  }

  // Probes: a probe whose input is not OK is unplugged (NO_TEMPERATURE).
  for (int i = 0; i < PROBE_COUNT; i++)
  {
    double probeCelsius = 0;
    if (!sensors_temperature((InputIndex)(INPUT_PROBE1 + i), probeCelsius))
    {
      currentSmokerState.probe[i] = NO_TEMPERATURE;
    }
    // EMA on the temperature, seeded from the first reading after the probe was unplugged
    else if (currentSmokerState.probe[i] == NO_TEMPERATURE)
    {
      currentSmokerState.probe[i] = probeCelsius;
    }
    else
    {
      currentSmokerState.probe[i] += ADC_EMA_ALPHA * (probeCelsius - currentSmokerState.probe[i]);
    }
    currentSmokerState.alarmProbe[i] = currentSmokerState.probe[i] > NO_TEMPERATURE &&
                                       currentSmokerState.targetProbe[i] > 0 &&
                                       currentSmokerState.probe[i] > currentSmokerState.targetProbe[i];
  }
}

// D1 (blue), highest priority first: abort 4 Hz; no Wi-Fi a short flash every
// 2 s; Wi-Fi without MQTT 1 Hz; on when Wi-Fi and MQTT are connected.
void updateStatusLed()
{
  bool on;
  if (currentSmokerState.abort.active)
  {
    on = (now / 125) % 2;
  }
  else if (!ws_wifiConnected())
  {
    on = (now % 2000) < 100;
  }
#ifdef MQTT_ENABLED
  else if (!mqtt_isConnected())
  {
    on = (now / 500) % 2;
  }
#endif
  else
  {
    on = true;
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

// Auto-Hold: the hold probe at its target (its probe alarm, so the hold and the
// alarm agree) triggers it; then each reading of the hold probe can end its
// coast (hold.h). The cook time and the cook timer keep running.
void checkHold()
{
  HoldState &hold = currentSmokerState.hold;
  // pendingAbort: an abort found by this sensor read, carried out later in loop()
  if (currentSmokerState.abort.active || pendingAbort.active || currentSmokerState.targetTemperature <= 0 ||
      hold.probe < 1 || hold.probe > PROBE_COUNT)
  {
    return;
  }
  double probeTemp = currentSmokerState.probe[hold.probe - 1];
  if (hold_shouldTrigger(hold, currentSmokerState.alarmProbe[hold.probe - 1]))
  {
    hold_trigger(hold, probeTemp);
    Serial.printf("Auto-Hold: probe %d at target, %s at %.1f\n", hold.probe, hold.coasting ? "coasting" : "holding",
                  hold_target(hold));
  }
  else if (hold.coasting)
  {
    hold_updateCoast(hold, probeTemp);
    if (!hold.coasting)
    {
      Serial.printf("Auto-Hold: probe %d down, holding at %.1f\n", hold.probe, hold.temp);
    }
  }
  if (hold.active)
  {
    currentSmokerState.targetTemperature = hold_target(hold);
  }
}

// The cook ends once every probe with a target is at it (its probe alarm). Not
// with Auto-Hold on: the hold probe triggers the hold instead (checkHold()).
void checkProbeTargets()
{
  // pendingAbort: an abort found by this sensor read, carried out later in loop()
  if (currentSmokerState.abort.active || pendingAbort.active || currentSmokerState.targetTemperature <= 0 ||
      hold_isOn(currentSmokerState.hold))
  {
    return;
  }
  if (probeTargets_allReached(currentSmokerState.targetProbe, currentSmokerState.alarmProbe, PROBE_COUNT))
  {
    Serial.println("Probes at target, ending the cook");
    endCook();
  }
}

// targetTemp: the cabinet target in °C, at most one decimal; 0 ends the cook,
// and so does anything that doesn't parse, to fail safe; out of range is ignored.
void setTargetTemperature(const char *value)
{
  long tenths;
  if (!parse_tenths(value, tenths))
  {
    Serial.printf("targetTemp '%s' doesn't parse, ending the cook\n", value);
    endCook();
    return;
  }
  if (tenths == 0)
  {
    endCook();
    return;
  }

  if (currentSmokerState.abort.active)
  {
    Serial.println("Aborted: unplug the smoker to clear");
    return;
  }

  double newTargetTemp = tenths / 10.0;
  if (newTargetTemp < MIN_TEMP || newTargetTemp > MAX_TEMP)
  {
    Serial.printf("targetTemp %s out of range, ignored\n", value);
    return;
  }

  // Starting from off starts the cook time
  if (currentSmokerState.targetTemperature == 0.0)
  {
    currentSmokerState.cookStarted = true;
    currentSmokerState.cookStartTime = millis();
  }
  // A target set by hand takes back control from an active hold
  hold_clearIfActive(currentSmokerState.hold);
  currentSmokerState.targetTemperature = newTargetTemp;
}

// holdProbe: see hold_setProbe(). Never starts a cook; a new probe while the
// hold is active is stored and doesn't trigger again; 0 while coasting leaves the
// cabinet at the hold temperature. Ignored while aborted (the abort's endCook()
// already turned Auto-Hold off).
void setHoldProbe(const char *value)
{
  if (currentSmokerState.abort.active)
  {
    Serial.println("Aborted: unplug the smoker to clear");
    return;
  }
  HoldState &hold = currentSmokerState.hold;
  double targetAfterTurnOff = hold_targetAfterTurnOff(hold, currentSmokerState.targetTemperature);
  hold_setProbe(hold, value);
  if (hold.probe == 0)
  {
    currentSmokerState.targetTemperature = targetAfterTurnOff;
  }
}

// holdTemp: see hold_setTemp(). Never starts a cook; while the hold is active a
// new temperature can end its coast and moves the cabinet target; 0 while
// coasting leaves the cabinet at the hold temperature. Ignored while aborted.
void setHoldTemp(const char *value)
{
  if (currentSmokerState.abort.active)
  {
    Serial.println("Aborted: unplug the smoker to clear");
    return;
  }
  HoldState &hold = currentSmokerState.hold;
  double targetAfterTurnOff = hold_targetAfterTurnOff(hold, currentSmokerState.targetTemperature);
  if (!hold_setTemp(hold, value))
  {
    if (hold.temp == 0)
    {
      currentSmokerState.targetTemperature = targetAfterTurnOff;
    }
  }
  else if (hold.active && hold.probe >= 1 && hold.probe <= PROBE_COUNT && currentSmokerState.targetTemperature > 0)
  {
    hold_updateCoast(hold, currentSmokerState.probe[hold.probe - 1]);
    currentSmokerState.targetTemperature = hold_target(hold);
  }
}

// cookTime: whole minutes from now; 0 ends the cook at once (unchanged
// behaviour), negative counts as 0, anything else is ignored.
void setCookTime(const char *value)
{
  long minutes;
  if (!parse_wholeNumber(value, minutes))
  {
    return;
  }
  if (minutes < 0)
  {
    minutes = 0;
  }
  currentSmokerState.timerSet = true;
  currentSmokerState.timerStart = millis();
  currentSmokerState.timerDuration = (unsigned long)minutes * 60000UL;
}

// probeNTarget: in °C, at most one decimal, MIN_PROBE_TARGET..MAX_PROBE_TARGET;
// 0 clears it; anything else is ignored.
void setProbeTarget(int probe, const char *value)
{
  long tenths;
  if (!parse_tenths(value, tenths))
  {
    return;
  }
  double requestedTemp = tenths / 10.0;
  if (tenths == 0)
  {
    currentSmokerState.targetProbe[probe] = 0;
  }
  else if (requestedTemp >= MIN_PROBE_TARGET && requestedTemp <= MAX_PROBE_TARGET)
  {
    currentSmokerState.targetProbe[probe] = requestedTemp;
  }
}

// probeNLabel: truncated to PROBE_LABEL_LENGTH bytes, on a UTF-8 character
// boundary, and saved in NVS; empty or whitespace-only resets it to "Probe N".
void setProbeLabel(int probe, const char *value)
{
  Settings updated = settings_get();
  char *label = updated.probeLabel[probe];
  size_t length = strlen(value);
  if (length > PROBE_LABEL_LENGTH)
  {
    length = PROBE_LABEL_LENGTH;
    while (length > 0 && (value[length] & 0xC0) == 0x80)
    {
      length--; // value[length] continues a UTF-8 character: cut before that character
    }
  }
  memcpy(label, value, length);
  label[length] = '\0';

  if (!settings_save(updated))
  {
    return;
  }
#ifdef LCD_SUPPORTED
  lcd_setProbeLabel(probe, settings_get().probeLabel[probe]);
#endif
}

// kp, ki, kd: decimal, not negative; anything else is ignored.
void setTuning(double &gain, const char *value)
{
  double requestedGain;
  if (!parse_decimal(value, requestedGain) || requestedGain < 0)
  {
    return;
  }
  gain = requestedGain;
#ifdef DEBUG_PROBE
  debug_sendPidSettings(Kp, Ki, Kd);
#endif
  heatControlPid.SetTunings(Kp, Ki, Kd);
}

// Runs a command from MQTT (set/<key> or the legacy command topic) or the
// WebSocket. Only these keys are accepted.
void handleCommand(const Command &command)
{
  const char *key = command.key;
  const char *value = command.value;

  Serial.printf("Received: %s=%s\n", key, value);

  // probeNTarget, probeNLabel: N is 1..PROBE_COUNT
  int probe = -1;
  if (strncmp(key, "probe", 5) == 0 && key[5] >= '1' && key[5] < '1' + PROBE_COUNT)
  {
    probe = key[5] - '1';
  }

  if (strcmp(key, "targetTemp") == 0)
  {
    setTargetTemperature(value);
  }
  else if (strcmp(key, "cookTime") == 0)
  {
    setCookTime(value);
  }
  else if (probe >= 0 && strcmp(&key[6], "Target") == 0)
  {
    setProbeTarget(probe, value);
  }
  else if (probe >= 0 && strcmp(&key[6], "Label") == 0)
  {
    setProbeLabel(probe, value);
  }
  else if (strcmp(key, "holdProbe") == 0)
  {
    setHoldProbe(value);
  }
  else if (strcmp(key, "holdTemp") == 0)
  {
    setHoldTemp(value);
  }
  else if (strcmp(key, "kp") == 0)
  {
    setTuning(Kp, value);
  }
  else if (strcmp(key, "ki") == 0)
  {
    setTuning(Ki, value);
  }
  else if (strcmp(key, "kd") == 0)
  {
    setTuning(Kd, value);
  }
  else
  {
    Serial.println("Unknown command");
  }
}

// Reads the sensors at boot until the +3V3 reference and the cabinet are OK, a
// fault requests an abort, or SENSOR_ERROR_LIMIT reads are done, so a resumed
// cook starts from a real cabinet reading. loop()'s first read follows
// SENSOR_READ_INTERVAL_MS later.
void readSensorsAtBoot()
{
  for (int reads = 1;; reads++)
  {
    now = millis();
    readSensors();
    lastSensorRead = now;
    bool valid = sensors_state(INPUT_REFERENCE) == INPUT_OK && sensors_state(INPUT_CABINET) == INPUT_OK;
    if (valid || pendingAbort.active || reads >= SENSOR_ERROR_LIMIT)
    {
      return;
    }
    delay(SENSOR_READ_INTERVAL_MS);
    esp_task_wdt_reset();
  }
}

void handleWifiState(bool connected)
{
#ifdef LCD_SUPPORTED
  if (connected)
  {
    lcd_wifiConnected();
  }
  else
  {
    lcd_wifiDisconnected();
  }
#endif // LCD_SUPPORTED
}

void setup(void)
{
  // Drive the heater and LED pins low before anything else (review B5)
  heater_init();
  digitalWrite(LED_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);

  Serial.begin(115200);

  // Reboot if loop() stalls (review S1); R17 holds the heater off through the reset
  esp_task_wdt_init(WATCHDOG_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);

  // Before anything uses units_*, ws_init() or lcd_init()
  settings_load();

  commands_init();

  currentSmokerState.bootReason = resume_bootReasonName();
  Serial.print("Boot reason: ");
  Serial.println(currentSmokerState.bootReason);

  windowStartTime = millis();
  heatControlPid.SetOutputLimits(0, PID_WINDOW_SIZE);

  // A smoker that cannot read its sensors cannot regulate, and nothing is
  // cooking yet, so a failed ADC start (after its retry) aborts.
  if (!sensors_init())
  {
    Serial.println("Sensor ADC failed to start, aborting!");
    requestAbort("adc");
  }
  else
  {
    readSensorsAtBoot();
  }

  // After a boot abort the saved cook is not resumed: loop()'s endCook() discards it
  if (!pendingAbort.active)
  {
    currentSmokerState.resumed = resume_restore(&currentSmokerState, millis());
  }

  ws_init(&currentSmokerState, handleWifiState);

#ifdef LCD_SUPPORTED
  lcd_init(&currentSmokerState);
#endif // LCD_SUPPORTED
}

void loop(void)
{
  esp_task_wdt_reset();

  now = millis();

#ifdef LCD_SUPPORTED
  lcd_loop(now);
#endif // LCD_SUPPORTED

  Command command;
  while (commands_dequeue(&command))
  {
    handleCommand(command);
  }

  // Sensors are still read once aborted, so the LCD and the app show the
  // cabinet cooling and the probes (the heater stays off).
  if (now - lastSensorRead >= SENSOR_READ_INTERVAL_MS)
  {
    readSensors();
    checkHold();
    checkProbeTargets();
    lastSensorRead = now;

    // The cabinet must keep rising while it is far below the target (heatwatch.h)
    // Not after a fault this read: the first fault gives the reason
    if (!currentSmokerState.abort.active && !pendingAbort.active && currentSmokerState.targetTemperature > 0 &&
        heatwatch_update(heatWatch, currentSmokerState.temperature, currentSmokerState.targetTemperature, now))
    {
      Serial.println("Cabinet not heating, aborting!");
      requestAbort("heatingFailed");
    }

    // Save the cook to RTC memory each read (500 ms) so a watchdog, crash or OTA
    // reset can resume it (review S1). It only uses this block for its timing.
    // Never while aborted or with an abort pending (endCook() clears it right
    // after), so a reset can't resume heating.
    if (!currentSmokerState.abort.active && !pendingAbort.active && currentSmokerState.targetTemperature > 0)
    {
      resume_save(&currentSmokerState, now);
    }
  }

  if (pendingAbort.active)
  {
    endCook();
    currentSmokerState.abort = pendingAbort;
    Serial.printf("Aborted: %s\n", pendingAbort.reason);
    pendingAbort = AbortState(); // handled
  }
  else {
    // Checks for cook time exceeded and turns off heating
    if (currentSmokerState.timerSet && now - currentSmokerState.timerStart >= currentSmokerState.timerDuration)
    {
      Serial.println("Cook time exceeded, turning off heating.");
      endCook();
    }

    // Heat only during a cook, with a cabinet reading (none before the first OK
    // sample, or once the input is not OK), and never while aborted
    if (!currentSmokerState.abort.active && currentSmokerState.temperature > NO_TEMPERATURE &&
        currentSmokerState.targetTemperature > 0)
    {
      computePID();
    }
    else
    {
      stopHeating();
    }
  }

  updateStatusLed();

  ws_loop(now);
}
