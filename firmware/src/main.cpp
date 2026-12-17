#include <Arduino.h>
#include <PID_v1.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "server.h"
#include "interface.h"
#include "status.h"
#include "units.h"
#include "debug.h"
#include "sensors.h"
#include "heater.h"
#include "commands.h"
#include "resume.h"

#ifdef MQTT_ENABLED
#include "mqtt.h"
#endif

// Maintain Temp PID settings
// double Kp = 150, Ki = 0.08, Kd = 20;

// Calibration values; setKp/setKi/setKd change them until the next reboot.
double Kp = 200, Ki = 0.08, Kd = 10;

// main loop variables
unsigned long now;
status_state currentSmokerState;
unsigned long lastSensorRead;
AbortState pendingAbort; // set to trigger an abort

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

// Ends the cook. Used by setTemp=0, the cook timer running out (including
// setCookTime=0) and an abort. Probe targets are kept.
void endCook()
{
  currentSmokerState.targetTemperature = 0;
  stopHeating();
  currentSmokerState.cookStarted = false;
  currentSmokerState.timerSet = false;
  resume_clear();
}

void readSensors()
{
  sensors_read();

  // Cabinet: an open or failed cabinet sensor or reference is a fault.
  // INPUT_STARTING is not: it ends within SENSOR_ERROR_LIMIT samples, as OK or ERROR.
  InputState cabinet = sensors_state(INPUT_CABINET);
  InputState reference = sensors_state(INPUT_REFERENCE);
  // TODO A single open cabinet sample aborts (open is not debounced, unlike
  // INPUT_ERROR, which needs SENSOR_ERROR_LIMIT samples). Open means V/Vcc >= 0.98,
  // which heater or relay noise should not reach, so it should only be an unplugged
  // sensor or a broken wire. If aborts show up in real use with the sensor
  // connected, suspect a loose cabinet connector that drops out briefly; the fix
  // is then to count cabinet open samples toward errorCount like INPUT_ERROR.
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

void handleCommandEvent(char *data)
{

  Serial.print("Recieved: ");
  Serial.println(data);

  if (strncmp(data, "setTemp=", 8) == 0)
  {
    int requestedTemp = atoi(&data[8]);

    // 0 turns the smoker off
    if (requestedTemp == 0)
    {
      endCook();
      return;
    }

    if (currentSmokerState.abort.active)
    {
      Serial.println("Aborted: unplug the smoker to clear");
      return;
    }

    double newRequestedTargetTemp = units_fromLocalTemperature(requestedTemp);
    if (newRequestedTargetTemp < MIN_TEMP || newRequestedTargetTemp > MAX_TEMP)
    {
      return;
    }

    // Starting from off starts the cook time
    if (currentSmokerState.targetTemperature == 0.0)
    {
      currentSmokerState.cookStarted = true;
      currentSmokerState.cookStartTime = millis();
    }
    currentSmokerState.targetTemperature = newRequestedTargetTemp;
  }
  else if (strncmp(data, "setKp=", 6) == 0)
  {
    Kp = atof(&data[6]);
#ifdef DEBUG_PROBE
    debug_sendPidSettings(Kp, Ki, Kd);
#endif
    heatControlPid.SetTunings(Kp, Ki, Kd);
  }
  else if (strncmp(data, "setKd=", 6) == 0)
  {
    Kd = atof(&data[6]);
#ifdef DEBUG_PROBE
    debug_sendPidSettings(Kp, Ki, Kd);
#endif
    heatControlPid.SetTunings(Kp, Ki, Kd);
  }
  else if (strncmp(data, "setKi=", 6) == 0)
  {
    Ki = atof(&data[6]);
#ifdef DEBUG_PROBE
    debug_sendPidSettings(Kp, Ki, Kd);
#endif
    heatControlPid.SetTunings(Kp, Ki, Kd);
  }
  else if (strncmp(data, "setCookTime=", 12) == 0)
  {
    // 0 ends the cook at once (unchanged behaviour)
    long minutes = atol(&data[12]);
    if (minutes < 0)
    {
      minutes = 0;
    }
    currentSmokerState.timerSet = true;
    currentSmokerState.timerStart = millis();
    currentSmokerState.timerDuration = (unsigned long)minutes * 60000UL;
  }
  else if (strncmp(data, "setProbe", 8) == 0 && data[8] >= '1' && data[8] <= '4' &&
           strncmp(&data[9], "Target=", 7) == 0)
  {
    currentSmokerState.targetProbe[data[8] - '1'] = units_fromLocalTemperature(atoi(&data[16]));
  }
#ifdef LCD_SUPPORTED
  else if (strncmp(data, "lcdUpdate", 9) == 0)
  {
    lcd_updateSmokerState();
  }
  else if (strncmp(data, "setProbe1Label=", 15) == 0)
  {
    lcd_setProbeLabel(PROBE1, &data[15]);
  }
  else if (strncmp(data, "setProbe2Label=", 15) == 0)
  {
    lcd_setProbeLabel(PROBE2, &data[15]);
  }
  else if (strncmp(data, "setProbe3Label=", 15) == 0)
  {
    lcd_setProbeLabel(PROBE3, &data[15]);
  }
  else if (strncmp(data, "setProbe4Label=", 15) == 0)
  {
    lcd_setProbeLabel(PROBE4, &data[15]);
  }
  else if (strncmp(data, "wifiConnected", 13) == 0)
  {
    lcd_wifiConnected();
  }
  else if (strncmp(data, "wifiDisconnected", 16) == 0)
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
    currentSmokerState.resumed = resume_restore(&currentSmokerState, millis());
  }

  ws_init(&currentSmokerState, handleCommandEvent);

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

  char command[COMMAND_MAX_LENGTH + 1];
  while (commands_dequeue(command))
  {
    handleCommandEvent(command);
  }

  // Sensors are still read once aborted, so the LCD and the app show the
  // cabinet cooling and the probes (the heater stays off).
  if (now - lastSensorRead >= SENSOR_READ_INTERVAL_MS)
  {
    readSensors();
    lastSensorRead = now;

    // Save the cook to RTC memory each read (500 ms) so a watchdog, crash or OTA
    // reset can resume it (review S1). It only uses this block for its timing.
    if (currentSmokerState.targetTemperature > 0)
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

    // Heat only with a cabinet reading (none before the first OK sample, or once the input is not OK)
    if (currentSmokerState.targetTemperature > 0 && currentSmokerState.temperature > NO_TEMPERATURE)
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
