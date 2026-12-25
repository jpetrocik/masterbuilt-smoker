# Firmware notes

Design notes for the firmware: hardware facts and the reasoning behind values in `src/config.h`.
Open work is tracked in GitHub issues.

## Versions

Firmware and boards are versioned separately (semver). A board's major version changes only when
the firmware has to change. The versions are `FW_VERSION` and `BOARD_REV_MAJOR` in `src/config.h`.

| Firmware | Controller board | Power module | Status |
|---|---|---|---|
| 1.x | 2.x | 1.x | End-of-life 2026-12-19 (`fw-v1.0.0`) |
| 2.x | 3.x | 2.x | Supported (not released yet) |

The server and app support every firmware major that isn't end-of-life.

## Thermistor inputs (controller board rev 3.0.0)

### Circuit

All five inputs use the same divider: a 1% fixed resistor from +3V3 to the sense node, and the
NTC from the sense node to GND. Each sense node has 100 nF to GND and reaches the ADC through
1 kΩ.

```
+3V3 ── Rs ──┬── 1k ── ADS1115 AINx
             │
            NTC        100nF to GND on the sense node
             │
            GND
```

The ADC sees `V = Vcc · Rt / (Rs + Rt)`, so the firmware must compute

```
Rt = Rs · V / (Vcc − V)
```

`Rs · (Vcc / V − 1)` is the formula for the NTC on the +3V3 side (older hardware) and gives
wrong values on this board.

| Input | Jack | Rs | ADC | Input |
|---|---|---|---|---|
| Probe 1 | J5 | R3, 47 kΩ | ADS1 (0x48) | AIN1 |
| Probe 2 | J6 | R2, 47 kΩ | ADS1 (0x48) | AIN2 |
| Probe 3 | J7 | R1, 47 kΩ | ADS1 (0x48) | AIN3 |
| Probe 4 | J8 | R5, 47 kΩ | ADS2 (0x49) | AIN0 |
| Cabinet | J3 pin 3 (TEMP) | R4, 15 kΩ | ADS2 (0x49) | AIN1 |
| +3V3 sense | none | R20, 1 kΩ (series) | ADS2 (0x49) | AIN2 |

ADS1 AIN0 and ADS2 AIN3 are tied to GND.

The ADS1115 measures against its own internal reference, not against +3V3, so any error in the
+3V3 rail goes straight into the temperature. Read ADS2 AIN2 and use it as `Vcc` in the formula,
which makes the measurement ratiometric. With the hard-coded 3.300 V, a rail that is 1% high reads
about 1–2 °F low on the cabinet and up to 2.5 °F low on a probe at 45 °F (with 47 kΩ).

Fault readings: open or unplugged sensor → about Vcc; shorted sensor → about 0 V.

### Sensor calibration

Measured resistances (from `src/config.h`). The Steinhart–Hart coefficients there reproduce all
three points to within 0.05 °F.

| Temp | Cabinet NTC | Probe NTC |
|---|---|---|
| 81 °F (27.2 °C) | 48 407 Ω | 112 222 Ω |
| 174 °F (78.9 °C) | 8 456 Ω | 14 000 Ω |
| 286 °F (141 °C) | 2 094 Ω | 2 619 Ω |
| R25 (fitted) | about 53 kΩ | about 125 kΩ |

### Choosing Rs

The working ranges are 75–275 °F for the cabinet (the same as the accepted target range,
`MIN_TEMP`–`MAX_TEMP`) and 45–175 °F for the probes. A good Rs is roughly the geometric mean of
the NTC resistance at the two ends of the range:

- Cabinet: √(55.7 kΩ × 2.35 kΩ) ≈ 11 kΩ → **15 kΩ** fitted (chosen for 75–250 °F, which gave
  13 kΩ; still a good fit at 275 °F).
- Probe: √(337 kΩ × 13.8 kΩ) ≈ 68 kΩ → **47 kΩ** fitted. This keeps the 45 °F end away from the
  rail; it is close to the optimum.

ADS1115 at `GAIN_ONE` (±4.096 V, 0.125 mV per count), Vcc = 3.300 V:

| Input | Rs | Low end | Mid | High end |
|---|---|---|---|---|
| Cabinet | 15 kΩ | 75 °F: 2.60 V, 107 counts/°F | 175 °F: 1.18 V, 91 counts/°F | 275 °F: 0.45 V, 33 counts/°F |
| Probe | 47 kΩ | 45 °F: 2.90 V, 97 counts/°F | 110 °F: 1.75 V, 157 counts/°F | 175 °F: 0.75 V, 83 counts/°F |

The board used 10 kΩ for the probes before. At 45 °F that sat at 3.21 V (about 0.1 V from the
rail) with only 25 counts/°F, and a 1% rail error was worth about 12 °F there.

Self-heating is under 0.25 mW at any point in either range, so it is negligible.

### How the firmware reads them

The code is in `src/sensors.cpp`; the input table and the thresholds are in `src/config.h`.

- Every 500 ms each input is read once, +3V3 first, at `GAIN_ONE`. A conversion that hasn't
  finished in 20 ms, or a negative reading, is an ADC error (the library's own
  `readADC_SingleEnded()` waits forever if an ADS1115 stops answering).
- Each raw sample is classified by V/Vcc: **open** at ≥ 0.98, **short** at ≤ 0.01, otherwise
  **OK**. +3V3 itself must be within 3.13–3.47 V, or every input counts as an ADC error.
- If the +3V3 sample is bad, the thermistors are not sampled that cycle.
- An OK sample makes the input OK at once. Open, short and ADC error samples count together:
  3 in a row (`SENSOR_ERROR_LIMIT`, 1.5 s) make the input OPEN or ERROR, after the last one;
  until then the input keeps its state and the volts of its last OK sample.
- Volts are not filtered. The last OK sample is converted with `Rt = Rs · V / (Vcc − V)` and
  Steinhart–Hart, using the last OK +3V3 sample as Vcc. `readSensors()` then filters the
  temperature as it stores it: an EMA with α = 0.2 per sample (about 2 s delay), seeded from the
  first reading (cabinet) or when a probe becomes present.
- **Cabinet:** an open or failed cabinet input, or a failed +3V3, aborts the smoker (see Abort).
  Without a reading (before the first OK sample, or once the input is not OK) `temperature` is
  `NO_TEMPERATURE`:
  no PID, no ABORT check, the LCD shows `---°` and the status sends `"smokerTemperature": null`.
  Start-up ends within 3 samples, as OK or as an abort. A brief cabinet connector dropout
  (under 3 samples) does not abort.
- **Probes:** open means unplugged, which is normal; short and ADC error are treated the same.
  An unplugged probe is left out of the status and its alarm is off; its target is kept.

## Safety behaviour

- **Watchdog:** the loop task is watched with a 15 s timeout. The longest normal stall is an MQTT
  reconnect (2 s TCP connect + 2 s broker reply); the DNS lookup is asynchronous, because the core's
  `WiFi.hostByName()` can block for 15 s. During an OTA upload the heater is held off and the
  watchdog is reset on each progress callback.
- **Resume:** the cook (target, probe targets, elapsed time, timer remaining) is kept in RTC
  memory. It resumes after a watchdog, software (including OTA) or crash reset, at most 3 times in
  10 minutes, but never after power-on or brownout. The status reports `bootReason` and `resumed`.
- **Heat-up watch** (`heatwatch.cpp`, after Marlin's `HeaterWatch`): on every cabinet reading
  while a cook runs, a cabinet more than `WATCH_DOG_TEMP_MARGIN` (20 °C) below the target must rise
  `WATCH_DOG_TEMP_INCREASE` (3 °C) within `WATCH_DOG_TEMP_PERIOD_MS` (10 min), or the smoker aborts
  with `heatingFailed`. Each checkpoint reached starts the next step at once, with a fresh period;
  the watch stops once the next checkpoint would be inside the margin, and starts again on a gross
  drop below it. It doesn't look at the duty cycle. Only a reading and `endCook()` change it, so
  resending a target can't push the deadline out; turning the cook off and on, or a reset, gives a
  fresh period. The three values are guesses until the next cook is measured (issue #52). At boot
  the sensors are read (up to 3 times, 500 ms apart) until the cabinet has a reading, before a cook
  is resumed.
- **Abort:** a filtered cabinet reading above `ABORT_TEMP` (175 °C), a cabinet or +3V3 sensor
  fault, an ADS1115 that fails to start at boot, or a cabinet that stops heating (heat-up watch)
  ends the cook, turns the heater off and sets `abort` and `abortReason` (`overTemperature`,
  `cabinetSensor`, `reference`, `adc`, `heatingFailed`) in the status. Sensors are still read, for the display only. Wi-Fi, MQTT and OTA keep running. Only unplugging the
  smoker clears it.
- The smoker's own thermal cutoff stays in the heater circuit as the last line of defence. A
  resistive (corroded) cabinet connection that reads too cold can't be detected by the firmware.

## Commands

MQTT `smoker/<id>/set/<key>` carries the plain value; the legacy `smoker/<id>/command` topic and the
WebSocket carry `setKey=value`, which `commands_enqueueLegacy()` turns into the same key. Only the
keys in `handleCommand()` are accepted; internal events (Wi-Fi state) don't go through the command
queue, so no command reaches them.

- Temperatures are °C, with at most one decimal (`107.2`, `135`, `0`), in commands and in the
  status; only the LCD converts to the display unit. Whole °F targets survive the trip: 75 °F is
  `23.9` and 225 °F is `107.2`, the limits in `config.h`. Commands are parsed into whole tenths
  (`parse_tenths()`, `^[+-]?\d+(\.\d)?$`), so `107.25`, `107.`, `.5`, `1e2` and whitespace don't
  parse. The status sends `null` for no reading and `0` for no target.
- `targetTemp` that doesn't parse ends the cook (fails safe); `probeNTarget`, `cookTime` and the PID
  gains that don't parse are ignored. A temperature that parses but is out of range (`-5`, `200`) is
  ignored; `0` ends the cook or clears the probe target.
- Probe labels are saved in NVS (`settings.cpp`), cut to `PROBE_LABEL_LENGTH` bytes on a UTF-8
  character boundary.
- `holdProbe` (`0`, `1`..`PROBE_COUNT`) and `holdTemp` (°C, `HOLD_MIN_TEMP`..`MAX_TEMP`) set
  Auto-Hold (`hold.cpp`); `0` in either turns it off, anything else that doesn't parse or is out of
  range is ignored, and both are ignored while aborted. They never start a cook. Once armed, the
  hold probe's alarm triggers it (`holdActive`). While the hold probe is more than
  `HOLD_COAST_EXIT_MARGIN` above `holdTemp` it coasts (`holdCoasting`, `targetTemp`
  `HOLD_COAST_FLOOR_TEMP`), then it holds (`targetTemp` `holdTemp`); an unplugged hold probe ends
  the coast, so the meat never cools unwatched. A new `holdTemp` while coasting can end the coast;
  turning Auto-Hold off while coasting leaves `targetTemp` at `holdTemp`, never at the coast floor.
  A `targetTemp` while active turns Auto-Hold off, one while only armed keeps it; `endCook()`
  turns it off. It is per-cook state: kept in the RTC resume, never in NVS.
- Auto-Hold coast-down: a 12-14 lb brisket (about 20 kJ/K) has about twice the thermal mass of the
  cabinet with its water pan (9-13 kJ/K), so a cabinet held at `holdTemp` caps the meat's cooling at
  a few degrees an hour, and the meat stays above 82 °C (180 °F) for hours. Coasting at 38 °C
  (100 °F) about doubles the difference that cools it. The heat-up watch needs nothing for it:
  while coasting the cabinet is above its target, so the watch is idle; when the coast ends, the
  target rises to `holdTemp`, and the watch starts if the cabinet is far below it.
- Probe targets end the cook: with Auto-Hold off, `endCook()` runs once every probe with a target
  is at it (its alarm; `probetargets.cpp`). With Auto-Hold on (probe and temperature set, armed,
  coasting or holding) it never ends on probe targets. Probe targets are kept.
- The worst-case status JSON is 778 bytes (measured with `measureJson`, ArduinoJson 7.4.1): four
  12-byte labels of `"` or `\` (escaped to two bytes each; other control characters are written
  as-is), abort, Auto-Hold and every number at its longest. It fits in the 1024-byte status and
  MQTT buffers.

## Security

Accepted risks (review S5, 2026-12-11). The controller has no authentication:

- **MQTT:** it connects to `MQTT_SERVER` without a username, password or TLS. Any client that can
  reach the broker can publish to `smoker/<id>/set/<key>` (or the legacy `smoker/<id>/command`): set the cabinet target (up to
  `MAX_TEMP`), the PID gains, the cook timer, or end the cook.
- **OTA:** anyone on the LAN can upload new firmware, which then controls the 120 V heater.
- **Port 80 WebSocket** (`/ws`, used manually): anyone on the LAN can send the same commands.

If that changes, the mitigations are: broker users for the controller and the backend (the backend
already supports a username and password) with an ACL that limits the controller to its own
topics; an OTA password (`ArduinoOTA.setPasswordHash()` plus `upload_flags = --auth=…`); and TLS
on port 8883 (about 40 KB of RAM and 1–2 s per connection, which fits the watchdog).
