# Firmware review (2026-12-11)

Review of the firmware for controller board rev 3.0.0 (KiCad project `boards/controller/Controller`) with
power module rev 2.0.0. Hardware facts and the divider design are in `NOTES.md`.

Board facts used below: probe jacks J5–J8 (PROBE 1–4), ESP32 U3, supply net `+3V3` (made on the
controller by U4 from the +5V on the cable).

The review covered every file in `src/` except the generated `src/ui/`, plus `platformio.ini`, the
TFT_eSPI and LVGL configs, and the command/status contract with `server/` and `www/`. The firmware
builds as it is (`pio run`: RAM 15.5%, flash 68.8% of the 1.25 MB app partition, `LCD_SUPPORTED` off).

**Status (2026-12-12):** every decided item is implemented (see "Implementation notes"); B6 and B7
are still skipped.

**Process:** we go through the items one at a time and record each decision in the table below. A
skipped item is revisited at the end. Nothing is implemented until every item is decided; then all
the changes go in together. **Decide:** in an item marks a question for you. Within each section
the items are in priority order.

## Decisions

Status: open, decided, skipped or superseded.

| ID | Item | Status | Decision |
|---|---|---|---|
| B1 | Divider resistor values | decided | `TEMP_SERIES_RESISTOR` 15000, `PROBE_SERIES_RESISTOR` 47000 (values chosen 2026-12-11) |
| B2 | Divider formula | decided | Accepted: float `Rt = Rs·V / (Vcc − V)` in one helper that only converts divider voltage to resistance, Vcc passed in (for B3); drop the integer math |
| B3 | Use the measured +3V3 as Vcc | decided | Accepted: read ADS2 AIN2 each cycle before the sensors, same gain; pass it as Vcc to the B2 helper for all five inputs; outside 3.13–3.47 V (±5%) = ADC fault (heater off, reported as in S2); accept the ≤0.5 °F ADS1/ADS2 reference mismatch (no board change). Filtering for all channels incl. Vcc: EMA α = 0.2 per 500 ms sample on volts, seeded with the first sample that passes the fault checks, replacing `readADC_Avg()`; fault checks run on raw samples; no median-of-3 unless spikes show up. This changes S3’s fix to seeding the EMA |
| B4 | Probe ADC channels | decided | Accepted: one input table in `config.h` (ADC, pin, series resistor, sensor type → coefficients): P1–P3 ADS1 AIN1–3, P4 ADS2 AIN0, cabinet ADS2 AIN1, +3V3 ADS2 AIN2; read cycle loops over it (+3V3 first); `readTemperature()` takes the entry, no coefficients inferred from the ADC; per-entry EMA state replaces the five buffer/index globals |
| B5 | Drive the heater pin first | decided | Accepted: first lines of `setup()` (before `Serial.begin()`): `digitalWrite(HEAT_PIN, LOW)` then `pinMode(OUTPUT)`; same for `LED_PIN` (its use per Q3); remove the later duplicates |
| B6 | TFT reset and backlight pins | skipped | Revisit at the end. Proposed: `TFT_RST 14`, `TFT_BL 27` + `TFT_BACKLIGHT_ON HIGH`, `TFT_MISO -1` (J1 has no MISO); open question: plain on vs PWM; check the 130 × 161 LVGL resolution against the panel |
| B7 | Keyboard | skipped | Revisit at the end, with the per-key resistance readings and the key mapping. Proposed: GPIO36 every ~20 ms with `analogReadMilliVolts()`, voltage bands at midpoints, 3-sample debounce, press/repeat events to the LCD UI |
| S1 | A stalled loop can leave the heater on | decided | Accepted: heater off in OTA `onStart` (until end/error), WDT reset in `onProgress`; PubSubClient `setSocketTimeout(2)` + 2 s `WiFiClient` connect timeout; ESP-IDF task watchdog on the loop task, reset once per loop (timeout: see below); one `heater_off()` used by every off path. Resume (option b): target, cook time remaining (minutes, not `millis()`) and probe targets in `RTC_NOINIT_ATTR` memory with a marker + checksum, cleared when the cook ends; resume only after `ESP_RST_TASK_WDT`/`INT_WDT`/`WDT`, `ESP_RST_SW` (incl. after OTA) or `ESP_RST_PANIC`, at most 3 resumes in 10 min (counted in RTC memory), then end the cook with a fault; no resume after `ESP_RST_POWERON` (incl. EN) or `ESP_RST_BROWNOUT`; boot reason and resumed yes/no always in the status. Watchdog timeout 15 s (correction 2026-12-12: the core's DNS lookup can block 15 s, not 4 s, so the lookup is now asynchronous and the worst normal stall is about 4 s: TCP 2 s + broker reply 2 s). A separate heater-control task was considered and left for later |
| S2 | Sensor faults | superseded | Superseded 2026-12-17 by the sensor fault cleanup (see "Sensor fault cleanup" below). Earlier decision: Accepted (revised): classify each raw sample by V/Vcc: open ≥ 0.98, short ≤ 0.01, else OK; ADC error = conversion not done in 20 ms (own `startADCReading()`/`conversionComplete()` loop, replacing the library's endless wait) or a negative reading; a state change needs 3 matching samples (1.5 s); only OK samples go into the EMA, which restarts from the first OK sample. **Cabinet only** has fault handling: open/short/ADC error or Vcc outside 3.13–3.47 V = cabinet fault → heater off, PID held; clears automatically after 10 s OK and the cook carries on. **Probes:** open = unplugged (normal); short and ADC error treated the same; reported absent (temperature left out of the status, LCD `---°`), alarm cleared and held off, target kept, no fault field, no notification; replaces the "> 0 °C" test (C8). **Boot:** ADS2 init failure = cabinet fault (heater off); ADS1 init failure no longer aborts, probes 1–3 show unplugged and it goes in the S1 boot info. How the cabinet fault is reported in the status: see S2a |
| S2a | How a cabinet fault is reported in the status | decided | Decided 2026-12-17: a cabinet fault is an abort, so it is reported as one. `AbortState {active, reason}` in `status_state.abort` (and `pendingAbort` in `main.cpp`, set via `requestAbort()`); status keeps `abort` (bool) and adds `abortReason` (`overTemperature`, `cabinetSensor`, `reference`, `adc`) only while aborted |
| S3 | Rebooting during a cook can latch an abort | decided | Accepted: the false-hot start is fixed by B3 (EMA seeded) and S2 (only OK samples filtered). In addition: no `ABORT_TEMP` check and no PID until the cabinet has a valid filtered reading (state OK, EMA seeded; heater off until then, about 1.5 s after boot); the abort check uses the filtered value, not raw samples. Clearing an abort: S4 |
| S4 | Abort stops all communication | decided | Accepted, option (a): abort (now only over-temperature, filtered cabinet > `ABORT_TEMP`) clears only by a reboot. While aborted: heater off via `heater_off()`, no PID, `ws_loop()` keeps running (Wi-Fi, MQTT, status, OTA). Abort is reported in the status so the backend can notify (field format with S2a). Abort ends the cook and clears the S1 resume marker. No "rising with heater off" check (the abort notification is enough). No remote reboot command: clearing an abort means unplugging the power cord at the smoker. Note: a power-on reset never resumes a cook (S1) |
| S5 | Anyone who can reach the broker or the LAN controls the heater | decided | No change: leave MQTT without credentials or TLS, OTA without a password, and the port 80 web server / WebSocket (used manually). Document the risks in a Security section of `NOTES.md`: who can command the heater over MQTT, OTA and the WebSocket, and the mitigations if that changes (broker users + ACL, OTA password hash, TLS). C4 stays relevant because the WebSocket stays |
| C1 | The app can't turn the smoker off | decided | Accepted: handle `setTemp=0` before the range check as "off": target 0, `heater_off()`, no PID, cook timer cleared (`cookStartTime`, `cookEndTime`), S1 resume marker cleared; probe targets kept. Non-zero values still range-checked (C2). Manual review after implementation (see below) |
| C2 | An out-of-range target is ignored silently | decided | Silent rejection and optimistic app updates are fine (no change). Firmware target limits and the cabinet working range aligned to **75–275 °F** (`MIN_TEMP` 23.9 °C, `MAX_TEMP` 135 °C); update the cabinet range in `NOTES.md` to match. The PID "on" test becomes target > 0 (C1); `MIN_TEMP` is only the range check |
| C3 | `setCookTime=0` turns the heater off at once | decided | No change: `setCookTime=0` keeps meaning "end the cook now" |
| C4 | WebSocket commands run on another task | decided | Accepted: the WebSocket handler only copies the command into a FreeRTOS queue (8 × 64 bytes); `loop()` drains it and calls `handleCommandEvent()`, so all commands run on the loop task; commands over 63 characters or arriving with the queue full are dropped with a log line (labels ≤ 48 characters); the copy also fixes the WebSocket half of C6 |
| C5 | Wi-Fi reconnect | decided | Accepted: send `"wifiDisconnected"` (typo fixed) and `"wifiConnected"` once per transition; `WiFi.setAutoReconnect(true)` once, no `WiFi.begin()` from the disconnect path, fallback `WiFi.reconnect()` every 30 s while still disconnected; `mqtt_loop()` does nothing until Wi-Fi is up (back-off restarts then); `ws_wifiAction` `volatile` |
| C6 | One-byte writes past the receive buffers | decided | Accepted: WebSocket half fixed by C4; the MQTT callback copies into the same C4 queue instead of writing `payload[length]`, so both sources share one path and one 63-character limit |
| C7 | Cook timer details | decided | Accepted: one "end cook" routine used by `setTemp=0` (C1), timer expiry and so `setCookTime=0` (C3): target 0, `heater_off()`, clear `cookStartTime` and the timer, clear the S1 resume marker. Timer as `unsigned long` start + duration (ms) + a "timer set" flag; expiry `millis() − timerStart >= timerDuration` (fixes the 24.8-day signed `long` overflow that stops the timer from ever ending the cook, and survives the 49-day `millis()` wrap); elapsed cook time the same way; remaining time clamped at 0 in the status and on the LCD. Part of the C1 manual review |
| C8 | "Probe present" means above 0 °C | decided | Accepted: probe present = input state OK (S2), replacing the "> 0 °C" tests in `status.cpp` and `interface.cpp`. LCD cabinet: temperature when OK (≤ 0 °C is valid), `Err°` on a cabinet fault (not `---°`). How the fault is reported in the status stays with S2a |
| C9 | Reported temperatures are truncated | decided | Accepted: `units_toLocalTemperature()` rounds with `lround()` instead of truncating (°F and °C); still an integer, so JSON and backend unchanged. Targets were checked: their °F→°C→°F round trip is already exact across 75–275 °F |
| C10 | PID gains reset on reboot | decided | No change, option (b): `setKp/Ki/Kd` are for calibration only and stay RAM-only; every reboot, including an S1 resume, goes back to the compiled-in gains; tuned values are put in the code by hand |
| Q1 | The TFT and LVGL configs aren’t in git | decided | Accepted: `include/tft_setup.h` (TFT_eSPI 2.5.43 picks it up and skips its own `User_Setup.h`): `ST7735_DRIVER`, `TFT_RGB_ORDER TFT_RGB`, pins (per B6), fonts + `SMOOTH_FONT`, SPI 27 MHz; `include/lv_conf.h` copied from the current one (Montserrat 10/12/20/22/24, `LV_USE_TFT_ESPI 1`); `build_flags = -I include`; nothing edited inside `.pio/`. `LCD_SUPPORTED` on by default (may need Q4). Check the ST7735 tab variant on the real panel with B6 |
| Q2 | The Wi-Fi password is in git | decided | Accepted: `src/secrets.h` (`WIFI_SSID`, `WIFI_PASSWORD`) git-ignored in `firmware/.gitignore`, committed `src/secrets.h.example` with placeholders; `config.h` includes it and stops the build with a clear `#error` if it is missing; MQTT host stays in `config.h`. History: option (c), leave it (no password change, no rewrite) |
| Q3 | The ESP LED repeats the heater LED | decided | Accepted: D1 (IO2) no longer follows the heater (D3 on IO5 shows heat in hardware). Patterns, highest priority first: fast blink 4 Hz = abort; short flash every 2 s = no Wi-Fi; slow blink 1 Hz = Wi-Fi up, MQTT not; on = Wi-Fi and MQTT connected; off = booting or hung |
| Q4 | Flash size | decided | Accepted: `board_upload.flash_size = 8MB`, `board_build.partitions = default_8MB.csv` (2 × 3.2 MB OTA slots, 1.5 MB SPIFFS, 64 KB coredump); pin exact versions: platform espressif32@6.9.0, AsyncTCP 3.3.6, ESPAsyncWebServer 3.7.2, PID 1.2.1, Adafruit ADS1X15 2.5.0, ArduinoJson 7.4.1, TFT_eSPI 2.5.43, lvgl 9.1.0, PubSubClient 2.8. First flash with the new partition table over serial (J4) |
| Q5 | Dead code and small fixes | decided | Accepted: remove `B_MODEL`, `calculate_Temperature_B_Value()`, `TEMP_BETA`/`PROBE_BETA`, `resistance1-3`, `debugBuffer`, the `CommandAction` enum, the empty `status_init()`, `readADC_Avg()` and the five buffer/index pairs; `reading`/`voltage`/`resistance` become locals; fix the "seconds" log in `mqtt.cpp`; rename `FERINHEIT` → `FAHRENHEIT`, `deubg_Json` → `debug_Json`; `debug_sendProbeDebug()` sends float voltage, resistance and the S2 state; normal include guard at the top of `mqtt.h` |

## Implementation notes (2026-12-12)

All decided items are implemented. `pio run` builds with `LCD_SUPPORTED` on: RAM 37.1%, flash
1.2 MB = 36.1% of the new 3.2 MB app slot (it would have been 92% of the old 1.25 MB slot). Not yet
run on hardware.

New files: `src/sensors.*` (B2–B4, S2), `src/heater.*` (one `heater_off()`), `src/resume.*`
(S1 resume), `src/commands.*` (C4/C6 queue), `src/secrets.h.example`, `include/tft_setup.h`,
`include/lv_conf.h`. `src/secrets.h` was created locally from the old `config.h` values and is
git-ignored.

Where the code differs from, or adds to, the decisions:

- **S1, DNS:** the decision assumed the DNS lookup waits at most 4 s. The core's
  `WiFi.hostByName()` waits up to 15 s, so a reconnect could have stalled 19 s, past the 15 s
  watchdog. The MQTT code now looks the broker up asynchronously (lwIP `dns_gethostbyname()` on the
  lwIP thread) and connects by IP address.
- **S1, resume data:** the timer remaining and the elapsed cook time are stored in seconds (the
  decision said minutes), so a resume doesn't lose up to a minute. Elapsed cook time is resumed
  too.
- **S1/S4, status fields:** the status JSON gets `abort`, `bootReason` (`powerOn`, `software`,
  `crash`, `watchdog`, `brownout`, `other`), `resumed`. These are provisional until S2a decides the status format. No cabinet-fault
  field (S2a); during a fault `smokerTemperature` keeps the last valid value.
- **S2/S4, ADC init (revised):** an ADS1115 that does not answer at boot after a second try aborts
  for either ADS1 or ADS2. This replaces the S2 boot rule (ADS2 = cabinet fault, ADS1 = probes
  absent). A boot abort never resumes a cook. Sensors are not read while aborted.
- **S4:** while aborted, a non-zero `setTemp` is rejected (logged). `setTemp=0` still works.
- **C5:** instead of a `volatile` flag written by the Wi-Fi event task, `ws_loop()` polls
  `WiFi.isConnected()` and reports transitions, so no state is shared between tasks.
- **PID mode:** the PID is switched on (AUTOMATIC) when `computePID()` first runs with a valid
  cabinet reading, and off (MANUAL) whenever heating stops. This avoids starting it from a stale
  or zero reading after a resume or a cabinet fault. The integral starts from 0 each time.
- **Q1, correction:** the two config files were in git after all: `78ae9f8` force-added
  `.pio/libdeps/esp32dev/TFT_eSPI/User_Setup.h` and `lvgl/lv_conf.h`. The real risk was a library
  reinstall overwriting them, which happened during this work: pinning the versions (Q4) made
  PlatformIO reinstall TFT_eSPI. I restored the tracked file with `git restore`. A clean build
  with an `#error` added to that file confirmed that TFT_eSPI now uses `include/tft_setup.h`, and
  LVGL built without the `.pio` copy of `lv_conf.h`. The two `.pio` files are now unused and can be
  removed from git with `git rm --cached` (not done).
- **Q5:** the probe values in `status_state` became arrays (`probe[]`, `targetProbe[]`,
  `alarmProbe[]`, `probePresent[]`); the JSON keys are unchanged.

## Sensor fault cleanup (2026-12-17)

The S2 implementation had grown too much state (per-input debounce, a 10 s recovery timer,
`temperatureValid`, `cabinetFault`) for a smoker controller. The user simplified it; this replaces
S2's fault handling and the S2/S3 parts of the implementation notes above. Current behaviour is in
`NOTES.md` ("How the firmware reads them", "Safety behaviour").

- **Input state** (`sensors_update()`): OK at once on an OK sample; OPEN at once on an open
  sample; ERROR after `SENSOR_ERROR_LIMIT` (3) short or ADC error samples in a row. `errorCount`
  resets only on an OK sample while already OK.
- **EMA on temperature, not volts:** inputs keep the raw volts of their last OK sample (no filter,
  +3V3 included); `readSensors()` applies the EMA to the cabinet and probe temperatures, seeded
  from the first reading or when a probe becomes present, so a probe plugged in mid-cook no longer
  starts from a stale or 0 V value.
- **Cabinet fault = abort, no recovery:** cabinet OPEN or ERROR, or +3V3 ERROR, sets `aborting`;
  `INPUT_STARTING` is not a fault. `loop()` handles every abort in one place (`endCook()`, then
  `aborted`), including the ADC start failure and the `ABORT_TEMP` check, which moved into
  `readSensors()`. One open cabinet sample aborts; a TODO in `readSensors()` records this in case
  aborts show up in real use.
- **No reading yet:** `temperature` starts as `NO_TEMPERATURE` (-1000 °C). The PID runs only when
  the target is above 0 and `temperature > NO_TEMPERATURE`; the LCD shows `---°` and the status
  sends `"smokerTemperature": null` until then (always present; probes are still left out). `Err°` is gone. Probes use the same value while
  unplugged (`probePresent[]` removed); the status leaves out `probeNTemperature` as before.
- **After an abort** sensors are still read (display only: cabinet cooling, probes and their
  alarms); a fault or `ABORT_TEMP` while already aborted does not start a new abort. The
  `static_assert` moved next to `InputIndex` in `config.h`; the `resume_save` TODO became a comment.
- **S2a decided:** `abort` plus `abortReason` in the status (see the table).

## Manual review after implementation

Code the user wants to review by hand once everything is implemented:

- **C1 / C7:** `endCook()` in `src/main.cpp` (used by `setTemp=0`, timer expiry, `setCookTime=0` and
  an abort) and everything it resets, plus the `setTemp` branch of `handleCommandEvent()`.

## B: Changes to match the board

- [ ] **B1. Divider resistor values.** The board has R4 = 15 kΩ (cabinet) and R1, R2, R3, R5 = 47 kΩ
  (probes); see `NOTES.md`. `config.h:12-13` has 22000 and 10000. Set them to 15000 and 47000.
- [ ] **B2. Divider formula.** Every NTC is now the bottom leg (series resistor to +3V3), so
  `main.cpp:139` must use `Rt = Rs · V / (Vcc − V)`, not `Rs · (Vcc / V − 1)`. With the current
  formula the cabinet reads about 230 °F at 75 °F. Do it in float: the integer version overflows
  `uint32_t` at low voltages and with 47 kΩ.
- [ ] **B3. Use the measured +3V3 as Vcc.** ADS2 (0x49) AIN2 measures +3V3 through R20 (1 kΩ) with C13.
  Read it with the same gain and use it as `Vcc` in B2 (ratiometric), instead of the fixed 3.3 V.
  ADS1 AIN0 and ADS2 AIN3 are tied to GND; don't read them.
- [ ] **B4. Probe ADC channels.** The board has PROBE1–3 on ADS1 AIN1–3, PROBE4 on ADS2 AIN0 and the
  cabinet on ADS2 AIN1. `main.cpp:355-358` reads ADS1 AIN0–3, so probe 1 reads the grounded AIN0 and
  PROBE4 is never read. `readTemperature()` picks coefficients by ADC (`main.cpp:142`), so PROBE4
  on ADS2 would get the cabinet coefficients. Pass the sensor type (or coefficients) in.
- [ ] **B5. Drive the heater pin first.** `setup()` sets `HEAT_PIN` LOW only after `ws_init()`
  (`main.cpp:285-288`). R17 holds IO5 low until then; move `pinMode`/`digitalWrite(HEAT_PIN, LOW)` to
  the top of `setup()` anyway.
- [ ] **B6. TFT reset and backlight pins.** The board wires display RST to IO14 and BL to IO27.
  TFT_eSPI's `User_Setup.h` has `TFT_RST 12` and no `TFT_BL`. Set `TFT_RST 14` (IO12 is a strapping
  pin that must be low at power-up), `TFT_BL 27` and `TFT_BACKLIGHT_ON HIGH`. The module has its own NPN
  on BL, so BL is active-high (about 2.6 mA) and can be PWM-dimmed. Do this together with Q1.
- [ ] **B7. Keyboard.** J2 (KB) is on GPIO36 (input only, ADC1_CH0), with the keyboard's own 2 kΩ
  pull-up, so no key pressed reads about 3.3 V. The firmware doesn't read it yet. Needs the per-key
  resistance readings (still to measure) for the thresholds.
  **Decide:** what each key does.

## S: Safety

- [ ] **S1. A stalled loop can leave the heater on.** The heater is time-proportioned by the loop
  (`computePID()`, `main.cpp:62-71`). Nothing turns it off if the loop stops:
  - During an OTA upload `ArduinoOTA.handle()` blocks the loop for the whole upload with IO5 in
    whatever state it was in (`server.cpp:107`, `onStart` only logs).
  - A hang (I2C lockup, a crash in a library) freezes IO5 the same way. No watchdog is enabled.

  Fix: set the heater off in `ArduinoOTA.onStart`. Enable the ESP32 task watchdog on the loop task
  with a reset after a few seconds; R17 holds IO5 low through the reset. The smoker's own thermal
  cutoff stays as the last line of defence.
- [ ] **S2. Sensor faults.** All five inputs now fail the same way: open or missing sensor → about
  Vcc, short → about 0 V.
  - An open cabinet sensor converts to a very cold cabinet, so the PID runs the heater at 100%;
    `ABORT_TEMP` only catches high readings.
  - A short currently returns 0.0 (`main.cpp:131-134`), which also runs the heater at 100%.
  - A failed I2C read isn't detected, and a slightly negative reading near 0 V
    (`readADC_SingleEnded` returns `int16_t`) becomes a huge `uint32_t` voltage at `main.cpp:128`.

  Fix: classify each reading as OK, open, short or ADC error, and keep the fault state per input.
  On a cabinet fault, turn the heater off and report the fault in the status JSON. On a probe fault,
  report the probe as absent.
  **Decide:** should a cabinet fault latch until you clear it, or clear itself when the reading
  comes back?
- [ ] **S3. Rebooting during a cook can latch an abort.** `readADC_Avg()` starts with a buffer of
  zeros, so for the first 10 samples (5 s) the average is a fraction of the real voltage. With the
  new formula (B2) a low voltage means a hot reading. The first reading after boot is 170 °C for a
  75 °F cabinet, 211 °C at 150 °F and 305 °C at 250 °F. So any cabinet warmer than about 80 °F
  (every reboot mid-cook, including after an OTA update) exceeds `ABORT_TEMP` (175 °C), and the
  abort latches until the next reboot. Fill the buffer with the first sample. Also don't check abort
  until the cabinet has a valid reading.
- [ ] **S4. Abort stops all communication.** When `abortError` is set, `loop()` returns before
  `ws_loop()` (`main.cpp:325-331`). Wi-Fi events, MQTT, the WebSocket status and OTA all stop, so the
  app shows the smoker as stale with no reason, and the board can't be updated over the air. An ADS
  init failure at boot (`main.cpp:292-310`) ends up in the same state. Keep `ws_loop()` running in
  abort, add an abort reason to the status JSON (so the backend can notify), and keep the heater off.
  **Decide:** should abort clear only on reboot, or also by command?
- [ ] **S5. Anyone who can reach the broker or the LAN controls the heater.**
  - MQTT connects without credentials (`mqtt.cpp:77`) to `mqtt.petrocik.net`, which is presumably
    reachable from the internet (`notes/pid_settings.sh` publishes to it). Any client that can
    publish to `smoker/<id>/command` can set the temperature or the PID gains.
  - The WebSocket on port 80 and OTA have no authentication either.

  **Decide:** add broker username/password (and TLS), an OTA password, and whether the device
  WebSocket is still needed now that everything goes through the backend.

## C: Correctness

- [ ] **C1. The app can't turn the smoker off.** `setTemp=0` is rejected: 0 °F converts to
  −17.8 °C, which is below `MIN_TEMP`, so `handleCommandEvent()` returns at `main.cpp:176` before
  the `== 0` "off" branch at `main.cpp:186`. That branch can never run. Accept 0 as off: target 0,
  heater off, cook timer cleared.
- [ ] **C2. An out-of-range target is ignored silently.** The firmware accepts 37–135 °C
  (99–275 °F), but the app's modal allows 0–300 °F and updates the UI optimistically, so a rejected
  value still shows as the target until the next status message. Return or report a rejection, and
  make the app's limits match.
  **Decide:** the real limits. Your cabinet range is 75–250 °F, but `MAX_TEMP` allows 275 °F.
- [ ] **C3. `setCookTime=0` turns the heater off at once.** It sets `cookEndTime = millis()`
  (`main.cpp:224`), and on the next loop the "cook time exceeded" branch turns the heat off.
  **Decide:** should 0 clear the timer instead (my suggestion), or keep its "stop now" meaning?
- [ ] **C4. WebSocket commands run on another task.** `ws_handleWebSocketMessage()` calls
  `handleCommandEvent()` from the AsyncTCP task, while `loop()` reads and writes the same state and
  the PID on the Arduino loop task. With `LCD_SUPPORTED` on, the LVGL calls in the handler
  (`lcd_setProbeLabel` and so on) run off the loop task, which LVGL doesn't allow and which can crash.
  MQTT commands are fine; they run inside `mqtt_loop()`. Fix: copy WebSocket commands into a small
  queue and handle them in `loop()`. This goes away if S5 drops the device WebSocket.
- [ ] **C5. Wi-Fi reconnect.**
  - `server.cpp:157` sends `"wifiDiscounted"`, which doesn't match `"wifiDisconnected"`, so the LCD
    Wi-Fi icon never shows a disconnect.
  - Every `STA_DISCONNECTED` event calls `WiFi.mode()` + `WiFi.begin()` again. These events repeat
    while the AP is away, so `begin()` restarts in a tight cycle and fights the core's own reconnect.
    Use `WiFi.setAutoReconnect(true)`, or retry on a back-off timer.
  - `ws_wifiAction` is written by the Wi-Fi event task and read in `loop()`; make it `volatile`.
- [ ] **C6. One-byte writes past the receive buffers.** `server.cpp:66` (`data[len] = '\0'`) and
  `mqtt.cpp:33` (`payload[length] = '\0'`) write one byte after the received data. Copy into a local
  buffer of known size and terminate that instead.
- [ ] **C7. Cook timer details.**
  - When the timer ends, `cookStartTime` isn't cleared, so `cookTime` keeps counting.
  - `cookTimer` in the status (`status.cpp:23`) and on the LCD can go negative for one cycle.
  - `cookEndTime`/`cookStartTime` are `long`, compared with `millis()` (`unsigned long`). Use
    `unsigned long` and elapsed-time comparisons (`millis() - start >= duration`) so they survive the
    49-day `millis()` wrap.
- [ ] **C8. "Probe present" means above 0 °C.** `status.cpp:28` and `interface.cpp:95` treat a probe
  as absent when it reads ≤ 0 °C (≤ 32 °F), so a probe in ice water disappears. Use the S2 fault
  state instead.
- [ ] **C9. Reported temperatures are truncated.** `units_toLocalTemperature()` returns `int` by
  truncation, so 107.9 °F reports as 107. Round instead. The backend's notification thresholds and the
  brisket recipe compare against these values.
- [ ] **C10. PID gains reset on reboot.** `setKp/Ki/Kd` only change RAM; a reboot goes back to
  200 / 0.08 / 10.
  **Decide:** store them in NVS (Preferences), or keep them in code and treat the commands as
  tuning-only?

## Q: Build, config and cleanup

- [ ] **Q1. The TFT and LVGL configs aren't in git.** `User_Setup.h` (TFT_eSPI) and `lv_conf.h` are
  edited inside `.pio/libdeps/`, which is git-ignored and is rebuilt on a clean checkout or a library
  update. Move both into the project: TFT_eSPI settings as `build_flags` with `-DUSER_SETUP_LOADED`,
  and `lv_conf.h` in `include/` with `-DLV_CONF_INCLUDE_SIMPLE`. Apply B6 there.
  **Decide:** should `LCD_SUPPORTED` be on by default now that the board has the display?
- [ ] **Q2. The Wi-Fi password is in git.** `config.h:4-5` is tracked and holds the SSID and
  password; they are in the history too. Move the Wi-Fi and MQTT credentials (S5) to a git-ignored
  `secrets.h` with a committed `secrets.h.example`.
  **Decide:** rotate the Wi-Fi password? It stays in the history either way.
- [ ] **Q3. The ESP LED repeats the heater LED.** `computePID()` drives `LED_PIN` (IO2, blue D1) with
  the heater, but D3 (amber) is wired to IO5 and already shows heat in hardware.
  **Decide:** use D1 for something else, for example on when Wi-Fi and MQTT are connected and
  blinking otherwise.
- [ ] **Q4. Flash size.** `board = esp32dev` assumes 4 MB flash (two 1.25 MB OTA slots), but U3 is
  an ESP32-WROOM-32UE-N8 (8 MB). The build already uses 69% with the LCD off. Set
  `board_upload.flash_size = 8MB` and an 8 MB OTA partition table (for example
  `default_8MB.csv`). Also pin library versions exactly; `^` ranges let a library update change the
  build.
- [ ] **Q5. Dead code and small fixes.**
  - Unused: `B_MODEL` (with a hard-coded R0 of 100 kΩ, wrong for both sensors), `resistance1-3`,
    `debugBuffer`, the `CommandAction` enum, the empty `status_init()`.
  - Globals that should be locals: `reading`, `voltage`, `resistance`.
  - `mqtt.cpp:98-100` logs a value in milliseconds as "seconds".
  - The `FERINHEIT` spelling.
