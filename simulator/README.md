# Smoker Simulator

A Node.js MQTT simulator that behaves like the smoker firmware, for testing the backend and frontend
without hardware.

## Features

- Simulates the cabinet and probe temperatures: the cabinet heats toward its target, the probes
  rise slowly toward theirs and never pass the cabinet; above its target the cabinet cools toward
  the room, and a probe above the cabinet cools toward it
- MQTT presence with birth and Last Will and Testament (LWT) messages
- Publishes retained telemetry to `smoker/<smokerId>/status` every 5 seconds
- Accepts commands on `smoker/<smokerId>/set/<key>`, and on the legacy `smoker/<smokerId>/command`
- Simulates unplugged probes and a cabinet that cannot get hot enough
- Simulates a safety abort, a failed cabinet sensor and a cook resumed after a reset

## Installation

```bash
npm install
```

## Configuration

Edit `config.json`:

```json
{
  "smokerId": "smoker123",
  "mqttBroker": "mqtt://localhost:1883",
  "publishInterval": 5000,
  "activeProbes": 4,
  "maxCabinetTemp": null,
  "bootReason": "powerOn",
  "resumeCook": null,
  "abortReason": null,
  "abortAfterSeconds": 60,
  "cabinetSensorFaultAfterSeconds": null,
  "heatWatchPeriodSeconds": 600,
  "thermalSpeedup": 1
}
```

- **smokerId**: unique identifier for the smoker
- **mqttBroker**: MQTT broker URL
- **publishInterval**: telemetry publish interval in milliseconds
- **activeProbes**: number of probes (0-4) that are plugged in; probes after these are unplugged and
  report a `null` temperature
- **maxCabinetTemp**: the hottest the cabinet gets, in °C (default `null`, no limit). Set
  it below the target to simulate a cabinet that cannot get hot enough: the heater then stays at full
  power below the target. More than 20 °C below the target, that ends in a `"heatingFailed"` abort
  (see `heatWatchPeriodSeconds`)
- **bootReason**: why the simulated device last restarted, sent as `bootReason`: `"powerOn"`
  (default), `"software"`, `"crash"`, `"watchdog"`, `"brownout"` or `"other"`
- **resumeCook**: the cook that was running before the restart (default `null`, none), for example
  `{ "targetTemp": 107.2, "cookMinutes": 120, "timerMinutes": 240 }` (target in °C with at most 1 decimal, minutes
  already cooked, minutes left on the cook timer; `timerMinutes` 0 or left out: no timer). A
  `targetTemp` outside 23.9-135.0, or with more than 1 decimal, is not resumed. As the firmware, it is resumed only when `bootReason`
  is `"software"`, `"crash"` or `"watchdog"`; then the cook runs on from the start, with the cabinet at
  the target (or `maxCabinetTemp`, if lower), and `resumed` is `true`
- **abortReason**: simulates a safety abort (default `null`, none): `"overTemperature"`,
  `"heatingFailed"`, `"reference"` (the +3V3 reference failed: the cabinet and probe temperatures turn `null`) or
  `"adc"` (the ADC failed to start: aborted from the start, every temperature `null`, nothing
  resumed). As the firmware, an abort ends the cook, the heat stays off, a non-zero `targetTemp` is
  ignored, and it stays aborted until the simulator is restarted. For a `"cabinetSensor"` abort, set
  `cabinetSensorFaultAfterSeconds`
- **abortAfterSeconds**: seconds after start before the abort (default 60; not used by `"adc"`)
- **cabinetSensorFaultAfterSeconds**: seconds after start before the cabinet sensor fails, open or
  shorted, and stays failed (default `null`, never). As the firmware, the last reading holds for 1.5 s
  (3 bad samples in a row), then `smokerTemperature` turns `null` and the smoker aborts with
  `"cabinetSensor"`, unless it has already aborted
- **heatWatchPeriodSeconds**: the heat-up watch period (default 600, the firmware's). As the
  firmware, while a cook runs and the cabinet is more than 20 °C below the target, it must rise 3 °C
  within each period, or the smoker aborts with `"heatingFailed"`. Set it shorter to test that abort
  quickly, with `maxCabinetTemp` more than 20 °C below the target; keep it above 60, because the
  simulated cabinet starts heating a minute after the cook starts
- **thermalSpeedup**: speeds up the probes and the cooling (default 1, about real time; must be
  above 0). At 1 a probe rises 0.5 °C every 3-5 minutes, the cabinet cools from 121 to 66 °C
  (250 to 150 °F) in about 23 minutes, and a probe cools toward the cabinet about 14 times
  slower. The cabinet heats 0.5 °C per `publishInterval` whatever the value. To run Auto-Hold
  end to end in minutes, use a `thermalSpeedup` of 180 with a `publishInterval` of 1000

Command-line overrides: `--smokerId <id>` and `--probes <0-4>`.

## Running the Simulator

```bash
npm start
```

The simulator connects to the broker, publishes `online` to `smoker/<smokerId>/presence`, subscribes
to the command topics and publishes telemetry every `publishInterval`.

## Commands

The key is the last level of `smoker/<smokerId>/set/<key>` (QoS 1), the payload the plain value. The
rules are the firmware's; a key not in this list is ignored. Temperatures are °C, with at most 1
decimal digit (`107`, `107.2`).

| Key | Value | Rules |
|-----|-------|-------|
| `targetTemp` | °C, at most 1 decimal | 23.9-135.0; `0`, or anything that isn't such a number, turns the heat off; out of range is ignored |
| `cookTime` | whole minutes | counts down from now; `0` ends the cook; negative counts as `0` |
| `probeNTarget` (N = 1-4) | °C, at most 1 decimal | 23.9-107.2; `0` clears it; anything else is ignored |
| `probeNLabel` (N = 1-4) | text | truncated to 12 bytes |
| `holdProbe` | whole number | Auto-Hold probe 1-4; `0` turns Auto-Hold off; anything else is ignored; never starts a cook |
| `holdTemp` | °C, at most 1 decimal | Auto-Hold temperature 60.0-135.0; `0` turns Auto-Hold off; anything else is ignored; while active it can end the coast and moves `targetTemp` |
| `kp`, `ki`, `kd` | decimal, not negative | stored and logged only: the simulation has no PID |

Example: `mosquitto_pub -t smoker/test/set/targetTemp -m 107.2 -q 1`

The legacy topic `smoker/<smokerId>/command` takes `setKey=value`: `setTemp` maps to `targetTemp`, any
other `setX` to `x` (`setProbe1Target=73.9` is `probe1Target`).

## Telemetry Payload

```json
{
  "smokerTemperature": 106.5,
  "smokerTarget": 107.2,
  "cookTimer": 14400,
  "cookTime": 3600,
  "dutyCycle": 0.55,
  "probe1Temperature": 62.5,
  "probe1Target": 73.9,
  "probe1Alarm": false,
  "probe1Label": "Brisket",
  "probe2Temperature": null,
  "probe2Target": 0,
  "probe2Alarm": false,
  "probe2Label": "Probe 2",
  "holdProbe": 1,
  "holdTemp": 65.6,
  "holdActive": false,
  "holdCoasting": false,
  "abort": false,
  "bootReason": "powerOn",
  "resumed": false,
  "rssi": -55,
  "ip": "192.168.1.50",
  "uptime": 3600
}
```

Temperatures are °C rounded to 1 decimal. Probes 3 and 4 follow the same pattern. `cookTimer` is the seconds left on the cook timer (0 when
none is set), `cookTime` the seconds since the cook started. A target of `0` means none is set; a
probe temperature of `null` means the probe is unplugged; a `smokerTemperature` of `null`, that the
cabinet has no reading. `abort` is `true` after a safety abort,
and `abortReason` (sent only then) says why; `resumed` is `true` when this boot resumed a cook.

Auto-Hold: with `holdProbe` and `holdTemp` set, when that probe's alarm trips (above its target)
`holdActive` turns `true`. While the probe is more than 8.3 °C (15 °F) above `holdTemp` it coasts:
`holdCoasting` is `true` and the smoker target is 38 °C (100 °F), so the meat cools faster. Then it
holds: `holdCoasting` turns `false` and the smoker target is `holdTemp`. An unplugged hold probe ends
the coast; a `holdTemp` sent while coasting ends it when the probe is no longer above the new exit.
Turning Auto-Hold off while coasting leaves the smoker target at `holdTemp`.
A `targetTemp` sent while active turns Auto-Hold off; one sent while only armed keeps it. The end of
the cook turns it off. Probes rise to one step (0.5 °C) past their target, so the alarm, and
Auto-Hold, can trip.

Probe targets end the cook: with Auto-Hold off, the cook ends (`targetTemp` 0) once every probe with
a target is above it. With Auto-Hold on (probe and temperature set) it never ends on probe targets.

## MQTT Topics

| Topic | Direction | Description |
|-------|-----------|-------------|
| `smoker/<smokerId>/presence` | Publish | LWT/birth messages (`online`/`offline`), retained |
| `smoker/<smokerId>/status` | Publish | Telemetry (JSON), retained |
| `smoker/<smokerId>/set/<key>` | Subscribe | Commands, plain value |
| `smoker/<smokerId>/command` | Subscribe | Legacy commands, `setKey=value` |

## Testing with the Backend and Frontend

1. Start the backend server
2. Start the simulator: `npm start`
3. The backend should see the smoker as online through the presence topic
4. Start the frontend (from `www/`); it should show the smoker and probe data
