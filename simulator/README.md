# Smoker Simulator

A Node.js MQTT simulator that behaves like the smoker firmware, for testing the backend and frontend
without hardware.

## Features

- Simulates the cabinet and probe temperatures: the cabinet heats toward its target, the probes
  rise slowly toward theirs and never pass the cabinet
- MQTT presence with birth and Last Will and Testament (LWT) messages
- Publishes retained telemetry to `smoker/<smokerId>/status` every 5 seconds
- Accepts commands on `smoker/<smokerId>/set/<key>`, and on the legacy `smoker/<smokerId>/command`
- Simulates unplugged probes and a smoker that cannot reach its target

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
  "cannotReachTargetMinutes": 30
}
```

- **smokerId**: unique identifier for the smoker
- **mqttBroker**: MQTT broker URL
- **publishInterval**: telemetry publish interval in milliseconds
- **activeProbes**: number of probes (0-4) that are plugged in; probes after these are unplugged and
  report a `null` temperature
- **maxCabinetTemp**: the hottest the cabinet gets, in °C (default `null`, no limit). Set
  it below the target to simulate a smoker that cannot reach its target: the heater then runs at full
  power and `cannotReachTarget` turns true after `cannotReachTargetMinutes`
- **cannotReachTargetMinutes**: minutes at full power below the target before `cannotReachTarget`
  (default 30, as the firmware; lower it to test quickly)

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
  "cannotReachTarget": false,
  "probe1Temperature": 62.5,
  "probe1Target": 73.9,
  "probe1Alarm": false,
  "probe1Label": "Brisket",
  "probe2Temperature": null,
  "probe2Target": 0,
  "probe2Alarm": false,
  "probe2Label": "Probe 2",
  "rssi": -55,
  "ip": "192.168.1.50",
  "uptime": 3600
}
```

Temperatures are °C rounded to 1 decimal. Probes 3 and 4 follow the same pattern. `cookTimer` is the seconds left on the cook timer (0 when
none is set), `cookTime` the seconds since the cook started. A target of `0` means none is set; a
probe temperature of `null` means the probe is unplugged.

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
