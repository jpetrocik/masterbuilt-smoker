# Home Assistant support: spec

Draft, 2026-12-17. Branch `home_assistant`, from `fw/v2`.

## Goal

A controller board that someone with Home Assistant (HA) can buy, plug into their smoker, set up from a
phone, and then see and control in HA with no custom server, no YAML and no add-on: HA finds it through
MQTT discovery and shows it as a native device.

An owner runs one of two setups (decided 2026-12-17):

- **Server and app:** this repo's server and PWA, as today.
- **Home Assistant:** HA alone, with its own history, dashboards and automations; stall detection and recipes
  are offered as HA blueprints.

The firmware supports both with the same topics, so nothing has to be switched on the board. Running both at
once isn't a supported setup: the smoker obeys every command it receives, from either, and avoiding two
controllers is the owner's responsibility. Discovery is always published; there is no setting to turn it off. The
PWA stays separate from HA; whether it should ever use HA's API is left for later.

### Non-goals

- Porting the server's features (recipes, stall detection, FCM) into the firmware.
- A custom HA integration (Python, HACS). MQTT discovery is built into HA and needs nothing installed.
- ESPHome or Matter (see "Alternatives considered").

### Principles

- The firmware stays in charge of safety. HA can set targets and turn the smoker off; it cannot clear an
  abort or go past `MIN_TEMP`/`MAX_TEMP`/`ABORT_TEMP`. Losing HA, the broker or Wi-Fi never stops a cook.
- No maximum cook time: without a timer, a cook runs until it is stopped, however it was started (HA, server,
  keypad). A firmware limit (e.g. 24 h) may be decided later on `fw/v2`; this spec doesn't add one. (Decided
  2026-12-17.)
- Bad input fails safe: a `targetTemp` that isn't a number with at most one decimal turns the heat off
  (decided 2026-12-17; one decimal since #14).
- Keep the firmware simple: no extra state or layers beyond what each item below needs.

## Dependencies

- **Keypad and LCD menu (from `fw/v2`).** The enclosure's 5-key keypad (Left, Right, Up, Down, Enter) is wired
  through a resistor ladder on `J2` to `GPIO36`, but the firmware doesn't read it yet. It is being implemented
  on `fw/v2` and reaches this branch by merging `fw/v2`. Navigation: Left/Right/Up/Down move between items,
  Enter selects, then Up/Down set the value. It gives manual control of the cook (target, timer, start/stop)
  without Wi-Fi, which this spec relies on (see 1). Board review item CTRL-1 (measure the per-key resistances
  against the ADC's 2.45 V limit) applies.

## What already fits

| Today | HA fit |
|---|---|
| `smoker/<chipId>/status`, JSON, retained, every 5 s | HA reads fields with `value_template`. Keep it. |
| `smoker/<chipId>/presence`, `online`/`offline`, birth + last will, retained | Matches HA's default `payload_available`/`payload_not_available`. Keep it. |
| Chip id in every topic | Gives each board a stable `unique_id`. |
| `smokerTemperature: null` when there is no reading | HA shows the sensor as unknown. Extend to the probes (see 6). |
| Firmware runs the cook alone | HA can be optional. |

## 1. Provisioning (required for a sold board)

Today Wi-Fi credentials are compiled in (`secrets.h`) and so is `MQTT_SERVER "mqtt.petrocik.net"`.
A board in someone else's house has to be set up by its owner.

- **Settings stored in NVS** (`Preferences`): Wi-Fi SSID and password, broker host, port, username,
  password, device name, LCD display unit. Compile-time values become defaults only.
- **First boot (no Wi-Fi settings stored), and only then:** start a setup access point (`Smoker-<chipId>`)
  with a captive portal page for the settings above. WiFiManager provides this with custom fields for the
  MQTT settings. The LCD shows the directions: "Connect your phone to Wi-Fi network Smoker-<chipId>; the setup
  page opens; enter your Wi-Fi and broker details". After the BOOT-button reset the same applies.
- **Wi-Fi settings stored:** boot normally. If Wi-Fi is down (router outage, out of range) the board keeps
  retrying forever and never opens the setup access point. The cook runs as usual without Wi-Fi, can be
  operated from the keypad and LCD (see Dependencies), and the LCD shows the Wi-Fi state. (Decided 2026-12-17.)
- The portal runs non-blocking, so `loop()` (PID, sensors, abort checks, watchdog) keeps running.
- **Broker login:** `PubSubClient::connect()` with username and password. HA's Mosquitto add-on refuses
  anonymous clients by default.
- **Reset to setup mode:** hold the BOOT button (SW1, IO0) for 5 s while the board is running. The LED
  blinks fast to confirm, the cook ends, the stored Wi-Fi and broker settings are cleared, and the board
  restarts into the setup portal. It must be a hold after boot: holding BOOT at power-up starts the ESP32's
  serial bootloader instead. (Decided 2026-12-17.) A "Reset settings" item in the LCD menu (`fw/v2`, see Dependencies) will do the
  same; there is no key hold or key combination for it. Setup mistakes, such as a wrong broker password, are
  fixed by resetting and setting up again; the setup page doesn't test the settings. (Decided 2026-12-18.)
- **Device name:** default "Smoker", changeable on the setup page (decided 2026-12-17). It is the HA device
  name (`dev.name`, so entities become "Smoker Probe 1" and `climate.smoker`), shown on the LCD, and used for
  the hostname.
- **mDNS hostname** from the device name, e.g. `smoker.local` or `backyard-smoker.local`; if that is taken,
  `<name>-<chipId>.local`. Used to find the device web page and for OTA.
- **Units (#14, merged 2026-12-20):** the wire is always °C. The status sends temperatures and targets in °C
  with one decimal and has no `unit` field; commands are read as °C with at most one decimal. Discovery
  always declares °C, and HA converts to each user's unit system itself.
  - The display unit (`displayUnit` in the settings module, #24, default °F) only changes what the LCD shows.
    It never reaches MQTT, so changing it doesn't touch discovery or HA's statistics.
  - Everything stored in NVS (last target, settings) is °C, like all temperatures inside the firmware.

## 2. Topics

Base topic: `smoker/<chipId>`.

| Topic | Direction | Retained | Payload |
|---|---|---|---|
| `smoker/<chipId>/status` | device → | yes | JSON, as today |
| `smoker/<chipId>/presence` | device → | yes | `online` / `offline` |
| `smoker/<chipId>/set/<key>` | → device | **never** | plain value, e.g. `107.2` (°C) |
| `smoker/<chipId>/command` | → device | never | legacy `key=value`, kept until the server moves to `set/` |
| `smoker/<chipId>/event` | device → | **never** | event name, e.g. `probe1_at_target` (see "Device triggers") |
| `smoker/<chipId>/update` | device → | yes | firmware update state JSON (see 7) |
| `homeassistant/status` | HA → | yes | `online` / `offline`; on `online` the device republishes discovery |
| `homeassistant/device/smoker_<chipId>/config` | device → | yes | discovery (see 3) |

**QoS** (decided 2026-12-18): the device subscribes to `set/+`, `command` and `homeassistant/status` at QoS 1.
Everything it publishes is QoS 0, the only level PubSubClient can publish at. An event published while the
connection drops is lost: its device trigger doesn't fire, although the status shows the state on the next
publish. Accepted as rare on a home network.

`<key>` values: `targetTemp`, `mode`, `cookTime`, `probe1Target`…`probe4Target`, `probe1Label`…`probe4Label`,
`kp`, `ki`, `kd`, `update`. The firmware subscribes to `smoker/<chipId>/set/+`, takes the key from the
topic, and runs the same handlers as the legacy command. Only these keys are accepted: internal events
(`lcdUpdate`, `wifiConnected`, `wifiDisconnected`) are not reachable from MQTT.

The server's `publishCommand` changes to `set/<key>` in its own `server/` branch; once it has, the legacy
`command` topic is removed from the firmware.

## 3. Discovery

On every MQTT connect, and when `homeassistant/status` becomes `online`, the device publishes one retained
**device discovery** message (HA 2024.11+) to `homeassistant/device/smoker_<chipId>/config`. One message
describes the device and all its entities, so adding or removing an entity is one change. Abbreviated keys
(`stat_t`, `cmd_t`, `val_tpl`, ...) keep it small.

```json
{
  "dev": {
    "ids": ["smoker_<chipId>"],
    "name": "<device name, default Smoker>",
    "mf": "Masterbuilt",
    "mdl": "Smoker Controller",
    "sw": "<FW_VERSION>",
    "hw": "<BOARD_REV>",
    "cu": "http://<hostname>.local"
  },
  "o": { "name": "masterbuilt-smoker", "sw": "<FW_VERSION>", "url": "<project URL>" },
  "avty_t": "smoker/<chipId>/presence",
  "stat_t": "smoker/<chipId>/status",
  "cmps": {
    "smoker": {
      "p": "climate",
      "uniq_id": "smoker_<chipId>_smoker",
      "name": null,
      "modes": ["off", "heat"],
      "mode_stat_t": "smoker/<chipId>/status",
      "mode_stat_tpl": "{{ 'heat' if value_json.smokerTarget > 0 else 'off' }}",
      "mode_cmd_t": "smoker/<chipId>/set/mode",
      "curr_temp_t": "smoker/<chipId>/status",
      "curr_temp_tpl": "{{ value_json.smokerTemperature }}",
      "temp_stat_t": "smoker/<chipId>/status",
      "temp_stat_tpl": "{{ value_json.smokerTarget if value_json.smokerTarget > 0 else value_json.lastTarget }}",
      "temp_cmd_t": "smoker/<chipId>/set/targetTemp",
      "temp_cmd_tpl": "{{ value | round(1) }}",
      "act_t": "smoker/<chipId>/status",
      "act_tpl": "{{ 'off' if value_json.smokerTarget == 0 else ('heating' if value_json.dutyCycle > 0 else 'idle') }}",
      "temp_unit": "C",
      "min_temp": 23.9, "max_temp": 135, "temp_step": 0.1, "precision": 0.1
    },
    "probe1_temperature": {
      "p": "sensor",
      "uniq_id": "smoker_<chipId>_probe1_temperature",
      "name": "Probe 1",
      "dev_cla": "temperature", "stat_cla": "measurement", "unit_of_meas": "°C",
      "val_tpl": "{{ value_json.probe1Temperature }}"
    }
  }
}
```

Manufacturer is "Masterbuilt" for now (decided 2026-12-17), while the boards are for personal use. Before
boards are sold it must change to a project or brand name: the controller is not a Masterbuilt product, and
their name in the manufacturer field would present it as one.

### Entities

| Entity | Platform | Status field / command | Notes |
|---|---|---|---|
| Smoker | `climate` | `smokerTemperature`, `smokerTarget`, `dutyCycle`; `set/mode`, `set/targetTemp` | Shows as a thermostat. Action is heating/idle/off. |
| Probe 1–4 temperature | `sensor` (temperature) | `probeNTemperature` | `null` when unplugged (see 6); see "Probes" |
| Probe 1–4 target | `number` (temperature, box) | `probeNTarget`; `set/probeNTarget` | 0 = no target; range 23.9–107.2 °C (75–225 °F) |
| Probe 1–4 at target | `binary_sensor` | `probeNAlarm` | For automation conditions; the trigger is a device trigger |
| Probe 1–4 label | `text` | `probeNLabel`; `set/probeNLabel` | `entity_category: config`; see 6 |
| Cook timer | `number` (minutes, box) | `set/cookTime` | 0 ends the cook at once (current behaviour) |
| Time remaining | `sensor` (duration, s) | `cookTimer` | Or a `timestamp` "cook ends at" if NTP is added (see 6) |
| Cook elapsed | `sensor` (duration, s) | `cookTime` | |
| Heater duty | `sensor` (%) | `dutyCycle` × 100 | `entity_category: diagnostic` |
| Fault | `binary_sensor` (problem) | `abort` | Attribute or sensor for `abortReason` |
| Can't reach target | `binary_sensor` (problem) | `cannotReachTarget` | See "Can't reach target" |
| Fault reason | `sensor` (enum) | `abortReason` | `reference`, `cabinetSensor`, `overTemperature`, `adc` |
| Boot reason, resumed | `sensor`, `binary_sensor` | `bootReason`, `resumed` | diagnostic |
| Wi-Fi signal, IP, uptime | `sensor` | new status fields | diagnostic |
| PID Kp, Ki, Kd | `number` | `set/kp`… | config, `enabled_by_default: false` |
| Firmware | `update` | `smoker/<chipId>/update` | see 7 |

**One-decimal commands.** The firmware accepts at most one decimal (see 5); anything else turns the smoker
heat off. HA may send more digits after converting from the user's unit, so every climate temperature command
and every temperature `number` entity has a command template, `temp_cmd_tpl` / `cmd_tpl:
"{{ value | round(1) }}"`, so 225 °F reaches the device as `107.2`. Non-temperature numbers (`cookTime`) keep
`"{{ value | int }}"`. The firmware rule stays strict. (Decided 2026-12-17, one decimal since #14.)

Every temperature entity declares °C; ranges are `MIN_TEMP`/`MAX_TEMP` and `MIN_PROBE_TARGET`/`MAX_PROBE_TARGET`
from `config.h`, in °C.

### Probes

Each probe is three plain entities, not a `climate` entity (decided 2026-12-18): only the smoker heats, so only
the smoker is a thermostat. A probe thermostat would answer to voice commands, show up as a heater in Apple
Home and Google Home bridges and be caught by "all thermostats" automations, and it needed a mode command and a
stored last target per probe.

- **Temperature:** `sensor` (temperature), `null` when the probe is unplugged; HA shows it as unknown.
- **Target:** `number` (temperature, box), command `set/probeNTarget`, 0 = no target. Range 75–225 °F,
  `MIN_PROBE_TARGET 23.9` and `MAX_PROBE_TARGET 107.2` (°C, new constants in `config.h`), step 1; 0 is also
  accepted and clears the target. The low end covers cold-smoked cheese, the high end well-done meat with
  margin. (Decided 2026-12-17.) Targets outside it are ignored; today `setProbeNTarget` has no range check.
- **At target:** `binary_sensor`, from the "once per target" flag (see "Device triggers").
- No stored last target and no default: setting a target is always explicit.

### Device triggers

The device publishes events that HA lists under the device in the automation editor ("When Smoker: probe 1
reached target"), with no template or YAML. Each is a `device_automation` component in the discovery
message:

```json
"probe1_at_target": {
  "p": "device_automation",
  "atype": "trigger",
  "t": "smoker/<chipId>/event",
  "type": "probe_at_target",
  "stype": "probe_1",
  "pl": "probe1_at_target"
}
```

Events go on `smoker/<chipId>/event`, **not retained** (a retained event would fire again on every HA
restart), QoS 0 (see 2), payload the event name:

| Event (payload) | type / subtype | Fires when |
|---|---|---|
| `smoker_at_target` | `smoker_at_target` / `smoker` | Cabinet temperature ≥ target, first time per target (decided 2026-12-17; matches the server's rule) |
| `cannot_reach_target` | `cannot_reach_target` / `smoker` | Heater at full power for 30 min while below target (see "Can't reach target") |
| `probeN_at_target` | `probe_at_target` / `probe_N` | Probe N first reaches its target, once per target |
| `timer_done` | `timer_done` / `cook_timer` | The cook timer runs out and ends the cook |
| `cook_started` | `cook_started` / `smoker` | Target goes from 0 to a temperature |
| `cook_ended` | `cook_ended` / `smoker` | Target goes to 0, for any reason (user, timer, fault) |
| `fault` | `fault` / `smoker` | An abort starts; `abortReason` is in the status |
| `resumed` | `resumed` / `smoker` | The cook resumed after a power loss |

Firmware changes:

- "Once per target" needs one flag each for the smoker and each probe, cleared when that target changes or the
  cook ends. The flags are not saved with the resume data, so after a resume (watchdog, crash or OTA reset
  mid-cook) an at-target event already sent fires again, after the `resumed` event. Accepted (decided
  2026-12-18). A power loss ends the cook, so it causes no repeats. Today `alarmProbe` is recalculated every sample with no hysteresis, so a probe sitting at its
  target would toggle and fire again and again; the event uses the flag, not the raw comparison.
- The other events come from places that exist: `endCook()` (with the reason), the timer check, `requestAbort()`
  and the resume path.
- Events are sent only while MQTT is connected; one missed while offline is not queued (the status still shows
  the state).
- Offline and stall are not device events: the device can't report going offline, and stall detection stays in
  a blueprint (8). HA's own "device became unavailable" trigger covers offline.

### Can't reach target

At a high target in cold or windy weather the heater can run flat out and never reach the target, so the cook
quietly stays short. The firmware reports it instead of hiding it with a tolerance.

- **Condition:** the duty cycle is at 100 % (≥ 99 %) and the cabinet is below target, continuously for
  `CANNOT_REACH_TARGET_MS` (30 min, new constant in `config.h`). Any sample that breaks either condition
  restarts the 30 minutes.
- **Report:** status field `cannotReachTarget: true`, the `cannot_reach_target` device trigger (once per
  target), and a `binary_sensor` (problem) "Can't reach target".
- **Warning only, not an abort** (decided 2026-12-17, as is the 30 min): the cook continues at full power, which is the best the smoker can do; the owner decides
  (insulate or shelter the smoker, lower the target, or accept it). It clears when the cabinet reaches the
  target, the target changes or the cook ends.
- **State:** one timestamp (when the condition started) and the flag. Nothing is stored in NVS.

These replace most of the notification blueprints in 8: a user picks a device trigger and a notify action in
the UI. The blueprints remain for stall detection and as one-click examples.

### Size

The full message is a few KB. `MQTT_BUFFER_SIZE` is 1024. Publish it with PubSubClient's
`beginPublish()`/`write()`/`endPublish()` and ArduinoJson's `serializeJson` to a stream, so no large buffer
is needed.

## 4. Climate mode commands

HA sends `set/mode` and `set/targetTemp` separately.

- `mode=off`: `endCook()`, as `setTemp=0` does.
- `mode=heat` from off: start the cook at the last target the user set, or 107.2 °C (225 °F) if none has
  ever been set. The last target is one stored value, `lastTargetTemp` (NVS keys are at most 15 characters),
  kept in NVS through the settings module (#24) so it survives power
  loss; it is written only when a new non-zero target is set. (Decided 2026-12-17.)
- While off, the climate entity reports `lastTargetTemp` as its target, so the HA card reads "Off, set
  to 225" instead of a target of 0 below the allowed range. The status JSON gets a `lastTarget` field for
  this, and `temp_stat_tpl` uses it while `smokerTarget` is 0.
- `targetTemp=<n>` while off: sets the target and starts the cook (same as `setTemp` today).
- Anything else on `set/mode`: ignored.

## 5. Command validation

Temperatures use the one-decimal °C parser from #14 (`parseTenths`, `^[+-]?\d+(\.\d)?$`); `cookTime` uses
the whole-integer parser:

| Command | Doesn't parse | Out of range |
|---|---|---|
| `targetTemp` | heat off (`endCook()`) | ignored |
| `probeNTarget` | ignored | ignored |
| `cookTime` | ignored | negative → 0 |
| `kp`, `ki`, `kd` | ignored (floats, `strtod`) | ignored |

`setProbeNTarget` uses `atoi` today; it moves to the shared parser. Labels are truncated to the LCD label length.

## 6. Status changes

- **Probes:** send `probeNTemperature: null` when unplugged, as `smokerTemperature` does. Today the field is
  left out, which HA logs as a template error.
- **Labels:** add `probeNLabel`, and keep labels in NVS. Today they live only in the LCD widget, so HA (and the
  server after a reboot) can't read them back.
- **Diagnostics:** add `rssi`, `ip`, `uptime`.
- **Unit:** none. Since #14 the status is always °C, so the server and HA templates never guess.
- **Optional, NTP:** with wall-clock time the device can send `cookEndsAt` (ISO 8601), which HA shows as a live
  countdown. Without it, the duration sensors are enough.

## 7. Firmware updates

espota to a fixed IP only works on the developer's network. For owners:

- **HTTP OTA** (`HTTPUpdate` or `esp_https_ota`) from GitHub releases on this repo, which is public
  (decided 2026-12-17). Checked at boot and daily.
  - Releases are tagged `fw-vX.Y.Z` (see AGENTS.md). The repo also tags PCB releases, so the board can't use
    `releases/latest`: it lists releases and takes the newest `fw-v` tag.
  - One asset per supported board major, e.g. `firmware-board3.bin`, so a board only installs firmware built
    for it (`BOARD_REV_MAJOR`).
  - A GitHub Action builds and attaches the assets when an `fw-v` tag is pushed.
  - HTTPS to `api.github.com` and the asset download host needs their root certificates in the firmware.
  - The unauthenticated API allows 60 requests an hour per IP, far above a daily check.
- **HA `update` entity:** the device publishes `{"installed_version", "latest_version", "release_url",
  "in_progress", "update_percentage"}` to `smoker/<chipId>/update`; HA's Install button sends `install` to
  `set/update`.
- **Signed images, app-level** (decided 2026-12-18): the release build signs each image with a private key
  (a GitHub Actions secret, never in the repo); the firmware checks the signature against a public key compiled
  into it before marking the new image bootable, and rejects an unsigned or wrongly signed image. Not ESP32
  Secure Boot: a board can still be reflashed over serial. Changing the key means a release signed with the
  old key that carries the new public key.
- **Never during a cook:** the device refuses to install while `targetTemperature > 0`.
- Rollback: keep the two-slot OTA partition table and mark the new image valid only after it connects.
- espota stays for development.

## 8. Blueprints

A `homeassistant/blueprints/` folder in this repo, imported with one click from GitHub:

- Notifications: smoker at target, probe at target, cook timer done, fault, offline for 5 minutes (the
  server's current FCM set).
- Stall detection: probe temperature rising less than X over Y minutes while above 65 °C.
- Brisket recipe (later): the server's `BRISKET_TENDERNESS_SPEC.md` steps as a script.

## 9. Security

- Broker username and password (1). Stored in NVS, never in the repo.
- TLS optional: costs about 40 KB of RAM; off by default, for brokers on the local network.
- The setup access point exists only until setup is done (first boot or after a BOOT reset), and turns off
  once Wi-Fi works.
- **Device web server:** the board's web server (port 80, WebSocket `/ws`) accepts commands from anyone on the
  local network, with no login. It stays as is (decided 2026-12-17) and is documented: owners should keep the
  board on a trusted network. Revisit before boards are sold.

## 10. Server and simulator

- **Server:** `publishCommand` moves to `set/<key>` (own `server/` branch). It ignores `homeassistant/#`.
  Probe labels can come from the status instead of local state.
- **Simulator:** publishes the same discovery message and listens on `set/+`, so all of this can be tested in
  HA without hardware.

## Testing

- HA and Mosquitto in Docker, with the simulator and then a real board.
- Router off for 30 min during a cook: the cook holds temperature, no setup access point appears, the board
  rejoins on its own.
- A wrongly signed or unsigned image is rejected and the board keeps running its current firmware.
- Check: device appears with all entities; thermostat controls the cook; changing the target on the HA
  thermostat card and on each `number` keeps the cook running at the new value (one-decimal templates, also with HA set to °F); mode off ends the cook; HA restart
  republishes discovery; broker loss shows the device unavailable and the cook continues; each device trigger
  fires once (a probe held at its target fires once, not every sample); an HA restart fires no events; invalid values on
  each `set/` topic behave as in 5; update refused during a cook.

## Phases

1. Topics (2), validation (5), status changes (6). Small, testable with the current server.
2. Discovery (3), climate mode (4), probe entities and device triggers. Testable against a local HA.
3. Provisioning (1).
4. Updates (7): HTTP OTA, signed images, the HA `update` entity.

Phases 1–2 are developer milestones, used on the developer's own smoker and HA.

**First release for others = phases 1–4.** A board in someone else's home needs setup without a rebuild and a
way to receive fixes. (Decided 2026-12-18.)

After that release: blueprints (8), PID numbers, the extra diagnostic sensors, NTP and `cookEndsAt`, TLS.

## Alternatives considered

- **ESPHome firmware:** HA's most native path (native API, no broker), but it means rewriting the PID,
  abort handling, resume and LCD UI in ESPHome, and drops the existing server. Not worth it while the custom
  firmware works.
- **Matter:** no smoker or oven-controller device type that fits; much larger stack.
- **Custom HA integration:** needs HACS and Python upkeep; MQTT discovery gives the same result built in.

## Open questions

- Manufacturer and brand name to use before boards are sold.
- Before sale: protect or remove commands on the device web server (see 9).
