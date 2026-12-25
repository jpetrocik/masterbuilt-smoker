const mqtt = require('mqtt');
const fs = require('fs');
const os = require('os');
const path = require('path');

// Load configuration
const configPath = path.join(__dirname, 'config.json');
const config = JSON.parse(fs.readFileSync(configPath, 'utf8'));

// Command-line overrides
const args = process.argv.slice(2);
let smokerIdArgValue = null;
let activeProbesArgValue = null;

for (let i = 0; i < args.length; i++) {
  if (args[i] === '--smokerId' && args[i + 1]) {
    smokerIdArgValue = args[i + 1];
    i++; // Skip the next argument as it's the value
  } else if (args[i].startsWith('--smokerId=')) {
    smokerIdArgValue = args[i].split('=')[1];
  } else if (args[i] === '--probes' && args[i + 1]) {
    activeProbesArgValue = args[i + 1];
    i++; // Skip the next argument as it's the value
  } else if (args[i].startsWith('--probes=')) {
    activeProbesArgValue = args[i].split('=')[1];
  }
}

const PROBE_COUNT = 4;

const smokerId = smokerIdArgValue ? smokerIdArgValue : config.smokerId || 'smoker123';
const mqttBroker = config.mqttBroker || 'mqtt://localhost:1883';
const publishInterval = config.publishInterval || 5000;
// Probes 1..activeProbes are plugged in; the others are unplugged (temperature null)
let activeProbes = config.activeProbes ?? PROBE_COUNT;
if (activeProbesArgValue !== null) {
  const parsedProbes = parseInt(activeProbesArgValue, 10);
  if (!isNaN(parsedProbes) && parsedProbes >= 0 && parsedProbes <= PROBE_COUNT) {
    activeProbes = parsedProbes;
  } else {
    console.warn(`Invalid value for --probes. Using default or config value (${activeProbes}).`);
  }
}
// The cabinet can't heat past this (°C); set it below the target to
// simulate a smoker that cannot reach its target. null: no limit.
const maxCabinetTemp = config.maxCabinetTemp ?? null;

// Firmware limits (firmware/src/config.h), in °C
const MIN_TEMP = 23.9; // 75 F, lowest accepted cabinet target
const MAX_TEMP = 135.0; // 275 F, highest accepted cabinet target
const MIN_PROBE_TARGET = 23.9; // 75 F
const MAX_PROBE_TARGET = 107.2; // 225 F
const HOLD_MIN_TEMP = 60.0; // 140 F, lowest Auto-Hold temperature
const HOLD_COAST_FLOOR_TEMP = 38.0; // 100 F, cabinet target while Auto-Hold coasts
const HOLD_COAST_EXIT_MARGIN = 8.3; // 15 F, coasting ends at the hold temperature + this
const SENSOR_READ_INTERVAL_MS = 500;
const SENSOR_ERROR_LIMIT = 3; // bad samples in a row before an input is open or failed
const PROBE_LABEL_LENGTH = 12; // bytes

// Boot reasons and abort reasons the firmware sends (firmware/src/resume.cpp, status.h)
const BOOT_REASONS = ['powerOn', 'software', 'crash', 'watchdog', 'brownout', 'other'];
const RESUMING_BOOT_REASONS = ['software', 'crash', 'watchdog']; // resume_resetAllowsResume()
const SIMULATED_ABORT_REASONS = ['overTemperature', 'reference', 'adc', 'heatingFailed'];

// Why this boot happened; a cook is resumed only after a software, crash or watchdog reset
let bootReason = config.bootReason ?? 'powerOn';
if (!BOOT_REASONS.includes(bootReason)) {
  console.warn(`Invalid bootReason "${bootReason}", using powerOn.`);
  bootReason = 'powerOn';
}
// The cook that was running before the reset: { targetTemp, cookMinutes, timerMinutes }. null: none.
const resumeCook = parseResumeCook(config.resumeCook ?? null);
// Abort abortAfterSeconds after start with this reason; "adc" aborts at start (a failed ADC start). null: never.
let abortReason = config.abortReason ?? null;
if (abortReason !== null && !SIMULATED_ABORT_REASONS.includes(abortReason)) {
  const hint = abortReason === 'cabinetSensor' ? ' (for "cabinetSensor", set cabinetSensorFaultAfterSeconds)' : '';
  console.warn(`Invalid abortReason "${abortReason}", no abort simulated${hint}.`);
  abortReason = null;
}
let abortAfterSeconds = config.abortAfterSeconds ?? 60;
if (!isNonNegativeNumber(abortAfterSeconds)) {
  console.warn(`Invalid abortAfterSeconds "${abortAfterSeconds}", using 60.`);
  abortAfterSeconds = 60;
}
const abortAtMs = abortReason === 'adc' ? 0 : abortAfterSeconds * 1000;
// The cabinet sensor fails (open or shorted) this many seconds after start and stays failed. null: never.
let cabinetSensorFaultAfterSeconds = config.cabinetSensorFaultAfterSeconds ?? null;
if (cabinetSensorFaultAfterSeconds !== null && !isNonNegativeNumber(cabinetSensorFaultAfterSeconds)) {
  console.warn(`Invalid cabinetSensorFaultAfterSeconds "${cabinetSensorFaultAfterSeconds}", no cabinet sensor fault simulated.`);
  cabinetSensorFaultAfterSeconds = null;
}
// The fault starts at cabinetSensorFaultStartMs; the reading is gone, and the smoker aborts, at cabinetSensorFaultAtMs
const cabinetSensorFaultStartMs = cabinetSensorFaultAfterSeconds === null ? null : cabinetSensorFaultAfterSeconds * 1000;
const cabinetSensorFaultAtMs = cabinetSensorFaultStartMs === null ? null :
  cabinetSensorFaultStartMs + SENSOR_ERROR_LIMIT * SENSOR_READ_INTERVAL_MS;
// Heat-up watch (firmware/src/heatwatch.cpp, config.h): far below the target the
// cabinet must rise WATCH_DOG_TEMP_INCREASE each period, or the smoker aborts
const WATCH_DOG_TEMP_INCREASE = 3.0; // °C
const WATCH_DOG_TEMP_MARGIN = 20.0; // °C below the target where watching stops
// The period; the firmware's is 600 s, a shorter one makes heatingFailed quicker to test
let heatWatchPeriodSeconds = config.heatWatchPeriodSeconds ?? 600;
if (!isNonNegativeNumber(heatWatchPeriodSeconds) || heatWatchPeriodSeconds === 0) {
  console.warn(`Invalid heatWatchPeriodSeconds "${heatWatchPeriodSeconds}", using 600.`);
  heatWatchPeriodSeconds = 600;
}
// Speeds up the probes and the cooling (the cabinet heats at its own fixed rate);
// 1 is about real time, 60 makes an hour of it take a minute
let thermalSpeedup = config.thermalSpeedup ?? 1;
if (!isNonNegativeNumber(thermalSpeedup) || thermalSpeedup === 0) {
  console.warn(`Invalid thermalSpeedup "${thermalSpeedup}", using 1.`);
  thermalSpeedup = 1;
}
const startTime = Date.now();

// MQTT Topics
const presenceTopic = `smoker/${smokerId}/presence`;
const statusTopic = `smoker/${smokerId}/status`;
const commandTopic = `smoker/${smokerId}/command`; // legacy: setKey=value
const setTopicPrefix = `smoker/${smokerId}/set/`;
const setTopic = `${setTopicPrefix}+`;

const AMBIENT = MIN_TEMP;
const TEMPERATURE_STEP = 0.5; // °C per increment, about 1 °F
const DUTY_PER_DEGREE_C = 0.09; // duty cycle per °C below target, 0.05 per °F
// Cooling time constants at a thermalSpeedup of 1 (firmware/NOTES.md, Auto-Hold coast-down):
// the cabinet cools 121 -> 66 °C (250 -> 150 °F) in about 23 minutes, a 12-14 lb brisket in it
// toward the cabinet about 14 times slower
const CABINET_COOLING_MINUTES = 27;
const PROBE_COOLING_MINUTES = 372;

// A finite number, not negative
function isNonNegativeNumber(candidate) {
  return typeof candidate === 'number' && Number.isFinite(candidate) && candidate >= 0;
}

// The resumeCook config with its minutes normalized (not a number or negative: 0),
// or null when it is not set or its targetTemp is not a 1-decimal °C cabinet target in range
function parseResumeCook(configured) {
  if (configured === null) {
    return null;
  }
  const targetTemp = typeof configured === 'object' && typeof configured.targetTemp === 'number'
    ? parseTemperature(String(configured.targetTemp))
    : null;
  if (targetTemp === null || targetTemp < MIN_TEMP || targetTemp > MAX_TEMP) {
    console.warn('Invalid resumeCook: needs a targetTemp in the cabinet range, cook not resumed.');
    return null;
  }
  return {
    targetTemp,
    cookMinutes: isNonNegativeNumber(configured.cookMinutes) ? configured.cookMinutes : 0,
    timerMinutes: isNonNegativeNumber(configured.timerMinutes) ? configured.timerMinutes : 0
  };
}

// Simulator state. Temperatures are in °C.
const state = {
  temperature: AMBIENT,
  targetTemperature: 0, // 0 = off
  cookStarted: false,
  cookStartTime: 0,
  timerSet: false,
  timerStart: 0,
  timerDurationMs: 0,
  dutyCycle: 0,
  hold: { probe: 0, temp: 0, active: false, coasting: false }, // Auto-Hold; probe 0 / temp 0: off
  smokerNextIncrementTime: 0,
  tuning: { kp: null, ki: null, kd: null },
  abort: { active: false, reason: '' }, // clears only by restarting the simulator (power-cycling)
  resumed: false,
  heatWatch: { watching: false, checkpoint: 0, deadline: 0 }, // only a cabinet reading and endCook() change it
  probes: []
};

for (let i = 0; i < PROBE_COUNT; i++) {
  state.probes.push({
    current: i < activeProbes ? AMBIENT : null, // null: unplugged
    target: 0,
    alarm: false,
    label: `Probe ${i + 1}`,
    nextIncrementTime: 0
  });
}

// Ends the cook and stays aborted, like the firmware's abort handling in loop().
// A failed +3V3 reference or ADC leaves the cabinet and the probes unread.
function abort(reason) {
  endCook();
  if (reason === 'reference' || reason === 'adc') {
    state.temperature = null;
    for (const probe of state.probes) {
      probe.current = null;
    }
  }
  state.abort = { active: true, reason };
  console.log(`Aborted: ${reason}`);
}

// At start, like the firmware's setup(): a failed ADC start aborts, otherwise
// the cook before the reset is resumed when the boot reason allows it
function boot() {
  console.log(`Boot reason: ${bootReason}`);
  if (abortReason === 'adc') {
    abort('adc');
    return;
  }
  if (resumeCook === null) {
    return;
  }
  if (!RESUMING_BOOT_REASONS.includes(bootReason)) {
    console.log(`Cook not resumed: boot reason ${bootReason}`);
    return;
  }
  const now = Date.now();
  state.targetTemperature = resumeCook.targetTemp;
  // A reset takes seconds: the cabinet is still hot
  state.temperature = maxCabinetTemp === null ? resumeCook.targetTemp : Math.min(resumeCook.targetTemp, maxCabinetTemp);
  state.cookStarted = true;
  state.cookStartTime = now - resumeCook.cookMinutes * 60 * 1000;
  if (resumeCook.timerMinutes > 0) {
    state.timerSet = true;
    state.timerStart = now;
    state.timerDurationMs = resumeCook.timerMinutes * 60 * 1000;
  }
  state.resumed = true;
  console.log(`Cook resumed after reset: target ${resumeCook.targetTemp}°C`);
}

console.log('Smoker Simulator Starting...');
console.log(`Smoker ID: ${smokerId}`);
console.log(`MQTT Broker: ${mqttBroker}`);
console.log(`Publish Interval: ${publishInterval}ms`);
console.log(`Active Probes: ${activeProbes}`);
console.log(`Max Cabinet Temp: ${maxCabinetTemp === null ? 'none' : `${maxCabinetTemp}°C`}`);
console.log(`Abort: ${abortReason === null ? 'none' : abortReason === 'adc' ? 'adc (at start)' : `${abortReason} after ${abortAtMs / 1000} s`}`);
console.log(`Heat-up Watch Period: ${heatWatchPeriodSeconds} s`);
console.log(`Thermal Speedup: ${thermalSpeedup}x`);
console.log(`Cabinet Sensor Fault: ${cabinetSensorFaultAfterSeconds === null ? 'none' : `after ${cabinetSensorFaultAfterSeconds} s`}`);
console.log(`Presence Topic: ${presenceTopic}`);
console.log(`Status Topic: ${statusTopic}`);
console.log(`Command Topics: ${setTopic}, ${commandTopic} (legacy)`);
console.log('Press Ctrl+C to stop');

boot();

// Connect to MQTT broker
const client = mqtt.connect(mqttBroker, {
  clientId: `smoker_sim_${smokerId}`,
  will: {
    topic: presenceTopic,
    payload: 'offline',
    qos: 1,
    retain: true
  },
  reconnectPeriod: 5000
});

let publishTimer = null;

client.on('connect', () => {
  console.log('Connected to MQTT broker');

  // Publish birth message
  client.publish(presenceTopic, 'online', { qos: 1, retain: true }, (err) => {
    if (err) {
      console.error('Failed to publish birth message:', err);
    } else {
      console.log(`Published birth message to ${presenceTopic}: online`);
    }
  });

  client.subscribe([setTopic, commandTopic], { qos: 1 }, (err) => {
    if (err) {
      console.error('Failed to subscribe to command topics:', err);
    } else {
      console.log(`Subscribed to ${setTopic} and ${commandTopic}`);
    }
  });

  // Start telemetry publishing (once, not again on every reconnect)
  if (!publishTimer) {
    publishTimer = setInterval(publishTelemetry, publishInterval);
  }
});

client.on('message', (topic, message) => {
  const payload = message.toString();
  if (topic.startsWith(setTopicPrefix)) {
    handleCommand(topic.slice(setTopicPrefix.length), payload);
  } else if (topic === commandTopic) {
    handleLegacyCommand(payload);
  }
});

client.on('error', (err) => {
  console.error('MQTT error:', err);
});

client.on('disconnect', () => {
  console.log('Disconnected from MQTT broker');
});

// A whole integer and nothing else, or null
function parseWholeNumber(text) {
  return /^[+-]?\d+$/.test(text) ? parseInt(text, 10) : null;
}

// A number with at most 1 decimal digit and nothing else, or null, like the firmware's parser.
// "-0" becomes 0.
function parseTemperature(text) {
  return /^[+-]?\d+(\.\d)?$/.test(text) ? Number(text) || 0 : null;
}

// A finite decimal number and nothing else, or null
function parseDecimal(text) {
  const number = Number(text);
  return text.trim() !== '' && Number.isFinite(number) ? number : null;
}

function endCook() {
  state.targetTemperature = 0;
  state.dutyCycle = 0;
  state.cookStarted = false;
  state.timerSet = false;
  state.heatWatch.watching = false;
  clearHold();
}

function clearHold() {
  state.hold = { probe: 0, temp: 0, active: false, coasting: false };
}

// Turns Auto-Hold off by command (holdProbe or holdTemp 0): a coasting hold leaves the
// cabinet at the hold temperature, never at HOLD_COAST_FLOOR_TEMP with nothing watching the probe
function turnOffHold() {
  if (state.hold.coasting) {
    state.targetTemperature = state.hold.temp;
  }
  clearHold();
  console.log('Auto-Hold off');
}

// Probe and temperature set: armed or active
function isHoldOn() {
  return state.hold.probe >= 1 && state.hold.probe <= PROBE_COUNT &&
    state.hold.temp >= HOLD_MIN_TEMP && state.hold.temp <= MAX_TEMP;
}

// Probe and temperature set, not triggered yet
function isHoldArmed() {
  return isHoldOn() && !state.hold.active;
}

// As the firmware's hold.cpp: above hold temp + HOLD_COAST_EXIT_MARGIN; unplugged (null) is not
function isProbeAboveCoastExit(probeTemp) {
  return probeTemp !== null && probeTemp > state.hold.temp + HOLD_COAST_EXIT_MARGIN;
}

// The cabinet target of an active hold
function holdTarget() {
  return state.hold.coasting ? HOLD_COAST_FLOOR_TEMP : state.hold.temp;
}

// Auto-Hold, as the firmware's checkHold(): the hold probe's alarm triggers it, coasting
// while the probe is above the coast exit, otherwise holding; then each reading can end the
// coast (an unplugged probe too, to fail safe). The cook time and timer keep running.
function checkHold() {
  if (state.abort.active || state.targetTemperature <= 0 || state.hold.probe < 1 || state.hold.probe > PROBE_COUNT) {
    return;
  }
  const probe = state.probes[state.hold.probe - 1];
  if (isHoldArmed() && probe.alarm) {
    state.hold.active = true;
    state.hold.coasting = isProbeAboveCoastExit(probe.current);
    console.log(`Auto-Hold: probe ${state.hold.probe} at target, ${state.hold.coasting ? 'coasting' : 'holding'} at ${holdTarget()}°C`);
  } else if (state.hold.coasting) {
    state.hold.coasting = isProbeAboveCoastExit(probe.current);
    if (!state.hold.coasting) {
      console.log(`Auto-Hold: probe ${state.hold.probe} down, holding at ${state.hold.temp}°C`);
    }
  }
  if (state.hold.active) {
    state.targetTemperature = holdTarget();
  }
}

// As the firmware's checkProbeTargets(): the cook ends once every probe with a target
// is at it (its alarm). Not with Auto-Hold on: the hold probe triggers the hold instead.
function checkProbeTargets() {
  if (state.abort.active || state.targetTemperature <= 0 || isHoldOn()) {
    return;
  }
  const withTarget = state.probes.filter((probe) => probe.target > 0);
  if (withTarget.length > 0 && withTarget.every((probe) => probe.alarm)) {
    console.log('Probes at target, ending the cook');
    endCook();
  }
}

// One cabinet reading of a running cook (°C), like the firmware's heatwatch_update():
// starts watching more than WATCH_DOG_TEMP_INCREASE below target - WATCH_DOG_TEMP_MARGIN,
// moves the checkpoint up as soon as it is reached, stops once the next one would be
// past target - WATCH_DOG_TEMP_MARGIN. True when the deadline passed without reaching it.
function heatWatchUpdate(watch, current, target, now) {
  const stopBelow = target - WATCH_DOG_TEMP_MARGIN;
  if (watch.watching) {
    // In the margin, or a lowered target put the checkpoint there
    if (current >= stopBelow || watch.checkpoint >= stopBelow) {
      watch.watching = false;
      return false;
    }
    if (current < watch.checkpoint) {
      return now >= watch.deadline;
    }
    // Checkpoint reached: the next step starts from here, as a start does
  }
  watch.watching = current + WATCH_DOG_TEMP_INCREASE < stopBelow;
  if (watch.watching) {
    watch.checkpoint = current + WATCH_DOG_TEMP_INCREASE;
    watch.deadline = now + heatWatchPeriodSeconds * 1000;
  }
  return false;
}

// targetTemp (°C): 0 or anything that isn't a 1-decimal number ends the cook; out of range is ignored
function setTargetTemperature(value) {
  const requestedTemp = parseTemperature(value);
  if (requestedTemp === null || requestedTemp === 0) {
    endCook();
    console.log('Smoker turned OFF');
    return;
  }
  if (state.abort.active) {
    console.log('Aborted: restart the simulator to clear');
    return;
  }
  if (requestedTemp < MIN_TEMP || requestedTemp > MAX_TEMP) {
    console.log(`Target ${requestedTemp}°C out of range, ignored`);
    return;
  }

  const now = Date.now();
  // Starting from off starts the cook time; the cabinet starts heating a minute later
  if (state.targetTemperature === 0) {
    state.cookStarted = true;
    state.cookStartTime = now;
    state.smokerNextIncrementTime = now + 60 * 1000;
    console.log('Smoker turned ON');
  }
  // A target set by hand takes back control from an active hold; an armed hold is kept
  if (state.hold.active) {
    clearHold();
    console.log('Auto-Hold off: target set by hand');
  }
  state.targetTemperature = requestedTemp;
  console.log(`Set smoker target temperature: ${requestedTemp}°C`);
}

// holdProbe: 0 turns Auto-Hold off, 1..PROBE_COUNT is stored, anything else is ignored.
// Never starts a cook; a new probe while active is stored and doesn't trigger again.
// Ignored while aborted (the abort's endCook() already turned Auto-Hold off).
function setHoldProbe(value) {
  if (state.abort.active) {
    console.log('Aborted: restart the simulator to clear');
    return;
  }
  const probe = parseWholeNumber(value);
  if (probe === 0) {
    turnOffHold();
  } else if (probe !== null && probe >= 1 && probe <= PROBE_COUNT) {
    state.hold.probe = probe;
    console.log(`Set Auto-Hold probe: ${probe}`);
  }
}

// holdTemp (°C): 0 turns Auto-Hold off, HOLD_MIN_TEMP..MAX_TEMP is stored, anything else
// is ignored. Never starts a cook; while active it can end the coast and moves the cabinet target.
// Ignored while aborted.
function setHoldTemp(value) {
  if (state.abort.active) {
    console.log('Aborted: restart the simulator to clear');
    return;
  }
  const requestedTemp = parseTemperature(value);
  if (requestedTemp === 0) {
    turnOffHold();
  } else if (requestedTemp !== null && requestedTemp >= HOLD_MIN_TEMP && requestedTemp <= MAX_TEMP) {
    state.hold.temp = requestedTemp;
    if (state.hold.active && state.hold.probe >= 1 && state.hold.probe <= PROBE_COUNT && state.targetTemperature > 0) {
      state.hold.coasting = state.hold.coasting && isProbeAboveCoastExit(state.probes[state.hold.probe - 1].current);
      state.targetTemperature = holdTarget();
    }
    console.log(`Set Auto-Hold temperature: ${requestedTemp}°C`);
  }
}

// cookTime: whole minutes from now; 0 ends the cook; negative counts as 0
function setCookTime(value) {
  const minutes = parseWholeNumber(value);
  if (minutes === null) {
    return;
  }
  state.timerSet = true;
  state.timerStart = Date.now();
  state.timerDurationMs = Math.max(0, minutes) * 60 * 1000;
  console.log(`Set cook timer: ${Math.max(0, minutes)} minutes`);
}

// probeNTarget (°C): MIN_PROBE_TARGET..MAX_PROBE_TARGET; 0 clears it; anything else is ignored
function setProbeTarget(probe, value) {
  const requestedTemp = parseTemperature(value);
  if (requestedTemp === null) {
    return;
  }
  if (requestedTemp === 0 || (requestedTemp >= MIN_PROBE_TARGET && requestedTemp <= MAX_PROBE_TARGET)) {
    state.probes[probe].target = requestedTemp;
    console.log(`Set probe ${probe + 1} target: ${requestedTemp}°C`);
  }
}

// probeNLabel: truncated to PROBE_LABEL_LENGTH bytes, on a UTF-8 character boundary
function setProbeLabel(probe, value) {
  const bytes = Buffer.from(value, 'utf8');
  let length = Math.min(bytes.length, PROBE_LABEL_LENGTH);
  while (length < bytes.length && length > 0 && (bytes[length] & 0xc0) === 0x80) {
    length--; // bytes[length] continues a UTF-8 character: cut before that character
  }
  state.probes[probe].label = bytes.subarray(0, length).toString('utf8');
  console.log(`Set probe ${probe + 1} label: ${state.probes[probe].label}`);
}

// kp, ki, kd: decimal, not negative. Stored only; the simulation has no PID.
function setTuning(gain, value) {
  const requestedGain = parseDecimal(value);
  if (requestedGain === null || requestedGain < 0) {
    return;
  }
  state.tuning[gain] = requestedGain;
  console.log(`Set ${gain}: ${requestedGain}`);
}

// Runs a command from set/<key> or the legacy command topic. Only these keys are accepted.
function handleCommand(key, value) {
  console.log(`Received: ${key}=${value}`);

  const probeMatch = key.match(/^probe([1-4])(Target|Label)$/);
  if (key === 'targetTemp') {
    setTargetTemperature(value);
  } else if (key === 'cookTime') {
    setCookTime(value);
  } else if (probeMatch && probeMatch[2] === 'Target') {
    setProbeTarget(parseInt(probeMatch[1], 10) - 1, value);
  } else if (probeMatch && probeMatch[2] === 'Label') {
    setProbeLabel(parseInt(probeMatch[1], 10) - 1, value);
  } else if (key === 'holdProbe') {
    setHoldProbe(value);
  } else if (key === 'holdTemp') {
    setHoldTemp(value);
  } else if (key === 'kp' || key === 'ki' || key === 'kd') {
    setTuning(key, value);
  } else {
    console.log('Unknown command');
  }
}

// Legacy setKey=value: setTemp becomes targetTemp, otherwise the key is the name
// after "set" with its first letter lowercased (setProbe1Target -> probe1Target)
function handleLegacyCommand(command) {
  const equals = command.indexOf('=');
  if (equals <= 3 || !command.startsWith('set')) {
    console.log(`Command dropped: not setKey=value (${command})`);
    return;
  }
  const name = command.slice(0, equals);
  const value = command.slice(equals + 1);
  const key = name === 'setTemp' ? 'targetTemp' : name[3].toLowerCase() + name.slice(4);
  handleCommand(key, value);
}

// A failed cabinet sensor, after SENSOR_ERROR_LIMIT bad samples in a row: the cabinet
// has no reading and, unless already aborted, the smoker aborts
function failCabinetSensor() {
  state.temperature = null;
  console.log('Cabinet sensor fault');
  if (!state.abort.active) {
    abort('cabinetSensor');
  }
}

// Advance the simulation by one publish interval
function simulate() {
  const now = Date.now();

  const elapsedMs = now - startTime;

  // The configured abort and the cabinet sensor fault, when due. Both due in this
  // tick: the earlier one first (the configured abort on a tie), so it gives the reason.
  const abortDue = abortReason !== null && !state.abort.active && elapsedMs >= abortAtMs;
  const cabinetFaultDue = cabinetSensorFaultAtMs !== null && state.temperature !== null && elapsedMs >= cabinetSensorFaultAtMs;
  const cabinetFaultFirst = cabinetFaultDue && !(abortDue && abortAtMs <= cabinetSensorFaultAtMs);
  if (cabinetFaultFirst) {
    failCabinetSensor();
  }
  if (abortDue && !state.abort.active) {
    abort(abortReason);
  }
  if (cabinetFaultDue && !cabinetFaultFirst) {
    failCabinetSensor();
  }

  if (state.timerSet && now - state.timerStart >= state.timerDurationMs) {
    console.log('Cook time exceeded, turning off heating.');
    endCook();
  }

  // From the fault start the last cabinet reading holds until it is gone
  const cabinetReadingHeld = cabinetSensorFaultStartMs !== null && elapsedMs >= cabinetSensorFaultStartMs;

  // Heat only during a cook, with a cabinet reading, and never while aborted (like the firmware's loop())
  if (!state.abort.active && state.temperature !== null && state.targetTemperature > 0) {
    // Cabinet heats one step per interval, up to the target (and maxCabinetTemp)
    const ceiling = maxCabinetTemp === null ? state.targetTemperature : Math.min(state.targetTemperature, maxCabinetTemp);
    if (!cabinetReadingHeld && state.temperature < ceiling && now >= state.smokerNextIncrementTime) {
      state.temperature = Math.min(ceiling, state.temperature + TEMPERATURE_STEP);
    }

    // Duty cycle rises with the distance below target; held at the ceiling below
    // target, the heater runs flat out
    const atCeilingBelowTarget = state.temperature >= ceiling && ceiling < state.targetTemperature;
    const tempDiff = state.targetTemperature - state.temperature;
    state.dutyCycle = atCeilingBelowTarget ? 1 : Math.max(0, Math.min(1, 0.5 + tempDiff * DUTY_PER_DEGREE_C));

    // Probes rise slowly to one step past their target, so the probe alarm trips,
    // never past the cabinet
    for (const probe of state.probes) {
      if (probe.current !== null && probe.current < state.temperature && probe.current <= probe.target &&
          now >= probe.nextIncrementTime) {
        probe.current = Math.min(probe.target + TEMPERATURE_STEP, state.temperature, probe.current + TEMPERATURE_STEP);
        // 3-5 minutes at a thermalSpeedup of 1
        probe.nextIncrementTime = now + (Math.floor(Math.random() * 3) + 3) * 60 * 1000 / thermalSpeedup;
      }
    }
  } else {
    state.dutyCycle = 0;
  }

  // Cooling, with or without a cook: above its target (0 when off) the cabinet cools toward
  // the room, down to the target, and a probe above the cabinet cools toward it
  if (state.temperature !== null) {
    const minutes = publishInterval / 60000 * thermalSpeedup;
    if (!cabinetReadingHeld && state.temperature > state.targetTemperature) {
      const cooled = state.temperature - (state.temperature - AMBIENT) * (1 - Math.exp(-minutes / CABINET_COOLING_MINUTES));
      state.temperature = Math.max(cooled, state.targetTemperature);
    }
    for (const probe of state.probes) {
      if (probe.current !== null && probe.current > state.temperature) {
        probe.current -= (probe.current - state.temperature) * (1 - Math.exp(-minutes / PROBE_COOLING_MINUTES));
      }
    }
  }

  // Heat-up watch, on each cabinet reading while a cook runs
  if (state.targetTemperature > 0 && !state.abort.active && state.temperature !== null &&
      heatWatchUpdate(state.heatWatch, state.temperature, state.targetTemperature, now)) {
    console.log('Cabinet not heating');
    abort('heatingFailed');
  }

  for (const probe of state.probes) {
    probe.alarm = probe.current !== null && probe.target > 0 && probe.current > probe.target;
  }

  checkHold();
  checkProbeTargets();
}

function localIpAddress() {
  for (const addresses of Object.values(os.networkInterfaces())) {
    for (const address of addresses || []) {
      if (address.family === 'IPv4' && !address.internal) {
        return address.address;
      }
    }
  }
  return '127.0.0.1';
}

// °C rounded to 1 decimal, as the firmware sends it
function roundTemperature(celsius) {
  return Math.round(celsius * 10) / 10;
}

// JSON payload matching the firmware's status_stateJson()
function buildPayload() {
  const now = Date.now();
  const payload = {
    smokerTemperature: state.temperature === null ? null : roundTemperature(state.temperature),
    smokerTarget: state.targetTemperature,
    cookTimer: state.timerSet ? Math.max(0, Math.round((state.timerDurationMs - (now - state.timerStart)) / 1000)) : 0,
    cookTime: state.cookStarted ? Math.round((now - state.cookStartTime) / 1000) : 0,
    dutyCycle: Math.round(state.dutyCycle * 100) / 100
  };

  state.probes.forEach((probe, i) => {
    const probeNum = i + 1;
    payload[`probe${probeNum}Temperature`] = probe.current === null ? null : roundTemperature(probe.current);
    payload[`probe${probeNum}Target`] = probe.target;
    payload[`probe${probeNum}Alarm`] = probe.alarm;
    payload[`probe${probeNum}Label`] = probe.label;
  });

  // Auto-Hold: 0 when off
  payload.holdProbe = state.hold.probe;
  payload.holdTemp = state.hold.temp;
  payload.holdActive = state.hold.active;
  payload.holdCoasting = state.hold.coasting;

  // abortReason only while aborted
  payload.abort = state.abort.active;
  if (state.abort.active) {
    payload.abortReason = state.abort.reason;
  }
  payload.bootReason = bootReason;
  payload.resumed = state.resumed;

  // Diagnostics
  payload.rssi = -50 - Math.floor(Math.random() * 10);
  payload.ip = localIpAddress();
  payload.uptime = Math.floor(process.uptime());

  return payload;
}

// Publish telemetry to MQTT (retained, like the firmware)
function publishTelemetry() {
  simulate();
  const payloadStr = JSON.stringify(buildPayload());

  client.publish(statusTopic, payloadStr, { qos: 1, retain: true }, (err) => {
    if (err) {
      console.error('Failed to publish telemetry:', err);
    } else {
      console.log(`Published telemetry to ${statusTopic}:`, payloadStr);
    }
  });
}
