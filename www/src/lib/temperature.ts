import type { TemperatureUnit } from './api';

// Telemetry and commands are °C with at most 1 decimal; screens show whole degrees
// in the display unit. A target of 0 means off (smoker) or no target (probe).

export const toDisplayTemp = (celsius: number, unit: TemperatureUnit): number =>
  Math.round(unit === 'F' ? celsius * 9 / 5 + 32 : celsius);

export const fromDisplayTemp = (displayTemp: number, unit: TemperatureUnit): number => {
  if (displayTemp === 0) return 0;
  const celsius = unit === 'F' ? (displayTemp - 32) * 5 / 9 : displayTemp;
  return Math.round(celsius * 10) / 10;
};

// null/undefined is no reading; 0 °C is a real reading.
export const formatReading = (celsius: number | null | undefined, unit: TemperatureUnit): string =>
  celsius === null || celsius === undefined ? '--' : toDisplayTemp(celsius, unit).toString();

// 0 is an unset target, never 32 °F.
export const formatTarget = (celsius: number, unit: TemperatureUnit): string =>
  celsius === 0 ? '--' : toDisplayTemp(celsius, unit).toString();

// Where the target modal opens when the target is unset, in display degrees.
export const DEFAULT_SMOKER_TARGET: Record<TemperatureUnit, number> = { F: 225, C: 107 };
export const DEFAULT_PROBE_TARGET: Record<TemperatureUnit, number> = { F: 150, C: 65 };
