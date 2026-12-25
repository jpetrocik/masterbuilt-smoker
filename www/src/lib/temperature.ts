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
  Number.isFinite(celsius) ? toDisplayTemp(celsius as number, unit).toString() : '--';

// 0 is an unset target, never 32 °F.
export const formatTarget = (celsius: number, unit: TemperatureUnit): string =>
  Number.isFinite(celsius) && celsius !== 0 ? toDisplayTemp(celsius, unit).toString() : '--';

// Where the target modal opens when the target is unset, in display degrees.
export const DEFAULT_SMOKER_TARGET: Record<TemperatureUnit, number> = { F: 225, C: 107 };
export const DEFAULT_PROBE_TARGET: Record<TemperatureUnit, number> = { F: 150, C: 65 };
export const DEFAULT_HOLD_TEMP: Record<TemperatureUnit, number> = { F: 150, C: 65 };

export interface TargetRange {
  min: number;
  max: number;
}

// The whole display degrees inside the firmware's accepted °C targets (firmware/src/config.h:
// MIN_TEMP..MAX_TEMP 23.9..135.0, MIN_PROBE_TARGET..MAX_PROBE_TARGET 23.9..107.2,
// HOLD_MIN_TEMP..MAX_TEMP 60.0..135.0). Keep in step
// with config.h by hand. 0 is accepted on top of each range and means off (smoker) or no
// target (probe).
export const SMOKER_TARGET_RANGE: Record<TemperatureUnit, TargetRange> = {
  F: { min: 75, max: 275 },
  C: { min: 24, max: 135 },
};

// Auto-Hold: 0 turns it off, but the modal has its own Turn off button, so the range has no 0.
export const HOLD_TEMP_RANGE: Record<TemperatureUnit, TargetRange> = {
  F: { min: 140, max: 275 },
  C: { min: 60, max: 135 },
};

export const PROBE_TARGET_RANGE: Record<TemperatureUnit, TargetRange> = {
  F: { min: 75, max: 225 },
  C: { min: 24, max: 107 },
};
