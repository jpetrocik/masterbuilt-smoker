import type { TemperatureUnit } from './api';

export interface TargetRange {
  min: number;
  max: number;
}

// The firmware's accepted targets in whole display degrees (firmware/src/config.h:
// MIN_TEMP/MAX_TEMP and MIN_PROBE_TARGET/MAX_PROBE_TARGET, rounded the way the
// firmware rounds them). Keep in step with config.h by hand. 0 is accepted on
// top of each range and means off (smoker) or no target (probe).
export const SMOKER_TARGET_RANGE: Record<TemperatureUnit, TargetRange> = {
  F: { min: 75, max: 275 },
  C: { min: 24, max: 135 },
};

export const PROBE_TARGET_RANGE: Record<TemperatureUnit, TargetRange> = {
  F: { min: 75, max: 225 },
  C: { min: 24, max: 107 },
};
