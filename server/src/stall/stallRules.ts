// server/src/stall/stallRules.ts
// When a probe counts as in the stall. Shared by the stall push and the cook ETA, so both
// mean the same thing by "in stall".

export const STALL_SMOKER_TARGET_MIN_C = 76.7; // 170 °F
export const STALL_PROBE_TEMP_MIN_C = 60.0; // 140 °F

// A stalled probe warms by at most 1.1 °C (2.0 °F) in 11 minutes
export const STALL_DELTA_THRESHOLD_C = 1.1;
export const STALL_DELTA_SPAN_MINUTES = 11;
export const STALL_RATE_MAX_C_PER_HOUR = STALL_DELTA_THRESHOLD_C * 60 / STALL_DELTA_SPAN_MINUTES; // 6.0 °C/h
