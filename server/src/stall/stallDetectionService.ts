// server/src/stall/stallDetectionService.ts
import { telemetryEmitter } from '../utils/eventEmitter';
import { SmokerTelemetryData, CookHistoryRow } from '../types';
import { getHistoricalData } from '../database/database';
import { clearStallNotificationLocks, getStallNotificationLock } from '../state/smokerState';

// Stall detection configuration constants
const STALL_SMOKER_TARGET_MIN_C = 76.7; // 170 °F
const STALL_PROBE_TEMP_MIN_C = 60.0; // 140 °F
const STALL_HISTORY_WINDOW_MS = 15 * 60 * 1000;
const STALL_MIN_HISTORY_AGE_MS = 15 * 60 * 1000;
const STALL_MIN_HISTORY_POINTS = 13;
const STALL_SMA_WINDOW_MS = 2 * 60 * 1000;  // 2-minute window for each SMA snapshot
const STALL_DELTA_THRESHOLD_C = 1.1; // 2.0 °F
const STALL_CHECK_INTERVAL_MS = 5 * 60 * 1000;  // Run stall detection every 5 minutes for all smokers

// Store current telemetry data per smokerId
const latestTelemetryData = new Map<string, SmokerTelemetryData>();

export function initStallDetectionService(): void {
  // Capture current telemetry data on every event
  telemetryEmitter.on('telemetry', (data: SmokerTelemetryData) => {
    latestTelemetryData.set(data.smokerId, data);

    // A target of 0 means the cook has ended: the next cook may stall again. Checked on every
    // message, not in the 5-minute check, so a quick off/on cycle or an unplugged probe can't miss it.
    // Probe unplugs, target changes and the brisket rest keep the lock, so one cook
    // notifies once.
    if (data.smokerTarget <= 0) {
      clearStallNotificationLocks(data.smokerId);
    }
  });

  // Run stall detection every 5 minutes for all active smokers
  setInterval(() => {
    for (const [smokerId, data] of latestTelemetryData.entries()) {
      for (let i = 1; i <= 4; i++) {
        const probeTemp = data[`probe${i}Temperature` as keyof SmokerTelemetryData] as number | null;
        if (probeTemp === null) continue;

        const lock = getStallNotificationLock(smokerId, i);
        if (!lock.notified && detectMeatStall(smokerId, i, probeTemp, data.smokerTarget)) {
          lock.notified = true;
          const probeLabel = data[`probe${i}Label` as keyof SmokerTelemetryData] as string;
          telemetryEmitter.emit('stallDetected', smokerId, i, probeTemp, probeLabel);
        }
      }
    }
  }, STALL_CHECK_INTERVAL_MS);
}

/**
 * Detects if a meat stall is occurring for a specific probe.
 *
 * Algorithm Logic:
 * 1. Gating Conditions:
 *    - Smoker target temperature must be >= 76.7°C (170°F).
 *    - Probe temperature must be >= 60.0°C (140°F).
 * 2. Smoothing (Noise Reduction):
 *    - Calculates SMA of probe temperature over a 2-minute recent window (now to now-2 min).
 *    - Calculates SMA of probe temperature over a 2-minute historical window (now-13 to now-15 min).
 * 3. Trigger Evaluation:
 *    - Stall is detected if temperature change is <= 1.1°C (2.0°F) over the 11-minute span between windows.
 *    - This indicates the probe has stopped warming during active cooking.
 */
function detectMeatStall(smokerId: string, probeIndex: number, probeTemp: number, smokerTarget: number): boolean {

  // 1. Gating Conditions (Pre-checks)
  if (
    probeTemp < STALL_PROBE_TEMP_MIN_C ||
    smokerTarget < STALL_SMOKER_TARGET_MIN_C
  ) {
    return false;  // Gating condition failed
  }

  const now = Date.now();
  const stallHistoryStartTime = now - STALL_HISTORY_WINDOW_MS;

  // Fetch historical data from SQLite
  const historicalData = getHistoricalData(smokerId, stallHistoryStartTime);

  // Split historical data into 2 data sets for SMA calculation:
  const recentWindowStart = now - STALL_SMA_WINDOW_MS;
  const historicalWindowStart = now - STALL_MIN_HISTORY_AGE_MS;
  const historicalWindowEnd = historicalWindowStart + STALL_SMA_WINDOW_MS;

  const recentWindowData = historicalData.filter(row => row.timestamp >= recentWindowStart && row.timestamp <= now);
  const historicalWindowData = historicalData.filter(row => row.timestamp >= historicalWindowStart && row.timestamp <= historicalWindowEnd);

  // Debug: Log data window sizes
  console.log(`[StallDetection] smokerId=${smokerId} probe${probeIndex}: recent=${recentWindowData.length} points, historical=${historicalWindowData.length} points`);

  // Calculate SMA for both data sets
  const probeKey = `probe${probeIndex}Temperature` as keyof CookHistoryRow;

  const calculateSMA = (data: CookHistoryRow[]): number | null => {
    const filteredData = data
      .map(row => row[probeKey] as number | null)
      .filter((temp): temp is number => temp !== null);

    // Ensure both data sets have enough points (>= 13) to calculate SMA
    if (filteredData.length < STALL_MIN_HISTORY_POINTS) {
      return null;
    }

    return filteredData.reduce((sum, temp) => sum + temp, 0) / filteredData.length;
  };

  const recentSMATemps = calculateSMA(recentWindowData);
  const historicalSMATemps = calculateSMA(historicalWindowData);

  // If either window has insufficient valid readings, cannot calculate reliable SMA
  if (recentSMATemps === null || historicalSMATemps === null) {
    console.log(`[StallDetection] smokerId=${smokerId} probe${probeIndex}: Insufficient valid data - recent SMA=${recentSMATemps}, historical SMA=${historicalSMATemps}`);
    return false;
  }

  // Compare the two values to determine if a stall is occurring
  const delta = recentSMATemps - historicalSMATemps;
  console.log(`[StallDetection] smokerId=${smokerId} probe${probeIndex}: recent SMA=${recentSMATemps.toFixed(1)}°C, historical SMA=${historicalSMATemps.toFixed(1)}°C, delta=${delta.toFixed(1)}°C, stalled=${delta <= STALL_DELTA_THRESHOLD_C}`);

  // If the temperature increase is <= 1.1°C over that 11-minute span, the meat has stalled.
  if (delta <= STALL_DELTA_THRESHOLD_C) {
    return true;
  }

  return false;
}
