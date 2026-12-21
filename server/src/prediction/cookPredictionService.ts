// server/src/prediction/cookPredictionService.ts
import { telemetryEmitter } from '../utils/eventEmitter';
import { CookHistoryRow, ProbePrediction, ProbePredictions, SmokerTelemetryData } from '../types';
import { getHistoricalData } from '../database/database';
import { clearCarryoverNotificationLocks, getAndUpdateCarryoverNotificationLock } from '../state/smokerState';
import { STALL_PROBE_TEMP_MIN_C, STALL_RATE_MAX_C_PER_HOUR, STALL_SMOKER_TARGET_MIN_C } from '../stall/stallRules';

const PREDICTION_INTERVAL_MS = 60 * 1000;
const HISTORY_WINDOW_MS = 30 * 60 * 1000;
const MAX_SAMPLE_GAP_MS = 60 * 1000; // a longer gap between rows starts a new segment
const BUCKET_MS = 60 * 1000;
const RATE_WINDOW_MS = 20 * 60 * 1000;
const MIN_SEGMENT_MS = 15 * 60 * 1000;
const MIN_COOKING_RATE_C_PER_HOUR = 3.0;
const MAX_ETA_SECONDS = 24 * 60 * 60;
const COARSE_ETA_ABOVE_SECONDS = 30 * 60; // above this the ETA rounds to 5 minutes, below to 1
const LOW_AND_SLOW_TARGET_MIN_C = 85.0; // 185 °F: brisket, pork butt
const CARRYOVER_RATE_MIN_C_PER_HOUR = 15.0;
const CARRYOVER_MARGIN_C = 2.8; // 5 °F

const PROBE_INDEXES = [1, 2, 3, 4] as const;

// One cook_history row, reduced to what one probe's prediction needs
export interface ProbeSample {
  timestamp: number;
  probeTemp: number | null;
  smokerTarget: number;
}

const INACTIVE: ProbePrediction = {
  phase: 'inactive',
  etaSeconds: null,
  estimatedDoneAt: null,
  rateCPerHour: null,
  stallLikely: false,
  carryoverWarning: false,
};

// Latest telemetry per smoker, and the smokers whose last presence was offline
const latestTelemetryData = new Map<string, SmokerTelemetryData>();
const offlineSmokers = new Set<string>();

export function initCookPredictionService(): void {
  telemetryEmitter.on('telemetry', (data: SmokerTelemetryData) => {
    const previous = latestTelemetryData.get(data.smokerId);
    latestTelemetryData.set(data.smokerId, data);

    // A target of 0 ends the cook: the next cook may warn again. Otherwise each lock follows its
    // probe's target on every message, so a target changed and set back between checks re-arms it.
    if (data.smokerTarget <= 0) {
      clearCarryoverNotificationLocks(data.smokerId);
    } else {
      for (const i of PROBE_INDEXES) {
        getAndUpdateCarryoverNotificationLock(data.smokerId, i, probeTargetOf(data, i));
      }
    }

    // Without waiting for the next check: the first telemetry after a server start, and a cook
    // that just ended
    const cookEnded = previous !== undefined && previous.smokerTarget > 0 && data.smokerTarget <= 0;
    if (previous === undefined || cookEnded) {
      telemetryEmitter.emit('predictions', data.smokerId, getProbePredictions(data.smokerId));
    }
  });

  telemetryEmitter.on('presenceChange', (smokerId: string, status: 'online' | 'offline') => {
    if (status === 'offline') {
      offlineSmokers.add(smokerId);
      telemetryEmitter.emit('predictions', smokerId, inactivePredictions());
    } else {
      offlineSmokers.delete(smokerId);
    }
  });

  setInterval(() => {
    for (const [smokerId, data] of latestTelemetryData.entries()) {
      if (offlineSmokers.has(smokerId)) continue;

      const predictions = getProbePredictions(smokerId);
      notifyCarryover(data, predictions);
      telemetryEmitter.emit('predictions', smokerId, predictions);
    }
  }, PREDICTION_INTERVAL_MS);
}

/**
 * The prediction of every probe of a smoker, from its latest telemetry and the last 30 minutes
 * of cook_history. All inactive while the smoker is offline or has sent no telemetry.
 */
export function getProbePredictions(smokerId: string): ProbePredictions {
  const data = latestTelemetryData.get(smokerId);
  if (!data || offlineSmokers.has(smokerId)) {
    return inactivePredictions();
  }

  const now = Date.now();
  const history = getHistoricalData(smokerId, now - HISTORY_WINDOW_MS);
  const predictions = inactivePredictions();
  for (const i of PROBE_INDEXES) {
    const probeKey = `probe${i}Temperature` as keyof CookHistoryRow;
    const samples: ProbeSample[] = history.map(row => ({
      timestamp: row.timestamp,
      probeTemp: row[probeKey] as number | null,
      smokerTarget: row.smokerTarget,
    }));
    predictions[i] = predictProbe(samples, probeTargetOf(data, i), data.smokerTarget, now);
  }
  return predictions;
}

// One carryover push per probe target
function notifyCarryover(data: SmokerTelemetryData, predictions: ProbePredictions): void {
  for (const i of PROBE_INDEXES) {
    if (!predictions[i].carryoverWarning) continue;

    const probeTarget = probeTargetOf(data, i);
    const lock = getAndUpdateCarryoverNotificationLock(data.smokerId, i, probeTarget);
    if (lock.notified) continue;

    lock.notified = true;
    const probeTemp = data[`probe${i}Temperature` as keyof SmokerTelemetryData] as number;
    const probeLabel = data[`probe${i}Label` as keyof SmokerTelemetryData] as string;
    telemetryEmitter.emit('carryoverWarning', data.smokerId, i, probeTemp, probeTarget, probeLabel);
  }
}

// A probe's target in °C, 0 when unset
function probeTargetOf(data: SmokerTelemetryData, probeIndex: number): number {
  return data[`probe${probeIndex}Target` as keyof SmokerTelemetryData] as number;
}

function inactivePredictions(): ProbePredictions {
  return { 1: { ...INACTIVE }, 2: { ...INACTIVE }, 3: { ...INACTIVE }, 4: { ...INACTIVE } };
}

/**
 * Predicts when a probe reaches its target. Pure: no IO.
 *
 * - Uses only the newest contiguous segment of samples: one cut at an unplugged probe, a cook
 *   that is off, or a gap of over a minute between samples. Inactive when the newest sample is
 *   over a minute old.
 * - The warming rate is the least-squares slope of 1-minute averages over the last 20 minutes.
 * - Phases, in order: inactive, done, estimating (under 15 minutes of segment), stalled,
 *   cooking (warming over 3 °C/h with an ETA of 24 h or less), otherwise estimating.
 *
 * @param samples cook_history rows of this probe, oldest first, all °C
 * @param probeTarget the probe's current target, °C, 0 when unset
 * @param smokerTarget the smoker's current target, °C, 0 when off
 * @param now Unix ms
 */
export function predictProbe(samples: ProbeSample[], probeTarget: number, smokerTarget: number, now: number): ProbePrediction {
  const segment = newestSegment(samples);
  if (segment.length === 0 || probeTarget <= 0 || smokerTarget <= 0) {
    return { ...INACTIVE };
  }
  // No sample for over a minute: the smoker went silent before its last will arrived
  if (now - segment[segment.length - 1].timestamp > MAX_SAMPLE_GAP_MS) {
    return { ...INACTIVE };
  }

  const probeTemp = segment[segment.length - 1].probeTemp as number;
  if (probeTemp >= probeTarget) {
    return { ...INACTIVE, phase: 'done' };
  }

  const segmentMs = segment[segment.length - 1].timestamp - segment[0].timestamp;
  const rateCPerHour = segmentMs >= MIN_SEGMENT_MS ? warmingRate(segment) : null;
  if (rateCPerHour === null) {
    return { ...INACTIVE, phase: 'estimating' };
  }

  const carryoverWarning =
    probeTarget < LOW_AND_SLOW_TARGET_MIN_C &&
    rateCPerHour >= CARRYOVER_RATE_MIN_C_PER_HOUR &&
    probeTemp >= probeTarget - CARRYOVER_MARGIN_C;
  const prediction: ProbePrediction = { ...INACTIVE, phase: 'estimating', rateCPerHour, carryoverWarning };

  const inStallZone = probeTemp >= STALL_PROBE_TEMP_MIN_C && smokerTarget >= STALL_SMOKER_TARGET_MIN_C;
  if (inStallZone && rateCPerHour <= STALL_RATE_MAX_C_PER_HOUR) {
    return { ...prediction, phase: 'stalled' };
  }

  if (rateCPerHour > MIN_COOKING_RATE_C_PER_HOUR) {
    const remainingSeconds = (probeTarget - probeTemp) / rateCPerHour * 3600;
    if (remainingSeconds <= MAX_ETA_SECONDS) {
      const etaSeconds = roundEta(remainingSeconds);
      return {
        ...prediction,
        phase: 'cooking',
        etaSeconds,
        estimatedDoneAt: now + etaSeconds * 1000,
        stallLikely: probeTarget >= LOW_AND_SLOW_TARGET_MIN_C && probeTemp < STALL_PROBE_TEMP_MIN_C,
      };
    }
  }

  return prediction;
}

// The samples after the last unplugged probe, cook off, or gap over a minute
function newestSegment(samples: ProbeSample[]): ProbeSample[] {
  let start = samples.length;
  while (start > 0) {
    const sample = samples[start - 1];
    if (sample.probeTemp === null || sample.smokerTarget <= 0) break;
    if (start < samples.length && samples[start].timestamp - sample.timestamp > MAX_SAMPLE_GAP_MS) break;
    start--;
  }
  return samples.slice(start);
}

// °C per hour: least-squares slope over 1-minute averages of the last 20 minutes; null under 2 buckets
function warmingRate(segment: ProbeSample[]): number | null {
  const windowStart = segment[segment.length - 1].timestamp - RATE_WINDOW_MS;
  const buckets = new Map<number, { timeSum: number; tempSum: number; count: number }>();
  for (const sample of segment) {
    if (sample.timestamp < windowStart) continue;
    const key = Math.floor(sample.timestamp / BUCKET_MS);
    const bucket = buckets.get(key) || { timeSum: 0, tempSum: 0, count: 0 };
    bucket.timeSum += sample.timestamp;
    bucket.tempSum += sample.probeTemp as number;
    bucket.count++;
    buckets.set(key, bucket);
  }
  if (buckets.size < 2) return null;

  // Hours from the window start, against the bucket's average temperature
  const points = [...buckets.values()].map(bucket => ({
    hours: (bucket.timeSum / bucket.count - windowStart) / 3600000,
    temp: bucket.tempSum / bucket.count,
  }));
  const meanHours = points.reduce((sum, point) => sum + point.hours, 0) / points.length;
  const meanTemp = points.reduce((sum, point) => sum + point.temp, 0) / points.length;
  let covariance = 0;
  let variance = 0;
  for (const point of points) {
    covariance += (point.hours - meanHours) * (point.temp - meanTemp);
    variance += (point.hours - meanHours) ** 2;
  }
  return variance > 0 ? Math.round(covariance / variance * 10) / 10 : null;
}

// To 5 minutes above 30 minutes, to 1 minute below, so the finish time doesn't jitter
function roundEta(seconds: number): number {
  const step = seconds > COARSE_ETA_ABOVE_SECONDS ? 300 : 60;
  return Math.max(step, Math.round(seconds / step) * step);
}
