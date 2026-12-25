// server/src/brisket/brisketRecipeService.ts
import { telemetryEmitter } from '../utils/eventEmitter';
import { publishSetting } from '../mqtt/mqttService';
import { getSmokers } from '../database/database';
import { SmokerTelemetryData } from '../types';

const SAMPLE_INTERVAL_MS = 15 * 60 * 1000; // 15 minutes
const COLLAGEN_RESTING_THRESHOLD = 85; // percent - threshold to transition to resting phase
const RESTING_TRANSITION_PROBE_TEMP_C = 90.6; // 195 °F, probe temp to trigger resting phase (whichever comes first: 85% OR this)
const BRISKET_START_COOK_TEMP_C: number = 121.1; // 250 °F, pit temp to start cooking
const BRISKET_WRAP_COOK_TEMP_C: number = 121.1; // 250 °F, pit temp after the stall/wrap
const BRISKET_RESTING_COOK_TEMP_C = 65.6; // 150 °F, pit temp during resting phase

// Collagen rendering rates from https://smoketrailsbbq.com/brisket-holding-masterclass-and-tenderness-model/
// The source gives 140–210 °F; each is converted exactly to °C
const RATE_TABLE_C: { tempC: number; ratePerHour: number }[] = [
  { tempF: 140, ratePerHour: 1 },
  { tempF: 150, ratePerHour: 2 },
  { tempF: 160, ratePerHour: 3 },
  { tempF: 170, ratePerHour: 5 },
  { tempF: 180, ratePerHour: 9 },
  { tempF: 190, ratePerHour: 18 },
  { tempF: 195, ratePerHour: 25 },
  { tempF: 200, ratePerHour: 35 },
  { tempF: 205, ratePerHour: 55 },
  { tempF: 210, ratePerHour: 75 },
].map(({ tempF, ratePerHour }) => ({ tempC: (tempF - 32) * 5 / 9, ratePerHour }));
const RATE_TABLE_MIN_TEMP_C = 60.0; // 140 °F, no rendering below

export interface BrisketRecipeState {
  active: boolean;
  phase: 'cooking' | 'wrapped' | 'resting' | 'finished'; // descriptive label only, not a precondition
  cumulativeCollagenPercent: number;
  lastSampleTimestamp: number;
  wrappedNotified: boolean;
  restingNotified: boolean;
  finishedNotified: boolean;
}

export type BrisketRecipeStartFailure = 'alreadyActive' | 'unknownSmoker' | 'smokerOffline' | 'publishFailed';

/** Thrown by startBrisketRecipe() when the recipe can't start; the state is left untouched. */
export class BrisketRecipeStartError extends Error {
  constructor(public readonly failure: BrisketRecipeStartFailure, message: string) {
    super(message);
    this.name = 'BrisketRecipeStartError';
  }
}

interface FitResult {
  lnA: number;
  b: number;
}

function fitExponentialCurve(table: { tempC: number; ratePerHour: number }[]): FitResult {
  const n = table.length;
  let sumT = 0;
  let sumLnRate = 0;
  let sumTLnRate = 0;
  let sumT2 = 0;

  for (const { tempC, ratePerHour } of table) {
    const lnRate = Math.log(ratePerHour);
    sumT += tempC;
    sumLnRate += lnRate;
    sumTLnRate += tempC * lnRate;
    sumT2 += tempC * tempC;
  }

  const b = (n * sumTLnRate - sumT * sumLnRate) / (n * sumT2 - sumT * sumT);
  const lnA = (sumLnRate - b * sumT) / n;

  return { lnA, b };
}

const recipeStates = new Map<string, BrisketRecipeState>();
const { lnA, b } = fitExponentialCurve(RATE_TABLE_C);
const a = Math.exp(lnA);

function renderRatePerHour(tempC: number): number {
  if (tempC < RATE_TABLE_MIN_TEMP_C) return 0;
  return a * Math.exp(b * tempC);
}

/**
 * Starts the recipe: publishes the starting pit and probe targets, then tracks the cook.
 * Throws BrisketRecipeStartError when a recipe is already active, the smoker is unknown or
 * offline, or a command could not be published.
 */
export function startBrisketRecipe(smokerId: string): void {
  if (recipeStates.get(smokerId)?.active) {
    throw new BrisketRecipeStartError('alreadyActive', `A brisket recipe is already active for smoker ${smokerId}`);
  }

  const smoker = getSmokers('all').find((knownSmoker) => knownSmoker.id === smokerId);
  if (!smoker) {
    throw new BrisketRecipeStartError('unknownSmoker', `Unknown smoker ${smokerId}`);
  }
  if (smoker.status !== 'online') {
    throw new BrisketRecipeStartError('smokerOffline', `Smoker ${smokerId} is offline`);
  }

  console.log(`[BrisketRecipe] Starting recipe for smokerId=${smokerId}`);

  const published = publishSetting(smokerId, 'targetTemp', BRISKET_START_COOK_TEMP_C)
    && publishSetting(smokerId, 'probe1Target', RESTING_TRANSITION_PROBE_TEMP_C);
  if (!published) {
    throw new BrisketRecipeStartError('publishFailed', `Could not send the starting targets to smoker ${smokerId}: MQTT is disconnected`);
  }

  const state: BrisketRecipeState = {
    active: true,
    phase: 'cooking',
    cumulativeCollagenPercent: 0,
    lastSampleTimestamp: Date.now(),
    wrappedNotified: false,
    restingNotified: false,
    finishedNotified: false,
  };

  recipeStates.set(smokerId, state);

  console.log(`[BrisketRecipe] smokerId=${smokerId} initialized to ${BRISKET_START_COOK_TEMP_C}°C pit, ${RESTING_TRANSITION_PROBE_TEMP_C}°C probe target`);
}

export function stopBrisketRecipe(smokerId: string): void {
  if (recipeStates.has(smokerId)) {
    recipeStates.delete(smokerId);
    console.log(`[BrisketRecipe] Stopped recipe for smokerId=${smokerId}`);
  }
}

export function getBrisketRecipeState(smokerId: string): BrisketRecipeState | undefined {
  return recipeStates.get(smokerId);
}

export function initBrisketRecipeService(): void {
  telemetryEmitter.on('telemetry', (data: SmokerTelemetryData) => {
    const state = recipeStates.get(data.smokerId);

    // Skip if no active recipe for this smoker
    if (!state || !state.active) {
      return;
    }

    // Skip if no probe1 temperature reading
    if (data.probe1Temperature === null) {
      return;
    }

    // Check if enough time has elapsed for a sample
    const elapsedMs = data.timestamp - state.lastSampleTimestamp;
    const rate = renderRatePerHour(data.probe1Temperature);

    if (elapsedMs >= SAMPLE_INTERVAL_MS) {
      const elapsedHours = elapsedMs / (1000 * 60 * 60);
      const percentageGained = rate * elapsedHours;
      state.cumulativeCollagenPercent += percentageGained;
      state.lastSampleTimestamp = data.timestamp;

      console.log(`[BrisketRecipe] smokerId=${data.smokerId} phase=${state.phase} temp=${data.probe1Temperature}°C rate=${rate.toFixed(2)}%/hr collagen=${state.cumulativeCollagenPercent.toFixed(2)}%`);

      // Check if resting should start: collagen >= 85% OR probe reached 90.6°C (whichever comes first)
      if (!state.restingNotified && (state.cumulativeCollagenPercent >= COLLAGEN_RESTING_THRESHOLD || data.probe1Temperature >= RESTING_TRANSITION_PROBE_TEMP_C)) {
        state.restingNotified = true;
        state.phase = 'resting';
        publishSetting(data.smokerId, 'targetTemp', BRISKET_RESTING_COOK_TEMP_C);
        console.log(`[BrisketRecipe] smokerId=${data.smokerId} resting phase started (collagen=${state.cumulativeCollagenPercent.toFixed(2)}%, temp=${data.probe1Temperature}°C) — lowering temp to ${BRISKET_RESTING_COOK_TEMP_C}°C`);
        telemetryEmitter.emit('sendNotification', data.smokerId, 'Brisket Resting', 'Collagen rendering is complete — your brisket is resting.');
      }

      // Check if brisket has finished: collagen reached 100%
      if (!state.finishedNotified && state.cumulativeCollagenPercent >= 100) {
        state.finishedNotified = true;
        state.phase = 'finished';
        console.log(`[BrisketRecipe] smokerId=${data.smokerId} brisket finished (collagen=${state.cumulativeCollagenPercent.toFixed(2)}%, temp=${data.probe1Temperature}°C) — cook complete`);
        telemetryEmitter.emit('sendNotification', data.smokerId, 'Brisket Finished', 'Your brisket has finished cooking and is ready to serve.');
      }
    }
  });

  telemetryEmitter.on('stallDetected', (smokerId: string, probeIndex: number, probeTemp: number) => {
    const state = recipeStates.get(smokerId);

    // Skip if no active recipe, not probe 1, or already wrapped
    if (!state || !state.active || probeIndex !== 1 || state.wrappedNotified) {
      return;
    }

    // Transition to wrapped phase
    state.wrappedNotified = true;
    state.phase = 'wrapped';
    // While the wrap temp equals the start temp, publishing it would only overwrite a pit target
    // the user set by hand, so the target is changed only when the two differ.
    if (BRISKET_WRAP_COOK_TEMP_C !== BRISKET_START_COOK_TEMP_C) {
      publishSetting(smokerId, 'targetTemp', BRISKET_WRAP_COOK_TEMP_C);
      console.log(`[BrisketRecipe] smokerId=${smokerId} stall detected at ${probeTemp}°C — transitioning to wrapped phase, setting wrap temp to ${BRISKET_WRAP_COOK_TEMP_C}°C`);
    } else {
      console.log(`[BrisketRecipe] smokerId=${smokerId} stall detected at ${probeTemp}°C — transitioning to wrapped phase, pit target unchanged`);
    }
    telemetryEmitter.emit('sendNotification', smokerId, 'Wrap Your Brisket!', 'Stall detected — time to wrap.');
  });
}
