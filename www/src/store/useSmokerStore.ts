import { create } from 'zustand';
import { type TelemetryData } from '../lib/api';

export type { TelemetryData };

export type ProbeNumber = 1 | 2 | 3 | 4;

export interface ProbeState {
  temperature: number | null; // null while unplugged
  target: number; // 0 when unset
  alarm: boolean;
  label: string;
}

const initialProbe = (probeNumber: ProbeNumber): ProbeState => ({
  temperature: null,
  target: 0,
  alarm: false,
  label: `Probe ${probeNumber}`,
});

// History rows carry no label, so an absent label keeps the previous one; an empty label
// from the device falls back to the default name.
const probeFromTelemetry = (data: TelemetryData, probeNumber: ProbeNumber, previous: ProbeState): ProbeState => {
  const label = data[`probe${probeNumber}Label`];
  return {
    temperature: data[`probe${probeNumber}Temperature`] ?? null,
    target: data[`probe${probeNumber}Target`] || 0,
    alarm: data[`probe${probeNumber}Alarm`] || false,
    label: label === undefined ? previous.label : label || `Probe ${probeNumber}`,
  };
};

// Temperatures are kept as received, in °C; screens convert them to the display unit.
interface SmokerState {
  isOnline: boolean;
  isHeatOn: boolean;
  smokerTemperature: number | null;
  smokerTarget: number;
  cookTime: number;
  cookTimer: number;
  dutyCycle: number;
  probe1: ProbeState;
  probe2: ProbeState;
  probe3: ProbeState;
  probe4: ProbeState;
  holdProbe: number; // 0 off, 1..4
  holdTemp: number; // 0 off
  holdActive: boolean;
  holdCoasting: boolean; // active, cooling before holding
  historicalData: TelemetryData[];
  nextThreshold: number; // Timestamp for the next 1-minute threshold during downsampling
  isConnecting: boolean;
  updateFromTelemetry: (data: TelemetryData) => void;
  initHistoricalData: (data: TelemetryData[]) => void;
  setSmokerTarget: (target: number) => void;
  setProbeTarget: (probeNumber: ProbeNumber, target: number) => void;
  setCookTimer: (totalSeconds: number) => void;
  setHold: (holdProbe: number, holdTemp: number) => void;
  setIsOnline: (status: boolean) => void;
  setIsConnecting: (status: boolean) => void;
  _updateSmokerStateWithTelemetry: (data: TelemetryData) => void;
}

export const useSmokerStore = create<SmokerState>((set, get) => ({
  isOnline: false,
  isHeatOn: false,
  smokerTemperature: null,
  smokerTarget: 0,
  cookTime: 0,
  cookTimer: 0,
  dutyCycle: 0,
  probe1: initialProbe(1),
  probe2: initialProbe(2),
  probe3: initialProbe(3),
  probe4: initialProbe(4),
  holdProbe: 0,
  holdTemp: 0,
  holdActive: false,
  holdCoasting: false,
  historicalData: [],
  nextThreshold: 0,
  isConnecting: true,

  _updateSmokerStateWithTelemetry: (data: TelemetryData) => {
    // A target of 0 means the cook is off
    const isHeatOn = data.smokerTarget > 0;
    const state = get();

    set({
      isHeatOn,
      smokerTemperature: data.smokerTemperature,
      smokerTarget: data.smokerTarget,
      cookTime: data.cookTime || 0,
      cookTimer: data.cookTimer || 0,
      dutyCycle: data.dutyCycle || 0,
      probe1: probeFromTelemetry(data, 1, state.probe1),
      probe2: probeFromTelemetry(data, 2, state.probe2),
      probe3: probeFromTelemetry(data, 3, state.probe3),
      probe4: probeFromTelemetry(data, 4, state.probe4),
      // History rows carry no hold fields, so an absent field keeps the previous value
      holdProbe: data.holdProbe ?? state.holdProbe,
      holdTemp: data.holdTemp ?? state.holdTemp,
      holdActive: data.holdActive ?? state.holdActive,
      holdCoasting: data.holdCoasting ?? state.holdCoasting,
    });
  },

  updateFromTelemetry: (data: TelemetryData) => {
    if (!data.timestamp) {
      console.warn('Received telemetry data without timestamp, ignoring:', data);
      return;
    }

    const currentState = get();
    let updatedHistoricalData = currentState.historicalData;
    let updatedNextThreshold = currentState.nextThreshold;

    // The Downsampling Check
    if (data.timestamp >= currentState.nextThreshold) {
      updatedHistoricalData = [...currentState.historicalData, data].slice(-360);
      updatedNextThreshold = data.timestamp - (data.timestamp % 60000) + 60000;
    }

    // Update the fast-changing properties directly
    get()._updateSmokerStateWithTelemetry(data);

    // These only change once a minute to keep Recharts performing smoothly
    set({
      historicalData: updatedHistoricalData,
      nextThreshold: updatedNextThreshold,
    });
  },

  initHistoricalData: (data: TelemetryData[]) => {
    // 1. Filter out any corrupt data without a timestamp and sort chronologically
    const processedData = data
      .filter(item => item.timestamp)
      .sort((a, b) => a.timestamp! - b.timestamp!);

    // Update UI with the last historical record first for responsiveness
    if (processedData.length > 0) {
      get()._updateSmokerStateWithTelemetry(processedData[processedData.length - 1]);
    }

    // 2. The 1-Minute Downsampling Algorithm
    const downsampled: TelemetryData[] = [];
    let nextThreshold = processedData.length > 0 ? processedData[0].timestamp! - (processedData[0].timestamp! % 60000) : 0;

    for (const item of processedData) {
      if (item.timestamp! >= nextThreshold) {
        // We crossed the threshold, so keep this record!
        downsampled.push(item);
        
        // Calculate the next threshold: 
        // Snap the current timestamp to the :00 second mark of its minute, 
        // then add exactly 1 minute (60000ms) to set the next tripwire.
        nextThreshold = item.timestamp! - (item.timestamp! % 60000) + 60000;
      }
    }

    // 3. Save the clean, lightweight array to state
    set({ nextThreshold: nextThreshold, historicalData: downsampled });
  },

  setIsOnline(status: boolean) {
    set({ isOnline: status });
  },

  // Like the firmware: turning off, or a target set by hand while holding, ends Auto-Hold
  setSmokerTarget: (target: number) =>
    set(state => target === 0 || state.holdActive
      ? { smokerTarget: target, holdProbe: 0, holdTemp: 0, holdActive: false, holdCoasting: false }
      : { smokerTarget: target }),

  setProbeTarget: (probeNumber: ProbeNumber, target: number) => {
    set(state => {
      switch(probeNumber) {
        case 1:
          return { ...state, probe1: { ...state.probe1, target } };
        case 2:
          return { ...state, probe2: { ...state.probe2, target } };
        case 3:
          return { ...state, probe3: { ...state.probe3, target } };
        case 4:
          return { ...state, probe4: { ...state.probe4, target } };
        default:
          return state;
      }
    });
  },

  setCookTimer: (totalSeconds: number) => set({ cookTimer: totalSeconds }),

  // 0, 0 turns Auto-Hold off; the device keeps holdActive until its next status. Like the
  // firmware, turning it off while coasting leaves the smoker target at the hold temperature.
  // A new temperature while holding also moves the smoker target; while coasting the
  // device decides whether the coast ends, and its next status says so
  setHold: (holdProbe: number, holdTemp: number) =>
    set(state => holdProbe === 0
      ? {
        holdProbe: 0, holdTemp: 0, holdActive: false, holdCoasting: false,
        ...(state.holdCoasting ? { smokerTarget: state.holdTemp } : {}),
      }
      : state.holdActive && !state.holdCoasting ? { holdProbe, holdTemp, smokerTarget: holdTemp } : { holdProbe, holdTemp }),

  setIsConnecting: (status: boolean) => set({ isConnecting: status }),
}));
